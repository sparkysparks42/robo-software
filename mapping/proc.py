# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The map, in its own process (stage 2 of the process migration).

WHY MAPPING IS STAGE 2
----------------------
Raycasting runs on every odometry update, which means it runs hardest exactly while the robot is
DRIVING -- the same moments when sensor sampling degrades and when odometry, spin termination and
scan-matching all depend on it. `SimpleMapper.save()` additionally renders a PNG, on a 5 s timer
during a scan (SCAN_MAP_SAVE_EVERY_SEC), which is a numpy/matplotlib burst in the middle of the
control loop.

HOW THE CUT IS MADE
-------------------
`MappingWorker` was already a facade: every one of its public methods is `with self._lock:
return self._mapper.<something>(...)`. So the boundary is not invented here -- it is exercised by
substituting what `self._mapper` IS.

`RemoteMapper` below satisfies that call surface by enqueuing to a child process instead of doing
the work. MappingWorker is then used COMPLETELY UNCHANGED, which is the point: its odometry
deadband, its `_pending_idle_heading_deg` accumulation and the exact shape of the dict
`flush_motion_estimate` returns are subtle, load-bearing behaviour (navigation/runtime.py and
navigation/escape.py both read that dict), and none of it is re-implemented or re-derived here.

WHAT DELIBERATELY STAYS IN THE PARENT
-------------------------------------
The MotionEstimator, and the poll loop that drives it. Two reasons:

1. `flush_motion_estimate()` is the ONE mapper call in the live service whose return value is used.
   Consuming the delta in the parent means callers get their answer with no round trip -- the proxy
   never has to ask the child anything, so there is no request/response path in this design at all.
   Everything crosses the boundary one-way.
2. The estimator consumes IMU/encoder samples from the sensor hub, which lives in the parent until
   stage 3. Moving it would mean shipping samples across a boundary at 50-100 Hz to serve a consumer
   that then has to ship an answer back.

So what actually moves is the arithmetic: pose integration, raycasting, and map rendering. The
child renders the web map on its own clock (render_if_due on every queue-wait timeout and after
every update), not only when a behavior's save() arrives -- 2026-09-25, the map froze through
every blocking step of explore before that.
"""

from __future__ import annotations

from queue import Empty, Full
from typing import Any, Optional, Tuple

from robot_logging import get_logger

logger = get_logger("mapping/proc")

# Every method MappingWorker calls on its `_mapper`. Kept explicit rather than proxied by
# __getattr__ so that adding a mapper call in MappingWorker without thinking about the process
# boundary fails loudly here, instead of silently becoming a no-op in the child.
_FORWARDED = (
    "reset_map",
    "reset_home_pose",
    "set_pose",
    "update_from_floor_sensor",
    "update_from_point_cloud",
    "add_tag_mark",
    "observe_people",
    "clear_people",
    "observe_landmarks",
    "observe_objects",
    "set_current_path",
    "apply_travel_inches",
    "apply_odometry_delta_inches",
    "maybe_save",
    "save",
    "render",
    "load",
)

_STOP = ("__stop__", (), {})


class RemoteMapper:
    """Parent-side stand-in for SimpleMapper. Enqueues; never computes.

    Returns None from everything. That is safe here and was checked rather than assumed: of the
    mapper calls in the live service, `flush_motion_estimate` is the only one whose return value is
    read, and it is served entirely in the parent by MappingWorker (see the module docstring).
    """

    def __init__(self, queue, drop_warn_every_sec: float = 5.0):
        self._queue = queue
        self._drop_warn_every_sec = float(drop_warn_every_sec)
        self._last_drop_warn = 0.0
        self._dropped = 0

    def _send(self, method: str, args: Tuple, kwargs: dict) -> None:
        try:
            # Non-blocking: the control loop must never stall behind the map. The queue is
            # generously sized relative to the ~15 msg/s this actually carries, so hitting Full
            # means the child is wedged, not that the bound is too tight.
            self._queue.put_nowait((method, args, kwargs))
        except Full:
            self._dropped += 1
            from time import monotonic

            now = monotonic()
            if now - self._last_drop_warn >= self._drop_warn_every_sec:
                self._last_drop_warn = now
                # Loud on purpose. A dropped odometry delta is not a cosmetic loss -- the child's
                # pose silently diverges from the robot's, and every map update after it is placed
                # wrong. If this ever appears in the journal it is a real bug, not backpressure to
                # be tuned away.
                logger.error(
                    "mapping queue FULL -- dropped %s updates. The child map pose is now diverging "
                    "from the robot pose; the map is not trustworthy until restart.",
                    self._dropped,
                )
        except Exception:
            logger.warning("failed to queue mapping call %s", method, exc_info=True)

    def rebind(self, queue) -> None:
        """Point at a replacement child's queue after a restart."""
        self._queue = queue
        self._dropped = 0

    def stop(self) -> None:
        try:
            self._queue.put_nowait(_STOP)
        except Exception:
            pass


def _make_forwarder(method: str):
    def forward(self, *args, **kwargs):
        self._send(method, args, kwargs)
        return None

    forward.__name__ = method
    return forward


for _name in _FORWARDED:
    setattr(RemoteMapper, _name, _make_forwarder(_name))


def mapping_main(cmd_queue, mapper_kwargs: dict) -> None:
    """Child entry point: own a real SimpleMapper and apply whatever arrives.

    The child holds no hardware and no sockets. If it dies, the supervisor restarts it and the map
    restarts empty -- degraded, but the robot keeps driving, because nothing in the motion path
    reads back from here.
    """
    from mapping import SimpleMapper

    mapper = SimpleMapper(**mapper_kwargs)
    # The child has its own filesystem access (same machine, same repo), so it loads itself at
    # startup -- no round trip through the parent/RemoteMapper is needed here. `load` IS also in
    # _FORWARDED above (for `robo map --load <name>`: robotmain.py copies the named snapshot over
    # MAP_DIR, then forwards a bare `load()` call to pick it back up mid-session) but that path
    # stays fire-and-forget like everything else RemoteMapper sends -- the caller never needs the
    # bool back, since SimpleMapper.load() already logs its own outcome (map2d.py).
    loaded = mapper.load()
    if loaded:
        logger.info(
            "map loaded cells_known=%s tags=%s extent=%sx%scm",
            int((mapper.grid != 0).sum()), len(mapper.tag_marks), mapper.width_cm, mapper.height_cm,
        )
    else:
        logger.info("map: no saved map, starting fresh")
    logger.info("mapping worker process ready (grid %sx%s)", mapper.rows, mapper.cols)

    # The web map renders on THIS process's clock, not only when a behavior calls save(): wake at
    # least this often even with no commands arriving, and check after every command, so a change
    # (the robot driving, a sweep's points landing) reaches the PNG within ~MAP_RENDER_EVERY_SEC.
    from config import MAP_RENDER_EVERY_SEC
    render_poll_sec = max(0.05, min(0.25, float(MAP_RENDER_EVERY_SEC) / 4.0))

    handled = 0
    while True:
        try:
            item = cmd_queue.get(timeout=render_poll_sec)
        except Empty:
            _render_if_due(mapper)
            continue
        except (EOFError, OSError):
            logger.info("mapping command queue closed; exiting")
            return
        if item is None or item == _STOP:
            logger.info("mapping worker process stopping after %s updates", handled)
            return

        method, args, kwargs = item
        fn = getattr(mapper, method, None)
        if fn is None:
            logger.warning("mapping child received unknown method %r", method)
            continue
        try:
            fn(*args, **kwargs)
            handled += 1
        except Exception:
            # Keep serving. One bad update (a NaN pose, an out-of-range cell) should degrade the
            # map, not take down the subsystem and trip the supervisor's restart budget.
            logger.warning("mapping call %s failed", method, exc_info=True)
        _render_if_due(mapper)


def _render_if_due(mapper) -> None:
    try:
        mapper.render_if_due()
    except Exception:
        # A failed render must never stop the map from applying updates.
        logger.warning("map render failed", exc_info=True)


def build_remote_mapper(supervisor, mapper_kwargs: dict, scheduling: Optional[Any] = None, maxsize: int = 4096):
    """Spawn the mapping child and return the RemoteMapper to hand to MappingWorker."""
    import multiprocessing as mp

    ctx = mp.get_context("spawn")
    queue = ctx.Queue(maxsize=maxsize)
    remote = RemoteMapper(queue)

    def _rebuild():
        """Hand the replacement child a BRAND NEW queue, and point the parent at it too.

        Required, not defensive: a child SIGKILLed inside Queue.get() dies holding the queue's
        internal read lock, so a replacement handed the same queue blocks forever on it. Verified on
        2026-08-03 -- the restarted child sat in synchronize.py:95 and the map stopped updating
        permanently while the supervisor still reported it healthy.

        The map itself starts empty in the replacement. That is a real loss and it is the honest
        trade: nothing in the motion path reads back from the map, so the robot keeps driving.
        """
        new_queue = ctx.Queue(maxsize=maxsize)
        remote.rebind(new_queue)
        logger.warning("mapping child restarting with a fresh queue; the map restarts EMPTY")
        return (new_queue, mapper_kwargs)

    child = supervisor.spawn("mapping", mapping_main, queue, mapper_kwargs, scheduling=scheduling)
    child.rebuild = _rebuild
    return remote
