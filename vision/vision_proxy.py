# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Parent-side stand-in for the camera + CV process (stage 4, shadow mode).

Mirrors drivers/sensor_hub_proxy.py deliberately: same shape, same non-negotiable rule --

AGES ARE RECOMPUTED HERE, NEVER FORWARDED. If the child published its own precomputed age, a
frozen child would keep publishing the same small age forever and any future safety-relevant
consumer of this data would fail OPEN against a wedged vision process. The child publishes one raw
`child_ts` per snapshot and every accessor here recomputes age from it at read time, so a stalled or
dead child degrades into "stale", which is a failure mode every consumer already knows how to
refuse (see the age checks pattern in navigation/controller.py's proximity gate).

One thing this proxy does NOT have that SensorHubProxy does: no behavior reads through it yet (see
the vision-process-split plan -- this is the shadow-mode measurement pass). The accessors below
exist so the follow-up behavior-cutover pass has a stable API to migrate onto, and so
test/test_vision_proxy.py can pin the age/staleness contract before anything depends on it live.
"""

from __future__ import annotations

from time import monotonic, sleep
from types import SimpleNamespace
from typing import Any, Dict, List, Optional, Tuple

from config import VISION_FRAME_SLOT_BYTES
from procs.shm_slot import ShmSlot
from robot_logging import get_logger
from vision.vision_proc import (
    CMD_PLACE_KEYFRAME,
    CMD_PLACE_QUERY,
    CMD_RESET_STATS,
    CMD_SET_MODE,
    CMD_SET_OVERLAY,
    CMD_SET_SENSOR_SLOT,
    DEFAULT_VISION_PUBLISH_HZ,
)

logger = get_logger("vision/vision_proxy")


def _open_frame_ring():
    import robosense_py  # type: ignore  # built from robosense/, not a requirements.txt package

    return robosense_py.FrameReader("robosense")


class CameraRingWatch:
    """Whether robosense's camera frame ring has advanced within `max_age_sec`, read in the parent.

    The vision child only consumes that ring. When the ring stops (the camera stalled, robosense is
    restarting it or is down), the child cannot publish, and killing it cannot bring frames back: it
    only resets the Coral on every restart. A ring that cannot be opened counts as not advancing.
    """

    def __init__(self, max_age_sec: float = 5.0, open_ring=_open_frame_ring, clock=monotonic):
        self.max_age_sec = float(max_age_sec)
        self._open_ring = open_ring
        self._clock = clock
        self._reader = None
        self._published: Optional[int] = None
        self._changed_at = clock()

    def advancing(self) -> bool:
        now = self._clock()
        try:
            if self._reader is None:
                self._reader = self._open_ring()
            published = int(self._reader.published())
            if self._reader.heartbeat_age_sec() > 2.0:
                self._reader = None  # writer gone, as RingCamera does: reopen next call
        except Exception:
            self._reader = None  # reopened next call: robosense recreates the ring when it restarts
            published = None
        if published is not None and published != self._published:
            if self._published is not None:
                self._changed_at = now
            self._published = published
        return now - self._changed_at <= self.max_age_sec


def vision_health_check(proxy, ring_watch) -> bool:
    """The supervisor's health check for the vision child: healthy while it publishes, and also while
    the camera ring itself is silent -- then the fault is upstream and restarting the child cannot fix it."""
    if proxy.is_publishing():
        return True
    return not ring_watch.advancing()


def tags_as_objects(tags: List[Dict[str, Any]]) -> List[SimpleNamespace]:
    """Wrap latest_tags()' plain dicts in attribute-accessible objects, matching the shape
    dt_apriltags.Detection exposes (.tag_id, .center, .corners, ...) that behaviors/common.py's
    followAprilTag() and behaviors/relocalize.py already expect. Kept separate from latest_tags()
    itself so that stays a plain dict -- simpler to assert on in tests, and useful as-is for
    anything that just wants the data rather than the legacy object shape."""
    return [SimpleNamespace(**t) for t in tags]


class VisionProxy:
    def __init__(self, cmd_queue, meta_slot_name: str, frame_slot_name: str):
        self._cmd_queue = cmd_queue
        self._meta_slot = ShmSlot(name=meta_slot_name)
        self._frame_slot = ShmSlot(name=frame_slot_name)

        self._req_id = 0
        self._warned_no_data = False
        self._stats_reset_pending = False
        self._last_mode_sent: Optional[str] = None
        self._last_sensor_slot_sent: Optional[str] = None
        self._last_meta: Optional[dict] = None  # newest stable snapshot, for a read that lands mid-write
        self._last_frame: Optional[dict] = None
        self._sensor_slot_name: Optional[str] = None  # wanted attachment, re-sent to a restarted child
        self._last_overlay_sent: Optional[bool] = None
        # Place requests are numbered here, not by _send's command counter, so a result names its request.
        self._place_req = 0
        # Set by build_vision_process() to keep the CREATING shared-memory handles alive for the
        # life of the proxy -- without a reference the segment is unlinked on garbage collection and
        # every reader gets a dead mapping. See the identical note in sensor_hub_proxy.py.
        self._owned_meta_slot: Optional[ShmSlot] = None
        self._owned_frame_slot: Optional[ShmSlot] = None

    # ---- transport -------------------------------------------------------------------------

    def _meta_payload(self) -> Optional[dict]:
        payload = _read_stable(self._meta_slot, self._last_meta)
        if payload is None and not self._warned_no_data:
            self._warned_no_data = True
            logger.warning("no vision data published yet by the vision process")
        self._last_meta = payload
        return payload

    def _send(self, name: str, args=(), kwargs=None) -> None:
        self._req_id += 1
        try:
            self._cmd_queue.put_nowait((name, tuple(args), dict(kwargs or {}), self._req_id))
        except Exception:
            logger.warning("failed to send vision command %s", name, exc_info=True)

    @staticmethod
    def _age_of(payload: Optional[dict]) -> Optional[float]:
        """Age from the payload's OWN timestamp. Never trust an age computed in the child."""
        if not payload:
            return None
        ts = payload.get("child_ts")
        if ts is None:
            return None
        return max(0.0, monotonic() - float(ts))

    def latest_meta_ts(self) -> Optional[float]:
        """Raw `child_ts` of the last-published metadata snapshot -- for freshness-GATING callers
        that need to know whether NEW data has arrived, as distinct from _age_of()'s "how old is
        this". A caller that free-runs faster than this process publishes (e.g. a behavior's
        steering loop once nothing blocks the main loop) must compare consecutive values of this,
        not just re-read latest_tags()/latest_faces()/etc, or it will silently re-act on the exact
        same sample multiple times. See behaviors/apriltag.py's approach-phase freshness gate,
        added 2026-08-09 after hardware evidence: a stale-reissue loop held a constant "far away,
        full speed" assessment across ~8-9 main-loop iterations while the tag's real diameter grew
        151->217 (44%) between two consecutive FRESH readings -- exactly the closing distance that
        produced an observed overshoot.
        """
        payload = self._meta_payload()
        return payload.get("child_ts") if payload else None

    # ---- mode --------------------------------------------------------------------------------

    def set_mode(self, mode: str) -> None:
        """Tell the child which detector(s) to run. Fire-and-forget: a mode switch is not a
        safety-timed operation, unlike e.g. reset_encoder_zero() on the sensor side.

        Deduplicated against the last mode THIS proxy sent, so a behavior can call this every loop
        iteration (the natural place to call it, since it doesn't know when the state was entered)
        without flooding the child's bounded command queue.
        """
        if mode == self._last_mode_sent:
            return
        self._send(CMD_SET_MODE, args=(mode,))
        self._last_mode_sent = mode

    def set_sensor_slot(self, slot_name: str) -> None:
        """Tell the child the name of the i2c child's shared-memory slot, so it can attach as a
        second reader and composite the 8x8 ToF overlay onto the stream. Call once, after the i2c
        process is up -- see robotmain.py. Deduplicated like set_mode(); rebind() re-sends it."""
        self._sensor_slot_name = slot_name
        if slot_name == self._last_sensor_slot_sent:
            return
        self._send(CMD_SET_SENSOR_SLOT, args=(slot_name,))
        self._last_sensor_slot_sent = slot_name

    def set_overlay(self, on: bool) -> None:
        """Toggle the ToF ring overlay on the stream. Deduplicated like set_mode()."""
        on = bool(on)
        if on == self._last_overlay_sent:
            return
        self._send(CMD_SET_OVERLAY, args=(on,))
        self._last_overlay_sent = on

    def latest_mode(self) -> Optional[str]:
        payload = self._meta_payload()
        return payload.get("mode") if payload else None

    def latest_accel(self) -> Dict[str, Any]:
        """{"person": backend, "face": backend} from the child (see vision_proc), or {} before it publishes."""
        payload = self._meta_payload()
        return dict(payload.get("accel") or {}) if payload else {}

    def latest_brightness(self) -> Tuple[Optional[float], Optional[float]]:
        """(mean gray level 0-255, that frame's capture time) or (None, None) before the child publishes."""
        payload = self._meta_payload()
        if not payload or payload.get("brightness") is None:
            return None, None
        return float(payload["brightness"]), float(payload["child_ts"])

    def latest_focus(self) -> Tuple[Optional[float], Optional[float]]:
        """(focus score, that frame's capture time) or (None, None) before the child publishes."""
        payload = self._meta_payload()
        if not payload or payload.get("focus") is None:
            return None, None
        return float(payload["focus"]), float(payload["child_ts"])

    def latest_floor_obstacles(self) -> Optional[Dict[str, Any]]:
        """The newest frame's camera obstacle bases (vision/floor_obstacles.py): {"ts", "w", "h", "bases", "warm",
        "block"}, or None with the detector off."""
        payload = self._meta_payload()
        return payload.get("floor_obstacles") if payload else None

    # ---- place recognition (vision/place_service.py) --------------------------------------------

    def place_keyframe(
        self, pose: tuple, pan_deg: float, after_ts: float, pose_sigma_cm: Optional[float] = None,
    ) -> int:
        """Store a keyframe from the first frame captured at or after `after_ts`, with the pose belief's position sigma
        at that pose; returns the request id."""
        self._place_req += 1
        self._send(CMD_PLACE_KEYFRAME, args=(self._place_req, tuple(pose), float(pan_deg), float(after_ts),
                                             None if pose_sigma_cm is None else float(pose_sigma_cm)))
        return self._place_req

    def place_query(self, after_ts: float, near_xy: Optional[tuple] = None, radius_cm: Optional[float] = None) -> int:
        """Match the first frame at or after `after_ts` against the keyframes (only those within `radius_cm` of
        `near_xy` when given); returns the request id."""
        self._place_req += 1
        self._send(CMD_PLACE_QUERY, args=(self._place_req, float(after_ts), near_xy, radius_cm))
        return self._place_req

    def place_result(self, req_id: int) -> Optional[Dict[str, Any]]:
        """The child's result for request `req_id`, or None while it is pending (or with recognition off)."""
        payload = self._meta_payload()
        place = payload.get("place") if payload else None
        for r in (place or {}).get("results") or []:
            if r.get("req_id") == req_id:
                return r
        return None

    # ---- apriltag ------------------------------------------------------------------------------

    def latest_tags(self) -> List[Dict[str, Any]]:
        payload = self._meta_payload()
        return list(payload.get("tags") or []) if payload else []

    def latest_tags_age_sec(self) -> Optional[float]:
        return self._age_of(self._meta_payload())

    # ---- faces -------------------------------------------------------------------------------

    def latest_faces(self) -> Tuple[List[Any], List[str]]:
        payload = self._meta_payload()
        faces = (payload.get("faces") or {}) if payload else {}
        return list(faces.get("boxes") or []), list(faces.get("names") or [])

    def latest_faces_embedded(self) -> Tuple[List[Any], List[str], List[Any], bool]:
        """latest_faces() plus each box's unit 512-D embedding or None (dlib, frame-edge face) and
        whether the Coral embedder ran, all from one read so they describe the same frame."""
        payload = self._meta_payload()
        faces = (payload.get("faces") or {}) if payload else {}
        boxes = list(faces.get("boxes") or [])
        embeddings = list(faces.get("embeddings") or [])
        if len(embeddings) != len(boxes):
            embeddings = [None] * len(boxes)
        return boxes, list(faces.get("names") or []), embeddings, bool(faces.get("embedder"))

    def latest_faces_age_sec(self) -> Optional[float]:
        return self._age_of(self._meta_payload())

    # ---- security object/person detections ----------------------------------------------------

    def latest_detections(self) -> List[Dict[str, Any]]:
        payload = self._meta_payload()
        return list(payload.get("detections") or []) if payload else []

    def latest_person_clues(self) -> List[Dict[str, Any]]:
        """People the detector scored under the person bar on the latest frame (vision/persondetect.py
        detect_targets_and_clues): hints for a lost-person search, never a person."""
        payload = self._meta_payload()
        return list(payload.get("person_clues") or []) if payload else []

    def latest_detections_age_sec(self) -> Optional[float]:
        return self._age_of(self._meta_payload())

    def latest_person_check(self) -> Optional[Dict[str, Any]]:
        """The newest frame the person detector ran on, {"ts", "w", "h", "detections"}, or None if it has
        not run since the vision child started. `ts` is the frame's capture instant (monotonic), so a
        caller compares it with the last one it handled to see a new pass. See mapping/person_map.py."""
        payload = self._meta_payload()
        check = payload.get("person_check") if payload else None
        return dict(check) if check else None

    def latest_tag_check(self) -> Optional[Dict[str, Any]]:
        """The newest frame the AprilTag detector ran on, {"ts", "tags"} (tags as latest_tags()), or None. `ts` is
        the capture instant (monotonic); a new ts with no tags means "looked, saw none". mapping/tag_passive_fix.py."""
        payload = self._meta_payload()
        check = payload.get("tag_check") if payload else None
        return dict(check) if check else None

    # ---- line-follow -----------------------------------------------------------------------

    def latest_line_result(self) -> Optional[List[float]]:
        payload = self._meta_payload()
        return payload.get("line_result") if payload else None

    def latest_line_result_age_sec(self) -> Optional[float]:
        return self._age_of(self._meta_payload())

    # ---- stream frame ----------------------------------------------------------------------

    def latest_frame_jpeg(self) -> Optional[bytes]:
        payload = self._frame_payload()
        return payload.get("jpeg") if payload else None

    def latest_frame_age_sec(self) -> Optional[float]:
        return self._age_of(self._frame_payload())

    def _frame_payload(self) -> Optional[dict]:
        self._last_frame = _read_stable(self._frame_slot, self._last_frame)
        return self._last_frame

    # ---- measurement harness -----------------------------------------------------------------

    def vision_rate_stats(self, name: str, reset: bool = False) -> Optional[dict]:
        """One tracker's windowed stats (capture/apriltag/face/person/line/encode/frame).

        Mirrors SensorHubProxy._stat(): `reset` closes the measurement window in the CHILD, so only
        the first caller in a reporting period should pass it, exactly like the i2c telemetry line's
        `i2c_rate_stats(reset=True)` convention.
        """
        payload = self._meta_payload()
        if reset and not self._stats_reset_pending:
            self._stats_reset_pending = True
            self._send(CMD_RESET_STATS)
        if not payload:
            return None
        return (payload.get("stats") or {}).get(name)

    def all_rate_stats(self, reset: bool = False) -> Dict[str, Any]:
        """Read a complete reporting window, closing it when requested."""
        payload = self._meta_payload()
        stats = dict(payload.get("stats") or {}) if payload else {}
        if reset and not self._stats_reset_pending:
            self._stats_reset_pending = True
            self._send(CMD_RESET_STATS)
        if reset:
            # Unlike vision_rate_stats(), this consumes every tracker in one call.
            # Re-arm here so the next telemetry window also resets the child; otherwise
            # one startup pause remains the reported maximum for the process lifetime.
            self._window_done()
        return stats

    def _window_done(self) -> None:
        self._stats_reset_pending = False

    # ---- lifecycle -------------------------------------------------------------------------

    def is_publishing(self, max_age_sec: float = 5.0) -> bool:
        """True if the child has published recently. The supervisor's functional health check."""
        payload = self._meta_payload()
        if not payload:
            return False
        ts = payload.get("child_ts")
        if ts is None:
            return False
        return (monotonic() - float(ts)) <= max_age_sec

    def wait_for_data(self, timeout_sec: float = 10.0) -> bool:
        """Block until the child has published once. Camera init is fast (no calibration delay
        like the IMU's ~10s bias pay), so this timeout is much shorter than the i2c proxy's."""
        deadline = monotonic() + timeout_sec
        while monotonic() < deadline:
            if self._meta_payload() is not None:
                return True
            sleep(0.1)
        logger.error("vision process published nothing within %.0fs -- camera may be unavailable", timeout_sec)
        return False

    def stop(self) -> None:
        for slot in (self._meta_slot, self._frame_slot):
            try:
                slot.close()
            except Exception:
                pass

    def rebind(self, cmd_queue, meta_slot: "ShmSlot | None" = None, frame_slot: "ShmSlot | None" = None) -> None:
        """Point at a replacement child's queue (and slots) after a restart."""
        self._cmd_queue = cmd_queue
        if meta_slot is not None:
            old = self._owned_meta_slot
            self._meta_slot = meta_slot
            self._owned_meta_slot = meta_slot
            if old is not None and old is not meta_slot:
                try:
                    old.close()
                except Exception:
                    pass
        if frame_slot is not None:
            old_f = self._owned_frame_slot
            self._frame_slot = frame_slot
            self._owned_frame_slot = frame_slot
            if old_f is not None and old_f is not frame_slot:
                try:
                    old_f.close()
                except Exception:
                    pass
        self._stats_reset_pending = False
        self._warned_no_data = False
        # The replacement child starts at MODE_ALL (its own default), not whatever mode the old one
        # was last told -- forgetting this would make the next set_mode() call a silent no-op
        # against a child that never actually got the command. Same reasoning for the sensor slot
        # attachment and the overlay toggle: the replacement starts unattached and overlay off.
        self._last_meta = self._last_frame = None  # the old child's snapshots are not the new slots'
        self._last_mode_sent = None
        self._last_sensor_slot_sent = None
        self._last_overlay_sent = None
        # Unlike mode and overlay, nobody calls set_sensor_slot() again after startup, so re-send it here:
        # 2026-10-27 a watchdog-restarted child ran unattached for hours (no ToF overlay).
        if self._sensor_slot_name:
            self.set_sensor_slot(self._sensor_slot_name)


def _read_stable(slot: ShmSlot, last: Optional[dict]) -> Optional[dict]:
    """slot.read(), or `last` when the read gave up mid-write: ShmSlot.read() retries 8 times without
    waiting, so a read that lands while the child is writing a snapshot comes back None although the
    child is fine (2026-10-28: follow-me quit "camera unavailable" with vision at 8.3 Hz). `last` is the
    newest stable snapshot then, and its own child_ts still ages it honestly -- a stopped child reads stale."""
    return slot.read_stable(last)


def build_vision_process(
    supervisor,
    *,
    scheduling=None,
    publish_hz: float = DEFAULT_VISION_PUBLISH_HZ,
    security_targets: tuple = ("person", "dog"),
    capture_rt_priority=None,
) -> VisionProxy:
    """Spawn the vision child and return a VisionProxy standing in for it.

    The shared-memory slots are created HERE, in the parent, so their lifetime is the parent's: if
    the child dies and the supervisor restarts it, the replacement attaches to the same slots and
    consumers keep reading without being rebuilt. Mirrors build_i2c_process() in
    drivers/sensor_hub_proxy.py exactly.
    """
    import multiprocessing as mp

    from vision.vision_proc import vision_main

    ctx = mp.get_context("spawn")
    cmd_queue = ctx.Queue(maxsize=64)
    meta_slot = ShmSlot(create=True)
    frame_slot = ShmSlot(create=True, size=VISION_FRAME_SLOT_BYTES)

    child = supervisor.spawn(
        "vision",
        vision_main,
        cmd_queue,
        meta_slot.name,
        frame_slot.name,
        publish_hz,
        security_targets,
        capture_rt_priority,
        scheduling=scheduling,
    )
    proxy = VisionProxy(cmd_queue, meta_slot.name, frame_slot.name)
    proxy._owned_meta_slot = meta_slot
    proxy._owned_frame_slot = frame_slot

    def _rebuild():
        # Fresh queue AND fresh slots for the replacement child -- same reasoning as
        # build_i2c_process()'s _rebuild: a child killed mid-Queue.get() dies holding the internal
        # read lock and deadlocks the replacement, and reusing a slot NAME risks the 2026-08-03
        # unlink-race class of bug (see sensor_hub_proxy.py's _rebuild docstring). Recreating both
        # costs a few hundred KB and removes the whole failure class.
        new_cmd = ctx.Queue(maxsize=64)
        new_meta = ShmSlot(create=True)
        new_frame = ShmSlot(create=True, size=VISION_FRAME_SLOT_BYTES)
        proxy.rebind(new_cmd, meta_slot=new_meta, frame_slot=new_frame)
        logger.warning("vision child restarting with fresh queue + slots; stream/metadata stale until it publishes")
        return (
            new_cmd,
            new_meta.name,
            new_frame.name,
            publish_hz,
            security_targets,
            capture_rt_priority,
        )

    child.rebuild = _rebuild
    # Functional liveness, not just process liveness -- catches a child that is alive but wedged
    # (e.g. stuck inside a capture call), exactly like the i2c child's health_check.
    # A child that is not publishing is only restarted while the camera ring is still delivering frames.
    ring_watch = CameraRingWatch()
    child.health_check = lambda: vision_health_check(proxy, ring_watch)
    return proxy
