# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Camera + CV in its own process (stage 4, see AGENTS.md "no stage 4" and the 2026-08-07
vision-process-split plan).

WHY THIS IS DIFFERENT FROM THE "no stage 4" OBJECTION
-------------------------------------------------------
AGENTS.md correctly rejected a vision process built around full frames crossing the boundary: a
raw 640x480 XRGB8888 frame is ~1.2MB, does not fit the sensor slot's default size, and every
behavior needs a detect-then-drive decision, so a synchronous request/response over that boundary
would only add latency to a path that cannot tolerate it.

This process does not do that. It publishes only small detection METADATA (tag poses, face
names/boxes, object detections, a line-follow steering pair) through the exact same latest-value
seqlock pattern already proven for sensors (procs/shm_slot.py) -- a few KB, same size class the slot
was built for. Streaming frames are also published, but pre-encoded as JPEG bytes (~30-80KB), which
also fits the default slot without resizing it. Nothing that crosses the boundary is a raw frame.

WHY MODE DEFAULTS TO "ALL"
---------------------------
Every camera-dependent behavior now narrows the mode via CMD_SET_MODE as soon as it runs (see
behaviors/apriltag.py, security.py, tracking.py). MODE_ALL is only the STARTUP default, for the
window before any behavior has run yet -- running every detector there is what let the shadow-mode
measurement pass answer the open question from the vision-fps investigation: real per-detector cost
on THIS hardware, which the codebase had never measured before. MODE_SECURITY runs face AND
person/object detection (not just person) because behaviors/security.py alerts on both.

WHY HEAVY IMPORTS ARE DEFERRED INTO vision_main()
---------------------------------------------------
Hardware imports stay deferred: dt_apriltags, face_recognition (dlib)
and native bindings are heavy/hardware-adjacent, and keeping them out of module scope means this module's
constants (CMD_*, MODE_*) can be imported by vision_proxy.py and by dependency-free unit tests on a
dev box with none of that installed.
"""

from __future__ import annotations

import threading
from time import monotonic, perf_counter, sleep
from typing import Any, Dict, List, Optional

from drivers.rate_stats import RateTracker
from robot_logging import get_logger

logger = get_logger("vision/vision_proc")

# Commands the parent may send.
CMD_SET_MODE = "set_mode"
# The native source is named "robosense:<prefix>" after the hub is attached.
CMD_SET_SENSOR_SLOT = "set_sensor_slot"
ROBOSENSE_SENSOR_SOURCE = "robosense:"
CMD_SET_OVERLAY = "set_overlay"
# Place recognition (vision/place_service.py): keyframe and query requests from the parent, results in the
# metadata under "place". Only with config.PLACE_RECOG_ENABLE.
CMD_PLACE_KEYFRAME = "place_keyframe"
CMD_PLACE_QUERY = "place_query"
CMD_RESET_STATS = "__reset_stats__"
CMD_STOP = "__stop__"

MODE_IDLE = "idle"
MODE_LINE = "line"
MODE_FACE = "face"
MODE_APRILTAG = "apriltag"
MODE_SECURITY = "security"
MODE_PERSON = "person"  # person/object detection only (behaviors/halloween.py), no dlib face pass
# Idle watching (config.VISION_IDLE_WATCH): face + person like security, but only while the Coral runs
# both detectors; otherwise it is MODE_IDLE.
MODE_WATCH = "watch"
MODE_ALL = "all"  # shadow-mode default -- see module docstring

DEFAULT_VISION_PUBLISH_HZ = 10.0



class _DistanceArraySource:
    """Read the daemon's published 8x8 stream."""

    def __init__(self, name: str):
        if not name.startswith(ROBOSENSE_SENSOR_SOURCE):
            raise ValueError(f"unsupported sensor source: {name!r}")
        import robosense_py  # type: ignore

        self._rs = robosense_py
        self._prefix = name[len(ROBOSENSE_SENSOR_SOURCE):]

    def read(self) -> Optional[dict]:
        return self._rs.latest("distance_array", self._prefix)

def _tag_to_dict(tag) -> Dict[str, Any]:
    """dt_apriltags Detection objects are C-extension types; convert to a plain dict before
    pickling so the metadata slot never depends on that package being importable on the read side.

    `range_cm`/`bearing_deg` are populated by the caller when pose estimation succeeded (see
    `measured_observation_from_pose_t` in mapping/tag_map.py) -- None here just means "no pose
    estimate for this tag," same shape either way so downstream consumers (tags_as_objects()) don't
    need to special-case a missing key.

    `pose_err` is dt_apriltags' own reprojection error for the pose solve (lower is better) --
    not yet used to gate anything (2026-09-14: instrumentation-only, see AGENTS.md's AprilTag
    map-marking section), just carried through so a real distribution of good-vs-bad values can
    be measured on this camera before a threshold is picked."""
    fam = getattr(tag, "tag_family", b"")
    if isinstance(fam, (bytes, bytearray)):
        fam = fam.decode(errors="ignore")
    center = getattr(tag, "center", None)
    return {
        "tag_id": int(tag.tag_id),
        "tag_family": fam,
        "center": [float(c) for c in center] if center is not None else None,
        "corners": [[float(x), float(y)] for x, y in tag.corners],
        "decision_margin": float(getattr(tag, "decision_margin", 0.0)),
        "hamming": int(getattr(tag, "hamming", -1)),
        "range_cm": None,
        "bearing_deg": None,
        "normal_bearing_deg": None,
        "pose_err": None,
    }


def _collect_stats(trackers: Dict[str, RateTracker], reset: bool) -> Dict[str, Any]:
    return {name: tracker.stats(reset=reset) for name, tracker in trackers.items()}


class _LatestBundle:
    """Thread-safe single-slot handoff between the capture thread and the detector loop.

    TIMEBASE_PLAN.md Step 2: capture must not wait behind detection, so it runs on its own thread
    and always overwrites this slot; the detector loop always reads whatever is newest. Same
    "always want the newest sample, never a queue" discipline procs/shm_slot.py uses across a
    process boundary -- this is the in-process equivalent, so a plain lock-protected reference is
    enough (no seqlock needed: there's no reader-vs-writer race to avoid across address spaces).
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._bundle: Optional[Any] = None

    def put(self, bundle) -> None:
        with self._lock:
            self._bundle = bundle

    def get(self):
        with self._lock:
            return self._bundle


def _run_capture_loop(
    picam, holder: "_LatestBundle", stop_event, capture_tracker: RateTracker, rt_priority: Optional[int]
):
    """Runs on its own thread for the whole life of the vision process. `capture_bundle_if_due()` blocks
    on the camera (never busy-spins), which is exactly the precondition procs/sched.py requires
    before a loop may safely run at SCHED_FIFO -- see that module's docstring.
    """
    from procs import sched as proc_sched
    from vision.pipeline import capture_bundle_if_due

    proc_sched.set_current_thread_policy(rt_priority=rt_priority, label="vision-capture")

    # The daemon camera runs at its configured rate; keep only ~VIDEO_STREAM_FPS
    # of them so the undistort + colour conversions run at the stream rate, not the sensor rate.
    from config import VIDEO_STREAM_FPS

    min_interval_s = 0.95 / max(VIDEO_STREAM_FPS, 0.1)
    last_ts: Optional[float] = None
    while not stop_event.is_set():
        t0 = perf_counter()
        try:
            bundle = capture_bundle_if_due(picam, min_interval_s=min_interval_s, last_ts=last_ts)
        except Exception:
            logger.error("vision process: capture failed", exc_info=True)
            sleep(0.1)
            continue
        if bundle is None:
            continue
        now = bundle.ts
        capture_tracker.record(dt=(now - last_ts) if last_ts is not None else None, dur=perf_counter() - t0)
        last_ts = now
        holder.put(bundle)


def vision_main(
    cmd_queue,
    meta_slot_name: str,
    frame_slot_name: str,
    publish_hz: float = DEFAULT_VISION_PUBLISH_HZ,
    security_targets: tuple = ("person", "dog"),
    capture_rt_priority: Optional[int] = None,
) -> None:
    """Child entry point: own the camera, run CV, publish metadata + stream frames."""

    import cv2

    from config import (
        CAMERA_OBSTACLE_ENABLE,
        OBJECT_LABELS,
        PERSON_CLUE_MIN_SCORE,
        PERSON_MAP_CPU_HZ,
        PERSON_MAP_CPU_SKIP_MODES,
        PERSON_MAP_ENABLE,
        PLACE_RECOG_ENABLE,
        TAG_PASSIVE_FIX_ENABLE,
        TAG_PASSIVE_FIX_SCAN_HZ,
        VIDEO_STREAM_JPEG_QUALITY,
        VIDEO_STREAM_MAX_WIDTH,
    )
    from mapping import tag_map as tag_map_mod
    from mapping.camera_overlay import (
        draw_camera_status_overlay,
        draw_distance_array_overlay,
    )
    from procs.shm_slot import ShmSlot
    from vision import appearance, edgetpu, facedetect, persondetect, robotcamera
    from vision import apriltag as apriltag_mod
    from vision.pipeline import crop_gray
    from vision.stream_encoding import encode_stream_jpeg

    picam = robotcamera.roboCamInit()
    if not robotcamera.camera_available(picam):
        # Publish nothing rather than crash-loop: is_publishing() will correctly read "never
        # published" and the supervisor's health check will restart this child on its own schedule,
        # same failure mode as any other camera-init failure already handled elsewhere.
        logger.error("vision process: camera unavailable -- publishing nothing until restarted")

    at_detector = apriltag_mod.Init()
    persondetect.init()  # pay the TFLite cold-start cost here, not inside the first timed sample
    facedetect.init()  # same for the face finder (Coral or dlib HOG); logs which one it got

    meta_slot = ShmSlot(name=meta_slot_name)
    frame_slot = ShmSlot(name=frame_slot_name)

    state: Dict[str, Any] = {
        "mode": MODE_ALL,
        "running": True,
        "ack_id": 0,
        "reset_stats": False,
        "sensor_slot_name": None,
        "overlay_on": False,
        # The newest frame the person detector ran on, for mapping/person_map.py: {"ts", "w", "h",
        # "detections"}. Kept and republished until the next run, so a reader polling slower than
        # VISION_PUBLISH_HZ still sees every throttled CPU pass. ts tells "ran, saw nobody" (empty list,
        # new ts) from "did not run this frame".
        "person_check": None,
        "person_check_mono": 0.0,
        # The newest frame the AprilTag detector ran on, {"ts", "tags"}, same idea (mapping/tag_passive_fix.py).
        "tag_check": None,
        "tag_check_mono": 0.0,
    }
    # Attach to the native ToF stream in the reader loop after its source name arrives.
    sensor_slot: Optional[_DistanceArraySource] = None
    facing_rejects = {"n": 0, "logged": 0.0}
    attached_sensor_slot_name: Optional[str] = None

    trackers: Dict[str, RateTracker] = {
        # TIMEBASE_PLAN.md Step 2: capture now runs on its own thread at the camera's native
        # cadence, decoupled from publish_hz -- "late" only fires on a SLOWER-than-nominal gap, so
        # labelling it with publish_hz's (slower) nominal period cannot spuriously flag a healthy,
        # faster real rate; it's kept only so an actually-stalled capture thread still alarms.
        "capture": RateTracker("capture", nominal_hz=publish_hz),
        "apriltag": RateTracker("apriltag", nominal_hz=publish_hz),
        "face": RateTracker("face", nominal_hz=publish_hz),
        "person": RateTracker("person", nominal_hz=publish_hz),
        "line": RateTracker("line", nominal_hz=publish_hz),
        "floor": RateTracker("floor", nominal_hz=publish_hz),
        "encode": RateTracker("encode", nominal_hz=publish_hz),
        # Detector-loop cadence: how often the main loop finishes processing a bundle, which is
        # now decoupled from capture -- see the module docstring's stale-bundle-skip discussion.
        "frame": RateTracker("frame", nominal_hz=publish_hz),
    }

    place_service = None  # set once the frame buffer exists, below; the command thread only reads it

    def _serve_commands() -> None:
        while state["running"]:
            try:
                item = cmd_queue.get(timeout=0.5)
            except Exception:
                continue
            if item is None or item == CMD_STOP:
                state["running"] = False
                return
            try:
                name, args, kwargs, req_id = item
            except Exception:
                logger.warning("vision process: malformed command %r", item)
                continue
            try:
                if name == CMD_SET_MODE:
                    mode = args[0] if args else kwargs.get("mode", MODE_ALL)
                    state["mode"] = mode
                    logger.info("vision process: mode -> %s", mode)
                elif name == CMD_SET_SENSOR_SLOT:
                    slot_name = args[0] if args else kwargs.get("slot_name")
                    state["sensor_slot_name"] = slot_name
                    logger.info("vision process: sensor slot -> %s", slot_name)
                elif name == CMD_SET_OVERLAY:
                    on = args[0] if args else kwargs.get("on", False)
                    state["overlay_on"] = bool(on)
                    logger.info("vision process: tof overlay -> %s", state["overlay_on"])
                elif name in (CMD_PLACE_KEYFRAME, CMD_PLACE_QUERY):
                    if place_service is None:
                        logger.warning("vision process: %s ignored, PLACE_RECOG_ENABLE is off", name)
                    elif name == CMD_PLACE_KEYFRAME:
                        place_service.keyframe(*args)
                    else:
                        place_service.query(*args)
                elif name == CMD_RESET_STATS:
                    state["reset_stats"] = True
                else:
                    logger.warning("vision process: unknown command %r", name)
            except Exception:
                logger.error("vision process: command %s failed", name, exc_info=True)
            if req_id is not None:
                state["ack_id"] = max(state["ack_id"], req_id)

    threading.Thread(target=_serve_commands, daemon=True, name="vision-commands").start()

    # TIMEBASE_PLAN.md Step 2: capture runs on its own SCHED_FIFO thread so a slow detector pass
    # (face detection: up to ~650ms, AGENTS.md) can never delay the NEXT capture -- see
    # _run_capture_loop's docstring. Only started if the camera actually came up; picam stays None
    # otherwise and the main loop below keeps its existing "publish nothing" behaviour.
    latest_bundle = _LatestBundle()
    floor_detector = None
    if CAMERA_OBSTACLE_ENABLE:
        from vision.floor_obstacles import FloorObstacleDetector, floor_visible

        floor_detector = FloorObstacleDetector()
    if PLACE_RECOG_ENABLE:
        from vision.place_service import PlaceService

        place_service = PlaceService(
            latest_bundle.get,
            get_distance_array=lambda: sensor_slot.read() if sensor_slot is not None else None,
        ).start()
    capture_stop = threading.Event()
    if picam is not None:
        threading.Thread(
            target=_run_capture_loop,
            args=(picam, latest_bundle, capture_stop, trackers["capture"], capture_rt_priority),
            daemon=True,
            name="vision-capture",
        ).start()

    logger.info("vision process ready: publishing at up to %.1f Hz, mode=%s", publish_hz, state["mode"])
    logger.info("web stream JPEG: max width=%d (0=native), quality=%d",
                VIDEO_STREAM_MAX_WIDTH, VIDEO_STREAM_JPEG_QUALITY)
    min_period = 1.0 / max(1e-6, publish_hz)
    last_frame_ts: Optional[float] = None
    last_processed_bundle_ts: Optional[float] = None
    fps_ema: Optional[float] = None

    while state["running"]:
        loop_start = perf_counter()

        if picam is None:
            sleep(0.5)
            continue

        bundle = latest_bundle.get()
        if bundle is None:
            # Capture thread hasn't produced a first frame yet (startup) or the camera is down.
            sleep(0.05)
            continue
        if bundle.ts == last_processed_bundle_ts:
            # Nothing new since last pass -- avoid re-running detectors on a stale frame, the same
            # "stale-data reissue" class of bug AGENTS.md already documents and fixed once for
            # vision_proxy consumers (comparing timestamps rather than trusting "a call happened").
            sleep(0.01)
            continue
        last_processed_bundle_ts = bundle.ts

        now = monotonic()
        if last_frame_ts is not None:
            trackers["frame"].record(dt=now - last_frame_ts)
            inst_fps = 1.0 / max(now - last_frame_ts, 1e-3)
            fps_ema = inst_fps if fps_ema is None else 0.8 * fps_ema + 0.2 * inst_fps
        last_frame_ts = now

        mode = state["mode"]
        if mode == MODE_WATCH:
            on_coral = (
                persondetect.backend() == edgetpu.BACKEND_CORAL
                and facedetect.init() == edgetpu.BACKEND_CORAL
            )
            if not on_coral:
                if not state.get("watch_refused"):
                    state["watch_refused"] = True
                    logger.info("vision process: watch mode needs the Coral for person and faces -- idling instead")
                mode = MODE_IDLE

        tags_meta: List[Dict[str, Any]] = []
        faces_meta: Dict[str, Any] = {"boxes": [], "names": [], "embeddings": [], "embedder": False}
        detections_meta: List[Dict[str, Any]] = []
        clues_meta: List[Dict[str, Any]] = []  # people under the bar: lost-person search hints only
        line_meta: Optional[List[float]] = None
        annotated = bundle.bgr.copy()

        run_tags = mode in (MODE_APRILTAG, MODE_ALL)
        if (
            not run_tags and TAG_PASSIVE_FIX_ENABLE and mode in (MODE_WATCH, MODE_IDLE)
            and now - state["tag_check_mono"] >= 1.0 / TAG_PASSIVE_FIX_SCAN_HZ
        ):
            run_tags = True  # idle: a few scans a second for passive tag fixes (mapping/tag_passive_fix.py)
        if run_tags:
            t0 = perf_counter()
            try:
                # estimate_tag_pose=True (via detect_with_pose_default) so range_cm/bearing_deg
                # can be published below -- Find() (no pose) is still used by other, non-mapping
                # apriltag consumers that don't need the extra pose-solve cost. See
                # detect_with_pose_default's docstring for why this can't reuse detect_with_pose,
                # which is scoped to tags already known in TAG_SIZES_CM.
                tags = tag_map_mod.detect_with_pose_default(at_detector, bundle.gray)
                tags_meta = []
                for t in tags:
                    d = _tag_to_dict(t)
                    pose_err = getattr(t, "pose_err", None)
                    if pose_err is not None:
                        d["pose_err"] = float(pose_err)
                    pose_t = getattr(t, "pose_t", None)
                    if pose_t is not None:
                        # pan_offset_deg=0.0: this process has no synchronous access to the live
                        # servo pan angle (servo hardware belongs to the daemon) -- the parent
                        # applies the correction at consume time. See behaviors/map_space.py.
                        range_cm, bearing_deg = tag_map_mod.measured_observation_from_pose_t(
                            pose_t, int(t.tag_id), pan_offset_deg=0.0
                        )
                        # Solved at the default size; a tag with its own TAG_SIZES_CM entry (the dock's) is rescaled.
                        d["range_cm"] = tag_map_mod.range_for_tag_size(range_cm, int(t.tag_id))
                        d["bearing_deg"] = bearing_deg
                    pose_R = getattr(t, "pose_R", None)
                    if pose_R is not None and pose_t is not None and not tag_map_mod.tag_faces_camera(pose_R, pose_t):
                        # A wrong orientation from the pose solve: the tag would face away from the camera.
                        # Publish the sighting without a normal, so nothing solves a heading from it.
                        facing_rejects["n"] += 1
                        if now - facing_rejects["logged"] >= 5.0:
                            logger.warning(
                                "apriltag: tag %d pose solve faces away from the camera (%d since last log), normal "
                                "dropped: range %.1f cm bearing %+.1f deg pose_err %s pose_R %s pose_t %s",
                                int(t.tag_id), facing_rejects["n"], d.get("range_cm", -1.0), d.get("bearing_deg", 0.0),
                                pose_err, [[round(float(v), 3) for v in row] for row in pose_R],
                                [round(float(v[0] if hasattr(v, "__len__") else v), 4) for v in pose_t],
                            )
                            facing_rejects.update(n=0, logged=now)
                        pose_R = None
                    if pose_R is not None:
                        # Same pan_offset_deg=0.0 deferral as range_cm/bearing_deg above -- the
                        # consumer applies the live pan correction (Workstream B step 1/2, see
                        # mapping/tag_map.py::tag_normal_bearing_from_pose_R).
                        d["normal_bearing_deg"] = tag_map_mod.tag_normal_bearing_from_pose_R(
                            pose_R, pan_offset_deg=0.0
                        )
                    tags_meta.append(d)
                rgb_annotated = apriltag_mod.Overlay(tags, cv2.cvtColor(annotated, cv2.COLOR_BGR2RGB))
                annotated = cv2.cvtColor(rgb_annotated, cv2.COLOR_RGB2BGR)
                state["tag_check"] = {"ts": bundle.ts, "tags": tags_meta}
            except Exception:
                logger.error("vision process: apriltag detect failed", exc_info=True)
            state["tag_check_mono"] = now
            trackers["apriltag"].record(dur=perf_counter() - t0)

        if mode in (MODE_FACE, MODE_SECURITY, MODE_WATCH, MODE_ALL):
            # MODE_SECURITY runs face detection too, not just person/object: behaviors/security.py
            # alerts on both a recognized/unrecognized face AND a detected person/dog, so it needs
            # both streams. Mode names describe the BEHAVIOR that consumes them, not a 1:1 mapping
            # to a single detector.
            t0 = perf_counter()
            try:
                boxes, names, embeddings = facedetect.detect_faces_embedded(bundle.rgb)
                # embeddings: follow-face's lock on one face (behaviors/face_lock.py), ~2 KB a face
                faces_meta = {"boxes": boxes, "names": names, "embeddings": embeddings,
                              "embedder": facedetect.has_embedder()}
                annotated = facedetect.overlayBoxesNames(annotated, boxes, names)
            except Exception:
                logger.error("vision process: face detect failed", exc_info=True)
            trackers["face"].record(dur=perf_counter() - t0)

        run_person = mode in (MODE_SECURITY, MODE_PERSON, MODE_WATCH, MODE_ALL)
        if not run_person and PERSON_MAP_ENABLE:
            # Person map: detector in every other mode too -- every frame on the Coral, throttled on
            # the CPU (config.PERSON_MAP_CPU_HZ; line follow skips it, a ~150 ms stall costs steering).
            if persondetect.backend() == edgetpu.BACKEND_CORAL:
                run_person = True
            elif (
                PERSON_MAP_CPU_HZ > 0
                and mode not in PERSON_MAP_CPU_SKIP_MODES
                and now - state["person_check_mono"] >= 1.0 / PERSON_MAP_CPU_HZ
            ):
                run_person = True

        if run_person:
            t0 = perf_counter()
            try:
                found, clues_meta = persondetect.detect_targets_and_clues(
                    bundle.rgb, targets=tuple(security_targets) + tuple(OBJECT_LABELS),
                    clue_min_score=PERSON_CLUE_MIN_SCORE,
                )
                # Household objects ride on the same pass (config.OBJECT_LABELS: landmarks, session marks, seen
                # only; mapping/person_map.py); behaviours only see their targets.
                detections_meta = [d for d in found if d["label"] in security_targets]
                objects_meta = [d for d in found if d["label"] not in security_targets]
                appearance.add_signatures(bundle.gray, detections_meta)  # the chase lock's fingerprint
                appearance.add_signatures(bundle.gray, clues_meta)
                annotated = persondetect.overlay_clues(annotated, clues_meta)
                annotated = persondetect.overlay_detections(annotated, objects_meta, persondetect.OBJECT_COLOR)
                annotated = persondetect.overlay_detections(annotated, detections_meta)
                h, w = bundle.rgb.shape[:2]
                state["person_check"] = {
                    "ts": bundle.ts, "w": int(w), "h": int(h), "detections": detections_meta, "objects": objects_meta,
                }
            except Exception:
                logger.error("vision process: person detect failed", exc_info=True)
            state["person_check_mono"] = now
            trackers["person"].record(dur=perf_counter() - t0)
        elif state["person_check"] is not None and PERSON_MAP_CPU_HZ > 0 and (
            now - state["person_check_mono"] <= 1.5 / PERSON_MAP_CPU_HZ
        ):
            # Throttled CPU pass: keep the last boxes on the stream until the next run, or they show on
            # ~1 frame in 8 and are invisible. Drawing only -- detections_meta stays empty for this frame.
            try:
                annotated = persondetect.overlay_detections(annotated, state["person_check"]["detections"])
            except Exception:
                logger.error("vision process: person overlay failed", exc_info=True)

        floor_meta = None
        if floor_detector is not None and mode != MODE_LINE:  # line follow tilts the head at the floor itself
            t0 = perf_counter()
            try:
                tof = sensor_slot.read() if sensor_slot is not None else None
                found_bases = floor_detector.detect(bundle.gray, floor_visible=floor_visible(tof))
                h, w = bundle.gray.shape[:2]
                floor_meta = {"ts": bundle.ts, "w": int(w), "h": int(h), **found_bases}
                for u, v, _edge in found_bases["bases"]:
                    cv2.line(annotated, (int(u) - 6, int(v)), (int(u) + 6, int(v)), (0, 0, 255), 2)
            except Exception:
                logger.error("vision process: floor obstacle detect failed", exc_info=True)
            trackers["floor"].record(dur=perf_counter() - t0)

        if mode in (MODE_LINE, MODE_ALL):
            t0 = perf_counter()
            try:
                line_result, _ = robotcamera.findLineBW(crop_gray(bundle.gray))
                line_meta = [float(line_result[0]), float(line_result[1])]
            except Exception:
                logger.error("vision process: line detect failed", exc_info=True)
            trackers["line"].record(dur=perf_counter() - t0)

        wanted_slot_name = state["sensor_slot_name"]
        if wanted_slot_name and wanted_slot_name != attached_sensor_slot_name:
            try:
                sensor_slot = _DistanceArraySource(wanted_slot_name)
                attached_sensor_slot_name = wanted_slot_name
                logger.info("vision process: attached to sensor slot %s for ToF overlay", wanted_slot_name)
            except Exception:
                logger.error("vision process: could not attach to sensor slot %s", wanted_slot_name, exc_info=True)
                sensor_slot = None

        if state["overlay_on"] and sensor_slot is not None:
            # Purely cosmetic (a stream annotation), so this deliberately skips the age-recompute
            # discipline drivers/sensor_hub_proxy.py requires for anything safety-relevant -- a
            # stale or missing frame here just means one video frame without the heatmap, not a
            # motion decision made on bad data.
            try:
                distance_array = sensor_slot.read()
                if distance_array:
                    annotated = draw_distance_array_overlay(annotated, distance_array)
            except Exception:
                logger.error("vision process: tof overlay failed", exc_info=True)

        annotated = draw_camera_status_overlay(annotated, fps_ema, bundle.exposure_us, bundle.analogue_gain)

        t0 = perf_counter()
        jpeg_bytes: Optional[bytes] = None
        try:
            jpeg_bytes = encode_stream_jpeg(annotated)
        except Exception:
            logger.error("vision process: jpeg encode failed", exc_info=True)
        trackers["encode"].record(dur=perf_counter() - t0)

        # TIMEBASE_PLAN.md Step 2 (Gap A): child_ts is now the frame's real capture instant
        # (bundle.ts, kernel-sourced where available -- see vision/pipeline.py), not the moment
        # publishing happened. vision_proxy.py's age accessors (_age_of()) compute
        # monotonic() - child_ts, so every consumer's reported "age" now includes true
        # capture-to-read latency (detection + encode + however long before it's read) instead of
        # understating it by exactly that amount. Deliberate and correct -- that's what Gap A is
        # for -- but worth knowing: behaviors/map_space.py compares latest_tags_age_sec() against
        # MARK_TAG_STALE_SEC (0.5s); real added latency here is on the order of apriltag detection
        # (~22 ms on robot2, README §1.0) + encode (~2 ms), comfortably inside that margin, not a reason
        # to retune it reflexively.
        publish_ts = bundle.ts
        do_reset = bool(state["reset_stats"])
        stats = _collect_stats(trackers, reset=do_reset)
        if do_reset:
            state["reset_stats"] = False
        try:
            # Mean gray level 0-255 on a 1-in-8 grid: the IR lights' dark check (drivers/ir_lights.py).
            brightness = float(bundle.gray[::8, ::8].mean())
        except Exception:
            brightness = None
        try:
            # Variance of the Laplacian over the middle half of the frame: the lens focus score the web
            # page's Focus readout shows (higher = sharper; only comparable on an unchanged scene).
            g = bundle.gray
            h, w = g.shape[:2]
            focus = float(cv2.Laplacian(g[h // 4 : 3 * h // 4, w // 4 : 3 * w // 4], cv2.CV_64F).var())
        except Exception:
            focus = None

        meta_slot.publish(
            {
                "child_ts": publish_ts,
                "ack_id": state["ack_id"],
                "mode": mode,
                "tags": tags_meta,
                "faces": faces_meta,
                "detections": detections_meta,
                "person_clues": clues_meta,
                "person_check": state["person_check"],
                "tag_check": state["tag_check"],
                "floor_obstacles": floor_meta,
                "line_result": line_meta,
                "stats": stats,
                # Which accelerator each detector ended up on ("coral"/"cpu"/"hog"); the web status overlay
                # shows the Coral as on when either one is using it.
                "accel": {"person": persondetect.backend(), "face": facedetect.backend()},
                "brightness": brightness,
                "focus": focus,
                "place": place_service.snapshot() if place_service is not None else None,
            }
        )
        if jpeg_bytes is not None:
            frame_slot.publish({"child_ts": publish_ts, "jpeg": jpeg_bytes})

        remaining = min_period - (perf_counter() - loop_start)
        if remaining > 0:
            sleep(remaining)

    capture_stop.set()
    meta_slot.close()
    frame_slot.close()
    logger.info("vision process stopped")
