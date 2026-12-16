# Navigation & Mapping Upgrade — Plan

**Historical record — current behavior note (2026-09-20):** this file preserves the original
workstreams and dated validation. `robo explore` now owns map bootstrap; `robo map` is a
wall-follow stub (2026-09-18). `HOME_TAG_ID` is 0 in current config, superseding the original
tag-1 planning decision below. Return-home's low-battery trigger fired for real on hardware
2026-09-24 (correctly at 20%, 3 consecutive readings) -- Workstream G is complete. The drive itself
faulted (a stall on the first move, an unrelated, already-understood issue, not a return-home bug).
Validate persistence and restart contracts before new work.

**Status (2026-09-10): ALL SEVEN workstreams (A, B, C, D, E, F, G) are implemented in software AND
MERGED TO `main`** (merge commit `97db34f`, resolving a real divergence: `main` had independently
picked up standalone copies of two small fixes — the battery-voltage boxcar filter and the 105°
autonomous-tilt-cap/`robo cam set` fix — as their own commits before the full nav-map branch
landed; the only actual conflict was a command-ID collision, `OWW_COMMAND_CAM_SET` landing at 114
on `main` vs. 116 on the nav-map branch since the latter also carries Workstream D's
`MAP_CLEAR`/`EXPLORE` at 114/115 — resolved by keeping the nav-map branch's numbering). Full test
suite (736 tests) passes and ruff/pyright are clean on `main` post-merge.

**Hardware-validation status, per workstream, as of 2026-09-10:** A, B, C, D, F, and **E
(`robo goto <tag_id>`, including its direct-approach fallback) are hardware-validated.** **G
(return-to-home) is implemented and unit-tested but its actual low-battery-drive-home trigger has
NOT yet fired on real hardware** — needs a genuine low pack, not yet run. See each workstream's
own status line below for the full narrative of what shipped, what bugs were found, and what's
still deferred within it.
`tools/camera_calibrate.py` has now been RUN on robot1's real OV9281 camera (2026-09-09, 3 runs
against a physical tag at 30.48cm and 100.1cm, cross-checked against the 8x8 ToF's independent
range reading) — `CAMERA_FX/FY/HFOV_DEG/VFOV_DEG` in `config.py` are updated with real numbers.
**The camera-recal gate on B/D's range/bearing/driving math is CLEARED.** Along the way,
`config.py`'s camera intrinsics were also given real per-`CAMERA_MODEL` branching
(`CAMERA_INTRINSICS_BY_MODEL`, resolved after the `config_local.py` override) so a robot only sets
`CAMERA_MODEL` once, rather than the previous single unbranched set of numbers.

> **✅ 2026-09-09 (same day, later session): `robo relocalize`, `robo map`, and `robo explore` have
> now all been run live on hardware through this workstream's actual code paths, in a fresh
> physical space requiring a map clear first.** This is the validation named as still-missing
> above. Full story, bugs found and fixed, and the final clean end-to-end result are under
> Workstreams B and D's own status notes below — short version: two real hardware-confirmed bugs
> in the tag-position math (bearing sign, a stale pose mirror), a missing search fallback (D-8/D-9
> couldn't find a tag placed behind the robot), a missing "drive closer" capability (D-8 refused
> any tag beyond `RELOC_FIX_MAX_RANGE_CM` instead of approaching it), two real bugs in
> `robo explore`'s own frontier logic (one a genuine infinite-spin-loop-with-stop-not-working
> safety bug), and a frontier-scoring bug that let explore "complete" a session having never
> actually driven anywhere. All fixed, all live-verified, all covered by regression tests
> (658 total pass, ruff/pyright clean). The session ended with a clean `robo map --clear` → 9 min
> `robo map` → `robo explore` run that localized, drove to real frontiers, ran a live corner-escape
> recovery, and terminated with "no more frontiers" — no operator intervention needed.

> **✅ 2026-09-09 (same day, a third/final session): Workstream B is now essentially COMPLETE.**
> The two remaining deferred pieces (§5.9's wrong-angle fix, and solving heading from the tag's
> own orientation) are done and hardware-confirmed — including finding and fixing a genuine
> backwards sign in `pose_R`'s convention, using the same render/compute-both-candidates method
> that fixed the tag-POSITION bearing sign earlier. `RELOC_SOLVE_HEADING_FROM_TAG` now defaults
> True. D-9 (fresh-map anchoring) is also done and hardware-validated. Only work item 6 (wiring
> the shared fix into `robo goto`/return-to-home) remains, blocked on Workstreams E/G not existing
> yet. Also fixed the same session: a recurring, unrelated `log_i2c_rates` crash
> (`'NoneType' object has no attribute 'get'`) whenever the i2c stats payload genuinely wasn't
> ready yet. §4.1's CPU cost was also re-measured live (Workstream A's own note has the numbers
> and an honest caveat about what it does and doesn't close out). Full detail under Workstreams A
> and B's own status notes below. 679 total tests pass, ruff/pyright clean.
>
> **What's next, in the operator's own stated priority order:** Workstreams E (`robo goto
> <tag_id>`) and G (low-battery return-to-home) are the two not-yet-started pieces of this plan —
> see their own sections below for scope. Nothing currently blocks starting either one.

> **✅ 2026-09-09 (a fourth/final session): Workstream E (`robo goto <tag_id>`) is DONE IN
> SOFTWARE, on branch `nav-map/workstream-e-goto` (off F).** New `behaviors/goto.py`
> (`run_goto_mode`) reuses `mapping/planner.py`'s A* (Workstream C, unchanged), the tag lookup
> from `mapping/map2d.py::read_persisted_tag_marks`, and TWO already-shipped Workstream B pieces
> directly: `behaviors/localize.py::localize_before_roaming` for the pose-trust precondition
> (plan item 3, same §5.1/D-8 risk as `robo map`/`robo explore` resuming a map) and
> `try_pose_fix_from_visible_tags` for an opportunistic en-route fix after every successful
> segment (plan item 4). Segment driving is the identical blocking-`robotSpin`/
> `robotDriveDistance` shape `behaviors/explore.py` already uses, including the same
> hardware-unconfirmed world-frame-bearing sign conversion (`_segment_to_waypoint`, a deliberate
> near-duplicate of explore's own copy — see the module's docstring on why duplication over
> import here). Dynamic obstacles: a safety stop marks the obstacle via the same hazard-sweep
> helper D/`robo map` use, then forces a full replan, bounded by ONE session-wide
> `GOTO_MAX_REPLANS` counter (goto has a single destination, unlike explore's many candidate
> frontiers, so there's no per-target failure count to maintain). New config:
> `GOTO_MAX_REPLANS`/`_MAX_SEC`/`_MAX_PATH_LENGTH_IN`; reuses `PLAN_GOAL_STANDOFF_CM` (already
> reserved for this workstream since Workstream C shipped). `STATE_GOTO` added; `OWW_COMMAND_GOTO`
> (already reserved in config.py since before this plan existed) is now actually wired end to end:
> `robo goto <tag_id>` → `robo` CLI → FIFO → `test_injector.py`'s new `_parse_goto_command` regex
> → `robotmain.py` dispatch (checks battery/hardware/has-a-saved-map, defers "is this tag known" /
> "does a route exist" to `run_goto_mode`'s own first tick, same deferral pattern explore uses for
> "no frontiers") → `STATE_GOTO`.
>
> **Deliberate scope decision, not a shortcut: NO vision-based final approach / `followAprilTag`
> handoff (plan item 6).** `behaviors/explore.py` already declined to reuse `followAprilTag` for
> a similar problem (incompatible call shape — global-state, per-tick, built for the main loop's
> own apriltag-search mode); dead-reckoning to the standoff cell, corrected opportunistically by
> the reused pose-fix call, is what the plan's own acceptance criteria ask for ("expect room-scale,
> not centimetre, accuracy"). A closer vision-guided final approach is a real, deferred follow-up —
> same shape as Workstream B's own deferred tag-orientation extraction was before it eventually
> got built. **Update 2026-09-22/23: that follow-up now exists** -- a purpose-built vision final
> approach (still not `followAprilTag`), alongside curved routes and replan-after-tag-fix; see
> `Documentation/plan-archive/GOTO_PATH_PLAN.md`.
>
> 17 new unit tests (`test/test_goto.py`, modeled on `test_explore.py`) plus 3 new command-parsing
> tests (`test/test_command_injector.py`), 706 total tests pass. **NOT hardware-validated — the
> operator's robot could not roll this session.** `_segment_to_waypoint`'s sign conversion is the
> same hardware-unconfirmed risk `behaviors/explore.py` already flags for itself; verify on
> whichever of the two behaviors gets driven on real hardware first.

> **✅ 2026-09-10, same day the robot could roll again: HARDWARE-VALIDATED.**
> `_segment_to_waypoint`'s sign conversion is confirmed correct (matches explore.py's, per the
> earlier pan-direction hardware test this same session). Also found and fixed a real,
> repeat-offender self-obstruction bug in the corner-escape sector scan and the map/explore/goto
> hazard sweep (the pan/tilt mount was physically rebuilt; see `AUTONOMOUS_TILT_MAX_DEG` in
> config.py) — unrelated to goto's own logic but discovered in the same session while testing it.
> `robo goto` itself needed one real design addition to work in practice: a direct-approach
> fallback for when A* can't plan at all from a tight start position (see this workstream's own
> section below for the full story and the fix). Marked hardware-validated and feature-complete
> at the operator's direction; further refinement expected from continued real-world testing, not
> a blocker to calling this workstream done.

Handoff document for another agent or session. Written to the same standard as `Documentation/plan-archive/SLAM_PLAN.md`: read
it before touching `mapping/`, `navigation/`, or `behaviors/map_space.py`, and update the status
lines as work lands.

**Read first, in this order:** `AGENTS.md` (especially the non-negotiable safety rules and the
corner-escape, spin-subsystem, battery-monitor and encoder-desync sections) → this file →
`Documentation/plan-archive/SLAM_PLAN.md` (its "Open questions" section holds the sensor geometry answers, still current) → the
modules named per workstream.

Planned 2026-08-23 with the operator. Baseline commit: `aa06e73` on `main`, clean tree.

---

## 1. Requirements

As given by the operator, plus one added during planning:

1. Store a map large enough to fit a 2000 sq ft space, with an **adaptive** bounding box — the map
   shape must fit the space, not a fixed preallocated rectangle.
2. Mapping is persistent. `robo map` updates/improves the existing map. New `robo map --clear` wipes
   and starts over.
3. AprilTags are location markers — the starting points for mapping and the anchors for position.
4. Replace the current "random bounce" roam with intelligent probing of a room's boundaries.
   Splittable to a parallel agent.
5. With a floormap and ≥2 tags, `robo goto <tag_id>` drives from wherever the robot is to that tag,
   planning its own path and dynamically avoiding obstacles.
6. Keep displaying the map in the web front end; rendering resolution must improve for tags, walls
   and obstacles now that the space is much larger.
7. **(added)** Tag 1 is the home base and charging station. At **20% battery**, the robot stops what
   it is doing and drives to the home base, from anywhere. No docking behavior — just arrive and
   stop. Docking comes later, once the hardware exists.

---

## 2. Operator decisions

These were settled in planning. **Do not re-open them without asking.**

| # | Decision |
|---|---|
| D-1 | Map bounding box is **adaptive/growable**, not a fixed preallocation. |
| D-2 | **Tag 1 = home base = charging station.** |
| D-3 | Tag density: **1–2 tags per room**, rooms are kitchen, living room, dining room, hallway. Roughly 4–8 tags total. |
| D-4 | **Tags stay at ~10.3 cm.** Larger tags were considered and rejected. |
| D-5 | **Accepted risk: the robot will lose its way.** The operator intends to fix this later with a dedicated odometry sensor. It is not a bug to tune away in this project. |
| D-6 | Surface is **mixed rug and hardwood**. Assume bumps and thresholds between them. |
| D-7 | `robo relocalize` is **repurposed**: it now means "use the AprilTag in front of me to identify my position in the persistent map." |
| D-8 | `robo map` has **two start behaviors**: map exists → search for a tag, relocalize, then improve. No map → start mapping immediately and populate tags while roaming. |
| D-9 | On a fresh map, **actively look for a tag early** so the map gets anchored. |
| D-10 | Low-battery return-to-home triggers at **20%**. Existing refuse-at-10% and poweroff-at-5% are unchanged. |

**On D-4 and D-5 together:** these are the accuracy ceiling of this project, chosen deliberately.
A 10.3 cm tag at `fx=706` spans `706 × 0.103 / d` px — about 24 px at 3 m. Detection reaches roughly
2–3 m; *trustworthy pose* only under about 1.5 m. With 1–2 tags per room, the robot will frequently
be unable to see any tag from where it stands. Design accordingly: relocalization must approach the
tag before taking a fix, the in-place tag search must be thorough, and the home-base tag carries
disproportionate weight. **Do not respond to drift by widening thresholds** — the operator has named
the real fix and it is future hardware.

**Corollary that matters for future work:** funnel every pose update through **one** function. That
is what lets a new odometry sensor, or the already-written-but-unwired `mapping/scan_match.py`, drop
in later without a rewrite.

---

## 3. Current state

File:line references against `aa06e73`.

### The map

| Thing | Where | Current behavior |
|---|---|---|
| Grid | `mapping/map2d.py:61` `SimpleMapper` | float32 log-odds |
| Size | `config.py:94-96` | `MAP_WIDTH_CM=600`, `MAP_HEIGHT_CM=600`, `MAP_CELL_CM=5` → 120×120 = 6 m × 6 m ≈ 387 sq ft |
| Origin | `map2d.py:101` `_world_to_cell` | **hardcoded to grid centre**; also hardcoded again in the DDA loop at `map2d.py:138` and in `render_map.py:38` |
| Out of bounds | `map2d.py:108` | **silently drops the write.** No log, no counter. |
| Ray cap | `map2d.py:120` | `min(distance_cm, 250.0)` — bare literal |
| Persistence | `map2d.py:389` | `maps/latest_map.json` + two PNGs |
| Grid serialization | `map2d.py:379` | `np.round(grid, 3).tolist()` inside `json.dump` |
| **Load** | — | **Does not exist.** Nothing in the live service reads a map back. |
| Render | `map2d.py:423` | `cv2.resize(img, (cols*6, rows*6))` + a 12× cropped variant |
| Tags | `map2d.py:350` | dict keyed by `tag_id`; stores `x_cm, y_cm, theta_deg, ts` |

### Processes

`PROC_MAPPING_PROCESS` defaults on. The real `SimpleMapper` lives in the **mapping child**
(`mapping/proc.py:129`). The parent holds `RemoteMapper` — **fire-and-forget, returns `None` from
everything, no request/response path at all** (`mapping/proc.py:65`). `mapping/proc.py:50`
`_FORWARDED` is an explicit allow-list; a method not listed fails loudly. `MappingWorker`
(`mapping/runtime.py:11`) keeps a parent-side dead-reckoned pose mirror (`mapping/runtime.py:79`)
purely as a displacement bound for escape logic — explicitly *not* authoritative.

**The parent cannot currently read the grid.** Workstreams C, D and E all need to.

### Mapping behavior

`robo map` → `STATE_MAP_SPACE` → `behaviors/map_space.py:78` `run_map_mode`, which wraps
`navigation/runtime.py:863` `run_shared_scan_drive` (the shared roam loop behind scan, security and
apriltag-search) and adds:
- `on_hazard_stop` → a 60°/10° 8×8 pan sweep (~3–6 s) into the grid via `update_from_point_cloud`.
- `_auto_mark_visible_tags` (`map_space.py:27`) — first-sighting-only auto-landmarking at the tag's
  computed map-frame position. Hardware-validated 2026-08-11.

The roam policy: drive forward at `SCAN_FORWARD_SPEED` until a hazard stop, back up ~2 in, turn away
`PROXIMITY_EDGE_TURN_DEG + random(0, PROXIMITY_EDGE_TURN_RANDOM_DEG)` = **55–115°**, repeat. That
random turn is what requirement 4 replaces.

### Localization

- Dead reckoning only (`mapping/motion_estimator.py`, IMU heading + encoder travel).
- `mapping/ekf_localizer.py` and `mapping/scan_match.py` exist but are wired into **offline tools
  only** (`tools/ekf_debug.py`, `tools/drive_test.py`, `tools/scan_match_debug.py`,
  `tools/spin_map_check.py`). Nothing in `robotmain.py` imports them.
- `behaviors/relocalize.py` finds `HOME_TAG_ID`, faces it, then calls `reset_home_pose()` — snapping
  the pose to (0,0,0). That means "declare here to be the origin," which is the **opposite** of what
  persistence needs. D-7 repurposes it.
- `mapping/tag_map.py` already holds the needed geometry, and it is good:
  `measured_observation_from_pose_t` (`:116`), `tag_position_from_observation` (`:141`),
  `expected_observation` (`:90`), `detect_with_pose_default` (`:40`, estimates pose for *any* visible
  tag, not just pre-registered ones).

### Battery

Verified in `config.py` 2026-08-24: `BATTERY_VOLTAGE_FULL_V = 13.0`, `BATTERY_VOLTAGE_EMPTY_V = 10.5`,
`BATTERY_REFUSE_COMMANDS_PERCENT = 10.0`, `BATTERY_SHUTDOWN_PERCENT = 5.0`. Percent is linear
interpolation across that **2.5 V span, so 1% = 25 mV**.

> ⚠️ **`AGENTS.md` states `FULL_V = 12.5` and is STALE.** Verify battery constants against `config.py`.
> An earlier revision of this plan inherited the wrong value and mis-stated every derived figure in
> §5.6/§5.6.1; they are corrected there now.

> **⚠️ UPDATE 2026-09-10: `FULL_V` raised again, 13.0 -> 13.6, operator call.** The span above is now
> **3.1 V, so 1% = 31 mV**, not 25 mV — every mV-per-percent figure in this section and in
> `config.py`'s own comments was written against the old 2.5 V span. Verify against `config.py`
> directly rather than trusting either number here without checking.

**The shunt path is deliberately unwired**, so `current_a`/`power_w` read 0 permanently and percent
comes from voltage alone. **The live discharge test is still pending** — the curve is uncharacterised
(P1), and the raw voltage carries a large unfiltered oscillation (§5.6.1).

### Web

`/map` (`vision/stream_server.py:733`) reads `maps/latest_map.png` fresh per request; the page shows
it in an `<img>` capped at `max-height:340px`, re-fetched once a second.

### Commands

`robo <cmd>` → FIFO token → `test_injector.py` `COMMAND_NAME_MAP` → queue → `robotmain.py` dispatch.
Argument-carrying commands already have a pattern: `_MARK_TAG_COMMAND_RE` (`test_injector.py:92`)
parses `MARK_TAG 5` into `(OWW_COMMAND_MARK_TAG, (5,))`, delivered as `verbalArg`. `robo goto 3` and
`robo map --clear` follow it exactly. Full recipe in the memory note `reference-command-flow`.

---

## 4. The adaptive map (requirement 1)

A fixed preallocated rectangle was considered and rejected (D-1). It wastes most of itself — the
origin sits wherever the robot first started, not at the centre of the house — and it does not
adapt to the shape of the space.

### Design: growable grid with an explicit origin offset

- Store `origin_col` / `origin_row`: the cell coordinates of world (0, 0). Replace every
  `cols // 2` / `rows // 2` assumption with these.
- Start at today's size (600 × 600 cm). Grow outward as the robot explores.
- **Grow from the pose, not per-write.** Before applying any update, call
  `ensure_capacity(x_cm, y_cm, margin_cm=MAP_RAYCAST_MAX_CM)`. Growth then happens at one
  well-defined point, once per update — rays can never escape the grid, and there is no
  grow-in-the-middle-of-a-DDA-loop case to get wrong.
- Grow by `MAP_GROW_CHUNK_CM` (~200 cm) in the needed direction via `np.pad`, updating the origin
  offset. Growth is rare and the copy is small; amortised cost is negligible.
- **Cap it.** `MAP_MAX_WIDTH_CM` / `MAP_MAX_HEIGHT_CM` (2000 each) as a safety valve so a runaway
  pose cannot allocate a gigabyte. At the cap, clip — and **log loudly**, which also fixes the silent
  clipping bug.

**Cell size stays 5 cm.** The robot's circumscribed radius is √(9.53² + 14.6²) = **17.4 cm ≈ 4
cells**, so a standard 76 cm doorway inflated on both sides still leaves ~41 cm ≈ 8 free cells, and a
tight 71 cm doorway leaves ~7. Finer cells would be false precision: dead-reckoning drift is tens of
centimetres (D-5) and the 8×8's angular resolution at 150 cm is ~8 cm per zone. It is also cheaper on
raycast CPU: DDA steps scale as distance/cell size, so halving the cell doubles the work per ray, and
quadruples the cells the save and render paths must process.

> **RAM is not a constraint anywhere in this project — measured 2026-08-23, not assumed.** robot1 is
> an **8 GB** Pi 4 (`Rev 1.4`): 7811 MB total, **6300 MB available**, swap 2047 MB with **0 used**.
> The entire robot stack (`robotmain` + four children) is ~1.3 GB, and most of each child's
> 195–345 MB RSS is numpy/OpenCV import overhead, not data. Against that, the grid at the 2000 cm cap
> is 400 × 400 = 160,000 cells = **640 KB float32** — 0.2% of one child. Even 2.5 cm cells across the
> full cap would be 2.56 MB.
>
> **Do not optimize any part of this for memory, and do not justify the growable grid by it** (it
> exists for requirement 1's adaptive shape, and to avoid wasting the grid around an arbitrary
> origin). **The real constraint is CPU**, which is the entire story of the architecture migration in
> AGENTS.md. The problems below look like size problems but none of them are: the bytes are trivial,
> the cost is CPU time spent touching every cell, repeatedly, on a timer. See §4.1.

### What this touches

`_world_to_cell` (`map2d.py:101`), `_in_bounds` (`:108`), the DDA loop's `cx0/cy0`
(`:138-144`), `save()`'s crop logic (`:426`), and `render_map.py:38,55`. Bounded, but it **must land
early in Workstream A** — every map saved afterwards depends on the schema.

## 4.1 CPU cost — MEASURED on robot1, 2026-08-23, robot idle

Benchmarked directly on the Pi (`~/robot/robotenv/bin/python`, load 1.09, service running, robot not
driving). **These are measurements, not estimates.**

| Operation, once per second | today (120×120) | at cap (400×400) |
|---|---|---|
| `json.dump` of the grid (B1) | 18.2 ms | **204.6 ms** |
| PNG encode of the 6× render (B2) | 30.7 ms | **386.4 ms** |
| **total per second** | **49 ms (~5% of a core)** | **591 ms (~59% of a core)** |

Supporting figures at 400×400: `np.save` **4.5 ms**; `np.savez_compressed` **106 ms**;
6× resize 12.4 ms; a *bounded* 4× resize + write to 1600 px **200.8 ms**.

**Why 59% of a core is worse than it sounds: the mapping child is single-threaded.** For those 591 ms
it is not processing odometry or raycast updates — they queue behind it in the `RemoteMapper` queue,
whose overflow message is *"the child map pose is now diverging from the robot pose; the map is not
trustworthy until restart."* This is a correctness risk, not just a slowdown.

### B3 — the raycast DDA loop is the largest single item, and it is ALREADY happening

The pure-Python per-cell loop in `raycast_mark` (`map2d.py:148`), measured:

| | measured |
|---|---|
| 64 rays × 50 cells — one 8×8 frame | **106 ms** |
| 448 rays × 50 cells — one 7-step hazard sweep | **761 ms** |

**This cost does not depend on grid size** — it is `distance ÷ cell_cm` steps per ray — so it exists
at today's 120×120 exactly as much. It is currently hidden inside the hazard sweep's 3–6 s wall time,
which is gated by the 8×8's own ~5 Hz cadence.

It becomes visible in **Workstream D**: rotate-and-sweep does 4 sweeps per viewpoint, i.e. **~3 s of
raycast CPU at every exploration stop**, scaling directly with how much exploring happens.

It is also the strongest argument for keeping 5 cm cells: 2.5 cm doubles the steps per ray and
therefore doubles every number in this section.

**B4 — silent clipping.** Fixed by the growth cap logging in §4.

### The four fixes, ranked by payoff

1. **Binary grid instead of JSON — 204.6 ms → 4.5 ms (45×).** Per D-12. ⚠️ **Use uncompressed
   `np.savez`, NOT `savez_compressed`** — measured 106 ms vs 4.5 ms, a 24× penalty to shrink a 640 KB
   file. Not a worthwhile trade.
2. **Vectorize the DDA with `cv2.line` — expect ~100×.** Draw each ray into a scratch buffer in C,
   accumulate, then apply the log-odds update in one numpy pass. At ~1.66 ms/ray in Python today
   against microseconds for a 50 px `cv2.line`, a hazard sweep should fall from 761 ms to roughly
   10 ms.
   > ⚠️ **Semantic trap — decide deliberately.** Drawing all rays into a single *mask* gives a cell
   > crossed by five rays **one** free-space vote instead of five, silently changing the log-odds
   > weighting and requiring `MAP_LOG_ODDS_FREE` to be retuned. Accumulating **counts** per ray
   > preserves today's behaviour exactly and is still ~100× faster. **Take the counts version** unless
   > the reweighting is what you actually want.
3. **Decouple render from save and bound it — 386 ms → ~200 ms, then run it 5–10× less often.** The
   map changes slowly; a PNG at 1 Hz is far more often than anyone can look at it. Bounded to 1600 px
   every 5 s is 40 ms/s instead of 386 ms/s. (This is Workstream F, items 1 and 3.)
4. **Save/render only when the grid actually changed.** A dirty flag or changed-cell count. A robot
   parked, wedged, or spinning in place currently re-serialises and re-encodes an identical map every
   second. Nearly free to implement.

**Together: ~59% of a core → under 5%**, and hazard sweeps stop costing three quarters of a second of
CPU each.

**Explicitly NOT recommended: incremental/differential saving.** Once `np.save` is 4.5 ms the
complexity buys nothing.

### Persistence format

The planner reads the grid off disk, so **grid and origin must never be read torn apart.**

→ **Single `maps/current/map.npz`**, holding `grid`, `origin_col`, `origin_row`, `cell_cm`, the tag
list, the pose, and a format version. One file, one atomic `os.replace`, no cross-file coordination
problem. Write a separate human-readable `meta.json` alongside for debugging — explicitly
**non-authoritative**.

Keep an `export_json()` producing today's single-file shape, because every script in `tools/` reads
`maps/latest_map.json`. Call it explicitly; never on the hot path.

---

## 5. The hard problems

Each is a finding from reading the code, not a hypothetical.

### 5.1 Resuming a map without a pose fix will destroy it — THE critical item

`SimpleMapper.__init__` starts the pose at (0,0,0) unconditionally, and there is no load path. If
`robo map` loads a grid and roams from a pose unrelated to where the robot physically is, every
raycast lands wrong. Log-odds updates are cumulative and clamped, and **asymmetric** —
`MAP_LOG_ODDS_OCCUPIED` is +1.735 against `MAP_LOG_ODDS_FREE` at −0.405 — so bad free-space votes
heal slowly and there is no undo. A session started 90° off produces a rotated ghost laid over the
real room.

> **The rule, and it must not be softened:** `robo map` on a **non-empty** map MUST localize against
> a known tag before it writes a single cell. If it cannot, it stops and says so. It does not roam
> "just to have a look," because the roam loop writes.

This is AGENTS.md safety rule 6's "gives up and asks for help is frequently the correct outcome,"
applied to map integrity. A fresh map has no such constraint — there is nothing to corrupt and the
start pose *defines* the origin.

### 5.2 Pose drift is the accuracy ceiling — accepted, not fixable here

Per D-5 this is a known limit awaiting future hardware. The measured error sources:

- **CCW track slip ~19–21% on carpet vs ~6–7% CW** (11 spins, 2026-08-03). Real slip, not sensor
  corruption.
- **`encoder-desync` caps CCW spins at ~400–440°**, so a commanded CCW 720° always faults. Any policy
  issuing large CCW turns is exposed. **Prefer CW wherever the direction is a free choice.**
- **A "spin in place" translates** — a −360° spin moved the chassis **2.34 in** on carpet, 0.42 in on
  hardwood.
- **Corner escape drives up to 12 in of blind reverse** per event, twice per escape, plus arcs.

What the design must do about it: take an **opportunistic pose fix whenever any known tag comes into
view**, not only at a destination; log every correction's delta (that delta is the drift instrument
and probably the most valuable number this project can produce); and keep all pose updates behind one
function so a better source can replace them later.

> **§13 is the roadmap for reducing this drift** — scan matching and visual place recognition, both
> already written and unwired, then visual-inertial odometry only if those prove insufficient. §13.4
> describes something that can be started today on existing hardware at near-zero CPU cost.

### 5.3 Sparse tags + small tags = relocalization will often fail

See D-3 and D-4. Consequences to design around:

- The in-place tag search must be **thorough** — full pan sweep plus bounded chassis rotation.
- **Search in place only. Never drive to hunt for a tag.** The robot isn't localized yet, so it
  cannot map what it drives through, and it can wedge.
- **Approach the tag before taking the fix.** AprilTag pose yaw is ambiguous at small apparent size
  and shallow angle. Reuse the existing `followAprilTag` approach path, then take the fix at short,
  consistent range.
- On failure: stop, announce, ask the operator to park the robot facing a tag. That is a correct
  outcome, not a bug.
- **Tags are room-scale destinations, not precision waypoints.** `robo goto 3` means "go to the
  dining room." Arriving at the approach standoff is success.

### 5.4 The sensor cannot see across a room

`SWEEP_MAX_RANGE_CM = 150`, raycast capped at 250 cm. In a 5 m room the far wall is invisible from
the middle. **A large map cannot be sensed, it must be driven.** Requirement 4 is therefore a
coverage problem, not a look-around problem.

The pan sweep also covers only 45°–135° (`SWEEP_PAN_START/END_DEG`), so anything beside or behind the
robot is unobserved without chassis rotation — hence Workstream D's rotate-and-sweep.

### 5.5 One battery charge will not map 2000 sq ft

At `SCAN_FORWARD_SPEED = 0.8` (~19 cm/s, from the measured 9–10 in/s at full PWM) and an effective
swath of ~1.5 m, covering 186 m² needs ~124 m of driving ≈ 11 min of *pure motion*. Add a 3–6 s sweep
per stop, turns, escapes and replans: realistically **35 minutes to 2 hours**. The pack is 4 × 200 mAh
12 V NiMH in parallel.

**The map will be built across several sessions and charges.** Resume (§5.1) is the *normal* path, not
an edge case. Design and test it as the primary flow.

### 5.6 The 20% return-home threshold has thin margin, and nothing behind it yet

Percent is linear voltage interpolation over `EMPTY_V = 10.5` → `FULL_V = 13.0` (**verified in
config.py 2026-08-24 — AGENTS.md still says 12.5 and is STALE; trust config.py**), so **1% = 25 mV**:

| | voltage |
|---|---|
| 20% — start driving home (D-10) | 11.00 V |
| 10% — refuse new work | 10.75 V |
| 5% — power off | 10.625 V |

The window from "go home" to "power off" is **375 mV**, and motor-load sag on a NiMH pack is
comfortably 300–500 mV. Worse, **the gap from refuse-at-10% to poweroff-at-5% is only 125 mV** —
against the 414 mV of measured noise in §5.6.1, poweroff can fire before the low-battery refusal ever
registers. Two consequences, both mandatory:

1. **The trigger must be smoothed and latched.** Require N consecutive readings, or use a rest-voltage
   estimate. Once it fires it must stay fired — a threshold that oscillates as the motors load and
   unload will start and abandon the drive home repeatedly.
   **See §5.6.1 — the raw signal is measured and the noise is larger than the whole decision window.**
2. **The discharge test is a prerequisite, not a nice-to-have.** Nobody has characterised this pack's
   curve under load. Until someone drives until poweroff while logging voltage against time and
   distance, 20% is a guess. If the measurement says it is not enough, `BATTERY_RETURN_HOME_PCT` is
   the constant to move — do not compensate elsewhere.

### 5.6.1 Battery voltage needs low-pass filtering — MEASURED, and FIXED IN SOFTWARE 2026-09-09

> ✅ **The filter described below is now implemented** — see Workstream G item 0 above for what
> shipped (`BATTERY_FILTER_WINDOW_SEC`, `SensorHub._poll_battery_once()`). **Not yet hardware/
> discharge-validated** — the measurement this section documents was taken idle; re-measure the
> oscillation on a discharging pack under motion during P1 before treating the 72 s window as
> final. The analysis and numbers below are kept as the record of how the window was chosen.

Operator-reported, then measured 2026-08-24 from 1493 journal samples (25 min at 1 Hz, robot idle):

| | measured |
|---|---|
| Oscillation period | **36 s** (autocorrelation **0.86** at lag 36, harmonics at 72/108/144/180 s) |
| Harmonics | 18 s (2nd) and 12 s (3rd) — the waveform is not sinusoidal |
| **Peak-to-peak** | **414 mV** |
| std | 125 mV |

**At 25 mV per 1% of charge, 414 mV p2p is ±16.6% of indicated charge as pure noise — larger than the
entire 375 mV window between the 20% return-home trigger and the 5% poweroff, and more than 3× the
125 mV gap between refuse-at-10% and poweroff-at-5%.**

> **This is not only a planning concern. The existing refuse-at-10% and poweroff-at-5% behaviors are
> effectively noise-triggered today** — a pack truly at 22% can momentarily indicate 5%, and because
> the two thresholds are only 125 mV apart while the noise is 414 mV, **poweroff can fire before the
> low-battery refusal ever registers.** Filtering is a fix to shipped behavior, not just groundwork
> for G.

**Filter choice — boxcar window sweep on the real signal (residual peak-to-peak):**

| window | residual p2p | as % of charge (25 mV/%) |
|---|---|---|
| 30 s | 123.7 mV | 4.9% |
| **36 s** | **61.3 mV** | **2.5%** |
| 42 s | 92.3 mV | 3.7% |
| 60 s | 83.9 mV | 3.4% |
| **72 s** | **44.6 mV** | **1.8%** |
| 120 s | 50.1 mV | 2.0% |

**36 s and 72 s beat every neighbour because a boxcar of length N places spectral nulls at k/N** — a
36 s window nulls the 36 s fundamental *and* the 18 s and 12 s harmonics at once, which is why it
outperforms a longer 60 s window. Comparisons on the same data: EMA needs **tau = 120 s** (44.1 mV) to
match a 72 s boxcar, and a **median filter is much worse** (121 mV at 61 s) because medians do not
null periodic signals.

→ **Recommend a 72 s boxcar** (44.6 mV residual). Lag is irrelevant for a quantity that changes over
hours. Config: `BATTERY_FILTER_WINDOW_SEC = 72`.

**Keep the raw value available** — log both filtered and raw, and drive all *decisions* (percent,
thresholds, web display) from the filtered one. Do not discard the raw signal; it is the instrument
that would show this changing.

> ⚠️ **Caveat before freezing the window: the 36 s period was measured on an IDLE robot, and its
> cause is UNKNOWN.** The pack read 12.54–12.95 V (82–98% at `FULL_V = 13.0`) with an essentially flat
> trend (−0.0002 V/min over 25 min) — consistent with either sitting on the charger or idling at low
> draw; the data cannot distinguish them. So the oscillation may be charger duty cycle, a periodic
> load, a thermal effect, or an INA226 measurement artifact. **Re-measure the period on a discharging
> pack under motion during P1** before treating 72 s as final. The need for filtering holds regardless;
> the optimal window may move.
>
> An earlier revision of this section asserted the pack was "above FULL_V and therefore on the
> charger." That rested on `FULL_V = 12.5` taken from AGENTS.md, which is **stale** — config.py says
> 13.0. The inference was wrong and is withdrawn. **Verify battery constants against config.py, not
> AGENTS.md.**

### 5.7 Mixed surfaces

Per D-6. Mostly absorbed by existing closed-loop machinery, with three notes:

- The spin ramp assist is already surface-adaptive (inert on hardwood, 0.19–0.40 boost on carpet).
  **`assist_peak` on the `SPINCONSIST` line is effectively a free surface detector** — logging it
  alongside pose estimates would tell you which surface a given drift measurement came from. Cheap
  observability win.
- `ESCAPE_ARC_DEG_PER_IN = 4.8` was measured on carpet and AGENTS.md flags "re-measure on hard
  floor." One constant cannot be right for both; escape arc geometry will be off on one surface.
- The CCW desync ceiling is a carpet measurement, so the ~400° fault point moves with location.
- **Thresholds and bumps will look like stuck events.** The encoder stuck detector fires on low
  progress, so a threshold strip that briefly halts the robot can trigger a false stuck → escape.
  Watch for this in early runs. Per AGENTS.md safety rule 6, do **not** fix it by relaxing escape
  limits — that is exactly the "endurance metric is not a safety metric" trap already recorded there.

### 5.8 The parent process cannot read the map

`RemoteMapper` returns `None` from everything by design. Frontier selection and path planning both
need to read the grid. See decision D-14 in §6.

### 5.9 `add_tag_mark` stores the wrong angle

`SimpleMapper.add_tag_mark(tag_id, x_cm, y_cm, theta_deg)` is called with **the robot's heading at
sighting** (`map_space.py:74` passes `p.theta_deg`). That is not the tag's orientation.

Relocalization (§5.1) and sensible approach angles in `goto` need **the tag's own facing direction in
the map frame**. `dt_apriltags` returns `pose_R`, so the tag normal is available and simply is not
being propagated. Schema change — land it early, before many maps are written with the old meaning.

### 5.10 A fresh session that never sees a tag produces an unresumable map

If a fresh map's origin is "wherever the robot started," a first session that ends without marking any
tag has no anchor. No later session can relocalize into it; the only recovery is `--clear`.

D-9 mitigates this (look for a tag early), and D-2 makes it unlikely in practice — the charging
station *is* tag 1, so the robot normally starts a fresh session sitting at the home base and anchors
on its first frame. But the failure must still be **loud**: announce and log at the end of any
mapping session that ends with zero tags in the map, so an hour isn't invested in a dead end.

### 5.11 Smaller items

- `raycast_mark`'s 250 cm cap is a bare literal — promote to `MAP_RAYCAST_MAX_CM`.
- The DDA free-space loop (`map2d.py:148`) and the traversed-path marking loop (`:310`) are per-cell
  Python loops. **This is now measured and is the single largest CPU item — 761 ms per hazard sweep.
  See §4.1 B3.** An earlier draft of this plan said "do not pre-optimize"; the measurement overturned
  that. Fix it (§4.1 fix 2), and mind the mask-vs-counts semantic trap noted there.
- Any new mapper method (`load`, `set_pose`, `ensure_capacity`, `archive_and_clear`) must be added to
  `mapping/proc.py:50` `_FORWARDED` or it fails loudly under the default process split.
- `SCAN_MAP_SAVE_EVERY_SEC = 1.0` will need raising, and rendering needs splitting out from it
  entirely — see §4.1 fixes 3 and 4.

---

## 6. Remaining design decisions

D-1 … D-10 are the operator's (§2). These are the implementation choices, with recommendations. An
agent should follow them or record why not, here.

**D-11 — Cell size.** → **5 cm, unchanged.** Rationale in §4.

**D-12 — On-disk format.** → **Single atomic `map.npz`** + non-authoritative `meta.json` + an explicit
`export_json()` for `tools/`. Rationale in §4.

**D-13 — What `--clear` does with the old map.** → **Archive, don't delete.** Move `maps/current/` to
`maps/archive/<ISO timestamp>/`. Add a separate explicit `--purge` if real deletion is ever wanted.
The map is now valuable and `--clear` will get typed by accident.

**D-14 — How the parent reads the grid (§5.8).**

| Option | Cost | Notes |
|---|---|---|
| **(a) Read the persisted `map.npz` from disk** | trivial | Latency = save cadence. No new IPC. Reuses code that must exist anyway. |
| (b) Publish into a `procs/shm_slot.py` latest-value slot | moderate | Design-consistent with the i2c/vision children; ~640 KB slot. |
| (c) Add a request/response queue to the mapping child | moderate | Breaks the one-way property `mapping/proc.py` documents deliberately. |

→ **Recommend (a).** Planning is a one-shot operation at the start of a `goto` and between replans; a
1 s stale grid is irrelevant at 19 cm/s, and replans are triggered by a *live* proximity stop, not by
the map. Escalate to (b) only on measured evidence. **Do not do (c).**

**D-15 — Map origin.** → **Origin = the robot's pose when the first fresh session started.** Tags are
recorded in that frame as discovered; any recorded tag can later anchor a relocalization. In practice
D-2 means this coincides with the home base. The alternative (origin = a designated anchor tag)
creates a chicken-and-egg on the first session for no real benefit.

**D-16 — Unknown cells in the costmap for `goto`.** → **Unknown = blocked.** `goto` runs on a map the
robot already built; if the only route runs through unexplored space, the honest answer is "I don't
know a way there — run `robo map` first." Frontier exploration is the opposite case and uses its own
costmap variant.

**D-17 — Tag position refinement.** Currently first-sighting-only, deliberately (`map_space.py:34`).
With relocalization live, a bad tag position becomes actively harmful. → **Keep first-sighting for
now**, rely on `robo mark-tag <id>` for a deliberate fix, and revisit once §5.2's drift numbers exist.
Note it; don't guess.

**D-18 — `robo relocalize` on an unmapped tag.** If the tag in front is not yet in the map, it cannot
localize — placing it requires knowing where you are, which is the thing being established. →
**Refuse with a clear message.** Do not guess.

---

## 7. Workstreams

Seven. **A, B and C are the foundation and should be sequenced; D, E, F and G build on top.**

```
A  Storage / growable grid / persistence ──┬──> C  Costmap + planner ──┬──> D  Frontier exploration (req 4)
B  Tag anchoring & relocalization ─────────┘                           └──> E  `robo goto` (req 5) ──> G  Return-to-home (req 7)
                                                                            F  Web rendering (req 6)  [independent after A]
```

| WS | Req | Depends on | Parallel-safe? | Hardware? |
|---|---|---|---|---|
| **A** Storage, growable grid, persistence | 1, 2 | — | start first | to validate |
| **B** Tag anchoring & relocalization | 2, 3 | A (schema) | after A's schema | **yes**, heavily |
| **C** Costmap + planner | 4, 5 | A (grid read) | after A | **no** — pure |
| **D** Frontier exploration | 4 | A, C | yes, own agent | yes |
| **E** `robo goto` | 5 | A, B, C | yes, own agent | yes |
| **F** Web render | 6 | A | yes, own agent | no |
| **G** Return-to-home | 7 | B, E | after E | yes |

**Coordination rule: C is shared. Whoever starts D or E without C existing will write their own
planner, and then there are two.** If D and E run in parallel, C must be on `main` first.

**Much of this is testable on a dev box with no robot** — the costmap, planner, path simplification,
frontier clustering, serialization round-trips, growable-grid arithmetic, and all tag geometry are
pure functions. The repo has 302 tests and the style is established (see `test/test_mark_tag.py`'s
synthetic sign-convention cases). Lean on it: hardware time is the scarce resource, and this repo's
history is full of confident theories overturned by one measurement.

---

### Workstream A — Storage, growable grid, persistence

> **✅ MERGED TO `main` 2026-09-10** (was branch `nav-map/workstream-a-storage`; merged via commit
> `97db34f`). **Hardware-validated indirectly but repeatedly**, via B/D/E/`robo map`'s own live
> testing exercising this storage layer directly — grid growth (160x160→160x200 observed live),
> atomic `map.npz` save, and the resume-without-reset load path all confirmed on real hardware in
> later sessions (see the top-of-file status and Workstreams B/D's own notes). The line below is
> the original 2026-09-08 status and is superseded on the hardware-validation point.

> **✅ 2026-09-08: software-complete on branch `nav-map/workstream-a-storage`, NOT yet
> hardware-validated.** Growable grid (`origin_col`/`origin_row`, `ensure_capacity()`, growth
> capped+logged at `MAP_MAX_*_CM`), the vectorized raycast (numpy-batched, NOT cv2.line -- a
> cv2.line pass was tried first and its Bresenham pixel choices diverged from the old Python DDA's
> at shallow angles, confirmed by the equivalence test; kept the exact same interpolate-and-round
> math instead, just vectorized, which pins bit-identical against the old algorithm), atomic
> `map.npz` persistence + non-authoritative `meta.json` + `export_json()` compat, dirty-flag
> skipping, render decoupled from save via `MAP_RENDER_EVERY_SEC`, load-on-startup (the mapping
> child loads itself at spawn time -- simpler than the plan's original "add `load` to
> `_FORWARDED`" idea, since `RemoteMapper` is fire-and-forget and a load's success/failure has to
> be known synchronously), `robo map --clear` (archives to `MAP_ARCHIVE_DIR`, done in the parent
> before touching the mapper), and all four `tools/*.py` JSON loaders updated to a shared
> `load_mapper_from_json`/`apply_saved_grid` helper so they don't break against a variable grid
> shape. 22 new tests (`test/test_map2d.py`) + 577 total pass, ruff/pyright clean on robot1.
> **NOT done, deliberately deferred:** `SCAN_MAP_SAVE_EVERY_SEC` retuning, which depends on the
> CPU re-measurement below. Not yet merged to `main` or restarted into `robot.service`.
>
> **✅ 2026-09-09: the §4.1 CPU re-measurement is now done, partially.** Sampled the mapping
> child's real CPU% via `top -b` (1s interval, ~30 samples) during a live `robo map` session
> actively roaming and hazard-sweeping, not idle: **mean ~6.4% of one core**, baseline 2-3%
> between hazard events, spikes to ~15-22% (roughly 150-220ms of CPU time) during a
> hazard-sweep+save+render burst. This is dramatically better than the pre-optimization baseline
> above (591ms/s at the 400x400 cap; even the small-grid pre-fix number was ~49ms/s at idle,
> i.e. with no sweeps happening at all -- this measurement is strictly harder, under real motion).
> **Honest caveat, not yet closed:** this was measured at the grid's THEN-current size (200x200
> cells, i.e. 10x10m explored, well under the 400x400/2000cm cap) using a blunt whole-process
> `top` sample, not the per-operation breakdown (raycast vs. save vs. render) §4.1's original
> table used -- so it cannot be split into "~10ms/sweep" vs. "<5% steady-state" the way the
> acceptance criterion is worded, and it says nothing about the true 400x400 worst case. A proper
> close-out would need either a very large explored area or a synthetic stress test at the cap,
> plus per-operation timing instrumentation (none exists in production code today). Treat this as
> a strong real-world data point, not a formal pass of the stated acceptance test.

**Requirements 1, 2. Status: implemented, hardware-validated (see the merge note above), merged to
`main`.**

**Goal:** a map that grows to fit the space, survives a restart, loads on startup, and saves fast
enough for the hot loop.

**Files:** `mapping/map2d.py`, `mapping/proc.py`, `mapping/runtime.py`, `mapping/render_map.py`,
`config.py`, `robotmain.py`, `robo`, `test_injector.py`, `tools/*` (compat).

**Work:**

1. **Growable grid** per §4. Explicit `origin_col`/`origin_row`; replace every centre assumption;
   `ensure_capacity(x_cm, y_cm, margin_cm)` called once per update before applying it; `np.pad` by
   `MAP_GROW_CHUNK_CM`; hard cap at `MAP_MAX_*_CM` with a loud log on clip.
2. **Config:** keep `MAP_CELL_CM=5`; add `MAP_INITIAL_WIDTH_CM`/`_HEIGHT_CM` (600),
   `MAP_MAX_WIDTH_CM`/`_HEIGHT_CM` (2000), `MAP_GROW_CHUNK_CM` (200), `MAP_RAYCAST_MAX_CM` (250,
   was a literal), `MAP_DIR`, `MAP_ARCHIVE_DIR`, `MAP_FORMAT_VERSION`.
3. **Persistence** per D-12: single atomic `map.npz` (`.tmp` + `os.replace`), non-authoritative
   `meta.json`, explicit `export_json()` for `tools/`.
4. **`SimpleMapper.load()`** — **must validate geometry and version.** On mismatch, **refuse loudly
   and leave the map empty**, telling the operator to run `robo map --clear`. Do not silently
   resample; a silently-resampled map that then gets written into is worse than a clear error.
5. **Load on startup** at `robotmain.py:332-362`. A missing map is normal. Log which happened:
   `map loaded cells_known=N tags=M extent=...` vs `map: no saved map, starting fresh`.
6. **`robo map --clear`** — FIFO token `MAP CLEAR`, regex beside `_MARK_TAG_COMMAND_RE`, `verbalArg`.
   **Do the archive in the parent** before the state change, so it is a filesystem op with a return
   value rather than a fire-and-forget message.
7. **Add to `_FORWARDED`:** `load`, `set_pose`, `ensure_capacity` (whichever end up child-side).
8. **Apply the four CPU fixes in §4.1** — binary grid (uncompressed `np.savez`), vectorized DDA via
   `cv2.line` accumulating **counts** not a mask, render decoupled from save, and dirty-flag skipping.
   These are measured, not speculative: the baseline is 591 ms/s plus 761 ms per hazard sweep.
9. **Retune `SCAN_MAP_SAVE_EVERY_SEC`** and add `MAP_RENDER_EVERY_SEC`, then re-measure per P2.

**Acceptance:** unit — save/load round-trips the grid bit-identically including origin after several
growth events; geometry/version mismatch refuses; growth cap clips and logs; archive moves rather than
deletes; world↔cell round-trips across a grow; **the vectorized raycast produces the same grid as the
Python DDA it replaces** (pin this — it is the change most likely to silently alter map semantics).
Measured on hardware — re-run P2 and confirm <5% of a core and ~10 ms/sweep against the §4.1 baseline.
Journal shows the load/fresh decision every start.

**Risk:** every script in `tools/` reads `maps/latest_map.json`. Keep the export or update them in the
same change; don't leave them half-broken.

---

### Workstream B — Tag anchoring and relocalization

> **✅ MERGED TO `main` 2026-09-10** (was branch `nav-map/workstream-b-relocalization`; merged via
> commit `97db34f`). **Essentially COMPLETE and hardware-validated** — see the later status blocks
> in this section (bearing-sign fix, pose-mirror sync, heading-from-tag solve, all live-confirmed).
> The line below is the original 2026-09-09 "partly implemented" status and is superseded by the
> later blocks in this section.

> **✅ 2026-09-09: partly implemented on branch `nav-map/workstream-b-relocalization`. Camera recal
> is now DONE (`tools/camera_calibrate.py` run against a real tag on robot1's OV9281, config.py
> updated) -- see the top-of-file status line -- but an actual `robo relocalize` run using the new
> intrinsics has not happened yet.**
> Done: `robo relocalize` repurposed per D-7 (real position fix against ANY known/mapped tag,
> refuses cleanly on an unmapped tag per D-18); new `mapping/tag_map.py::
> robot_pose_from_tag_observation` + `mapping/map2d.py::read_persisted_tag_marks` +
> `SimpleMapper.set_pose()`; the shared `try_pose_fix_from_visible_tags` helper the plan names in
> step B.6 (`behaviors/localize.py`), used by both relocalize and the new localize-first gate on
> `robo map` resuming a non-empty persisted map (step B.4/§5.1 -- previously `robo map` called
> `mapper.reset_map()` unconditionally on every invocation, silently destroying Workstream A's
> persistence the moment the operator re-issued the command; fixed).
> **Deliberately deferred, real gaps, not oversights:** heading is NOT solved from the tag (needs
> `pose_R` sign convention confirmed on hardware first, step B.1) -- position-only fix, trusting
> gyro heading, per the plan's own documented fallback. Fresh-map anchoring (B.5) and wiring the
> shared fix helper into `goto`/return-to-home (the rest of B.6) are untouched. 15 new tests, 573
> total pass, ruff/pyright clean. Live-smoke-tested on hardware (no motion beyond a camera pan,
> no tag in view): `robo relocalize` and the map-resume gate both refuse correctly with zero
> chassis motion.
>
> **✅ 2026-09-09: the two gaps named above (bounded-chassis-rotation fallback, approach-before-
> fix) are now BOTH implemented and live-tested on hardware**, found and closed the same day
> while exercising `robo explore` for the first time in a fresh space:
> - **Chassis-rotation fallback** (`LOCALIZE_CHASSIS_SPIN_DEG`/`_MAX_SPINS`, config.py): if a full
>   pan sweep finds nothing, spin CW and re-sweep, up to 3 times. Live-validated: 3 clean 90° CW
>   spins (SPINCONSIST overshoot 0.02-0.09in, `assist_peak=0.00`, no binds), found a known tag
>   mid-search that was out of range, correctly kept searching, then correctly gave up once all
>   rounds were exhausted.
> - **Approach-before-fix** (`RELOC_FIX_APPROACH_TARGET_CM`/`_MAX_ROUNDS`/`_MAX_STEP_CM`,
>   config.py): a tag spotted but beyond `RELOC_FIX_MAX_RANGE_CM` (and within
>   `MARK_TAG_MAX_RANGE_CM`) is now approached -- bounded spin-to-bearing + partial drive +
>   re-sample, up to 3 rounds -- rather than refused outright. Operator's explicit direction:
>   "if we need to be 100cm away... the robot should drive towards the first april tag it sees
>   until it is close enough." Not literally `followAprilTag` (pixel-diameter-based, built for
>   the main-loop's per-tick apriltag-search mode) -- reuses the already-computed
>   range_cm/bearing_deg and the same safety-gated blocking `robotSpin`/`robotDriveDistance`
>   primitives Workstream D's own segment-driving uses. `try_pose_fix_from_visible_tags` (and
>   `run_relocalize`) now require `servokit`/`servo_pan_channel` params to support this.
>   **Search itself is still in-place-only** (§5.3) -- this only drives toward a tag already
>   spotted and identified, a different thing from hunting for one.
>
> **✅ 2026-09-09, later the same day: both of the above are now LIVE-HARDWARE-VALIDATED, and one
> more real bug was found and fixed exercising them.** First live run: chassis-rotation fallback
> found tag 4 (out of the forward pan-sweep arc) after a few CW spins, then approach-before-fix
> drove toward it correctly and applied a real position fix. **But the operator directly observed
> a failure the logs alone would have missed**: after the approach drive, the robot drove slightly
> past the tag, did a pan sweep, and stopped -- it had lost the tag right after closing distance
> (narrow ~52° HFOV plus residual heading error pushed it out of frame). Fixed with a new
> `_reacquire_tag()` in `behaviors/localize.py` -- a small ±20° pan-only sweep to recover a tag
> lost mid-approach, tried before giving up. Caught a real shape-mismatch bug in this fix's own
> first draft (`_reacquire_tag` returned a 2-tuple, the caller expected 3) via its own new unit
> test, before it ever reached hardware. Re-tested live: full localize → approach → re-acquire →
> fix-applied sequence completed cleanly (tag 4, delta_cm=163.3).
>
> **Separately, the operator also reported the camera-jog log line spamming the journal on every
> main-loop tick after any pan/tilt move.** Root cause (`drivers/pan_tilt.py::PanTiltJogger._run`):
> the per-axis `_target` value was applied but never cleared, so the worker's 0.25s wake-timeout
> (meant only to notice `stop()` promptly) kept re-sending and re-logging the same already-reached
> move forever. Fixed with a compare-and-clear under the existing lock; new
> `test_does_not_reapply_or_relog_a_reached_target` pins it.
>
> 658 total tests pass, ruff/pyright clean, all of the above live-hardware-validated the same
> session (see the top-of-file status line for the full end-to-end result).
>
> **✅ 2026-09-09, a later session the same day: step B.1/B.2's two remaining deferred pieces
> (§5.9's wrong-angle fix, and solving heading from the tag's own orientation) are now DONE,
> hardware-confirmed, and a real backwards-sign bug was found and fixed in the process.**
>
> - **§5.9 fix.** `add_tag_mark` always stored the ROBOT's own `pose.theta_deg` as a stand-in for
>   the tag's heading -- never the tag's actual facing. New `mapping/tag_map.py::
>   tag_heading_from_observation(robot_theta_deg, normal_bearing_deg)` derives the real tag
>   heading from a detection's `pose_R`, reusing the exact `theta - bearing` transform already
>   hardware-confirmed for tag position. `behaviors/map_space.py::_auto_mark_visible_tags` now
>   stores it (falling back to the old robot-pose placeholder only when a detection carries no
>   `normal_bearing_deg`). Manual `robo mark-tag` is UNCHANGED on purpose -- it already uses the
>   robot-pose approximation for position too, a separate, still-deferred question the plan itself
>   carves out.
> - **Vision plumbing.** `pose_R`'s tag-local Z axis, converted to a `normal_bearing_deg` scalar
>   (new `mapping/tag_map.py::tag_normal_bearing_from_pose_R`), now crosses the vision-process
>   boundary alongside `range_cm`/`bearing_deg` (`vision/vision_proc.py`) -- small metadata only,
>   matching the stage-4 vision architecture's own design constraint, no raw `pose_R` matrix ever
>   published.
> - **Heading-solving (Workstream B step 2) closes the (x, y, theta) system from one sighting**,
>   instead of only ever holding theta fixed at dead-reckoning. New
>   `mapping/tag_map.py::robot_theta_from_tag_heading` (the algebraic inverse of
>   `tag_heading_from_observation`), wired into `behaviors/localize.py::
>   try_pose_fix_from_visible_tags` behind `RELOC_SOLVE_HEADING_FROM_TAG` (config.py).
> - **⚠️ The plan's own literal spec for `pose_R`'s sign was backwards, found via hardware, not
>   assumed.** Shipped first with the flag OFF specifically because this was unconfirmed. Tested
>   by squaring the robot up dead-on to a known, already-mapped tag (`bearing_deg=0.4`, i.e.
>   genuinely head-on) and forcing the flag on for one `robo relocalize`: the tag's outward face
>   must physically point back toward the camera in that configuration, an unambiguous ~180deg
>   prediction anyone can eyeball-confirm. The original (`pose_R @ [0,0,1]`, the plan's literal
>   text) measured **-1.9deg** -- unmistakably the 0deg case, not 180. Negated it
>   (`pose_R @ [0,0,-1]`), redeployed, re-ran the IDENTICAL live test: **+179deg**, matching the
>   prediction to within ~1deg. Independently corroborated by a full `robo map --clear` → `robo
>   map` run immediately after: a previously-marked tag's heading came back ~174deg different
>   from its OLD (pre-fix) stored value -- exactly the expected 180deg flip, from a completely
>   different sighting angle/position than the squared-up test. Same diagnostic method as the
>   tag-POSITION bearing sign bug earlier this session (compute both candidates, confirm against
>   physical reality), applied to orientation instead of position. **`RELOC_SOLVE_HEADING_FROM_TAG`
>   now defaults True.** Any tag marked before this session's §5.9 fix still holds the old
>   robot-pose placeholder as its `theta_deg`, not a real heading -- re-mark or `robo map --clear`
>   before trusting a fix against an old tag.
> - **Fresh-map anchoring (D-9) is also DONE and hardware-validated.** New
>   `behaviors/map_space.py::_anchor_fresh_map` -- a one-shot, camera-only pan sweep at session
>   start on a brand-new map, reusing `_auto_mark_visible_tags` at each position. Unlike the
>   resume-case gate, it NEVER refuses to roam on failure (a fresh map has nothing to localize
>   against by definition) -- it is a best-effort "look somewhere useful for tag 1" nudge, per D-2's
>   assumption the robot starts at the charging station. `robo map`'s dispatch
>   (`robotmain.py`) now sets `map_localize_state["fresh"]`/`"session_tags_marked"` accordingly.
>   §5.10 ("a fresh session that never sees a tag produces an unresumable map") is now announced
>   loudly (log + `speak_status`) if a fresh session ends having marked zero tags -- new
>   `_warn_if_fresh_session_marked_no_tags`. Live-validated twice: the anchor sweep fired and
>   marked a tag at startup both times (`map: startup anchor sweep marked 1 tag(s)`), and the
>   ongoing roam loop marked further tags with real headings each time.
> - **A genuine, unrelated corner-escape "gave up" also happened live during this validation** --
>   the escape ladder ran its full sequence (reverse, sector scan, both directions, forced retry)
>   and every arc safety-stopped on a real obstacle. This is the documented, correct "ask for
>   help" outcome (AGENTS.md safety rule 6), not a defect, and is unrelated to any of this
>   session's changes -- noted here only because it happened mid-test and needed distinguishing
>   from a real regression.
>
> Also fixed the same session, unrelated to Workstream B but found while investigating a
> recurring log line: `robot_telemetry.py::log_i2c_rates` crashed with `'NoneType' object has no
> attribute 'get'` whenever `sensor_hub.i2c_rate_stats()` genuinely returned None (payload not
> yet published, or the child restarted) -- every OTHER stats dict in that function already
> guarded against None, this one didn't. Fixed, regression-tested (git-stash confirmed the new
> test reproduces the exact production error text and fails on the old code).
>
> §4.1's CPU re-measurement was also captured this session -- see Workstream A's own status note
> above for the numbers and the honest caveat about what it does and doesn't close out.
>
> 679 total tests pass (was 658), ruff/pyright clean.
>
> **This workstream's own hardware trust gate is now CLEARED (2026-09-09):** the camera intrinsics
> are recalibrated (see the top-of-file status line and §13.6/D-8's own note below), and
> `tools/camera_calibrate.py` itself confirmed a real tag sighting against the new numbers cross-
> checked by the 8x8 ToF. What's still open is exercising the range/bearing math THROUGH this
> workstream's own code paths (`robo relocalize`, the map-resume gate) with the new intrinsics —
> only the standalone calibration tool has done a live tag sighting so far.
>
> **⚠️ Two real, hardware-confirmed bugs found and fixed the SAME DAY, exercising that math live
> for the first time via `robo map` auto-marking and `robo relocalize`:**
>
> 1. **Bearing sign was backwards.** `mapping/tag_map.py::tag_position_from_observation` /
>    `robot_pose_from_tag_observation` computed `abs_bearing_deg = theta + bearing_deg`; the
>    correct combination is `theta - bearing_deg`. `theta_deg` is standard math/CCW-positive
>    (confirmed: IMU heading increases on a physical CCW turn, the same theta `integrate_pose`/
>    raycasting use), so CCW is a LEFT turn — the world angle reached by increasing theta is the
>    robot's left, not its right, meaning "+90=right" must SUBTRACT from theta. The old "+"
>    version passed its own unit tests (both sides of the round-trip used the same wrong sign, so
>    self-consistency couldn't catch it) and looked fine on near-zero-bearing sightings (tag
>    nearly dead-ahead is ~sign-invariant) — which is why auto-marked tags 1 and 2 looked
>    correctly placed to the operator while tag 3 (marked at a larger bearing) was subtly off,
>    misdiagnosed at the time as pure odometry drift. Caught via a live `robo relocalize` with
>    tag 1 operator-confirmed to the robot's physical right (~11° bearing): the fix landed on the
>    WRONG side under the old sign. Diagnosed decisively by rendering both candidate signs offline
>    against the real persisted map and having the operator confirm which one matched the actual
>    room. Fixed in both functions + `expected_observation` (kept as its exact inverse, though
>    unused live) + all sign-convention unit tests in `test/test_mark_tag.py`/`test_relocalize.py`.
>    **Any tag auto-marked before this fix at a non-trivial bearing has a real mirrored position
>    error on top of ordinary drift — re-mark or re-map (`robo map --clear`) after this fix.**
> 2. **`MappingWorker`'s parent-side pose mirror never synced with a resumed map's real pose.**
>    It always initialized to `Pose()` (0,0,0), even when the mapping backend (child process or
>    in-process) loaded a real, non-zero pose from a persisted `map.npz`. `behaviors/localize.py`
>    reads this exact mirror for `theta_deg` on every `robo relocalize`/localize-before-roaming
>    call — so immediately after ANY restart with an existing map, that heading input was stale/
>    zeroed rather than the true one, corrupting the very fix meant to correct pose on resume.
>    Found while re-validating bug 1's fix: `robo relocalize` logged `pose before=(0.0,0.0,0.0)`
>    right after a restart while the mapping child's own log showed it loading
>    `pose=(-5.6,-27.0,366.0)` moments earlier. Fixed with new `mapping/map2d.py::
>    read_persisted_pose` (same D-14(a) read-the-file pattern as `read_persisted_tag_marks`/
>    `_grid`) feeding a new `MappingWorker(..., initial_pose=...)` constructor param, wired in
>    `robotmain.py` for both the `PROC_MAPPING_PROCESS` and in-process branches. Verified live:
>    post-fix restart's `robo relocalize` correctly reported `pose before=` matching the loaded
>    map's persisted pose.
>
> 645 tests pass (was 640), ruff/pyright clean, both fixes deployed and live-verified on hardware
> the same session.

**Requirements 2, 3; D-7, D-8, D-9. Status: complete except work item 6 (see note above) --
wiring the shared pose-fix into `robo goto`/return-to-home is blocked on Workstreams E/G not
existing yet, not on anything left to do here.**

> **✅ RESOLVED 2026-09-09.** robot1's camera is the OV9281 (see §13.6's second update);
> `config.py`'s `CAMERA_FX`/`FY`/`CX`/`CY`/`HFOV_DEG`/`VFOV_DEG` are now recalibrated for it
> (`tools/camera_calibrate.py`, run against a real tag, cross-checked by the 8x8 ToF) and are
> resolved from a new `CAMERA_INTRINSICS_BY_MODEL` table keyed by `CAMERA_MODEL` rather than being
> a single unbranched set of numbers — see the top-of-file status line. `mapping/tag_map.py`'s
> pose/range math now computes against real OV9281 geometry.

**Files:** `mapping/tag_map.py`, `mapping/map2d.py`, `behaviors/map_space.py`,
`behaviors/relocalize.py`, `vision/vision_proc.py`, a new localize sub-behavior, `config.py`.

**Work:**

1. **Store the tag's orientation, not the robot's (§5.9).** The tag normal in camera coordinates is
   `pose_R @ [0,0,1]`; its horizontal bearing is `atan2(n_x, n_z)` (camera frame: x=right, y=down,
   z=forward). Convert to a map-frame tag heading using robot pose + live pan offset, exactly as
   `_auto_mark_visible_tags` already does for position. Add `tag_heading_deg` to the record; bump
   `MAP_FORMAT_VERSION`.

   > **Do not trust those sign conventions without pinning them.** This repo's history has several
   > inversions found only on hardware (`MAP_PAN_SIGN`, the IMU +CCW / command +CW split, the DMP's
   > aviation-vs-math yaw). Derive it, pin it with a synthetic unit test the way
   > `test_is_the_exact_inverse_of_expected_observation` pins `tag_position_from_observation`, **then**
   > confirm against a physically placed tag whose facing is known.

2. **New pure function `robot_pose_from_tag_observation(...)`** in `mapping/tag_map.py`. Given a tag's
   known map position `(tx, ty)` and heading `φ`, plus measured `(range_cm, bearing_deg)` and the
   tag's observed yaw, return the robot's `(x, y, theta)`:
   ```
   theta    = derived from the tag's observed orientation vs its known map facing
   robot_x  = tx - range * cos(theta + bearing)
   robot_y  = ty - range * sin(theta + bearing)
   ```
   **Range + bearing alone are not enough** — they leave the robot on a circle around the tag with
   position and heading coupled. The tag's *orientation* closes the system from a single tag. If step
   1's orientation proves too noisy, the fallbacks are two simultaneous tags, or a position-only fix
   trusting the gyro heading. **Decide on measurement, not in advance.**

3. **Take the fix from close range** (§5.3). Approach via the existing `followAprilTag` path, then fix
   at short consistent range. Add `RELOC_FIX_MAX_RANGE_CM` and require N consecutive consistent
   readings. Inherit `followAprilTag`'s known open issue (tag lost just before the success threshold,
   documented in AGENTS.md) — handle it, don't assume it away.

4. **The localize-first gate (D-8, resume case).** When the loaded map is non-empty, `run_map_mode`
   gains a startup phase: set `MODE_APRILTAG`; look for any tag in the loaded tag list; search **in
   place only** — pan sweep first, then bounded chassis rotation, **CW preferred** (§5.2). On a
   confident fix, set the pose, log before/after loudly, begin roaming. On failure: `speak_status`,
   save metadata only, return `STATE_IDLE`. **Do not roam.** Add `set_pose` to `_FORWARDED`.

5. **Fresh-map anchoring (D-9).** On an empty map, start mapping immediately, but prioritise finding
   and marking a tag early — a rotate-and-sweep tag check at session start. Per D-2 the robot normally
   begins at the charging station, so tag 1 should be visible on frame one. **Announce and log loudly
   if a session ends with zero tags in the map** (§5.10).

6. **Opportunistic mid-session fixes.** One shared `try_pose_fix_from_visible_tags()` used by the roam
   loop, `goto`, and return-to-home. **Log every correction's pose delta** — that is the drift
   instrument (§5.2). Route it through the single pose-update function D-5's corollary calls for.

7. **`robo relocalize` repurposed (D-7).** Real pose fix against **any** known tag, not just
   `HOME_TAG_ID`; no more `reset_home_pose()`. Refuse clearly on an unmapped tag (D-18).

**Acceptance:** unit — `robot_pose_from_tag_observation` is the exact inverse of
`tag_position_from_observation`; a robot at a known pose looking at a known tag recovers that pose.
**Hardware (the gate for the whole project):** build a small map, note the tags, power cycle, place
the robot somewhere *different* in the same space, run `robo map`, confirm it finds a tag, reports a
plausible pose, and that the resumed map **overlays** the original rather than ghosting it — compare
renders. Also: `robo map` with no visible known tag refuses and goes idle **without driving**.

**Risk:** highest-uncertainty workstream, and D-4's small tags make it harder. Budget attended
hardware time. Hold the two fallbacks from step 2 in reserve.

---

### Workstream C — Costmap and path planner

> **✅ MERGED TO `main` 2026-09-10** (was branch `nav-map/workstream-c-planner`; merged via commit
> `97db34f`). Pure software, no hardware dependency by design (see below) — now live-consumed by
> both D (`robo explore`) and E (`robo goto`), both hardware-validated.

> **✅ 2026-09-09: DONE, on branch `nav-map/workstream-c-planner` (off
> `nav-map/workstream-b-relocalization`).** `mapping/planner.py` (not `navigation/planner.py` --
> stayed hardware-import-free by living alongside `tag_map.py`/`scan_match.py` instead of fighting
> `navigation/__init__.py`'s `gpiozero` import). All of `build_costmap`, `astar` (8-connected,
> heapq, octile heuristic, corner-cutting forbidden), `repair_start_cell`, `simplify_path`
> (string-pulled via line-of-sight), `standoff_goal_cell`, and the `plan_path` orchestrator are
> implemented per the design below. `PLAN_OCCUPIED_PROB`/`PLAN_FREE_PROB` were deliberately set
> equal to `MAP_LOG_ODDS_OCCUPIED`/`_FREE` (0.85/0.45) — the exact single-vote probabilities — so
> one sensor hit is enough to block (safety) and one free pass is enough to count as clear (most
> free cells early in a session have exactly one). Inflation uses a full 8-connected structuring
> element (a circumscribing square, not the default 4-connected cross) so corners aren't
> under-inflated. 29 new tests, 602 total pass, ruff/pyright clean.
>
> **Update 2026-09-09 (Workstream D session): a real float32 precision bug found and fixed here.**
> `PLAN_OCCUPIED_PROB`/`PLAN_FREE_PROB` compared directly against a float32-computed probability
> array can misclassify a cell sitting exactly at the single-vote threshold (log-odds↔probability
> round-trip loses just enough precision). Fixed with a small epsilon margin in a new shared
> `classify_grid()`, now used by both `build_costmap` and `mapping/frontier.py::detect_frontiers`.
> See the Workstream D note below for the full story.
>
> **Measured, not guessed: 598ms to plan across the full 400×400 cap** (2000cm/`MAP_CELL_CM`)
> with a realistic sparse obstacle density (0.2%) and simplification — plain `heapq` A* in Python,
> nowhere near needing `scipy.sparse.csgraph`. **One real finding along the way, worth knowing if
> this is ever retuned:** random obstacle speckle **percolates into a fully sealed grid at
> surprisingly low nominal density** once inflation is applied — each occupied cell inflates to a
> 9×9 block at `PLAN_INFLATION_CM`/`MAP_CELL_CM` = 4 cells, and 0.5% density was already enough to
> block every route in testing. Not a planner bug; a real consequence of the robot's own size
> relative to the cell grid, worth remembering if `robo map`'s real obstacle density ever looks
> this dense (routes could disappear well before the map visually looks "full").
>
> **Not wired into anything live** — D and E don't exist yet, so nothing calls `plan_path` yet.
> `standoff_goal_cell` takes a tag heading as a plain argument and is unused until Workstream B's
> deferred step B.1 (tag-orientation extraction, blocked on hardware) or Workstream E supplies a
> real one.

**Requirements 4, 5 (shared foundation). Status: done, merged to `main`, consumed live by both D
(`robo explore`) and E (`robo goto`), both hardware-validated.**

**Goal:** one well-tested, hardware-free module turning a log-odds grid into a costmap and finding a
path. **D, E and G all consume this. Build it once.**

**Files:** new `navigation/planner.py` + `test/test_planner.py`. ⚠️ `navigation/__init__.py` imports
gpiozero — **keep the planner importable without hardware**, the way `drivers/tilt.py` and
`drivers/hazard.py` deliberately are, or put it in `mapping/`.

**Work:**

1. **Costmap.** log-odds → probability → free/occupied/unknown by threshold; inflate obstacles by the
   robot's circumscribed radius (17.4 cm ≈ 4 cells) via `scipy.ndimage.binary_dilation` (scipy is
   already an accepted dependency per SLAM_PLAN). Optionally a soft cost gradient beyond the hard
   inflation so paths prefer the middle of a corridor. Must consume the growable grid's origin offset.
   Config: `PLAN_OCCUPIED_PROB`, `PLAN_FREE_PROB`, `PLAN_INFLATION_CM`, `PLAN_UNKNOWN_IS_BLOCKED`.
2. **Planner.** 8-connected A* with `heapq`. Measure it on a realistic filled grid before reaching for
   `scipy.sparse.csgraph`. Return a cell path, or `None` **with a reason** (`start_in_obstacle`,
   `goal_in_obstacle`, `no_route`) — the caller must be able to say something useful.
3. **Path simplification.** Raw A* output is a staircase. String-pull it into straight segments over
   the costmap. This is what makes paths executable by this robot's primitives (§E) and it cuts the
   number of spins — which matters, because spins are the largest error source (§5.2).
4. **Start/goal repair.** The robot's own cell often reads occupied (it is standing there, and its
   body has been raycast) — snap the start to the nearest free cell within a bounded radius. A tag's
   position *is* a wall, so project goals to a reachable standoff in front of the tag face
   (`PLAN_GOAL_STANDOFF_CM`), using the tag heading from B step 1.

**Acceptance:** entirely unit tests, no hardware. Synthetic maps — empty room; central obstacle; two
rooms joined by a doorway (plans through); a doorway narrower than the inflated robot (correctly
reports no route); goal inside an obstacle; start inside an obstacle; unknown-blocked vs unknown-free;
a grid with a non-centred origin. Plus a timing test at the 400×400 cap.

**Notes:** keep it pure — grid in, path out. No I/O, no globals, no `navigation` import. It should run
in milliseconds on a dev box so D and E can iterate without a robot.

---

### Workstream D — Intelligent exploration

> **✅ 2026-09-11 hardening** (branch `nav-map/explore-hardening`, off `main`): real gaps found
> live-testing `robo explore` on the operator's actual house floor for the first time (previous
> testing was confined to a single room). Three real bugs fixed:
>
> 1. **`robo explore` hard-refused to move at all once it drifted more than ~1m past the one tag
>    anchored by the first `robo map` session** (`RELOC_FIX_MAX_RANGE_CM`) — for a large, sparsely-
>    tagged space this made forward progress essentially impossible. Fixed on two fronts: the
>    one-shot startup localization attempt (`localize_before_roaming`) is now best-effort, the same
>    stance `_anchor_fresh_map` already took for a brand-new map — never refuses to roam on failure,
>    continues on dead-reckoning instead. And the drive loop now grows its OWN anchor network as it
>    explores: `auto_mark_visible_tags` (moved from `map_space.py` into the shared
>    `behaviors/localize.py`, alongside `try_pose_fix_from_visible_tags`, so both commands use
>    identical logic) fires after every successful segment and at each viewpoint sweep;
>    `try_pose_fix_from_visible_tags` fires opportunistically too, mirroring `robo goto`'s existing
>    pattern exactly.
> 2. **`mapping/frontier.py::select_frontier` only ever offered ONE candidate cell per frontier
>    cluster (its `centroid_cell`)** — so a single real obstacle on the approach to that one point (a
>    couch, confirmed by the operator physically checking) permanently retired an entire 1000+-cell
>    open region for the rest of the service's uptime, and separately, a centroid landing inside
>    costmap obstacle inflation (common — frontiers border unknown space, which is often right where
>    nearby clutter gets detected too) made a cluster unplannable from the very first tick, even with
>    an empty blacklist. Fixed with a bounded two-pass selection (`EXPLORE_FALLBACK_MAX_CANDIDATES
>    =8`): the normal single-candidate-per-frontier pass costs exactly what it did before; only when
>    that finds NOTHING does a second, more thorough pass try a few more of each cluster's own cells
>    before giving up on it — so the extra A* cost lands only at the rare "about to declare complete"
>    moment, not on every tick.
> 3. **`EXPLORE_MIN_FRONTIER_CELLS` (3, ~15cm) was too permissive** once a room was partly surveyed —
>    tiny leftover scraps at the edge of already-known area kept qualifying as frontiers, and since
>    the robot was already standing on top of each one (degenerate, no real travel), it burned a full
>    `EXPLORE_VIEWPOINT_SWEEP_SECTORS` sweep on each in turn. Looked and felt exactly like a hung
>    spin-sweep loop even though real (glacial) progress was happening. Raised to 20 (~100cm) — real
>    doorways/gaps are unaffected since the unknown region beyond balloons to room-size almost
>    immediately.
>
> Also fixed: `robo map --clear` left `maps/latest_map.png` stale (the web UI kept showing the
> pre-clear map) — the first fix attempt (`mapper.save()`) was itself wrong, since it also writes
> `map.npz`, which fooled the very next `robo map`'s fresh-vs-resume check into thinking there was a
> real map to resume; corrected to `mapper.render()` (PNG only). And `robo map`/`robo explore` now
> drive/spin at `MAP_ROAM_SPEED`/`EXPLORE_SEGMENT_SPEED=0.7` (was 0.8-1.0, including the tag-approach
> maneuver inside `try_pose_fix_from_visible_tags`, which had its own separately-hardcoded full-speed
> calls). `scan`/`security`/apriltag search and `robo goto` are unaffected.

> **✅ MERGED TO `main` 2026-09-10** (was branch `nav-map/workstream-d-explore`; merged via commit
> `97db34f`). **Hardware-validated** — see the later status block in this section for the live run
> and the two real bugs (a stuck-forever counter, a safety-relevant stop-discarding infinite loop)
> found and fixed. The line below is the original 2026-09-09 "NOT hardware-validated" status and is
> superseded.

> **✅ 2026-09-09: software-complete on branch `nav-map/workstream-d-explore` (off C), NOT
> hardware-validated — built per explicit operator direction ("implement D, then test on hardware
> after the camera calibration"). New command `robo explore` / `STATE_EXPLORE`, NOT a rewrite of
> `robo map`'s roam policy (kept separate, lower risk, independently revertable). The camera
> calibration this quote refers to is now DONE (same day, see top-of-file status line) — the
> actual hardware test of `robo explore`'s driving/frontier-selection is what's still pending.**
>
> `mapping/frontier.py` (`detect_frontiers` + `select_frontier`, pure, mirrors `planner.py`'s
> constraints) + `behaviors/explore.py` (`run_explore_mode`, the live drive loop). Shares the same
> localize-first gate `robo map` got in the prior session (`behaviors/localize.py::
> localize_before_roaming`, moved there from `map_space.py` so both commands use it). Gets its own
> `read_persisted_grid()` in `map2d.py` (same D-14a "read the file, don't add IPC" pattern as A/B's
> tag-marks version, applied to the grid this time — the parent can't read `mapper.grid` back
> under `PROC_MAPPING_PROCESS` any more than it could read `tag_marks`).
>
> **A real bug was found and fixed building this, benefiting Workstream C too:** float32
> log-odds↔probability round-trips lose just enough precision that a cell set to *exactly* the
> single-vote threshold can misclassify as unknown instead of occupied/free (measured:
> `logodds(0.85)` round-trips to `prob=0.84999996`, just under a bare `>=0.85`). Fixed with a small
> epsilon margin in a new shared `mapping/planner.py::classify_grid`, now used by both
> `build_costmap` and `detect_frontiers` so the two can never classify a cell differently.
>
> **A second, more consequential bug was found and fixed the same way:** planning to a frontier
> target with the default `unknown_is_blocked=True` costmap fails structurally, always — a
> frontier cell is BY DEFINITION adjacent to unknown, and `build_costmap`'s obstacle inflation
> (~4 cells at this robot's size) spreads from that adjacent "blocked" unknown territory back onto
> the frontier cell itself, sealing off every single frontier regardless of how open the room
> actually is. This is the concrete mechanism behind D-16's "frontier exploration uses its own
> costmap variant" — not fully understood until this bug surfaced in testing. Fixed:
> `select_frontier` always plans with `unknown_is_blocked=False`.
>
> **Explicit, deliberate design decisions (not gaps discovered later — reasoned through and
> written down before implementation):**
> - Segment-driving uses blocking `robotSpin`/`robotDriveDistance` (already `safety=True`
>   internally) rather than `navigation.runtime.apply_shared_proximity_safety` — the latter is
>   built for continuous open-loop steering (`forwardDrive`/`robotMove`, no natural stopping
>   point), not distance-terminated segments. A hazard mid-segment is closed instead by explicitly
>   running the same `run_live_sweep` `do_hazard_sweep` uses, right after a `stopped_for_safety`
>   result.
> - No stuck-detector reuse. `run_shared_scan_drive`'s stuck-escalation logic is ~110 lines inlined
>   with zero test coverage, not a standalone function — confirmed by a dedicated research pass
>   this session. `behaviors/apriltag.py`'s approach mode already ships as real precedent for
>   goal-directed driving without one. D uses its own equivalent instead: consecutive-failure
>   counting per target, a blacklist, one `run_corner_escape` attempt.
> - **Heading is deliberately unvalidated and flagged as the highest-risk piece**: converting a
>   world-frame bearing into a `robotSpin()` call needs a sign flip between `mapper.pose.theta_deg`
>   (standard math, CCW+, inherited from the IMU) and `robotSpin`'s own command convention
>   (+ = CW, hardware-confirmed). No existing code in this repo does this conversion yet
>   (`_segment_to_waypoint` in `behaviors/explore.py`) — Workstream E needs the identical
>   conversion and doesn't exist either. **Verify this first when hardware testing starts**: run
>   `robo explore` in an open room and confirm it turns the expected way before trusting anything
>   else about the drive.
>
> 20 new tests (`test/test_frontier.py`, `test/test_explore.py`, plus `test/test_localize.py` for
> the moved `localize_before_roaming`), 625 total pass, ruff/pyright clean.
>
> **✅ 2026-09-09, later the same day: hardware-validated, including a real safety bug found and
> fixed.** First live `robo explore` run (fresh space, map cleared first) confirmed the flagged
> highest-risk item directly: the world-frame-bearing → `robotSpin()` sign conversion in
> `_segment_to_waypoint` turned the chassis the correct way with no manual correction needed.
> Localization against the one known tag (behind the robot, out of the pan-sweep arc) is what
> drove the chassis-rotation-fallback and approach-before-fix work landed under Workstream B above
> — same session, same root cause (needing a seed map before frontiers exist at all, per the
> operator's own question "but robo explore's purpose is to build a map" — answered: frontier
> exploration needs a known/unknown *boundary* to detect, so it cannot bootstrap from a blank grid;
> run `robo map` first to seed one).
>
> **Three more real bugs, one of them safety-relevant, found and fixed the same session:**
> 1. **`consecutive_failures` reset on every replan, even to the SAME target.** Live: an
>    unreachable frontier (an obstacle sat right at its edge, invisible to the map until a hazard
>    sweep looked at it) got re-planned and re-driven identically -- `drive_in` matching to 13
>    decimal places -- for 20+ cycles over 80s, safety-stopping correctly each time (~2.5-3cm
>    clearance, never contact) but never reaching `EXPLORE_TARGET_MAX_FAILURES` because the counter
>    was zeroed on every single replan. Fixed: only reset when `choice.goal_cell` actually changes.
> 2. **⚠️ SAFETY: the degenerate-frontier branch never blacklisted its target and discarded a
>    successful `robo stop`.** Live: the operator reported "stuck in an infinite spin loop,"
>    `robo stop` was sent twice, and the journal confirmed the abort genuinely fired and stopped
>    the motors both times -- but spinning resumed moments later anyway. Root cause:
>    `run_explore_mode`'s "the frontier target is already underfoot" branch (1) never added that
>    target to the blacklist, so the very next tick re-selected the identical frontier and swept
>    again, forever, and (2) unconditionally returned `STATE_EXPLORE` regardless of whether the
>    sweep completed or was aborted -- so even a successful stop was silently thrown away, and the
>    next tick just started a fresh sweep as if nothing had happened. This is why the operator's
>    own `robo stop` appeared to do nothing. Fixed: the target is now blacklisted unconditionally
>    before the branch can return, and an aborted sweep now returns `STATE_IDLE` and saves,
>    matching every other abort path in the file. Regression tests confirmed fail-then-pass via
>    git-stash against the original code.
> 3. **Frontier scoring structurally favored "look around from here" over ever actually driving.**
>    Found investigating why a *second* live run also produced back-to-back spin-only sweeps
>    (bounded this time, not infinite, thanks to fix 2 -- but still zero drive commands in the
>    whole session before "no more frontiers" printed). Root cause, in `mapping/frontier.py::
>    select_frontier`: early in a session the robot's own standing cell is frequently itself a
>    valid frontier (free, adjacent to unknown), giving it a near-zero path length -- and
>    `score = cluster_size / (path_cm + k)` ranks a zero-distance candidate above any real one of
>    comparable size, since nothing beats a zero denominator term. That let explore pick, sweep,
>    and blacklist a string of literally-underfoot frontiers without the chassis ever translating,
>    then correctly report "no more frontiers" -- true only of the tiny disc the initial sweeps had
>    covered, not of the room. This is also the root cause of the operator's earlier "I don't see
>    the map changing" observation. Fixed: `select_frontier` now always prefers any frontier
>    requiring real travel over a degenerate (already-underfoot) one, falling back to a degenerate
>    pick only when nothing else is reachable. Verified via git-stash that the new regression test
>    fails on the old code and passes on the fix.
>
> **Final validation, full loop, same session:** `robo map --clear` → `robo map` (~9 min, hazard
> sweeps steadily added points, two sub-threshold spin-binds, a couple of transient bus errors that
> self-recovered, nothing safety-relevant) → `robo stop` (clean save) → `robo explore`. Localized
> immediately from the pose `robo map` left behind, hit one genuinely-blocked target, blacklisted
> it after 3 failures, ran a full corner-escape recovery live for the first time via this exact
> trigger path (`trigger=explore-target-failures` -- reverse 9.7in → sector scan → 21.2° arc,
> `escaped=True`), then correctly reported "no more frontiers, exploration complete" and stopped.
> No operator intervention needed anywhere in that run. 658 total tests pass, ruff/pyright clean.

**Requirement 4. Status: implemented and hardware-validated (see note above).**

**Goal:** replace the 55–115° random turn with a policy that deliberately grows the map.

**Recommendation: frontier-based exploration.** A *frontier* is a free cell adjacent to an unknown
cell. Cluster frontiers, score by information gain against travel cost, plan to the best with C,
drive, observe, repeat; stop when no frontier above a minimum size remains.

Why frontier rather than explicit wall-following, given the operator asked for "probe the boundaries
of a room": frontier exploration **produces** boundary-seeking behavior naturally — a room's interior
becomes known from a few viewpoints, so the surviving frontiers are exactly the unreached walls and
unentered doorways. It also handles multi-room spaces (D-3 names four rooms), which wall-following
does not, and it has a real termination condition, which "random bounce" never had.

**Files:** new `behaviors/explore.py` (or a rewrite of `map_space.py`'s policy layer),
`navigation/runtime.py`, `config.py`.

**Work:**

1. **Frontier detection.** Free cells 8-adjacent to unknown; cluster with `scipy.ndimage.label`;
   discard clusters below `EXPLORE_MIN_FRONTIER_CELLS` (sensor speckle). Pure, unit-testable.
2. **Scoring and selection.** ≈ `cluster_size / (path_cost + k)`. Hysteresis so it doesn't oscillate
   between two similar frontiers; a blacklist for frontiers it has failed to reach N times (there will
   be some — a frontier behind a chair leg the ToF sees through but the chassis can't fit past).
3. **Rotate-and-sweep at each viewpoint.** The pan sweep is only a 90° forward arc (§5.4). At a chosen
   viewpoint do e.g. 4 × (90° pan sweep + 90° chassis spin) for full surround. **CW spins** (§5.2).
   Reuse the existing `SWEEP_PAN_*` / `MAP_HAZARD_SWEEP_*` machinery — don't write a third sweep path.
   This is the biggest map-quality-per-minute lever; do it well.
4. *(Optional)* **Wall-follow primitive** for long uninterrupted boundary runs. Build only if frontier
   exploration measurably under-performs on long walls. **Not speculatively.**
5. **Keep every safety behavior.** The hazard gate, stuck detector and escape ladder in
   `run_shared_scan_drive` are load-bearing and hard-won — **reuse, never reimplement.** If the drive
   loop must change shape, factor the safety parts out and call them. **After any corner escape, force
   a replan** — up to 12 in of blind reverse plus arcs has happened and the plan is stale.
6. **Expect false stuck detections at thresholds** (§5.7). Do not respond by relaxing escape limits.

**Acceptance:** unit — frontier detection and scoring on synthetic grids; termination when none
remain; blacklist behavior. Hardware — map one known room and compare coverage-per-minute and final
map quality against a `robo map` run of the same room under the old policy. **Measure it; don't assert
it.** Confirm it terminates cleanly and says so rather than roaming forever.

**Safety (AGENTS.md rule 6):** this drives further from the start point than anything before it — that
is the point of it. State the bounds when the code lands: `EXPLORE_MAX_SESSION_SEC`,
`EXPLORE_MAX_DISTANCE_IN`, the battery gates, `ESCAPE_MAX_CONSECUTIVE_FAILURES`, `robo stop`.

---

### Workstream E — `robo goto <tag_id>`

> **✅ HARDWARE-VALIDATED AND FEATURE-COMPLETE 2026-09-10, MERGED TO `main`** (was branch
> `nav-map/workstream-e-goto`, off F; merged via commit `97db34f`).
> First successful hardware run: `robo goto 2` localized, A* refused to plan
> (`start_in_obstacle` — the robot's own cell reads occupied in a tight sandbox corner after
> obstacle inflation, `PLAN_START_REPAIR_MAX_CM` found no nearby free cell), fell back to the new
> direct-approach mode (see below), and arrived — `goto: arrived at tag_id=2 via direct approach`.
> A second run (`robo goto 1`) exhausted its replan budget and gave up cleanly and safely
> (`exceeded max replans, giving up`, zero collisions) — root-caused live to tag 1's stored
> position being inaccurate (accumulated dead-reckoning drift from when it was auto-marked, the
> same class of error already documented for tag 3 earlier this session), not a goto bug: the
> geometry confirmed goto drove toward where the map believes tag 1 is, not toward the wrong tag.
> Item 6 (vision-based final approach / `followAprilTag` handoff) was deliberately skipped, same
> reasoning as Workstream D's own decision not to reuse `followAprilTag`; dead-reckoning + the
> reused opportunistic pose fix is what ships instead. **Further refinement is expected to come
> from continued real-world testing**, not blocking further work on this workstream now.
>
> **Direct-approach fallback, added the same day after live testing (operator directive).** A*
> can refuse to plan AT ALL from a tight start position even though the destination is perfectly
> reachable — confirmed live, twice, in this exact sandbox. Rather than give up outright whenever
> `plan_path` itself fails (not when the tag/map is simply unknown — nothing to fall back to
> there), goto now turns toward the standoff point and drives there directly in bounded,
> safety-gated steps (`GOTO_DIRECT_FALLBACK_MAX_STEP_CM`/`_MAX_ROUNDS`), re-evaluating distance
> every round. This bypasses the occupancy grid, not the live proximity/overhead safety gates — a
> real obstacle still stops it, and a safety stop still marks the obstacle via a hazard sweep so a
> later A* attempt has a real chance to route around it. See `behaviors/goto.py`'s
> `_direct_approach_to_standoff` and its module docstring for the full design.

**Requirement 5. Status: hardware-validated and feature-complete.**

**Design — waypoint following, not a continuous controller.** The motion primitives are
`robotSpin(deg)` and `robotDriveDistance(inches)`: blocking, encoder-terminated, individually
calibrated. So: **per simplified path segment → spin to bearing → drive distance → update pose →
re-check.** That fits what exists, keeps every safety gate armed, and avoids writing a velocity
controller. Do it this way.

**Files:** new `behaviors/goto.py`, `config.py`, `test_injector.py`, `robotmain.py`, `robo`,
optionally a web button in `vision/stream_server.py`.

**Work:**

1. **Command plumbing.** `robo goto 3` → `GOTO 3` → regex beside `_MARK_TAG_COMMAND_RE` →
   `(OWW_COMMAND_GOTO, (3,))` → `verbalArg` → `STATE_GOTO`.
2. **Preflight, refusing clearly and individually.** Map loaded and non-empty; target tag present in
   the tag list; **pose trusted** (a fix taken this session); a path exists. Requirement 5 says "≥2
   tags," but the real precondition is "the robot knows where it is and where the target is" — state
   it that way rather than hardcoding a count.
3. **Pose trust before driving.** With no fix this session the pose is (0,0,0) from process start and
   is meaningless. **`goto` must localize first**, reusing B's localize-first behavior. Same rule as
   §5.1, same reason.
4. **Plan → simplify → execute.** Goal = the tag position projected to a standoff in front of its face
   (needs the tag heading from B step 1). Per segment: spin, drive, apply measured odometry
   (`apply_measured_motion_odometry`), then `try_pose_fix_from_visible_tags()` — an opportunistic fix
   from *any* known tag passed en route, not just the destination (§5.2).
5. **Dynamic obstacle avoidance — reuse, don't rebuild.** The forward proximity gate and 8×8 overhead
   guard already stop the robot; `robotDriveDistance(..., safety=True)` returns
   `status="stopped_for_safety"`. On such a stop: mark the obstacle into the map, **replan from the
   current pose**, continue. That is the whole strategy, and it reuses the safety-critical path rather
   than adding a divergent second one.
   **2026-09-22 correction:** operator STOP now completes an interrupted primitive with
   `ok=False, status="canceled", reason="operator-stop"`; ordinary `allStop()` keeps its
   existing semantics. Also check `navigation.abort_requested()` between behavior steps.
   The earlier `ok=True, status="stopped"` operator-STOP warning is superseded.
6. **Final approach.** Once the tag is visible and centred, hand off to `followAprilTag`. A* gets the
   robot into visual range; vision closes the last metre or two far better than dead reckoning.
7. **Bounds (safety rule 6):** `GOTO_MAX_PATH_LENGTH_IN`, `GOTO_MAX_REPLANS`, `GOTO_MAX_SEC`, the
   battery gates, `robo stop` honoured at every segment boundary. On exhaustion: stop, announce, idle.
   **"I could not get there" is a correct outcome.**
8. **Observability.** One line per segment (bearing, distance, resulting pose), per replan (why, new
   path length), per pose fix (the delta). A silent success is not evidence of a correct one — AGENTS.md
   records a drive that short-braked at 4 in of a commanded 24 in and logged nothing.

**Acceptance:** unit — each preflight refusal gives the right reason; the replan loop terminates;
bounds enforced. Hardware, staged and attended in order: (i) `goto` to a tag ~2 m away, clear line of
sight; (ii) same with an obstacle placed mid-path *after* planning (forces a replan); (iii) between
rooms through a doorway; (iv) `robo stop` mid-`goto`. **Record final position error per run** — that
is the headline number, and per D-3/D-4 expect room-scale, not centimetre, accuracy.

---

### Workstream G — Low-battery return to home

> **✅ DONE IN SOFTWARE 2026-09-10, MERGED TO `main`** (was branch `nav-map/workstream-e-goto`;
> merged via commit `97db34f`). **NOT yet hardware-validated — the trigger has never actually fired
> on real hardware** (would need a genuine low-battery pack, per plan §9's P1 prerequisite, not yet
> run). Implemented exactly as this section specifies:
> `robot_support.py::check_battery_return_home` is a latching, N-consecutive-reading trigger
> (`BATTERY_RETURN_HOME_PCT=20`, `_CONSECUTIVE=3`) checked unconditionally every main-loop tick,
> same placement as `check_battery_shutdown`. On first fire it preempts directly into `STATE_GOTO`
> with `target_tag_id=HOME_TAG_ID`, resetting `goto_state` exactly the way `OWW_COMMAND_GOTO`'s own
> CLI dispatch does, then lets `run_goto_mode` (Workstream E, including its direct-approach
> fallback) take over completely unchanged — no second navigator, per this section's own directive.
> Deliberately bypasses `BATTERY_REFUSE_COMMANDS_PERCENT`'s gate by construction: that gate only
> lives in the normal CLI dispatch path (`require_battery_ok`), which this trigger never goes
> through, so the exemption is automatic and cannot leak to any other command (item 2's "carve the
> exemption narrowly" requirement). Item 4 (pose-trust precondition) is satisfied by reusing
> `run_goto_mode`'s own existing localize-first gate (`goto_state["localize_done"]=False` on
> trigger) rather than new code — it already does exactly "try to localize in place first; if that
> fails, stop and announce" per item 4's own wording. Item 5 (bounds) reuses Workstream E's own
> `GOTO_MAX_REPLANS`/`_MAX_SEC`/`_MAX_PATH_LENGTH_IN` unchanged, for the same "no second navigator"
> reason. Item 6 (arrival) is `run_goto_mode`'s own existing "Arrived" handling, unchanged.
> **Operator decision, same day: `HOME_TAG_ID` changed from 1 to 0.** 8 new unit tests
> (`test/test_battery_gating.py`), targeted suite green, full suite + ruff/pyright pending at
> commit time per this session's own new verification-timing rule (see AGENTS.md).

**Requirement 7; D-2, D-10. Status: implemented in software, latching trigger logic unit-tested,
the actual low-battery-drive-home behavior NOT yet exercised on real hardware.**

**Goal:** at 20% battery, stop whatever is running and drive to tag 1 [now tag 0]. No docking —
arrive and stop.

**It is `goto HOME_TAG_ID` with a battery trigger instead of a CLI command.** Almost no new code
beyond the trigger and the preemption. Do not build a second navigator.

**Files:** `robotmain.py` (dispatch/preemption), `behaviors/goto.py`, `drivers/sensor_battery.py` or
wherever the battery policy lives, `config.py`.

**Work:**

0. ✅ **DONE 2026-09-09: low-pass filter the battery voltage (§5.6.1).** A **72 s boxcar**
   (`BATTERY_FILTER_WINDOW_SEC = 72.0`, config.py) over raw voltage samples in
   `SensorHub._poll_battery_once()` (`drivers/sensor_hub.py`) — window sized in samples
   (`round(BATTERY_FILTER_WINDOW_SEC * BATTERY_POLL_HZ)` = 36 at the shipped 0.5 Hz poll rate), not
   wall-clock time, since the poll loop already runs at a fixed rate. `BatterySample` now carries
   both `voltage_v` (filtered — percent, `BATTERY_REFUSE_COMMANDS_PERCENT`/`_SHUTDOWN_PERCENT`, and
   the web `BATT:` box all read this) and `voltage_raw_v` (unfiltered, logged alongside filtered on
   the `[TELEMETRY][sensors]` `batt(...)` line, the `battery` InfluxDB measurement, and the
   dedicated `battery voltage=.. raw=..` telemetry log line — never used for a decision). Unit
   tests only (`test/test_battery_voltage_filter.py`) — no hardware validation yet; the 414 mV/36 s
   oscillation was measured idle, so **re-check the period on a discharging pack under motion during
   P1** before treating 72 s as final (§5.6.1's caveat still stands). Landed independently on its
   own branch off `main`, not stacked on the other in-flight workstream branches.
1. **Trigger, smoothed and latched (§5.6).** `BATTERY_RETURN_HOME_PCT = 20`. Require N consecutive
   readings or a rest-voltage estimate; **once fired it stays fired.** The 375 mV window between 20%
   and poweroff is roughly one motor-load sag, so an unlatched threshold will start and abandon the
   drive home repeatedly.
2. **Exempt it from the refuse-at-10% gate.** Going home *is* motion, so the existing gate would block
   the one behavior that must still run. Carve the exemption **narrowly** — this behavior only — so it
   cannot be borrowed later.
3. **Preemption.** It interrupts scan, map, security, follow and goto. Closer to an interrupt than a
   normal state transition; it lands in `robotmain.py`'s dispatch.
4. **Pose-trust precondition.** It cannot plan without knowing where it is. Mid-`robo map` it is
   localized by definition; mid-`scan`/`security` it is not. Rule: **try to relocalize in place first;
   if that fails, stop and announce where it is rather than drive blind.** A robot that dies
   stationary and findable beats one that dies wedged under a couch.
5. **Bounds and a stopping rule.** Cap replans and wall-clock. On exhaustion, **stop where it is and
   announce** — do not keep retrying and burn the last of the pack. Poweroff-at-5% remains the
   backstop.
6. **Arrival = the `goto` standoff at tag 1.** Stop and announce. Docking is explicitly out of scope
   (D-2) until the hardware exists.

**Acceptance:** unit — trigger latches and does not oscillate across a synthetic sagging-voltage
trace; the 10% exemption applies to this behavior and nothing else; bounds enforced. Hardware —
**only after P1 (§9) has characterised the discharge curve.** Then: a real low-battery event from a
known distance, attended, confirming it arrives with charge to spare. If it does not,
`BATTERY_RETURN_HOME_PCT` is the constant to move.

---

### Workstream F — Web map rendering

> **✅ DONE 2026-09-09, MERGED TO `main` 2026-09-10** (was branch
> `nav-map/workstream-f-web-render`, off D, commits `a87996f`/`0adb13e`; merged via commit
> `97db34f`) — done OUT OF ORDER before E, at the operator's request ("can we do F before E?"),
> since F only depends on A per this doc's own dependency graph. No hardware/motion risk (pure
> rendering + web server code) — one verification gap remains: a real browser check of the page
> layout/click-to-expand toggle was never done, only raw HTML/CSS served correctly via curl.
>
> Items 1-2 done together: one new shared `mapping/render_map.py::render_grid_to_image()` replaced
> what turned out to be TWO separate, drifting renderer implementations with the same bug
> (`SimpleMapper.render()`, the live web path, and `render_from_json`, offline tools/tests only) —
> not noticed until this workstream's research pass. It crops to the known extent, scales that crop
> to a `MAP_RENDER_MAX_PX` (1600) pixel budget, THEN draws tags/ids/robot/home at fixed, legible
> pixel sizes on the scaled image — both old call sites are now thin wrappers around it. Item 3 was
> already done in Workstream A (`MAP_RENDER_EVERY_SEC` decoupled from save cadence). Item 4
> (`/map.json`) done, reading `meta.json` + `read_persisted_tag_marks()` — same D-14(a)
> read-the-persisted-file pattern as B/D, no mapper IPC. "Current plan" in the payload deliberately
> skipped — no live-plan state exists until E/G ship. Item 5: display cap raised 340→700px plus a
> click-to-expand toggle (the "Better" tier, not the "Stretch" `<canvas>` tier — judged not worth a
> new client-side dependency yet).
>
> **A real bug was caught by the LIVE verification pass itself, not by any unit test.** The tag id
> label was drawn in the SAME colour as its own marker circle, offset by a fixed 8px — at the new
> higher zoom levels (the whole point of the pixel-budget rescale) the circle's own radius
> (`scale // 2`) regularly exceeds 8px, so the label landed INSIDE the circle and was invisible.
> Found by rendering a real synthetic map on robot1 and reading the PNG back as an image, not by
> trusting "no exception was raised" — none of the render tests inspect actual pixel content, only
> shape/exception-safety, which is why no unit test caught it. Fixed by offsetting from the
> circle's actual radius (commit `0adb13e`).
>
> **No hardware/motion risk in this workstream** — pure rendering + web server code, nothing in the
> navigation/motor path. Verified `/map.json` and `/map` against both a real synthetic test map and
> the clean "no map saved" case; `robot.service` restarted cleanly. **One verification gap, stated
> honestly**: no real browser-automation tool was available that session to visually confirm the
> page layout/click-to-expand toggle — only the raw HTML/CSS was confirmed to serve correctly via
> curl. Worth a real look next time a browser tool is available.
>
> 12 new tests (`test/test_render_map.py`, `test/test_stream_server_map.py` — the latter the first
> test in this repo to stand up a real `MjpegStreamServer` on an ephemeral port), 637 total pass,
> ruff/pyright clean.

**Requirement 6. Status: done (see note above). Independent of B/C/D/E/G once A lands.**

**Files:** `mapping/map2d.py` (the render half of `save()`), `mapping/render_map.py`,
`vision/stream_server.py`.

**Work:**

1. **Bound the output size.** Stop upscaling by a fixed 6× (§4, B2). Render to a pixel budget
   (`MAP_RENDER_MAX_PX`, e.g. 1600), computing scale from the *cropped known extent*. Because the map
   now grows with exploration, this keeps detail high early and degrades gracefully as it fills.
2. **Draw overlays after scaling, at fixed pixel size.** Today tags are a 3-px circle with 0.4-scale
   text drawn on the *unscaled* grid and then nearest-neighbour upscaled — which is exactly why they
   will be illegible on a large map. Grid first, scale, then draw tags, ids, robot footprint, home,
   and (for E/G) the planned path at real pixel sizes. **This is the substance of requirement 6.**
3. **Throttle rendering separately from saving.** They are the same call today. The grid should
   persist often (cheap after A); the PNG far less often. `MAP_RENDER_EVERY_SEC` distinct from
   `SCAN_MAP_SAVE_EVERY_SEC`.
4. **Add `/map.json`** — small metadata (extent, origin, tags with ids and positions, robot pose,
   current plan) so the page can draw overlays and a legend without re-fetching the PNG.
5. **Make it viewable.** It is capped at `max-height:340px` (`stream_server.py:264`); a 20 m map in
   340 px is unreadable. Minimum: let it expand. Better: click-to-zoom or a pan/zoom container.
   **Stretch:** serve the grid and render on a `<canvas>` — only if the PNG route proves inadequate.

**Acceptance:** render wall time and PNG byte size measured at the 400×400 cap with a realistically
filled map; tag ids legible at default zoom; page responsive at the 1 Hz refresh; layout still obeys
the operator's 2026-08-23 rule that the drive/camera pads stay level with the video at any width
(AGENTS.md, "Web page layout").

---

## 8. New config constants

Group under `# --- navigation & mapping upgrade ---` in `config.py`, each carrying the measurement or
reasoning that set it, per house style.

```
# map storage / growable grid
MAP_CELL_CM                      5 (unchanged — see §4)
MAP_INITIAL_WIDTH_CM/_HEIGHT_CM  600
MAP_MAX_WIDTH_CM/_HEIGHT_CM      2000 (safety valve, not a target)
MAP_GROW_CHUNK_CM                200
MAP_RAYCAST_MAX_CM               250 (was a literal in map2d.py)
MAP_DIR, MAP_ARCHIVE_DIR, MAP_FORMAT_VERSION
SCAN_MAP_SAVE_EVERY_SEC          retune after measuring
MAP_RENDER_EVERY_SEC             new, decoupled from save
MAP_RENDER_MAX_PX

# relocalization
RELOC_FIX_MAX_RANGE_CM           take the fix only from close range (§5.3)
RELOC_FIX_CONSECUTIVE_READINGS
RELOC_SEARCH_MAX_SPINS           bounded in-place search, then give up
RELOC_REQUIRED_FOR_RESUME        True — the §5.1 gate. Do not default False.

# planner / costmap
PLAN_OCCUPIED_PROB, PLAN_FREE_PROB
PLAN_INFLATION_CM                17.4 = robot circumscribed radius
PLAN_UNKNOWN_IS_BLOCKED          True for goto (D-16)
PLAN_GOAL_STANDOFF_CM

# exploration
EXPLORE_MIN_FRONTIER_CELLS
EXPLORE_VIEWPOINT_SWEEP_SECTORS
EXPLORE_MAX_SESSION_SEC
EXPLORE_MAX_DISTANCE_IN

# goto
GOTO_MAX_PATH_LENGTH_IN
GOTO_MAX_REPLANS
GOTO_MAX_SEC

# battery filtering (§5.6.1) — land independently, fixes shipped behavior
BATTERY_FILTER_WINDOW_SEC        72 — boxcar; nulls the measured 36 s oscillation + harmonics

# return to home
BATTERY_RETURN_HOME_PCT          20 (D-10) — confirm against P1's discharge curve
BATTERY_RETURN_HOME_CONSECUTIVE  smoothing/latch (§5.6)
RETURN_HOME_MAX_REPLANS, RETURN_HOME_MAX_SEC
```

---

## 9. Prerequisite measurements

Cheap, mostly unattended, and each replaces a guess in this document.

- **P1 — Battery discharge curve under load.** Drive until poweroff, logging voltage against time and
  distance. **Blocks Workstream G's hardware validation** and is what confirms or moves
  `BATTERY_RETURN_HOME_PCT = 20`. Currently nothing stands behind that number.
  **Also re-measure the §5.6.1 oscillation period on a DISCHARGING pack** — the 36 s figure was taken
  with the robot almost certainly on the charger, so it may be charger duty cycle rather than pack
  behaviour, and `BATTERY_FILTER_WINDOW_SEC` depends on it.
- **P2 — Map save/render/raycast CPU. ✅ DONE 2026-08-23 — see §4.1 for the measured table.** Baseline
  is 591 ms/s at the cap (~59% of a core) plus 761 ms per hazard sweep. **Re-measure after the four
  fixes in §4.1 to confirm the target (<5% of a core, ~10 ms/sweep) is actually reached** — that
  re-measurement is the outstanding half of P2. Wall time is the number that matters; RSS is a
  non-event (§4). Report CPU time alongside wall time so "slow" can be told from "not scheduled", per
  the `rd`/`wt`/`tofcpu` method AGENTS.md already uses for I²C.
- **P3 — A* plan time** on a realistically filled 400×400 grid. Decides whether pure-Python A* stands
  or scipy is needed.
- **P4 — Pose correction magnitude at each tag fix.** The drift instrument (§5.2). Decides whether
  scan matching becomes necessary and gives the future odometry sensor (D-5) a baseline to beat.
- **P5 — Coverage rate (m²/min)**, frontier exploration vs the old random bounce, same room.
- **P6 — `goto` final position error**, per run.

---

## 10. Safety

Per AGENTS.md rule 6, every autonomous behavior must state what bounds its displacement. This upgrade
adds three behaviors that travel far further than anything before.

| Behavior | Bounded by |
|---|---|
| `robo map` (exploration) | `EXPLORE_MAX_SESSION_SEC`, `EXPLORE_MAX_DISTANCE_IN`, battery gates, `ESCAPE_MAX_CONSECUTIVE_FAILURES`, `robo stop` |
| `robo goto` | `GOTO_MAX_PATH_LENGTH_IN`, `GOTO_MAX_REPLANS`, `GOTO_MAX_SEC`, forward proximity + overhead gates, battery gates, `robo stop` |
| Return to home | `RETURN_HOME_MAX_REPLANS`, `RETURN_HOME_MAX_SEC`, poweroff-at-5% as backstop, `robo stop` |

**Inherited hazards this plan must not worsen:**

- **Reverse is blind.** Both proximity sensors face forward and pitch down. Escape's 12 in reverse and
  the roam loop's ~2 in backup are unguarded. **Neither exploration, `goto`, nor return-to-home should
  add new reverse motion** — if a segment needs to go backwards, turn and drive forward.
- **Corner escape is ARMED** and fires from the shared roam loop, so it will fire during exploration.
  Any plan in flight is invalid afterwards — force a replan.
- **CCW spins over ~400° always fault** (`encoder-desync`, carpet). Prefer CW wherever the policy picks
  freely.
- **`robo stop` must abort all three at every step boundary.** Updated 2026-09-22: operator STOP
  completes interrupted primitives with `ok=False, status="canceled", reason="operator-stop"`.
  Keep checking `navigation.abort_requested()` between steps; ordinary `allStop()` is unchanged.
- **Thresholds/bumps will cause false stuck detections** (§5.7). Do not fix that by relaxing escape
  limits — AGENTS.md already records that trap.

**New non-motion hazard: map corruption.** It destroys accumulated work rather than hardware.
Mitigations: §5.1's localize-first gate, atomic writes (A3), archive-not-delete (D-13).

---

## 11. Validation strategy

Order, safest first (AGENTS.md's validation order):

1. **Static** — ruff + pyright **on the robot** (they live on robot1, not the dev box):
   ```
   ssh user@robot-hostname 'cd ~/robot/src/robosrc && ~/robot/robotenv/bin/python -m ruff check . && npx --yes pyright'
   ```
2. **Unit, on a dev box.** Planner, costmap, frontier detection, path simplification, growable-grid
   arithmetic, serialization round-trips, all tag geometry, the battery trigger's latch. Keep the
   planner free of `navigation/__init__.py`'s gpiozero import.
3. **Offline replay.** `tools/` already loads maps; a tool that replays a saved map through the costmap
   and planner and renders the result is cheap and catches most planner bugs before the robot moves.
   Recommended early.
4. **FIFO smoke** — `robo map`, `robo map --clear`, `robo goto <id>`, `robo relocalize` reaching the
   right state and refusing correctly, robot on a lift or in a clear area.
5. **Live motion, attended, known-safe area.** Last.

**After every deploy: restart `robot.service` and watch the journal ≥20 s**
(`tools/restart_and_audit.sh 120 45`). Per the sshfs note in AGENTS.md, **verify a config edit landed
before restarting** — the network write can race the restart and silently run the old value.

---

## 12. Suggested order of work

1. **A** — storage, growable grid, persistence. Unblocks everything; mostly mechanical; low risk.
2. **B** — tag anchoring and relocalization. Highest uncertainty, most hardware time, and **the whole
   persistence story is unsafe until it lands.** Start early even though it finishes late.
3. **C** — costmap and planner. Pure, unit-testable, no hardware. Fully parallel with B. **Must be on
   `main` before D or E start.**
4. **F** — web rendering. Independent after A; good parallel work; makes everything else easier to
   debug because you can finally *see* the map.
5. **D** and **E** — exploration and `goto`, in parallel, once C is merged.
6. **G** — return to home, after E, gated on P1.

Run **P1** (discharge curve) early and in the background — it is unattended-safe and G depends on it.

**Two things can start immediately, in parallel with everything above, on existing hardware:**
- **§13.4's record-and-replay evaluation** of visual place recognition. Pure data collection plus
  offline analysis on a dev box — no robot motion beyond a normal `robo map` run, no new hardware, and
  it answers whether tag-free relocalization is viable in this house before anyone commits to it.
- **Wiring `mapping/scan_match.py`** (§13.5 step 1) — already written, no camera, and it attacks the
  drift that makes the persistent map fragile. If it works, D-3's sparse-tag constraint hurts much
  less. **Caveat, 2026-09-08: this already underperformed in real drive tests** (Documentation/plan-archive/SLAM_PLAN.md
  Phase 4, 2026-08-06 — never beat dead-reckoning, one run made it worse). Re-read §13.5's status
  update before investing further here rather than assuming this is still an untried cheap win.

**If only one thing gets done: A + B.** A persistent map that reliably resumes is the foundation;
exploration, `goto` and return-to-home are all useless without a trustworthy map and pose.

---

## 13. Localization roadmap — beyond AprilTags

Added 2026-08-24 after an operator discussion about camera-based localization. **All CPU figures here
were measured on robot1, not estimated.**

### 13.1 Why this section exists

D-3/D-4 (1–2 tags per room, ~10.3 cm) mean tag relocalization **will often fail** — detection reaches
~2–3 m, trustworthy pose only under ~1.5 m. D-5 accepts the resulting drift pending a future odometry
sensor. This section is the ladder of options for reducing that drift, ranked by value per effort.

### 13.2 Measured CPU budget (robot1, Pi 4, OpenCV 4.9.0, 4 cores)

| operation | measured |
|---|---|
| ORB `detectAndCompute`, 640×480, 1000 features | **58.5 ms** |
| ORB, 500 features | 53.4 ms |
| `BFMatcher.knnMatch` 1000×1000 | 11.9 ms |
| LK sparse optical flow, 300 pts | 12.5 ms |
| `goodFeaturesToTrack`, 300 | 32.8 ms |
| `findEssentialMat`, 300 pts, RANSAC | 9.9 ms |

An LK-based VO front end is ~25 ms/frame steady state (~55 ms on re-detect frames) — 30 Hz is
achievable. A full ORB-SLAM-style front end is ~70 ms/frame **before** local mapping or bundle
adjustment, which is marginal-to-unviable on a Pi 4.

### 13.3 Hardware constraints — one was retracted, read this before designing

- **RETRACTED: "the pan/tilt mount is a structural blocker."** An earlier draft claimed the moving
  camera↔IMU transform made VIO infeasible. **The operator corrected this and is right:** the roam
  loop holds the head at home while driving; panning happens only at hazard sweeps and escape sector
  scans, both with the **chassis stationary**. So VO simply gates off whenever a servo move has been
  commanded and re-initializes on resume — no odometry is lost, because the robot isn't moving then.
  Residual (second-order, not a blocker): a servo *holding* position isn't perfectly rigid under
  vibration, so the extrinsic carries some noise even at home.
- **FOV 48.8° is genuinely narrow.** Spins run ~130–190°/s, so at 8 fps that is **16–24° per frame =
  33–48% of the frame**, and tracking will break during spins. At 30 fps it is 4–6°/frame and fine.
  `VIDEO_STREAM_FPS = 8.0` is config, not a hardware limit (capture measures 5–25 ms), so **frame
  rate is solvable in software; FOV is not.**
- **OV5647 is rolling shutter** — was the original theory that this limits achievable VO accuracy
  while moving. **RETRACTED BY MEASUREMENT, 2026-09-08.** `Documentation/plan-archive/TIMEBASE_PLAN.md`'s Step 4 calibration
  ran on both robot1's OV5647 and then its replacement, the global-shutter OV9281 — same rig, same
  protocol. Switching shutter type did **not** move the measured camera-IMU jitter at all; both
  runs landed on the pure frame-rate-quantization floor (~9ms at ~30fps), meaning rolling shutter
  was never the dominant error term at this frame rate. **The real limiter is frame rate /
  onset-detection resolution, not shutter type** — do not re-litigate a camera choice on this basis
  without a faster capture mode or sub-frame interpolation to actually see past that floor. It does
  not apply when stationary regardless — still what makes 13.4 work.
- **IMU is 225 Hz** (raised from 100Hz since this section was written; see AGENTS.md's IMU_POLL_HZ
  history). VIO usually wants 200–400 Hz — this is now in range. **Camera/IMU time synchronisation
  across the vision and i2c processes is no longer open "real work" — it is built and closed**:
  `Documentation/plan-archive/TIMEBASE_PLAN.md` Steps 0-3 (event-driven IMU sampling, real camera timestamps, a cross-process
  queryable heading history) are merged and hardware-validated, and its Step 4 calibration/soak
  test closed 2026-09-08. What remains open there is a *quantified jitter number* for the sync
  itself (bounded at "≤~9ms," true value unmeasured, see the retraction above) — not the plumbing.
- **Robo is planar.** This is a large simplification most off-the-shelf VIO packages do not exploit —
  3-DoF instead of 6-DoF, and wheel odometry supplies the scale that monocular vision cannot observe.
  An argument for a purpose-built solution over dropping in ORB-SLAM3/VINS.

### 13.4 START HERE — free place recognition at sweep viewpoints (existing hardware)

**The robot is stationary at every hazard stop and already spends 3–6 s there panning the head
through 7 steps.** That is the ideal moment for vision: no rolling shutter distortion, no motion
blur, a pose estimate in hand, and time already budgeted.

**Capture an ORB fingerprint at each pan step and store it against (map pose, pan angle).** Cost:
7 × 58.5 ms ≈ 400 ms inside a window already being spent. The place database then builds itself as a
side effect of normal mapping.

**Storing per pan angle is the important part** — it converts two weaknesses into strengths. Seven
overlapping views across a 60° arc give a wide-angle place signature synthesised from a narrow-FOV
camera; and because each fingerprint carries its pan angle, a match returns a **bearing**, so heading
is recovered, not just position.

`mapping/visual_place.py` (94 lines) already implements the fingerprinting and matching. It is unwired.

> **Instrument before wiring it live.** Record frames + poses during a normal `robo map` run and
> evaluate matching offline on a dev box: does it work *in this house*, at what threshold, with what
> false-positive rate? **A false positive is worse than no match** — it teleports the pose and
> corrupts the map, exactly the §5.1 failure. Zero robot risk, and it decides whether to invest further.

**Two latent flaws in `visual_place.py` to fix while wiring it:**
1. **`query()` is brute-force O(N)** at ~11.9 ms per comparison — **2.4 s per query at 200 places.**
   Add a coarse pre-filter on dead-reckoned position so only nearby entries are compared.
2. **`save()` does `d.tolist()` into JSON** — the identical mistake as the occupancy grid (§4.1 B1).
   Use uncompressed `np.savez`.
3. Drop `VISUAL_PLACE_ORB_FEATURES` to 200–300 for this use; 1000 is overkill for place matching and
   costs 3–5× in match time.

### 13.5 The ladder, in recommended order

1. **Wire up `mapping/scan_match.py`** (173 lines, already written, `tools/`-only today). 2D scan
   matching against the occupancy grid. **No camera, no scale ambiguity, no servo question, no new
   hardware.** Cheapest real drift fix available and it is already written.
2. **Wire up `mapping/visual_place.py`** per 13.4. Tag-free relocalization, which matters a great deal
   given D-3/D-4.
3. **Only then evaluate VIO**, and only with a wide-FOV global-shutter camera (13.6).

If 1 and 2 bring drift under control, 3 may never be needed. **Note both 1 and 2 also serve Workstream
B** — every pose fix must go through the single pose-update function D-5's corollary requires.

> **⚠️ Status update, 2026-09-08 — this ladder's own premise already took its first real swing,
> and step 3 was started anyway. Read both halves, not just one.**
>
> **Step 1 (scan-match) already underperformed in real testing**, not "still outstanding" as this
> section otherwise implies — `Documentation/plan-archive/TIMEBASE_PLAN.md`'s §8 records that Documentation/plan-archive/SLAM_PLAN.md's Phase 4 drive
> tests (2026-08-06) never beat plain dead-reckoning, and one run made pose estimation *worse*. So
> the "try cheap things first, VIO may never be needed" premise has already been tested once and
> come back disappointing for the cheapest rung. Step 2 (visual-place) has NOT been tried and is
> not invalidated by this.
>
> **Separately, and not because step 1 failed: the operator decided 2026-09-08 to move toward a
> first-draft VIO next**, ahead of finishing this ladder — `Documentation/plan-archive/TIMEBASE_PLAN.md`'s infrastructure
> (Steps 0-3, the soak test, the Step 4 harness) is now built and closed, and building a VIO
> consumer is what will produce a real tolerance number to check the still-unresolved jitter
> measurement against (see 13.3's retraction above). That reasoning is independent of step 1's
> result, and this section's original recommendation not to build VIO speculatively still applies
> to *not yet started* work — it just no longer describes what actually happened next.
>
> **Practical read for whoever picks this up:** treat step 2 (visual-place) as still valid,
> hardware-light, **parallelizable** work — not a blocking prerequisite VIO must wait behind. There
> is no technical conflict between wiring visual-place and prototyping VIO at the same time; do
> both rather than treating this as an either/or sequencing question.
>
> **✅ 2026-09-10: `Documentation/plan-archive/VIO_PLAN.md` written** (plan only, no code) — scopes the first-draft VIO
> consumer called for above, and corrects §13.3/§13.6's camera assumptions against what actually
> landed (OV9281 replaced the OV5647 outright, still pan/tilt-mounted, measured HFOV 52.2°/VFOV
> 40.4° — wider than the OV5647's 48.8° but not the dramatic fix originally chased). Read it before
> starting step 3.

### 13.6 If VIO is eventually pursued — hardware

> **⚠️ UPDATE 2026-09-06: an OV9281 was acquired and integrated, but not this way.** The board
> bought is the **INNO-MAKER CAM-OV9281RAW-V2** (not Arducam — different vendor, FOV/lens spec
> below does NOT apply to it, that board's FOV is unverified) and it was wired up as a standalone
> camera on a separate dev robot (`robot3`), not as a second camera alongside the OV5647 on the
> production robot as this section describes. The VIO use case below is still **not pursued** —
> what exists today is camera/driver bring-up only. See README.md's "OV9281 camera" note for the
> full story, including driver-configuration verification against the vendor's own docs.

> **⚠️ SUPERSEDED AGAIN, 2026-09-08 — the note above is now ALSO stale, in the opposite direction
> from how this section originally imagined it.** The OV9281 (same INNO-MAKER board) has been
> physically moved from `robot3` onto **robot1 itself**, and it **replaced** the OV5647 rather than
> being added alongside it — the single-CSI-connector constraint this whole section is built around
> made "second camera" impossible on the Pi 4 it actually landed on. `config_local.py` on robot1
> sets `CAMERA_MODEL = "ov9281"`; pan/tilt clamps (`CAM_TILT_MIN_DEG`, `CAM_PAN_MIN/MAX_DEG`,
> `CAM_HOME_PAN_DEG`) were re-derived for the new mount the same day.
>
> **✅ RESOLVED 2026-09-09: `CAMERA_HFOV_DEG`/`VFOV_DEG`/`FX`/`FY`/`CX`/`CY` in `config.py` are
> recalibrated for the OV9281** (`tools/camera_calibrate.py`, real tag sighting, cross-checked
> against the 8x8 ToF's independent range reading), and are now resolved via a new
> `CAMERA_INTRINSICS_BY_MODEL` table keyed by `CAMERA_MODEL` — set once in `config_local.py`,
> not duplicated per robot. `mapping/tag_map.py`'s AprilTag pose/range math and
> `mapping/rgbd_fusion.py` now compute against real OV9281 geometry. This was the blocking
> prerequisite for Workstream B/D noted below; it no longer blocks them.
>
> **The VIO use case this section describes is still not pursued** — this remains driver/mount
> bring-up plus opportunistic reuse of the now-installed camera, not the rigid-second-camera design
> below. Read the recommendation text that follows as historical context for what was originally
> proposed, not as a description of what exists.

**Recommended: Arducam OV9281 1 MP Global Shutter NoIR Mono, 130° M12 mount** (~$30–40). Global
shutter; NoIR (IR-sensitive, no filter); 1280×800 up to 120 fps; **130° FOV**, which removes the spin
problem outright. Mono is *correct* here, not a compromise — `vision/pipeline.py` converts to gray
immediately, ORB/AprilTag/dlib-HOG are all grayscale, and no Bayer filter means better low-light.

**Switchable IR-cut + global shutter does not exist off the shelf** — every motorized IR-cut Pi module
is built on the rolling-shutter OV5647. For a localization camera you do not want the filter anyway:
IR-cut exists to make color correct for human eyes, which feature tracking does not care about.

**Add it as a SECOND, chassis-rigid camera; do not replace the OV5647.** The existing camera keeps the
pan/tilt, color, AprilTags, faces, people and the web stream, with no recalibration. The new one is
rigidly mounted, which removes the servo gating question entirely rather than managing it.

⚠️ **The Pi 4 has one CSI connector; the Pi 5 has two.** That is a concrete payoff from the planned
Pi 5 upgrade, on top of ~2–3× CPU (ORB would fall from ~58 ms to ~20–25 ms).

**NoIR alone does not see in the dark** — it needs an IR illuminator (850 nm: better response, faint
visible glow; 940 nm: invisible, dimmer). The illuminator moves with the robot, so features are lit
from a moving source — workable for texture tracking, but expect less stability than ambient light.

⚠️ **Pi 5 migration risk specific to this robot:** GPIO runs through the RP1 southbridge, and the
motors run on real hardware PWM via `drivers/max14870_motor.py` (GPIO18/19), with a gpiozero
software-PWM fallback. That is the safety-critical path — validate both paths deliberately on the
RP1 southbridge, do not assume either abstracts the difference. (Pi 5 also dropped the hardware
video encoder; the stream is CPU JPEG encode at 10–16 ms, so likely a non-event.)

### 13.7 On migrating to C/C++

**Right instinct, wrong time.** The largest win found in this planning session is **~100× on the
raycast loop entirely within Python** (§4.1), by calling OpenCV's C code instead of looping over cells
in the interpreter. Meanwhile ORB at 58.5 ms **is already C++** — rewriting its caller changes
nothing. The recurring pattern is that the Python-vs-C question is almost never where the time goes
here; what matters is whether a hot loop crosses the interpreter per element.

C++ genuinely wins for a tight VIO loop with its own threading — i.e. step 3 of the ladder, which is
the step to defer. The cost is real: `procs/`, `shm_slot`, the supervisor and the FIFO command path
are all Python, and AGENTS.md documents how hard-won the current process split was. **Revisit only if
13.5 step 3 actually happens.**

---

## 14. Notes for whoever picks this up

- **This is a plan, not a measurement.** Every number that isn't a config value or a quote from
  AGENTS.md is an estimate. This repo's history is a series of confident theories overturned by one
  measurement — the tether story, the "flat 100% PWM" spin claim, the DMP calibration, the "IPC per
  sample would be worse" call. Measure before committing, and mark clearly what became measured when
  you update this file.
- **Do not reimplement the safety machinery.** The forward gate, hazard classifier, stuck detector and
  escape ladder each encode a specific hardware failure someone found the hard way. Call them.
- **Do not tune away the drift** (D-5). The operator has named the real fix and it is future hardware.
- **Adding a mapper method means adding it to `mapping/proc.py:_FORWARDED`** — it fails loudly, but
  only at runtime under the default process split.
- **Funnel every pose update through one function** so the future odometry sensor and the already
  written `mapping/scan_match.py` can drop in without a rewrite.
- **Update this file and `AGENTS.md` as work lands**, per AGENTS.md's closing rule. Status lines at the
  top of each workstream.
