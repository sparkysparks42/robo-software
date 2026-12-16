# Explore Map Refresh Plan

## Goal

Change `robo explore` from a one-shot "finish frontier coverage" behavior into an active mapping behavior that always goes out and gathers useful map evidence when invoked, including on an already-complete map.

The core principle is:

> Map completeness determines where Explore goes, not whether Explore runs.

A map being "complete" is a map-quality description, not an Explore termination state.

## Current behavior and limitation

Today Explore plans toward unknown-space frontiers. When `detect_frontiers()` / `select_frontier()` produces no target, Explore announces "Exploration complete", saves, stops, and returns to idle.

The occupancy map itself is a log-odds grid. Repeated occupied observations push a cell positive; repeated free-space observations push it negative. This already permits later contradictory observations to correct old occupancy. However, log-odds saturates and does not retain how many times, how recently, or from how many useful observations a cell has been mapped. A cell observed a few times can therefore become indistinguishable from one observed many times.

This is especially important for movable furniture such as chairs: temporary objects should not become permanently authoritative merely because they were present during the original mapping pass.

## Desired behavior

Every explicit `robo explore` command should initiate active exploration. It must not immediately stop merely because the existing map has no frontiers or has high coverage/confidence.

Explore should choose targets in priority order:

1. **Unknown frontiers** — expand map coverage using the existing frontier planner.
2. **Low-evidence regions** — revisit mapped areas that have had too few observations.
3. **Stale regions** — revisit areas whose evidence is old.
4. **General refresh** — continue visiting useful reachable areas even when the map is already well observed.

When a target is reached, use the existing viewpoint/sweep machinery to gather fresh occupancy evidence, save it, and choose another target.

## Termination semantics

Absence of frontiers is no longer a normal termination condition.

Explore should stop only for an operational reason, including:

- explicit operator STOP / navigation abort;
- safety or hardware condition that requires stopping;
- configured session time bound;
- configured distance bound;
- battery policy, when/if that is integrated into Explore;
- no reachable useful target after the planner has exhausted reasonable candidates.

The existing time and distance bounds remain safety/operational bounds; this feature does not remove them.

## Mapping evidence model

Keep the existing log-odds occupancy grid as the source of occupied/free belief. Do not replace the current occupancy fusion algorithm.

Add parallel per-cell mapping evidence so occupancy belief and observation quality are separate concepts.

### Observation evidence

Add a bounded observation-count/evidence grid with the same shape and geometry as the occupancy grid.

- A legitimate sensor observation of a cell increments its evidence.
- Free-ray cells and obstacle endpoints both count as observations.
- Evidence is bounded/saturated so it cannot grow indefinitely.
- Map growth must pad the evidence grid exactly as the occupancy grid is padded.
- Fresh maps initialize evidence to zero.
- Existing persisted maps that predate this field must load safely with zero/default evidence rather than being rejected.

The exact count cap and target thresholds should be constants/configuration rather than scattered magic numbers.

### Freshness / age

Track enough recency information to identify mapped regions that have become stale across Explore sessions.

Requirements:

- freshness persists across robot restarts;
- newly observed cells become fresh;
- previously well-observed cells eventually become eligible for refresh;
- old confidence must never make movable furniture effectively permanent.

The implementation selected per-cell wall-clock `last_seen_s` alongside bounded evidence count.

## Persistence and compatibility

`map.npz` is authoritative map state. Extend it to persist the new evidence/freshness state alongside `grid`.

Loading must be backward-compatible with existing maps. New fields should be additive where practical: if evidence/freshness arrays are absent, initialize sensible defaults rather than forcing a full remap.

Validate array dimensions against the occupancy grid before accepting persisted auxiliary state. A malformed auxiliary array must not silently corrupt map geometry.

`meta.json` remains human-debugging metadata only.

## Explore target selection

Preserve the current frontier planner for Priority 1. Add a refresh-target selector for priorities 2–4 rather than overloading frontier detection with unrelated semantics.

The refresh selector should operate only on reachable/traversable map space and should prefer useful viewpoints rather than individual arbitrary cells. It should avoid immediate oscillation between nearby targets and integrate with the existing target blacklist/failure handling.

## General refresh behavior

If there are no frontiers, no low-evidence regions, and no stale regions, Explore must still perform useful movement rather than immediately declaring completion. Select reachable refresh viewpoints so an explicit Explore command causes the robot to patrol/reobserve the mapped environment until an operational stop condition is reached.

Avoid repeatedly selecting the robot's current cell or a tiny local loop. General refresh should provide spatial diversity across reachable mapped space.

## Movable-object behavior

The existing log-odds update mechanism remains responsible for changing occupied/free belief. Refresh exploration supplies the contradictory evidence needed to make that mechanism useful over time.

Example:

1. A chair leg is observed during initial mapping and cells become occupied.
2. The area accumulates some observation evidence.
3. The chair is later moved.
4. A subsequent `robo explore` revisits the area because of refresh/staleness selection.
5. ToF rays now pass through the former chair location and vote those cells free.
6. Repeated fresh evidence drives the occupancy belief toward free, removing the stale furniture from the map.

The evidence model must not prevent contradictory occupancy updates merely because a cell has historically been observed many times.

## Implementation work

### 1. Mapper state

Update `mapping/map2d.py` to:

- allocate auxiliary evidence/freshness state with the occupancy grid;
- resize/pad it whenever the map grows;
- update it from sensor observations without treating odometry visualization marks as sensor evidence;
- persist/load it through `map.npz`;
- handle old maps that lack the new arrays;
- validate shapes and defaults;
- expose read access needed by planning.

### 2. Persisted-map read path

Explore currently reads persisted grid state for planning. Extend or add a persisted-map planning read API so Explore can obtain occupancy plus evidence/freshness from one consistent snapshot.

Preserve compatibility for other callers of `read_persisted_grid()`.

### 3. Refresh planner

Add a small, testable refresh-target selection component. It should identify reachable candidate viewpoints and score/select them according to the priority rules above.

Reuse existing occupancy/traversability/path-planning primitives wherever possible; do not create a second navigation model.

### 4. Explore state machine

Update `behaviors/explore.py` so frontiers remain first priority and no-frontier state transitions into refresh selection instead of IDLE. Reuse existing path-following, sweep, failure, and blacklist machinery. Operational time/distance/abort bounds remain intact.

### 5. Tests

Cover evidence initialization, observation updates, saturation, map growth alignment, persistence/backward compatibility, malformed state, refresh priority, no-frontier behavior, blacklist/unreachable handling, operational bounds, and movable-object clearing.

## Handoff state — 2026-09-25 (updated, all 5 implementation chunks done)

Work is on branch `feature/explore-map-refresh`, all commits pushed to `origin`. All software work from the "Implementation work" section above is now done and unit-tested. **Nothing has run on real hardware yet** — that is the only remaining work; see "Validation strategy" below.

This session's work happened in an isolated worktree/branch (`feature/explore-map-refresh-wire-evidence`, under `robot1-worktrees/`, since a concurrent agent was already using the main checkout), then fast-forward-merged onto `feature/explore-map-refresh` and pushed once each chunk was confirmed safe to share. That worktree branch no longer needs to exist separately — it was renamed to `feature/explore-map-refresh` locally and both names now point at the same history; the `robot1-worktrees/explore-map-refresh-wire-evidence` directory can be removed with `git worktree remove` once nothing is still using it.

Commits, oldest to newest:

- `1e6daad0` — `docs: capture explore map refresh implementation plan`
- `e9459156` — `mapping: add persistent observation evidence state` (`mapping/evidence.py`)
- `11b5596b` — added `mapping/refresh.py` (reviewed and fixed this session — see below)
- `4cf90bb2` — `mapping: validate persisted evidence fields`
- `77618b06` — added `mapping/mapper_evidence.py` (grid-shape-tied lifecycle helpers)
- `700390f8` — evidence lifecycle invariant tests/checkpoint (had a real bug — see below)
- `f822c72` — `docs: record explore refresh handoff state` (the previous handoff this one supersedes)
- `b020653` — **Mapper state**: wired `MapEvidence` into `SimpleMapper.__init__`/`reset_map()`/`ensure_capacity()` in `mapping/map2d.py`, created/reset/padded in lockstep with `self.grid`. Also fixed `700390f`'s `tests/test_mapper_evidence.py`: it referenced a `MapperEvidenceState` class `mapping/mapper_evidence.py` never actually defined (only `new_evidence_for_grid`/`pad_evidence_with_grid` free functions exist), and lived outside `test/`, so CI's `unittest discover -s test` never even collected it — rewritten against the real API, moved to `test/`, converted pytest→unittest to match the rest of the repo.
- `48f55a2` — docs checkpoint (superseded by this entry)
- `c72e6f1` — **Sensor evidence**: `raycast_mark()` records evidence for its free-ray cells + endpoint by default; a new `evidence_sink` param lets `update_from_point_cloud()` (the 8x8 sweep) accumulate cells across ALL rays in one update and flush through a single `evidence.observe_cells()` call, so overlapping ToF rays in the same sweep don't inflate a cell's confidence. `mark_point()` gained `record_evidence` (default `False`); `apply_odometry_delta_inches()`'s path-visualization marks stay evidence-free, `mark_ahead_obstacle()` (a real proximity hit) opts in.
- `93405ab` — **Persistence**: `save_npz()`/`load()` now round-trip `evidence_count`/`evidence_last_seen_s` through `map.npz` via `mapping/evidence.py::evidence_from_npz` (old maps missing both fields load with zero evidence; a map with only ONE of the two fields is malformed and refuses the whole load). Added `read_persisted_planning_state()` (new standalone reader, grid + evidence + freshness from one consistent snapshot) alongside the existing `read_persisted_grid()`, which is untouched and still used as-is by its other callers (`behaviors/goto.py`, `_wait_for_bootstrap_grid_to_land`).
- `1bd2f6a` — **Refresh selector**: reviewed `mapping/refresh.py::select_refresh_target` against the current planner API (`astar`/`build_costmap`/`classify_grid`/`repair_start_cell` all still match) and added `test/test_refresh.py` (didn't exist before this session). Found and fixed a real bug while writing the reachability tests: candidates were sorted purely farthest-first and only the top 64 got an A* check, so a large but UNREACHABLE region (behind a closed door, a gap the map recorded as free but the robot can't currently cross) sorting to the front of that list could consume the entire attempt budget before a closer, actually-reachable candidate was ever tried — silently starving a tier (or the whole selection, if every tier's mask included that region) even with good candidates available nearby. Fixed by sampling the A*-tried candidates across the whole distance range (`np.linspace`) instead of taking only the farthest N.
- `6a58109` — **Explore integration**: `behaviors/explore.py`'s replan branch now falls back to `select_refresh_target` (low-evidence → stale → general, over the same `read_persisted_planning_state()` snapshot) whenever `select_frontier` returns `None`, feeding the result into the exact same path/target-cell/failure-count/blacklist/corner-escape machinery a frontier target already uses. Extracted `_retire_degenerate_target` as a small helper shared by both the frontier and refresh "target collapsed to the robot's own cell" branches (previously only the frontier branch had this logic). Added `EXPLORE_REFRESH_MIN_OBSERVATIONS`/`_STALE_AFTER_SEC`/`_MIN_TRAVEL_CM` to `config.py`. Also updated `test/test_explore.py`: 6 pre-existing tests had mocks targeting `read_persisted_grid` for a call site that no longer exists (that name is still real and still used, just only by `_wait_for_bootstrap_grid_to_land` now) — switched to mock `read_persisted_planning_state` instead; added `TestRefreshFallback` (4 new tests).

Full unit-test suite (1045 tests as of `6a58109`) passes at every commit above; ruff/pyright clean throughout (including a couple of pre-existing lint issues from the original voice-session commits, fixed in passing).

### Important implementation notes

Current occupancy fusion remains log-odds; evidence is observation quality, not occupancy confidence itself. `MAP_LOG_ODDS_FREE` is currently 0.45, so its logit is about -0.201; an existing `map2d.py` comment saying -0.405 is stale (pre-existing, not touched this session — low-risk cosmetic fix if anyone's already in that docstring). Avoid unrelated refactors unless needed for this feature.

## Closed — 2026-09-25, hardware-validated and merged to `main`

Hardware validation (see "Validation strategy" below for what was checked) surfaced two more real bugs, both fixed and committed on `feature/explore-map-refresh` before merge:

- commit `00e80e7`: `select_refresh_target`'s `min_travel_cm` anti-oscillation floor rejected every candidate in every tier when the robot's actual reachable free space was smaller than the floor end-to-end (confirmed live, ~95x70cm confined test area) — fixed by retrying once with the floor relaxed to 0 rather than failing outright.
- commit `90421a7`: `mapping/runtime.py::_update_named_floor_sensor` was marking the map occupied from invalid (communication-error) floor readings, letting the already-known left-sensor I2C fault (see `AGENTS.md`'s "Bus-wide `Errno 5` faults") permanently scar the map — fixed by skipping the map update entirely on `valid=False`; the live motion safety gate is a separate, untouched code path and stays fail-safe-conservative.

A third, separate left-sensor finding (sparse `valid=True` implausible-distance readings, distinct from the comms-error class) was diagnosed but is a hardware/mounting question, not a software bug — left open, documented in `AGENTS.md`.

Full suite ~1063 tests passing, ruff/pyright clean at every commit. Merged to `main` via fast-forward per operator instruction (2026-09-25) — no longer gated on the "do not merge without explicit instruction" note earlier drafts of this doc carried.

This document is now closed/historical.

## Validation strategy

Unit tests: full suite passing, ruff/pyright clean, at every commit (see "Closed" above).

Hardware validation, all confirmed live on robot1:

- Frontier behavior unchanged on an incomplete map.
- A no-frontier `robo explore` keeps moving/refreshing instead of going idle (after the `min_travel_cm` fix above — before it, refresh could fail outright in a confined space).
- STOP/time/distance bounds still terminate cleanly with refresh active.
- The map-marking-from-invalid-reading bug (above) was found specifically by validating the "occupied cells that never clear" story — not yet separately re-validated with a real moved-object test after both fixes landed, since the remaining live-sensor noise (the open left-sensor finding) makes a clean repeat of that specific test impractical for now.

## Scope discipline

This feature is about persistent occupancy evidence and continuous Explore target selection. Avoid bundling unrelated navigation, heading-drift, servo, camera calibration, or logging refactors unless a small change is strictly required for this behavior.

Implementation branch: `feature/explore-map-refresh`, merged to `main` 2026-09-25.
