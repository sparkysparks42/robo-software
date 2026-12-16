# Docking

`robo dock` (or the web page's Dock button) takes the robot home and onto its dock; `robo dock --here` docks from
where the robot is; `robo undock` backs it off; `robo dock --check` reports where the robot is relative to the dock
without moving. Code: `behaviors/dock.py`, with the route from `behaviors/goto.py`. Settings: `DOCK_*` in
`config.py`.

## The dock

A straight platform (grey and green LEGO plates, then a white board) ends at the charger's electrodes. A small
AprilTag (`DOCK_TAG_ID`, `DOCK_TAG_SIZE_CM`: tag 5, 6 cm) is on the wall above the charger, centred on the dock.
`config.py` registers the dock tag's size in `TAG_SIZES_CM`, and the vision process scales every tag's range by
its size, so map marks and fixes from the dock tag are at the right distance.

The rules the routine follows:

- Straight drives and in-place spins only. Velocity arcs on carpet turn a fraction of what is commanded.
- Docking never reverses. Only undock reverses: straight back `DOCK_UNDOCK_CM` (20 in), then a 180.
- Small corrective turns are allowed with the nose on the base; big turns only off it.
- It never needs the operator: off the line, it goes around and tries again (`DOCK_MAX_GO_AROUNDS`).

## Going to the dock

`robo dock` first runs goto to the dock tag (`DOCK_TAG_ID`) with its own standoff: the route ends
`DOCK_GOTO_STANDOFF_CM` out along the tag's map normal (or at the first free map cell beyond it, out to
`DOCK_GOTO_STANDOFF_MAX_CM`), off the platform, and turns to face the tag. Everything else is goto's: localize first,
A* route, en-route tag fixes, replans, safety stops and "I could not get there". Goto's visual final approach is off
for this route (it steers in arcs toward a standoff on the platform), and on arrival the dock approach below takes
over.

It skips the route and approaches from where it is when the map already puts the robot within `DOCK_GOTO_SKIP_CM`
in front of the dock tag (a route from there could turn on the platform), or when there is no saved map or no mark
for the dock tag. `robo dock --here` always skips it.

The low-battery return home (`BATTERY_RETURN_HOME_*`) starts the same way as `robo dock`: the route to the dock, then
the approach.

## How it docks

Everything is measured in the **line frame**: the line the robot sits on when docked, with `x` the distance still
to drive (spin centre), `y` the lateral miss (+ = right, facing the dock), and the heading relative to the line.
Each move is followed by a stationary fix: `DOCK_MEASURE_FRAMES` tag frames with the head on the tag, the median
taken.

1. **Find the tag.** With a map pose and a mark for the dock tag, the head looks where the map predicts; beyond
   the head's reach (`DOCK_HEAD_REACH_DEG`) the robot turns once to face it. Otherwise, or if that misses, it turns
   `DOCK_SEARCH_STEP_DEG` at a time, a full turn at most. On the platform (within `DOCK_PLATFORM_CM`) it never
   turns: the head sweeps `DOCK_PLATFORM_SWEEP_DEG` from where the tag should be, and if the tag still isn't seen
   the dock ends with "I can't see the dock".
2. **Out in the room** (farther than `DOCK_STEP_START_CM`): onto the line with one spin, one straight drive and one
   spin square (the only big turns), or straight along the line when within `DOCK_FAR_MAX_LATERAL_CM` of it (the
   far tag normal is good only to about ten degrees; the steps take out the rest).
3. **Stepping zone** (`DOCK_STEP_START_CM` in to `DOCK_STRAIGHT_FROM_CM`): `DOCK_STEP_CM` straight steps, each after a
   small turn (at most `DOCK_STEP_MAX_TURN_DEG`) that aims `DOCK_STEP_AIM_GAIN` degrees per cm of lateral miss toward
   the line, tapering to nothing at the straight-in point.
4. **Straight in** from `DOCK_STRAIGHT_FROM_CM`, once within `DOCK_FINAL_LATERAL_TOL_CM` and
   `DOCK_FINAL_HEADING_TOL_DEG`: an IMU heading hold with at most `DOCK_FINAL_MAX_DIFF` of differential, the distance
   from tag frames and the encoders. It brakes at `DOCK_STOP_AT_CM` (past the calibrated docked pose, onto the
   electrodes), at a stall within `DOCK_CONTACT_X_CM`, or `DOCK_FINAL_OVERRUN_CM` past the tag's distance.
5. **Go-around.** More than `DOCK_STEP_MAX_LATERAL_CM` off the line in the stepping zone, or still off it at the
   straight-in point: the robot takes a second fix from the same stop first (`dock: measure -> measure (fix calls
   for a go-around ...; measuring again)`), since one fix's lateral can jump several cm while the dock axis settles.
   Only if that fix still calls for it: turn toward the line point `DOCK_GO_AROUND_OUT_CM` past the zone's edge,
   drive there, turn square and step in again.

### Heading

A single frame's tag normal is good to about half a degree within 45 cm, about 1.6 degrees at 45-65 cm, and
unreliable beyond (ten degrees or more, and sometimes a flipped pose) for the 6 cm tag. The dock's direction in IMU
terms (the "axis") is therefore a weighted median (1/range^2) of frames within `DOCK_AXIS_MAX_RANGE_CM`; farther
frames only stand in until there are close ones. A docked view (undock, the end of a dock) is remembered for
`DOCK_AXIS_MEMORY_SEC` and seeds the next run, so a dock right after an undock starts with a precise axis.

### Safety

Steps and the straight-in leg are sent with `obstacle_stop=False`: the floor sensors read the charger as an
obstacle. That drops only the obstacle stops (floor-pair obstacle, 8x8 overhead, camera memory) and the approach
governor for those moves; cliffs, floor-sensor faults, stale data and tilt still stop them. Moves out in the room
keep every stop; a wall ends a leg early and the next fix replans. A safety stop on the straight-in leg ends the
behavior. `robo stop` cancels at any point.

## Calibration

The docked pose (`DOCK_DOCKED_X_CM`, `DOCK_DOCKED_Y_CM`, `DOCK_DOCKED_HEADING_DEG`) is installation calibration in
`config_local.py`. Dock the robot by hand, run `robo dock --check`, and copy the values it logs:

```text
dock check: to calibrate on the docked robot: DOCK_DOCKED_X_CM = 28.1, DOCK_DOCKED_Y_CM = -2.4, DOCK_DOCKED_HEADING_DEG = -2.3
```

Moving the tag, or changing `DOCK_TAG_ID` / `DOCK_TAG_SIZE_CM`, needs this again (and a service restart).
`DOCK_STOP_AT_CM` sets how far past that pose the robot drives to reach the electrodes.

## On the map

The route to the dock needs the dock tag on the map. It is marked from the docked robot with the auto-marking that manual map mode runs
(`behaviors/localize.py::auto_mark_visible_tags`): it stores the tag's own position and facing, which `robo goto`
needs for its standoff. `robo mark-tag` stores the robot's pose instead, so it does not suit the dock tag. The map
mark also lets the approach aim at the tag before it sees it.

## Logs

The route logs as goto does (`goto: planned ...`), then `goto: at the dock standoff, handing off to the dock
approach`; a skipped route logs `dock: approaching from here (...)`. In the approach, every fix logs one line:

```text
dock fix 3: 49.3 cm to go, lateral -1.1 cm, heading -2.6 deg | tag range 64.8, head yaw +1 | axis -175.74 (11 close samples, 0 rejected, 30 far)
```

followed by the planned move (`dock move N: step -4.5 6.0`), go-arounds, the switch to the straight-in leg, and the
result (`dock: docked: reached the dock (-2.5 cm to go)` or `dock: exiting (...)`).

## Obstacle-stop override

`robo obstacle-stop off` lifts the drive gate's obstacle stops for testing, for at most
`OBSTACLE_STOP_OVERRIDE_SEC` or until `robo obstacle-stop on` or a restart. Cliff, floor-sensor fault, stale-data and
tilt stops stay on.
