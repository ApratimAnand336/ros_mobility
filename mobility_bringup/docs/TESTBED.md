# The Unity test bed: watch and drive every case

A separate Unity project with one course holding a lane per test case, the full
ros_mobility stack in lockstep (rover-like link), live graphs of what the controller is
doing, and a console that runs each case. Branch `cbf-filter`, 2026-12-08.

**~/ROS_unity is only read, never changed.** The test bed project (default
`~/mobility_testbed`) gets copies of the rover prefab, settings and the CoupledDiff
scripts; its copy of `MobilityBridge.cs` gets a small patch (`tools/testbed/patch_bridge.py`)
that gives the steering its own motor numbers and a self-locking worm.

## Start it

```bash
tools/testbed/run_testbed.sh                  # first time: creates ~/mobility_testbed (1.5 GB)
LINK=rover_now tools/testbed/run_testbed.sh   # another link preset (default: rover, 55 Hz)
```

It opens the Unity editor on the test bed scene and presses Play, starts the stack
(lockstep, effort mode, `link_<LINK>.yaml`, `tools/testbed/testbed.yaml`), the graph
window and the console in the terminal. The first start imports the project: several
minutes. Close with `q` in the console (or Ctrl-C); everything it started is stopped.

## What you see

**Unity**
- left: the lanes; a click moves the rover to that lane's start, stopped.
- right: the live panel: each motor's safety state, current (sensor or model, and the
  model's estimate beside it), heat, its allowed duty window and traction cap, the slip
  detector, alarms, and the last controller events. Unity's true pitch, roll and speed.
- camera: follows the rover; right-drag orbits, the wheel zooms, C toggles a free camera
  (WASD, QE, shift).

**Graphs** (keys 1-4 pick the wheel shown in the detail panels)

| panel | what |
|---|---|
| wheel speed | setpoint (dashed) vs measured per wheel; dotted: the ground speed under the picked wheel (the traction rule's reference) |
| steering | setpoint (dashed) vs measured per wheel |
| drive duty | the picked wheel's duty; green band = what the heat rule allows; orange = traction cap; purple = roll-away floor |
| current | drive and steering: raw sensor, the value used, the model estimate; dotted = ratings (10 A drive placeholder, 2.5 A steering) |
| heat | all 8 motors; 1 = continuous rating spent |
| slip / tilt | slip ratio per wheel; Unity's true pitch and roll |

**Console**: numbered cases run the scripted drive on their lane; `d <lane>` gives you
the key window to drive yourself there; `g <lane>` just moves the rover; `i <n>` says
what a case shows.

| # | lane | drive | what it shows |
|---|---|---|---|
| 1 | flat | default | normal driving: in spec, no safety reports |
| 2 | flat | hold | parked steering on the worm: ~0 duty, no hunting |
| 3 | ramp15 | slope | slope term, parked on 15 deg |
| 4 | ramp25 | slope | hill start and hold on 25 deg; roll-away floor |
| 5 | ramp25 | slope_crab | crabbing on 25 deg; steering current vs its 2.5 A rating |
| 6 | side15 | slope_side | crab across a side slope, park on it |
| 7 | side25 | slope_side | the 25 deg side slope that failed with placeholder ratings |
| 8 | slip15 | slope | icy patch: slip flags, traction cap, "sliding back" report |
| 9 | sand | sand | emulated sand that digs in while wheels spin; traction rule |
| 10 | ramp35 | slope | beyond the motors: "cannot progress" / overload, no runaway |
| 11 | curb03 | block | 0.3 m curb |
| 12 | wall05 | block | 0.5 m step |
| 13 | wall10s | block | slippery 1 m wall: stall, "limited", current held at rating |
| 14 | wall10g | block | grippy 1 m wall: can flip (no tipping rule yet) |

Every session is recorded: `~/mobility_testbed/runs/<tag>.jsonl` (10 Hz) and a summary
per lane in `<tag>.summary.txt` (heat, reports, slip and traction time, distance, max
pitch/roll, flips).

## First automatic run (2026-12-08, headless, `HEADLESS=1`, link_rover)

All 14 cases run to the end. "PASS/FAIL" is scripted_drive's tracking score, written for
the old fast simulated steering and (for the wall lanes) for pushing a block, so many
FAILs here are expected and are what you should look at, not bugs:

| case | made | result / what happened |
|---|---|---|
| flat default | 4.0 m | no safety reports, heat < 0.1. FAIL only on big steering moves: the real 576:1 motor turns ~0.6 rad/s under tyre scrub (45 deg in ~1.3 s), not 2 rad/s |
| flat hold | - | wheel steady to 0.4 deg (Unity truth); the "back-and-forth" score is the 12-bit encoder flickering on Unity's contact jitter (not hunting: gains, deadzone and the lock emulation were each ruled out) |
| ramp15 | 14 m | climb + hold; one run hit "cannot climb" on the rear wheels (placeholder drive motor) |
| ramp25 slope | 16 m | hill start, hold within 0.5 deg; climb_on: rear drives reach their limit, overload reported, no runaway |
| ramp25 crab | 6 m | PASS |
| side15 | 16 m | crab across and park; one drive reaches its limit on the hold |
| side25 | 5 m | crabs up, parks, then the drives give way, it slides sideways ~0.4 m/s and **rolls over**: holding a 25 deg side slope on drive torque alone fails (wheels at 90 deg roll along the fall line) |
| slip15 | 5 m | ice patch: slip flagged ~33 s, traction cap active ~4 s |
| sand | 15.7 m | PASS, through the sand and up the 12 deg sandy rise |
| ramp35 | 4.5 m | beyond the motors: overload / limited reported, heat 1.26, no runaway |
| curb03, wall05, wall10s, wall10g | 4.5 m | stop at the obstacle; wall10g climbs to 15 deg pitch; heat <= 0.46 |

Two bugs found and fixed through the test bed:
- **gravity estimate could lock in a bad start** (slope.py): a knock at the first IMU
  sample tilted it ~12 deg; the slip detector, judging against it, flagged slip forever,
  and slip froze the correction. Now a rover standing still with |f| steady near g
  re-levels even while slip is flagged (`slope_ff.still_*`); a real slide (wheels still,
  body accelerating) still freezes it. Test: `test_slope_estimate_recovers_...`.
- `/mobility/stall` rate is now `stall.report_rate` (default 5 Hz, test bed 20 Hz) and the
  JSON carries the last controller `events`.

Extra Unity arguments: `UNITY_ARGS="-steerLock 0"` (worm lock off),
`UNITY_ARGS="-steerMotor 576,0.0065,0.0204,1.92,60"` (G, kt incl. efficiency, ke, R, max).

## How realistic it is

| part | test bed | real rover |
|---|---|---|
| link | `link_rover.yaml`: 55 Hz feedback, measured C++ driver delays | the boards send 2 Hz today (firmware); final rate asked |
| steering motor | 576:1 (19.2 planetary x 30 worm), ~47 N m stall, ~2 rad/s, from the datasheet's rated point | same numbers, estimated (no stall figures published) |
| steering worm | locks while the duty is ~0 (stiff hold), back-EMF damping while driven | locks always; while driven the ground loads the motor instead of turning the joint |
| steering rotor inertia | not modelled (Unity has only the wheel) | ~3 kg m^2 reflected through 576:1: slower steering response; retune on the rover |
| drive motor | placeholders (24 V, 0.5 ohm, 50:1) | datasheet pending |
| current sensor | emulated from the plant model, 1 A noise, 0.05 A steps | real sensors; scale and placement still to confirm (Q26) |
| sand | rolling resistance + sinkage that grows with slip (TestBedTerrainForces) | real sand; the model only reproduces "spinning digs you in" |
| ice patch, walls | friction materials and boxes | — |

## Files

| file | role |
|---|---|
| `tools/testbed/run_testbed.sh` | starts everything (also `HEADLESS=1 LANE= SEQ= TAG=` for one automatic case) |
| `tools/testbed/make_testbed.sh` | creates / updates the Unity project from ROS_unity (read only) + the test bed scripts |
| `tools/testbed/patch_bridge.py` | the bridge patch (steering motor + worm lock), test bed copy only |
| `tools/testbed/testbed.yaml` | parameters: CBF filter (heat on measured current, roll-away, traction), slope term, slip detector, real steering, emulated current sensor |
| `tools/testbed/testbed_monitor.py` | graphs + the Unity panel text (`/testbed/hud`) |
| `tools/testbed/testbed_console.py` | the case list and runner |
| `tools/testbed/record_case.py` | the recorder / summary |
| `tools/testbed/unity/*.cs` | course, manager (lanes, steering set-up, panel), sand, camera, scene builder |
