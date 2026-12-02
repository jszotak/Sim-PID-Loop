# PID Loop Tuning Simulator: Design Plan

Nov 30, 2026 · Jason Szotak · Reviewed; decisions in section 9. Copied into
the repository from the original account's design artifact on 2 Dec 2026.
As-built changes since are noted at the end.

## 1. Summary

A new simulator, separate from building_simulator, that exposes one new
BACnet device per trainee bench. A real ALC controller runs the PID loop: it
receives duct static pressure (0-5 in. w.c.) as an input and writes a fan
speed command (0-100 %) back to the simulator. The simulator supplies only the
physics, in real time.

The first scenario is AHU supply fan start-up and duct static pressure
control. The design is built so that:

- the process response changes on its own as the system moves from "filling
  the duct" to "boxes throttling", from first principles rather than a
  scripted gain switch;
- each VAV box has its own branch pressure drop, so boxes satisfy and start
  closing at different times;
- the box list and the duct losses come from a schedule today and from a real
  ductwork layout later, without changing the physics code;
- more scenarios (other loop types, and variants of this one) plug in as
  configuration plus one physics module each.

About 60 % of the plumbing comes straight from building_simulator at commit
5dae180 (BACnet router and device layer, name lookup and controller writes,
config and templates, mock ALC, web shell). The physics and the trend page are
new.

## 2. The BACnet device the trainee works with

Same network pattern as building_simulator: the simulator host is a BACnet/IP
router to a virtual network, and each trainee bench is its own device behind
it. WebCTRL finds them with a normal Who-Is.

| Item | Setting (confirmed) |
|---|---|
| Router | device 4090000 on the lab IP network |
| Virtual network | 5090 (must not collide with the building simulator's 5001 or any ALC network) |
| Bench 1 | PID-SIM-1, device 4090001, address 5090:1 |
| Benches per host | One. Each bench is on its own network, so there is one bench (one instance) per host |

If both simulators run on one lab LAN they need separate hosts or separate
IPs, because each binds UDP 47808.

### Points (scenario 1)

| Direction | Object | Name | Notes |
|---|---|---|---|
| ALC → sim | sim AO-1 | SF_SPD_CMD | 0-100 %, commandable, 16-level priority array, relinquish default 0 % |
| ALC → sim | sim BO-1 | SF_SS | Fan start/stop. The fan runs only while this is On, whatever the speed command says |
| ALC → sim | sim AV-1 | LOOP_SP | Optional. The controller writes its setpoint here so the trend page and tuning scores can show it |
| sim → ALC | object named duct_static | Duct static | 0-5 in. w.c., written into an Out_Of_Service AI, exactly like the existing simulators |
| sim → ALC | object named sf_status | Fan status | BI, current-switch style: proves the fan is turning |
| sim → ALC | object named hi_static | High static switch | Optional BI, latched trip at the fan discharge |
| read-only | sim AV-101… | monitor points | True static (no noise), fan discharge static, fan cfm, actual fan speed, VAV demand cfm, boxes satisfied, loop process gain right now |

Alternative (Mode B): the simulator also publishes AI-1 DUCT_STATIC on its own
device, so an instructor can have trainees read it with a network input
instead. The out-of-service AI write is the default because it feels like a
real hardwired 0-5 in. transmitter, scaling included.

### Timing, which matters more for PID than for the other simulators

The existing controller-write defaults (1 s minimum interval, 0.1 deadband,
30-60 s heartbeat) are too coarse for a pressure loop. For this simulator:

- The physics never depends on the controller. It runs on a fixed 50 ms step
  whatever the PID interval is. The controller's PID can run as fast as once
  per second, and choosing the interval is part of the training, so the
  simulator must not hide a poor choice.
- The trend page marks each speed command as it arrives, so the trainee can
  see the PID interval against the process. During the throttling phase the
  response is fast enough that a 1 s interval is close to the limit and a 5 s
  interval visibly causes hunting. That is the lesson.
- duct_static write deadband 0.005 in., minimum interval 0.25 s, heartbeat
  5 s, so the controller always reads a fresh value no matter when its PID
  executes.
- Real time only (1×) when a real controller is in the loop. `--speed` stays
  available only for `--demo`, where a built-in mock PID runs the loop. The
  mock PID's interval is configurable too, 1 s minimum by default, to match
  the hardware.

The page will show the measured round trip (sensor write to next speed
command) so latency is visible rather than hidden inside the trainee's tuning.

## 3. Scenario 1 physics: supply fan start-up and duct static

### Components, in the order the air sees them

1. **Drive and fan.** Speed follows the command through the drive's accel /
   decel ramp and minimum speed (reusing the ACH580 drive behaviour, 30-60 s
   accel by default), plus a small rotor inertia lag.
2. **Fan curve.** Fan laws: P_fan = P_shutoff·N² − a·Q². Default 20,000 cfm at
   4.5 in. total static at full speed, 6.0 in. shutoff.
3. **Internal losses.** Filters, coils and casing as one K·Q² loss (2.0 in. at
   design).
4. **Duct trunk.** Loss along the trunk to each tap, the static sensor at a set
   position (default ⅔ down the longest run), and an optional duct volume
   (capacitance) that adds a short fill lag.
5. **VAV boxes, each simulated individually.** For each box:
   - branch loss from its trunk tap to its inlet (K_i·Q_i²), which is what
     makes boxes satisfy at different times;
   - pressure-independent flow loop inside the box: airflow setpoint from
     demand, floating damper actuator with a stroke time (90-154 s), a
     deadband, and a non-linear damper curve;
   - minimum inlet static to deliver its maximum flow (box, reheat coil,
     downstream duct and diffusers).
6. **Static sensor.** 0-5 in. transmitter with selectable damping (0.5-2 s),
   turbulence noise (about ±0.01-0.03 in.) and tubing lag.
7. **High static switch** at the fan discharge, default 3.5 in., manual reset,
   stops the fan.

Each step: the fan speed is advanced; the trunk pressure is solved so that fan
flow equals the sum of the box flows (bisection, as building_simulator does
today), with the duct volume adding a first-order lag on top; then every box
actuator moves.

### Why the response changes on its own

Worked example with the defaults (start-up demand 15,000 cfm, 75 % of design):

| Phase | What's happening | Sensor static | Process gain |
|---|---|---|---|
| Filling | Boxes are wide open and below their airflow setpoints. More speed mostly buys more airflow. Static only rises as the square of flow through open boxes | 0 → about 0.4 in. as speed goes 0 → 70 % | about 0.012 in. per % speed |
| Transition | Boxes nearest the fan reach setpoint first and start closing, then the farther ones. Gain climbs box by box | 0.4 → 1.0 in. | rising |
| Throttling | All boxes hold their airflow. Flow is pinned, so extra speed goes almost all into pressure | 1.5 in. setpoint reached at about 82 % speed | about 0.10 in. per % speed, about 8× higher |

On top of that, the boxes keep closing for tens of seconds after the fan stops
changing, so static keeps creeping up after the output has settled. That is
the "VAVs closing and increasing pressure" behaviour, and it interacts with
the trainee's integral time.

The training payoff: a loop tuned on the slow filling phase winds up its
integral during start-up, then overshoots hard once the boxes throttle, and
can trip the high static switch. A loop tuned on the throttling phase is
sluggish during start-up. Both are things a trainee should see on a real job.

**Honest note on "slow":** in a real duct the air volume alone gives a lag of
well under a second. The slow build-up seen on a real start-up comes mostly
from the drive ramp, the low gain while the boxes are wide open, and the
boxes' own flow loops. The model gets its slowness from those sources. To make
start-up even more sluggish for training, the duct volume, sensor damping and
drive accel time are all instructor settings.

### Instructor settings and disturbances (scenario 1)

- Start-up demand %, occupied demand %, unoccupied minimums
- Drive accel / decel, minimum speed
- Sensor position, damping, noise
- Duct volume (fill lag)
- Box stroke time and box flow-loop deadband
- High static setpoint
- Disturbance buttons: occupancy step (boxes go from max to scheduled flow), a
  group of boxes to minimum, a fire damper closing a branch, a box stuck open,
  a hunting box, sensor tube off (reads 0)

## 4. Scenarios as plug-ins

A scenario is one YAML file plus one physics module:

- which process model it uses and its parameters;
- the initial state (fan off, boxes open, and so on);
- an optional timeline of scripted events ("at 5 min, occupancy step to 60 %");
- which BACnet points it needs and their names in the controller.

The instructor picks the scenario on the web page and presses Reset. Variants
of the same loop share the same points, so the controller program doesn't
change between them. Possible variants of scenario 1:

- small building, oversized fan (very high gain once throttling)
- sensor near the fan vs. at the end of the longest run
- long, slow drive ramp vs. a 10 s ramp
- noisy sensor with no damping (derivative becomes a problem)
- a box schedule where most boxes are close to the fan (abrupt transition) vs.
  spread out (gradual)

Other loop types need their own points. Ideas that give trainees different
process shapes, to build after scenario 1 is right:

| Scenario | Process shape it teaches |
|---|---|
| Building static pressure with return / relief fan | fast, noisy, interacting with supply |
| Discharge air temperature on a chilled water valve | slow, with dead time; valve characteristic |
| Mixed air temperature on economizer dampers | non-linear, outside air dependent |
| Hydronic differential pressure on a pump VFD | like duct static, with valves instead of boxes |
| Zone temperature on reheat | very slow, almost integrating |
| Steam humidifier | long dead time |

## 5. Room for ductwork layout, sizes and a VAV schedule

The physics only asks one question of the duct: for each box, what is the loss
between the fan and its inlet at the current flows? That is a single
interface, `DuctNetwork`, with two versions:

- **v1, now:** trunk with taps. Each box has a position along the trunk and a
  branch loss coefficient, from a CSV (same style as building_simulator's
  vav_schedule.csv): tag, box_max_cfm, box_min_cfm, trunk_position,
  branch_loss_in, stroke_s, description.
- **v2, later:** a real layout. Sections with length, size (round or
  rectangular), fittings and the node each one connects. Loss per section from
  Darcy-Weisbach / equivalent length, solved as a tree. The same VAV schedule
  then gives box sizes and setpoints instead of loss numbers.

Because boxes only see the network through that interface, adding the layout
later doesn't change the box, fan or sensor code, or any scenario that doesn't
use it.

## 6. What comes from building_simulator

Copied into the new repo at commit 5dae180 (recorded in the README), then
trimmed. A shared library would mean refactoring the existing simulator, so
copy rather than share.

| Reused | From | Changes |
|---|---|---|
| BACnet router, devices, priority arrays, COV increments | `hvacsim/bacnet_io.py` | Faster write defaults (section 2) |
| Controller name lookup and OOS writes | `bacnet_io.py` (NameDirectory, ControllerLink) | None |
| Host config, templates, {placeholders} | `hvacsim/config.py` | Adds `scenario:` |
| Model base (inputs, signals, faults, params) | `hvacsim/models/base.py` | None |
| Drive ramp and minimum speed | `models/components/drives/` (ACH580) | Possibly a simplified "generic VFD" |
| Damper / actuator helpers, signed square root | `models/components/airside.py` | None |
| Mock ALC controller for demo and tests | `hvacsim/mockalc.py` | Adds a real PID block (P, I, D, bias, output limits, sample time) |
| Web server and page shell | `hvacsim/web.py`, `static/index.html` | New trend view |
| In-process BACnet test harness and golden traces | `tests/` | New tests for the physics |

Not reused: the plants, AHU sections, coils, psychrometrics and generators.

## 7. Web page for the instructor and trainee

The existing pages refresh once a second and have no trend. For tuning, the
trend is the main thing:

- live trend at 5-10 samples/s: static (as sent and true), setpoint (if
  LOOP_SP is written), speed command, actual fan speed, fan cfm vs. demand;
  selectable windows of 2, 5 and 15 min;
- box strip: each box's damper position and satisfied / starved, ordered by
  branch loss;
- tuning scores after a start-up or step: rise time, overshoot, settling time,
  IAE, oscillation period (useful for ultimate-gain methods);
- scenario picker, Reset, Pause, disturbance buttons, faults, high static
  reset;
- export the trend to CSV, and save / compare runs so a trainee can see before
  and after.

## 8. Build plan

```
pidsim/
  bacnet_io.py, config.py, mockalc.py, web.py   (from building_simulator, trimmed)
  physics/   drive.py, fan.py, duct_network.py, vav_box.py, sensor.py
  scenarios/ base.py, ahu_startup_static.py
  metrics.py    tuning scores
  trend.py      ring buffer for the page and CSV export
  static/       page shell + trend view
configs/
  host.yaml
  scenarios/ahu_startup_static.yaml (+ variants)
  vav_schedule.csv
tests/
```

1. Physics alone, no BACnet. Fan, trunk, boxes, sensor, and a mock PID in a
   test harness. Check the gain change and the staggered box closing against
   the numbers in section 3.
2. BACnet device. Bring over the router and device layer, the points in
   section 2, demo mode with the mock PID.
3. Web page. Trend, box strip, scenario controls.
4. Bench test on the ALC controller. Measure the round trip, adjust write
   rates.
5. Scores, disturbances, variants.
6. Later: ductwork layout (v2 network), more loop types.

## 9. Decisions (answered 30 Nov 2026)

1. **Fan start/stop: yes.** BO-1 SF_SS and the sf_status write are part of
   scenario 1. The fan runs only while SF_SS is On, so integral windup with
   the fan off is part of the exercise.
2. **Defaults: accepted.** 20,000 cfm, 4.5 in. TSP, 12 boxes, 1.5 in.
   setpoint, 0-5 in. sensor, start-up demand 75 %.
3. **Loop timing:** the controller's PID interval is configurable, 1 s at the
   fastest. The physics stays independent of it (section 2), because choosing
   the interval is part of the training.
4. **Benches:** one bench per host; each bench is on its own network.
5. **Device numbers:** router 4090000, virtual network 5090, PID-SIM-1
   4090001.
6. **Stack:** Python, bacpypes3 and aiohttp, same as building_simulator, so the
   BACnet layer copies over unchanged.

## As built: changes since this plan

- **2 Dec 2026:**
  - The controller's Out_Of_Service inputs are named `duct_static_1`,
    `sf_status_1` and `hi_static_1` (template `{n}` placeholder, `n: 1` in
    `bench-1.yaml`).
  - The bench PCs are on their own subnets, so the PC's IP address is a
    required command-line option (`--address`), with `--ip-network` and
    `--controller` for benches that differ from the file.
  - VAV stroke time is 150 s on every box, to match the lab boxes.
  - The instructor can set one box's airflow setpoint by hand, in addition to
    the batch VAV demand and boxes to minimum.
