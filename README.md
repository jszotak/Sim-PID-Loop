# PID Loop Tuning Simulator

Virtual equipment for PID loop tuning training. A real BAS controller runs
the PID loop against a virtual BACnet device; this simulator supplies the
process physics in real time.

Design plan: [`docs/DESIGN_PLAN.md`](docs/DESIGN_PLAN.md) (reviewed 30 Nov 2026). Project history and open items: [`project_history.md`](project_history.md).

## Status

| Phase | What | State |
|---|---|---|
| 1 | Physics, no BACnet: drive, fan, duct, VAV boxes, transmitter, scenario 1, mock PID, offline runner, tests | **done** |
| 2 | BACnet device (router + `PID-SIM-1`), layer copied from `building_simulator` @ `5dae180` | **done** |
| 3 | Web page: live trend, box strip, tuning scores, scenario and instructor controls | **done** |
| 4 | Bench test on the ALC controller | next |
| 5 | Tuning scores on the page, disturbances, scenario variants | |
| 6 | Ductwork layout (sizes, lengths, fittings), more loop types | later |
| S2 | Scenario 2: HW converter with an oversized steam valve; scenarios selectable on the page | **done** (bench test next) |
| S3 | Scenario 3: mixed air temperature on the economizer dampers | **done** (bench test next) |
| S4 | Scenario 4: chiller minimum flow bypass valve | **done** (bench test next) |
| S5 | Scenario 5: building static pressure on the relief fan | **done** (bench test next) |
| S6 | Scenario 6: discharge air temperature on a chilled water valve | **done** (bench test next) |

Scenarios are picked on the page (Scenario → Reset), one at a time. A scenario
that needs other points (scenario 2) swaps PID-SIM-1's objects and the writes to
the controller on Reset; the device instance and address stay the same.

| Scenario file | What | Points template |
|---|---|---|
| `ahu_startup_static.yaml` | Scenario 1: supply fan start-up, duct static | `pid_sim_static.yaml` |
| `hw_converter_oversized.yaml` | Scenario 2: HW converter, steam valve with an 18 % dead band, 140 °F setpoint | `pid_sim_hw_converter.yaml` |
| `hw_converter_right_sized.yaml` | Scenario 2, right-sized valve (before / after, same program) | `pid_sim_hw_converter.yaml` |
| `econ_cold_day.yaml` | Scenario 3: mixed air on the economizer dampers, 10 °F OA | `pid_sim_economizer.yaml` |
| `econ_mild_day.yaml` | Scenario 3 at 45 °F OA: same tuning? | `pid_sim_economizer.yaml` |
| `econ_parallel_blades.yaml` | Scenario 3 with every damper parallel blade | `pid_sim_economizer.yaml` |
| `econ_morning_ramp.yaml` | Scenario 3, OA warming 5 → 50 °F over 2 h | `pid_sim_economizer.yaml` |
| `bypass_load_drop.yaml` | Scenario 4: chiller minimum flow bypass, load 60 → 10 % | `pid_sim_bypass.yaml` |
| `bypass_fast_pump.yaml` | Scenario 4 with a fast pump DP loop (the yo-yo) | `pid_sim_bypass.yaml` |
| `bypass_slow_pump.yaml` | Scenario 4 with a slow pump DP loop | `pid_sim_bypass.yaml` |
| `bypass_right_sized.yaml` | Scenario 4 with the bypass sized for minimum flow | `pid_sim_bypass.yaml` |
| `bypass_start_up.yaml` | Scenario 4, plant start at 10 % load | `pid_sim_bypass.yaml` |
| `bldg_economizer_opens.yaml` | Scenario 5: building static on the relief fan, economizer opens, windy | `pid_sim_building_static.yaml` |
| `bldg_calm_day.yaml` | Scenario 5 on a calm day | `pid_sim_building_static.yaml` |
| `bldg_tight_building.yaml` | Scenario 5, tight building | `pid_sim_building_static.yaml` |
| `bldg_disturbances.yaml` | Scenario 5, doors, exhaust fans, VAV and gusts | `pid_sim_building_static.yaml` |
| `dat_design_load.yaml` | Scenario 6: DAT on a CHW valve, wet coil, 10,000 cfm | `pid_sim_dat.yaml` |
| `dat_low_load.yaml` | Scenario 6 at 4,000 cfm | `pid_sim_dat.yaml` |
| `dat_airflow_turndown.yaml` | Scenario 6, airflow 10,000 → 4,000 cfm over 20 min | `pid_sim_dat.yaml` |
| `dat_chws_upset.yaml` | Scenario 6, chilled water 44 → 50 °F for 10 min | `pid_sim_dat.yaml` |

## Scenario 1: AHU supply fan start-up and duct static

| Loop | Point | Range |
|---|---|---|
| PV | `duct_static` | 0-5 in. w.c. transmitter, 2/3 down the longest run |
| Output | `sf_spd_cmd` | 0-100 % = drive speed, 1:1; at or below the drive minimum (20 %) it runs at minimum |
| Start | `sf_ss` | fan runs only while On |

What the physics does (`pidsim/scenarios/ahu_startup_static.py`):

1. **Filling.** The boxes start wide open and short of their airflow
   setpoints. Extra speed mostly buys airflow; static barely rises.
2. **Transition.** Boxes near the fan, on short branches, reach their
   setpoints first and start closing. The far boxes follow.
3. **Throttling.** Every box holds its airflow, so flow is pinned and extra
   speed goes into pressure. Boxes keep closing for a while after the fan
   settles, so static creeps up.

Measured with the default configuration (`configs/scenarios/ahu_startup_static.yaml`,
`configs/vav_schedule.csv`), steady state:

| Speed command | Static | Boxes satisfied | Static per 1 % command |
|---|---|---|---|
| 30 % → 50 % | 0.07 → 0.22 in. | 0 → 1 | about 0.008 in. |
| 80 % → 85 % | 1.04 → 1.55 in. | 12 | about 0.10 in. (about 13×) |

The physics runs on a fixed 50 ms step whatever rate the controller's PID
executes at; choosing the PID interval is part of the training.

## Running the bench

```bash
pip install -r requirements.txt
python -m pidsim configs/bench-1.yaml --address 192.168.10.60/24      # real controller, real time
python -m pidsim configs/bench-1.yaml --demo --speed 5                 # no network: mock controller runs a PID
```

`configs/bench-1.yaml` (one bench per host):

```
 Bench network (BACnet/IP, ip_network)
 ├── bench controller 240001          duct_static_1 (AI, Out_Of_Service)  sf_status_1 (BI, OOS)  hi_static_1 (BI, OOS)
 └── PID-BENCH-1  <host IP>:47808    router, device 4090000
      └── virtual network 5090
           └── PID-SIM-1  device 4090001  address 5090:1
```

The same config file runs on every bench PC. Each PC is on its own subnet,
so its IP address is given on the command line and **`--address` is required**
(except with `--demo`):

| Option | Example | What it sets |
|---|---|---|
| `--address` | `192.168.10.60/24` | This PC's IP and mask. A bare IP gets `/24`; add `:47809` for another UDP port |
| `--ip-network` | `2400` | BACnet network number of the PC's IP network, as WebCTRL has it (default `host.ip_network`, 1) |
| `--controller` | `240001` | The bench controller's device instance (default `controller.device_instance`) |
| `--scenario` | `PID-SIM-1=configs/scenarios/...` | Start with another scenario |
| `--web-port` | `8080` | Web page port |

For example, a bench on 10.1.20.0/24, IP network 2400, controller 240104:

```bash
python -m pidsim configs/bench-1.yaml --address 10.1.20.60/24 --ip-network 2400 --controller 240104
```

### Points on PID-SIM-1 (`configs/templates/pid_sim_static.yaml`)

| Direction | Object | Name | Notes |
|---|---|---|---|
| controller → sim | `BO-1` | `SF_SS` | Start/Stop, commandable, relinquish default Stop. The fan runs only while it is Start |
| controller → sim | `AO-1` | `SF_SPD_CMD` | 0-100 %, commandable, relinquish default 0 %. Values outside 0-100 are refused |
| controller → sim | `AV-1` | `LOOP_SP` | Optional: write the static setpoint here for the trend and scores (-1 = not used) |
| sim → controller | object named `duct_static_1` | Duct static | 0-5 in. w.c. Deadband 0.005 in., at most every 0.25 s, heartbeat 5 s. **Out_Of_Service** |
| sim → controller | object named `sf_status_1` | Fan status | BI, current-switch style. **Out_Of_Service** |
| sim → controller | object named `hi_static_1` | High static switch | BI, closed (active) = normal. **Out_Of_Service** |
| read-only | `AI-1` `DUCT_STATIC` | | Mode B: read the static with a network input instead |
| read-only | `AV-101…108`, `BV-101…102` | | True static, discharge static, fan speed, cfm, VAV demand, boxes satisfied / starved, process gain, fan status, high static |

The `_1` comes from `vars: {n: 1}` on the instance in `bench-1.yaml`; the
template names the objects `duct_static_{n}` and so on. Objects in the
controller are found by name, exactly as in `building_simulator`:
the object list is read once, Who-Has is the fallback, and a missing name is
retried every 10 s.

**Timing.** The physics steps in fixed 50 ms steps from the wall clock, no
matter when the controller's PID executes (1 s at the fastest on the ALC
side) or when its writes arrive. With a real controller the host refuses
`--speed`; only `--demo` runs faster than real time.

## Scenario 2: HW converter with an oversized steam valve

Design and measured behaviour: [`docs/HW_CONVERTER_DESIGN.md`](docs/HW_CONVERTER_DESIGN.md).

| Loop | Point | Range |
|---|---|---|
| PV | `hws_1` | HW supply temperature, °F (thermowell downstream of the converter) |
| Output | `STM_VLV_CMD` (AO-1) | 0-100 %. Electric actuator, 75 s stroke. No steam below 18 % |
| Start | `HWP_SS` (BO-1) | HW pump; interlock the valve with `hwp_status_1` |

The controller also gets `hwr_1` (AI), `hwp_status_1` (BI) and `hws_hi_lim_1`
(BI, closed = normal; 200 °F, manual reset, spring-closes the valve), all
Out_Of_Service. Setpoint 140 °F. A steady 28 % would drive HWS to 215 °F at half
load. The page shows two gains: **now** (about 4 °F per 1 % in the live band) and
**steady**, once the return water comes back around (14-50 °F per 1 %, by load).

![Scenario 2 in demo mode: Kp 1, Ti 60 s, output low limit 17 %](docs/hw-converter-page.png)

## Scenario 3: mixed air temperature on the economizer dampers

Design and measured behaviour: [`docs/ECONOMIZER_MAT_DESIGN.md`](docs/ECONOMIZER_MAT_DESIGN.md).

| Loop | Point | Range |
|---|---|---|
| PV | `mat_1` | Mixed air temperature, °F (averaging element, 25 s lag) |
| Output | `ECON_DMPR_CMD` (AO-1) | 0-100 % OA open, **direct acting**. 90 s actuator, spring-closes the OA damper with the fan off |
| Start | `SF_SS` (BO-1) | Supply fan (and the return fan with it) |

The controller also gets `oat_1`, `rat_1` (AI), `sf_status_1` and `frz_stat_1`
(BI, closed = normal; 38 °F on the coldest point of the coil face, manual reset,
stops the fan), all Out_Of_Service. Setpoint 55 °F, RAT 72 °F. OA and EA dampers
opposed blade, RA parallel. The gain at the operating point falls about 3× from a
0 °F morning to a 50 °F afternoon; a wound-up or fast start on a cold day trips
the freezestat while MAT still reads in the 40s.

![Scenario 3 in demo mode, 10 °F OA](docs/economizer-page.png)

## Scenario 4: chiller minimum flow bypass

Design and measured behaviour: [`docs/MIN_FLOW_BYPASS_DESIGN.md`](docs/MIN_FLOW_BYPASS_DESIGN.md).

| Loop | Point | Range |
|---|---|---|
| PV | `chw_flow_1` | Chiller evaporator flow, gpm (flow meter, 2 s damping) |
| Output | `BYP_VLV_CMD` (AO-1) | Bypass valve 0-100 %, 30 s stroke. Line size by default (lives in the bottom 10 %) |
| Start | `PLANT_EN` (BO-1) | Pump starts; chiller 30 s after flow is proven |

The controller also gets `chw_dp_1`, `chwp_spd_1` (AI), `chwp_status_1`,
`chlr_status_1` and `chlr_lowflow_1` (BI, closed = normal), all Out_Of_Service.
The pump's DP loop runs inside the simulator (presets slow / medium / fast). The
chiller trips below 270 gpm for 10 s and restarts itself after a minute; the
trainee's setpoint (315 gpm by default) is theirs to push toward the trip.
Opening the bypass drops the DP and the pump answers: a quick symmetric bypass
loop yo-yos with the pump; fast open / slow close settles it.

![Scenario 4 in demo mode, fast pump loop](docs/bypass-page.png)

## Scenario 5: building static pressure on the relief fan

Design and measured behaviour: [`docs/BUILDING_STATIC_DESIGN.md`](docs/BUILDING_STATIC_DESIGN.md).

| Loop | Point | Range |
|---|---|---|
| PV | `bldg_static_1` | Building static, in. w.c., ±0.25 in. transmitter, roof reference port |
| Output | `RLF_SPD_CMD` (AO-1) | Relief fan speed 0-100 %, **direct acting**. 30 s ramp, 20 % minimum (moves no air below about 25 %) |
| Start | `RLF_SS` (BO-1) | Relief fan |

The controller also gets `rlf_status_1` (BI), `econ_pos_1` and `sa_cfm_1` (AI)
for the relief enable; the AHU and its economizer run inside the simulator.
Setpoint about 0.05 in. 1 % of relief speed moves the building about 0.002 in.;
wind at the roof port wanders ±0.02 in. The lesson is filtering, low gain and
long integral: an aggressive tuning turns wind into fan speed.

![Scenario 5 in demo mode, economizer open, windy](docs/building-static-page.png)

## Scenario 6: discharge air temperature on a chilled water valve

Design and measured behaviour: [`docs/DAT_CHW_VALVE_DESIGN.md`](docs/DAT_CHW_VALVE_DESIGN.md).

| Loop | Point | Range |
|---|---|---|
| PV | `dat_1` | Discharge air temperature, °F (averaging sensor, 20 s lag) |
| Output | `CHW_VLV_CMD` (AO-1) | 2-way equal-percentage valve 0-100 %, **direct acting**, 90 s stroke |
| Start | `SF_SS` (BO-1) | Supply fan |

The controller also gets `mat_1`, `sa_cfm_1`, `chws_temp_1` (AI) and
`sf_status_1` (BI); the AHU's airflow and mixed air run inside the simulator.
Wet coil, 12 segments with water and metal mass: the cold-water front takes
about 40 s to cross the coil at design flow and minutes at low load, and the
gain rises as the valve closes. The slow loop of the set; derivative helps.

![Scenario 6 in demo mode, design load](docs/dat-page.png)

## Web page

`http://<host>:8080` (port from `web.port` or `--web-port`).

![Start-up with Kp 60, Ti 30](docs/trend-page-startup.png)
![Demand step, then the static tube pulled off](docs/trend-page-disturbance.png)

- **Live trend**, 5 samples/s, 2 / 5 / 15 / 30 min windows. Three panels on a
  shared time axis: duct static with setpoint (and true static, optional);
  speed command with actual fan speed, and a tick each time a speed command
  arrives from the controller (so the PID interval is visible); supply airflow
  against VAV demand. Hover for every value at that instant. High static trips
  are shaded.
- **Tuning scores** since the latest mark: rise time, overshoot, settling
  (±5 %), IAE, oscillation period, peak static and discharge, and the measured
  command interval. A reset, a setpoint change (LOOP_SP), a disturbance or a
  fault moves the mark; *Mark now* does it by hand. Score against LOOP_SP or a
  setpoint typed on the page.
- **Saved runs:** *Save run* keeps the run since the mark; pick it under
  *Overlay* to draw it over the live trend, aligned at the mark (before / after a
  tuning change). Saved runs survive a Reset.
- **VAV boxes** in duct order: damper position, airflow vs setpoint, inlet
  static, and state (opening, throttling, starved).
- **One box's airflow setpoint:** under Disturbances, pick a box, type its
  setpoint (0 to its max cfm, so below its minimum is allowed) and *Set*. The
  box table shows "(hand)" next to it. *Follow demand* hands it back. A VAV
  demand change, *Boxes to minimum* or *Boxes back to demand* clears every hand
  setpoint. In a timeline: `{ at: 600, box_sp: "VAV-12=600" }`, `"VAV-12=demand"`.
- **Instructor:** scenario picker + Reset, Pause, VAV demand, boxes to minimum,
  high static reset, faults, process settings (drive ramps, transmitter
  damping and noise, duct volume, box deadband), the BACnet objects with their
  priority arrays, the writes to the controller, and the event log.
- **Download CSV** of the trend buffer (last 30 min).

## Trying it without a controller or BACnet

```bash
pip install -r requirements.txt
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --sp 1.5 --kp 60 --ti 30
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --kp 40 --ti 10 --no-anti-windup   # windup overshoot
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --kp 60 --ti 30 --interval 5      # slow PID interval hunts
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --hold 75 --csv run.csv          # open loop
python tools/run_offline.py configs/scenarios/hw_converter_oversized.yaml --sp 140 --kp 1 --ti 60 --out-min 17   # holds 140 F
python tools/run_offline.py configs/scenarios/hw_converter_oversized.yaml --sp 140 --kp 5 --ti 60                # slams the valve
python tools/run_offline.py configs/scenarios/econ_cold_day.yaml --sp 55 --kp 5 --ti 60                          # direct acting (automatic)
python tools/run_offline.py configs/scenarios/econ_cold_day.yaml --sp 55 --kp 20 --ti 30                         # hunts on a cold day
python tools/run_offline.py configs/scenarios/bypass_fast_pump.yaml --sp 315 --kp 0.1 --ti 20 --minutes 15        # bypass loop
python tools/run_offline.py configs/scenarios/bldg_economizer_opens.yaml --sp 0.05 --kp 200 --ti 30 --minutes 12  # building static
python tools/run_offline.py configs/scenarios/dat_low_load.yaml --sp 55 --kp 10 --ti 120 --td 20 --minutes 20      # DAT, low load
```

`--set PARAM=VALUE` overrides any scenario parameter, e.g. `--set accel_s=60`.

## VAV schedule

`configs/vav_schedule.csv`, one row per box: `tag, box_max_cfm, box_min_cfm,
trunk_position (0 = fan, 1 = far end), branch_loss_in (at max flow), stroke_s (150 s on the lab boxes),
description`, plus optional `open_static_in`, `deadband_pct`, `demand_factor`.
The duct sits behind one interface (`pidsim/physics/duct_network.py`), so a
real ductwork layout can replace the trunk-with-taps model later without
changing the boxes, fan or scenarios.

## Layout

```
pidsim/
  models/base.py           EquipmentModel (from building_simulator @ 5dae180, unchanged)
  physics/                 drive, fan, duct_network, vav_box, sensor, steam, actuator, temperature, psychro
  scenarios/               base (fixed step, timeline, page description), ahu_startup_static, hw_converter,
                           economizer_mat, min_flow_bypass, building_static, dat_chw_valve,
                           registry + YAML loader
  schedule.py              VAV schedule CSV
  mockpid.py               PID standing in for the controller (offline runs, tests, demo)
  bacnet_io.py             router, devices, name lookup, controller writes (from building_simulator)
  config.py                host config + templates (from building_simulator, trimmed)
  mockalc.py               mock controller with a PID block for --demo (from building_simulator, trimmed)
  runner.py                host: python -m pidsim configs/bench-1.yaml
  trend.py                 trend buffer, marks, scores, saved runs, CSV
  web.py, static/index.html  the bench page
  metrics.py               rise, overshoot, settling, IAE, oscillation period
configs/bench-1.yaml       bench host: router, network numbers, PID-SIM-1
configs/templates/         device points lists
configs/scenarios/         one YAML per scenario
configs/vav_schedule.csv
tools/run_offline.py
tests/
```

## Tests

```bash
python -m pytest -q
```
