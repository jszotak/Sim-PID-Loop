# PID Loop Tuning Simulator

Virtual equipment for PID loop tuning training. A real BAS controller runs
the PID loop against a virtual BACnet device; this simulator supplies the
process physics in real time.

Design plan: [PID Loop Tuning Simulator: Design Plan](https://claude.ai/artifact/YWiQumRG1CVZxHtvQafJCL)

## Status

| Phase | What | State |
|---|---|---|
| 1 | Physics, no BACnet: drive, fan, duct, VAV boxes, transmitter, scenario 1, mock PID, offline runner, tests | **done** |
| 2 | BACnet device (router + `PID-SIM-1`), copied from `building_simulator` @ `5dae180` | next |
| 3 | Web page: live trend, box strip, scenario controls | |
| 4 | Bench test on the ALC controller | |
| 5 | Tuning scores on the page, disturbances, scenario variants | |
| 6 | Ductwork layout (sizes, lengths, fittings), more loop types | later |

## Scenario 1: AHU supply fan start-up and duct static

| Loop | Point | Range |
|---|---|---|
| PV | `duct_static` | 0-5 in. w.c. transmitter, 2/3 down the longest run |
| Output | `sf_spd_cmd` | 0-100 % (min speed..100 % on the drive) |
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
| 30 % → 50 % | 0.17 → 0.32 in. | 0 → 4 | about 0.008 in. |
| 75 % → 80 % | 1.05 → 1.44 in. | 12 | about 0.08 in. (about 10×) |

The physics runs on a fixed 50 ms step whatever rate the controller's PID
executes at; choosing the PID interval is part of the training.

## Trying it without a controller

```bash
pip install -r requirements.txt
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --sp 1.5 --kp 60 --ti 30
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --kp 40 --ti 10 --no-anti-windup   # windup overshoot
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --kp 60 --ti 30 --interval 5      # slow PID interval hunts
python tools/run_offline.py configs/scenarios/ahu_startup_static.yaml --hold 75 --csv run.csv          # open loop
```

`--set PARAM=VALUE` overrides any scenario parameter, e.g. `--set accel_s=60`.

## VAV schedule

`configs/vav_schedule.csv`, one row per box: `tag, box_max_cfm, box_min_cfm,
trunk_position (0 = fan, 1 = far end), branch_loss_in (at max flow), stroke_s,
description`, plus optional `open_static_in`, `deadband_pct`, `demand_factor`.
The duct sits behind one interface (`pidsim/physics/duct_network.py`), so a
real ductwork layout can replace the trunk-with-taps model later without
changing the boxes, fan or scenarios.

## Layout

```
pidsim/
  models/base.py           EquipmentModel (from building_simulator @ 5dae180, unchanged)
  physics/                 drive, fan, duct_network, vav_box, sensor
  scenarios/               base (fixed step, timeline), ahu_startup_static, registry + YAML loader
  schedule.py              VAV schedule CSV
  mockpid.py               PID standing in for the controller (offline runs, tests, demo)
  metrics.py               rise, overshoot, settling, IAE, oscillation period
configs/scenarios/         one YAML per scenario
configs/vav_schedule.csv
tools/run_offline.py
tests/
```

## Tests

```bash
python -m pytest -q
```
