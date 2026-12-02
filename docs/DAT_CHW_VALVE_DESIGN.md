# Scenario 6: discharge air temperature on a chilled water valve (design)

2 Dec 2026 · Built (see **As built** at the end for measured numbers). Numbered review questions are in section 9.
Each has a proposed default. Numbers marked *(A)* are assumptions. Gains and delays in
section 3 are estimates from a quick dry-coil calculation. Phase 1 measures them.

## 1. Summary

An air handler's chilled water cooling coil with a 2-way control valve. The trainee's
ALC controller runs the discharge air temperature (DAT) loop:
- DAT (°F) comes in;
- the CHW valve command (0-100 %) goes out.

The AHU's supply fan, its airflow (VAV) and the mixed air temperature run inside the
simulator on the instructor's settings and the timeline. PID-SIM-1 runs it as another
scenario, selected on the page.

What makes this loop different from the other five:

- **Dead time, and it changes with load.**
  - When the valve moves, the change has to travel through the coil's tubes before the
    air feels it. The water in the coil takes volume ÷ flow to get through: about 18 s
    at design flow, but over 2 minutes at low load.
  - Add the coil's metal and the duct sensor, and this is the slow, wait-and-see loop
    of the set.
  - Integral time has to respect the dead time, or the loop cycles slowly and
    stubbornly.
- **The gain rises as the load falls.**
  - At low airflow the valve works near its closed end, where an equal-percentage valve
    and a coil that is barely cooling make each 1 % count for more: about 6× the
    design-load gain.
  - So a tuning that is crisp at design load hunts at low load. Low load is also where
    the dead time is longest. Both effects push the same way.
- **Its disturbances come from the airside and the plant:**
  - VAV airflow changes;
  - the economizer moving the mixed air temperature;
  - the chilled water supply temperature rising (a chiller staging or tripping, a
    reset);
  - the CHW DP sagging.
- **Derivative earns its keep here**, in moderation. This is the one loop of the set
  with enough dead time and little enough noise for it to help.
- **Direct acting:** DAT above setpoint opens the valve.

## 2. Points

The device is the same: PID-SIM-1, device 4090001, at 5090:1. The controller program for
this scenario is its own program. Object numbers BO-1, AO-1 and AV-1 match the other
scenarios.

| Direction | Object | Name | Notes |
|---|---|---|---|
| controller → sim | sim BO-1 | `SF_SS` | Supply fan start/stop. Relinquish default Stop. The cooling loop should be enabled on fan status |
| controller → sim | sim AO-1 | `CHW_VLV_CMD` | CHW valve command, 0-100 %. Relinquish default 0 % |
| controller → sim | sim AV-1 | `LOOP_SP` | Optional: DAT setpoint, for the trend and scores (-1 = not used) |
| sim → controller | object named `dat_1` | Discharge air temperature | AI, Out_Of_Service, °F. Duct averaging sensor, 20 s lag *(A)*. Deadband 0.1 °F, at most every 0.25 s, heartbeat 5 s |
| sim → controller | object named `mat_1` | Mixed air temperature | AI, OOS, °F (the simulated AHU's) |
| sim → controller | object named `sf_status_1` | Supply fan status | BI, OOS |
| sim → controller | object named `sa_cfm_1` | Supply airflow | AI, OOS, cfm (the simulated AHU's) |
| sim → controller | object named `chws_temp_1` | CHW supply temperature | AI, OOS, °F (at the coil) |
| read-only | sim AI-1 `DAT` | | Mode B: read DAT with a network input instead |
| read-only | sim AV-101… | monitor points | True DAT, valve position, CHW flow (gpm), CHW return temperature, coil load (MBH), coil transit time (s), process gain now (°F/%) |

## 3. Physics

### Components

1. **CHW supply.** 44 °F *(A)*, with an instructor setting and disturbances. A constant
   DP across the coil branch of 12 psi *(A)* from the plant, which can sag as a
   disturbance.
2. **CHW valve.**
   - 2-way, equal percentage, rangeability 50, authority 0.5 *(A)*.
   - Sized for about 100 gpm wide open, so design flow (about 50 gpm) is about 75 % open
     *(A)*.
   - Actuator: 90 s stroke *(A)*.
3. **Coil.**
   - Counterflow, split into segments along the water path. Each segment has its tube
     water and fin/tube metal mass, and air-to-water heat transfer.
   - Sized for 10,000 cfm, 80 °F entering, 55 °F leaving, with 44 °F water *(A)*.
   - About 15 gallons of water in the tubes *(A)*. The water's transit time is the dead
     time.
   - Metal and water mass add a lag of tens of seconds.
   - Wet coil: see question 3.
4. **Air side** (run by the simulator):
   - VAV supply airflow: 10,000 cfm design, down to 3,000 cfm *(A)*;
   - mixed air temperature, 78 °F by default *(A)*;
   - both follow the instructor and the timeline;
   - fan start/stop from the controller.
5. **DAT sensor.** Duct averaging element about 10 ft downstream, 20 s lag *(A)*, with a
   little noise (±0.1 °F *(A)*).

### Why the response is the way it is (dry-coil estimates, MAT 78 °F, DAT 55 °F)

| Supply airflow | Valve for 55 °F | CHW flow | Gain | Coil water transit (dead time) |
|---|---|---|---|---|
| 10,000 cfm (design) | about 75 % | about 50 gpm | about 0.09 °F per 1 % | about 18 s |
| 6,000 cfm | about 37 % | about 12 gpm | about 0.35 °F per 1 % | about 75 s |
| 4,000 cfm | about 21 % | about 7 gpm | about 0.54 °F per 1 % | about 2.3 min |

- From design to low load the gain rises about 6× and the dead time about 8×.
- A loop tuned at design load with a short integral time cycles at low load, with
  periods of several minutes.
- A loop tuned at low load is sluggish at design.
- The instructor can show both by changing the airflow.

Time scales:
- **Seconds:** valve stroke, 1 % in about 1 s.
- **18 s to over 2 min:** the coil transit (dead time).
- **Tens of seconds:** coil metal and water mass.
- **About 20 s:** DAT sensor lag.
- **Minutes:** airflow and MAT changes.

## 4. Scenario files and variants

One physics module, `pidsim/scenarios/dat_chw_valve.py`, and the template
`configs/templates/pid_sim_dat.yaml`. Scenario YAMLs, all on the same points:

| File | What it sets up |
|---|---|
| `dat_design_load.yaml` | 10,000 cfm, MAT 78 °F, fan off at reset. Tune here |
| `dat_low_load.yaml` | 4,000 cfm: the same tuning against 6× the gain and 8× the dead time |
| `dat_airflow_turndown.yaml` | Airflow ramps 10,000 → 4,000 cfm over 20 min *(A)*: watch the loop go from fine to hunting |
| `dat_chws_upset.yaml` | Design load; at 10 min the CHW supply rises 44 → 50 °F for 10 min (chiller trip) |

## 5. Instructor settings, disturbances and faults

**Settings:**
- Supply airflow
- MAT
- CHW supply temperature
- CHW DP
- Valve stroke time
- Valve authority
- DAT sensor lag
- Sensor noise

**Disturbances:**
- Airflow step or ramp
- MAT step (the economizer moving)
- CHW supply temperature step or ramp
- CHW DP sag

**Faults:**
- CHW valve stuck
- Valve actuator failed closed
- DAT sensor failed
- Coil airside fouled (UA −30 %)
- CHW supply lost (pump trip: no flow)

## 6. What comes from the existing code

| Reused | From | Changes |
|---|---|---|
| Scenario base, page description, trend, scores, switching on Reset, demo controller | `pidsim/scenarios/base.py`, `trend.py`, `runner.py`, `mockalc.py` | None |
| Actuator, temperature sensor | `pidsim/physics/actuator.py`, `temperature.py` | None |
| Equal-percentage valve with authority | building_simulator `airside.py` (`equal_percentage`) | Copied |
| Plug-flow pipe cells | `pidsim/scenarios/hw_converter.py` (`Pipe`) | Moved to a shared module for the coil tubes |
| Coil heat transfer | building_simulator `WaterCoil` to compare against | New segmented coil with metal mass |

For the page:
- **Panel 1:** DAT against setpoint, with MAT for scale (optional).
- **Panel 2:** valve command against valve position.
- **Panel 3:** CHW flow and the coil water transit time (the dead time, live).
- **Side table:** airflow, MAT, CHW supply and return, coil load, gain now, dead time
  now.

## 7. Build plan

1. **Physics alone**, with the mock PID. Tests for:
   - the gain and dead-time table in section 3;
   - a design-load tuning holding at design, and cycling at low load;
   - derivative helping;
   - a CHW supply upset;
   - airflow and MAT disturbances;
   - each fault.
2. **Template, scenario files and demo.**
3. **Page panels** and instructor controls.
4. **Bench test** with a trainee program.

## 8. Not modelled (v1)

- Coil freezing and preheat.
- Humidity control and reheat (question 3).
- The CHW plant beyond a supply temperature and a DP.
- 3-way valves (question 1).
- Duct static and fan control (scenario 1 covers that).

## 9. Review questions

### Answered (2 Dec 2026)

1. **Valve:** 2-way only, as proposed.
3. **Wet coil:** yes, the simplified wet coil.

The rest were accepted as proposed.

### Original questions (proposed defaults)

1. **Valve:** 2-way equal percentage, authority 0.5, about 100 gpm wide open (design
   about 75 % open), 90 s stroke. **Default:** accept. Do you want a 3-way valve
   variant, or an oversized one?
2. **Coil and AHU:** 10,000 cfm, 80 °F entering, 55 °F leaving, 44 °F water, about
   50 gpm at design, about 15 gal of water in the tubes. VAV down to 3,000 cfm.
   **Default:** accept.
3. **Wet coil:**
   - (a) dry coil only (sensible heat; simpler, and DAT is sensible);
   - (b) a simplified wet coil, where entering humidity adds latent load: more water
     flow and a warmer return for the same DAT.

   **Default (b)**, with MAT humidity as an instructor setting. Is the latent effect on
   the valve position worth showing to trainees?
4. **Setpoint and sensor:** DAT 55 °F, averaging sensor 20 s lag, ±0.1 °F noise.
   **Default:** accept.
5. **CHW plant:** 44 °F supply, 12 psi branch DP, both settable, with upsets.
   **Default:** accept.
6. **Fan start:** `SF_SS` from the controller, with no airflow and no coil load when off.
   The cooling loop should be enabled on fan status, the same windup lesson as before.
   **Default:** accept.
7. **Point names:**
   - in the controller: `dat_1`, `mat_1`, `sf_status_1`, `sa_cfm_1`, `chws_temp_1`;
   - on the sim: `SF_SS`, `CHW_VLV_CMD`, `LOOP_SP`.

   **Default:** accept, or give the names your program will use.
8. **Variants:** design load, low load, airflow turndown, CHW upset (section 4).
   **Default:** accept.
9. **Demo mode:** a direct-acting mock PID, tuned for the middle of the range, chosen in
   phase 1. **Default:** accept.
10. **Low limit:** no freeze or low-DAT safety in v1 (a CHW coil can't freeze the air
    below the water temperature). **Default:** accept.

## As built (2 Dec 2026)

### Code

| Piece | Where |
|---|---|
| Physics | `pidsim/scenarios/dat_chw_valve.py` (12-segment counterflow coil, each segment its tube water plus fin/tube metal, plug flow; wet or dry per segment; equal-percentage valve with authority) |
| Psychrometrics | `pidsim/physics/psychro.py` |
| Points | `configs/templates/pid_sim_dat.yaml` |
| Scenarios | `dat_design_load.yaml`, `dat_low_load.yaml`, `dat_airflow_turndown.yaml`, `dat_chws_upset.yaml` |
| Tests | `tests/test_dat_chw.py`; switching and the demo in `tests/test_bacnet.py`; `tests/test_tools.py` runs `run_offline.py` on every scenario file |

### Changes from the draft

- **Wet coil** (answer 3): per segment, dry when the node is above the air's dew point.
  Below it, the air's enthalpy moves toward saturation at the node temperature (Lewis
  number 1).
- **The coil's UA is calibrated at reset** so the design point holds: 10,000 cfm,
  78 °F with a 60 °F dew point, 44 °F water, 50 gpm, 55 °F. At design: 384 MBH, of which
  248 sensible, with CHW return at 59.4 °F.
- **Coil metal:** 150 Btu/°F *(A)*. The cold-water front moves through the coil at
  (water + metal) ÷ flow, slower than the water itself: about 40 s at design.
- **There is no pure dead time.** In counterflow, the chilled water enters at the
  air-leaving face, so the first rows answer a valve move within seconds. The rest of
  the change comes as the front works through. So it behaves as a short delay plus a
  lag that grows at low flow, not as a clean dead time.
- **The equal-percentage valve uses the modified form** (R^(x−1) − (1−x)/R), so it
  closes smoothly to zero instead of jumping to 2 % flow off the seat.
- **The latent load softens the low-load gain.** On a humid day the gain rises about
  1.8× from design to 3,000 cfm. With dry entering air it rises about 3.4×. The draft's
  6× was a dry-coil estimate.

### Measured: steady state (MAT 78 °F, 60 °F dew point, 44 °F water, DAT 55 °F)

| Airflow | Valve | CHW flow | Gain | Cold-water front through the coil | CHW return |
|---|---|---|---|---|---|
| 10,000 cfm | 75 % | 50 gpm | 0.19 °F per 1 % | about 40 s | 59.4 °F |
| 8,000 cfm | 61 % | 31 gpm | 0.25 | about 65 s | 63.2 °F |
| 6,000 cfm | 48 % | 19 gpm | 0.30 | about 105 s | 67.0 °F |
| 4,000 cfm | 33 % | 10 gpm | 0.34 | about 3 min | 70.7 °F |
| 3,000 cfm | 24 % | 7 gpm | 0.35 | about 4.5 min | 72.6 °F |

With dry entering air (45 °F dew point) the gain goes 0.20 → 0.67 °F per 1 % over the
same range. The valve sits about 15 % further closed on a dry day for the same DAT.

A valve step of +5 % reaches 63 % of its final DAT change in about 19 s at design and
55 s at 4,000 cfm, before the sensor's own 20 s lag.

### Measured: closed loop (mock PID, direct acting, 1 s interval, fan started at t = 0)

| Tuning | 10,000 cfm | 4,000 cfm |
|---|---|---|
| Kp 5 %/°F, Ti 180 s | No overshoot, about 10 min to settle | 9 % overshoot |
| Kp 10, Ti 120 s | 3 % overshoot, holds ±0.1 °F | 24 % overshoot, then holds |
| Kp 10, Ti 120 s, Td 20 s | 2 % overshoot | **3 % overshoot**: derivative earns its keep here |
| Kp 15, Ti 90 s (the demo) | 1 % overshoot, settles in about 4.5 min | 26 % overshoot, settles in about 4 min |
| Kp 20, Ti 60 s | 10 % overshoot, holds ±0.2 °F | 34 % overshoot, then holds |
| Kp 30-60, Ti 30-40 s | Cycles 53-58 °F, valve swinging 45-100 % | Cycles 50-57 °F, **valve slams shut** every cycle |

- **Same tuning, low load:** the cold start overshoots about 3× as much.
- **Aggressive tunings cycle at both loads.** At low load the valve hits closed each
  cycle and the swings are larger.
- **Derivative cuts the low-load overshoot from 24 % to 3 %.** But on a ±0.1 °F sensor,
  Td 20 s with Kp 10 kicks the valve command about ±30 % on noise. The 90 s actuator
  smooths it, but it shows why derivative needs filtering. The demo runs PI for that
  reason.
- **CHW supply at 50 °F, design load:** the valve runs out of room (wide open). DAT sits
  about 1.7 °F over setpoint until the water comes back.

### Demo mode

The template's demo PID: direct acting, Kp 15 %/°F, Ti 90 s, Td 0, 1 s interval,
setpoint 55 °F, enabled on fan status.

