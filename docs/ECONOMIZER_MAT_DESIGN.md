# Scenario 3: mixed air temperature on the economizer dampers (design)

2 Dec 2026 · Built (see **As built** at the end for measured numbers). Numbered review questions are in section 9.
Each has a proposed default. Numbers marked *(A)* are assumptions. Gains in section 3
are estimates from a quick steady-state calculation of the damper and duct pressures.
Phase 1 measures them, as it did for scenarios 1 and 2.

## 1. Summary

An air handler's mixing box: outside air (OA) and return air (RA) dampers on one
actuator, linked so the RA damper closes as the OA damper opens. A constant-volume supply
fan draws air through them.

The trainee's ALC controller runs the mixed air temperature (MAT) loop:
- MAT (°F) comes in from an averaging element across the mixing plenum.
- The damper command (0-100 % OA) goes out.

PID-SIM-1 runs it as a third scenario, selected on the page like the other two.

What makes this loop different:

- **The gain depends on the weather.** MAT = x·OAT + (1 − x)·RAT, where x is the OA
  fraction. So the change in MAT per 1 % of damper is proportional to RAT − OAT: about
  2.7× larger at 0 °F than at 45 °F. A loop tuned on a mild afternoon oscillates on a
  cold morning. A loop tuned on a cold morning is sluggish in spring.
- **The dampers are non-linear, and the blade type changes how.**
  - Parallel blades with low authority do most of their mixing in the first 20-30 % of
    stroke.
  - Opposed blades are flat at first, then steep in mid-stroke.

  Combined with the weather, the gain at the operating point varies about 6× with
  parallel blades and about 2-3× with opposed blades (section 3).
- **Direct acting.** MAT above setpoint needs *more* outside air, so the loop is direct
  acting. Scenarios 1 and 2 were reverse acting, so getting the action wrong is part of
  the exercise.
- **Noise.** Cold outside air doesn't mix completely. Even an averaging element sees a
  temperature that wanders, and the wandering grows with RAT − OAT. Derivative action
  becomes a problem, and filtering versus loop speed becomes a choice.
- **Real consequences.**
  - On a cold day, an overshoot toward open OA drops the coldest part of the coil face
    below the freezestat setting. The freezestat trips: the fan stops, the OA damper
    spring-closes, and it needs a manual reset.
  - Because of stratification, the freezestat can trip while MAT still reads in the 40s.
  - Integral windup with the fan off (dampers in the trainee's program still "trying")
    is the same lesson as scenario 1's start-up.

## 2. Points

The device is the same: PID-SIM-1, device 4090001, at 5090:1. The controller program for
this scenario is its own program. Object numbers BO-1, AO-1 and AV-1 match scenarios 1
and 2.

| Direction | Object | Name | Notes |
|---|---|---|---|
| controller → sim | sim BO-1 | `SF_SS` | Supply fan start/stop. Relinquish default Stop |
| controller → sim | sim AO-1 | `ECON_DMPR_CMD` | Economizer damper command, 0-100 % = OA damper open (RA damper the reverse). Relinquish default 0 % |
| controller → sim | sim AV-1 | `LOOP_SP` | Optional: MAT setpoint, for the trend and scores (-1 = not used) |
| sim → controller | object named `mat_1` | Mixed air temperature | AI, Out_Of_Service. Deadband 0.1 °F *(A)*, at most every 0.25 s, heartbeat 5 s |
| sim → controller | object named `oat_1` | Outside air temperature | AI, OOS. For economizer enable and lockouts in the trainee's program |
| sim → controller | object named `rat_1` | Return air temperature | AI, OOS |
| sim → controller | object named `sf_status_1` | Supply fan status | BI, OOS. Current-switch style |
| sim → controller | object named `frz_stat_1` | Freezestat | BI, OOS, closed (active) = normal |
| read-only | sim AI-1 `MAT` | | Mode B: read MAT with a network input instead |
| read-only | sim AV-101… | monitor points | OA fraction (%), OA / RA / total airflow (cfm), damper position, mixing plenum static (in.), true MAT, coldest coil-face temperature, process gain now (°F/%) |

## 3. Physics

### Components, in the order the air moves

1. **Outside air path.** Louver and intake duct, 0.15 in. at 10,000 cfm *(A)*, then the
   OA damper (0.05 in. wide open at 10,000 cfm *(A)*). Authority about 25 %.
   - A wind gust adds a fluctuating pressure at the louver, about ±0.02 in. *(A)*, so the
     OA flow and MAT wander. This is an instructor setting.
2. **Return air path.** The return plenum sits at −0.10 in. *(A)*: return duct loss, no
   return fan. Then the RA damper, the same size as the OA damper.
3. **Dampers.**
   - One actuator; the RA damper is linked in reverse.
   - Inherent characteristic by blade type: parallel blades close to linear in
     conductance, opposed blades closer to equal percentage *(A)*.
   - 2 % leakage when closed.
   - Installed characteristic and authority come from the series resistances above,
     not from a lookup table.
4. **Mixing plenum and fan.** Each step solves for the plenum static where OA flow plus
   RA flow equals what the constant-speed supply fan delivers on its curve. Design is
   10,000 cfm *(A)*. The total airflow dips a little in mid-stroke, as it does on real
   linked dampers.
5. **Mixing and stratification.**
   - MAT = x·OAT + (1 − x)·RAT (dry bulb; humidity not modelled).
   - The air is not perfectly mixed. Across the coil face the spread is about
     k·x(1 − x)·(RAT − OAT), with k about 0.5 *(A)*. The coldest point is below the
     average MAT by about half that spread.
6. **MAT sensor.**
   - Averaging element: reads the plane average plus a small leftover bias. Lag about
     25 s *(A)*. Noise grows with x(1 − x)·|RAT − OAT|, about ±0.7 °F at 0 °F OA *(A)*.
   - Variant: a single-point sensor, with a bias of up to ±half the spread depending on
     where it sits.
7. **Actuator.** Modulating, 90 s stroke *(A)*. It spring-closes the OA damper (RA
   opens) in about 20 s when the fan stops or the freezestat trips *(A)*.
8. **Freezestat.** Senses the coldest point of the coil face. 38 °F, manual reset *(A)*.
   It stops the fan and closes the OA damper.
9. **Outside and return air.** Instructor settings: OAT (main knob, step or ramp in
   °F/h) and RAT (72 °F).

### Why the response is the way it is (estimates)

OA fraction x against damper position, constant-volume fan, the pressures above:

| Damper | 0 % | 10 % | 20 % | 30 % | 40 % | 50 % | 70 % | 100 % |
|---|---|---|---|---|---|---|---|---|
| Parallel blades | 3 % | 19 % | 33 % | 45 % | 54 % | 61 % | 74 % | 97 % |
| Opposed blades | 3 % | 5 % | 12 % | 22 % | 37 % | 54 % | 82 % | 97 % |

With MAT setpoint 55 °F and RAT 72 °F, the operating point and the gain there:

| OAT | x needed | Parallel: position, gain | Opposed: position, gain |
|---|---|---|---|
| 0 °F | 24 % | about 13 %, **1.0 °F per 1 %** | about 27 %, 0.7 °F per 1 % |
| 30 °F | 40 % | about 28 %, 0.5 °F per 1 % | about 37 %, 0.6 °F per 1 % |
| 45 °F | 63 % | about 52 %, 0.2 °F per 1 % | about 50 %, 0.5 °F per 1 % |
| 50 °F | 77 % | about 75 %, 0.17 °F per 1 % | about 70 %, 0.3 °F per 1 % |

- **Parallel blades:** about 6× gain change from a cold morning to a mild day, with the
  steep part right where cold-weather control happens (10-20 % open).
- **Opposed blades:** about 2-3× gain change. More linear in use, but the first 15 % of
  stroke barely moves air.
- **OAT above 55 °F:** full OA can't reach setpoint. The output saturates at 100 % and
  winds up, unless the program locks the economizer out.
- **OAT below about 0 °F (parallel blades):** even a typical 15 % minimum position
  brings in more OA than 55 °F needs. With no preheat (question 10), MAT sits below
  setpoint with the output at its minimum.

Time scales:
- **About 1 s:** mixing and transport to the sensor.
- **About 25 s:** averaging element lag.
- **Seconds to tens of seconds:** the 90 s actuator moves 1 % in under a second.
- **Instant:** wind gusts.

No dead time worth mentioning: this loop is fast. Its difficulty is the gain changing
with the weather and the damper curve, and the noise.

## 4. Scenario files and variants

One physics module, `pidsim/scenarios/economizer_mat.py`, and the template
`configs/templates/pid_sim_economizer.yaml`. Scenario YAMLs, all on the same points:

| File | What it sets up |
|---|---|
| `econ_cold_day.yaml` | OAT 10 °F, OA and EA opposed blade, RA parallel (as answered), averaging element, fan off at reset |
| `econ_mild_day.yaml` | Same unit, OAT 45 °F: retune or not? |
| `econ_parallel_blades.yaml` | OAT 10 °F, every damper parallel blade: compare with the cold day |
| `econ_morning_ramp.yaml` | OAT ramps 5 → 50 °F over 2 h *(A)* (speed it up in demo): watch a fixed tuning go from hunting to sluggish |
| later, if wanted | single-point sensor |

## 5. Instructor settings, disturbances and faults

**Settings:**
- OAT
- RAT
- OAT ramp rate
- Wind gust amplitude
- Stratification factor
- Sensor lag
- Sensor noise
- Actuator stroke time
- Freezestat setpoint
- Fan design airflow

**Disturbances:**
- OAT step
- OAT ramp start and stop
- RAT step
- Gust burst (stronger wind for 2 min)
- Freezestat reset

**Faults:**
- Damper linkage slipped (dampers stay where they are, the actuator still moves)
- Actuator failed (spring-closes)
- RA damper stuck open
- Averaging element pulled loose (now a single point near the OA side, reads cold)
- OAT sensor failed (affects the trainee's enable logic)
- Freezestat failed (never trips)

## 6. What comes from the existing code

| Reused | From | Changes |
|---|---|---|
| Scenario base, page description, trend, scores, switching on Reset | `pidsim/scenarios/base.py`, `trend.py`, `runner.py` | None |
| BACnet device, controller writes by name, demo controller | `pidsim/bacnet_io.py`, `mockalc.py` | The demo PID becomes direct acting for this scenario (template setting) |
| Damper conductance curve | building_simulator `airside.py` (`damper_fraction`) | Copied; blade-type presets |
| Actuator with spring return | `pidsim/physics/steam.py` (`ElectricActuator`) | Moved to a shared module |
| Fan curve | `pidsim/physics/fan.py` | None |
| Temperature sensor | `pidsim/scenarios/hw_converter.py` (`TempSensor`) | Moved to a shared module |

For the page:
- **Panel 1:** MAT against setpoint, with OAT and RAT for scale.
- **Panel 2:** damper command against actual position.
- **Panel 3:** OA fraction (%), and the coldest coil-face temperature against the
  freezestat.
- **Side table:** airflows, plenum static, gains, freezestat.

## 7. Build plan

1. **Physics alone**, with the mock PID. Tests for:
   - the OA-fraction curves in section 3, for both blade types;
   - gain proportional to RAT − OAT;
   - direct action holding setpoint;
   - a cold-day tuning hunting on a cold morning, and sluggish on a mild day;
   - a freezestat trip from an overshoot with stratification;
   - spring return on fan stop;
   - output windup above 55 °F OAT.
2. **Template, scenario files and demo**: a direct-acting demo PID.
3. **Page panels** and instructor controls.
4. **Bench test** with a trainee program.

## 8. Not modelled (v1)

- Humidity, enthalpy economizer changeover, condensation and frost.
- Preheat coil (question 10).
- Return or relief fan, and building pressure (that is candidate A).
- Separate OA and RA actuators, and a minimum-OA damper section.
- Wind direction effects on the louver beyond the gust noise.

## 9. Review questions

### Answered (2 Dec 2026)

1. **Dampers:** OA and EA dampers opposed blade, RA damper parallel blade. An EA damper
   relieves air only if the return plenum is above outdoor pressure, so the build adds a
   **constant-speed return fan** in place of the draft's "no return fan" (question 4)
   *(A)*.
2. **Actuator:** correct. It spring-closes the OA damper on fan stop and on a
   freezestat trip.
5. **Conditions:** correct. RAT 72 °F, MAT setpoint 55 °F, cold day at 10 °F OAT.
10. **No preheat coil in v1:** OK.

The rest were accepted as proposed: 90 s actuator, averaging element with 25 s lag, CV
10,000 cfm, 38 °F freezestat on the coil face, point names, minimum position and
enable in the trainee's program, the stratification lesson, the variants, ±0.02 in.
gusts (changed in the build, see below), and a direct-acting demo PID.

### Original questions (proposed defaults)

1. **Damper blades and authority:** parallel blades by default, opposed blades as a
   variant. Louver and intake 0.15 in. plus 0.05 in. across the open damper at
   10,000 cfm (authority about 25 %). **Default:** accept. Do your typical jobs use
   parallel or opposed blades on the OA and RA dampers?
2. **Actuator:** modulating, 90 s stroke. It spring-closes the OA damper on fan stop
   and on a freezestat trip. **Default:** accept. Is that how your units are wired, or
   does the controller close the dampers?
3. **MAT sensor:** averaging element, 25 s lag, noise growing with poor mixing. A
   single-point sensor is a variant and a fault. **Default:** accept.
4. **Airflow:** constant volume, 10,000 cfm, return plenum at −0.10 in., no return fan.
   **Default:** accept. A VAV fan would add a second disturbance (OA fraction moving
   with airflow); later, if wanted.
5. **Conditions:** RAT 72 °F. MAT setpoint 55 °F (written by the trainee's program).
   Cold-day scenario at OAT 10 °F. **Default:** accept, or give the setpoint your
   programs use (53 °F?).
6. **Freezestat:** 38 °F, manual reset, senses the coldest point of the coil face. It
   stops the fan and closes the OA damper. **Default:** accept.
7. **Point names:**
   - in the controller: `mat_1`, `oat_1`, `rat_1`, `sf_status_1`, `frz_stat_1`;
   - on the sim: `SF_SS`, `ECON_DMPR_CMD`, `LOOP_SP`.

   **Default:** accept, or give the names your program will use.
8. **Minimum OA position and economizer enable:** both belong to the trainee's program
   (it gets `oat_1` and `rat_1`). The simulator doesn't enforce them. **Default:**
   accept.
9. **Freezestat setpoint vs. lessons:** the freezestat tripping while MAT reads in the
   40s (stratification) is deliberate. **Default:** keep it.
10. **Preheat coil:** none in v1. Below about 0 °F OAT with parallel blades, a typical
    minimum position already overcools, and the loop can only sit at its minimum.
    **Default:** no preheat. Instructors keep OAT at 5 °F or above for tuning work. Add a
    preheat coil (and its own loop) later if wanted.
11. **Variants:** cold day, mild day, opposed blades, morning ramp (section 4).
    **Default:** accept.
12. **Wind gusts:** ±0.02 in. at the louver by default (a few tenths of a °F of MAT
    noise on a cold day). **Default:** accept.
13. **Demo mode:** the mock PID runs direct acting, with a tuning chosen in phase 1.
    **Default:** accept.

## As built (2 Dec 2026)

### Code

| Piece | Where |
|---|---|
| Physics | `pidsim/scenarios/economizer_mat.py` |
| Actuator, temperature sensor | moved to `pidsim/physics/actuator.py` and `pidsim/physics/temperature.py` (shared with scenario 2) |
| Points | `configs/templates/pid_sim_economizer.yaml` |
| Scenarios | `configs/scenarios/econ_cold_day.yaml`, `econ_mild_day.yaml`, `econ_parallel_blades.yaml` (all parallel, for comparison), `econ_morning_ramp.yaml` (5 → 50 °F over 2 h) |
| Tests | `tests/test_economizer.py`; switching and the direct-acting demo in `tests/test_bacnet.py` |

### Changes from the draft

- **Return fan and EA damper** (answer 1).
  - Return fan: 9,000 cfm at 1.0 in.
  - Return plenum: about +0.1 in. in economizer mode.
  - EA louver 0.08 in. and EA damper 0.05 in.
  - With the OA damper shut, the return plenum goes slightly negative and pulls a little
    air in backwards through the EA damper, as real units do.
- **Damper sizing.** In the draft's sizing the RA damper had almost no pressure drop, so
  with a return fan nearly all the air came through RA and the OA fraction stayed tiny
  until half open. As built, the RA damper carries the balancing drop, as on a balanced
  mixing box *(A)*:
  - RA damper: 0.30 in.
  - OA louver 0.15 in. plus OA damper 0.10 in.
  - Mixing plenum: about −0.3 in.
  - Supply airflow stays within 2 % of 10,000 cfm across the stroke.
- **Noise.** Wind gusts are ±0.008 in. at the louver (the draft's ±0.02 in. swung the
  real MAT ±1.5 °F). Incomplete mixing is a real temperature fluctuation (8 s eddies)
  that the element's 25 s lag smooths, not noise added after the sensor. On a cold day
  MAT wanders about ±0.3-0.5 °F.
- **Stratification factor 1.0** (the draft had 0.5), and the coil face / freezestat
  capillary has its own lag:
  - 10 s with air moving;
  - 3 min with the fan off, so a reset is refused for a while after a trip.

  Both are *(A)*, chosen so that a brief dip doesn't trip the freezestat but a wound-up
  or aggressive start on a cold day does (below).

### Measured: steady state (MAT 55 °F, RAT 72 °F)

OA fraction against damper position:

| Damper | 0 % | 10 % | 20 % | 30 % | 40 % | 50 % | 70 % | 100 % |
|---|---|---|---|---|---|---|---|---|
| Opposed OA and EA, parallel RA (default) | 4 % | 5 % | 11 % | 19 % | 30 % | 42 % | 66 % | 98 % |
| All parallel (variant) | 4 % | 17 % | 29 % | 38 % | 47 % | 55 % | 71 % | 98 % |

Damper position for 55 °F and the gain there:

| OAT | Default dampers | All parallel |
|---|---|---|
| 0 °F | 34 %, 0.77 °F per 1 % | 15 %, 0.80 °F per 1 % |
| 10 °F | 38 %, 0.70 | 19 %, 0.66 |
| 30 °F | 48 %, 0.52 | 32 %, 0.38 |
| 45 °F | 67 %, 0.31 | 60 %, 0.21 |
| 50 °F | 80 %, 0.23 | 78 %, 0.18 |

- **Default dampers:** the gain falls about 3.3× from 0 °F to 50 °F OA. The opposed OA
  blades put cold-weather control in mid-stroke (34-38 %) and keep it fairly smooth.
- **All parallel:** about 4.4× change, with cold-weather control at 15-19 % open, on the
  steep part of the curve.
- The page shows the gain as negative (°F per % of damper): the reminder that the loop
  is direct acting.

### Measured: closed loop (mock PID, direct acting, 1 s interval, fan started at t = 0)

| Tuning | 45 °F OA | 10 °F OA | 0 °F OA |
|---|---|---|---|
| Kp 2 %/°F, Ti 60 s | Slow (about 5 min), holds about ±0.7 °F | Slow, holds about ±1 °F | Slow; coil face stays above 47 °F |
| Kp 5, Ti 60 | Holds ±0.5 °F, about 1 % overshoot | 10 % overshoot, then ±1 °F | 12 % overshoot; coil face dips to 41 °F |
| Kp 20, Ti 30 | Holds ±1 °F | Hunts 52-57 °F | Coil face dips to 39 °F |
| Kp 10-20, Ti 10-30 | Kp 20 / Ti 10 swings 50-61 °F | Kp 20 / Ti 10 swings 43-64 °F | **Freezestat trips on start-up** |
| PID left running with the fan off (winds to 100 %), then fan start | — | **Trips** | **Trips** |

- Holding the damper too far open trips the freezestat while the averaging element still
  reads about 47 °F. For example, 55 % at 0 °F trips about 60 s after the start.
- **Reverse action by mistake:** the dampers shut and MAT sits at return air.
- **OAT above 55 °F:** the output winds up to 100 %.

### Demo mode

The template's demo PID: direct acting, Kp 2.5, Ti 60 s, 1 s interval, setpoint 55 °F,
enabled on fan status. Safe on a cold day, and a little slow on purpose.

