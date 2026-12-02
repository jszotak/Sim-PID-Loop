# Scenario 5: building static pressure on the relief fan (design)

2 Dec 2026 · Built (see **As built** at the end for measured numbers). Numbered review questions are in section 9.
Each has a proposed default. Numbers marked *(A)* are assumptions. Gains in section 3
are estimates from a quick steady-state calculation. Phase 1 measures them.

## 1. Summary

A building served by one air handler with an economizer. A **relief fan** on a VFD
exhausts air from the return plenum to keep the building slightly positive. The trainee's
ALC controller runs the building static pressure loop:
- building static (in. w.c., indoor minus outdoor) comes in;
- relief fan speed (0-100 %) goes out;
- the relief fan start/stop is the trainee's too.

PID-SIM-1 runs it as another scenario, selected on the page.

What makes this loop different from the other four:

- **Tiny signal, big noise.**
  - The setpoint is about 0.05 in.
  - The outdoor reference port on the roof sees wind: the reading wanders ±0.02 in. or
    more on a windy day.
  - 1 % of relief fan speed moves the building only about 0.002 in.
  - So the noise is worth about ±10 % of fan speed. A loop with any real gain, or any
    derivative, turns wind into fan speed.
  - The lesson is filtering (transmitter damping, or a filter in the program), deadband,
    low gain and integral-heavy tuning.
- **Fast process, slow actuator.**
  - The building's air volume and leaks respond in about a second; that's the lag.
  - What limits the loop is the relief fan's drive ramp, and the transmitter damping
    the trainee chooses.
- **Its disturbances come from the supply side.**
  - The economizer opening from minimum to 100 % outside air pushes up to about
    8,000 cfm of extra air into the building. The relief fan has to take it out, or the
    building goes strongly positive: doors stand open, and on a tight building it
    reaches 1 in. or more.
  - VAV airflow changes, exhaust fans starting and lobby doors opening move it too.
- **The loop runs out of authority at minimum outside air.**
  - With the economizer at minimum, the building can't even reach the setpoint with
    the relief fan off. It sits at about +0.01 in. in a leaky building.
  - A relief loop left running there winds up at minimum speed, then overshoots when
    the economizer opens. That's why real sequences enable the relief fan on economizer
    position, and the simulator gives the trainee that position.

## 2. Points

The device is the same: PID-SIM-1, device 4090001, at 5090:1. The controller program for
this scenario is its own program. Object numbers BO-1, AO-1 and AV-1 match the other
scenarios.

| Direction | Object | Name | Notes |
|---|---|---|---|
| controller → sim | sim BO-1 | `RLF_SS` | Relief fan start/stop. Relinquish default Stop. A backdraft damper closes the relief path when the fan is off |
| controller → sim | sim AO-1 | `RLF_SPD_CMD` | Relief fan speed command, 0-100 %. Relinquish default 0 % |
| controller → sim | sim AV-1 | `LOOP_SP` | Optional: building static setpoint, for the trend and scores (-1 = not used) |
| sim → controller | object named `bldg_static_1` | Building static | AI, Out_Of_Service, in. w.c., transmitter range ±0.25 in. *(A)*. Deadband 0.002 in., at most every 0.25 s, heartbeat 5 s |
| sim → controller | object named `rlf_status_1` | Relief fan status | BI, OOS |
| sim → controller | object named `econ_pos_1` | Economizer position | AI, OOS, % OA open (the simulated AHU's), for enabling the relief fan |
| sim → controller | object named `sa_cfm_1` | Supply airflow | AI, OOS, cfm (the simulated AHU's) |
| read-only | sim AI-1 `BLDG_STATIC` | | Mode B: read it with a network input instead |
| read-only | sim AV-101… | monitor points | True building static (no wind noise), OA, relief, exhaust and leakage airflows (cfm), relief fan speed, wind at the reference port, process gain now (in. per %) |

The AHU itself (supply fan, economizer) runs inside the simulator on the instructor's
settings and timeline, like the pump in scenario 4. The trainee only owns the relief
loop.

## 3. Physics

### Components

1. **Air into the building:** the outside air the AHU brings in, OA = economizer
   fraction × supply airflow.
   - Supply 10,000 cfm *(A)*, minimum OA 2,000 cfm (20 %) *(A)*.
   - The economizer position and the supply airflow follow the instructor's settings
     and the scenario timeline.
2. **Air out of the building:**
   - **Exhaust fans** (toilets and the like): 1,000 cfm *(A)*, on or off.
   - **Relief fan** on the return plenum: 8,000 cfm design at 0.5 in. *(A)*, a fan
     curve against the pressure it has to lift (return plenum to outdoors), VFD ramp
     30 s *(A)*, minimum speed 20 % *(A)*. Backdraft damper: no flow when off or when it
     can't make the pressure.
   - **Envelope leakage:** Q = C·|P|^0.65 in either direction.
     - Leaky building: about 3,100 cfm at 0.05 in. (C ≈ 21,850) *(A)*.
     - Tight building: about 1,000 cfm at 0.05 in. (C ≈ 7,300) *(A)*, as a variant.
   - **Lobby doors:** an event opens extra leakage area for about 15 s.
3. **The building as a pressure node.**
   - 300,000 ft³ *(A)*. Its air compresses slightly:
     dP/dt = (Q_in − Q_out) / (V / (1.4 × 407 in.)).
   - The time constant against the leakage is about 0.8 s (leaky) or 2.3 s (tight).
     It's a fast node; the simulator steps it at 50 ms.
4. **Building static transmitter.**
   - Range ±0.25 in. *(A)*, so the reading clips beyond that.
   - Damping 1 s by default, an instructor setting 0-10 s *(A)*.
   - The outdoor reference port sees wind: correlated noise, ±0.02 in. at 1 σ, about
     3 s gusts *(A)*. Calm and windy days are settings.
   - Wind also pushes real infiltration a little: about a third of the reading noise is
     real pressure *(A)*. Most of what the trainee sees is noise in the measurement,
     not the building.
5. **Not modelled in v1:** stack effect, wind direction, and the relief fan's effect on
   the return plenum and the AHU's mixing (section 8).

### Why the response is the way it is (estimates)

At setpoint 0.05 in., with 1 % of relief speed ≈ 80 cfm:

| Building | Economizer | OA | Relief needed | Building with the relief fan off | Gain, per 1 % of relief speed |
|---|---|---|---|---|---|
| Leaky | 20 % (minimum) | 2,000 cfm | none (−2,100) | +0.009 in.: can't reach setpoint | 0.002 in. |
| Leaky | 50 % | 5,000 | about 900 cfm | +0.07 in. | 0.002 in. |
| Leaky | 100 % | 10,000 | about 5,900 cfm | +0.26 in. (off scale) | 0.002 in. |
| Tight | 20 % | 2,000 | none | +0.05 in. | 0.006 in. |
| Tight | 50 % | 5,000 | about 3,000 cfm | +0.40 in. | 0.006 in. |
| Tight | 100 % | 10,000 | about 8,000 cfm | +1.4 in. | 0.006 in. |

- **The leakage curve makes the gain non-linear.** It's lowest near 0 in. and grows
  as the building goes positive. Around the setpoint it is roughly steady.
- **Noise against gain.** At ±0.02 in. of wind noise and 0.002 in. per 1 %, a Kp of
  even 100 %/in. moves the fan ±2 % on noise alone. The tight building is 3× more
  sensitive.
- **The relief fan is needed above about 40 % economizer** (leaky building). Below it,
  a loop left enabled sits at minimum speed, wound up.

Time scales:
- **About 1 s:** the building.
- **1-10 s:** transmitter damping, chosen.
- **Seconds:** wind gusts.
- **30 s:** relief fan ramp, 0-100 %.
- **About 90 s:** the economizer opening fully (the big disturbance).

## 4. Scenario files and variants

One physics module, `pidsim/scenarios/building_static.py`, and the template
`configs/templates/pid_sim_building_static.yaml`. Scenario YAMLs, all on the same points:

| File | What it sets up |
|---|---|
| `bldg_economizer_opens.yaml` | Leaky building, windy (±0.02 in.). At 3 min the economizer opens from 20 % to 100 % over 90 s; at 10 min it goes back. Relief fan off at reset |
| `bldg_calm_day.yaml` | Same, calm (±0.005 in.): the tuning that was fine on a calm day, then try it on the windy one |
| `bldg_tight_building.yaml` | Tight building: 3× the gain, the same noise |
| `bldg_disturbances.yaml` | Economizer at 70 %, with a timeline of lobby doors, exhaust fans on and off, and a VAV airflow drop |

## 5. Instructor settings, disturbances and faults

**Settings:**
- Economizer position
- Supply airflow
- Exhaust fans on/off
- Envelope leakage (leaky / tight, or C)
- Wind level
- Transmitter damping
- Relief fan ramp and minimum speed

**Disturbances:**
- Economizer open / close (ramped)
- VAV airflow step
- Exhaust fans start / stop
- Lobby doors open (15 s)
- Wind gust burst

**Faults:**
- Outdoor reference tube blown off or blocked (the reading goes to room-to-ambient
  noise only, or sticks)
- Transmitter failed (reads 0 or full scale)
- Relief fan backdraft damper stuck shut (fan runs, nothing moves)
- Relief fan VFD faulted (stops, status drops)
- Exhaust fans failed off

## 6. What comes from the existing code

| Reused | From | Changes |
|---|---|---|
| Scenario base, page description, trend, scores, switching on Reset, demo controller | `pidsim/scenarios/base.py`, `trend.py`, `runner.py`, `mockalc.py` | None |
| Drive ramp and minimum speed | `pidsim/physics/drive.py` | None |
| Pressure transmitter (lag, correlated noise, range clamp) | `pidsim/physics/sensor.py` | Two-sided range (±0.25 in.) and a wind noise source |
| Duct-volume pressure node idea | scenario 1 (`ahu_startup_static.py`) | The building as one volume |
| Mock PID | `pidsim/mockpid.py` | The demo runs it direct acting, with transmitter damping |

For the page:
- **Panel 1:** building static (as read and true) against setpoint.
- **Panel 2:** relief command against relief speed, with the economizer position.
- **Panel 3:** airflows in and out (OA against relief + exhaust + leakage).
- **Side table:** airflows, wind, gains, relief fan state.

## 7. Build plan

1. **Physics alone**, with the mock PID. Tests for:
   - the pressure balance in section 3;
   - the gain and its noise sensitivity;
   - a calm-day tuning that chatters the fan on a windy day;
   - a damped, low-gain tuning that holds;
   - windup at minimum OA, and the overshoot when the economizer opens;
   - a tight building's 3× gain;
   - each fault.
2. **Template, scenario files and demo.**
3. **Page panels** and instructor controls.
4. **Bench test** with a trainee program.

## 8. Not modelled (v1)

- Stack effect (outdoor temperature), and wind direction on different faces.
- The relief fan's effect on the return plenum and the AHU's mixing box. Supply and OA
  airflow are set by the simulated AHU, not affected by the relief fan *(A)*.
- Several zones or floors; elevator shafts.
- A return fan with a relief damper (question 1).

## 9. Review questions

### Answered (2 Dec 2026)

1. **Arrangement:** relief fan on a VFD.
5. **Economizer:** run by the simulator. The trainee gets its position (`econ_pos_1`) and
   the supply airflow.
6. **Wind:** ±0.02 in. at the reference port is about right.

The rest were accepted as proposed.

### Original questions (proposed defaults)

1. **Arrangement:** a relief fan on a VFD, controlled on building static (default). The
   alternative is a return fan with a modulating relief damper on building static (and
   the return fan on flow tracking or return plenum pressure). **Default:** relief fan.
   Which do your jobs and trainees use most?
2. **Setpoint and transmitter:** 0.05 in., transmitter ±0.25 in., 1 s damping by
   default. **Default:** accept.
3. **Building and AHU:**
   - 10,000 cfm supply, 2,000 cfm minimum OA, 1,000 cfm of exhaust fans;
   - 300,000 ft³;
   - leaky envelope (about 3,100 cfm at 0.05 in.), with a tight-building variant.

   **Default:** accept.
4. **Relief fan:** 8,000 cfm at 0.5 in., 30 s ramp, 20 % minimum speed, start/stop from
   the controller, backdraft damper. **Default:** accept.
5. **Economizer and supply airflow:** run by the simulator, from the instructor and the
   timeline. Its position goes to the controller (`econ_pos_1`) so the trainee can
   enable the relief fan on it. **Default:** accept. Or should the trainee's program run
   the economizer too (scenario 3's points as well)?
6. **Wind:** ±0.02 in. (1 σ) at the reference port on the default (windy) scenarios,
   ±0.005 in. on the calm one, with a third of it real infiltration. **Default:** accept.
   Is ±0.02 in. about what you see on a building static trend on a windy day?
7. **Lobby doors:** a 15 s event adding leakage. **Default:** accept.
8. **Point names:**
   - in the controller: `bldg_static_1`, `rlf_status_1`, `econ_pos_1`, `sa_cfm_1`;
   - on the sim: `RLF_SS`, `RLF_SPD_CMD`, `LOOP_SP`.

   **Default:** accept, or give the names your program will use.
9. **Variants:** economizer opening, calm day, tight building, disturbances
   (section 4). **Default:** accept.
10. **Demo mode:** a direct-acting mock PID with a low gain and a long integral, enabled
    above 40 % economizer, to show a working answer. **Default:** accept, tuning chosen
    in phase 1.

## As built (2 Dec 2026)

### Code

| Piece | Where |
|---|---|
| Physics | `pidsim/scenarios/building_static.py` (implicit building pressure node, relief fan curve with backdraft damper, envelope leakage, wind at the roof port and the envelope) |
| Points | `configs/templates/pid_sim_building_static.yaml` |
| Scenarios | `bldg_economizer_opens.yaml`, `bldg_calm_day.yaml`, `bldg_tight_building.yaml`, `bldg_disturbances.yaml` |
| Tests | `tests/test_building_static.py`; switching and the demo in `tests/test_bacnet.py` |

### Changes from the draft

- **The relief fan moves nothing below about 25 % speed.** It has to lift the return
  plenum (0.1 in. below the building) to outdoors through its louver, and its backdraft
  damper stays shut until it can. So the 20 % minimum speed is "running, no air", as on
  real relief fans.
- **The tight building's gain is about 2×, not 3×.** The fan curve flattens the
  difference. Measured: 0.002 in. per 1 % (leaky) and 0.0036-0.0046 in. (tight).

### Measured: steady state (setpoint 0.05 in.)

| Building | Economizer | With the relief fan off | Relief speed for 0.05 in. | Gain per 1 % |
|---|---|---|---|---|
| Leaky | 20 % | +0.009 in. | none needed | — |
| Leaky | 50 % | +0.073 in. | 27 % (883 cfm) | 0.0024 in. |
| Leaky | 100 % | +0.255 in. | 73 % (5,880 cfm) | 0.0019 in. |
| Tight | 50 % | +0.40 in. | 43 % | 0.0036 in. |
| Tight | 100 % | +1.38 in. | 96 % | 0.0046 in. |

### Measured: closed loop (mock PID, direct acting, 1 s interval)

Leaky building on a windy day (±0.02 in.). The economizer opens 20 → 100 % at 3 min.
Results are from the last 3 minutes of 12.

| Tuning | Transmitter damping | Peak true static | True static: mean, spread (1 σ) | Fan command travel |
|---|---|---|---|---|
| Kp 1,000 %/in., Ti 10 s | 1 s | 0.11 in. | 0.047, 0.015 in. | 430 % per minute (chatter) |
| Kp 200, Ti 30 s | 1 s | 0.135 | 0.050, 0.010 | 73 % per minute |
| Kp 200, Ti 30 s | 5 s | 0.136 | 0.050, 0.008 | 24 % per minute |
| Kp 50, Ti 60 s | 1 s | 0.16 | 0.124 (still catching up) | 19 % per minute |
| Kp 1,000, Ti 10 s, **calm day** | 1 s | 0.07 | 0.049, 0.005 | 143 % per minute |

- **Fan chatter makes the real pressure worse.** The aggressive tuning's true building
  pressure wanders 0.015 in., against 0.010 for the moderate one. The fan pushes the
  wind into the building.
- **5 s of transmitter damping** cuts fan travel 3× and costs almost nothing in peak
  pressure.
- **Windup at minimum OA** (PID left enabled, no anti-windup): about 0.02 in. more peak
  when the economizer opens.

### Demo mode

The template's demo PID: direct acting, Kp 200 %/in., Ti 30 s, 1 s interval, setpoint
0.05 in. It keeps the relief fan running; at minimum speed the fan moves no air.

