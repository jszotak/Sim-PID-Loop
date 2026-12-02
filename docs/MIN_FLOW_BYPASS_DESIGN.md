# Scenario 4: chiller minimum flow bypass valve (design)

2 Dec 2026 · Built (see **As built** at the end for measured numbers). Numbered review questions are in section 9.
Each has a proposed default. Numbers marked *(A)* are assumptions. Gains in section 3
are estimates from a quick steady-state hydraulic calculation. Phase 1 measures them.

## 1. Summary

A variable primary flow chilled water plant:
- one chiller, with one pump on a VFD;
- a building of coils with 2-way valves;
- a **minimum flow bypass valve** between the supply and return headers at the plant.

Two loops share the water:

- **The pump loop, run by the simulator.** The pump's own PI holds the remote DP at its
  setpoint (12 psi *(A)*). The instructor sets how fast it is. The trainee doesn't touch
  it.
- **The bypass loop, run by the trainee's ALC controller.**
  - The chiller evaporator flow (gpm) comes in.
  - The bypass valve command (0-100 %) goes out.
  - The job: keep the chiller at or above its minimum flow when the building's coil
    valves close.

The trainee's program can't escape the interaction between them:

- Opening the bypass lowers the system's resistance. The DP drops, the pump loop speeds
  the pump up, and the chiller flow rises further.
- Closing the bypass does the reverse: the DP rises, the pump slows, and the chiller
  flow falls further.
- A bypass loop tuned the same in both directions, at a speed close to the pump
  loop's, **yo-yos**: the valve, the DP and the pump speed chase each other.

What the trainee should learn:

- **Open fast, close slow.**
  - Opening must be fast. If the flow stays below the chiller's trip point for a few
    seconds, the chiller trips on low flow and waits out its anti-recycle timer *(A)*.
  - Closing must be slow, so the pump loop can settle before the next move.
  - In the ALC program that means an asymmetric rate limit on the output, or different
    gains for opening and closing. The simulator doesn't care how it is done.
- **Separate the loop speeds.** Two interacting loops are stable when one is clearly
  slower than the other. The instructor can make the pump loop fast or slow and see
  which tuning survives.
- **Real consequences.**
  - A chiller trip on low flow is the cost of a sluggish valve.
  - DP swings make the building's coil valves hunt. Their flow follows the DP until
    their own temperature loops catch up.

## 2. Points

The device is the same: PID-SIM-1, device 4090001, at 5090:1. The controller program for
this scenario is its own program. Object numbers BO-1, AO-1 and AV-1 match the other
scenarios.

| Direction | Object | Name | Notes |
|---|---|---|---|
| controller → sim | sim BO-1 | `PLANT_EN` | Plant enable: the pump starts, and the chiller starts once flow is proven (start delay *(A)*). Relinquish default Off |
| controller → sim | sim AO-1 | `BYP_VLV_CMD` | Bypass valve command, 0-100 % open. Relinquish default 0 % |
| controller → sim | sim AV-1 | `LOOP_SP` | Optional: the minimum flow setpoint, for the trend and scores (-1 = not used) |
| sim → controller | object named `chw_flow_1` | Chiller evaporator flow | AI, Out_Of_Service, gpm (flow meter, 2 s damping *(A)*). Deadband 2 gpm *(A)*, at most every 0.25 s, heartbeat 5 s |
| sim → controller | object named `chw_dp_1` | Remote DP | AI, OOS, psi. What the pump is controlling to; for the trainee to watch |
| sim → controller | object named `chwp_spd_1` | Pump speed | AI, OOS, % (VFD feedback) |
| sim → controller | object named `chwp_status_1` | Pump status | BI, OOS |
| sim → controller | object named `chlr_status_1` | Chiller running | BI, OOS |
| sim → controller | object named `chlr_lowflow_1` | Chiller low flow alarm | BI, OOS, closed (active) = normal; open = tripped on low flow |
| read-only | sim AI-1 `CHW_FLOW` | | Mode B: read the flow with a network input instead |
| read-only | sim AV-101… | monitor points | Bypass flow, building flow, header DP, pump PI output, bypass valve position, coil flow demand, chiller anti-recycle time left, process gain now (gpm/%) |

## 3. Physics

### Components (water is incompressible: the hydraulics solve instantly each 50 ms step)

1. **Pump on a VFD.**
   - Pump curve P = P0·s² − a·Q². At full speed: 1,200 gpm at 32 psi, 42 psi shutoff
     *(A)*.
   - VFD accel and decel: 30 s for 0-100 % *(A)*. Minimum speed 25 % *(A)*.
2. **Pump DP loop (simulated, not the trainee's).**
   - PI on the remote DP: setpoint 12 psi, executes every 1 s *(A)*.
   - Kp and Ti are instructor settings, with presets "slow", "medium" and "fast".
3. **Chiller evaporator and plant piping.** In series with the pump: 12 psi at
   1,200 gpm *(A)*.
4. **Headers and the bypass.**
   - At the plant, the supply and return headers are joined by the bypass line.
   - The valve is linear *(A)*. It is sized to pass the chiller's minimum flow (about
     500 gpm) at about 13 psi of header DP, so Cv is about 140 *(A)*.
   - Actuator: 30 s stroke *(A)*.
5. **Building.**
   - Distribution piping: 8 psi at 1,200 gpm *(A)*, out to the remote DP sensor.
   - Coils with 2-way valves, lumped into one conductance. Its target is set by the
     building load %: at 12 psi remote DP, coil flow = load × 1,200 gpm.
   - The coil valves' own temperature loops move that conductance slowly (time
     constant about 2 min *(A)*). So when the DP jumps, coil flow jumps with it, then
     drifts back as those loops close their valves.
6. **Chiller.**
   - Starts about 30 s after the pump proves flow *(A)*.
   - Minimum flow: 480 gpm (40 %) *(A)*. The trainee's setpoint would sit a little
     above it, e.g. 500 gpm.
   - **Low flow trip:** below 400 gpm for 10 s *(A)*. The chiller stops, the alarm
     opens, and the anti-recycle timer starts: 10 min before it may restart *(A)*. It
     restarts automatically once the timer is done and flow is proven.
   - The instructor can clear the timer.
7. **Sensors.** Flow meter with 2 s damping and a little noise. DP transmitter with
   1 s damping.

### Why the response is the way it is (estimates)

Bypass position for 480 gpm through the chiller, with the pump holding 12 psi:

| Building load | Building flow | Bypass | Pump speed | Header DP |
|---|---|---|---|---|
| 25 % | 300 gpm | about 37 % open, 180 gpm | about 62 % | 12.5 psi |
| 40 % | 480 gpm | closed | about 63 % | 13.3 psi |
| 60 % | 720 gpm | closed | about 74 % | 14.9 psi |

Gain of chiller flow per 1 % of bypass at 25 % load:
- **Right away** (pump speed hasn't changed): about 3.8 gpm per 1 %. The DP drops about
  0.05 psi per 1 %.
- **Once the pump loop has put the DP back:** about 4.9 gpm per 1 %. The pump adds about
  30 % on top, after the pump loop's own delay. That delayed extra, in the same
  direction, is the mechanism behind the yo-yo.

Below about 40 % load the bypass has work to do. Above it, the valve should stay
shut, and a bypass that is open when it doesn't need to be just costs pump energy.

Time scales:
- **Instant:** hydraulics.
- **About 1-2 s:** flow meter and DP transmitter damping.
- **Seconds:** the bypass valve (30 s stroke), and 10 s to a chiller trip.
- **Tens of seconds:** the pump loop and VFD ramp.
- **Minutes:** the coil valves settling, and the 10-minute anti-recycle timer.

## 4. Scenario files and variants

One physics module, `pidsim/scenarios/min_flow_bypass.py`, and the template
`configs/templates/pid_sim_bypass.yaml`. Scenario YAMLs, all on the same points:

| File | What it sets up |
|---|---|
| `bypass_load_drop.yaml` | Plant running at 60 % load with the bypass shut; at 3 min the load falls to 25 % over 30 s (AHUs unoccupied). Pump loop "medium" |
| `bypass_fast_pump.yaml` | Same, with a fast pump loop: a bypass tuning that worked on "medium" now yo-yos |
| `bypass_slow_pump.yaml` | Same, with a slow pump loop: the bypass has to carry the flow until the pump catches up |
| `bypass_start_up.yaml` | Plant off at 20 % load. The trainee's enable starts the pump, then the chiller; the bypass must already be open enough |

## 5. Instructor settings, disturbances and faults

**Settings:**
- Building load %
- Pump DP setpoint
- Pump loop preset and its Kp, Ti and interval
- VFD ramp
- Bypass stroke time
- Chiller minimum flow
- Trip flow and trip delay
- Anti-recycle time
- Flow meter damping and noise

**Disturbances:**
- Load step or ramp
- AHU shutdown: a block of coil valves slams shut (−20 % load in 5 s)
- DP setpoint change (a reset)
- Clear the anti-recycle timer

**Faults:**
- Bypass valve stuck
- Flow meter failed (reads 0) or drifting (+10 %)
- DP transmitter failed (the pump loop sees 0, so the pump runs to full speed)
- VFD in hand at a fixed speed (pump loop out of action)
- A coil valve stuck open (the building can't drop below about 15 % flow)

## 6. What comes from the existing code

| Reused | From | Changes |
|---|---|---|
| Scenario base, page description, trend, scores, switching on Reset, demo controller | `pidsim/scenarios/base.py`, `trend.py`, `runner.py`, `mockalc.py` | The demo PID gets an asymmetric output rate limit (fast open, slow close) for a working example |
| Actuator, sensors | `pidsim/physics/actuator.py`, `temperature.py` (lag + noise) | A generic lagged sensor for flow and DP |
| Mock PID | `pidsim/mockpid.py` | Used for the pump loop inside the scenario too. Adds an optional output rate limit, up and down separately |
| Pump curve and VFD | new, small (building_simulator has `Pump` in `hydronic.py` to compare against) | |

For the page:
- **Panel 1:** chiller flow against the minimum flow setpoint, with the trip flow
  dashed.
- **Panel 2:** bypass command against valve position.
- **Panel 3:** remote DP against its setpoint, with pump speed.
- **Side table:** flows (chiller, bypass, building), header DP, pump PI, chiller state
  and anti-recycle timer.

## 7. Build plan

1. **Physics alone**, with the mock PID as the trainee's bypass loop. Tests for:
   - the hydraulics in section 3;
   - the pump loop holding DP;
   - DP dropping when the bypass opens and rising when it closes, with the pump
     answering;
   - a symmetric bypass tuning yo-yoing against a fast pump loop;
   - an asymmetric (fast open, slow close) tuning settling;
   - a sluggish bypass tripping the chiller on a load drop;
   - anti-recycle and restart.
2. **Template, scenario files and demo.**
3. **Page panels** and instructor controls.
4. **Bench test** with a trainee program.

## 8. Not modelled (v1)

- More than one chiller or pump: staging, lead/lag, and flow sharing between chillers.
- Chilled water temperatures and the chiller's capacity (this scenario is hydraulics
  only).
- Primary-secondary plants and decouplers.
- Check valves, and the pump's minimum flow and heat.
- The chiller's own leaving-water control.

## 9. Review questions

### Answered (2 Dec 2026)

1. **PV:** flow meter (gpm).
2. **Chiller:** 1,200 gpm design. Trips at **270 gpm**. Trainee setpoint **315 gpm**,
   adjustable, to see how close to the trip a trainee can control. The trainee's program
   owns the setpoint (`LOOP_SP` shows it on the page). The page's reference is an
   instructor setting until `LOOP_SP` is written.
3. **Trip and restart:** automatic restart, but after **1 minute** (for training)
   instead of 10.
4. **Pump loop:** out of the trainee's reach.
5. **Bypass stroke:** 30 s is good.

Questions 6-10 were not answered; the build used the proposed defaults.

### Original questions (proposed defaults)

1. **The trainee's PV:** evaporator flow from a flow meter (gpm), or evaporator ΔP
   (psi, flow ∝ √ΔP)? **Default:** flow meter. Evaporator ΔP as a later variant.
2. **Chiller size and minimum flow:**
   - design 1,200 gpm;
   - minimum flow 480 gpm (40 %);
   - trainee setpoint about 500 gpm.

   **Default:** accept, or give the chiller you have in mind.
3. **Low flow trip and restart:** below 400 gpm for 10 s trips the chiller. It restarts
   automatically after a 10-minute anti-recycle once flow is proven. **Default:**
   accept. Should it instead latch until a manual reset (some chiller controls do)?
4. **Pump loop:** the simulator runs it, PI on the remote DP at 12 psi, 1 s interval,
   presets slow / medium / fast. VFD ramp 30 s, minimum speed 25 %. **Default:**
   accept. Should the trainee be able to see and change the pump loop, or is it
   deliberately out of reach?
5. **Bypass valve:** linear, Cv about 140 (500 gpm at about 13 psi), 30 s stroke.
   **Default:** accept. Is 30 s realistic for the bypass valves you see, or are they
   usually 60-90 s (which makes "open fast" harder)?
6. **Building:** one lumped coil conductance following the load %, with the coil
   valves' temperature loops at about 2 minutes. **Default:** accept.
7. **Plant enable:** `PLANT_EN` from the controller starts the pump, and the chiller
   about 30 s after flow is proven. **Default:** accept. That gives a start-up
   exercise, and a windup lesson if the bypass loop runs with the plant off.
8. **Point names:**
   - in the controller: `chw_flow_1`, `chw_dp_1`, `chwp_spd_1`, `chwp_status_1`,
     `chlr_status_1`, `chlr_lowflow_1`;
   - on the sim: `PLANT_EN`, `BYP_VLV_CMD`, `LOOP_SP`.

   **Default:** accept, or give the names your program will use.
9. **Variants:** load drop, fast pump loop, slow pump loop, start-up (section 4).
   **Default:** accept.
10. **Demo mode:** the mock PID on flow, with an asymmetric output rate limit (opens at
    up to 5 %/s, closes at 0.2 %/s) so the demo shows a working answer. **Default:**
    accept.

## As built (2 Dec 2026)

### Code

| Piece | Where |
|---|---|
| Physics | `pidsim/scenarios/min_flow_bypass.py` (hydraulics, pump PI with presets, coil valves, chiller states) |
| Output rate limit | `pidsim/mockpid.py` (`rate_up`, `rate_down`). A ramp after the PID; the PID's integral works on its own unramped output, as it would in the program |
| Points | `configs/templates/pid_sim_bypass.yaml` |
| Scenarios | `bypass_load_drop.yaml`, `bypass_fast_pump.yaml`, `bypass_slow_pump.yaml`, `bypass_right_sized.yaml`, `bypass_start_up.yaml` |
| Tests | `tests/test_bypass.py`; switching and the demo in `tests/test_bacnet.py` |

The page's process settings now show choice settings (pump loop speed, DP sensor
location) as drop-downs.

### What changed from the draft, and why

- **Trip 270 gpm, setpoint 315 gpm** (answers). The bypass only has work below about 26 %
  building load, so the load drop goes from 60 % to 10 % (120 gpm through the coils).
- **The bypass valve is line size by default** (Cv 1,000, about 7× what minimum flow
  needs) *(A)*. Two reasons:
  - With the draft's right-sized valve (Cv 140) the yo-yo barely shows: opening it 1 %
    moves the DP only about 0.04 psi. The pump made no measurable difference to an
    aggressive bypass loop (272-362 gpm with the pump loop, 273-353 with the VFD in
    hand).
  - With a line-size valve, a few % of stroke dumps a lot of water. The DP and the pump
    answer strongly, and the valve lives in the bottom 10 % of its stroke, as real
    oversized bypasses do.

  The right-sized valve stays as a variant for comparison.
- **"Fast" pump preset** is Kp 6 %/psi, Ti 6 s. Kp 10 / Ti 6 hunted on its own, which
  isn't the trainee's problem to solve.
- **New setting: DP sensor location** (remote or at the plant header). Measured: little
  difference at these conditions.

### Measured (10 % load, setpoint 315 gpm, last 4 minutes of 15)

| Bypass tuning (Kp %/gpm, Ti) | Pump loop | Chiller flow | Remote DP | Pump speed | Bypass |
|---|---|---|---|---|---|
| 0.05, 30 s | medium | 310-318 gpm | ±0.1 psi | steady 57 % | 6 % |
| 0.1, 20 s | medium | 299-333 | ±0.1 | 56-57 % | 5-6 % |
| 0.2, 10 s | medium | **171-487** | 11.2-12.7 | 55-60 % | 1-11 % |
| 0.2, 10 s | fast | **180-466** | **10.1-13.8** | **52-62 %** | 1-11 % |
| 0.2, 10 s + fast open / slow close (5 %/s up, 0.05 %/s down) | fast | 295-387 | 11.7-12.2 | 56-59 % | 5-8 % |
| Same, right-sized valve (Cv 140), Kp 2, Ti 2 | fast | 272-364 | 11.7-12.2 | 56-59 % | 32-50 % |

- **Gain of chiller flow per 1 % of bypass** (line-size valve, 10 % load): about 31 gpm
  right away, and about 35 gpm once the pump has restored DP. The right-sized valve gives
  about 4.3 and 4.9.
- **AHU shutdown from 30 % load** (coil valves slam, −20 % in about 5 s):
  - a sluggish bypass (Kp 0.02, Ti 60) lets the flow sit below 270 gpm for 10 s, and the
    chiller trips and restarts itself a minute later;
  - Kp 0.05, Ti 30, opening fast, rides through it (lowest flow about 220 gpm, back
    above the trip point within 10 s).
- **Start-up at 10 % load with fast open / slow close:**
  - the bypass opens to about 25 % before the chiller starts;
  - flow peaks about 860 gpm;
  - closing at 0.05 %/s takes about 7 minutes to settle at setpoint;
  - safe, at the cost of extra pump flow for a while.

### Demo mode

The template's demo PID: Kp 0.1 %/gpm, Ti 20 s, 1 s interval, ramp after the PID at
5 %/s opening and 0.05 %/s closing, setpoint 315 gpm, enabled on pump status. It holds
about 312 gpm against the fast pump loop.

