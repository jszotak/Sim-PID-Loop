# Scenario 2: HW converter with an oversized steam valve (design)

2 Dec 2026 · Built (see **As built** at the end for measured numbers). Answers so far (setpoint 140 °F, valve dead band,
75 s actuator, 200 °F high limit, one application) are in section 9, with the questions
still open. Numbers
marked *(A)* are assumptions. Gains in section 3 are estimates from a steady-state
energy balance. Phase 1 measures them, as it did for scenario 1.

## 1. Summary

A steam-to-hot-water converter (shell and tube) heats a building's hot water loop. The
HWS setpoint is **140 °F**. The steam valve is badly oversized:

- **0 to 18 % command:** the stem moves but the plug passes no steam, so HWS doesn't
  change.
- **About 28 % command:** if the output stays there, HWS climbs to 215 °F. That was the
  extreme overshoot seen on the job.

So the whole useful range of the valve sits in about 10 % of the controller's output.

The trainee's ALC controller runs the HWS loop. HWS (°F) goes into the controller and the
steam valve command (0-100 %) goes out. PID-SIM-1 runs this as one of its scenarios,
selected on the page (section 4).

What the trainee should experience:

- **Very high gain in the live band.** Right away, about 4 °F per 1 % of output, about
  15× a right-sized valve. Once the return water comes back around (10-20 min), 14 to
  50 °F per 1 %, depending on load (measured; see As built).
- **Windup through the dead band.** When HWS overshoots, the output falls below 18 % and
  nothing happens. The integral then has to climb back through 18 % of "nothing" before
  steam flows again. By then the output is past the point it needed, so HWS overshoots
  again. A loop with an integral term settles into a limit cycle between cold and hot,
  with the valve slamming between shut and too far open.
- **Tuning alone can't fix it.** Low gain makes the loop slow but doesn't stop the cycle.
  What works is keeping the output out of the dead band (output low limit or bias) and,
  in the field, resizing the valve. The right-sized variant (section 4) shows the
  difference with the same controller program.
- **Real consequences.** Overshoot trips the 200 °F high limit aquastat (manual reset).
  Running steam with the pump off (no flow proof) heats the converter toward steam
  temperature. The 215 °F overshoot from the job is reachable only with the "high limit
  failed" fault on.

## 2. Points

The device is the same as scenario 1: PID-SIM-1, device 4090001, at 5090:1 behind router
4090000. The controller program for this scenario is its own program, loaded for the
exercise.

| Direction | Object | Name | Notes |
|---|---|---|---|
| controller → sim | sim BO-1 | `HWP_SS` | HW pump start/stop. Relinquish default Stop |
| controller → sim | sim AO-1 | `STM_VLV_CMD` | Steam valve command, 0-100 %. Relinquish default 0 % |
| controller → sim | sim AV-1 | `LOOP_SP` | Optional: HWS setpoint, for the trend and scores (-1 = not used) |
| sim → controller | object named `hws_1` | HW supply temperature | AI, Out_Of_Service. Deadband 0.1 °F *(A)*, at most every 0.25 s, heartbeat 5 s |
| sim → controller | object named `hwr_1` | HW return temperature | AI, OOS. Optional, for display |
| sim → controller | object named `hwp_status_1` | HW pump status | BI, OOS. Current-switch style |
| sim → controller | object named `hws_hi_lim_1` | High limit aquastat | BI, OOS, closed (active) = normal |
| read-only | sim AI-1 `HWS` | | Mode B: read HWS with a network input instead |
| read-only | sim AV-101… | monitor points | Valve stem position, steam flow (lb/h), heat to water (MBH), building load (MBH), shell pressure (psig or in. Hg vacuum), HW flow (gpm), process gain now (°F/%) |

The sim's object numbers (BO-1, AO-1, AV-1) are the same as in scenario 1; only their
names change. A network point in the controller that addresses AO-1 by object number
keeps working across scenarios.

## 3. Physics

### Components, in the order the energy flows

1. **Steam supply.** 15 psig saturated *(A)*. An instructor setting, with a pressure-dip
   disturbance.
2. **Steam valve.**
   - Command → electric actuator, **75 s stroke** → stem. Optional hysteresis or
     stiction.
   - Stem → flow:
     - the plug passes no steam below 18 % lift: the stem position point shows the valve
       opening while nothing happens;
     - above 18 %, flow rises with lift (linear in the live band *(A)*);
     - capacity scales with the steam pressure drop, using the standard saturated-steam
       valve equation, with choked flow at a large drop.
   - The valve's Cv is not entered directly. It is **calibrated** so that, at 50 %
     building load, a steady 28 % command gives 215 °F HWS (question 1). The instructor
     can change both numbers (dead band %, command that gives 215 °F) to match a job.
3. **Converter shell.**
   - Steam condenses at the saturation temperature of the shell pressure.
   - Each step solves for the shell pressure where the steam flow through the valve
     equals the steam condensed on the tubes.
   - Heat to the water: Q = ε · ṁcp · (T_sat − HWR), with ε = 1 − e^(−NTU).
   - UA 80,000 Btu/h·°F *(A)* (as built; the draft said about 60,000, which can't
     reach 215 °F at half load). That is a converter
     rated for higher-temperature water, applied on a 140 °F system. It has room to
     drive HWS past 215 °F at 50 % load.
   - At a 140 °F setpoint the shell runs below atmospheric pressure (in vacuum) most of
     the time. v1 assumes condensate still drains, e.g. through a vacuum breaker or
     pumped condensate *(A)*. Stall is in section 8.
4. **Converter water and metal.** A lumped mass, about 50 gal of water plus the tube
   bundle *(A)*. Time constant about 15-20 s at 200 gpm.
5. **HWS sensor.** In a thermowell a few feet downstream. Well lag about 10 s *(A)*, a
   few seconds of transport, and small noise (±0.1 °F *(A)*).
6. **Loop and building.**
   - Supply pipe → building → return pipe, about 1,500 gal in total *(A)*. At 200 gpm the
     water comes back about 7.5 min later.
   - The building takes heat in proportion to load % × (average water temperature −
     70 °F). It is self-regulating: hotter water gives off more heat.
   - The load is calibrated to 2,000 MBH at 100 % load with 140 / 120 °F water *(A)*.
7. **HW pump.** Constant speed, 200 gpm *(A)*. Starts and stops on `HWP_SS`, with a short
   flow ramp. Status comes from a current switch.
8. **High limit aquastat.** At the converter outlet, **200 °F**, manual reset. It closes
   the steam valve regardless of the command, like a real high limit wired in series with
   the actuator.

### Why the response is the way it is (estimates)

These come from the steady-state energy balance, at a 140 °F setpoint. They assume valve
flow is proportional to lift in the live band and ignore shell-pressure effects. Phase 1
measures the real numbers.

| Building load | Command for 140 °F | Gain at 140 °F, oversized valve | Gain, right-sized valve (design at about 75 % open) |
|---|---|---|---|
| 25 % | about 20.5 % | about 28 °F per 1 % | about 3.3 °F per 1 % |
| 50 % (calibration) | about 23 % | about 14.5 °F per 1 % | about 1.7 °F per 1 % |
| 100 % | about 27 % | about 7.8 °F per 1 % | about 0.9 °F per 1 % |

- At every load, the command that holds 140 °F sits only 2.5 to 9 % above the dead band.
  An output that drops 5 % below the operating point at light load shuts the steam off
  completely.
- The live band (10 % of command) passes about 2,230 MBH, about 220 MBH per 1 %. At full
  open, the valve could pass several times the converter's rating. Above about 30 % the
  converter's heat transfer limits the heat, and HWS heads for the high limit.
- Below 18 %, the gain is zero. The loop cools at a rate set by the building load.

Time scales the trainee sees:

- **Seconds:** crossing the 18 % dead band takes about 13.5 s of stroke, and the live band
  about 7.5 s, with the 75 s actuator.
- **Tens of seconds:** converter and thermowell.
- **Minutes:** the return water "echo" about 7.5 min later. A change in supply temperature
  comes back as a change in return temperature, which disturbs the loop a second time.

## 4. One application, selectable scenarios

**Decision (2 Dec 2026):** PID-SIM-1 stays **one application** with scenarios selectable
on the fly from the page. A bench still runs one scenario at a time. The reasons:

- About 80 % of the program is shared by every scenario: the BACnet router and device,
  the controller writes by name, the demo controller, the trend, tuning scores, saved
  runs, CSV export and the page shell. The scenario plug-in design (one physics module
  plus a YAML file) already exists for exactly this.
- A second application would be a second copy of that 80 %. Every fix (BACnet, page,
  scores) would have to be made twice. The project already carries one copy, taken from
  building_simulator.
- One program and one command line on every bench PC. The instructor switches exercises
  from the page, with no restart and no re-addressing in WebCTRL.

What it costs, all in build step 1:

- The page and trend are written for duct static today. Each scenario will declare:
  - its trend panels;
  - its summary tiles;
  - its side table.

  A separate application would need its own new page anyway.
- When the selected scenario uses a different points template, PID-SIM-1 rebuilds its
  object list on Reset. The device instance and address stay the same, and the
  controller links find the new names.

Scenario files: one physics module, `pidsim/scenarios/hw_converter.py`, plus scenario
YAMLs, each naming its points template:

| File | What it sets up |
|---|---|
| `hw_converter_oversized.yaml` | The case above: 18 % dead band, 215 °F at 28 %, 50 % load, pump off at reset |
| `hw_converter_right_sized.yaml` | Same converter, valve with no dead band, sized so design is about 75 % open. Same points, so the same program runs it: before and after |
| later, if wanted | low load (25 %), sticky valve |

## 5. Instructor settings, disturbances and faults

**Settings:**
- Building load %
- Steam supply pressure
- Dead band %
- Command that gives 215 °F
- Actuator stroke time (75 s)
- Valve hysteresis %
- Thermowell lag
- Sensor noise
- High limit setpoint (200 °F)
- Loop volume

**Disturbances:**
- Load step (e.g. 30 → 80 %, morning warm-up)
- Steam pressure dip (15 → 8 psig for 2 min: the valve's capacity drops, then comes back)
- High limit reset

**Faults:**
- HW pump trips (status drops, no flow)
- Pump runs with no flow, e.g. a closed isolation valve (status stays on: proof by
  current switch only)
- Steam trap failed closed (the shell floods, UA falls over a few minutes)
- Steam valve stuck
- HWS sensor failed (reads 0 or 250)
- High limit failed (never trips; this is how the 215 °F overshoot shows up)

## 6. What comes from the existing code

| Reused | From | Changes |
|---|---|---|
| Scenario base, fixed 50 ms step, timeline | `pidsim/scenarios/base.py` | None |
| BACnet device, controller writes by name, demo controller | `pidsim/bacnet_io.py`, `mockalc.py`, `runner.py` | Object list rebuilt when the scenario's template changes. The demo PID gets an output low limit |
| Mock PID, tuning scores, saved runs | `pidsim/mockpid.py`, `metrics.py`, `trend.py` | Scores in °F |
| Valve characteristic, actuator | building_simulator `airside.py` (`Actuator`, `equal_percentage`) | Copied, with the dead band and hysteresis added |
| Steam properties | new, small table: T_sat and h_fg from about 2 psia to 30 psig | |

For this scenario's page:
- **Panel 1:** HWS against setpoint, with HWR.
- **Panel 2:** valve command against stem position, with the 0-18 % dead band shaded.
- **Panel 3:** steam heat against building load (MBH).
- **Converter tile:** shell pressure, steam flow, high limit, pump.

## 7. Build plan

1. **Generalize the page and trend**, and add scenario switching with different
   templates (section 4). Scenario 1 tests and its trend CSV columns must not change.
2. **Physics alone**, with the mock PID. Tests for:
   - no change below 18 %;
   - 215 °F at 28 % at 50 % load (high limit failed);
   - the gain table in section 3;
   - a limit cycle with integral action and no output limit;
   - the cycle stopping with an output low limit just under the dead band;
   - the 200 °F high limit trip and reset;
   - no flow with steam on heats the converter.
3. **BACnet**: template `configs/templates/pid_sim_hw_converter.yaml`, the points in
   section 2, and demo mode.
4. **Page**: panels and instructor controls.
5. **Bench test** on the ALC controller with the trainee program for this scenario.

## 8. Not modelled (v1)

- Shell vacuum and stall: condensate can't drain when the shell pressure falls below
  the trap's back pressure. This matters more at a 140 °F setpoint, where the shell runs
  in vacuum (question 9).
- Water hammer and flash steam.
- 1/3-2/3 valve pairs.
- Outdoor air reset of the setpoint. The trainee's program can do that by writing
  `LOOP_SP`.
- Variable-speed HW pumping.

## 9. Review questions

Numbers are the same as in the first draft.

### Answered (2 Dec 2026)

1. **Where "215 °F at 28 %" holds:** the details of the original job aren't known. Use
   the suggestion: 50 % building load, 200 gpm, 15 psig steam. The 215 °F was an extreme
   overshoot, not a setpoint. **The setpoint is 140 °F.**
2. **What makes the first 18 % dead:** the valve. The stem moves but the oversized plug
   passes nothing.
3. **Actuator:** electric, 75 s stroke.
7. **High limit:** 200 °F (manual reset, closes the steam valve ahead of the controller).
11. **Switching scenarios:** one application with on-the-fly selectable scenarios
    (section 4). Reset to a scenario with a different points template rebuilds
    PID-SIM-1's object list.

### Still open (proposed defaults)

4. **Valve hysteresis or stiction:** **Default:** 0 % in the oversized scenario, as an
   instructor setting (0-3 %). Adding stiction makes the cycle worse, but it muddies the
   lesson about the dead band.
5. **Pump start and proof in the exercise:** the controller starts the pump (`HWP_SS`)
   and should interlock the steam valve with `hwp_status_1`. **Default:** yes. With the
   pump off, the valve still works, so a missing interlock heats the converter.
6. **Design numbers** (revised for the 140 °F setpoint):
   - 2,000 MBH at 140 / 120 °F, 200 gpm;
   - 15 psig steam;
   - converter UA about 60,000 Btu/h·°F;
   - 1,500 gal loop.

   **Default:** accept, or give your job's numbers.
8. **Building load model:** self-regulating (heat out rises with water temperature), with
   the load % as the instructor's knob. Starts at 50 %. **Default:** accept.
9. **Shell vacuum and stall** (section 8): **Default:** leave out of v1. It is real on
   oversized converters at low load, but it is a different lesson (trap and condensate
   design).
10. **Point names:**
    - in the controller: `hws_1`, `hwr_1`, `hwp_status_1`, `hws_hi_lim_1`;
    - on the sim: `HWP_SS`, `STM_VLV_CMD`, `LOOP_SP`.

    **Default:** accept, or give the names your program will use.
12. **Right-sized variant:** **Default:** include it, for before-and-after with the same
    program.
13. **Demo mode:** **Default:** the mock PID runs with an output low limit of 17 % so the
    demo shows a working tuning. Saved runs show the cycle without the limit.

## As built (2 Dec 2026)

### Code

| Piece | Where |
|---|---|
| Physics | `pidsim/scenarios/hw_converter.py`; steam table, valve and actuator in `pidsim/physics/steam.py` |
| Scenarios | `configs/scenarios/hw_converter_oversized.yaml`, `hw_converter_right_sized.yaml` |
| Points | `configs/templates/pid_sim_hw_converter.yaml` |
| Tests | `tests/test_hw_converter.py`; switching over BACnet in `tests/test_bacnet.py` |

The page and trend are built from each scenario's own description (`page_spec()`,
`tiles()`, `side_table()`, `TREND_FIELDS`). Reset to a scenario with another points
template swaps PID-SIM-1's objects and the controller writes. The event log lists the
change. Scenario 1's page, trend CSV columns and tests are unchanged.

### Measured: steady state, oversized valve (15 psig steam, 200 gpm)

| Building load | Command for 140 °F | Gain at 140 °F, steady | HWS at 28 % |
|---|---|---|---|
| 25 % | 19.4 % | 50 °F per 1 % | 232 °F |
| 50 % | 20.6 % | 26 °F per 1 % | 215 °F (calibration) |
| 100 % | 22.9 % | 14 °F per 1 % | 189 °F |

- The valve curve flattens above about 24 %: the converter's heat transfer, not the
  valve, starts to limit. At half load: 22 % gives 175 °F, 24 % gives 204 °F, 28 %
  gives 215 °F, and full open gives 221 °F.
- The setpoint is held only 1.4-5 % above the dead band. The draft estimated 2.5-9 %
  and 8-28 °F per 1 %. Those estimates assumed valve flow proportional to lift and
  ignored the shell pressure.
- Two gains. The page shows both, and they explain most of what the trainee sees:
  - **Gain now** (the converter alone, return water as it is): about 4 °F per 1 % in
    the live band.
  - **Gain, steady** (after the return water comes back around): the table above.
- Right-sized valve, for comparison: about 0.27 °F per 1 % now, and 0.9-3.2 °F per 1 %
  steady. Commands for 140 °F are 21 %, 40 % and 75 % at 25 %, 50 % and 100 % load.

### Measured: closed loop (mock PID, 1 s interval, cold start at 100 °F, 50 % load)

| Tuning | Result |
|---|---|
| Kp 1 %/°F, Ti 60 s | About 16 % overshoot (146 °F) on the cold start, then within ±1 °F |
| Kp 1, Ti 60, output low limit 17 % | Much the same, slightly less overshoot. The low limit matters most with high gain |
| Kp 5, Ti 60 (a right-sized-valve tuning) | Slams the valve 0 ↔ 100 %; HWS swings about 132-165 °F, period about 70 s |
| Kp 5, Ti 60, output low limit 17 % | Still cycles, about 139-161 °F: the low limit alone doesn't fix too much gain |
| Kp 0.1-0.2, Ti 120 | Slow, and wanders 127-150 °F as the output creeps through the dead band and the return water echo arrives |
| Right-sized valve, Kp 5, Ti 60 | Capacity-limited warm-up (about 10 min to 140 °F), then within about ±1.5 °F |

What this means for the lesson (a change from section 1):
- A properly reduced gain (about 1 %/°F, roughly 5× less than the right-sized valve
  needs) does control this valve at 50 % load.
- The trouble comes from the tunings people normally use for a steam valve (slamming),
  or from very low gain (wandering through the dead band).
- So the lesson is less "tuning can't fix it" and more "it needs a very different
  tuning, the output low limit helps, and it is still fragile". At 25 % load the steady
  gain doubles.
- The high limit (200 °F) trips with steam on and no flow (the HWS well never sees
  it), not from these start-ups.

### Demo mode

The template's demo PID: Kp 1, Ti 60 s, 1 s interval, output low limit 17 %, setpoint
140 °F. The demo controller starts the pump.

