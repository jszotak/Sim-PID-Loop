# Scenario 2: HW converter with an oversized steam valve (design)

2 Dec 2026 · Draft for review, no code yet. Numbered review questions are in section 9.
Each has a proposed default. Numbers marked *(A)* are assumptions. Gains in section 3
are estimates from a steady-state energy balance. Phase 1 measures them, as it did for
scenario 1.

## 1. Summary

A steam-to-hot-water converter (shell and tube) heats a building's hot water loop. Its
steam valve is badly oversized:

- **0 to 18 % command:** no steam flow and no change in hot water temperature.
- **About 28 % command:** hot water supply (HWS) reaches 215 °F.

So the whole useful range of the valve sits in about 10 % of the controller's output.

The trainee's ALC controller runs the HWS loop. HWS (°F) goes into the controller and the
steam valve command (0-100 %) goes out. PID-SIM-1 runs this as a separate scenario, one at
a time, chosen on the page.

What the trainee should experience:

- **Very high gain in the live band.** At the operating point, about 7 to 28 °F per 1 % of
  output, depending on load. That is roughly 5× a right-sized valve.
- **Windup through the dead band.** When HWS overshoots, the output falls below 18 % and
  nothing happens. The integral then has to climb back through 18 % of "nothing" before
  steam flows again. By then the output is past the point it needed, so HWS overshoots
  again. A loop with an integral term settles into a limit cycle between cold and hot,
  with the valve slamming between shut and too far open.
- **Tuning alone can't fix it.** Low gain makes the loop slow but doesn't stop the cycle.
  What works is keeping the output out of the dead band (output low limit or bias) and,
  in the field, resizing the valve. The right-sized variant (section 4) shows the
  difference with the same controller program.
- **Real consequences.** Overshoot trips the high limit aquastat (manual reset). Running
  steam with the pump off (no flow proof) heats the converter toward steam temperature.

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
| read-only | sim AV-101… | monitor points | Valve stem position, steam flow (lb/h), heat to water (MBH), building load (MBH), shell pressure (psig), HW flow (gpm), process gain now (°F/%) |

The sim's object numbers (BO-1, AO-1, AV-1) are the same as in scenario 1. Their names
differ, so WebCTRL shows which scenario is loaded. See question 11 on how switching
scenarios rebuilds the object list.

## 3. Physics

### Components, in the order the energy flows

1. **Steam supply.** 15 psig saturated *(A)*. An instructor setting, with a pressure-dip
   disturbance.
2. **Steam valve.**
   - Command → actuator → stem. The actuator is floating or modulating, with a stroke
     time *(A)* and optional hysteresis or stiction.
   - Stem → flow:
     - no flow below the dead band (18 % by default);
     - above it, flow rises with lift (linear in the live band *(A)*);
     - capacity scales with the steam pressure drop, using the standard saturated-steam
       valve equation, with choked flow at a large drop.
   - The valve's Cv is not entered directly. It is **calibrated** so that, at the
     calibration conditions (question 1), a steady 28 % command gives 215 °F HWS. The
     instructor can change both numbers (dead band %, command at 215 °F) to match a job.
3. **Converter shell.**
   - Steam condenses at the saturation temperature of the shell pressure.
   - Each step solves for the shell pressure where the steam flow through the valve
     equals the steam condensed on the tubes.
   - Heat to the water: Q = ε · ṁcp · (T_sat − HWR), with ε = 1 − e^(−NTU).
   - UA is sized so the converter makes 2,000 MBH at 180 / 160 °F with about 2 psig in
     the shell *(A)*.
4. **Converter water and metal.** A lumped mass, about 50 gal of water plus the tube
   bundle *(A)*. Time constant about 15-20 s at 200 gpm.
5. **HWS sensor.** In a thermowell a few feet downstream. Well lag about 10 s *(A)*, a
   few seconds of transport, and small noise (±0.1 °F *(A)*).
6. **Loop and building.**
   - Supply pipe → building → return pipe, about 1,500 gal in total *(A)*. At 200 gpm the
     water comes back about 7.5 min later.
   - The building takes heat in proportion to load % × (average water temperature −
     70 °F). It is self-regulating: hotter water gives off more heat.
   - The load is calibrated to 2,000 MBH at 100 % load with 180 / 160 °F water.
7. **HW pump.** Constant speed, 200 gpm *(A)*. Starts and stops on `HWP_SS`, with a short
   flow ramp. Status comes from a current switch.
8. **High limit aquastat.** At the converter outlet, 220 °F *(A)*, manual reset. It
   closes the steam valve regardless of the command, like a real high limit wired in
   series with the actuator.

### Why the response is the way it is (estimates, design conditions above)

These come from the steady-state energy balance. They assume valve flow is proportional
to lift in the live band and ignore shell-pressure effects. Phase 1 measures the real
numbers.

| Building load | Command for 180 °F | Gain at 180 °F, oversized valve | Gain, right-sized valve (design at about 75 % open) |
|---|---|---|---|
| 25 % | about 22 % | about 28 °F per 1 % | about 5.5 °F per 1 % |
| 50 % (calibration) | about 25.6 % | about 14.5 °F per 1 % | about 2.8 °F per 1 % |
| 100 % | about 32.5 % | about 7.6 °F per 1 % | about 1.5 °F per 1 % |

Calibration: 28 % gives 215 °F at 50 % load. At full open, the valve could pass roughly
5-6× the converter's rating. At that point the converter's heat transfer limits the heat,
and HWS heads for the high limit.

Below 18 %, the gain is zero. The loop cools at a rate set by the building load.

Time scales the trainee sees:

- **Seconds:** valve stroke through the live band (about 6 s with a 60 s actuator).
- **Tens of seconds:** converter and thermowell.
- **Minutes:** the return water "echo" about 7.5 min later. A change in supply temperature
  comes back as a change in return temperature, which disturbs the loop a second time.

## 4. Scenario files and variants

Same plug-in pattern as scenario 1: one physics module, `pidsim/scenarios/hw_converter.py`,
plus scenario YAMLs:

| File | What it sets up |
|---|---|
| `hw_converter_oversized.yaml` | The case above: 18 % dead band, 215 °F at 28 %, 50 % load, pump off at reset |
| `hw_converter_right_sized.yaml` | Same converter, valve with no dead band, sized so design is about 75 % open. Same points, so the same program runs it: before and after |
| later, if wanted | low load (25 %), electric vs pneumatic actuator, sticky valve |

## 5. Instructor settings, disturbances and faults

**Settings:**
- Building load %
- Steam supply pressure
- Dead band %
- Command at 215 °F and the load it holds at
- Actuator stroke time
- Valve hysteresis %
- Thermowell lag
- Sensor noise
- High limit setpoint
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
- High limit failed (never trips)

## 6. What comes from the existing code

| Reused | From | Changes |
|---|---|---|
| Scenario base, fixed 50 ms step, timeline | `pidsim/scenarios/base.py` | None |
| BACnet device, controller writes by name, demo controller | `pidsim/bacnet_io.py`, `mockalc.py`, `runner.py` | Object list rebuilt when the scenario's template changes (question 11). The demo PID gets an output low limit |
| Mock PID, tuning scores, saved runs | `pidsim/mockpid.py`, `metrics.py`, `trend.py` | Scores in °F |
| Valve characteristic, actuator | building_simulator `airside.py` (`Actuator`, `equal_percentage`) | Copied, with the dead band and hysteresis added |
| Steam properties | new, small table: T_sat and h_fg from 0 to 30 psig | |

### Page and trend changes (needed by every new scenario)

The trend fields and the page are written for duct static today. Each scenario will
declare:
- its trend panels: PV and setpoint, output against actual stem position, and a third
  panel;
- its summary tiles;
- its side table.

Scenario 1's page stays as it is: its tests and trend CSV columns must not change.

For this scenario:
- **Panel 1:** HWS against setpoint, with HWR.
- **Panel 2:** valve command against stem position, with the 0-18 % dead band shaded.
- **Panel 3:** steam heat against building load (MBH).
- **Converter tile:** shell pressure, steam flow, high limit, pump.

## 7. Build plan

1. **Generalize the page and trend**, and add scenario switching with different
   templates. Scenario 1 tests must still pass unchanged.
2. **Physics alone**, with the mock PID. Tests for:
   - no change below 18 %;
   - 215 °F at 28 % at the calibration load;
   - the gain table in section 3;
   - a limit cycle with integral action and no output limit;
   - the cycle stopping with an output low limit just under the dead band;
   - high limit trip and reset;
   - no flow with steam on heats the converter.
3. **BACnet**: template `configs/templates/pid_sim_hw_converter.yaml`, the points in
   section 2, and demo mode.
4. **Page**: panels and instructor controls.
5. **Bench test** on the ALC controller with the trainee program for this scenario.

## 8. Not modelled (v1)

- Shell vacuum and stall: condensate can't drain when the shell pressure falls below
  the trap's back pressure.
- Water hammer and flash steam.
- 1/3-2/3 valve pairs.
- Outdoor air reset of the setpoint. The trainee's program can do that by writing
  `LOOP_SP`.
- Variable-speed HW pumping.

## 9. Review questions (proposed defaults)

1. **Where does "215 °F at 28 %" hold?** That depends on building load and HW flow. At
   full design load with 15 psig steam, the converter in this model can't reach 215 °F.
   It tops out about 203 °F. **Default:** at 50 % building load, 200 gpm, 15 psig steam.
   Is that the condition you saw it at? Was the steam pressure higher?
2. **What makes the first 18 % dead?** Either:
   - **(a) the actuator:** spring range or preload, so the stem doesn't move until about
     18 %; or
   - **(b) the valve:** the stem moves, but the oversized plug passes nothing until 18 %.

   **Default (b):** the stem position monitor shows the valve opening with no change in
   temperature, which is the clue a trainee should learn to read.
3. **Actuator:** electric floating or modulating with a 60 s stroke *(A)*, or pneumatic
   (about 10 s)? **Default:** electric, 60 s, and an instructor setting.
4. **Valve hysteresis or stiction:** **Default:** 0 % in the oversized scenario, as an
   instructor setting (0-3 %). Adding stiction makes the cycle worse, but it muddies the
   lesson about the dead band.
5. **Pump start and proof in the exercise:** the controller starts the pump (`HWP_SS`)
   and should interlock the steam valve with `hwp_status_1`. **Default:** yes. With the
   pump off, the valve still works, so a missing interlock heats the converter.
6. **Design numbers:**
   - 2,000 MBH, 200 gpm, 180 / 160 °F;
   - 15 psig steam;
   - converter at about 2 psig shell at design;
   - 1,500 gal loop;
   - setpoint 180 °F.

   **Default:** accept, or give your job's numbers.
7. **High limit:** 220 °F, manual reset, closes the steam valve in the field wiring
   (ahead of the controller). **Default:** yes. Is 220 °F right for your lesson, or do
   you want the trip closer to the 215 °F peak?
8. **Building load model:** self-regulating (heat out rises with water temperature), with
   the load % as the instructor's knob. Starts at 50 %. **Default:** accept.
9. **Shell vacuum and stall** (section 8): **Default:** leave out of v1. It is real on
   oversized converters at low load, but it is a different lesson (trap and condensate
   design).
10. **Point names:**
    - in the controller: `hws_1`, `hwr_1`, `hwp_status_1`, `hws_hi_lim_1`;
    - on the sim: `HWP_SS`, `STM_VLV_CMD`, `LOOP_SP`.

    **Default:** accept, or give the names your program will use.
11. **Switching scenarios with different points:**
    - **Default:** each scenario YAML names its template. Reset to a scenario with a
      different template rebuilds PID-SIM-1's object list (same device instance and
      address), and the controller links find the new names.
    - The alternative is restarting the host with `--scenario`.
12. **Right-sized variant:** **Default:** include it, for before-and-after with the same
    program.
13. **Demo mode:** **Default:** the mock PID runs with an output low limit of 17 % so the
    demo shows a working tuning. Saved runs show the cycle without the limit.
