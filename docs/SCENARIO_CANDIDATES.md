# Next scenarios: comparison of candidates

2 Dec 2026 · For choosing the next process for PID-SIM-1 (one scenario at a time). Once
one is picked, it gets a design doc with numbered review questions, like
`docs/DESIGN_PLAN.md`. Numbers marked *(A)* are assumptions to confirm in that doc.

Every candidate works like scenario 1: the trainee's ALC controller runs the loop. The
simulator writes the PV into an Out_Of_Service input named `..._1` and serves the output
as a commandable AO on PID-SIM-1. The physics runs on a fixed 50 ms step.

## At a glance

| | A. Building static (relief fan) | B. DAT on CHW valve | C. MAT on economizer | D. Oversized steam valve, HW converter | E. Chiller min flow bypass |
|---|---|---|---|---|---|
| **PV → controller** | `bldg_static_1`, ±0.25 in. *(A)* | `dat_1`, °F | `mat_1`, °F | `hws_1`, °F | `chw_flow_1`, gpm (also `chw_dp_1` *(A)*) |
| **Output on sim** | relief fan speed, 0-100 % | CHW valve, 0-100 % | OA/RA dampers, 0-100 % | steam valve, 0-100 % | bypass valve, 0-100 % |
| **Speed** | Fast: seconds | Slow: minutes | Medium: set by the actuator | Medium | Fast hydraulics, slow pump loop |
| **Dead time** | None | Large, and longer at low flow | Small | Small to medium | None |
| **Gain** | Low, and swamped by noise | Changes with load and airflow | Scales with RAT − OAT | 0 up to 18 %, then very high | Depends on what the pump loop is doing |
| **What makes it hard** | Noise-to-signal: setpoint about 0.05 in., wind about ±0.02 in. | Dead time limits Kp; the "wait and see" loop | Gain about 3× higher at 0 °F OA than at 45 °F | A 10 % live band, plus windup through the dead band | Two loops fighting each other |
| **Bad-tuning result** | Relief fan hunts; building swings positive / negative (doors hard to open or close) | Slow, long oscillation; DAT overshoot | Freezestat trip on cold days | Limit cycle 150 ↔ 215 °F; high limit trip | Yo-yo of DP and valve; chiller low-flow trip |
| **Main lesson** | Filtering, deadband, low gain, mostly integral, no derivative | Ti about equal to process lag; when derivative helps | Gain scheduling; tune at the worst condition | Tuning can't fix a bad valve: output limits, span, resizing | Asymmetric tuning (fast open / slow close); separate loop speeds |
| **Build effort** | Medium | Large | Small to medium | Small to medium | Large |
| **Reuse** | Drive, fan, transmitter (this repo) | `WaterCoil`, `equal_percentage` (building_simulator) | `damper_fraction`, `Actuator` (building_simulator) | Valve helpers; new converter model | `Pump`, `solve_pumps`, valve helpers (building_simulator `hydronic.py`); mock PID for the pump |

## Notes per candidate

**A. Building static pressure with a relief fan.**
- The building is a small air volume with leaky walls (Q = C·ΔP^0.65). It responds in under a second, so the loop is really just the drive ramp plus the sensor.
- Disturbances, run by the simulator:
  - supply airflow following the VAV demand;
  - OA damper position;
  - wind gusts;
  - a door held open.
- *To decide:*
  - relief fan on building pressure, or return fan with a relief damper (a different sequence);
  - whether the supply fan follows a schedule or reuses scenario 1's physics.

**B. Discharge air temperature on a chilled water valve.**
- Model chain, in order:
  - the valve, equal percentage with authority;
  - transport delay, pipe volume ÷ water flow;
  - coil water and metal mass;
  - air-side heat transfer;
  - a duct sensor lag.
- The dead time grows as the valve closes, so a loop tuned at design load hunts at part load.
- Disturbances: airflow steps, CHW supply temperature reset, and a mixed air temperature step.
- Largest model of the five, because of wet-coil heat transfer.

**C. Mixed air temperature on the economizer dampers.**
- MAT = x·OAT + (1 − x)·RAT. The OA fraction x is set by the damper characteristic: parallel blades with low authority give most of the change in the first 20-30 %.
- The gain is proportional to RAT − OAT, so OAT (written to `oat_1`) is the instructor's main knob.
- Consequence: freezestat or low-limit trip, latched, stopping the fan *(A)*.
- Smallest model. It also pairs well with gain-scheduling exercises.

**D. Oversized steam valve on the hot water converter.**
- From your description:
  - 0-18 % stroke: no steam flow;
  - 18-28 % stroke: HW supply rises to 215 °F.
- At design load, that 10 % live band is several °F per 1 % of output.
- Two effects to show:
  - Integral winds through the dead band: the valve shuts, nothing happens for 18 % of output, then it overshoots.
  - At light load the live band gets even narrower.
- Model:
  - steam flow from valve capacity;
  - converter water and shell mass;
  - HW flow and return temperature from a building load the instructor sets;
  - a high limit (e.g. 230 °F, latching *(A)*).
- *To decide:*
  - the load and HW flow at which "215 °F at 28 %" holds;
  - whether the valve also has stiction or hysteresis.

**E. Chiller minimum flow bypass valve.**
- How it works:
  - The simulator runs the pump's own DP loop, with instructor-set tuning.
  - Opening the bypass lowers the system resistance, so DP falls. The pump speeds up, chiller flow rises, and the trainee's loop should close the bypass. DP rises and the pump slows.
  - Tuned the same in both directions, it yo-yos.
- Below minimum flow for N seconds the chiller trips on low flow, then waits out an anti-recycle delay *(A)*. That's the real cost of a slow-opening valve.
- Disturbance: coil valve load changes (building load down → flow down).
- The trainee has to implement fast open / slow close in the ALC program: an asymmetric rate limit or different gains. That makes this the most program-heavy exercise.
- *To decide:*
  - PV: evaporator flow (gpm) or evaporator ΔP;
  - minimum flow setpoint and trip delay;
  - whether the pump loop speed is an instructor setting.

## Suggested order (for discussion)

1. **D.** Small model, your field case, and one PV and one output.
2. **C.** Small model; adds gain that changes with weather.
3. **E.** Your yo-yo case. Largest teaching value, but two coupled loops.
4. **A.** Medium model.
5. **B.** Largest model.
