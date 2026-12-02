# PID Loop Tuning Simulator: Project History

**Repository:** https://github.com/jszotak/Sim-PID-Loop.git
**Default branch:** `main`. Phases 1 to 3 were built on `physics-phase1` and merged to `main` through
pull requests #1 and #2 (30 Nov 2026). `main` also has the handover upload (1 Dec) and later work.
**History covers:** 2026-11-30 to 2026-12-02

```bash
git clone https://github.com/jszotak/Sim-PID-Loop.git
cd Sim-PID-Loop
```

---

## 1. Purpose

A training simulator for PID loop tuning. A **real BAS controller** (ALC hardware programmed in WebCTRL) runs the PID loop. A **virtual BACnet device** on a PC responds with simulated equipment physics. Trainees tune the real loop against a process that behaves like the real one, including the nonlinear behavior that makes tuning hard.

The first scenario is **AHU supply fan start-up and duct static pressure control**:
- Controller input: duct static pressure feedback, 0 to 5 in. w.c.
- Controller output: supply fan speed, 0 to 100 %.
- During start-up, static builds slowly while supply CFM is below the VAV demand, because the boxes are wide open.
- Once CFM meets demand, the VAVs begin to close and the fan speed to static relationship gets much faster (higher process gain).
- Each VAV has a different branch pressure drop (duct length and size), so boxes near the fan throttle before boxes at the end of the run.

The plan is to add multiple scenarios with different process behavior over time.

---

## 2. What was built

### Phase 1: Physics model (no BACnet)
- Models for the drive (VFD ramp), fan, duct network, VAV boxes (each with its own flow loop and damper stroke) and the static sensor (damping).
- AHU start-up scenario plus a **mock PID** so tunings can be tried offline without hardware.
- 14 tests.
- Results with the defaults (12 boxes, 75 % demand):
  - Boxes open and filling: about 0.008 in. per 1 % speed.
  - All boxes holding airflow: about 0.08 in. per 1 % speed, roughly **10x higher gain**.
  - VAV-1 (nearest the fan, shortest branch) throttles first and VAV-12 (end of run) last.
- Sample start-ups to a 1.5 in. setpoint with the mock PID:
  - Kp 60, Ti 30 s: reaches setpoint in about 64 s with essentially no overshoot.
  - Kp 40, Ti 10 s, no anti-windup: 62 % overshoot to 2.4 in., with 3.2 in. at fan discharge, close to the 3.5 in. high static trip.
  - Kp 60, Ti 30 s, PID every 5 s: hunts and never settles.

### Phase 2: BACnet device
- BACnet router and device layer and config loader carried over from the earlier `building_simulator` project.
- Bench config `configs/bench-1.yaml`: router **4090000**, virtual network **5090**, device **PID-SIM-1** instance **4090001** at 5090:1.
- Points the controller writes to the simulator:
  - `BO-1 SF_SS`: fan start/stop. The fan runs only while this is Start.
  - `AO-1 SF_SPD_CMD`: 0 to 100 %. Out-of-range writes are refused.
  - `AV-1 LOOP_SP`: optional setpoint, used by the trend page.
- Points the simulator writes into the controller's **Out_Of_Service** inputs, found by name:
  - `duct_static` (AI, 0 to 5 in.), sent on a 0.005 in. change, at most every 0.25 s.
  - `sf_status` (BI).
  - `hi_static` (BI, closed is normal).
- Mode B alternative: `AI-1 DUCT_STATIC` on the simulator, for a network input instead.
- Runner: fixed 50 ms physics step. Real time only when a real controller is connected. `--demo --speed 5` runs the mock PID over an in-process BACnet network.
- 20 tests, including end-to-end BACnet tests.

Run: `python -m pidsim configs/bench-1.yaml --address <this PC's IP>/24` (see 2 Dec changes below)

### Phase 3: Trend page (web UI)
- Served at `http://<pc>:8080`.
- Live trend at 5 samples/s: static vs. setpoint; speed command vs. actual fan speed, with a tick when each controller command arrives (shows the PID execution interval); airflow vs. VAV demand. High static trips are shaded.
- Tuning scores since the last reset, setpoint change, disturbance or "Mark now": rise time, overshoot, settling time, IAE, oscillation period, peak static and measured command interval.
- Save run and overlay for before/after comparison.
- VAV box table, scenario reset, disturbances (demand step, boxes to minimum, high static reset), faults, process settings, BACnet priority arrays and write status, CSV export.
- 25 tests. Screenshots: `docs/trend-page-startup.png`, `docs/trend-page-disturbance.png`.
- Demo finding: a tuning that started cleanly (Kp 60, Ti 30 s) oscillated when VAV demand dropped to 40 %, which is the expected gain change at low flow. Pulling the static tube drove the PID to 100 % and tripped the high static switch.

### Account move and bench changes (2 Dec 2026)

- Project continued on the new account, in this repository; the equipment simulator (`building_simulator`) is developed separately.
- **IP address on the command line.** Each bench PC is on its own subnet, so `bench-1.yaml` no longer holds an address and `--address` is required (bare IP gets `/24`). New `--ip-network`; `--controller 240104` works without the instance name. The page header shows the PC's address and IP network.
- **Controller point names** are `duct_static_1`, `sf_status_1`, `hi_static_1` (the Out_Of_Service inputs already exist in the controller program). Set by `vars: {n: 1}` in `bench-1.yaml`; the template uses `duct_static_{n}`. The demo controller uses the same names.
- **VAV stroke time 150 s** on every box (the lab boxes), schedule and default. Start-up with Kp 60 / Ti 30 still reaches 1.5 in. with about 1 % overshoot; settling 75 s.
- **One box's airflow setpoint by hand** (page: Disturbances → One box; timeline: `box_sp: "VAV-12=600"`). 0 to the box max, so below its minimum is allowed. A batch demand change or boxes to minimum / back clears hand setpoints; parameter changes keep them.
- Design plan and screenshots copied into `docs/`.
- 33 tests.

### Scenario 2 and selectable scenarios (2 Dec 2026)

- Design `docs/HW_CONVERTER_DESIGN.md`, answers: setpoint 140 °F (215 °F was an extreme overshoot on the original job), first 18 % dead in the valve, 75 s electric actuator, 200 °F high limit, rest of the defaults accepted.
- One application, scenarios selectable on the page. Each scenario describes its own trend panels, tiles and table; a scenario YAML names its points template and Reset swaps PID-SIM-1's objects and controller writes.
- Physics: steam valve calibrated so a steady 28 % gives 215 °F at half load; converter shell pressure solved each step; plug-flow loop (1,500 gal, 7.5 min around); self-regulating building.
- Measured: fast gain about 4 °F/%; steady 14-50 °F/% by load. Kp 1 / Ti 60 holds ±1 °F; a normal steam-valve tuning (Kp 5) slams the valve; very low gain wanders.
- `tools/run_offline.py` works for any scenario (`--out-min` added).

### Scenario 3: economizer mixed air (2 Dec 2026)

- Answers: OA and EA dampers opposed blade, RA parallel; actuator spring-closes the OA damper on fan stop and freezestat; RAT 72 °F, MAT setpoint 55 °F; no preheat; rest accepted. Converter exercise left as it is (no harder default).
- An EA damper needs a positive return plenum, so the model has a constant-speed return fan; the RA damper carries the balancing drop so the mixing curve is realistic.
- Two-plenum airflow solve each step, mixing with stratification, averaging element (25 s), freezestat on the coldest point of the coil face, wind gusts, OAT ramp.
- Measured: gain 0.77 to 0.23 °F/% from 0 °F to 50 °F OA (about 3.3x; 4.4x with all parallel blades). Kp 20 / Ti 30 holds on a mild day and hunts on a cold one; a wound-up or fast cold start trips the freezestat while MAT still reads in the 40s.
- The loop is direct acting: the demo controller, `run_offline.py` and the page handle that per scenario.

### Scenario 4: chiller minimum flow bypass (2 Dec 2026)

- Answers: flow meter PV; 1,200 gpm chiller, trip 270 gpm, trainee setpoint 315 gpm (adjustable: how close to the trip can they control?); auto restart after 1 minute; pump loop out of the trainee's reach; 30 s bypass stroke. Questions 6-10 not answered: built on the proposed defaults.
- The simulator runs the pump's DP loop (presets slow / medium / fast); hydraulics solved each step; coil valves follow their own 2-minute loops; chiller start, low flow trip and restart.
- The yo-yo needs a line-size bypass: with a valve sized for minimum flow the DP barely moves (0.04 psi per 1 %). Default Cv 1,000; right-sized (Cv 140) kept as a variant.
- Measured: Kp 0.2 / Ti 10 against the fast pump loop swings 180-466 gpm, DP 10.1-13.8 psi, pump 52-62 %; the same gains with fast open / slow close hold 295-387 gpm and DP within 0.3 psi.
- `MockPid` got an output rate limit (a ramp after the PID); the page shows choice settings as drop-downs.

### Scenario 5: building static pressure (2 Dec 2026)

- Answers: relief fan on a VFD; the simulator runs the AHU and economizer (position and supply airflow go to the controller for the relief enable); ±0.02 in. wind at the roof port; rest accepted.
- Building as one implicitly-solved pressure node: OA in, exhaust, relief fan (curve, backdraft damper: no air below about 25 % speed), envelope leakage (Q = C·|P|^0.65), wind at the reference port and a third of it at the envelope.
- Measured: 0.002 in. per 1 % of relief speed (leaky), about 2x tight. Kp 1,000 / Ti 10 chatters the fan (430 % travel per minute) in the wind; Kp 200 / Ti 30 holds; 5 s transmitter damping cuts fan travel 3x.

### Scenario 6: DAT on a chilled water valve (2 Dec 2026)

- Answers: 2-way valve only; simplified wet coil; rest accepted.
- 12-segment counterflow coil, each segment water plus metal, plug flow; wet or dry per segment (enthalpy toward saturation at the node); UA calibrated to the design point; modified equal-percentage valve with authority 0.5.
- Measured: gain 0.19 → 0.35 °F/% from 10,000 to 3,000 cfm on a humid day (0.20 → 0.67 dry); the cold-water front takes 40 s to 4.5 min to cross the coil. Same tuning overshoots about 3x at low load; derivative cuts the low-load overshoot 24 % → 3 % but kicks the valve on sensor noise.
- `tools/run_offline.py` fixed for scenarios with "lowest" score peaks; `tests/test_tools.py` now runs it on every scenario file.

---

## 3. Key decisions and why

| Decision | Why |
|---|---|
| PID runs in the real controller; the simulator only does physics | Trainees tune the real hardware and the real WebCTRL loop they will use in the field. |
| New BACnet device (`PID-SIM-1`) rather than extending the old simulator | Keeps this simulator independent while reusing the proven BACnet layer. |
| Reuse `building_simulator`'s BACnet router/device layer, name lookup, controller writes, config, mock ALC and web shell | Proven code. The trend page is new. |
| Simulator writes static into an Out_Of_Service AI on the controller | Same pattern as the existing simulator; the loop sees a normal hardware-style input. Mode B (network AI) kept as an option. |
| Each VAV modeled with its own branch pressure drop and flow loop | Produces the staggered closing and climbing gain that make the scenario realistic. |
| Duct network behind one interface; box pressure drops from a CSV for now | Ductwork layout, sizes and a VAV schedule can plug in later without changing the fan or box code. |
| "Slow" start-up comes from the drive ramp and low open-box gain, not duct volume | Real duct air volume adds less than a second of lag. Drive ramp, sensor damping, duct volume and damper stroke are adjustable to make it more sluggish. |
| Added fan start/stop BO (`SF_SS`) and `sf_status` | So trainees deal with integral windup while the fan is off. |
| Physics on a fixed 50 ms step, independent of controller PID rate | Static is always fresh for the controller. A 1 s PID interval is near the limit once boxes throttle; 5 s visibly hunts, which is a teaching point. |
| Real time only when a real controller is connected | Running faster than real time would break the hardware-in-the-loop timing. |
| Faster static writes than the old simulator (0.005 in. deadband, 0.25 s minimum) | The throttling phase responds fast enough that coarser writes would distort the loop. |
| One bench per host PC | Decided in plan review. |
| Default sizes: 20,000 cfm, 12 boxes, 1.5 in. setpoint, 3.5 in. high static trip | Plan defaults; confirm these against your lab's intent. |
| Built phase 1 to 3 on one branch without pull requests between phases | Your call to keep moving straight through. |
| IP address required on the command line, not in the config | Benches are on their own subnets; one config file runs on every PC. |
| Work on branch `claude/zealous-mayer-l1yucy` (2 Dec 2026) | Owner's choice for the new account. |
| New processes: one scenario at a time on PID-SIM-1 (2 Dec 2026) | The instructor picks the scenario and resets; the controller program for that process is loaded for the exercise, rather than every loop running side by side. |
| One application with on-the-fly selectable scenarios, not a separate application per process (2 Dec 2026) | About 80 % of the program (BACnet, controller writes, trend, scores, page shell) is shared; a second copy would need every fix twice. |
| New processes follow the same approach: design doc with numbered review questions and defaults, answers, then build (2 Dec 2026) | Same method as phases 1 to 3 and building_simulator. |
| Batch demand changes clear per-box hand setpoints | "All boxes to X" should mean all boxes; a hand setpoint is a one-off disturbance. |
| Supply fan speed command is the speed, 1:1, clamped at the drive minimum (2 Dec 2026, from bench test) | The first build scaled 0-100 % over minimum..100 % like a 2-10 V reference (20 % command ran 36 %). The owner wants a command at or below the 20 % minimum to hold minimum and 25 % to run 25 %. Gain per 1 % of command is about 25 % higher than the first build's table; Kp 60 / Ti 30 still starts cleanly. Scenario 5's relief fan already worked this way; valves and dampers map 0-100 % to stroke directly. |

Design plan: `docs/DESIGN_PLAN.md` (copied from the original account's artifact on 2 Dec 2026).

---

## 4. What is still open

1. **Phase 4: bench test on the real ALC controller.** Per bench PC: `--address`, `--ip-network` (the number WebCTRL uses for that bench's IP network) and `--controller` (placeholder 240001). The controller program has `duct_static_1`, `sf_status_1`, `hi_static_1` as Out_Of_Service inputs. Measure the round trip and adjust write rates.
2. **Next: model other processes for tuning practice.** One scenario at a time on PID-SIM-1; design doc with review questions first. Compared in `docs/SCENARIO_CANDIDATES.md`. **Scenario 2 built: HW converter with an oversized steam valve** (`docs/HW_CONVERTER_DESIGN.md`, measured numbers in its As built section). Next: bench test it with a trainee program on the ALC controller. **Scenario 3 built: mixed air temperature on the economizer dampers** (`docs/ECONOMIZER_MAT_DESIGN.md`, measured numbers in its As built section). Next: bench tests of scenarios 2 and 3 with trainee programs; remaining candidates A (building static), B (DAT on CHW valve). **Scenario 4 built: chiller minimum flow bypass** (`docs/MIN_FLOW_BYPASS_DESIGN.md`, measured numbers in its As built section). **Scenario 5 built: building static pressure on the relief fan** (`docs/BUILDING_STATIC_DESIGN.md`). **Scenario 6 built: DAT on a CHW valve** (`docs/DAT_CHW_VALVE_DESIGN.md`). All six candidates are built. Next: bench tests of scenarios 2-6 with trainee programs on the ALC controller.
3. **Throttling-phase aggressiveness.** After the fan meets demand, static climbs only as fast as the box dampers close (now 150 s stroke). Overshoot there comes mainly from integral windup.
4. **Ductwork layout, duct sizes and a real VAV schedule** to replace the CSV pressure drops.
5. **Variants of scenario 1** (oversized fan, sensor position, ramp times, noisy sensor, box distribution).
