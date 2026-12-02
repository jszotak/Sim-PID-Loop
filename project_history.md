# PID Loop Tuning Simulator: Project History

**Repository:** https://github.com/jszotak/Sim-PID-Loop.git
**Working branch:** `physics-phase1` (phases 1 to 3 are on this branch; nothing has been merged to the default branch yet)
**History covers:** 2026-11-30 to 2026-12-01

```bash
git clone https://github.com/jszotak/Sim-PID-Loop.git
cd Sim-PID-Loop
git checkout physics-phase1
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

Run: `python -m pidsim configs/bench-1.yaml`

### Phase 3: Trend page (web UI)
- Served at `http://<pc>:8080`.
- Live trend at 5 samples/s: static vs. setpoint; speed command vs. actual fan speed, with a tick when each controller command arrives (shows the PID execution interval); airflow vs. VAV demand. High static trips are shaded.
- Tuning scores since the last reset, setpoint change, disturbance or "Mark now": rise time, overshoot, settling time, IAE, oscillation period, peak static and measured command interval.
- Save run and overlay for before/after comparison.
- VAV box table, scenario reset, disturbances (demand step, boxes to minimum, high static reset), faults, process settings, BACnet priority arrays and write status, CSV export.
- 25 tests. Screenshots: `trend-page-startup.png`, `trend-page-disturbance.png`.
- Demo finding: a tuning that started cleanly (Kp 60, Ti 30 s) oscillated when VAV demand dropped to 40 %, which is the expected gain change at low flow. Pulling the static tube drove the PID to 100 % and tripped the high static switch.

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

Design plan artifact (on the original account): "PID Loop Tuning Simulator: Design Plan".

---

## 4. What is still open

1. **Phase 4: bench test on the real ALC controller.** Edit `configs/bench-1.yaml` first:
   - `host.address`: bench PC IP.
   - `host.ip_network`: the network number WebCTRL uses for the bench IP network.
   - `controller.device_instance`: your controller (placeholder is 240001).
   - Create the Out_Of_Service points `duct_static`, `sf_status`, `hi_static` in the controller program.
2. **Merge `physics-phase1` to the default branch** through a pull request and review.
3. **Throttling-phase aggressiveness.** After the fan meets demand, static climbs only as fast as the box dampers close (90 s stroke). Overshoot there comes mainly from integral windup. Shorten `stroke_s` in the VAV schedule if you want that phase to bite harder.
4. **Ductwork layout, duct sizes and a real VAV schedule** to replace the CSV pressure drops.
5. **Additional scenarios** with different process physics (only AHU fan start-up/static exists).
6. **Confirm defaults and device numbering** (cfm, box count, setpoint, 4090000/4090001/5090) fit the lab plan.
7. **Account move items:** the design plan artifact and the two screenshots live on the old account; copy them into the repo (for example `docs/`) so they travel with the code.
