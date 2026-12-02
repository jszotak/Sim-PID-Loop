"""
A simple PID controller standing in for the real ALC controller.

Used by the offline runner, the tests and (later) --demo. The real training
loop runs in the trainee's controller; this one only exists so the physics
can be exercised without hardware.

- Executes every interval_s (1 s by default, like the fastest the hardware
  runs). Between executions the output holds.
- Positional ISA form: out = bias + Kp * (e + 1/Ti * integral(e) + Td * de/dt)
  Kp in % output per in. of error, Ti and Td in seconds (Ti = 0: no integral).
- reverse acting (default): output rises when PV is below setpoint, as for a
  fan on duct static.
- Anti-windup: the integral stops growing while the output is at a limit
  (anti_windup=True). With anti_windup=False the integral winds up, which is
  useful to show what windup looks like.
- Disabled: output goes to out_min and the integral resets, unless
  run_while_disabled is True (the "PID left running with the fan off" case).
- Optional output rate limit, a separate block after the PID like a ramp
  microblock: rate_up / rate_down in % per second (0 = none). The PID's own
  integral keeps working on its unramped output, as it would in the program.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class MockPid:
    kp: float = 20.0
    ti_s: float = 60.0
    td_s: float = 0.0
    bias: float = 0.0
    out_min: float = 0.0
    out_max: float = 100.0
    interval_s: float = 1.0
    reverse: bool = True
    anti_windup: bool = True
    run_while_disabled: bool = False
    rate_up: float = 0.0             # % per s, 0 = no limit
    rate_down: float = 0.0

    out: float = 0.0
    ramped: float = 0.0              # output after the rate limit (what is written)
    integral: float = 0.0
    _last_err: float | None = None
    _timer: float = 0.0

    def reset(self) -> None:
        self.out, self.integral, self._last_err, self._timer = self.out_min, 0.0, None, 0.0
        self.ramped = self.out_min

    def _ramp(self, dt: float) -> float:
        target = self.out
        if self.rate_up > 0 and target > self.ramped:
            target = min(target, self.ramped + self.rate_up * dt)
        if self.rate_down > 0 and target < self.ramped:
            target = max(target, self.ramped - self.rate_down * dt)
        self.ramped = target
        return target

    def step(self, h: float, pv: float, sp: float, enabled: bool = True) -> float:
        self._timer -= h
        if self._timer > 1e-9:
            return self.ramped if (self.rate_up or self.rate_down) else self.out
        self._timer += self.interval_s
        if not enabled and not self.run_while_disabled:
            self.reset()
            self._timer = self.interval_s
            return self.out
        dt = self.interval_s
        err = (sp - pv) if self.reverse else (pv - sp)
        deriv = 0.0 if self._last_err is None or self.td_s <= 0 else (err - self._last_err) / dt
        self._last_err = err
        new_int = self.integral + (err * dt / self.ti_s if self.ti_s > 0 else 0.0)
        raw = self.bias + self.kp * (err + new_int + self.td_s * deriv)
        out = max(self.out_min, min(self.out_max, raw))
        if not self.anti_windup or out == raw or (raw > self.out_max and err < 0) or (raw < self.out_min and err > 0):
            self.integral = new_int
        self.out = out
        if self.rate_up or self.rate_down:
            return self._ramp(dt)
        self.ramped = out
        return out
