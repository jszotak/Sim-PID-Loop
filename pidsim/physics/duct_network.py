"""
Supply duct between the fan discharge and the VAV boxes.

The rest of the physics asks the duct one thing: given the static at the fan
discharge, how much air leaves through the boxes, and what static does each
box tap (and the static sensor) see? That is the DuctNetwork interface.

v1, TrunkWithTaps: one trunk from the fan to the far end. Each box taps the
trunk at its trunk_position (0 = fan, 1 = far end) through its own branch.
A trunk segment carries the air for every tap downstream of it, so its loss
is k * length * Q_segment^2. k is set so that, with every box at its maximum
flow, the loss from the fan to the static sensor is loss_to_sensor_in.

v2 (later): a duct layout with lengths, sizes and fittings, solved as a tree.
It implements the same interface, so the boxes, fan, sensor and scenarios
don't change.
"""

from __future__ import annotations

import math
from typing import Dict, List, Sequence

from .vav_box import VavBox


class DuctNetwork:
    """Interface every duct model implements."""

    boxes: List[VavBox]

    def outflow(self, p_dis: float) -> float:
        """Total cfm leaving the duct for a discharge static (boxes held where they are)."""
        raise NotImplementedError

    def commit(self, p_dis: float) -> None:
        """Settle every box at this discharge static (records flows and pressures)."""
        raise NotImplementedError

    def static_at(self, position: float) -> float:
        """Static at a trunk position after commit()."""
        raise NotImplementedError


class TrunkWithTaps(DuctNetwork):
    INNER_ITER = 4

    def __init__(self, boxes: Sequence[VavBox], loss_to_sensor_in: float = 1.0,
                 sensor_position: float = 0.67, leak_cfm_at_1in: float = 0.0):
        if not boxes:
            raise ValueError("the duct needs at least one VAV box")
        self.boxes = sorted(boxes, key=lambda b: b.trunk_position)
        self.sensor_position = sensor_position
        self.loss_to_sensor_in = loss_to_sensor_in
        self.leak_cfm_at_1in = leak_cfm_at_1in      # fault: duct leak near the fan
        # tap positions (boxes and sensor), sorted, with segment lengths
        self.positions = sorted({0.0, sensor_position, *[b.trunk_position for b in self.boxes]})
        # for each position: segment length from the previous position, and the first box index
        # at or beyond it (boxes are sorted, so the segment carries boxes[first:])
        self._segs = []
        prev = 0.0
        for x in self.positions:
            first = next((i for i, b in enumerate(self.boxes) if b.trunk_position >= x), len(self.boxes))
            self._segs.append((x, x - prev, first))
            prev = x
        self._tap_index = [self.positions.index(b.trunk_position) for b in self.boxes]
        self.k = 1.0
        self.k = self._calibrate()
        self._q_box: List[float] = [0.0] * len(self.boxes)
        self._p: Dict[float, float] = {x: 0.0 for x in self.positions}

    # ----- pressures along the trunk ----------------------------------------

    def _pressures(self, p_dis: float, q_box: Sequence[float]) -> Dict[float, float]:
        """Static at every tap position for the given box flows."""
        p = {}
        tail = [0.0] * (len(q_box) + 1)            # tail[i] = sum of q_box[i:]
        for i in range(len(q_box) - 1, -1, -1):
            tail[i] = tail[i + 1] + q_box[i]
        pressure = p_dis
        k = self.k
        for x, length, first in self._segs:
            if length > 0:
                q_seg = tail[first]
                pressure -= k * length * q_seg * q_seg
            p[x] = pressure
        return p

    def _calibrate(self) -> float:
        q_max = [b.box_max_cfm for b in self.boxes]
        loss = 0.0 - self._pressures(0.0, q_max)[self.sensor_position]     # loss with k = 1
        return self.loss_to_sensor_in / loss if loss > 0 else 0.0

    def _solve(self, p_dis: float) -> List[float]:
        q = list(self._q_box)
        r = [b.resistance() for b in self.boxes]
        for it in range(self.INNER_ITER):
            p = self._pressures(p_dis, q)
            new = [math.sqrt(p[b.trunk_position] / ri) if p[b.trunk_position] > 0 and ri != math.inf else 0.0
                   for b, ri in zip(self.boxes, r)]
            q = [0.5 * (a + b) for a, b in zip(q, new)] if it else new      # damp after the first pass
        self._q_box = q
        return q

    # ----- interface ----------------------------------------------------------

    def leak(self, p_dis: float) -> float:
        return self.leak_cfm_at_1in * math.sqrt(max(0.0, p_dis))

    def outflow(self, p_dis: float) -> float:
        if p_dis <= 0.0:
            return 0.0
        return sum(self._solve(p_dis)) + self.leak(p_dis)

    def commit(self, p_dis: float) -> None:
        q = self._solve(max(0.0, p_dis)) if p_dis > 0 else [0.0] * len(self.boxes)
        self._p = self._pressures(max(0.0, p_dis), q)
        for b in self.boxes:
            b.settle(self._p[b.trunk_position] if p_dis > 0 else 0.0)

    def static_at(self, position: float) -> float:
        if position in self._p:
            return self._p[position]
        xs = sorted(self._p)
        lo = max([x for x in xs if x <= position], default=xs[0])
        hi = min([x for x in xs if x >= position], default=xs[-1])
        if hi == lo:
            return self._p[lo]
        t = (position - lo) / (hi - lo)
        return self._p[lo] + t * (self._p[hi] - self._p[lo])
