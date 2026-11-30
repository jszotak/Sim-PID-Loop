# Copied from jason21psu-star/building_simulator @ 5dae180 (hvacsim/mockalc.py), trimmed to
# MockController; thermostat and AHU / plant demo logic removed, PidDemoLogic added.
"""
A stand-in for the trainee's controller.

It has the objects the real controller program will have (inputs placed
Out_Of_Service, found by object name) and, in demo mode, a PID block that
reads duct_static and writes the simulator's fan start and speed command
over BACnet, like a network output microblock.

Used by `python -m pidsim <config> --demo` (in-process, no network needed)
and by the tests.
"""

from __future__ import annotations

import asyncio
from typing import Any, Dict, List, Optional

from bacpypes3.apdu import ErrorRejectAbortNack
from bacpypes3.app import Application
from bacpypes3.basetypes import BinaryPV, EngineeringUnits
from bacpypes3.local.analog import AnalogInputObject, AnalogValueObject
from bacpypes3.local.binary import BinaryInputObject, BinaryValueObject
from bacpypes3.local.oos import OutOfService
from bacpypes3.pdu import Address
from bacpypes3.primitivedata import ObjectIdentifier, Real

from .bacnet_io import _device, describe_error, objid_text, parse_objid
from .mockpid import MockPid


class OOSAnalogInput(OutOfService, AnalogInputObject):
    """Present_Value writable only while Out_Of_Service (like a real controller input)."""


class OOSBinaryInput(OutOfService, BinaryInputObject):
    pass


class MockController:
    def __init__(self, device_instance: int, port, name: str = "ALC-MOCK"):
        self.device_instance = int(device_instance)
        self.app = Application.from_object_list([_device(device_instance, name, modelName="Mock ALC controller"), port])
        self.outputs: List[Dict[str, Any]] = []
        self.logics: List[Any] = []
        self.period = 1.0              # s between logic executions (the PID interval in demo mode)
        self._next_av = 100

    # ----- objects ------------------------------------------------------

    def add_point(self, object_name: str, objid: Optional[str], units: str = "noUnits") -> None:
        """Create an object; a missing or already-used object id gets the next free instance."""
        if object_name in self.app.objectName:
            return
        oid = parse_objid(objid or "analog-value,1000")
        kind = str(oid[0])
        inst = oid[1]
        while (oid[0], inst) in self.app.objectIdentifier or ObjectIdentifier(f"{kind},{inst}") in self.app.objectIdentifier:
            inst += 1
        oid = ObjectIdentifier(f"{kind},{inst}")
        common = dict(objectIdentifier=oid, objectName=object_name, statusFlags=[0, 0, 0, 0])
        if kind == "analog-input":
            obj = OOSAnalogInput(presentValue=Real(0.0), units=EngineeringUnits(units), outOfService=True,
                                 covIncrement=Real(0.1), **common)
        elif kind == "analog-value":
            obj = AnalogValueObject(presentValue=Real(0.0), units=EngineeringUnits(units), outOfService=False,
                                    covIncrement=Real(0.1), **common)
        elif kind == "binary-input":
            obj = OOSBinaryInput(presentValue=BinaryPV.inactive, outOfService=True, polarity="normal", **common)
        elif kind == "binary-value":
            obj = BinaryValueObject(presentValue=BinaryPV.inactive, outOfService=False, **common)
        else:
            raise ValueError(f"mock controller cannot create {kind}")
        self.app.add_object(obj)

    def add_network_output(self, device: int, objid: str, value: Any, priority: int = 10, label: str = "",
                           every: int = 10) -> None:
        """A fixed network output to a simulator (demo): rewritten every `every` s (default 10)."""
        self.outputs.append({"device": device, "object": objid, "value": value, "priority": priority,
                             "label": label, "address": None, "status": "", "every": max(1, int(every))})

    def value(self, object_name: str) -> Any:
        obj = self.app.objectName.get(object_name)
        if obj is None:
            return None
        pv = obj.presentValue
        return (pv == BinaryPV.active) if isinstance(pv, BinaryPV) else round(float(pv), 2)

    # ----- logic --------------------------------------------------------

    async def _network_outputs(self, tick: int = 0) -> None:
        for o in self.outputs:
            if tick % o.get("every", 10):
                continue
            try:
                if o["address"] is None:
                    i_ams = await self.app.who_is(o["device"], o["device"], timeout=3)
                    if not i_ams:
                        o["status"] = f"device {o['device']} not found"
                        continue
                    o["address"] = str(i_ams[0].pduSource)
                oid = parse_objid(o["object"])
                v = o["value"]
                pv = (BinaryPV.active if v else BinaryPV.inactive) if str(oid[0]).startswith("binary") else Real(float(v))
                await self.app.write_property(Address(o["address"]), oid, "present-value", pv, priority=o["priority"])
                o["status"] = f"wrote {v} @ {o['priority']}"
            except (Exception, ErrorRejectAbortNack) as err:
                o["status"] = f"failed: {describe_error(err)}"
                o["address"] = None

    async def run(self) -> None:
        tick = 0
        while True:
            await asyncio.sleep(self.period)
            if self.outputs:
                await self._network_outputs(tick)
            for logic in self.logics:
                await logic.tick()
            tick += 1

    def snapshot(self) -> Dict[str, Any]:
        points = []
        for name, obj in self.app.objectName.items():
            if str(obj.objectIdentifier[0]) in ("device", "network-port"):
                continue
            points.append({"name": name, "object": objid_text(obj.objectIdentifier), "value": self.value(name),
                           "out_of_service": bool(getattr(obj, "outOfService", False))})
        return {
            "device_instance": self.device_instance,
            "points": points,
            "outputs": [{"label": o["label"], "object": o["object"], "value": o["value"], "status": o["status"]}
                        for o in self.outputs],
            "logics": [{"label": lg.label, "status": lg.status} for lg in self.logics],
        }


class PidDemoLogic:
    """
    Demo mode only: a PID on duct static, executed every interval_s, writing the
    simulator's fan start (BO-1), speed command (AO-1) and setpoint (AV-1).
    The trainee's real controller replaces all of this.
    """

    def __init__(self, mock: "MockController", device: int, setpoint: float = 1.5, pid: Optional[MockPid] = None,
                 pv_object: str = "duct_static", status_object: str = "sf_status",
                 start_object: str = "binary-output,1", speed_object: str = "analog-output,1",
                 sp_object: Optional[str] = "analog-value,1", priority: int = 10, label: str = "PID"):
        self.mock, self.device, self.setpoint, self.label = mock, device, setpoint, label
        self.pid = pid or MockPid(kp=60.0, ti_s=30.0, interval_s=1.0)
        self.pv_object, self.status_object = pv_object, status_object
        self.start_object, self.speed_object, self.sp_object = start_object, speed_object, sp_object
        self.priority = priority
        self.address: Optional[str] = None
        self.status = ""

    async def tick(self) -> None:
        m = self.mock
        if self.address is None:
            i_ams = await m.app.who_is(self.device, self.device, timeout=3)
            if not i_ams:
                self.status = f"simulator device {self.device} not found"
                return
            self.address = str(i_ams[0].pduSource)
        pv = m.value(self.pv_object) or 0.0
        proven = bool(m.value(self.status_object))
        out = self.pid.step(self.pid.interval_s, pv, self.setpoint, enabled=proven)
        writes = [(self.start_object, BinaryPV.active)]
        if self.sp_object:
            writes.append((self.sp_object, Real(self.setpoint)))
        writes.append((self.speed_object, Real(round(out, 2))))
        try:
            for obj, val in writes:
                await m.app.write_property(Address(self.address), obj, "present-value", val, priority=self.priority)
        except (Exception, ErrorRejectAbortNack) as err:
            self.status = f"write failed: {describe_error(err)}"
            self.address = None
            return
        self.status = f"static {pv:.2f} in. (SP {self.setpoint:.2f}) -> fan {out:.1f} %"
