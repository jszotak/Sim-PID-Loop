"""
Web page for the bench: live trend, VAV box strip, tuning scores and instructor
controls. Pattern from building_simulator's hvacsim/web.py (aiohttp, JSON API,
one static page); the routes are this simulator's own.

    GET  /                          the page
    GET  /api/state?unit=           unit state (signals, inputs, faults, params, boxes, controller link)
    GET  /api/trend?unit=&since=N   trend samples after sequence N
    GET  /api/trend.csv?unit=       the whole trend buffer as CSV
    GET  /api/scores?unit=&sp=      tuning scores since the latest mark
    GET  /api/scenarios?unit=       scenario files next to the unit's scenario
    GET  /api/runs?unit=            saved runs (for overlay)
    POST /api/reset    {scenario?}  reset the physics (optionally to another scenario)
    POST /api/pause    {paused}
    POST /api/mark     {label?}     start scoring from now
    POST /api/fault    {name, active, value?}
    POST /api/param    {name, value}
    POST /api/action   {name, value?}   e.g. {name: "box_sp", value: {box: "VAV-3", cfm: 1200}} (cfm null = follow demand)
    POST /api/runs     {name?}      save the run since the latest mark
    POST /api/runs/clear
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Dict

import yaml
from aiohttp import web

log = logging.getLogger("pidsim.web")
STATIC = Path(__file__).resolve().parent / "static"


def scenario_files(unit) -> Dict[str, Dict[str, str]]:
    """Scenario YAMLs in the folder of the unit's current scenario: {file name: {title, description}}."""
    folder = Path(unit.scenario_path).resolve().parent
    out = {}
    for p in sorted(folder.glob("*.yaml")):
        try:
            cfg = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        except yaml.YAMLError:
            continue
        if not isinstance(cfg, dict) or "scenario" not in cfg:
            continue
        out[p.name] = {"title": str(cfg.get("title", p.stem)), "description": str(cfg.get("description", "")).strip(),
                       "path": str(p)}
    return out


def make_app(host) -> web.Application:
    routes = web.RouteTableDef()

    def unit_of(src) -> Any:
        name = src.get("unit") if hasattr(src, "get") else None
        try:
            return host.unit(name)
        except KeyError:
            raise web.HTTPNotFound(text=f"no unit {name!r}")

    async def body(req) -> Dict[str, Any]:
        try:
            data = await req.json()
        except Exception:
            raise web.HTTPBadRequest(text="expected a JSON body")
        if not isinstance(data, dict):
            raise web.HTTPBadRequest(text="expected a JSON object")
        return data

    def bad(err: Exception) -> web.Response:
        return web.json_response({"ok": False, "error": str(err)}, status=400)

    @routes.get("/")
    async def index(_req):
        return web.FileResponse(STATIC / "index.html")

    @routes.get("/api/state")
    async def state(req):
        u = unit_of(req.query)
        return web.json_response({"host": host.host_state(), **u.state()})

    @routes.get("/api/trend")
    async def trend(req):
        u = unit_of(req.query)
        try:
            since = int(req.query.get("since", "0"))
        except ValueError:
            since = 0
        if since > u.trend.seq:          # the trend was cleared (reset): start over
            since = 0
        return web.json_response({"seq": u.trend.seq, "samples": u.trend.since(since),
                                  "mark": {"t": u.trend.mark_t, "label": u.trend.mark_label}})

    @routes.get("/api/trend.csv")
    async def trend_csv(req):
        u = unit_of(req.query)
        return web.Response(text=u.trend.csv_text(), content_type="text/csv",
                            headers={"Content-Disposition": f'attachment; filename="{u.name}-trend.csv"'})

    @routes.get("/api/scores")
    async def scores(req):
        u = unit_of(req.query)
        sp = req.query.get("sp")
        try:
            sp_val = float(sp) if sp not in (None, "") else None
        except ValueError:
            sp_val = None
        return web.json_response(u.trend.scores(sp_val))

    @routes.get("/api/scenarios")
    async def scenarios(req):
        u = unit_of(req.query)
        files = scenario_files(u)
        current = Path(u.scenario_path).name
        return web.json_response({"current": current,
                                  "scenarios": [{"file": k, "title": v["title"], "description": v["description"]}
                                                for k, v in files.items()]})

    @routes.get("/api/runs")
    async def runs(req):
        u = unit_of(req.query)
        return web.json_response({"runs": u.trend.saved})

    @routes.post("/api/runs")
    async def save_run(req):
        data = await body(req)
        u = unit_of(data)
        run = u.trend.save_run(str(data.get("name") or "").strip()[:40])
        u.event(f"saved run '{run['name']}' ({len(run['samples'])} samples since {run['mark']})")
        return web.json_response({"ok": True, "name": run["name"]})

    @routes.post("/api/runs/clear")
    async def clear_runs(req):
        data = await body(req)
        unit_of(data).trend.saved.clear()
        return web.json_response({"ok": True})

    @routes.post("/api/reset")
    async def reset(req):
        data = await body(req)
        u = unit_of(data)
        path = None
        if data.get("scenario"):
            files = scenario_files(u)
            if data["scenario"] not in files:
                return bad(ValueError(f"unknown scenario {data['scenario']!r}"))
            path = files[data["scenario"]]["path"]
        try:
            u.reload(path)
        except Exception as err:
            return bad(err)
        return web.json_response({"ok": True})

    @routes.post("/api/pause")
    async def pause(req):
        data = await body(req)
        host.paused = bool(data.get("paused"))
        return web.json_response({"ok": True, "paused": host.paused})

    @routes.post("/api/mark")
    async def mark(req):
        data = await body(req)
        u = unit_of(data)
        u.trend.mark(u.model.sim_time, str(data.get("label") or "manual mark")[:60])
        return web.json_response({"ok": True})

    @routes.post("/api/fault")
    async def fault(req):
        data = await body(req)
        u = unit_of(data)
        try:
            value = data.get("value")
            u.model.set_fault(str(data["name"]), bool(data.get("active")),
                              None if value in (None, "") else float(value))
        except (KeyError, ValueError, TypeError) as err:
            return bad(err)
        label = next((f.label for f in u.model.FAULTS if f.name == data["name"]), data["name"])
        text = f"fault {'ON' if data.get('active') else 'cleared'}: {label}"
        if value not in (None, "") and data.get("active"):
            text += f" ({value})"
        u.event(text)
        u.trend.mark(u.model.sim_time, text)
        return web.json_response({"ok": True})

    @routes.post("/api/param")
    async def param(req):
        data = await body(req)
        u = unit_of(data)
        try:
            u.model.set_param(str(data["name"]), data["value"])
        except (KeyError, ValueError, TypeError) as err:
            return bad(err)
        u.event(f"{data['name']} = {u.model.p[data['name']]}")
        if data["name"] in u.model.CONDITIONS:
            u.trend.mark(u.model.sim_time, f"{data['name']} = {u.model.p[data['name']]}")
        return web.json_response({"ok": True})

    @routes.post("/api/action")
    async def action(req):
        data = await body(req)
        u = unit_of(data)
        try:
            u.model.apply_event(str(data["name"]), data.get("value"))
        except (KeyError, ValueError, TypeError) as err:
            return bad(err)
        if data["name"] == "box_sp" and isinstance(data.get("value"), dict):
            v = data["value"]
            cfm = v.get("cfm")
            u.trend.mark(u.model.sim_time, f"{v.get('box')} setpoint " + ("follows demand" if cfm in (None, "") else f"{float(cfm):.0f} cfm"))
        elif data["name"] != "hs_reset":
            u.trend.mark(u.model.sim_time, f"{data['name']} {data.get('value', '')}".strip())
        return web.json_response({"ok": True})

    app = web.Application()
    app.add_routes(routes)
    return app


async def start_web(host, bind: str, port: int) -> web.AppRunner:
    runner = web.AppRunner(make_app(host))
    await runner.setup()
    site = web.TCPSite(runner, bind, port)
    await site.start()
    return runner
