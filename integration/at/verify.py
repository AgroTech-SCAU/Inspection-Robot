"""Verify the shipped Studio project without touching operator settings or records"""

import argparse
import asyncio
from base64 import b64decode
from contextlib import asynccontextmanager, nullcontext
import json
import os
from pathlib import Path
import secrets
import shutil
import socket
import tempfile
import time

import httpx
import uvicorn
import yaml

import agro_runtime
from agro_runtime.api import create_app
from agro_runtime.runtime import Runtime


HERE = Path(__file__).resolve().parent
ROBOT = HERE.parents[1]
STUDIO = Path(agro_runtime.__file__).resolve().parents[2]
MACHINES = {"single": "machine_inspection_single", "double": "machine_inspection_double"}


def check(condition, detail):
    if not condition:
        raise AssertionError(detail)


def sandbox(root):
    profile = root / "integration/at/robot-profile"
    shutil.copytree(HERE / "robot-profile", profile, ignore=shutil.ignore_patterns("records"))
    for name in ("src", "install", ".venv"):
        (root / name).symlink_to(ROBOT / name, target_is_directory=True)
    docs = json.loads((profile / "robot.json").read_text())["documents"]
    action = (ROBOT / "src/inspection_interfaces/action/RunStep.action").read_text()
    check(docs["ros_schema"][0]["definition"] == action, "RunStep.action 与工程快照不一致")
    check(docs["ros_connection"][0]["domain_id"] == 93, "检查仅适用于本机仿真域 93")
    check([module["executable"] for module in docs["subsystem_module"]] ==
          ["inspection_at.launch.py"], "检查仅适用于随附仿真工程")
    return profile


class Verification:
    def __init__(self, client, profile):
        self.client = client
        self.records = profile / "records"
        self.seen = set()

    async def request(self, path, body=None):
        if body is None:
            response = await self.client.get(path)
        else:
            response = await self.client.post(path, json=body)
        check(response.is_success, (path, response.status_code, response.text[:1000]))
        return response.json()

    async def job(self, command, **body):
        result = await self.request("/deployment/" + command, body)
        deadline = time.monotonic() + 180
        while time.monotonic() < deadline:
            job = await self.request("/management/jobs/" + result["management_job_id"])
            if job["phase"] == "completed":
                return
            check(job["phase"] not in {"rolled_back", "failed", "blocked"}, job["error"])
            await asyncio.sleep(0.4)
        raise TimeoutError(command)

    async def offline(self):
        for route, machine in MACHINES.items():
            draft = "draft_inspection_" + route
            tree = await self.request(f"/trees/drafts/{draft}/validate", {})
            check(tree["valid"], tree["diagnostics"])
            result = await self.request(f"/state-machines/{machine}/check", {})
            check(result["valid"] and result["behaviors"] == 1, result)
            plan = await self.request("/deployment/readiness", {"kind": "flow", "reference": machine})
            check(plan["offline_ready"] and len(plan["modules"]) == 1 and len(plan["tasks"]) == 5,
                  plan["design_issues"])
            print(machine, draft, "离线检查通过", flush=True)

    async def execute(self, scenario):
        double = scenario == "double"
        machine = MACHINES["double" if double else "single"]
        await self.job("prepare", kind="flow", reference=machine, confirm_safety=True)
        await self.request(f"/state-machines/{machine}/start", {"mode": "ros_only", "confirm_safety": True})
        previous = None
        injected = False
        deadline = time.monotonic() + (1080 if double else 700)
        while time.monotonic() < deadline:
            state = (await self.request("/state-machines/status"))["session"]
            operations = state["operations"]
            current = operations[-1] if operations else {}
            node = current.get("node_id") if current.get("state") == "RUNNING" else None
            if node and node != previous:
                previous = node
                print(scenario, previous, flush=True)
            if state["status"] in {"SUCCEEDED", "FAILED", "UNKNOWN", "STOPPED", "CANCELED"}:
                break
            if scenario == "missing" and node == "instance_home" and not injected:
                # Only hide an image created in this disposable run
                run = self.records / current["input"]["run_id"]
                check(run.resolve().parent == self.records.resolve(), run)
                image = next((run / "group_a").glob("*_front.png"))
                image.rename(image.with_suffix(".hidden"))
                injected = True
            if scenario == "cancel" and node == "instance_station_a_inspect" and not injected:
                await asyncio.sleep(1.5)
                await self.request("/state-machines/stop", {})
                injected = True
            await asyncio.sleep(0.25)
        else:
            await self.request("/state-machines/stop", {})
            raise TimeoutError(scenario)

        path = "/studio/flow-runs/" + state["id"]
        result = await self.request(path)
        ops = result["operations"]
        check(ops and all(op["stop_state"] == "CONFIRMED" for op in ops),
              [(op["state"], op["stop_state"], op["error"]) for op in ops])
        # On cancellation the root tree has no successful outputs, use the prepare receipt
        run_id = ops[0]["result"]["extensions"]["response"]["run_id"]
        check(run_id and run_id not in self.seen and (self.records / run_id).resolve().parent == self.records.resolve(), run_id)
        self.seen.add(run_id)
        check(all(op["result"]["extensions"]["response"]["run_id"] == run_id for op in ops), run_id)
        check(len(result["behaviors"]) == 1, result["behaviors"])
        behavior = result["behaviors"][0]
        check(behavior["state_id"] == "running" and behavior["phase"] == "do", behavior)
        task_id = behavior["task_run_id"]
        tree = await self.request("/tasks/" + task_id)
        check(tree["stop_confirmed"] and tree["control_group"] == state["id"], tree.get("error"))
        check(all(op["task_run_id"] == task_id for op in ops), task_id)
        expected = ["instance_prepare", "instance_station_a_dock", "instance_station_a_inspect"]
        if double:
            expected += ["instance_station_b_dock", "instance_station_b_inspect"]
        if scenario != "cancel":
            expected += ["instance_home", "instance_finish"]
            check(tree["state"] == "SUCCEEDED" and result["variables"]["run_id"] == run_id, tree["state"])
            checked = [e["path"] for e in tree["node_events"]
                       if e["state"] == "SUCCESS" and e["editor_id"] == "check_stow"]
            check(checked == ["station_a/check_stow"] + (["station_b/check_stow"] if double else []), checked)
        else:
            check(tree["state"] == "CANCELED" and result["variables"]["run_id"] is None, tree["state"])
        steps = [op["node_id"] for op in ops]
        check(steps == expected, (steps, result["error"]))
        manifest = yaml.safe_load((self.records / run_id / "manifest.yaml").read_text())
        check(manifest["run_id"] == run_id and manifest["stopped"] and manifest["arm_stowed"], manifest)
        if scenario == "cancel":
            check(injected and state["status"] in {"STOPPED", "CANCELED"}
                  and ops[-1]["state"] == "CANCELED" and not manifest["return_home"], state["status"])
        elif scenario == "missing":
            check(injected and state["status"] == "FAILED" and state["active"] == "partial"
                  and manifest["missing_views"] == ["group_a/front"] and manifest["return_home"]
                  and not manifest["complete"] and manifest["captured_count"] == 2, manifest)
        else:
            check(state["status"] == "SUCCEEDED" and state["active"] == "done"
                  and manifest["return_home"] and manifest["complete"]
                  and manifest["captured_count"] == (6 if double else 3), manifest)
        evidence = await self.request(path + "/artifacts")
        check(len(evidence["groups"]) == (2 if double else 1), evidence)
        images = set()
        for group in evidence["groups"]:
            check({item["label"] for item in group["items"]} == {"右视", "正视", "左视"}, group)
            for item in group["items"]:
                if item["available"]:
                    image = await self.request(path + "/artifacts/" + item["id"])
                    data = b64decode(image["image"].split(",", 1)[1], validate=True)
                    check(data.startswith(b"\x89PNG\r\n\x1a\n") and len(item["metadata"]) == 5, item)
                    images.add(item["id"])
        check(len(images) == manifest["captured_count"], evidence)
        print(scenario, state["status"], run_id, len(images), "张可预览", flush=True)


@asynccontextmanager
async def serve_engine(app, listener):
    # Only the C++ behavior tree worker needs a real HTTP endpoint
    if listener is None:
        yield
        return
    server = uvicorn.Server(uvicorn.Config(app, lifespan="off", access_log=False, log_level="warning"))
    worker = asyncio.create_task(server.serve(sockets=[listener]))
    try:
        while not server.started:
            if worker.done():
                await worker
                raise RuntimeError("本机行为树服务未启动")
            await asyncio.sleep(0.02)
        yield
    finally:
        server.should_exit = True
        await worker


async def verify(root, scenarios):
    profile = sandbox(root)
    token = secrets.token_hex()
    install = Path(os.getenv("AGRO_INSTALL_DIR", STUDIO / ".install"))
    with socket.socket() if scenarios else nullcontext() as listener:
        endpoint = None
        if listener is not None:
            listener.bind(("127.0.0.1", 0))
            endpoint = f"http://127.0.0.1:{listener.getsockname()[1]}"
        app = create_app(Runtime(STUDIO / "config/system.yaml", root / "state"),
                         session_secret=token, robot_profile=profile, endpoint=endpoint,
                         task_engine=install / "task-engine/agro-bt")
        async with app.router.lifespan_context(app), serve_engine(app, listener), httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url="http://studio",
            headers={"Authorization": "Bearer " + token},
        ) as client:
            test = Verification(client, profile)
            await test.offline()
            if scenarios:
                try:
                    for scenario in scenarios:
                        await test.execute(scenario)
                finally:
                    await test.job("stop")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulate", nargs="+", choices=["single", "double", "missing", "cancel"],
                        help="在本机 ROS 域 93 启动仿真并检查所选工况")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="inspection-at-") as directory:
        asyncio.run(verify(Path(directory), args.simulate))
