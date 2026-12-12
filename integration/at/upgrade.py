"""Upgrade only the two unmodified state machines shipped with the first AT example."""

import fcntl
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile


HERE = Path(__file__).resolve().parent
# Digests of the original state machines without any host-specific ROS indexes
ORIGINAL = {
    "machine_inspection_single": "e79739738c8ecf55f29074f66984b86e1f8c5f655955fa074c3dc1ece14ee345",
    "machine_inspection_double": "b35b7612fc0c49f075f0702e3da8511426a4d287a5ebef1225a27c116a46b4a6",
}


def upgrade(directory):
    path = directory / "robot.json"
    template = json.loads((HERE / "robot-profile/robot.json").read_bytes())
    with (directory / ".robot.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        data = path.read_bytes()
        local = json.loads(data)
        if local["robot_id"] != template["robot_id"] or local["format"] != template["format"]:
            raise ValueError("当前工程与巡检模板不匹配")
        old, new = local["documents"], template["documents"]
        routes = {sm["id"]: sm for sm in old["state_machine"] if sm["id"] in ORIGINAL}
        drafts = {tree["id"] for tree in old.get("tree_draft", [])}
        linked = {key: {state.get("do") for state in route["document"]["states"]}
                  for key, route in routes.items()}
        if len(routes) == len(ORIGINAL) and all(
            key.replace("machine_", "draft_") in (drafts & refs) for key, refs in linked.items()
        ):
            return None
        fingerprints = {k: hashlib.sha256(json.dumps(v, sort_keys=True).encode()).hexdigest()
                        for k, v in routes.items()}
        if fingerprints != ORIGINAL or drafts.intersection(tree["id"] for tree in new["tree_draft"]):
            raise ValueError("检测到自定义流程或行为树，原工程未改动，请对照模板手动合并")
        replacements = {sm["id"]: sm for sm in new["state_machine"]}
        old["state_machine"] = [replacements.get(sm["id"], sm) for sm in old["state_machine"]]
        old.setdefault("tree_draft", []).extend(new["tree_draft"])
        backup = directory / "robot.before-behavior-tree.json"
        with backup.open("xb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        stream = NamedTemporaryFile(dir=directory, delete=False)
        temp = Path(stream.name)
        try:
            with stream:
                stream.write((json.dumps(local, ensure_ascii=False, indent=2) + "\n").encode())
                stream.flush()
                os.fsync(stream.fileno())
            temp.chmod(path.stat().st_mode & 0o777)
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)
        return backup


if __name__ == "__main__":
    try:
        backup = upgrade(HERE / "local")
    except (OSError, ValueError, KeyError) as exc:
        raise SystemExit(f"无法迁移本地巡检工程，{exc}") from exc
    print(f"已迁移两条路线，原工程备份在 {backup}" if backup else "工程已使用行为树")
