"""Structural checks for the Studio example without a ROS or AT installation."""

import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from integration.at.upgrade import HERE, upgrade


class InspectionProfile(unittest.TestCase):
    def setUp(self):
        self.profile = json.loads((HERE / "robot-profile/robot.json").read_bytes())
        self.docs = self.profile["documents"]

    def test_states_manage_outcomes_and_actions_belong_to_trees(self):
        drafts = {d["id"]: d["document"] for d in self.docs["tree_draft"]}
        self.assertEqual(set(drafts), {"draft_inspection_single", "draft_inspection_double"})
        self.assertEqual(len(self.docs["state_machine"]), 2)
        for route in self.docs["state_machine"]:
            machine = route["document"]
            states = {s["id"]: s for s in machine["states"]}
            self.assertEqual(set(states), {"root", "running", "done", "failed", "partial"})
            calls = [(s["id"], phase, s[phase]) for s in states.values()
                     for phase in ("entry", "do", "exit") if phase in s]
            draft = route["id"].replace("machine_", "draft_")
            self.assertEqual(calls, [("running", "do", draft)])
            self.assertEqual({s["target"] for s in machine["transitions"] if s["event"] == "failed"}, {"failed"})
            self.assertEqual(states["done"]["outcome"], "success")
            for key in ("failed", "partial"):
                self.assertEqual(states[key]["outcome"], "failure")
            tree = drafts[draft]
            main = tree["trees"][tree["main_tree_id"]]
            nodes = main["nodes"]
            root = nodes[main["root_id"]]
            self.assertEqual(root["registration_id"], "Sequence")
            names = ["group_a", "group_b"] if draft.endswith("_double") else ["group_a"]
            self.assertEqual(nodes["prepare"]["ports"]["stations"]["value"], names)
            actions = [nodes[node] for node in root["children"]]
            self.assertEqual([a["registration_id"] for a in actions],
                             ["RosTask_ros_inspect_prepare"] + ["SubTree"] * len(names)
                             + ["RosTask_ros_inspect_home", "RosTask_ros_inspect_finish"])
            for call, name in zip(actions[1:-2], names):
                self.assertEqual(call["attributes"]["ID"], "Station")
                self.assertEqual(call["ports"]["station"]["value"], name)
                self.assertEqual(call["ports"]["run_id"]["key"], "run_id")
            station = tree["trees"]["Station"]
            steps = station["nodes"]
            sequence = steps[station["root_id"]]
            self.assertEqual(sequence["registration_id"], "Sequence")
            self.assertEqual(sequence["children"], ["dock", "inspect", "check_stow"])
            self.assertEqual(steps["check_stow"]["registration_id"], "IsTrue")
            self.assertEqual(steps["inspect"]["ports"]["out_arm_stowed"]["key"],
                             steps["check_stow"]["ports"]["value"]["key"])
            self.assertEqual(set(main["ports"]), set(machine["variable_contracts"]))

    def test_upgrade_leaves_existing_tree_or_edited_route_alone(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "robot.json"
            path.write_text(json.dumps(self.profile))
            self.assertIsNone(upgrade(path.parent))
            edited = copy.deepcopy(self.profile)
            edited["documents"].pop("tree_draft")
            edited["documents"]["state_machine"][0]["name"] = "已编辑的路线"
            path.write_text(json.dumps(edited))
            with self.assertRaises(ValueError):
                upgrade(path.parent)
            self.assertEqual(json.loads(path.read_bytes()), edited)
            self.assertFalse((path.parent / "robot.before-behavior-tree.json").exists())
