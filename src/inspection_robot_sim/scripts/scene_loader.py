"""Shared MuJoCo scene assembly for the inspection robot."""

from pathlib import Path
from xml.etree import ElementTree as ET


def package_paths():
    sim = Path(__file__).resolve().parents[1]
    if (sim / "worlds").is_dir():
        return sim, sim.parent / "inspection_robot_description"

    from ament_index_python.packages import get_package_share_path

    return (get_package_share_path("inspection_robot_sim"),
            get_package_share_path("inspection_robot_description"))


def scene_xml():
    sim, description = package_paths()
    scene = ET.Element("mujoco", model="inspection_robot_room")
    for part in (sim / "worlds" / "inspection_room.xml", description / "mjcf" / "robot.xml"):
        ET.SubElement(scene, "include", file=str(part))
    return ET.tostring(scene, encoding="unicode")
