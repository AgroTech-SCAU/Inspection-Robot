"""Shared MuJoCo scene assembly for the inspection robot"""

from pathlib import Path
from xml.etree import ElementTree as ET


FW_MINI_WHEELS = ("front_left", "front_right", "rear_left", "rear_right")


def package_paths():
    sim = Path(__file__).resolve().parents[1]
    if (sim / "worlds").is_dir():
        return sim, sim.parent / "inspection_robot_description"

    from ament_index_python.packages import get_package_share_path

    return (get_package_share_path("inspection_robot_sim"),
            get_package_share_path("inspection_robot_description"))


def vendor_chassis(mjcf, meshes):
    chassis = ET.parse(mjcf / "chassis.xml").getroot()
    for part in (*chassis.iter("include"), *chassis.iter("mesh")):
        file = part.get("file")
        if file:
            part.set("file", str((mjcf / file).resolve()))

    asset = chassis.find("asset")
    base = chassis.find("worldbody/body[@name='base_link']")
    for name in ("chassis_lower_shell", "chassis_top_cover",
                 *(f"{wheel}_tire" for wheel in FW_MINI_WHEELS)):
        proxy = base.find(f".//geom[@name='{name}']")
        # Keep the physical collision shape and tyre radius behind the vendor visual.
        proxy.set("group", "3")
        proxy.set("rgba", "0 0 0 0")
        proxy.set("material", "")

    for part in ("body", *FW_MINI_WHEELS):
        mesh = f"fw_mini_vendor_{part}"
        ET.SubElement(asset, "mesh", name=mesh, file=str(meshes / f"{part}.stl"))
        body = base if part == "body" else base.find(f".//body[@name='{part}_wheel']")
        material = "chassis_cover" if part == "body" else "tire"
        ET.SubElement(body, "geom", name=mesh, type="mesh", mesh=mesh,
                      material=material, group="2", contype="0", conaffinity="0", mass="0")
    return chassis


def scene_xml():
    sim, description = package_paths()
    scene = ET.Element("mujoco", model="inspection_robot_room")
    ET.SubElement(scene, "include", file=str(sim / "worlds" / "inspection_room.xml"))
    mjcf = description / "mjcf"
    robot_path = mjcf / "robot.xml"
    vendor = description / "meshes" / "chassis" / "fw_mini_vendor"
    if all((vendor / f"{part}.stl").is_file() for part in ("body", *FW_MINI_WHEELS)):
        # Expand just the chassis include to mount the five imported visuals.
        for part in ET.parse(robot_path).getroot():
            file = part.get("file")
            if part.tag == "include" and file == "chassis.xml":
                scene.extend(vendor_chassis(mjcf, vendor))
            else:
                if part.tag == "include":
                    part.set("file", str(mjcf / file))
                scene.append(part)
    else:
        ET.SubElement(scene, "include", file=str(robot_path))
    return ET.tostring(scene, encoding="unicode")
