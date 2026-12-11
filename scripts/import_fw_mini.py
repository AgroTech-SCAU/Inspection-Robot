#!/usr/bin/env python3
"""Prepare the manufacturer's FW-mini visual meshes for the MuJoCo model."""

import argparse
import hashlib
from pathlib import Path
import struct
from zipfile import BadZipFile, ZipFile


VENDOR_PATH = "Fw-mini导航中间件/02_ros仿真文件/FW-mini-description-ros2"
MESH_SHA256 = "e03e818d87a2c3f34eac097798848c79f1386c371dcc9d56b3290b381e200e7d"
URDF_SHA256 = "81dd97e5472b4be1e32d2ef489f5987e59c806b631d16a91b1011bf9fce7882b"
STL_FACE = struct.Struct("<12fH")
STL_HEADER_BYTES = 84
WHEEL_FACE_COUNT = 1902

# Vendor axes are width, height and length. The front end is at minimum raw Z.
# The original tread centers are 250 mm apart and the axle centers 350 mm apart.
BASE_ORIGIN = (0.179, 0.20, 0.24706614)
WHEEL_ORIGINS = {
    "front_left": (0.054, 0.07, 0.07206614),
    "front_right": (0.304, 0.07, 0.07206614),
    "rear_left": (0.054, 0.07, 0.42206614),
    "rear_right": (0.304, 0.07, 0.42206614),
}


def read_vendor_file(archive, relative_path, expected_digest):
    path = f"{VENDOR_PATH}/{relative_path}"
    # The vendor ZIP stores the path in GBK without the UTF-8 flag.
    name = path if path in archive.namelist() else path.encode("gbk").decode("cp437")
    try:
        content = archive.read(name)
    except KeyError as exc:
        raise ValueError(f"压缩包里缺少 ROS 2 原始文件 {path}") from exc
    digest = hashlib.sha256(content).hexdigest()
    if digest != expected_digest:
        raise ValueError(
            f"{relative_path} 的 SHA-256 为 {digest}，"
            f"当前导入器验证过的 FW-mini 文件应为 {expected_digest}"
        )
    return content


def vertices(face):
    return (face[3:6], face[6:9], face[9:12])


def connected_shells(faces):
    parent = list(range(len(faces)))
    by_vertex = {}

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    for index, face in enumerate(faces):
        for vertex in vertices(face):
            key = tuple(round(coordinate, 6) for coordinate in vertex)
            adjacent = by_vertex.setdefault(key, index)
            parent[root(index)] = root(adjacent)
    groups = {}
    for index, face in enumerate(faces):
        groups.setdefault(root(index), []).append(face)
    return groups.values()


def sim_point(point, origin=(0.0, 0.0, 0.0)):
    x, y, z = point
    return origin[2] - z, origin[0] - x, y - origin[1]


def mesh_bytes(name, faces, origin):
    mesh = bytearray(f"FW-mini {name}".encode("ascii").ljust(80, b"\0"))
    mesh.extend(struct.pack("<I", len(faces)))
    for face in faces:
        normal = sim_point(face[:3])
        first, second, third = [sim_point(vertex, origin) for vertex in vertices(face)]
        mesh.extend(STL_FACE.pack(*normal, *first, *second, *third, face[12]))
    return mesh


def separate_meshes(mesh):
    face_count = struct.unpack_from("<I", mesh, 80)[0]
    payload = memoryview(mesh)[STL_HEADER_BYTES:]
    if len(payload) != face_count * STL_FACE.size:
        raise ValueError("FW-mini.STL 的三角面数与文件长度不一致")
    faces = list(STL_FACE.iter_unpack(payload))
    body = []
    wheels = {}
    for shell in connected_shells(faces):
        if len(shell) != WHEEL_FACE_COUNT:
            body.extend(shell)
            continue
        points = [vertex for face in shell for vertex in vertices(face)]
        middle_x = (min(p[0] for p in points) + max(p[0] for p in points)) / 2
        middle_z = (min(p[2] for p in points) + max(p[2] for p in points)) / 2
        axle = "front" if middle_z < BASE_ORIGIN[2] else "rear"
        side = "left" if middle_x < BASE_ORIGIN[0] else "right"
        name = f"{axle}_{side}"
        if name in wheels:
            raise ValueError(f"FW-mini.STL 的 {name} 车轮有多个候选轮壳")
        wheels[name] = shell
    if wheels.keys() != WHEEL_ORIGINS.keys() or not body:
        raise ValueError("未能从 FW-mini.STL 分离车身和四个车轮")
    meshes = {"body.stl": mesh_bytes("body", body, BASE_ORIGIN)}
    for name, origin in WHEEL_ORIGINS.items():
        meshes[f"{name}.stl"] = mesh_bytes(name, wheels[name], origin)
    return meshes


def main():
    parser = argparse.ArgumentParser(description="从厂商导航中间件导入 FW-mini 官方外观模型")
    parser.add_argument("archive", type=Path, help="厂商发布的 Fw-mini导航中间件.zip")
    args = parser.parse_args()
    destination = (
        Path(__file__).resolve().parents[1]
        / "src/inspection_robot_description/meshes/chassis/fw_mini_vendor"
    )
    try:
        with ZipFile(args.archive) as archive:
            mesh = read_vendor_file(archive, "meshes/FW-mini.STL", MESH_SHA256)
            urdf = read_vendor_file(archive, "urdf/FW-mini.urdf", URDF_SHA256)
        files = {"FW-mini.STL": mesh, "FW-mini.urdf": urdf, **separate_meshes(mesh)}
        destination.mkdir(parents=True, exist_ok=True)
        for name, content in files.items():
            (destination / name).write_bytes(content)
    except (BadZipFile, OSError, ValueError) as exc:
        parser.exit(1, f"FW-mini 模型导入失败：{exc}\n")
    print(f"已导入 FW-mini 官方车身与四个车轮：{destination}")


if __name__ == "__main__":
    main()
