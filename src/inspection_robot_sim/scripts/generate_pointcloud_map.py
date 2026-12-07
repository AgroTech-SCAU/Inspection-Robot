#!/usr/bin/env python3
"""Build the prior 3D point-cloud map used by the ICP localizer.

Poses are sampled on the free cells of the 2D occupancy map with enough
clearance for the chassis, so the prior map only contains space the robot can
actually occupy. The live bridge and this script share ``lidar3d`` ray casting,
so the sensor and the map see identical geometry.
"""

import argparse
import math
from pathlib import Path

import mujoco
import numpy as np
from scipy import ndimage

import lidar3d
from scene_loader import package_paths, scene_xml

PIXEL_RESOLUTION = 0.05
VOXEL = 0.05
MIN_HEIGHT = 0.08
MAX_HEIGHT = 2.6
POSE_SPACING = 0.4
CLEARANCE = 0.62
FREE = 250
BASE_JOINT = "base_free_joint"


def read_pgm(path):
    """Read the binary P5 occupancy map written by generate_static_map.py."""
    raw = path.read_bytes()
    tokens = []
    index = 0
    while len(tokens) < 4:
        while raw[index:index + 1].isspace():
            index += 1
        start = index
        while not raw[index:index + 1].isspace():
            index += 1
        tokens.append(raw[start:index])
    index += 1
    width, height = int(tokens[1]), int(tokens[2])
    pixels = np.frombuffer(raw, dtype=np.uint8, count=width * height, offset=index)
    return pixels.reshape(height, width), width, height


def map_origin(map_dir):
    """Origin of the occupancy map, read from the YAML written next to it."""
    for line in (map_dir / "room.yaml").read_text(encoding="utf-8").splitlines():
        if line.startswith("origin:"):
            values = line.split("[", 1)[1].rstrip("]").split(",")
            return float(values[0]), float(values[1])
    raise SystemExit("room.yaml 缺少 origin 字段")


def free_poses(map_dir, spacing=POSE_SPACING, clearance=CLEARANCE):
    """Grid of reachable (x, y) sensor positions in world coordinates."""
    pixels, width, height = read_pgm(map_dir / "room.pgm")
    origin_x, origin_y = map_origin(map_dir)
    free = pixels >= FREE
    distance = ndimage.distance_transform_edt(free) * PIXEL_RESOLUTION
    usable = free & (distance >= clearance)

    step = max(1, round(spacing / PIXEL_RESOLUTION))
    poses = []
    for row in range(step // 2, height, step):
        for col in range(step // 2, width, step):
            if not usable[row, col]:
                continue
            # The PGM stores row 0 at the top, i.e. the highest y.
            x = origin_x + (col + 0.5) * PIXEL_RESOLUTION
            y = origin_y + (height - row - 0.5) * PIXEL_RESOLUTION
            poses.append((x, y))
    return poses


def voxel_downsample(points, voxel=VOXEL):
    keys = np.floor(points / voxel).astype(np.int32)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    counts = np.bincount(inverse)
    averaged = np.stack(
        [np.bincount(inverse, weights=points[:, axis]) for axis in range(3)], axis=1)
    return (averaged / counts[:, None]).astype(np.float32)


def build_map(model, data, site_id, robot_bodies, rays, max_range, poses):
    joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, BASE_JOINT)
    address = model.jnt_qposadr[joint]
    # qpos0 keeps the chassis at its calibrated ride height; only x and y change.
    home = model.qpos0[address:address + 7].copy()
    chunks = []
    for x, y in poses:
        data.qpos[address:address + 7] = home
        data.qpos[address] = x
        data.qpos[address + 1] = y
        mujoco.mj_forward(model, data)
        local = lidar3d.point_cloud(model, data, site_id, robot_bodies, rays,
                                    max_range, min_range=0.2)
        rotation = data.site_xmat[site_id].reshape(3, 3)
        world = local @ rotation.T + data.site_xpos[site_id]
        chunks.append(world)
    points = np.concatenate(chunks, axis=0)
    keep = (points[:, 2] >= MIN_HEIGHT) & (points[:, 2] <= MAX_HEIGHT)
    return voxel_downsample(points[keep])


def main():
    parser = argparse.ArgumentParser(description="生成巡检房间的先验三维点云地图")
    parser.add_argument("--output", type=Path, default=None,
                        help="输出 npz 路径，默认源码包 maps/room_3d.npz")
    parser.add_argument("--spacing", type=float, default=POSE_SPACING,
                        help="采样位姿间距（米）")
    parser.add_argument("--azimuth", type=int, default=240)
    parser.add_argument("--channels", type=int, default=16)
    parser.add_argument("--vertical-fov", type=float, default=math.radians(30),
                        help="垂直视场角（弧度）")
    parser.add_argument("--vertical-center", type=float, default=0.226893,
                        help="垂直视场中心偏移，抵消 13 度的雷达安装俯角")
    parser.add_argument("--max-range", type=float, default=8.0)
    args = parser.parse_args()

    sim, _ = package_paths()
    output = args.output or sim / "maps" / "room_3d.npz"
    poses = free_poses(sim / "maps", spacing=args.spacing)
    if not poses:
        raise SystemExit("二维地图里没有找到可用的采样位姿")

    model = mujoco.MjModel.from_xml_string(scene_xml())
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "lidar_link")
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    robot_bodies = {body for body in range(model.nbody)
                    if _has_ancestor(model, body, base)}
    rays = lidar3d.directions(args.azimuth, args.channels, args.vertical_fov,
                              args.vertical_center)

    points = build_map(model, data, site_id, robot_bodies, rays,
                       args.max_range, poses)
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output, points=points, voxel=np.float32(VOXEL),
                        min_height=np.float32(MIN_HEIGHT),
                        max_height=np.float32(MAX_HEIGHT))
    print(f"{len(poses)} 个采样位姿，{args.azimuth} x {args.channels} 束射线，"
          f"{len(points)} 个下采样点 @ {VOXEL} m")
    print(f"点云范围 x[{points[:, 0].min():.2f}, {points[:, 0].max():.2f}] "
          f"y[{points[:, 1].min():.2f}, {points[:, 1].max():.2f}] "
          f"z[{points[:, 2].min():.2f}, {points[:, 2].max():.2f}]")
    print(f"先验点云地图 → {output}")


def _has_ancestor(model, body, ancestor):
    parent = body
    while parent > 0:
        if parent == ancestor:
            return True
        parent = model.body_parentid[parent]
    return False


if __name__ == "__main__":
    main()
