#!/usr/bin/env python3
"""Multi-line lidar ray casting for the MuJoCo inspection world.

The live bridge and the offline prior-map builder both call :func:`point_cloud`,
so the sensor and the map see the room through exactly the same geometry.
"""

import math

import mujoco
import numpy as np

# Rays that start inside a robot link need a few hops to leave the chassis.
MAX_SELF_PASSES = 8


def directions(azimuth_samples, channel_samples, vertical_fov, vertical_center=0.0):
    """Sensor-frame unit ray directions for a spinning multi-line lidar.

    ``vertical_center`` compensates for a pitched mount: the chassis calibration
    tilts the lidar 13 deg down, so a symmetric sweep would mostly see the floor.
    """
    azimuth = np.linspace(-math.pi, math.pi, azimuth_samples, endpoint=False)
    elevation = (vertical_center +
                 np.linspace(-0.5 * vertical_fov, 0.5 * vertical_fov, channel_samples))
    az, el = np.meshgrid(azimuth, elevation, indexing="ij")
    rays = np.stack((np.cos(el) * np.cos(az),
                     np.cos(el) * np.sin(az),
                     np.sin(el)), axis=-1)
    return np.ascontiguousarray(rays.reshape(-1, 3), dtype=np.float64)


def point_cloud(model, data, site_id, robot_bodies, ray_directions,
                max_range, min_range=0.1):
    """Cast every ray once and return hit points in the sensor frame.

    Rays that hit the robot itself are advanced past the hit surface and cast
    again, so the chassis and arm never show up in their own cloud.
    """
    origin = np.ascontiguousarray(data.site_xpos[site_id], dtype=np.float64)
    # MuJoCo casts in world coordinates; the ray table is expressed in the
    # sensor frame, so rotate it in and the hits back out again.
    rotation = data.site_xmat[site_id].reshape(3, 3)
    world_rays = ray_directions @ rotation.T
    count = ray_directions.shape[0]
    distance = np.full(count, -1.0)
    geom = np.full(count, -1, dtype=np.int32)
    mujoco.mj_multiRay(model, data, origin, world_rays.ravel(), None, True,
                       -1, geom, distance, None, count, max_range)

    bodies = np.fromiter(robot_bodies, dtype=np.int32, count=len(robot_bodies))
    hit_geom = np.zeros(1, dtype=np.int32)
    for _ in range(MAX_SELF_PASSES):
        # geom is -1 for misses, so clip before indexing geom_bodyid.
        blocked = (distance >= 0) & np.isin(model.geom_bodyid[np.clip(geom, 0, None)],
                                            bodies)
        if not blocked.any():
            break
        for index in np.nonzero(blocked)[0]:
            reached = float(distance[index])
            remaining = max_range - reached - 1e-4
            if remaining <= 0.0:
                distance[index] = -1.0
                geom[index] = -1
                continue
            start = origin + world_rays[index] * (reached + 1e-4)
            hit = mujoco.mj_ray(model, data, start, world_rays[index], None,
                                True, -1, hit_geom)
            if 0.0 <= hit <= remaining:
                distance[index] = reached + 1e-4 + float(hit)
                geom[index] = hit_geom[0]
            else:
                distance[index] = -1.0
                geom[index] = -1

    valid = (distance >= min_range) & (distance <= max_range)
    return (world_rays[valid] * distance[valid, None]) @ rotation
