"""SerialArm-Core joint impedance, MuJoCo contact measurements and live display."""

import csv
import ctypes as ct
from collections import deque
from pathlib import Path

import mujoco
import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_path

CONTACT_THRESHOLD = 1.0  # N
CONTACT_LIMIT = 12.0  # N, leave the contact phase immediately above this
RELEASE_THRESHOLD = 0.2  # N
DISTAL_LINKS = {
    "arm_link4-5": "Link 4", "arm_link5-6": "Link 5", "arm_link6-7": "Link 6",
    "arm_finger_left": "Left finger", "arm_finger_right": "Right finger",
    "wrist_camera_housing": "Wrist camera housing",
}
TRACE_SECONDS = 12.0
SAMPLE_PERIOD = 0.05


class ImpedanceArm:
    def __init__(self, model, data, joints, actuators, gains=None):
        package = "inspection_robot_sim"
        library = Path(get_package_prefix(package)) / "lib" / package / "libinspection_serial_arm.so"
        try:
            self.core = ct.CDLL(str(library))
        except OSError as error:
            raise RuntimeError(
                "触柱演示需要 SerialArm-Core，请按 README 使用 SERIAL_ARM_CORE_PREFIX 构建"
            ) from error

        vector = np.ctypeslib.ndpointer(dtype=np.float64, shape=(6,), flags="C_CONTIGUOUS")
        self.core.inspection_arm_create.argtypes = [vector] * 5
        self.core.inspection_arm_create.restype = ct.c_void_p
        self.core.inspection_arm_destroy.argtypes = [ct.c_void_p]
        self.core.inspection_arm_destroy.restype = None
        self.core.inspection_arm_step.argtypes = [ct.c_void_p, ct.c_bool, ct.c_double] + [vector] * 6
        self.core.inspection_arm_step.restype = ct.c_int

        self.model = model
        self.data = data
        self.actuators = actuators
        self.qpos = model.jnt_qposadr[joints]
        self.dof = model.jnt_dofadr[joints]
        self.dt = model.opt.timestep
        self.reference = data.qpos[self.qpos].copy()
        self.torque = np.zeros(6)
        if gains is None:
            profile = get_package_share_path(package) / "config" / "dm_arm_impedance.yaml"
            gains = yaml.safe_load(profile.read_text(encoding="utf-8"))
        vectors = [np.asarray(gains[mode][kind], dtype=np.float64)
                   for mode in ("rigid", "compliant") for kind in ("kp", "kd")]
        self.controller = self.core.inspection_arm_create(self.reference, *vectors)
        if self.controller is None:
            raise RuntimeError("SerialArm-Core 关节控制器初始化失败")

        # Preserve the MJCF transmission and torque limits, replacing the position
        # actuator's affine bias with a unit-gain torque input
        model.actuator_biastype[actuators] = mujoco.mjtBias.mjBIAS_NONE
        model.actuator_gainprm[actuators, 0] = 1.0
        model.actuator_ctrlrange[actuators] = model.actuator_forcerange[actuators]

        mount = model.body("arm_mount").id
        descendants = {mount}
        for body in range(mount + 1, model.nbody):
            if model.body_parentid[body] in descendants:
                descendants.add(body)
        self.arm_geoms = set(np.flatnonzero(np.isin(model.geom_bodyid, list(descendants))))
        self.pillar = model.geom("pillar_a").id
        self.contact_wrench = np.zeros(6)

    def close(self):
        self.core.inspection_arm_destroy(self.controller)

    def step(self, compliant):
        result = self.core.inspection_arm_step(
            self.controller, compliant, self.dt, self.reference, self.data.qpos[self.qpos],
            self.data.qvel[self.dof], self.data.actuator_force[self.actuators],
            self.data.qfrc_bias[self.dof], self.torque)
        if result != 0:
            raise RuntimeError(f"SerialArm-Core 关节控制器更新失败 ({result})")
        self.data.ctrl[self.actuators] = self.torque
        mujoco.mj_step(self.model, self.data)

    def pillar_contact(self):
        """Sum normal forces on arm–pillar A contacts in the last physics step."""
        force = 0.0
        strongest = 0.0
        point = None
        geom = ""
        outward = None
        for index, contact in enumerate(self.data.contact):
            first, second = contact.geom
            if not ((first == self.pillar and second in self.arm_geoms)
                    or (second == self.pillar and first in self.arm_geoms)):
                continue
            mujoco.mj_contactForce(self.model, self.data, index, self.contact_wrench)
            normal = max(0.0, float(self.contact_wrench[0]))
            force += normal
            if normal > strongest:
                point = contact.pos.copy()
                strongest = normal
                geom = self.model.geom(second if first == self.pillar else first).name
                outward = contact.frame[:3].copy()
                if second == self.pillar:
                    outward *= -1.0
        return force, point, geom, outward


class ContactTelemetry:
    def __init__(self, records_dir):
        records_dir.mkdir(parents=True, exist_ok=True)
        self.file = (records_dir / "arm_contact.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            "sim_time_s", "phase", "mode", "pillar_force_N", "max_abs_error_rad",
            "contact_geom", "j2_after_touch_rad", "j3_after_touch_rad",
            "wrist_pitch_deg", "j4_after_touch_rad",
            "contact_x_m", "contact_y_m", "contact_z_m",
            *[f"e{joint}_rad" for joint in range(1, 7)],
            *[f"q_ref{joint}_rad" for joint in range(1, 7)],
            *[f"q{joint}_rad" for joint in range(1, 7)],
            "link_gap_m", "distal_pass_m", "camera_yaw_relative_to_waist_deg",
        ])
        self.trace = deque(maxlen=round(TRACE_SECONDS / SAMPLE_PERIOD) + 1)
        self.last_sample = -1.0
        self.last_state = None
        self.peak_force = 0.0
        self.pending_force = 0.0
        self.pending_geom = ""
        self.pending_point = None
        self.camera_pitch = 0.0
        self.camera_yaw_offset = 0.0
        self.link_gap = None
        self.distal_pass = None
        self.contact_point = None
        self.contact_time = -1.0
        self.last_contact_geom = ""
        self.touch_position = None
        self.proximal_result = None
        self.error_plot = self._figure("Peak joint tracking error (rad)", (.37, .78, 1.0))
        self.force_plot = self._figure("Arm to column normal force (N)", (1.0, .57, .24))
        self.error_plot.linename[:2] = (b"Six-axis max", b"J4-J6 max")
        self.error_plot.linergb[1] = 1.0, .83, .38

    @staticmethod
    def _figure(title, color):
        figure = mujoco.MjvFigure()
        mujoco.mjv_defaultFigure(figure)
        figure.title = title
        figure.xlabel = "Seconds before now"
        figure.flg_extend = 0
        figure.gridsize[:] = 5, 5
        figure.figurergba[:] = .08, .10, .14, .94
        figure.panergba[:] = .13, .16, .21, 1.0
        figure.gridrgb[:] = .29, .34, .42
        figure.linergb[0] = color
        figure.linewidth = 2.5
        return figure

    def observe(self, now, phase, compliant, force, point, geom, reference, position, pitch, yaw, gap, clearance):
        self.camera_pitch = pitch
        self.camera_yaw_offset = yaw
        self.link_gap = gap
        self.distal_pass = clearance
        error = reference - position
        self.peak_force = max(self.peak_force, force)
        max_error = float(np.max(np.abs(error)))
        if point is not None and force >= RELEASE_THRESHOLD:
            self.contact_point = point
            self.contact_time = now
            self.last_contact_geom = geom
            if self.touch_position is None and force >= CONTACT_THRESHOLD and geom in DISTAL_LINKS:
                self.touch_position = position.copy()
        if phase == "Column clear | distal links past edge" and self.proximal_result is None:
            self.proximal_result = self.proximal_travel(position)
        proximal = self.proximal_travel(position)
        if force > self.pending_force:
            self.pending_force = force
            self.pending_geom = geom
            self.pending_point = point
        state = phase, compliant
        if now - self.last_sample < SAMPLE_PERIOD - 1e-6 and state == self.last_state:
            return False
        self.last_sample = now
        self.last_state = state
        self.trace.append((now, max_error, self.pending_force, np.max(np.abs(error[3:]))))
        contact_xyz = ("", "", "") if self.pending_point is None else np.round(self.pending_point, 6)
        self.writer.writerow([
            f"{now:.3f}", phase, "COMPLIANT" if compliant else "RIGID",
            f"{self.pending_force:.5f}", f"{max_error:.6f}", self.pending_geom,
            *np.round(proximal, 6), f"{pitch:.3f}", f"{self.wrist_travel(position):.6f}",
            *contact_xyz, *np.round(error, 6), *np.round(reference, 6), *np.round(position, 6),
            "" if gap is None else f"{gap:.6f}",
            "" if clearance is None else f"{clearance:.6f}",
            f"{yaw:.3f}",
        ])
        self.file.flush()
        self.pending_force = 0.0
        self.pending_geom = ""
        self.pending_point = None
        return True

    def begin_probe(self):
        self.peak_force = 0.0
        self.contact_point = None
        self.contact_time = -1.0
        self.last_contact_geom = ""
        self.touch_position = None
        self.proximal_result = None

    def proximal_travel(self, position):
        if self.proximal_result is not None:
            return self.proximal_result
        if self.touch_position is None:
            return np.zeros(2)
        return position[1:3] - self.touch_position[1:3]

    def wrist_travel(self, position):
        return 0.0 if self.touch_position is None else position[3] - self.touch_position[3]

    def display(self, viewer, now, phase, compliant, force, reference, position):
        viewport = viewer.viewport
        if viewport is None or viewport.width < 100 or viewport.height < 100:
            return
        points = np.array(self.trace)
        # Both plots share the same rolling simulation-time axis
        for figure, columns, floor in ((self.error_plot, (1, 3), .1), (self.force_plot, (2,), 4.0)):
            for line, column in enumerate(columns):
                figure.linepnt[line] = len(points)
                figure.linedata[line, :2 * len(points):2] = points[:, 0] - now
                figure.linedata[line, 1:2 * len(points):2] = points[:, column]
            figure.range[:] = ((-TRACE_SECONDS, 0.0), (0.0, max(floor, 1.12 * points[:, columns].max())))

        width, height = viewport.width // 2 - 8, min(235, viewport.height // 4)
        viewer.set_figures([
            (mujoco.MjrRect(5, 5, width, height), self.error_plot),
            (mujoco.MjrRect(width + 11, 5, width, height), self.force_plot),
        ])
        error = reference - position
        proximal = np.degrees(self.proximal_travel(position))
        link = DISTAL_LINKS.get(self.last_contact_geom, self.last_contact_geom) or "-"
        gap = "-" if self.link_gap is None else f"{100.0 * self.link_gap:.1f}"
        passed = "-" if self.distal_pass is None else f"{100.0 * self.distal_pass:+.1f}"
        yaw = 0.0 if self.touch_position is None else position[0] - self.touch_position[0]
        j5 = 0.0 if self.touch_position is None else position[4] - self.touch_position[4]
        viewer.set_texts((
            mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
            "Inspection | " + phase + "\nSerialArm-Core | Joint impedance\n"
            "Tracking error J1 J2 J3 (rad)\nTracking error J4 J5 J6 (rad)\n"
            "Column force (N)\nLast contact\nJ1 / J2 / J3 since touch (deg)\n"
            "J4 / J5 since touch (deg)\nLink gap (cm)\nDistal past edge (cm)\nCamera pitch / yaw vs J1 (deg)",
            f"sim {now:.1f} s\n{'COMPLIANT' if compliant else 'RIGID'}\n"
            + "  ".join(f"{value:+.3f}" for value in error[:3]) + "\n"
            + "  ".join(f"{value:+.3f}" for value in error[3:]) + "\n"
            + f"{force:.2f} | peak {self.peak_force:.2f}\n{link}\n"
            + "  ".join(f"{value:+.1f}" for value in (np.degrees(yaw), *proximal)) + "\n"
            + f"{np.degrees(self.wrist_travel(position)):+.1f} / {np.degrees(j5):+.1f}\n{gap}\n{passed}\n"
            + f"{self.camera_pitch:+.1f} / {self.camera_yaw_offset:+.1f}",
        ))
        # Keep the real contact point visible briefly as the arm backs away
        with viewer.lock():
            scene = viewer.user_scn
            scene.ngeom = 0
            if self.contact_point is not None and now - self.contact_time <= 0.3:
                mujoco.mjv_initGeom(
                    scene.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE,
                    np.full(3, .012), self.contact_point, np.eye(3).ravel(),
                    np.array((1., .23, .08, .9), dtype=np.float32))
                scene.ngeom = 1

    def close(self):
        self.file.close()
