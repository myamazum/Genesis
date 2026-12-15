"""Record actuator loads and contact forces for one robot."""

import csv
import json
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def _array(value, shape, name):
    if value is None:
        raise RuntimeError(f"{name} unavailable; sample after scene.step() and before reset")
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    result = np.asarray(value, dtype=float)
    if result.shape == (1, *shape):
        result = result[0]
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f"{name}: expected finite {shape} or {(1, *shape)}, got {result.shape}")
    return result.copy()


@dataclass(frozen=True)
class MotorModel:
    ratio: float
    torque_constant_Nm_A: float
    effective_resistance_ohm: float
    thermal_resistance_K_W: float
    thermal_capacity_J_K: float
    ambient_C: float = 25.0
    initial_C: float = 25.0

    def __post_init__(self):
        for name in ("ratio", "torque_constant_Nm_A", "effective_resistance_ohm",
                     "thermal_resistance_K_W", "thermal_capacity_J_K"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not all(math.isfinite(v) for v in (self.ambient_C, self.initial_C)):
            raise ValueError("temperatures must be finite")

    def advance(self, control_Nm, temperature_C, dt):
        # Valid if qf_applied is ideal motor effort referred to the joint coordinate.
        current = control_Nm / (self.ratio * self.torque_constant_Nm_A)
        loss = current**2 * self.effective_resistance_ohm
        equilibrium = self.ambient_C + loss * self.thermal_resistance_K_W
        decay = -math.expm1(-dt / (self.thermal_resistance_K_W * self.thermal_capacity_J_K))
        return current, loss, temperature_C + (equilibrium - temperature_C) * decay


def rainflow_ranges(values):
    """Count torque cycles in a finite record using the rainflow method.

    Return (range, mean, count) for each cycle, counting residual excursions as half cycles.
    """
    data = np.asarray(values, dtype=float)
    if data.ndim != 1 or not np.isfinite(data).all():
        raise ValueError("rainflow expects a finite 1-D torque history")
    if len(data) < 2:
        return []
    data = data[np.r_[True, np.diff(data) != 0]]
    if len(data) < 2:
        return []
    diff = np.diff(data)
    reversals = data[np.r_[True, diff[:-1] * diff[1:] < 0, True]]
    stack, result = deque(), []

    def emit(a, b, count):
        result.append((abs(b - a), (a + b) / 2, count))

    for value in reversals:
        stack.append(float(value))
        while len(stack) >= 3:
            a, b, c = stack[-3], stack[-2], stack[-1]
            if abs(c - b) < abs(b - a):
                break
            if len(stack) == 3:
                emit(a, b, 0.5)
                stack.popleft()
            else:
                emit(a, b, 1.0)
                last = stack.pop()
                stack.pop()
                stack.pop()
                stack.append(last)
    while len(stack) >= 2:
        emit(stack[0], stack[1], 0.5)
        stack.popleft()
    return result


class LoadRecorder:
    """Call after every single-substep scene.step(), before any reset.

    Genesis reports output torque at each revolute joint. Its passive term includes
    the torque of any parallel spring modeled through joint stiffness.
    """

    def __init__(self, out_dir, robot, joint_names, foot_names, dt, *, models=None,
                 contact_threshold_N=5.0, impact_window_s=0.020, metadata=None):
        self.path = Path(out_dir)
        self.robot = robot
        self.joints = tuple(joint_names)
        self.feet = tuple(foot_names)
        if not self.joints or len(set(self.joints)) != len(self.joints):
            raise ValueError("joint names must be unique and nonempty")
        if not self.feet or len(set(self.feet)) != len(self.feet):
            raise ValueError("foot names must be unique and nonempty")
        self.dt = float(dt)
        self.threshold = float(contact_threshold_N)
        if not all(math.isfinite(x) and x > 0 for x in (self.dt, self.threshold, impact_window_s)):
            raise ValueError("dt, contact threshold and impact window must be positive")
        self.window_steps = max(1, round(impact_window_s / self.dt))
        self.models = dict(models or {})
        if set(self.models) - set(self.joints):
            raise ValueError("unknown joint in motor models")
        if not all(isinstance(x, MotorModel) for x in self.models.values()):
            raise TypeError("models must contain MotorModel instances")
        self.idx = []
        for name in self.joints:
            joint = robot.get_joint(name)
            if joint.n_dofs != 1:
                raise ValueError(f"{name}: expected one revolute DOF")
            self.idx.append(joint.dof_start - robot.dof_start)
        self.foot_idx = [robot.get_link(name).idx_local for name in self.feet]
        n, f = len(self.joints), len(self.feet)
        self.stiffness = _array(robot.get_dofs_stiffness(self.idx), (n,), "stiffness")
        self.armature = _array(robot.get_dofs_armature(self.idx), (n,), "armature")
        self.damping = _array(robot.get_dofs_damping(self.idx), (n,), "damping")
        self.frictionloss = _array(robot.get_dofs_frictionloss(self.idx), (n,), "frictionloss")
        self.peak_control = np.zeros(n)
        self.peak_output = np.zeros(n)
        self.sum_control_sq = np.zeros(n)
        self.sum_output_sq = np.zeros(n)
        self.work_pos = np.zeros(n)
        self.work_neg = np.zeros(n)
        self.output_work_pos = np.zeros(n)
        self.output_work_neg = np.zeros(n)
        self.copper_energy = np.zeros(n)
        self.temperature = {name: m.initial_C for name, m in self.models.items()}
        self.peak_temperature = dict(self.temperature)
        self.foot_peak = np.zeros(f)
        self.foot_impulse = np.zeros(f)
        self.touchdowns = np.zeros(f, dtype=int)
        self.previous_contact = None
        self.events = [None] * f
        self.history = []
        self.steps = 0
        self.closed = False
        self._files = []
        self.path.mkdir(parents=True, exist_ok=False)
        self.meta = dict(metadata or {})
        self.meta.update({"dt_s": self.dt, "joint_names": self.joints, "foot_names": self.feet,
                          "contact_threshold_N": self.threshold, "impact_window_s": self.window_steps * self.dt,
                          "armature_kg_m2": self.armature.tolist(), "stiffness_Nm_rad": self.stiffness.tolist(),
                          "damping_Nms_rad": self.damping.tolist(), "frictionloss_Nm": self.frictionloss.tolist(),
                          "motor_models": {k: vars(v) for k, v in self.models.items()},
                          "output_force_includes_passive_stiffness": bool(np.any(self.stiffness != 0)),
                          "output_force_definition": "Joint output torque in N m from Genesis get_dofs_actuator_force()",
                          "contact_force_definition": "Net contact force per link in world coordinates (N), with +z upward"})
        self._write_json("metadata.json", self.meta)
        self.joint_csv = self._csv("joints.csv", ["time_s", "joint", "q_rad", "dq_before_rad_s",
            "dq_after_rad_s", "ddq_rad_s2", "control_Nm", "output_Nm", "smooth_Nm", "control_power_W",
            "output_power_W", "estimated_motor_current_A", "estimated_copper_loss_W", "estimated_winding_C"])
        self.foot_csv = self._csv("feet.csv", ["time_s", "foot", "fx_N", "fy_N", "fz_N", "contact"])
        self.base_csv = self._csv("base.csv", ["time_s", "x_m", "y_m", "z_m", "qw", "qx", "qy", "qz",
            "vx_world_m_s", "vy_world_m_s", "vz_world_m_s", "wx_world_rad_s", "wy_world_rad_s", "wz_world_rad_s"])
        self.event_csv = self._csv("touchdowns.csv", ["foot", "time_s", "samples", "peak_fz_N", "impulse_z_Ns",
            "complete_window"])

    def _write_json(self, name, data):
        (self.path / name).write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                                      encoding="utf-8")

    def _csv(self, name, header):
        handle = (self.path / name).open("w", newline="", encoding="utf-8")
        self._files.append(handle)
        writer = csv.writer(handle)
        writer.writerow(header)
        return writer

    def before_step(self):
        return _array(self.robot.get_dofs_velocity(self.idx), (len(self.joints),), "velocity before")

    def after_step(self, before):
        if self.closed:
            raise RuntimeError("recorder closed")
        r, n = self.robot, len(self.joints)
        before = _array(before, (n,), "velocity before")
        q = _array(r.get_dofs_position(self.idx), (n,), "position")
        dq = _array(r.get_dofs_velocity(self.idx), (n,), "velocity after")
        ddq = _array(r.get_dofs_acc(self.idx), (n,), "acceleration")
        ctrl = _array(r.get_dofs_control_force(self.idx), (n,), "control force")
        output = _array(r.get_dofs_actuator_force(self.idx), (n,), "actuator force")
        smooth = _array(r.get_dofs_force(self.idx), (n,), "smooth force")
        forces = _array(r.get_links_net_contact_force(), (r.n_links, 3), "contact force")[self.foot_idx]
        pos = _array(r.get_pos(), (3,), "base position")
        quat = _array(r.get_quat(), (4,), "base quaternion")
        vel = _array(r.get_vel(), (3,), "base velocity")
        ang = _array(r.get_ang(), (3,), "base angular velocity")
        # Approximate mean angular velocity over the step using its endpoint values.
        omega = (before + dq) / 2
        pc, po = ctrl * omega, output * omega
        self.steps += 1
        t = self.steps * self.dt
        self.history.append(output.copy())
        self.peak_control = np.maximum(self.peak_control, abs(ctrl))
        self.peak_output = np.maximum(self.peak_output, abs(output))
        self.sum_control_sq += ctrl**2
        self.sum_output_sq += output**2
        self.work_pos += np.maximum(pc, 0) * self.dt
        self.work_neg += np.maximum(-pc, 0) * self.dt
        self.output_work_pos += np.maximum(po, 0) * self.dt
        self.output_work_neg += np.maximum(-po, 0) * self.dt
        for i, name in enumerate(self.joints):
            current = loss = temperature = ""
            if name in self.models:
                current, loss, temperature = self.models[name].advance(ctrl[i], self.temperature[name], self.dt)
                self.temperature[name] = temperature
                self.peak_temperature[name] = max(self.peak_temperature[name], temperature)
                self.copper_energy[i] += loss * self.dt
            self.joint_csv.writerow([t, name, q[i], before[i], dq[i], ddq[i], ctrl[i], output[i], smooth[i],
                                      pc[i], po[i], current, loss, temperature])
        self.base_csv.writerow([t, *pos, *quat, *vel, *ang])
        fz = np.maximum(forces[:, 2], 0)
        contact = fz >= self.threshold
        self.foot_peak = np.maximum(self.foot_peak, fz)
        self.foot_impulse += fz * self.dt
        for i, name in enumerate(self.feet):
            self.foot_csv.writerow([t, name, *forces[i], int(contact[i])])
            if self.previous_contact is not None and contact[i] and not self.previous_contact[i]:
                self.touchdowns[i] += 1
                if self.events[i] is not None:
                    self._finish_event(i, False)
                self.events[i] = [t, 0, 0.0, 0.0]
            if self.events[i] is not None:
                ev = self.events[i]
                ev[1] += 1
                ev[2] = max(ev[2], fz[i])
                ev[3] += fz[i] * self.dt
                if ev[1] == self.window_steps:
                    self._finish_event(i, True)
        self.previous_contact = contact

    def _finish_event(self, i, complete):
        self.event_csv.writerow([self.feet[i], *self.events[i], int(complete)])
        self.events[i] = None

    def close(self, *, reason="completed"):
        if self.closed:
            return
        self.closed = True
        try:
            for i, event in enumerate(self.events):
                if event is not None:
                    self._finish_event(i, False)
            if self.steps:
                history = np.asarray(self.history)
                cycle_csv = self._csv("output_torque_cycles.csv", ["joint", "range_Nm", "mean_Nm", "count"])
                for i, name in enumerate(self.joints):
                    for torque_range, mean, count in rainflow_ranges(history[:, i]):
                        cycle_csv.writerow([name, torque_range, mean, count])
            summary = {"termination": reason, "samples": self.steps, "duration_s": self.steps * self.dt,
                       "joints": {}, "feet": {}}
            for i, name in enumerate(self.joints):
                summary["joints"][name] = {
                    "peak_abs_control_Nm": float(self.peak_control[i]),
                    "peak_abs_output_Nm": float(self.peak_output[i]),
                    "rms_control_Nm": math.sqrt(self.sum_control_sq[i] / self.steps) if self.steps else None,
                    "rms_output_Nm": math.sqrt(self.sum_output_sq[i] / self.steps) if self.steps else None,
                    "positive_control_work_J": float(self.work_pos[i]),
                    "negative_control_work_magnitude_J": float(self.work_neg[i]),
                    "positive_output_work_J": float(self.output_work_pos[i]),
                    "negative_output_work_magnitude_J": float(self.output_work_neg[i]),
                    "estimated_copper_energy_J": float(self.copper_energy[i]) if name in self.models else None,
                    "estimated_peak_winding_C": self.peak_temperature.get(name),
                    "estimated_final_winding_C": self.temperature.get(name),
                }
            for i, name in enumerate(self.feet):
                summary["feet"][name] = {"peak_fz_N": float(self.foot_peak[i]),
                    "positive_vertical_impulse_Ns": float(self.foot_impulse[i]),
                    "touchdowns": int(self.touchdowns[i])}
            self._write_json("summary.json", summary)
        finally:
            for handle in self._files:
                handle.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close(reason="error" if exc_type else "completed")
