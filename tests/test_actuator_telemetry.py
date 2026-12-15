import csv
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples" / "locomotion"))
from actuator_telemetry import LoadRecorder, MotorModel, rainflow_ranges


class FakeRobot:
    dof_start = 4
    n_links = 3

    def __init__(self):
        self.control = np.array([[10.0, -4.0]])
        self.output = np.array([[8.0, -3.0]])
        self.vel = np.array([[2.0, 2.0]])
        self.force = np.zeros((1, 3, 3))

    def get_joint(self, name):
        return SimpleNamespace(n_dofs=1, dof_start={"a": 5, "b": 7}[name])

    def get_link(self, name):
        return SimpleNamespace(idx_local={"foot1": 1, "foot2": 2}[name])

    def get_dofs_stiffness(self, idx):
        assert idx == [1, 3]
        return np.array([0.0, 10.0])

    def get_dofs_armature(self, idx):
        return np.array([0.1, 0.2])

    def get_dofs_damping(self, idx):
        return np.array([0.0, 0.0])

    def get_dofs_frictionloss(self, idx):
        return np.array([0.0, 0.0])

    def get_dofs_position(self, idx):
        return np.array([[0.1, 0.2]])

    def get_dofs_velocity(self, idx):
        return self.vel

    def get_dofs_acc(self, idx):
        return np.array([[1.0, -1.0]])

    def get_dofs_control_force(self, idx):
        return self.control

    def get_dofs_actuator_force(self, idx):
        return self.output

    def get_dofs_force(self, idx):
        return np.array([[7.0, -2.0]])

    def get_links_net_contact_force(self):
        return self.force

    def get_pos(self):
        return np.array([[0, 0, 0.3]])

    def get_quat(self):
        return np.array([[1, 0, 0, 0]])

    def get_vel(self):
        return np.array([[1, 0, 0]])

    def get_ang(self):
        return np.array([[0, 0, 0]])


class TestTelemetry(unittest.TestCase):
    def test_motor_exact_constant_input(self):
        m = MotorModel(10, 0.1, 0.5, 2, 10)
        i, p, t = m.advance(10, 25, 20)
        self.assertAlmostEqual(i, 10)
        self.assertAlmostEqual(p, 50)
        self.assertAlmostEqual(t, 25 + 100 * (1 - math.exp(-1)))
        _, _, cooling = m.advance(0, t, 20)
        self.assertAlmostEqual(cooling, 25 + (t - 25) * math.exp(-1))

    def test_motor_sign_and_invalid_parameters(self):
        m = MotorModel(10, 0.1, 0.5, 2, 10)
        self.assertEqual(m.advance(-10, 25, 0.01)[:2], (-10, 50))
        with self.assertRaises(ValueError):
            MotorModel(0, 0.1, 0.5, 2, 10)

    def test_rainflow_known_history(self):
        self.assertEqual(rainflow_ranges([0, 0, 0]), [])
        self.assertEqual(rainflow_ranges([0, 10]), [(10, 5, 0.5)])
        self.assertEqual(rainflow_ranges([0, 10, 10, 0]), [(10, 5, 0.5), (10, 5, 0.5)])
        result = rainflow_ranges([0, 10, 4, 6, 0])
        self.assertIn((2, 5, 1.0), result)
        self.assertAlmostEqual(sum(r * c for r, _, c in result), 12)

    def test_record_loads_touchdown_and_thermal(self):
        robot = FakeRobot()
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp) / "run"
            m = MotorModel(10, 0.1, 0.5, 2, 10)
            recorder = LoadRecorder(out, robot, ["a", "b"], ["foot1", "foot2"], 0.001,
                                    models={"a": m}, impact_window_s=0.002)
            for force in (0, 20, 30, 0):
                before = recorder.before_step()
                robot.force[0, 1, 2] = force
                recorder.after_step(before)
            recorder.close()
            s = json.loads((out / "summary.json").read_text())
            self.assertEqual(s["samples"], 4)
            self.assertEqual(s["joints"]["a"]["peak_abs_control_Nm"], 10)
            self.assertEqual(s["joints"]["a"]["peak_abs_output_Nm"], 8)
            self.assertAlmostEqual(s["joints"]["a"]["rms_output_Nm"], 8)
            self.assertAlmostEqual(s["joints"]["a"]["positive_control_work_J"], 0.08)
            self.assertAlmostEqual(s["joints"]["b"]["negative_control_work_magnitude_J"], 0.032)
            self.assertAlmostEqual(s["joints"]["a"]["estimated_copper_energy_J"], 0.2)
            self.assertIsNone(s["joints"]["b"]["estimated_final_winding_C"])
            self.assertEqual(s["feet"]["foot1"]["touchdowns"], 1)
            self.assertAlmostEqual(s["feet"]["foot1"]["positive_vertical_impulse_Ns"], 0.05)
            self.assertTrue(json.loads((out / "metadata.json").read_text())["output_force_includes_passive_stiffness"])
            with (out / "touchdowns.csv").open() as handle:
                events = list(csv.DictReader(handle))
            self.assertEqual(len(events), 1)
            self.assertEqual(events[0]["complete_window"], "1")
            self.assertAlmostEqual(float(events[0]["peak_fz_N"]), 30)
            self.assertAlmostEqual(float(events[0]["impulse_z_Ns"]), 0.05)
            with (out / "joints.csv").open() as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 8)
            self.assertEqual(rows[1]["estimated_winding_C"], "")

    def test_no_initial_false_touchdown_and_incomplete_window(self):
        robot = FakeRobot()
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp) / "run"
            recorder = LoadRecorder(out, robot, ["a", "b"], ["foot1", "foot2"], 0.001)
            for force in (30, 0, 25):
                robot.force[0, 1, 2] = force
                recorder.after_step(recorder.before_step())
            recorder.close(reason="terminated")
            with (out / "touchdowns.csv").open() as handle:
                events = list(csv.DictReader(handle))
            self.assertEqual(len(events), 1)
            self.assertEqual(events[0]["complete_window"], "0")
            self.assertEqual(events[0]["samples"], "1")

    def test_missing_force_rejected(self):
        robot = FakeRobot()
        with tempfile.TemporaryDirectory() as temp:
            recorder = LoadRecorder(Path(temp) / "run", robot, ["a", "b"], ["foot1", "foot2"], 0.001)
            robot.output = None
            with self.assertRaisesRegex(RuntimeError, "actuator force unavailable"):
                recorder.after_step(recorder.before_step())
            self.assertEqual(recorder.steps, 0)
            recorder.close(reason="error")


if __name__ == "__main__":
    unittest.main()
