import argparse
import os

import numpy as np

import genesis as gs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("-v", "--vis", action="store_true", help="Show visualization GUI")
    parser.add_argument("-g", "--gpu", action="store_true", help="Use the GPU backend")
    parser.add_argument("-s", "--steps", type=int, default=500, help="Number of simulation steps")
    args = parser.parse_args()

    gs.init(backend=gs.gpu if args.gpu else gs.cpu)
    scene = gs.Scene(
        sim_options=gs.options.SimOptions(
            dt=0.002,
        ),
        rigid_options=gs.options.RigidOptions(
            integrator=gs.integrator.Euler,
            friction_cone=gs.friction_cone.elliptic,
            enable_torsional_friction=True,
            enable_rolling_friction=True,
            impratio=100,
            constraint_timeconst=0.02,
            enable_mujoco_compatibility=True,
        ),
        viewer_options=gs.options.ViewerOptions(
            camera_pos=(2.0, -2.0, 1.25),
            camera_lookat=(0.0, 0.0, 0.35),
            camera_fov=40,
        ),
        show_viewer=args.vis,
    )
    scene.add_entity(
        gs.morphs.Plane(),
    )
    robot = scene.add_entity(
        gs.morphs.MJCF(
            file="xml/anybotics_anymal_c/anymal_c.xml",
            default_armature=None,
        ),
    )
    scene.build()

    joint_names = tuple(f"{leg}_{joint}" for leg in ("LF", "RF", "LH", "RH") for joint in ("HAA", "HFE", "KFE"))
    motor_indices = [robot.get_joint(name).dofs_idx_local[0] for name in joint_names]
    # The Menagerie MJX standing keyframe supplies an in-range posture for the normal MJCF as well.
    target_pos = np.tile((0.0, np.pi / 6, -np.pi / 4), 4)
    target_pos[6:] *= -1

    robot.set_dofs_position(target_pos, motor_indices)
    robot.set_pos((0.0, 0.0, 0.60))
    robot.control_dofs_position(target_pos, motor_indices)

    steps = min(args.steps, 10) if "PYTEST_VERSION" in os.environ else args.steps
    for _ in range(steps):
        scene.step()

    print("Model mass (kg):", robot.get_mass())
    print("Motor torque bounds (N m):", robot.get_dofs_force_range(motor_indices))
    print("Position gains (N m/rad):", robot.get_dofs_kp(motor_indices))
    print("Final base position (m):", robot.get_pos())


if __name__ == "__main__":
    main()
