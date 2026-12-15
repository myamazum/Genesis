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
            file="xml/unitree_b2/b2.xml",
        ),
    )
    scene.build()

    # The Unitree actuator order differs from the kinematic tree traversal order.
    joint_names = tuple(
        f"{leg}_{joint}_joint" for leg in ("FR", "FL", "RR", "RL") for joint in ("hip", "thigh", "calf")
    )
    motor_indices = [robot.get_joint(name).dofs_idx_local[0] for name in joint_names]
    target_pos = np.tile((0.0, 0.8, -1.6), 4)

    # Start inside the authored joint limits, with the feet above the ground.
    robot.set_dofs_position(target_pos, motor_indices)
    robot.set_pos((0.0, 0.0, 0.54))

    robot.set_dofs_kp(np.tile((150.0, 200.0, 200.0), 4), motor_indices)
    robot.set_dofs_kv(np.tile((8.0, 10.0, 10.0), 4), motor_indices)
    robot.control_dofs_position(target_pos, motor_indices)

    steps = min(args.steps, 10) if "PYTEST_VERSION" in os.environ else args.steps
    for _ in range(steps):
        scene.step()

    print("Model mass (kg):", robot.get_mass())
    print("Motor torque bounds (N m):", robot.get_dofs_force_range(motor_indices))
    print("Final base position (m):", robot.get_pos())


if __name__ == "__main__":
    main()
