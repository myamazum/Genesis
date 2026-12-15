# Unitree B2 Description (MJCF)

The model comes from [Unitree Robotics' official unitree_mujoco repository](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/b2)
at commit `1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d`. The original `b2.xml`, `scene.xml` and all 31 referenced meshes are unchanged.
The assets are distributed under the [BSD 3-Clause License](LICENSE).

## Usage

Load the robot alone using `gs.morphs.MJCF(file="xml/unitree_b2/b2.xml")`, add a separate Genesis ground plane,
and set an initial joint configuration after building the scene. The source `scene.xml` is retained for MuJoCo comparisons and contains terrain obstacles.

Run the joint position control example from the repository root.

```sh
python examples/locomotion/b2_joint_control.py
python examples/locomotion/b2_joint_control.py --vis
```

The example selects all 12 motors by joint name in the Unitree actuator order (FR, FL, RR, RL, each hip/thigh/calf).
MJCF kinematic joint traversal instead uses FL, FR, RL, RR. The named mapping avoids applying a torque to the wrong leg.

## Model parameters

| Parameter | Value in the official MJCF |
| --- | --- |
| Floating base | 6 DOFs (7 position coordinates) |
| Actuated joints | 12 revolute joints |
| Total model mass | 83.498292 kg |
| Hip / thigh motor range | -200 to +200 N m |
| Calf motor range | -300 to +300 N m |
| Joint damping | 1 N m s/rad |
| Joint armature | 0.1 kg m² |

## Initial pose and dynamics

The calf joints accept −2.82 to −0.43 rad. Both the default angle (0 rad) and
the `home` keyframe (−2.84 rad) fall outside this range. The example starts at
−1.6 rad and holds the target joint angles with example PD gains. It has no
balance controller or walking policy.

The source MJCF also applies damping and armature to the floating base.
Genesis flags these settings as non-physical. The original values are retained
for comparison with MuJoCo.

The parameters describe the published simulation model. Unitree servo gains,
measured torque–speed curves, thermal limits and electrical power limits
would require separate measurements or specifications. Configure Genesis
sensors separately if you need the signals declared in the MJCF.
