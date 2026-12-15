# ANYmal C Description (MJCF)

This is the ANYmal C model from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/anybotics_anymal_c)
at commit `c78175e250ba36b0c131b8886bdce64eb77bb22a`, derived from
[ANYbotics' public URDF description](https://github.com/ANYbotics/anymal_c_simple_description).
The MJCF robot and scene files, mesh geometry and textures are unchanged. See the [BSD-3-Clause License](LICENSE).

The existing Genesis URDF model at `urdf/anymal_c/urdf/anymal_c.urdf` remains available.

## Usage

Use `gs.morphs.MJCF(file="xml/anybotics_anymal_c/anymal_c.xml", default_armature=None)` with a separate Genesis ground plane.
The explicit `default_armature=None` retains zero motor armature from the source instead of Genesis's usual default.
The Menagerie scene is included for reference MuJoCo simulations.

```sh
python examples/locomotion/anymal_c_mjcf.py
python examples/locomotion/anymal_c_mjcf.py --vis
```

The example configures the elliptic friction cone, torsional and rolling friction and impedance ratio explicitly,
because the MJCF world-level options are not imported as Genesis scene options.
It initializes an in-range posture using the joint values from the source model's MJX standing keyframe.
It keeps the initial base orientation from the MJCF and holds the joint targets without a balance controller.

## Model parameters

| Parameter | Source MJCF |
| --- | --- |
| Model mass | 44.96518 kg |
| Floating base | 6 DOFs |
| Actuators | 12 position-controlled joints |
| Maximum commanded joint torque | 80 N m per motor |
| Position gain | 100 N m/rad |
| Passive joint damping | 1 N m s/rad |
| Passive Coulomb friction (frictionloss) | 0.1 N m |
| Armature | 0 kg m² |
| Position command range | -6.28 to +6.28 rad |
| Foot contact friction | sliding 0.8, torsional 0.02 m, rolling 0.01 m |

## Control limits

The HFE and KFE limits of ±9.42478 rad apply to the simulation. The Genesis
position controller does not automatically clip targets to the MJCF command
range. Keep position commands within ±6.28 rad and respect each joint's limits.

The model omits measured torque–speed curves, thermal and power limits, and
sensor interfaces. The parameter tests compare model properties only. Contact
trajectories can differ between Genesis and MuJoCo.
