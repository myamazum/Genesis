# MEVIUS (research robot)

The model is adapted from the public design by Kento Kawaharazuka:
https://github.com/haraduka/mevius (commit
`35fdb6ca6b9e0f4fb441126ec95b88e1c5586cad`).
The parameters describe the research design. Differences from RT Corporation
production units have not been measured.
The source files are distributed under the [MIT license](LICENSE).

- `upstream/mevius.xml` and `upstream/scene.xml`: unchanged source XML files from `models/`.
- `mevius.xml`: standalone MJCF for Genesis and MuJoCo. The timestep and position
  actuators are copied from the source scene; its ground, obstacle and standby
  keyframe are not part of the standalone robot. The kinematic tree, inertial
  and collision geometry parameters are preserved.
- `assets/`: 13 unchanged visual STL meshes from `models/meshes/`. Visual-only
  geoms use the original URDF transforms; all existing collision geoms are
  preserved (group 3 hides most of them visually, and group 0 keeps foot tips visible).

Model mass is 16.366599 kg. There are 12 actuated hinges and a floating base
(nq=19, nv=18). The source scene uses kp=50/50/30 N m/rad and
kv=2/2/0.5 N m s/rad for collar/hip/knee; joint actuator torque limits
are +/-25 N m. Motor armature is 0.00414 kg m^2 per joint.

The thigh meshes are visual only. Add and validate thigh collision geometry
before studying thigh impacts. The model does not specify measured torque–speed curves.

Load with `gs.morphs.MJCF(file="xml/rt_mevius/mevius.xml", default_armature=None)`.
Use timestep 0.005 s for the source scene setting.
Run the example from the repository root.

```sh
python examples/locomotion/japanese_quadrupeds_mjcf.py mevius -v
```
