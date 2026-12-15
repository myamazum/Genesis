# Third-party quadruped assets

Genesis code is licensed under Apache-2.0. The licenses below apply to the
additional quadruped models, including their meshes and textures.

| Model | Upstream repository and revision | Rights holder | Asset license |
| --- | --- | --- | --- |
| Unitree B2 | [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/b2) | HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics), 2016–2024 | [BSD-3-Clause](genesis/assets/xml/unitree_b2/LICENSE) |
| ANYmal C | [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/anybotics_anymal_c) | ANYbotics AG, 2020 | [BSD-3-Clause](genesis/assets/xml/anybotics_anymal_c/LICENSE) |
| MEVIUS | [haraduka/mevius](https://github.com/haraduka/mevius/tree/35fdb6ca6b9e0f4fb441126ec95b88e1c5586cad) | Kento Kawaharazuka, 2024 | [MIT](genesis/assets/xml/rt_mevius/LICENSE) |

The B2 and ANYmal C files are unchanged. The standalone MEVIUS model combines
the robot MJCF with the scene's actuators and the visual meshes from the URDF.
The [MEVIUS README](genesis/assets/xml/rt_mevius/README.md) lists the source files and changes.

When redistributing these assets, include the original copyright notices,
license terms and disclaimers in both source and binary packages. Some meshes
display manufacturer logos. The copyright licenses do not establish permission
to use those marks in advertising or imply endorsement.

## Optional Mujina local model (not redistributed)

[rt-net/mujina_ros](https://github.com/rt-net/mujina_ros/tree/7708dee6cfa099e175bae8092b8ce0c3d1a4ccb1)
publishes its repository under MIT, but its README specifically identifies
CAD by Noriaki Nakagawa and states RT has permission to use it.
The original [Mujina_Hardware CAD repository](https://github.com/noriakinakagawa/Mujina_Hardware)
is licensed under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/).
The scope of any additional permission for redistribution of derived STL and
MJCF under MIT has not been verified. This repository excludes the
Mujina XML, CAD, meshes and derived models.

After reviewing the source terms, run these commands from the Genesis repository
root. The converter writes a new XML file outside the repository and references
the original visual meshes by absolute path. Keep the source checkout in place.

```bash
git clone https://github.com/rt-net/mujina_ros.git ../mujina_ros
git -C ../mujina_ros checkout 7708dee6cfa099e175bae8092b8ce0c3d1a4ccb1
python tools/prepare_mujina_mjcf.py --source ../mujina_ros --output ../mujina.xml
python examples/locomotion/japanese_quadrupeds_mjcf.py mujina --model-file ../mujina.xml --vis
```

Keep the generated XML and meshes out of commits and releases until the
redistribution terms have been clarified.
