# 機体モデル

全機体とも胴体は空間内を自由に移動し、各脚に3つの駆動関節がある。表の総質量は Go2 では URDF の各リンクの質量、ほかの4機種では MuJoCo が MJCF から読み込んだ各剛体の質量を合計し、0.001 kg 単位に丸めた値である。

| 機体 | モデルの総質量 | 形式・出典 | 配布 |
| --- | ---: | --- | --- |
| [Unitree Go2](../../../genesis/assets/urdf/go2/urdf/go2.urdf) | 15.019 kg | 既存の歩行学習用 URDF | 同梱 |
| [Unitree B2](../../../genesis/assets/xml/unitree_b2/README.md) | 83.498 kg | Unitree 公式 MJCF | BSD-3-Clause |
| [ANYmal C](../../../genesis/assets/xml/anybotics_anymal_c/README.md) | 44.965 kg | MuJoCo Menagerie の MJCF | BSD-3-Clause |
| [MEVIUS](../../../genesis/assets/xml/rt_mevius/README.md) | 16.367 kg | 研究用の公開 MJCF と URDF の表示用メッシュ | MIT |
| [Mujina](README.md#mujina-の準備) | 11.664 kg | RT の公開モデルから生成した MJCF | ローカル生成のみ |

追加モデルの出典、変更内容、ライセンス原文は[配布条件一覧](../../../THIRD_PARTY_QUADRUPED_ASSETS.md)に記載している。実機との質量差や関節応答の差は未測定。

## 関節の対応とトルク上限

「脚の順序」はサンプルが目標角度を並べる順序を示す。トルク上限は、各脚の関節順に並べた絶対値。Go2 は URDF の `effort`、B2 はモータの `ctrlrange`、ANYmal C は `forcerange`、MEVIUS と Mujina は `actuatorfrcrange` を参照した。

| 機体 | 脚の順序 | 各脚の関節順 | 上限 [N·m] |
| --- | --- | --- | --- |
| Go2 | FR, FL, RR, RL | hip, thigh, calf | 23.7, 23.7, 35.55 |
| B2 | FR, FL, RR, RL | hip, thigh, calf | 200, 200, 300 |
| ANYmal C | LF, RF, LH, RH | HAA, HFE, KFE | 80, 80, 80 |
| MEVIUS | FR, FL, BR, BL | collar, hip, knee | 25, 25, 25 |
| Mujina | FR, FL, RR, RL | collar, hip, knee | 12, 12, 24 |

モデル上の上限から、実機の連続定格トルクや高速回転時に出せるトルクは決まらない。モータや減速機の比較には、トルクと回転速度の関係、損失、温度上限などのデータが別途必要になる。

## 機体ごとの注意点

- **Go2**　[歩行環境](../../../examples/locomotion/go2_env.py)は20 ms ごとに目標角度を更新し、各周期を2回に分けて積分する。行動には1周期の遅れを設けている。
- **B2**　MJCF の関節の出現順は FL, FR, RL, RR で、モータの順序と異なる。[制御例](../../../examples/locomotion/b2_joint_control.py)は関節名で対応付ける。膝の可動範囲は −2.82〜−0.43 rad で、初期値の 0 rad と `home` の −2.84 rad がともに範囲外のため、例では −1.6 rad から開始する。元の MJCF では減衰と `armature` が浮動基部にも適用される。
- **ANYmal C**　[制御例](../../../examples/locomotion/anymal_c_mjcf.py)は `default_armature=None` を指定して元の値を保ち、摩擦条件をシーン側で設定する。[既存の URDF](../../../genesis/assets/urdf/anymal_c/urdf/anymal_c.urdf)も使用できる。
- **MEVIUS・Mujina**　大腿部には表示用メッシュがあるが、衝突判定用の形状がない。大腿部と障害物の接触を扱う場合は、衝突形状を追加して接触位置と反力を検証する。MEVIUS は研究用の公開設計に基づいており、RT 製品との仕様差は未確認。
