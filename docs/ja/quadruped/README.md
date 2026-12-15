# 四脚ロボットのシミュレーション

B2、ANYmal C、MEVIUS のサンプルは、平面上で12関節に一定の目標角度を与え、1秒間の姿勢変化を計算する。Mujina は[モデルを生成](#mujina-の準備)してから同じ試験を行う。歩行学習には既存の Go2 の例を使う。

| 調べたいこと | 参照先 |
| --- | --- |
| 各機体の質量、関節の順序、トルク制限、衝突形状 | [機体モデル](models.md) |
| Go2 の学習とチェックポイントの読み込み | [学習手順](training.md) |
| Go2 の周期歩容を B2 などに移す方法 | [ゲイン換算と歩容の調整](gait-transfer.md) |
| モデルの読み込み試験、Go2 の回帰試験、B2 の歩容調整の結果 | [試験結果](evaluation.md) |
| GPU での再現試験と異種機体の協調学習 | [開発計画](roadmap.md) |

## 実行環境

Python 3.12〜3.14 を使用する。以下は Bash の例。モデルを追加した Genesis の作業ディレクトリで、`examples/locomotion/b2_joint_control.py` があることを確認してから実行する。

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install torch
python -m pip install -e .
```

GPU で学習する場合は、上の `torch` のインストールを[使用する GPU に対応した手順](../../../README.md#quick-installation)に置き換える。以降のコマンドはすべてリポジトリのルートで実行する。

## 関節位置制御

```bash
python examples/locomotion/b2_joint_control.py --steps 500
python examples/locomotion/anymal_c_mjcf.py --steps 500
python examples/locomotion/japanese_quadrupeds_mjcf.py mevius --steps 200
```

既定では CPU で計算し、画面は開かない。描画するには `--vis`、GPU を使うには `--gpu` を付ける。

実行後にモデルの総質量、各関節のトルク範囲、胴体の最終位置が表示される。質量とトルク範囲を[機体別の設定値](models.md)と照合する。初期姿勢や制御ゲインは機体ごとに異なる。これらの例では歩行方策を使わない。

## Mujina の準備

[配布元と利用条件](../../../THIRD_PARTY_QUADRUPED_ASSETS.md#optional-mujina-local-model-not-redistributed)を確認する。以下の例では Genesis と同じ親ディレクトリに `mujina_ros` と `mujina.xml` を作成する。

```bash
git clone https://github.com/rt-net/mujina_ros.git ../mujina_ros
git -C ../mujina_ros checkout 7708dee6cfa099e175bae8092b8ce0c3d1a4ccb1
python tools/prepare_mujina_mjcf.py --source ../mujina_ros --output ../mujina.xml
python examples/locomotion/japanese_quadrupeds_mjcf.py mujina --model-file ../mujina.xml --steps 200
```

変換には指定コミットの未変更のモデルファイルが必要で、既存の XML は上書きできない。生成した XML はメッシュを絶対パスで参照する。`mujina_ros` を移動した場合は XML を作り直す。生成物とメッシュは Genesis にコミットしない。
