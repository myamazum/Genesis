# Go2 の歩行学習

[実行環境](README.md#実行環境)を準備し、仮想環境を有効にしてから Genesis のルートで実行する。

```bash
python -m pip install 'rsl-rl-lib>=5.0.0' tensordict tensorboard
```

ここでは Go2 のニューラルネットワーク方策を PPO で学習する。周期的な足先軌道を使って機体ごとに歩容を調整する場合は、[Go2 のトロット歩容を他機種に移す](gait-transfer.md)を参照。

## CPU で学習と推論を試す

```bash
python tools/check_go2_training.py --output ../go2-candidate-run
```

[検査スクリプト](../../../tools/check_go2_training.py)は、8環境で各24ステップのデータ収集と PPO による方策更新を2回繰り返す。最後のチェックポイントを読み込み、さらに24ステップ推論する。

成功すると `Go2 training and 24-step checkpoint inference passed` と表示される。指定した出力先にチェックポイントと `summary.json` が残る。再実行時には新しいディレクトリ名を指定する。

## モデル追加前後を比較する

同じ Python 環境で、モデル追加前の Go2 と現在の Go2 に同じ検査スクリプトを適用する。下記のコマンドは隣接ディレクトリに比較用の作業ツリーと2組の試験結果を作る。直前の単独試験を実行していなくてもよい。

```bash
check_script="$PWD/tools/check_go2_training.py"
git worktree add --detach ../genesis-go2-baseline d06f5f8d7685833a73f795ecde869d19d7dccbc9
(
  cd ../genesis-go2-baseline &&
  python "$check_script" --output ../go2-reference-run
)
python "$check_script" --output ../go2-compared-run \
  --reference ../go2-reference-run/summary.json
```

比較に合格すると `Baseline comparison passed` と表示される。比較対象、許容差、実測値は[試験結果](evaluation.md#go2-の短時間学習)を参照。

## GPU で学習する

[学習スクリプト](../../../examples/locomotion/go2_train.py)は同名の `logs/<実験名>` を削除してから学習を始める。**既存の結果を残す場合は、未使用の実験名を選ぶ。**

```bash
python examples/locomotion/go2_train.py -e go2-regression-seed1 -b 4096 --max-iterations 101 --seed 1
```

この設定では並列環境数は4,096、学習の反復回数は101回。学習後に `logs/go2-regression-seed1/` の `cfgs.pkl` と `model_100.pt` を確認する。

## 歩行を画面で確認する

GUI を使える環境で、学習時と同じ実験名を指定する。自分で作成した信頼できる学習結果を使用する。

```bash
python examples/locomotion/go2_eval.py -e go2-regression-seed1 --ckpt 100
```

[評価スクリプト](../../../examples/locomotion/go2_eval.py)は CPU 上で1機を動かし、画面に表示する。終了するには Ctrl+C を押す。速度追従誤差や転倒率の集計は[今後の実装項目](roadmap.md)に含めている。
