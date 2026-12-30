# Picoban · MuJoCo

[胴体奥行83.8 mmのPicoban](../cad/body/) を、床に固定しない18軸モデルで動かします。Ubuntu 24.04、Docker Engine、Compose v2を想定しています。CPUとMesaのソフトウェア描画で実行でき、NVIDIA GPUは不要です。シミュレーション専用で、実機には接続しません。

## 最初の実行

リポジトリのルートから実行します。CADのあるブランチを使ってください。

```bash
cd picoban/simulation
sh smoke.sh
```

イメージをビルドし、テスト、歩行判定、動画生成、動画の読み取りまで行います。出力は [out/walk.mp4](out/) と `out/r97.xml` です。MJCFのSTL参照は生成した環境の絶対パスです。ホスト側で使う場合はホスト上で再生成します。

## 動作の選択

```bash
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"
docker compose build
docker compose run --rm sim python run.py stand
docker compose run --rm sim python run.py walk --record out/walk.mp4
docker compose run --rm sim python run.py front --record out/front.gif
docker compose run --rm sim python run.py back --record out/back.mp4
docker compose run --rm sim python run.py walk --torque 0.28 --friction 0.7 --battery-g 35
docker compose run --rm sim python -m unittest -v
```

- `stand` は直立、`walk` は前進、`front` はうつ伏せ、`back` は仰向けからの起き上がりです。最初の0.6秒は目標角ゼロで床になじませます。
- 録画もビューアも指定しなければ、描画メッシュを省略して物理計算だけを行います。出力JSONの `success` は姿勢と接地の判定です。失敗を終了コード1にするには `--require-success` を指定します。
- 最後の0.5秒間、股ヨー基準の高さ130 mm超、胴体傾斜15°未満、両足裏だけが床に接触することを立位条件とします。歩行はさらに全区間の高さ105 mm超、初期整定後の前進100 mm超を要求します。足滑りの有無までは判定しません。

### デスクトップ表示

LinuxのX11またはXWayland上で、ホストに `xauth` を用意します。現在のディスプレイ用の認証情報だけを一時ファイルで渡します。

```bash
sh viewer.sh walk
```

左ドラッグで回転、スクロールで拡大縮小できます。最終姿勢で止まるので、ウィンドウを閉じて終了します。描画が遅い場合は動画を出力してください。

### Dockerを使わずに実行

Python 3.12を用意し、録画時はFFmpegとMesaのEGLをインストールします。

```bash
python3.12 -m venv /tmp/picoban-mj
. /tmp/picoban-mj/bin/activate
pip install -r requirements.txt
python -m unittest -v
MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 python run.py walk --record out/walk.mp4
```

## 物理モデルと検証の範囲

[model.py](model.py) がMJCFを生成します。前方 +X、左 +Y、上 +Z、直立角をゼロとし、内部はm・kg・radです。CADのSTLは見た目に使い、接触は箱とカプセルで近似します。腕のSTLには組立位置への平行移動を加えます。背面カバーは最後端X=−47 mmの四角い縁、前面はX=+36.8 mmです。左右脚間、腕と脚、胴体と一部リンクの接触を有効にしています。全組み合わせの干渉検査には使えません。

| 項目 | 初期設定 |
|---|---|
| 計算刻み | 2 ms、implicitfast |
| 推定総質量 | 749 g、腹部バッテリ29 g（実測）を含む |
| 位置制御 | Kp 4 N·m/rad、Kv 0.022 N·m·s/rad、トルク上限 ±0.32 N·m |
| 床の滑り摩擦係数 | 0.8 |
| センサ | 頭部の3軸角速度と3軸加速度 |

重さ、摩擦、可動域、サーボのゲインは仮定です。XL330の実測速度特性、通信遅延、電流、発熱、ケーブル張力、IMUノイズは未反映です。実機にCSVを送らないでください。

[motions](motions/) の `walk` は旧モデルの試行用指令、`front` と `back` は現在の胴体と前腕に合わせて作った指令です（目標速度は3 rad/s以下）。20 msごとに取り出して、時刻（秒）とサーボID順の目標角（度）に変換したものです。物理ステップ間は線形補間します。ID 1–6は左脚、7–12は右脚、13–15は右腕、16–18は左腕です。MuJoCoの関節配列順とは異なるため、IDはアクチュエータの `id1` ～ `id18` で参照します。

標準条件の参考値は直立成功、歩行前進約291 mm、右ずれ約14 mmです。うつ伏せ・仰向けとも約8秒の指令で起き上がります（うつ伏せは、揺れが収まるまで最後に1.5秒立ち続けます）。床の摩擦0.6〜1.2、サーボのトルク0.27〜0.34 N·m、胴体の重さ±7%、最初の傾きを同時に変えた32条件では、うつ伏せが31回、仰向けが32回成功しました。

## Gymnasium

[env.py](env.py) の `PicobanEnv` は50 Hzで立位を維持するタスクです。行動はID順の18次元float32、各軸の下限、ゼロ、上限を−1、0、1に対応させます。観測は関節角18、関節速度18、胴体座標の上方向3、角速度3、加速度3の計45次元です。学習済み方策は含みません。

```python
from env import PicobanEnv

env = PicobanEnv()
obs, info = env.reset(seed=0)
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
env.close()
```

形状と派生モーションは [Microban](https://github.com/Rhoban/microban) © 2026 Marc Duclusaud を基にしたPicoban用の変更を含みます。[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)
