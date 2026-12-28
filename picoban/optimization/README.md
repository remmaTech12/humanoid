# Picoban 起き上がり最適化

仰向けから直接立てる確率を上げつつ、うつ伏せからの復帰を維持する設計と動作を探します。前腕長は固定です。既存のCADや実機に書き込む処理はありません。

## Ubuntu / Python 3.12

リポジトリのルートから実行します。NVIDIAドライバが認識され、WarpがCUDAを使える環境が必要です。初回はカーネルをコンパイルします。

```bash
cd picoban/optimization
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest
nvidia-smi
python -c 'import warp as wp; wp.init(); assert wp.is_cuda_available()'
python search.py --device cuda --pop 4 --trials 2 --generations 1 --select 4 --test 8 --out runs/smoke
```

本探索は次のコマンドで実行します。出力先は毎回新しい名前にしてください。

```bash
python search.py --device cuda --out runs/joint
python search.py --device cuda --group motion --out runs/motion
python search.py --device cuda --group shoulder_x,shoulder_z --out runs/shoulder
```

- 既定値は32候補 × 8条件 × 10世代。1姿勢あたり256世界を並列計算します。VRAM不足ならまず `--pop 8 --trials 4` に下げます。CPUの並列数は `--workers 6` で変更できます。
- `--group design` で機構だけ、`--group motion` で動作とIMUゲインだけを探索します。個別指定は model.py の SPACE を参照してください。
- `--device cpu` は全段階で通常のMuJoCoを使います。`--device warp-cpu` はWarp実装をCPUで点検する低速なモードです。CUDAが使えない場合に自動でCPUに切り替わることはありません。
- 既存の腕長比較に使った現状条件を再現するには `python search.py --device cpu --replay --out runs/replay` を実行します。参照結果は仰向け直接141、うつ伏せ196、再試行込み196（各200条件）。計算環境による差が出る場合があります。

## 何を動かすか

hybrid.xml と hybrid.npz は前回の比較用の簡略モデルと動作データです。胴体90×70×55 mm、電池30 g込み674 g、膝上限60°、4 ms刻み、18軸、出力制限±0.32 N·m。胴体座標は前が＋X、上が＋Zです。肩・脚の取り付け位置は左右対称に変更します。

|変数|初期値|探索範囲|
|---|---:|---:|
|肩の前後・上下位置 mm|+2, 0|−4〜6, −4〜4|
|電池中心の前後・上下位置 mm|1, 27|−11〜3, 23〜39|
|頭の一辺 mm|32|24〜36|
|股ヨー軸を含む脚全体の前後移動 mm|0|−4〜4|
|足首に対する足裏の前後移動 mm|0|−5〜5|
|肩・肘・股・膝・足首のピッチ指令補正 °|0|各−10〜10|
|IMU補正ゲイン倍率|1|0.7〜1.3|

頭の下面を固定し、質量を辺長の二乗に比例させます。重心は各部の配置と質量から再計算します。動作は仰向けとうつ伏せで独立に、床を押す区間の指令に滑らかな山形の補正を加えます。IMUは12 ms遅延、8 ms更新、角度と角速度のノイズ標準偏差は0.5°と3°/sです。

## 探索と判定

1. 交差エントロピー法で上位約20%から次世代を生成。各世代で全候補に同じ床摩擦0.75〜0.95、位置ゲイン4.56〜5.04、IMUノイズを与えます。Warpは反復上限40、末尾1秒の高さと傾きから近似スコアを計算します。search.csv のWarp値は成功率として使えません。
2. 現状と各世代の上位2件を別の24条件（--select）でCPU判定。評価値は「仰向け直接成功率＋0.5×うつ伏せ成功率−2×うつ伏せ成功率の95%からの不足分」。同点では現状に近い案を優先します。再試行は順位に含めません。
3. 案を固定してから未使用の200条件（--test）を現状案と共通にしてCPUで比較。MuJoCoの反復上限10、末尾1秒の全250ステップで胴体基準点の高さ135 mm超、傾き8°未満、床接触は左右の足裏のみで成功。仰向け失敗時は最終ピッチの絶対値が55°を超えた場合に限り、必要なら寝返りを入れてうつ伏せ動作を1回試します。

まず report.json で baseline と selected の successes、直立時の重心、質量、採用値を比較します。test.csv は条件ごとの成否、selection.csv はCPUでの順位です。各案のXMLとNPZも出力します。NPZの ini は初期姿勢、u は指令角（rad）、g は補正係数、r は姿勢参照、末尾0は仰向け、1はうつ伏せ、roll は寝返りです。探索結果が現状を下回る場合もあります。複数案を見て調整した後は新しい --seed で再確認してください。

箱形の接触モデルです。電池は慣性のみで、基板や配線との干渉、造形可否、サーボの速度依存性、電圧降下や発熱は判定しません。候補はシミュレーション用です。実機へ直接送らないでください。

機体モデルは [Microban](https://github.com/Rhoban/microban) © 2026 Marc Duclusaud を基にしたPicobanを簡略化し、寸法・軸構成・質量を変更しています。モデルは [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) で配布します。
