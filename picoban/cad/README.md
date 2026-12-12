# Picoban 試作部品

[全体モデル（GLB）](picoban.glb)　直立時の全高273.2 mm、全幅166 mm、奥行83.0 mm。

![斜め前・正面・右側面](assembly.png)

[左脚の嵌合試験片](leg/tests/left_hip_fit_8mm.stl)を先に試せます。左右はロボット自身から見た向きです。正面から見て向かって右が `left_` です。

|フォルダ|内容|
|---|---|
|[head](head/)|32 mm角の中空頭部と長さ8.625 mmの首。頭部の前後貫通穴は18 mm角|
|[body](body/)|幅90 mmの胴体、前面は厚さ2 mmの固定壁。背面のみ機体右ヒンジの片開きドア|
|[arm](arm/)|左右の肩、上腕、前腕。肩は上下の張り出しを除去済み|
|[leg](leg/)|左右の股関節から足裏まで。試験片は tests に分離|

## 左脚の部品表

|印刷用STL|部品|個数|
|---|---|---:|
|[left_hip.stl](leg/left_hip.stl)|股関節ヨーブリッジ|1|
|[left_hip_block.stl](leg/left_hip_block.stl)|股関節サーボ受け|1|
|[left_hip_spacer.stl](leg/left_hip_spacer.stl)|股関節スペーサー|1|
|[left_thigh.stl](leg/left_thigh.stl)|大腿リンク|1|
|[left_shin_knee.stl](leg/left_shin_knee.stl)|すね・膝受け|1|
|[left_ankle_block.stl](leg/left_ankle_block.stl)|足首サーボ受け|1|
|[left_ankle_spacer.stl](leg/left_ankle_spacer.stl)|足首スペーサー|1|
|[left_foot.stl](leg/left_foot.stl)|足部|1|
|[left_sole.stl](leg/left_sole.stl)|足裏|1|
|[left_idle_horn.stl](leg/left_idle_horn.stl)|アイドルホーン|2|
|[left_idle_cap.stl](leg/left_idle_cap.stl)|アイドルキャップ|2|
|[horn_shim_2mm.stl](leg/horn_shim_2mm.stl)|ホーン用シム|6|
|合計|12種類|19点|

試験片は合計に含みません。シムは股・膝・足首のピッチ軸に各2枚を想定し、厚さは実測に合わせます。左右共通のシムも印刷対象です。

### 別途用意するもの

- XL330 × 6（股ヨー・ロール・ピッチ、膝ピッチ、足首ピッチ・ロール）。股ヨーの1台は胴体側に固定します。胴体へ取り付ける場合は [フレーム](body/frame.stl) も必要です。
- 各軸の出力ホーン、固定ねじ、ケース取付ねじ、接続ケーブル。付属品を確認してください。ねじ長・本数、ケーブル長と配線経路は未確定です。

寸法は mm。機体の座標は X が前、Y が左、Z が上。STL は組立時の座標を含むため、スライサーでは個別オブジェクトとして読み込み、ベッドに接地・整列してください。アイドル部品は配布元のローカル座標です。

XL330 は肩と肘に片側3個、脚に片側6個（胴体内の股ヨーを含む）の計18個。ケース嵌合の設計値は片側0.15 mm。サーボ、電子機器、配線、締結金具のダミーは造形用ファイルに含めていません。前腕、脚リンクのホーン締結、扉の保持・抜け止め、配線、強度と可動時の干渉は未検証です。組立用の最終版ではありません。

## 採用した直立姿勢

- 左右の膝サーボの長辺を床に対して垂直に配置。股関節と足首のサーボ受けの後端はいずれも X = −25.25 mm で、前後の差は 0 mm。足部やホーンはこの基準面に含みません。
- 機体の +Y 軸まわりを正とし、膝サーボ垂直・大腿がほぼ鉛直の旧姿勢を基準に、左右とも股ピッチ −21.7834°、膝 +21.7834°、足首ピッチ 0°。これはCAD上の相対角度です。実機では各サーボの原点と正方向を確認してください。
- 股関節、膝、足首のピッチ軸の中心は片脚あたり順に (X, Z) = (12.75, −21.40), (30.75, −61.05), (12.75, −119.05) mm。Y は左 +28 mm、右 −28 mm。
- 両持ちのブリッジを維持。股ロールだけを左右それぞれ外転方向に 1° 刻みで動かすと、両脚とも 29° で初めて大腿と股ヨーブリッジの交差を検出しました。28° までの 1 mm クリアランスは未保証です。

## 腕と起き上がり

肩・上腕・前腕は従来寸法を維持。[第29回 ROBO-ONE Light 規則 5.6(a)](https://github.com/nishibra/ROBO-ONE_rule/blob/main/29thROBO_ONE_Light_rule_v1.md) の上限は左右の付け根の中点から各手先まで 250 mm。肩ロール軸の左右位置を ±65.5 mm とし、腕を真横に伸ばすと 65.5 + 107 = 約172.5 mm。実機の審査値は未確認です。

簡易接触形状の18軸 MuJoCo モデルで、うつ伏せ・仰向けから脚を開く動作を各7通り試しました。各軸のトルク上限 0.32 N·m、床摩擦係数 0.8、各試行 5.2 秒。直立開始では立位を維持し、寝姿勢からの起立は両方向とも未達成です。自己干渉は動力学モデルに含めていません。

## 出典と利用条件

[Microban](https://github.com/Rhoban/microban) © 2026 Marc Duclusaud を基に、中空頭部、胴体・扉、肩、短縮リンク、足裏、サーボ受けと嵌合寸法を変更しました。アイドルホーンとキャップは [配布元のSTL](https://github.com/Rhoban/microban/tree/d0a128d180ecfce69eaaf31b295a0fce31280bfd/cad/stl) を左右別にリネームしています。`picoban/cad/` の造形データ・図は [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) で配布します。[原作者のライセンス](https://github.com/Rhoban/microban/blob/main/LICENSE)
