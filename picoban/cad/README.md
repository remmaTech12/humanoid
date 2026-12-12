# MB90 試作部品

![斜め前・正面・右側面](assembly.png)

[左脚の嵌合試験片](leg/tests/left_hip_fit_8mm.stl)を先に試せます。左右はロボット自身から見た向きです。正面から見て向かって右が `left_` です。

|フォルダ|内容|
|---|---|
|[head](head/)|32 mm角の中空頭部と首。頭部の前後貫通穴は18 mm角|
|[body](body/)|幅90 mmの胴体、前後片開きドア、上下のヒンジピン。前は機体左、後ろは機体右にヒンジ|
|[arm](arm/)|左右の肩、上腕、前腕。肩は上下の張り出しを除去済み|
|[leg](leg/)|左右の股関節から足裏まで。試験片は tests に分離|

寸法は mm。造形データは STL 形式です。各部品は原則1個ずつ。脚の idle_horn と idle_cap は片脚につき各2個です。機体の座標は X が前、Y が左、Z が上。STL は組立時の座標を含むため、スライサーでは個別オブジェクトとして読み込み、ベッドに接地・整列してください。アイドル部品は配布元のローカル座標です。

XL330 は肩と肘に片側3個、脚に片側6個（胴体内の股ヨーを含む）の計18個。ケース嵌合の設計値は片側0.15 mm。サーボ、電子機器、配線、締結金具のダミーは造形用ファイルに含めていません。前腕、脚リンクのホーン締結、扉の保持・抜け止め、配線、強度と可動時の干渉は未検証です。組立用の最終版ではありません。

## 出典と利用条件

[Microban](https://github.com/Rhoban/microban) © 2026 Marc Duclusaud を基に、中空頭部、胴体・扉、肩、短縮リンク、足裏、サーボ受けと嵌合寸法を変更しました。アイドルホーンとキャップは [配布元のSTL](https://github.com/Rhoban/microban/tree/d0a128d180ecfce69eaaf31b295a0fce31280bfd/cad/stl) を左右別にリネームしています。`picoban/cad/` の造形データ・図は [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) で配布します。[原作者のライセンス](https://github.com/Rhoban/microban/blob/main/LICENSE)
