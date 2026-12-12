# 左脚の試し刷り

最初は [left_hip_fit_8mm.stl](tests/left_hip_fit_8mm.stl) だけを印刷してください。左の股関節ブロックから底を除いて切り出した試験片です。実寸 50.5 × 27 × 8 mm。平らな切断面を下に、倍率100%で造形します。直交する2つの穴（20.30 × 23.30 mm）にXL330の軸から遠い端を一つずつ浅く差し、無理なく抜き差しできるか確認します。底面の太りや反りでもきつさは変わります。

## 左脚の試作部品表

|ファイル|数|対象|
|---|---:|---|
|left_hip.stl|1|胴体下の股関節ブラケット|
|left_hip_block.stl|1|股関節の直交サーボ受け|
|left_hip_spacer.stl|1|股関節用スペーサ|
|left_thigh.stl|1|大腿。ホーン締結穴は未加工|
|left_shin_knee.stl|1|膝受け一体のすね。ホーン締結穴は未加工|
|left_ankle_block.stl|1|足首の直交サーボ受け|
|left_ankle_spacer.stl|1|足首用スペーサ|
|left_foot.stl|1|足首ブラケットと足板|
|left_sole.stl|1|接地面 60 × 36 × 2 mm|
|left_idle_horn.stl|2|股関節・足首に各1|
|left_idle_cap.stl|2|股関節・足首に各1|

試験片を除くと片脚11種類、13個です。右脚は left_ を right_ に変更して同数。股関節と足首のスペーサは別ファイルです。スライサーで全STLを単一パーツとして結合しないでください。

**組立前の注意**　現時点で全数印刷しても脚を駆動できません。大腿とすねは形状確認用です。膝受けの抜け止め、リンク締結、ケーブル経路、アイドル側の穴径とねじ・キャップの実物合わせが必要です。サーボは片脚6個（股ヨーは胴体側）。出力ホーン、ねじ、配線などは別途用意します。

原型 [Microban](https://github.com/Rhoban/microban) © 2026 Marc Duclusaud。短縮リンク、足板、嵌合を変更。アイドル部品は原形。造形データは [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)。
