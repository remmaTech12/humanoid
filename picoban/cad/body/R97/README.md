# R97　胴体と顔の組み立て

[全身GLB](Picoban_R97.glb) · [組立STEP](R97_Assembly.step) · [RD1寸法図](https://www.switchcomp.com/switches-docs/rocker-switch/RD1-1A-DC-1-B.pdf) · [全身部品一覧](../../README.md)

![胴体の側面比較](Picoban_R97.png)

右のR97が採用形状です。胴体は前端X=35.5、後端X=−56.5で奥行92 mm。STEPは下表の4部品、GLBは電子部品と配線の配置を含む全身です。

| 部品 | STL | STEP | 仮止めねじの候補 |
|---|---|---|---|
| フレーム | [Frame](Frame.stl) | [Frame](Frame.step) | 肩・股ヨーに低頭M2×5を各8本、基板にM2×6を4本 |
| 顔 | [FaceGuard](FaceGuard.stl) | [FaceGuard](FaceGuard.step) | 低頭M2×5を左右各1本 |
| 背面 | [RD1Guard](RD1Guard.stl) | [RD1Guard](RD1Guard.step) | M2×6を4本 |
| 腹部 | [BatteryDoor](BatteryDoor.stl) | [BatteryDoor](BatteryDoor.step) | M2×8を4本 |

各1個。単位はmm。電池・USBを外した状態で作業します。肩は側面、股ヨーは底面から固定します。片側2本のサーボ線を側壁の共通穴に通し、縦長基板のATOMを正面上部に合わせます。顔ガードの左右内面には上部基板固定部を避ける深さ0.6の逃げがあります。設計隙間は0.2です。

背面はRD1-1A-DC-1-Bを外から入れ、内側で付属ナットを取り付けます。取付板厚3.5、穴径12.15、二面幅11.05。取付面X=−37.5、全周ガードの内側26×42、深さ19。両操作位置を含む想定範囲17×27×16.8に対し、ガードとパネルの凸包までの最小距離は2.2です。

腹部のバッテリは25×15×42を想定。仕切り下に電源線を通し、棚下にコネクタを置きます。未接続の状態で前から収まりを確かめ、確認後は取り外します。

## 検証範囲

- CadQuery・NumPy・SciPyで python r97.py を実行すると造形4部品と組立STEPを生成します。4部品間の6組の交差体積は0。バッテリ単体の前方取り出しはフレームに対し0～50 mmを5 mm刻みで確認しました。
- 金属端子の先端から基板まで6.2 mm。絶縁付き端子の仮の占有範囲12×9×5 mmでは残り1.9 mmです。圧着端子は未選定。配線の曲げ、電池保持、ねじの適合、基板の挿入経路、操作性、起き上がりは実物未確認です。[R95基板](../../../electronics/R95/Picoban_R95.kicad_pcb)は未配線箇所があり、製造・通電不可です。

Microban © 2026 Marc Duclusaud / Picoban adaptation / CC BY-NC-SA 4.0
