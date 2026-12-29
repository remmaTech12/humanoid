# 胴体と顔の組み立て

[胴体・顔の組立GLB](body_assembly.glb) · [全身GLB](../picoban.glb) · [RD1寸法図](https://www.switchcomp.com/switches-docs/rocker-switch/RD1-1A-DC-1-B.pdf) · [全身部品一覧](../README.md)

組立手順とねじの種類・本数は [全身組み立てガイド（PDF）](https://github.com/remmaTech12/humanoid/blob/main/picoban/assembly/Picoban_Assembly.pdf) の5・6ページと19～32ページを参照してください。電池・USBを外した状態で作業します。

胴体は前端X=35.5、後端X=−56.5で奥行92 mm。組立GLBは下表の4部品、全身GLBは電子部品と配線の配置を含む全身です。

| 部品 | STL |
|---|---|
| フレーム | [frame](frame.stl) |
| 顔 | [face_guard](face_guard.stl) |
| 背面 | [rd1_guard](rd1_guard.stl) |
| 腹部 | [battery_door](battery_door.stl) |

各1個。単位はmm。顔ガードの左右内面には上部基板固定部を避ける深さ0.6の逃げがあります。設計隙間は0.2です。

電池室の内側の高さは59です（Z=0〜59）。25×15×45のバッテリを左右の受けに載せ、コネクタは受けの間、床の上に収めます。

背面の取付板厚は3.5、穴径12.15、二面幅11.05。取付面X=−37.5、全周ガードの内側26×42、深さ19。両操作位置を含む想定範囲17×27×16.8に対し、ガードとパネルの凸包までの最小距離は2.2です。

## 検証範囲

- 4部品間の6組の交差体積は0。46.4×26×16 mmの箱を電池に見立て、前方への取り出しをフレームに対し0～50 mmの範囲で確認しました。コネクタの寸法（18.2×10.5×6.4）はXT30相当の仮値です。
- 金属端子の先端から基板まで6.2 mm。絶縁付き端子の仮の占有範囲12×9×5 mmでは残り1.9 mmです。圧着端子は未選定。配線の曲げ、電池保持、ねじの適合、基板の挿入経路、操作性、起き上がりは実物未確認です。[縦長基板](../../electronics/README.md)は未配線箇所があり、製造・通電不可です。

Microban © 2026 Marc Duclusaud / Picoban adaptation / CC BY-NC-SA 4.0
