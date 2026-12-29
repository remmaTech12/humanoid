# Picoban R97　背面を10 mm短縮する試作案

![側面と背面](Picoban_R97.png)

[全身3D](Picoban_R97.glb) · [背面パネル STL](RD1Guard.stl) · [STEP](RD1Guard.step) · [RD1寸法図](https://www.switchcomp.com/switches-docs/rocker-switch/RD1-1A-DC-1-B.pdf)

[R96](../R96/) の背面パネルだけを交換する。腹部ドア、フレーム、基板位置と背面の4本のねじ位置は共通。取付面 X=-37.5、ガード後端 X=-56.5、腹部先端 X=35.5。胴体奥行92 mm。足先を含む全身奥行100.2 mm。

- 取付板厚3.5 mm。全周ガードの内側26×42 mm、取付面から19 mm。操作部の想定範囲17×27×16.8 mmに対し、ガードとパネルの凸包まで最小2.2 mm。実物の操作性、たわみ、転倒、起き上がりは未確認。
- 無通電の寸法確認用。長い端子先端はX=-9.8、基板裏面はX=-3.6。R96の端子用空間をそのまま移すと基板に2.1 mm重なる。絶縁付き端子の仮の占有範囲を奥行12×幅9×高さ5 mmとした場合、基板まで1.9 mm。対応端子は未選定。実物の被覆と配線の曲げ代を確認するまで通電不可。GLBの線は経路例。
- CadQuery、NumPy、SciPyで python r97.py を実行。造形3部品間の交差体積は0、スイッチ両位置で造形部品との交差なし。電池の前方取り出しは5 mm刻みで50 mmまで確認。

Microban © 2026 Marc Duclusaud / Picoban adaptation / CC BY-NC-SA 4.0
