# ORPHE-INSOLE.py
> [!WARNING]
> **このライブラリは非推奨になります。** 今後は、ORPHE CORE と ORPHE INSOLE の両方に対応した後継の [ORPHE-CORE-INSOLE.py](https://github.com/Orphe-OSS/ORPHE-CORE-INSOLE.py) をご利用ください。
>
> 既存のコードは、`from orphe_insole import Orphe` を `from orphe_core_insole.compat.orphe_insole import Orphe` に変えると移行できます。

Happy hacking for ORPHE INSOLE with python!!


> [!CAUTION]
> 現在ORPHE INSOLEでは運動解析処理（Analytics）は利用できません。Analyticsを利用したい場合はORPHE COREをご利用ください。
  

## Requirements
 * Python 3.10 or later

## Installation
```bash
git clone https://github.com/Orphe-OSS/ORPHE-INSOLE.py.git
cd ORPHE-INSOLE.py
pip install bleak
```

## 動作確認

### 周りのBLEデバイスをスキャンする
特定のinsoleデバイスに接続したい場合は、orphe.connect()の引数にデバイスのアドレスを指定することができます。これを利用するにあたって、特定のコアモジュールのアドレスを知りたい場合は以下を実行して周りのBLEデバイスをすべてスキャンすることができます。
```bash
python scan.py
```

### sensor valuesの値を取得する
加速度センサ、ジャイロセンサ、クオータニオンセンサ、圧力センサの値を取得することができます。
以下を実行して、sensor valuesの値を取得することができます。 詳細はソースコードを参照して下さい。
終了する場合は`Ctrl+C`で終了できます。
```bash
python get_sensor_values.py
```

#### 取得方式と周波数

`Orphe`オブジェクトの生成時に、取得方式（`request` / `realtime`）と
コールバックのサンプリング周波数（100Hz / 200Hz）を指定できます。
デフォルトは、欠損データを再要求するところてん方式の`request`・100Hzです。

```python
from orphe_insole import Orphe

# request / 100Hz（デフォルト）
orphe = Orphe()

# request / 200Hz
orphe = Orphe(acquisition_mode="request", sampling_rate=200)

# realtime / 100Hz
orphe = Orphe(acquisition_mode="realtime", sampling_rate=100)

# realtime / 200Hz
orphe = Orphe(acquisition_mode="realtime", sampling_rate=200)
```

生成後の接続・コールバック登録・通知開始方法は、どの組み合わせでも共通です。

```python
orphe.set_got_pressure_callback(got_pressure)
await orphe.connect()
await orphe.start_sensor_values_notification()
```

`request`方式は、デバイス内のリングバッファからシリアル番号順にデータを取得し、
BLE通信で欠損したデータを再要求します。対応ファームウェア（2025-05-08以降、
use=`TTRT`）が必要です。停止時にはバッファ内の残りデータを回収するため、
`stop_sensor_values_notification()`の完了まで時間がかかることがあります。

デバイスのところてんデータは200Hz・ジャイロ・加速度・圧力の形式です。
`request`・100Hzでは、このデータを10ms間隔に間引いてコールバックします。
`realtime`・100Hzはジャイロ・加速度・圧力・クオータニオン、
`realtime`・200Hzはジャイロ・加速度・圧力を取得します。

従来の`set_data_streaming_mode(3)` / `set_data_streaming_mode(4)`も利用できますが、
新規コードではコンストラクタの`sampling_rate`を使用してください。


### センサ値の換算について（2026-07 更新）

物理値への換算を2箇所修正しました。正規化値（`got_acc_callback` / `got_gyro_callback` で得られる `raw/32768`）と加速度の物理値は変更していません。

| 対象 | 修正前 | 修正後 | 理由 |
|---|---|---|---|
| ジャイロ物理値 `converted_gyro`[deg/s] | `raw / 32768 * レンジ` | `raw * レンジ * 0.000035` | IMU(LSM6DSOX)の実感度は ±250/500/1000/2000 dps で 8.75/17.5/35/70 mdps/LSB。理想Q15換算では約12.8%小さい値になっていた |
| クォータニオン `quat` | `raw / 32768`（Q15） | `raw / 16384`（Q14） | FWはQ14で符号化しており、Q15ではノルムが約0.5に潰れオイラー角も圧縮されていた |

* 過去に記録したジャイロ物理値は **`1.14688` 倍**（= `32768 × 0.000035`）すれば新しい換算に合わせられます。
* 実機での確認は `python verify_scale_fix.py` を実行してください（quatノルムが1.0付近になるか、90度回転させたときのジャイロz積分角とquat yaw変化が一致するかを判定します）。
* 換算式の単体テストは BLE 不要で実行できます。

```bash
python -m unittest discover -s tests
```

### device informationを取得する
device_information.py にコアモジュールの情報を取得するサンプルコードがあります。以下を実行して、コアモジュールの情報を取得することができます。
```bash
python device_information.py
```

### matplotlibを利用してデータを可視化する

`plot_acc_values.py`または`plot_pressure_values.py`を実行することで、取得したセンサデータをmatplotlibを利用してリアルタイムに可視化することができます。初期設定では加速度値や圧力センサデータを可視化していますが、他のデータを可視化したい場合は適宜変更してください。
```bash
pip install matplotlib
python plot_acc_values.py
# または
python plot_pressure_values.py
```

### OSCでデータを送信する
`osc.py`を実行することで、ORPHE INSOLEから取得したデータをOSCで送信することができます。初期設定では5005番のポートに送信します。なお`osc.py`は加速度値のみをoscで送信していますので、他のデータを送信したい場合は適宜変更してください。
```bash
pip install python-osc
python osc.py
```

具体的なアプリケーション側での受信方法については [OSCで様々なアプリケーションにデータをリアルタイム送信する](https://github.com/Orphe-OSS/ORPHE-CORE.py/wiki/%E7%95%AA%E5%A4%96%E7%B7%A8.-OSC%E3%81%A7%E6%A7%98%E3%80%85%E3%81%AA%E3%82%A2%E3%83%97%E3%83%AA%E3%82%B1%E3%83%BC%E3%82%B7%E3%83%A7%E3%83%B3%E3%81%AB%E3%83%87%E3%83%BC%E3%82%BF%E3%82%92%E3%83%AA%E3%82%A2%E3%83%AB%E3%82%BF%E3%82%A4%E3%83%A0%E9%80%81%E4%BF%A1%E3%81%99%E3%82%8B)を参照してください。この解説では ORPHE COREモジュールを対象としているので適時読み替えて下さい。

### GUIを利用してINSOLEと接続する
<img align="left" width="200" height="auto" src="gui.png">

`gui.py`にORPHE INSOLEの接続や切断をgui上から実行できます。非常にシンプルなアプリケーションですが、INSOLEの電波状況による接続解除や手動接続解除、バッテリーレベル表示等を実装しています。guiには tkinter というpythonの標準ライブラリを利用していますので、追加のインストールは不要です。フロントユーザレベルアプリケーション開発の参考にしてください。またOSCと組み合わせることで簡単なOSC送信アプリケーションも作成できます。

```bash
python gui.py
```

## ドキュメント
  * [ORPHE INSOLE Python API Reference](https://orphe-oss.github.io/ORPHE-INSOLE.py/api/orphe_insole.html)

### 生成方法
orphe_insole.pyのdocstringからドキュメントを生成します。htmlファイルの生成には pdoc3 を利用しています。orphe_insole.pyのdocstringを書き換えたり、機能を追加した場合は以下のコマンドでドキュメントを再生成してください。
```bash
pip install pdoc3
pdoc orphe_insole --html -o docs/api --force
```

## 教材
wikiに学習教材や具体的なケーススタディをまとめています。このREADMEで基本的な使い方を学んだ後は、wikiを参照してさらに深く学ぶことができます。
  * [ORPHE-CORE.py学習教材](https://github.com/Orphe-OSS/ORPHE-CORE.py/wiki)
  * ORPHE-INSOLE.py学習教材 （準備中）

 
