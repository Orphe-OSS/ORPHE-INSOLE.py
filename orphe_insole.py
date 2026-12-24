import asyncio
import struct
from datetime import datetime, timedelta
from bleak import BleakClient, BleakScanner


# キャラクタリスティックUUID
CHARACTERISTIC_SENSOR_VALUES_UUID = "f3f9c7ce-46ee-4205-89ac-abe64e626c0f"
CHARACTERISTIC_STEP_ANALYSIS_UUID = "4eb776dc-cf99-4af7-b2d3-ad0f791a79dd"
CHARACTERISTIC_DEVICE_INFORMATION_UUID = "24354f22-1c46-430e-a4ab-a1eeabbcdfc0"

# デバイスのサービスUUID（例：OrpheのサービスUUID）
SERVICE_ORPHE_INFORMATION_UUID = "01a9d6b5-ff6e-444a-b266-0be75e85c064"
SERVICE_OTHER_UUID = "db1b7aca-cda5-4453-a49b-33a53d3f0833"

WRITE_WAIT_INTERVAL_SEC = 0.5

ACQUISITION_MODE_REQUEST = "request"
ACQUISITION_MODE_REALTIME = "realtime"
SUPPORTED_ACQUISITION_MODES = (
    ACQUISITION_MODE_REQUEST,
    ACQUISITION_MODE_REALTIME,
)
SUPPORTED_SAMPLING_RATES = (100, 200)

READ_MODE_REQUEST = 0x02
READ_MODE_REALTIME_200HZ = 0x03
READ_MODE_REALTIME_100HZ = 0x04

REQUEST_CONTROL_HEADER = 0x0B
REQUEST_RESPONSE_HEADER = 0x35
REQUEST_SENSOR_DATA_HEADER = 0x36
REQUEST_SUB_CURRENT_SERIAL = 0x01
REQUEST_SUB_GET_DATA = 0x02
REQUEST_SUB_CLEAR = 0x03
REQUEST_SUB_START_MONITOR = 0x04
REQUEST_SUB_STOP_MONITOR = 0x06

UINT16_MODULO = 65536
REQUEST_MAX_RANGES = 30
REQUEST_MAX_SERIALS = 200
REQUEST_MAX_CARRY_OVER_SERIALS = 100
REQUEST_RING_BUFFER_CAPACITY = 1500
REQUEST_POLLING_INTERVAL_SEC = 0.2
REQUEST_ONE_SHOT_TIMEOUT_SEC = 5.0
REQUEST_SERIAL_TIMEOUT_SEC = 0.05
REQUEST_CONTROL_TIMEOUT_SEC = 0.2
REQUEST_COMMAND_RETRIES = 10
REQUEST_QUEUE_MAXSIZE = 512

# センサレンジのテーブル（device information の range.acc / range.gyro のインデックス）
ACC_RANGES = [2, 4, 8, 16]           # [G]
GYRO_RANGES = [250, 500, 1000, 2000]  # [deg/s]

# ジャイロの実感度[dps/LSB]。IMU(LSM6DSOX)のデータシート代表感度は
# ±250/500/1000/2000 dps でそれぞれ 8.75/17.5/35/70 mdps/LSB であり、
# これは「フルスケール[dps] × 0.000035」に等しい（例: 2000 × 0.000035 = 0.07 dps/LSB）。
GYRO_DPS_PER_LSB_PER_RANGE = 0.000035

# 正規化値（raw int16 / 32768）から物理値[dps]へ換算する際の補正係数。
# 従来の `raw / 32768 * range` は raw を理想的な Q15 とみなす換算で、
# ±2000 dps では 61.035 mdps/LSB となりデータシート感度(70 mdps/LSB)より
# 約12.8%小さい物理値になっていた。感度側を正として次の係数を掛ける。
#   32768 * 0.000035 = 1.14688
# 注）正規化値（self.gyro, got_gyro_callback）は後方互換のため従来どおり raw/32768。
#     加速度は /32768 * range がデータシート感度(0.488 mg/LSB @±16G)と一致するため補正不要。
GYRO_SENSITIVITY_SCALE = 32768 * GYRO_DPS_PER_LSB_PER_RANGE

# クォータニオンのスケール。ORPHE INSOLE のファームウェアは符号付き Q14
# （1.0 = 16384）でクォータニオンを符号化している。従来の /32768（Q15）では
# ノルムが約0.5になり、そこから求めるオイラー角（特に yaw）も圧縮されていた。
# JS版SDK（ORPHE-INSOLE.js）では実機でノルム≈1.0を確認して Q14 に修正済み。
QUAT_SCALE = 16384


def to_timestamp(hours, minutes, seconds, ms_high, ms_low):
    """
    v3のデータについてくるタイムスタンプをフォーマットする関数

    Args:
        hours: 時
        minutes: 分
        seconds: 秒
        ms_high: ミリ秒の上位バイト
        ms_low: ミリ秒の下位バイト
    """
    # 現在の日付を取得
    now = datetime.now()

    # ミリ秒を上位バイトと下位バイトから計算
    milliseconds = (ms_high << 8) | ms_low

    # 日付を置き換えて、新しいdatetimeオブジェクトを作成
    dt = now.replace(hour=hours, minute=minutes, second=seconds,
                     microsecond=milliseconds * 1000)

    # UNIXタイムスタンプを返す（MSまで含めた整数）
    return int(dt.timestamp()*1000)


class AccData:
    """
    加速度センサの値を格納するクラス

    Attributes:
        x: x軸の加速度
        y: y軸の加速度
        z: z軸の加速度
        timestamp: タイムスタンプ
        serial_number: シリアルナンバー
        packet_number: パケットナンバー
    """

    def __init__(self):
        self.x = 0
        self.y = 0
        self.z = 0
        self.timestamp = 0
        self.serial_number = 0
        self.packet_number = 0

    def print(self):
        print(
            f"Acc[{self.serial_number}][{self.packet_number}][{self.timestamp}]: {self.x}, {self.y}, {self.z}")


class GyroData:
    """
    ジャイロセンサの値を格納するクラス

    Attributes:
        x: x軸の角速度
        y: y軸の角速度
        z: z軸の角速度
        timestamp: タイムスタンプ
        serial_number: シリアルナンバー
        packet_number: パケットナンバー
    """

    def __init__(self):
        self.x = 0
        self.y = 0
        self.z = 0
        self.timestamp = 0
        self.serial_number = 0
        self.packet_number = 0

    def print(self):
        print(
            f"Gyro[{self.serial_number}][{self.packet_number}][{self.timestamp}]: {self.x}, {self.y}, {self.z}")


class QuatData:
    """
    クォータニオンの値を格納するクラス

    Attributes:
        w: w
        x: x
        y: y
        z: z
        timestamp: タイムスタンプ
        serial_number: シリアルナンバー
        packet_number: パケットナンバー
    """

    def __init__(self):
        self.w = 0
        self.x = 0
        self.y = 0
        self.z = 0
        self.timestamp = 0
        self.serial_number = 0
        self.packet_number = 0

    def print(self):
        print(
            f"Quat[{self.serial_number}][{self.packet_number}][{self.timestamp}]: {self.w}, {self.x}, {self.y}, {self.z}")


class PressureData:
    """
    圧力センサの値を格納するクラス

    Attributes:
        values[6]: センサの圧力値
        timestamp: タイムスタンプ
        serial_number: シリアルナンバー
        packet_number: パケットナンバー
    """

    def __init__(self):
        self.values = [6]*0
        self.timestamp = 0
        self.serial_number = 0
        self.packet_number = 0

    def print(self):
        print(
            f"Pressure[{self.serial_number}][{self.packet_number}][{self.timestamp}]: {self.values}")


class Range:
    """
    加速度センサとジャイロセンサのレンジを格納するクラス

    Attributes:
        acc: 加速度センサのレンジ
        gyro: ジャイロセンサのレンジ
    """

    def __init__(self):
        self.acc = 0
        self.gyro = 0


class GaitData:
    """
    歩行解析の値を格納するクラス

    Attributes:
        step_count: 歩数
        gait_type: 歩容タイプ（0:無し、1:歩行、2:走行,3:直立静止）
        direction: ストライド方向（0:なし, 1:前方, 2:後方,3:内側,4:外側）
        calorie: 総消費カロリー
        distance: 総移動距離
        standing_phase_duration: 立脚期継続時間
        swing_phase_duration: 遊脚期継続時間
    """

    def __init__(self, data):
        # 2,3は Uint16 で歩数が入っている
        self.step_count = int.from_bytes(
            data[2:4], byteorder='big', signed=False)
        # 4番目は最初の2ビット分が enumで歩容タイプ（0:無し、1:歩行、2:走行,3:直立静止）
        self.gait_type = data[4] & 0b11000000 >> 6
        # 4番目は2,3,4ビット分がenumでストライド方向（0:なし, 1:前方, 2:後方,3:内側,4:外側）
        self.direction = (data[4] & 0b00111000) >> 3
        # data[6],data[7]はfloat16で総消費カロリー
        self.calorie = struct.unpack('>e', data[6:8])
        # 8,9,10,11はfloat32で総移動距離
        self.distance = struct.unpack('>f', data[8:12])
        # 12,13,14,15はfloat32で立脚期継続時間（standing phase duration）
        self.standing_phase_duration = struct.unpack('>f', data[12:16])
        # 16,17,18,19はflaot32で遊脚期継続時間（swing_phase_duration)
        self.swing_phase_duration = struct.unpack('>f', data[16:20])

    def print(self):
        print(f"Step count: {self.step_count}")
        print(f"Gait type: {self.gait_type}")
        print(f"Direction: {self.direction}")
        print(f"Calorie: {self.calorie}")
        print(f"Distance: {self.distance}")
        print(f"Standing phase duration: {self.standing_phase_duration}")
        print(f"Swing phase duration: {self.swing_phase_duration}")


class StrideData:
    """
    ストライドの値を格納するクラス

    Attributes:
        step_count: 歩数
        foot_angle: フットアングル
        x: ストライドX
        y: ストライドY
        z: ストライドZ
    """

    def __init__(self, data):
        # 2,3は Uint16 で歩数が入っている
        self.step_count = int.from_bytes(
            data[2:4], byteorder='big', signed=False)
        # 4,5,6,7はfloat32でフットアングル
        self.foot_angle = struct.unpack('>f', data[4:8])
        # 8,9,10,11はfloat32でストライドX
        self.x = struct.unpack('>f', data[8:12])
        # 12,13,14,15はfloat32でストライドY
        self.y = struct.unpack('>f', data[12:16])
        # 16,17,18,19はfloat32でストライドZ
        self.z = struct.unpack('>f', data[16:20])

    def print(self):
        print(f"Step count: {self.step_count}")
        print(f"Foot angle: {self.foot_angle}")
        print(f"Stride X: {self.x}")
        print(f"Stride Y: {self.y}")
        print(f"Stride Z: {self.z}")


class PronationData:
    """
    プロネーションの値を格納するクラス

    Attributes:
        step_count: 歩数
        landing_impact: 着地衝撃力
        x: プロネーションX
        y: プロネーションY
        z: プロネーションZ
    """

    def __init__(self, data):
        # 2,3は Uint16 で歩数が入っている
        self.step_count = int.from_bytes(
            data[2:4], byteorder='big', signed=False)
        # 4,5,6,7はfloat32で着地衝撃力[kgf](landing_impact)
        self.landing_impact = struct.unpack('>f', data[4:8])
        # 8,9,10,11はプロネーションX[deg](x)
        self.x = struct.unpack('>f', data[8:12])
        # 12,13,14,15はプロネーションY[deg](y)
        self.y = struct.unpack('>f', data[12:16])
        # 16,17,18,19はプロネーションZ[deg](z)
        self.z = struct.unpack('>f', data[16:20])

    def print(self):
        print(f"Step count: {self.step_count}")
        print(f"Landing impact: {self.landing_impact}")
        print(f"Pronation X: {self.x}")
        print(f"Pronation Y: {self.y}")
        print(f"Pronation Z: {self.z}")


class QuatDistanceData:
    """
    クォータニオンと差分値を格納するクラス

    Attributes:
        step_count: 歩数
        phase: 歩容フェイズ
        period: 歩容ピリオド
        event: 歩容イベント
        w: クォータニオンのw
        x: クォータニオンのx
        y: クォータニオンのy
        z: クォータニオンのz
        x_distance: 加速度力算出された単位時間のx移動距離
        y_distance: 加速度力算出された単位時間のy移動距離
        z_distance: 加速度力算出された単位時間のz移動距離
    """

    def __init__(self, data):
        # 2,3は Uint16 で歩数が入っている
        self.step_count = int.from_bytes(
            data[2:4], byteorder='big', signed=False)
        # 4は01ビットがenumの歩容フェイズ（0:なし, 1:立脚期, 2:遊脚期）
        self.phase = data[4] & 0b00000001
        # 4は2,3,4ビットがenumの歩容ピリオド（0:なし,1:LoadingResponse, 2:MidStance, 3:TerminalStance, 4:InitialSwing, 5:MidSwing, 6:TerminalSwing）
        self.period = (data[4] & 0b00011110) >> 1
        # 4は5,6,7ビットがenumの歩容イベント(0:なし, 1:InitialContact, 2:FootFlat, 3:HeelRise, 4:ToeOff, 5:FeetAdjacent, 6:TibiaVertical)
        self.event = (data[4] & 0b11100000) >> 5
        # 6,7はfloat16でクォータニオンのw
        self.w = struct.unpack('>e', data[6:8])
        # 8,9はfloat16でクォータニオンのx
        self.x = struct.unpack('>e', data[8:10])
        # 10,11はfloat16でクォータニオンのy
        self.y = struct.unpack('>e', data[10:12])
        # 12,13はfloat16でクォータニオンのz
        self.z = struct.unpack('>e', data[12:14])
        # 14,15はfloat16で加速度力算出された単位時間のx移動距離
        self.x_distance = struct.unpack('>e', data[14:16])
        # 16,17はfloat16で加速度力算出された単位時間のy移動距離
        self.y_distance = struct.unpack('>e', data[16:18])
        # 18,19はfloat16で加速度力算出された単位時間のz移動距離
        self.z_distance = struct.unpack('>e', data[18:20])

    def print(self):
        print(f"Step count: {self.step_count}")
        print(f"Phase: {self.phase}")
        print(f"Period: {self.period}")
        print(f"Event: {self.event}")
        print(f"Quat: {self.w}, {self.x}, {self.y}, {self.z}")
        print(
            f"Distance: {self.x_distance}, {self.y_distance}, {self.z_distance}")


class StepAnalysisData:
    """
    ステップ解析の値を格納するクラス
    """

    def __init__(self, owner, data):
        """
        コンストラクタ

        data[1]のサブヘッダによって解析データの種類がわかる。対応するのは、0,1,2,3,4 である。また、0,1,2,3 に関してはデータ到着担保のために同じデータが二回連続で送信されてくるため、歩数カウントで更新すべきデータかどうかを判断する必要がある。

        0: Gait Overview
        1: Stride
        2: Pronation
        3: 未実装
        4: クオータニオン
        5: 未実装
        6: 未実装

        Args:
            owner: オーナー（StepAnalysisDataを生成したオブジェクトで、Orpheクラスのインスタンスが入っている。これはコールバック関数を登録するため）
            data: 生データ
        """
        self.data = data

        # gait overview
        if data[1] == 0:
            self.step_count = int.from_bytes(
                data[2:4], byteorder='big', signed=False)
            if self.step_count > owner.step_count.gait:
                self.gait = GaitData(data)
                # コールバック関数が設定されている場合、コールバック関数を呼び出す
                if hasattr(owner, 'got_gait_callback') and owner.got_gait_callback:
                    owner.got_gait_callback(self.gait)
            owner.step_count.gait = self.step_count
        # stride
        elif data[1] == 1:
            self.step_count = int.from_bytes(
                data[2:4], byteorder='big', signed=False)
            if self.step_count > owner.step_count.stride:
                self.stride = StrideData(data)
                # コールバック関数が設定されている場合、コールバック関数を呼び出す
                if hasattr(owner, 'got_stride_callback') and owner.got_stride_callback:
                    owner.got_stride_callback(self.stride)
            owner.step_count.stride = self.step_count
        # pronation
        elif data[1] == 2:
            self.step_count = int.from_bytes(
                data[2:4], byteorder='big', signed=False)
            if self.step_count > owner.step_count.pronation:
                self.pronation = PronationData(data)
                # コールバック関数が設定されている場合、コールバック関数を呼び出す
                if hasattr(owner, 'got_pronation_callback') and owner.got_pronation_callback:
                    owner.got_pronation_callback(self.pronation)
            owner.step_count.pronation = self.step_count
        # quaternion
        elif data[1] == 4:
            self.step_count = int.from_bytes(
                data[2:4], byteorder='big', signed=False)
            # if self.step_count > owner.step_count.quat:
            self.quat_distance = QuatDistanceData(data)
            # コールバック関数が設定されている場合、コールバック関数を呼び出す
            if hasattr(owner, 'got_quat_distance_callback') and owner.got_quat_distance_callback:
                owner.got_quat_distance_callback(self.quat_distance)
            owner.step_count.quat = self.step_count


class SensorValuesData:
    """
    センサの値を格納するクラス

    Attributes:
        owner: オーナー（SensorValuesDataを生成したオブジェクトで、Orpheクラスのインスタンスが入っている。これはコールバック関数を登録するため）
        data: 生データ
        type: タイプ（40の場合は50Hzのv2, 50の場合は200Hzのv3）
        serial_number: シリアルナンバー
        timestamp: タイムスタンプ
        acc: 加速度センサの値
        converted_acc: 変換後の加速度センサの値
        gyro: ジャイロセンサの値
        converted_gyro: 変換後のジャイロセンサの値（IMUの実感度で換算した[deg/s]。GYRO_SENSITIVITY_SCALE 参照）
        quat: クォータニオンの値（Q14でデコード。QUAT_SCALE 参照）
    """

    def __init__(self, owner, data, sensor_range, sampling_rate=200):
        """
        コンストラクタ

        Args:
            owner: オーナー（SensorValuesDataを生成したオブジェクトで、Orpheクラスのインスタンスが入っている。これはコールバック関数を登録するため）
            data: 生データ
            sensor_range: 加速度センサとジャイロセンサのレンジ。Rangeクラスのインスタンス
            sampling_rate: コールバックするサンプルの周波数（100または200Hz）
            """
        if data[0] == 50:
            self.data = data
            self.type = int.from_bytes(
                data[0:1], byteorder='big', signed=False)
            self.serial_number = int.from_bytes(
                data[1:3], byteorder='big', signed=False)
            self.timestamp = to_timestamp(
                data[3], data[4], data[5], data[6], data[7])
            each_timestamp = self.timestamp

            for i in range(3, -1, -1):
                step = 21*i
                self.acc = AccData()
                self.acc.x = int.from_bytes(
                    data[22+step:24+step], byteorder='big', signed=True) / 32768
                self.acc.y = int.from_bytes(
                    data[24+step:26+step], byteorder='big', signed=True) / 32768
                self.acc.z = int.from_bytes(
                    data[26+step:28+step], byteorder='big', signed=True) / 32768

                self.converted_acc = AccData()
                amp_acc = ACC_RANGES[sensor_range.acc]
                self.converted_acc.x = self.acc.x * amp_acc
                self.converted_acc.y = self.acc.y * amp_acc
                self.converted_acc.z = self.acc.z * amp_acc

                self.gyro = GyroData()
                self.gyro.x = int.from_bytes(
                    data[16+step:18+step], byteorder='big', signed=True) / 32768
                self.gyro.y = int.from_bytes(
                    data[18+step:20+step], byteorder='big', signed=True) / 32768
                self.gyro.z = int.from_bytes(
                    data[20+step:22+step], byteorder='big', signed=True) / 32768

                self.converted_gyro = GyroData()
                # 物理値[dps]はIMUの実感度で換算する（GYRO_SENSITIVITY_SCALE の詳細は冒頭の定数定義を参照）
                amp_gyro = GYRO_RANGES[sensor_range.gyro] * \
                    GYRO_SENSITIVITY_SCALE
                self.converted_gyro.x = self.gyro.x * amp_gyro
                self.converted_gyro.y = self.gyro.y * amp_gyro
                self.converted_gyro.z = self.gyro.z * amp_gyro

                self.quat = QuatData()
                self.quat.w = int.from_bytes(
                    data[8+step:10+step], byteorder='big', signed=True) / QUAT_SCALE
                self.quat.x = int.from_bytes(
                    data[10+step:12+step], byteorder='big', signed=True) / QUAT_SCALE
                self.quat.y = int.from_bytes(
                    data[12+step:14+step], byteorder='big', signed=True) / QUAT_SCALE
                self.quat.z = int.from_bytes(
                    data[14+step:16+step], byteorder='big', signed=True) / QUAT_SCALE

                self.acc.serial_number = self.serial_number
                self.converted_acc.serial_number = self.serial_number
                self.gyro.serial_number = self.serial_number
                self.converted_gyro.serial_number = self.serial_number
                self.quat.serial_number = self.serial_number
                self.acc.packet_number = 3-i
                self.converted_acc.packet_number = 3-i
                self.gyro.packet_number = 3-i
                self.converted_gyro.packet_number = 3-i
                self.quat.packet_number = 3-i

                if i == 3:
                    self.acc.timestamp = each_timestamp
                    self.converted_acc.timestamp = each_timestamp
                    self.gyro.timestamp = each_timestamp
                    self.converted_gyro.timestamp = each_timestamp
                    self.quat.timestamp = each_timestamp
                else:
                    each_timestamp = each_timestamp + data[28+step]
                    self.acc.timestamp = each_timestamp
                    self.converted_acc.timestamp = each_timestamp
                    self.gyro.timestamp = each_timestamp
                    self.converted_gyro.timestamp = each_timestamp
                    self.quat.timestamp = each_timestamp

                # コールバック関数が設定されている場合、コールバック関数を呼び出す
                if hasattr(owner, 'got_acc_callback') and owner.got_acc_callback:
                    owner.got_acc_callback(self.acc)
                if hasattr(owner, 'got_converted_acc_callback') and owner.got_converted_acc_callback:
                    owner.got_converted_acc_callback(self.converted_acc)
                if hasattr(owner, 'got_gyro_callback') and owner.got_gyro_callback:
                    owner.got_gyro_callback(self.gyro)
                if hasattr(owner, 'got_converted_gyro_callback') and owner.got_converted_gyro_callback:
                    owner.got_converted_gyro_callback(self.converted_gyro)
                if hasattr(owner, 'got_quat_callback') and owner.got_quat_callback:
                    owner.got_quat_callback(self.quat)

        # 200Hz streaming gyro accel pressure
        elif data[0] == REQUEST_SENSOR_DATA_HEADER or data[0] == 55:
            self.data = data
            self.type = int.from_bytes(
                data[0:1], byteorder='big', signed=False)
            self.serial_number = int.from_bytes(
                data[1:3], byteorder='big', signed=False)
            self.timestamp = to_timestamp(
                data[3], data[4], data[5], data[6], data[7])
            each_timestamp = self.timestamp

            sample_indices = range(3, -1, -1)
            if sampling_rate == 100:
                # ところてんデータは200Hz固定なので、10ms間隔に間引く。
                sample_indices = (3, 1)

            for packet_number, i in enumerate(sample_indices):
                step = 24*i
                self.acc = AccData()
                self.acc.x = int.from_bytes(
                    data[14+step:16+step], byteorder='big', signed=True) / 32768
                self.acc.y = int.from_bytes(
                    data[16+step:18+step], byteorder='big', signed=True) / 32768
                self.acc.z = int.from_bytes(
                    data[18+step:20+step], byteorder='big', signed=True) / 32768

                self.converted_acc = AccData()
                amp_acc = ACC_RANGES[sensor_range.acc]
                self.converted_acc.x = self.acc.x * amp_acc
                self.converted_acc.y = self.acc.y * amp_acc
                self.converted_acc.z = self.acc.z * amp_acc

                self.gyro = GyroData()
                self.gyro.x = int.from_bytes(
                    data[8+step:10+step], byteorder='big', signed=True) / 32768
                self.gyro.y = int.from_bytes(
                    data[10+step:12+step], byteorder='big', signed=True) / 32768
                self.gyro.z = int.from_bytes(
                    data[12+step:14+step], byteorder='big', signed=True) / 32768

                self.converted_gyro = GyroData()
                # 物理値[dps]はIMUの実感度で換算する（GYRO_SENSITIVITY_SCALE の詳細は冒頭の定数定義を参照）
                amp_gyro = GYRO_RANGES[sensor_range.gyro] * \
                    GYRO_SENSITIVITY_SCALE
                self.converted_gyro.x = self.gyro.x * amp_gyro
                self.converted_gyro.y = self.gyro.y * amp_gyro
                self.converted_gyro.z = self.gyro.z * amp_gyro

                # self.quat = QuatData()
                # self.quat.w = int.from_bytes(
                #     data[8+step:10+step], byteorder='big', signed=True) / 32768
                # self.quat.x = int.from_bytes(
                #     data[10+step:12+step], byteorder='big', signed=True) / 32768
                # self.quat.y = int.from_bytes(
                #     data[12+step:14+step], byteorder='big', signed=True) / 32768
                # self.quat.z = int.from_bytes(
                #     data[14+step:16+step], byteorder='big', signed=True) / 32768

                self.pressure = PressureData()
                for j in range(6):
                    self.pressure.values.append(int.from_bytes(
                        data[20+step+2*j:22+step+2*j], byteorder='big', signed=False))

                self.acc.serial_number = self.serial_number
                self.converted_acc.serial_number = self.serial_number
                self.gyro.serial_number = self.serial_number
                self.converted_gyro.serial_number = self.serial_number
                # self.quat.serial_number = self.serial_number
                self.pressure.serial_number = self.serial_number
                self.acc.packet_number = packet_number
                self.converted_acc.packet_number = packet_number
                self.gyro.packet_number = packet_number
                self.converted_gyro.packet_number = packet_number
                # self.quat.packet_number = 3-i
                self.pressure.packet_number = packet_number

                each_timestamp = self.timestamp + packet_number * (1000 // sampling_rate)
                self.acc.timestamp = each_timestamp
                self.converted_acc.timestamp = each_timestamp
                self.gyro.timestamp = each_timestamp
                self.converted_gyro.timestamp = each_timestamp
                self.pressure.timestamp = each_timestamp

                # コールバック関数が設定されている場合、コールバック関数を呼び出す
                if hasattr(owner, 'got_acc_callback') and owner.got_acc_callback:
                    owner.got_acc_callback(self.acc)
                if hasattr(owner, 'got_converted_acc_callback') and owner.got_converted_acc_callback:
                    owner.got_converted_acc_callback(self.converted_acc)
                if hasattr(owner, 'got_gyro_callback') and owner.got_gyro_callback:
                    owner.got_gyro_callback(self.gyro)
                if hasattr(owner, 'got_converted_gyro_callback') and owner.got_converted_gyro_callback:
                    owner.got_converted_gyro_callback(self.converted_gyro)
                if hasattr(owner, 'got_pressure_callback') and owner.got_pressure_callback:
                    owner.got_pressure_callback(self.pressure)
                # if hasattr(owner, 'got_quat_callback') and owner.got_quat_callback:
                #     owner.got_quat_callback(self.quat)
         # 100Hz streaming gyro accel pressure quaternion
        # 100Hz streaming gyro accel pressure quaternion
        elif data[0] == 56:
            self.data = data
            self.type = int.from_bytes(
                data[0:1], byteorder='big', signed=False)
            self.serial_number = int.from_bytes(
                data[1:3], byteorder='big', signed=False)
            self.timestamp = to_timestamp(
                data[3], data[4], data[5], data[6], data[7])
            each_timestamp = self.timestamp

            for packet_number, i in enumerate(range(1, -1, -1)):
                step = 32*i
                self.acc = AccData()
                self.acc.x = int.from_bytes(
                    data[22+step:24+step], byteorder='big', signed=True) / 32768
                self.acc.y = int.from_bytes(
                    data[24+step:26+step], byteorder='big', signed=True) / 32768
                self.acc.z = int.from_bytes(
                    data[26+step:28+step], byteorder='big', signed=True) / 32768

                self.converted_acc = AccData()
                amp_acc = ACC_RANGES[sensor_range.acc]
                self.converted_acc.x = self.acc.x * amp_acc
                self.converted_acc.y = self.acc.y * amp_acc
                self.converted_acc.z = self.acc.z * amp_acc

                self.gyro = GyroData()
                self.gyro.x = int.from_bytes(
                    data[16+step:18+step], byteorder='big', signed=True) / 32768
                self.gyro.y = int.from_bytes(
                    data[18+step:20+step], byteorder='big', signed=True) / 32768
                self.gyro.z = int.from_bytes(
                    data[20+step:22+step], byteorder='big', signed=True) / 32768

                self.converted_gyro = GyroData()
                # 物理値[dps]はIMUの実感度で換算する（GYRO_SENSITIVITY_SCALE の詳細は冒頭の定数定義を参照）
                amp_gyro = GYRO_RANGES[sensor_range.gyro] * \
                    GYRO_SENSITIVITY_SCALE
                self.converted_gyro.x = self.gyro.x * amp_gyro
                self.converted_gyro.y = self.gyro.y * amp_gyro
                self.converted_gyro.z = self.gyro.z * amp_gyro

                self.quat = QuatData()
                self.quat.w = int.from_bytes(
                    data[8+step:10+step], byteorder='big', signed=True) / QUAT_SCALE
                self.quat.x = int.from_bytes(
                    data[10+step:12+step], byteorder='big', signed=True) / QUAT_SCALE
                self.quat.y = int.from_bytes(
                    data[12+step:14+step], byteorder='big', signed=True) / QUAT_SCALE
                self.quat.z = int.from_bytes(
                    data[14+step:16+step], byteorder='big', signed=True) / QUAT_SCALE

                self.pressure = PressureData()
                for j in range(6):
                    self.pressure.values.append(int.from_bytes(
                        data[28+step+2*j:30+step+2*j], byteorder='big', signed=False))

                self.acc.serial_number = self.serial_number
                self.converted_acc.serial_number = self.serial_number
                self.gyro.serial_number = self.serial_number
                self.converted_gyro.serial_number = self.serial_number
                self.quat.serial_number = self.serial_number
                self.pressure.serial_number = self.serial_number
                self.acc.packet_number = packet_number
                self.converted_acc.packet_number = packet_number
                self.gyro.packet_number = packet_number
                self.converted_gyro.packet_number = packet_number
                self.quat.packet_number = packet_number
                self.pressure.packet_number = packet_number

                each_timestamp = self.timestamp + packet_number * 10
                self.acc.timestamp = each_timestamp
                self.converted_acc.timestamp = each_timestamp
                self.gyro.timestamp = each_timestamp
                self.converted_gyro.timestamp = each_timestamp
                self.quat.timestamp = each_timestamp
                self.pressure.timestamp = each_timestamp

                # コールバック関数が設定されている場合、コールバック関数を呼び出す
                if hasattr(owner, 'got_acc_callback') and owner.got_acc_callback:
                    owner.got_acc_callback(self.acc)
                if hasattr(owner, 'got_converted_acc_callback') and owner.got_converted_acc_callback:
                    owner.got_converted_acc_callback(self.converted_acc)
                if hasattr(owner, 'got_gyro_callback') and owner.got_gyro_callback:
                    owner.got_gyro_callback(self.gyro)
                if hasattr(owner, 'got_converted_gyro_callback') and owner.got_converted_gyro_callback:
                    owner.got_converted_gyro_callback(self.converted_gyro)
                if hasattr(owner, 'got_pressure_callback') and owner.got_pressure_callback:
                    owner.got_pressure_callback(self.pressure)
                if hasattr(owner, 'got_quat_callback') and owner.got_quat_callback:
                    owner.got_quat_callback(self.quat)


class DeviceInformation:
    """
    デバイス情報を格納するクラス
    data: 生データ
    battery: バッテリー残量
    mount_position: マウント位置
        bit0 : 左右
        bit1 : 0(足底) / 1(足背)
        足底 : 左、右：0=(0000 0000b), 1=(0000 0001b)、
        足背 : 左、右：2(=0000 0010b), 3(=0000 0011b)
    range: レンジ
        加速度レンジ（ 2, 4, 8, 16(g)：0, 1, 2, 3）
        ジャイロレンジ（250, 500, 1000, 2000(°/s)：0, 1, 2, 3）
    version: ファームウェアバージョン
    device_information: 取得したデバイス情報の保管用メンバ変数
    """

    def __init__(self, data):
        self.data = data
        self.battery = int.from_bytes(data[0:1], byteorder='big', signed=False)
        self.mount_position = int.from_bytes(
            data[1:2], byteorder='big', signed=False)
        self.range = Range()
        self.range.acc = int.from_bytes(
            data[8:9], byteorder='big', signed=False)
        self.range.gyro = int.from_bytes(
            data[9:10], byteorder='big', signed=False)
        self.version = int.from_bytes(
            data[18:19], byteorder='big', signed=False)
        self.device_information = None


class StepCount:
    """
    歩数を格納するクラス"""

    def __init__(self):
        self.gait = 0
        self.stride = 0
        self.pronation = 0
        self.quat = 0


class Orphe:

    """
    ORPHE COREのBLE通信を行うクラス
    """

    def __init__(self, acquisition_mode="request", sampling_rate=100):
        """
        コンストラクタ

        Args:
            acquisition_mode(str): "request"（ところてん方式）または
                "realtime"（BLEリアルタイム通知）。デフォルトは"request"。
            sampling_rate(int): 100または200[Hz]。デフォルトは100。
        """
        if acquisition_mode not in SUPPORTED_ACQUISITION_MODES:
            raise ValueError(
                "acquisition_mode must be 'request' or 'realtime'."
            )
        if sampling_rate not in SUPPORTED_SAMPLING_RATES:
            raise ValueError("sampling_rate must be 100 or 200[Hz].")

        self.acquisition_mode = acquisition_mode
        self.sampling_rate = sampling_rate
        self.serial_number_prev = None
        self.client = None
        self.device_information = None
        self.step_count = StepCount()  # 歩数
        self._sensor_notification_started = False
        self._request_running = False
        self._request_task = None
        self._request_queue = asyncio.Queue(maxsize=REQUEST_QUEUE_MAXSIZE)
        self._request_write_lock = asyncio.Lock()
        self._request_last_serial = None
        self._request_carry_over = []

    def set_lost_data_callback(self, callback):
        """
        データが欠損したときに呼び出されるコールバック関数を設定する

        Args:
            callback: コールバック関数
        """
        self.lost_data_callback = callback

    def set_got_pressure_callback(self, callback):
        """
        圧力センサの値を取得したときに呼び出されるコールバック関数を設定する
        """
        self.got_pressure_callback = callback

    def set_got_acc_callback(self, callback):
        """加速度センサの値を取得したときに呼び出されるコールバック関数を設定する。

        例えば静止状態ではz方向の1Gの値はレンジ設定によって変わります。加速度レンジが2であれば 0.5 、16であれば 0.0625 （値は理論値なので誤差が生じます）です。
        """
        self.got_acc_callback = callback

    def set_got_gyro_callback(self, callback):
        """
        ジャイロセンサの値を取得したときに呼び出されるコールバック関数を設定する
        """
        self.got_gyro_callback = callback

    def set_got_converted_acc_callback(self, callback):
        """
        加速度センサの値を取得したときに呼び出されるコールバック関数を設定する

        それぞれの値は加速度レンジの値によって変換されます。
        例えば静止状態ではz方向の1Gの値は常に1.0です。
        """
        self.got_converted_acc_callback = callback

    def set_got_converted_gyro_callback(self, callback):
        """
        ジャイロセンサの値を取得したときに呼び出されるコールバック関数を設定する

        それぞれの値はジャイロレンジとIMUの実感度によって[deg/s]に変換されます。
        （感度は ±250/500/1000/2000 dps で 8.75/17.5/35/70 mdps/LSB。詳細は GYRO_SENSITIVITY_SCALE のコメント参照）
        """
        self.got_converted_gyro_callback = callback

    def set_got_quat_callback(self, callback):
        """
        クォータニオンの値を取得したときに呼び出されるコールバック関数を設定する
        """
        self.got_quat_callback = callback

    def set_got_gait_callback(self, callback):
        """
        歩行解析の値を取得したときに呼び出されるコールバック関数を設定する
        """
        self.got_gait_callback = callback

    def set_got_stride_callback(self, callback):
        """
        ストライドの値を取得したときに呼び出されるコールバック関数を設定する
        """
        self.got_stride_callback = callback

    def set_got_pronation_callback(self, callback):
        """
        プロネーションの値を取得したときに呼び出されるコールバック関数を設定する
        """
        self.got_pronation_callback = callback

    def set_got_quat_distance_callback(self, callback):
        """
        クォータニオンと差分値を取得したときに呼び出されるコールバック関数を設定する
        """
        self.got_quat_distance_callback = callback

    def set_on_disconnect_callback(self, callback):
        """
        ORPHE COREとの接続が切断されたときに呼び出されるコールバック関数を設定する
        """
        self.on_disconnect_callback = callback

    async def scan_all_devices(self):
        """
        すべてのBLEデバイスをスキャンして、その結果を返す

        Returns:
            (BLEDevice, AdvertisementData) のタプルの辞書
        """
        print("Scanning all BLE devices...")
        devices = await BleakScanner.discover(return_adv=True)
        return devices

    async def connect(self, address=None):
        """
        ORPHE COREと接続する

        Args:
            address: 接続するデバイスのアドレス。指定しない場合はスキャンしてSERVICE UUIDで合致するものに接続する
        Returns:
            接続に成功した場合はTrue、失敗した場合はFalse
        """
        print(
            f"Scanning for ORPHE CORE BLE device...[address specified: {address}]")
        devices = await BleakScanner.discover(return_adv=True)

        target_device = None

        if address is not None:
            for addr, (device, adv_data) in devices.items():
                if device.address == address:
                    target_device = device
                    print(
                        f"Found target device: {device.name}(name), {device.address}(address)")
                    break
        else:
            for addr, (device, adv_data) in devices.items():
                #  device.name に INS* が含まれている場合に接続する
                if device.name is not None and "INS" in device.name:
                    target_device = device
                    print(
                        f"Found target device: {device.name}(name), {device.address}(address)")
                    break

        if target_device is None:
            print("Target device not found.")
            return False

        self.client = BleakClient(target_device.address)
        await self.client.connect()
        if self.client.is_connected:
            print("Connected to the device")

            # 別のタスクで接続状態を監視
            asyncio.create_task(self.monitor_connection(self.client))

            return True
        else:
            print("Failed to connect to the device")
            return False

    async def monitor_connection(self, client):
        while True:
            await asyncio.sleep(1)  # 1秒ごとに接続状態をチェック
            if not client.is_connected:
                await self.disconnect_callback(self)
                break

    async def disconnect_callback(self, owner):
        # コールバック関数が設定されている場合、コールバック関数を呼び出す
        if hasattr(owner, 'on_disconnect_callback') and owner.on_disconnect_callback:
            owner.on_disconnect_callback()

    def is_connected(self):
        """
        ORPHE COREに接続されているかどうかを返す

        Returns:
            接続されている場合はTrue、されていない場合はFalse
        """
        if self.client is None:
            return False
        return self.client.is_connected

    async def read_device_information(self):
        """
        ORPHE COREのデバイス情報を取得する。一度取得したデバイス情報はself.device_informationメンバ変数に保存される。
        Returns: DeviceInformationクラスのインスタンス
        """
        di = await self.client.read_gatt_char(CHARACTERISTIC_DEVICE_INFORMATION_UUID)
        di = DeviceInformation(di)
        self.device_information = di  # デバイス情報をメンバ変数として保存（更新）しておく
        return di

    async def print_device_information(self):
        """
        ORPHE COREのデバイス情報を取得し、標準出力に表示する。ほぼデバッグ用途
        """
        di = await self.read_device_information()
        print(f"Version: {di.version}")
        print(f"Battery: {di.battery}")
        print(f"Mount Position: {di.mount_position}")
        print(f"ACC Range: {di.range.acc}")
        print(f"GYRO Range: {di.range.gyro}")
        # print(f"Raw Data: {list(self.device_information.data)}")

    async def set_mount_position(self, mount_position):
        """
        mount_position(int): 0 or 1
        Returns: None
        """
        # mount_positionの値の範囲をチェック
        if mount_position < 0 or mount_position > 3:
            print("mount_position must be 0, 1, 2, 3.")
            return

        di = await self.read_device_information()
        di.mount_position = mount_position
        await self.write_device_information()

    async def getChecksum(self, data):
        """
        デバイス情報のチェックサムを計算する
        """
        checksum = 0
        for i in range(0, 19):
            checksum += data[i]
        checksum = checksum & 0xFF
        return checksum

    async def right_dec2hex(self, value):
        """
        10進数を16進数に変換し、右から2桁を返す
        """
        # 16進数(大文字)で4桁ゼロ埋め
        hex_str = format(value, '04X')
        # 右2文字を返す
        return hex_str[-2:]

    async def write_device_information(self):
        """
        this.device_information に設定されている内容をORPHE INSOLEに書き込む。
        書き込み後にすぐデバイスインフォメーションを読み込むと正しいデータが取得できないため、WRITE_WAIT_INTERVAL_SEC秒待つ
        """
        if self.device_information is None:
            print("Device information is not set, Please read device information first.")
            return

        ba_write = bytearray([
            0x09,
            self.device_information.mount_position,
            0x00,
            0x00,
            0x01,
            0x00,
            0x3C,
            self.device_information.range.acc,
            self.device_information.range.gyro,
            0x00,
            0x00,
            0x00,
            0xFF,
            0x00,
            0x00,
            0x00,
            0x00,
            0x00,
            self.device_information.version,
        ])

        checksum = await self.getChecksum(ba_write)
        checksum_hex = await self.right_dec2hex(checksum)
        ba_write = ba_write + bytearray([checksum])  # 19バイト目にチェックサムを設定

        print(f"data: {list(ba_write)}, size: {len(ba_write)}")
        print(f"checksum: {checksum}, hex: {checksum_hex}")

        await self.client.write_gatt_char(CHARACTERISTIC_DEVICE_INFORMATION_UUID, ba_write)

        # 100ms待つ（これがないと即座にdevice informationを読み込まれると正しいデータ取得ができないため）
        await asyncio.sleep(WRITE_WAIT_INTERVAL_SEC)

    async def set_acc_range(self, acc_range):
        """
        acc_range(int): 2,4,8,16G を順番に 0,1,2,3 で指定
        Returns: None
        """
        # acc_rangeの値は2,4,8,16のいずれかなので、チェックする
        if acc_range != 2 and acc_range != 4 and acc_range != 8 and acc_range != 16:
            print("acc_range must be 2, 4, 8, or 16[g].")
            return

        # acc_range を 0,1,2,3 に変換
        acc_range = [2, 4, 8, 16].index(acc_range)

        # デバイス情報を読み込む
        di = await self.read_device_information()

        # デバイス情報のレンジ設定を変更
        di.range.acc = acc_range

        # デバイス情報を書き込む
        await self.write_device_information()

    async def set_data_streaming_mode(self, mode=4):
        """
        データストリーミングモードを設定する

        mode(int): 1,3,4 のいずれか
            0x0D,0x01：リアルタイムデータを取得（従来の200Hzデータ形式）
            0x0D,0x03: リアルタイム（ジャイロ、加速度、圧力）200Hz
            0x0D,0x04: リアルタイム（ジャイロ、加速度、圧力、クオータニオン）100Hz -- デフォルト
        Returns: None
        """
        if mode != 1 and mode != 3 and mode != 4:
            print("mode must be 1, 3, or 4.")
            return
        # 旧APIでストリーミングモードを明示した場合は、
        # 従来どおりrealtimeで取得する。
        self.acquisition_mode = ACQUISITION_MODE_REALTIME
        if mode == READ_MODE_REALTIME_100HZ:
            self.sampling_rate = 100
        else:
            self.sampling_rate = 200
        await self._write_read_mode(mode)

    async def _write_read_mode(self, mode):
        """センサーデータの読み取りモードをデバイスへ設定する。"""
        async with self._request_write_lock:
            await self.client.write_gatt_char(
                CHARACTERISTIC_DEVICE_INFORMATION_UUID,
                bytearray([0x0D, mode]),
            )
        await asyncio.sleep(0.1)

    def _drain_request_queue(self):
        while not self._request_queue.empty():
            try:
                self._request_queue.get_nowait()
            except asyncio.QueueEmpty:
                break

    async def _wait_request_response(self, timeout):
        try:
            return await asyncio.wait_for(
                self._request_queue.get(), timeout=timeout
            )
        except asyncio.TimeoutError:
            return None

    async def _write_request_command(self, payload):
        async with self._request_write_lock:
            await self.client.write_gatt_char(
                CHARACTERISTIC_DEVICE_INFORMATION_UUID,
                bytearray(payload),
            )

    async def _request_control_command(self, subcommand):
        """ところてんの制御コマンドをACKが返るまで再試行する。"""
        for _ in range(REQUEST_COMMAND_RETRIES):
            self._drain_request_queue()
            await self._write_request_command(
                [REQUEST_CONTROL_HEADER, subcommand]
            )
            response = await self._wait_request_response(
                REQUEST_CONTROL_TIMEOUT_SEC
            )
            if (
                response is not None
                and len(response) >= 2
                and response[0] == REQUEST_RESPONSE_HEADER
                and response[1] == subcommand
            ):
                return True
        return False

    async def _prepare_request_collection(self):
        self._request_last_serial = None
        self._request_carry_over = []
        commands = (
            (REQUEST_SUB_STOP_MONITOR, "stop monitor"),
            (REQUEST_SUB_CLEAR, "clear buffered data"),
            (REQUEST_SUB_START_MONITOR, "start monitor"),
        )
        for subcommand, name in commands:
            if not await self._request_control_command(subcommand):
                raise RuntimeError(f"Failed to {name} for request mode.")
        # FW側のリングバッファがデータを保持し始めるのを待つ。
        await asyncio.sleep(1.0)

    async def _get_current_request_serial(self):
        for _ in range(REQUEST_COMMAND_RETRIES):
            self._drain_request_queue()
            await self._write_request_command(
                [REQUEST_CONTROL_HEADER, REQUEST_SUB_CURRENT_SERIAL]
            )
            response = await self._wait_request_response(
                REQUEST_SERIAL_TIMEOUT_SEC
            )
            if (
                response is not None
                and len(response) >= 7
                and response[0] == REQUEST_RESPONSE_HEADER
                and response[1] == REQUEST_SUB_CURRENT_SERIAL
            ):
                serial_number = int.from_bytes(response[2:4], "big")
                watermark = response[4]
                accumulated_count = int.from_bytes(response[5:7], "big")
                return serial_number, watermark, accumulated_count
            await asyncio.sleep(0.001)
        return None

    @staticmethod
    def _serial_distance(start_exclusive, end_inclusive):
        return (end_inclusive - start_exclusive) % UINT16_MODULO

    @staticmethod
    def _expand_request_ranges(requests):
        return [
            (start + offset) % UINT16_MODULO
            for start, count in requests
            for offset in range(count)
        ]

    @staticmethod
    def _compress_request_serials(serials):
        if not serials:
            return []
        result = []
        sorted_serials = sorted(serials)
        start = previous = sorted_serials[0]
        count = 1
        for serial_number in sorted_serials[1:]:
            if serial_number == previous + 1:
                count += 1
            else:
                result.append((start, count))
                start = serial_number
                count = 1
            previous = serial_number
        result.append((start, count))
        return result

    @staticmethod
    def _build_request_packet(requests):
        if len(requests) > REQUEST_MAX_RANGES:
            raise ValueError("A request packet can contain at most 30 ranges.")
        packet = [REQUEST_CONTROL_HEADER, REQUEST_SUB_GET_DATA]
        for start_serial, count in requests:
            packet.extend(
                [
                    (start_serial >> 8) & 0xFF,
                    start_serial & 0xFF,
                    (count >> 8) & 0xFF,
                    count & 0xFF,
                ]
            )
        packet.extend([0] * (4 * (REQUEST_MAX_RANGES - len(requests))))
        return bytearray(packet)

    def _take_request_carry_over(self, max_ranges, max_serials):
        selected = []
        remaining = []
        budget = max_serials
        for start, count in self._request_carry_over:
            if len(selected) >= max_ranges or budget <= 0:
                remaining.append((start, count))
                continue
            take = min(count, budget)
            selected.append((start, take))
            budget -= take
            if take < count:
                remaining.append(
                    ((start + take) % UINT16_MODULO, count - take)
                )
        self._request_carry_over = remaining
        return selected

    async def _receive_requested_data(self, expected_serials):
        received = {}
        no_data_serials = set()
        deadline = (
            asyncio.get_running_loop().time()
            + REQUEST_ONE_SHOT_TIMEOUT_SEC
        )

        while len(received) + len(no_data_serials) < len(expected_serials):
            remaining = deadline - asyncio.get_running_loop().time()
            if remaining <= 0:
                break
            response = await self._wait_request_response(remaining)
            if response is None:
                break
            if (
                len(response) >= 6
                and response[0] == REQUEST_RESPONSE_HEADER
                and response[1] == REQUEST_SUB_GET_DATA
            ):
                start = int.from_bytes(response[2:4], "big")
                count = int.from_bytes(response[4:6], "big")
                for offset in range(count):
                    no_data_serials.add((start + offset) % UINT16_MODULO)
                continue
            if len(response) >= 3 and response[0] == REQUEST_SENSOR_DATA_HEADER:
                serial_number = int.from_bytes(response[1:3], "big")
                if serial_number in expected_serials:
                    received.setdefault(serial_number, response)
        return received, no_data_serials

    def _notify_lost_request_data(self, serials):
        if not serials:
            return
        callback = getattr(self, "lost_data_callback", None)
        if callback is None:
            return
        for start, count in self._compress_request_serials(serials):
            callback(
                (start - 1) % UINT16_MODULO,
                (start + count) % UINT16_MODULO,
            )

    def _deliver_sensor_packet(self, data, check_realtime_loss=False):
        sensor_values = SensorValuesData(
            self,
            data,
            self.device_information.range,
            sampling_rate=self.sampling_rate,
        )
        if check_realtime_loss:
            previous = self.serial_number_prev
            if previous is not None:
                distance = self._serial_distance(
                    previous, sensor_values.serial_number
                )
                if distance > 1:
                    callback = getattr(self, "lost_data_callback", None)
                    if callback is not None:
                        callback(previous, sensor_values.serial_number)
            self.serial_number_prev = sensor_values.serial_number

    async def _poll_request_once(self):
        serial_info = await self._get_current_request_serial()
        if serial_info is None:
            return False
        current_serial, _watermark, accumulated_count = serial_info

        carry_over = self._take_request_carry_over(
            REQUEST_MAX_RANGES - 1,
            REQUEST_MAX_SERIALS,
        )
        carry_over_count = sum(count for _, count in carry_over)
        max_new_request = REQUEST_MAX_SERIALS - carry_over_count

        if self._request_last_serial is None:
            request_size = min(accumulated_count, max_new_request)
            start_serial = (
                (current_serial - (request_size - 1)) % UINT16_MODULO
                if request_size > 0
                else 0
            )
        else:
            need = self._serial_distance(
                self._request_last_serial, current_serial
            )
            if need > REQUEST_RING_BUFFER_CAPACITY:
                skipped = need - REQUEST_RING_BUFFER_CAPACITY
                first_skipped = (
                    self._request_last_serial + 1
                ) % UINT16_MODULO
                skipped_serials = {
                    (first_skipped + offset) % UINT16_MODULO
                    for offset in range(skipped)
                }
                self._notify_lost_request_data(skipped_serials)
                self._request_last_serial = (
                    self._request_last_serial + skipped
                ) % UINT16_MODULO
                self._request_carry_over = []
                need = self._serial_distance(
                    self._request_last_serial, current_serial
                )
            request_size = min(need, max_new_request)
            start_serial = (self._request_last_serial + 1) % UINT16_MODULO

        requests = []
        if request_size > 0:
            requests.append((start_serial, request_size))
        requests.extend(carry_over)
        if not requests:
            return False

        expected_order = self._expand_request_ranges(requests)
        expected_serials = set(expected_order)
        new_serials = {
            (start_serial + offset) % UINT16_MODULO
            for offset in range(request_size)
        }

        self._drain_request_queue()
        await self._write_request_command(self._build_request_packet(requests))
        received, no_data_serials = await self._receive_requested_data(
            expected_serials
        )

        all_missed = expected_serials.difference(received)
        confirmed_lost = all_missed.intersection(no_data_serials)
        ble_loss = all_missed.difference(no_data_serials)
        new_no_data = no_data_serials.intersection(new_serials)
        self._notify_lost_request_data(confirmed_lost)

        if ble_loss:
            self._request_carry_over.extend(
                self._compress_request_serials(ble_loss)
            )
            pending_count = sum(
                count for _, count in self._request_carry_over
            )
            if pending_count > REQUEST_MAX_CARRY_OVER_SERIALS:
                self._notify_lost_request_data(
                    set(self._expand_request_ranges(self._request_carry_over))
                )
                self._request_carry_over = []
                self._request_last_serial = None

        if new_no_data:
            self._request_last_serial = None
            self._request_carry_over = []
        elif request_size > 0:
            self._request_last_serial = (
                start_serial + request_size - 1
            ) % UINT16_MODULO

        for serial_number in expected_order:
            packet = received.get(serial_number)
            if packet is not None:
                self._deliver_sensor_packet(packet)
        return True

    async def _request_poll_loop(self):
        while self._request_running and self.is_connected():
            try:
                await self._poll_request_once()
            except asyncio.CancelledError:
                raise
            except Exception as error:
                print(f"Request mode polling failed: {error}")
            if self._request_running:
                await asyncio.sleep(REQUEST_POLLING_INTERVAL_SEC)

    async def _cancel_request_task(self):
        self._request_running = False
        if self._request_task is None:
            return
        self._request_task.cancel()
        try:
            await self._request_task
        except asyncio.CancelledError:
            pass
        self._request_task = None

    async def _drain_remaining_request_data(self):
        deadline = asyncio.get_running_loop().time() + 30.0
        while asyncio.get_running_loop().time() < deadline:
            collected = await self._poll_request_once()
            if not collected:
                break

    async def set_gyro_range(self, gyro_range):
        """
        gyro_range(int): 250,500,1000,2000[deg/s] を順番に 0,1,2,3 で指定
        Returns: None
        """
        # acc_rangeの値は2,4,8,16のいずれかなので、チェックする
        if gyro_range != 250 and gyro_range != 500 and gyro_range != 1000 and gyro_range != 2000:
            print("gyro_range must be 250, 500, 1000, or 2000[deg/s].")
            return

        # gyro_range を 0,1,2,3 に変換
        gyro_range = [250, 500, 1000, 2000].index(gyro_range)

        # デバイス情報を読み込む
        di = await self.read_device_information()

        # デバイス情報のレンジ設定を変更
        di.range.gyro = gyro_range

        await self.write_device_information()

    async def sensor_values_notification_handler(self, sender, data):
        """
        センサの値を取得したときに呼び出されるハンドラ
        """
        if (self.is_connected() == False):
            return

        if not data:
            return

        if self.acquisition_mode == ACQUISITION_MODE_REQUEST:
            packet = bytes(data)
            if self._request_queue.full():
                try:
                    self._request_queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                self._request_queue.put_nowait(packet)
            except asyncio.QueueFull:
                pass
            return

        # データの長さを確認
        if data[0] == 50 or data[0] == 55 or data[0] == 56:
            self._deliver_sensor_packet(data, check_realtime_loss=True)
        elif data[0] == 40:
            SensorValuesData(self, data, self.device_information.range)

    async def start_sensor_values_notification(self):
        """
        センサの値の通知を開始する。ただしセンサ値のレンジを取得しておかないといけないので、最初にデバイス情報を取得する
        """
        if self._sensor_notification_started:
            return
        await self.read_device_information()
        await self.client.start_notify(
            CHARACTERISTIC_SENSOR_VALUES_UUID,
            self.sensor_values_notification_handler,
        )
        self._sensor_notification_started = True
        self.serial_number_prev = None
        try:
            if self.acquisition_mode == ACQUISITION_MODE_REQUEST:
                await self._write_read_mode(READ_MODE_REQUEST)
                await self._prepare_request_collection()
                self._request_running = True
                self._request_task = asyncio.create_task(
                    self._request_poll_loop()
                )
            else:
                realtime_mode = (
                    READ_MODE_REALTIME_100HZ
                    if self.sampling_rate == 100
                    else READ_MODE_REALTIME_200HZ
                )
                await self._write_read_mode(realtime_mode)
        except Exception:
            await self._cancel_request_task()
            if (
                self.acquisition_mode == ACQUISITION_MODE_REQUEST
                and self.is_connected()
            ):
                try:
                    await self._request_control_command(
                        REQUEST_SUB_STOP_MONITOR
                    )
                except Exception:
                    pass
            self._sensor_notification_started = False
            await self.client.stop_notify(CHARACTERISTIC_SENSOR_VALUES_UUID)
            raise

    async def step_analysis_notification_handler(self, sender, data):
        """
        ステップ解析の値を取得したときに呼び出されるハンドラ
        """
        # print(f"Step analysis: {data[1]}")
        StepAnalysisData(self, data)

    async def start_step_analysis_notification(self):
        """
        ステップ解析の通知を開始する
        """
        await self.client.start_notify(CHARACTERISTIC_STEP_ANALYSIS_UUID, self.step_analysis_notification_handler)

    async def stop_sensor_values_notification(self):
        """
        センサの値の通知を停止する
        """
        if not self._sensor_notification_started:
            return
        try:
            if self.acquisition_mode == ACQUISITION_MODE_REQUEST:
                await self._cancel_request_task()
                stopped = await self._request_control_command(
                    REQUEST_SUB_STOP_MONITOR
                )
                if not stopped:
                    print("Failed to stop monitor for request mode.")
                await self._drain_remaining_request_data()
        finally:
            try:
                await self.client.stop_notify(
                    CHARACTERISTIC_SENSOR_VALUES_UUID
                )
            finally:
                self._sensor_notification_started = False
                self._drain_request_queue()

    async def stop_step_analysis_notification(self):
        """
        ステップ解析の通知を停止する
        """
        await self.client.stop_notify(CHARACTERISTIC_STEP_ANALYSIS_UUID)

    async def disconnect(self):
        """
        ORPHE COREとの接続を切断する
        """
        try:
            if self._sensor_notification_started and self.is_connected():
                await self.stop_sensor_values_notification()
            else:
                await self._cancel_request_task()
                self._sensor_notification_started = False
                self._drain_request_queue()
        finally:
            if self.client is not None:
                await self.client.disconnect()
