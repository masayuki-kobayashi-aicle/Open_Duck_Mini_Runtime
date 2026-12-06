import adafruit_bno055
import board
import busio
import numpy as np
import os
import pickle

from queue import Queue
from threading import Thread
import time


# TODO filter spikes
class Imu:
    def __init__(
        self, sampling_freq, user_pitch_bias=0, calibrate=False, upside_down=True
    ):
        self.sampling_freq = sampling_freq
        self.calibrate = calibrate

        self.upside_down = upside_down
        self.i2c = busio.I2C(board.SCL, board.SDA)
        self.imu = adafruit_bno055.BNO055_I2C(self.i2c)

        # self.imu.mode = adafruit_bno055.IMUPLUS_MODE
        # self.imu.mode = adafruit_bno055.ACCGYRO_MODE
        # self.imu.mode = adafruit_bno055.GYRONLY_MODE
        self.imu.mode = adafruit_bno055.NDOF_MODE
        # self.imu.mode = adafruit_bno055.NDOF_FMC_OFF_MODE

        if upside_down:
            self.imu.axis_remap = (
                adafruit_bno055.AXIS_REMAP_Y,
                adafruit_bno055.AXIS_REMAP_X,
                adafruit_bno055.AXIS_REMAP_Z,
                adafruit_bno055.AXIS_REMAP_NEGATIVE,
                adafruit_bno055.AXIS_REMAP_NEGATIVE,
                adafruit_bno055.AXIS_REMAP_NEGATIVE,
            )

        else:
            self.imu.axis_remap = (
                adafruit_bno055.AXIS_REMAP_Y,
                adafruit_bno055.AXIS_REMAP_X,
                adafruit_bno055.AXIS_REMAP_Z,
                adafruit_bno055.AXIS_REMAP_NEGATIVE,
                adafruit_bno055.AXIS_REMAP_POSITIVE,
                adafruit_bno055.AXIS_REMAP_POSITIVE,
            )

        if self.calibrate:
            self.imu.mode = adafruit_bno055.NDOF_MODE
            calibrated = self.imu.calibrated
            while not calibrated:
                print("Calibration status: ", self.imu.calibration_status)
                print("Calibrated : ", self.imu.calibrated)
                calibrated = self.imu.calibrated
                time.sleep(0.1)
            print("CALIBRATION DONE")
            offsets_accelerometer = self.imu.offsets_accelerometer
            offsets_gyroscope = self.imu.offsets_gyroscope
            offsets_magnetometer = self.imu.offsets_magnetometer

            imu_calib_data = {
                "offsets_accelerometer": offsets_accelerometer,
                "offsets_gyroscope": offsets_gyroscope,
                "offsets_magnetometer": offsets_magnetometer,
            }
            for k, v in imu_calib_data.items():
                print(k, v)

            pickle.dump(imu_calib_data, open("imu_calib_data.pkl", "wb"))

            print("Saved", "imu_calib_data.pkl")
            exit()

        if os.path.exists("imu_calib_data.pkl"):
            imu_calib_data = pickle.load(open("imu_calib_data.pkl", "rb"))
            self.imu.mode = adafruit_bno055.CONFIG_MODE
            time.sleep(0.1)
            self.imu.offsets_accelerometer = imu_calib_data["offsets_accelerometer"]
            self.imu.offsets_gyroscope = imu_calib_data["offsets_gyroscope"]
            self.imu.offsets_magnetometer = imu_calib_data["offsets_magnetometer"]
            self.imu.mode = adafruit_bno055.NDOF_MODE
            time.sleep(0.1)
        else:
            print("imu_calib_data.pkl not found")
            print("Imu is running uncalibrated")

        self.x_offset = 0

        # self.tare_x()

        self.last_imu_data = [0, 0, 0, 0]
        self.last_imu_data = {
            "gyro": [0, 0, 0],
            "accelero": [0, 0, 0],
        }
        self.imu_queue = Queue(maxsize=1)
        self.last_ok_time = time.time()
        self.reinit_count = 0
        Thread(target=self.imu_worker, daemon=True).start()

    def tare_x(self):
        print("Taring x ...")
        x_values = []
        num_values = 100
        ok = False
        while not ok:
            x_values.append(np.array(self.imu.acceleration)[0])

            x_values = x_values[-num_values:]

            if len(x_values) == num_values:
                mean = np.mean(x_values)
                std = np.std(x_values)
                if std < 0.05:
                    ok = True
                    self.x_offset = mean
                    print("Tare x done")
                else:
                    print(std)

            time.sleep(0.01)

    # 連続でこの回数 読み出しに失敗したら BNO055 を作り直す（リセット後は CONFIG モードに戻り
    # 全0/None しか返さず、ライブラリはコンストラクタでしかモードを設定しないため）
    REINIT_AFTER = 10

    def _recover(self):
        try:
            time.sleep(1.0)
            self.imu = adafruit_bno055.BNO055_I2C(self.i2c)
            self.imu.mode = adafruit_bno055.NDOF_MODE
            if self.upside_down:
                self.imu.axis_remap = (
                    adafruit_bno055.AXIS_REMAP_Y,
                    adafruit_bno055.AXIS_REMAP_X,
                    adafruit_bno055.AXIS_REMAP_Z,
                    adafruit_bno055.AXIS_REMAP_NEGATIVE,
                    adafruit_bno055.AXIS_REMAP_NEGATIVE,
                    adafruit_bno055.AXIS_REMAP_NEGATIVE,
                )
            else:
                self.imu.axis_remap = (
                    adafruit_bno055.AXIS_REMAP_Y,
                    adafruit_bno055.AXIS_REMAP_X,
                    adafruit_bno055.AXIS_REMAP_Z,
                    adafruit_bno055.AXIS_REMAP_NEGATIVE,
                    adafruit_bno055.AXIS_REMAP_POSITIVE,
                    adafruit_bno055.AXIS_REMAP_POSITIVE,
                )
            if os.path.exists("imu_calib_data.pkl"):
                cal = pickle.load(open("imu_calib_data.pkl", "rb"))
                self.imu.mode = adafruit_bno055.CONFIG_MODE
                time.sleep(0.1)
                self.imu.offsets_accelerometer = cal["offsets_accelerometer"]
                self.imu.offsets_gyroscope = cal["offsets_gyroscope"]
                self.imu.offsets_magnetometer = cal["offsets_magnetometer"]
                self.imu.mode = adafruit_bno055.NDOF_MODE
                time.sleep(0.1)
            self.reinit_count += 1
            print("[IMU]: reinitialized (count=%d)" % self.reinit_count)
        except Exception as e:
            print("[IMU]: reinit failed:", e)

    def is_healthy(self, max_age=0.5):
        """直近 max_age 秒以内に正常な IMU 値を受け取っていれば True。"""
        return (time.time() - self.last_ok_time) <= max_age

    def imu_worker(self):
        bad = 0
        while True:
            s = time.time()
            try:
                gyro = self.imu.gyro
                accelero = self.imu.acceleration
                if gyro is None or accelero is None or any(
                    v is None for v in (*gyro, *accelero)
                ):
                    raise RuntimeError("IMU read returned None")
                gyro = np.array(gyro, dtype=float)
                accelero = np.array(accelero, dtype=float)
                if not (gyro.any() or accelero.any()):
                    raise RuntimeError("IMU read returned all zeros")
                # BNO055 の測定範囲（加速度 ±4g、ジャイロ ±2000dps）を超える値は誤読。
                # 方策に入れると出力が跳ねるので読み捨てる（実機で加速度 -318 m/s2 を観測）
                if np.abs(accelero).max() > 40.0 or np.abs(gyro).max() > 35.0:
                    raise RuntimeError("IMU read out of range")
            except Exception as e:
                bad += 1
                if bad == 1 or bad % 50 == 0:
                    print("[IMU]:", e)
                if bad >= self.REINIT_AFTER:
                    self._recover()
                    bad = 0
                time.sleep(0.02)
                continue
            bad = 0
            self.last_ok_time = time.time()

            accelero[0] -= self.x_offset

            data = {
                "gyro": gyro,
                "accelero": accelero,
            }

            # 消費側が get_data() を呼ばない間（IMU 異常で直前姿勢を保持中など）も
            # ここで詰まらないよう、古い値を捨てて最新値に置き換える。
            # 詰まると last_ok_time が更新されず is_healthy() が復帰しなくなる。
            try:
                self.imu_queue.get_nowait()
            except Exception:
                pass
            self.imu_queue.put(data)
            took = time.time() - s
            time.sleep(max(0, 1 / self.sampling_freq - took))

    def get_data(self):
        try:
            self.last_imu_data = self.imu_queue.get(False)  # non blocking
        except Exception:
            pass

        return self.last_imu_data


if __name__ == "__main__":
    imu = Imu(50, upside_down=False)
    while True:
        data = imu.get_data()
        # print(data)
        print("gyro", np.around(data["gyro"], 3))
        print("accelero", np.around(data["accelero"], 3))
        print("---")
        time.sleep(1 / 25)
