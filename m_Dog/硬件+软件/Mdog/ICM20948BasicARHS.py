# ICM20948BasicARHS.py
"""
本函数支持 ICM20948 的加速度计、陀螺仪和磁力计。
使用 Mahony 滤波算法（或互补滤波 + 磁力计）以获得稳定的四元数。
输出欧拉角（roll, pitch, yaw）和加速度（g）。
"""
import time
import math
from ICM20948 import ICM20948
from ARHSAlgorithms import MahonyFilter   # 仅使用 Mahony 滤波器

class ICM20948AHRS:
    def __init__(self, i2c_bus=None, acc_fs=16, gyro_fs=250, sample_rate=100, kp=10.0, ki=0.0):
        """
        初始化 AHRS 解算器（使用 Mahony 滤波器）
        i2c_bus:      可传入 smbus2 实例，若为 None 则自动创建
        acc_fs:       加速度计量程（2,4,8,16），默认 16g
        gyro_fs:      陀螺仪量程（250,500,1000,2000），默认 250°/s
        sample_rate:  期望采样频率 (Hz)，用于滤波器内部时间常数
        kp:           Mahony 滤波器比例增益
        ki:           Mahony 滤波器积分增益
        """
        self.imu = ICM20948(i2c_bus=i2c_bus)
        # 配置量程
        self.imu.set_accelerometer_full_scale(acc_fs)
        self.imu.set_gyro_full_scale(gyro_fs)
        # 设置采样率
        self.imu.set_accelerometer_sample_rate(sample_rate)
        self.imu.set_gyro_sample_rate(sample_rate)

        # 校准偏移量（物理单位）
        self.acc_offset = [0.0, 0.0, 0.0]
        self.gyro_offset = [0.0, 0.0, 0.0]
        self.mag_offset = [0.0, 0.0, 0.0]   # 硬磁偏移 (uT)
        self.mag_scale = [1.0, 1.0, 1.0]    # 暂不做软磁校正

        # 创建 Mahony 滤波器
        self.filter = MahonyFilter(sample_rate, kp=kp, ki=ki)

        # 时间戳,用于计算两次更新之间的时间差 dt
        self.last_time = time.time()

        # 缓存
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.ax_cal = 0.0
        self.ay_cal = 0.0
        self.az_cal = 0.0

    def calibrate(self, samples=300):
        """静态校准加速度计和陀螺仪（传感器水平静止）"""
        print("正在校准加速度计和陀螺仪(请将传感器置于水平静止状态)...")
        ax_sum = ay_sum = az_sum = 0.0
        gx_sum = gy_sum = gz_sum = 0.0
        for _ in range(samples):
            ax, ay, az, gx, gy, gz = self.imu.read_accelerometer_gyro_data() # 读取加速度和角速度原始值
            ax_sum += ax
            ay_sum += ay
            az_sum += az
            gx_sum += gx
            gy_sum += gy
            gz_sum += gz
            time.sleep(0.002)

        # 加速度计偏移：静止时 Z 轴应为 1g，X/Y 为 0
        self.acc_offset[0] = ax_sum / samples
        self.acc_offset[1] = ay_sum / samples
        self.acc_offset[2] = (az_sum / samples) - 1.0
        # 陀螺仪偏移：静止时角速度应为 0
        self.gyro_offset[0] = gx_sum / samples
        self.gyro_offset[1] = gy_sum / samples
        self.gyro_offset[2] = gz_sum / samples
        print(f"Acc offsets: {self.acc_offset}")
        print(f"Gyro offsets: {self.gyro_offset}")

    def calibrate_mag(self, samples=200):
        """旋转传感器覆盖所有方向，记录各轴磁力计读数的极值，计算硬磁偏移（即中心点）"""
        print("Calibrating magnetometer (rotate sensor in all directions)...")
        mx_min = mx_max = my_min = my_max = mz_min = mz_max = None
        valid = 0
        for _ in range(samples):
            try:
                mx, my, mz = self.imu.read_magnetometer_data()
            except RuntimeError:
                continue
            if valid == 0:
                mx_min = mx_max = mx
                my_min = my_max = my
                mz_min = mz_max = mz
            else:
                mx_min = min(mx_min, mx)
                mx_max = max(mx_max, mx)
                my_min = min(my_min, my)
                my_max = max(my_max, my)
                mz_min = min(mz_min, mz)
                mz_max = max(mz_max, mz)
            valid += 1
            time.sleep(0.01)

        if valid == 0:
            print("No valid magnetometer data collected.")
            return

        self.mag_offset[0] = (mx_min + mx_max) / 2.0
        self.mag_offset[1] = (my_min + my_max) / 2.0
        self.mag_offset[2] = (mz_min + mz_max) / 2.0
        print(f"Mag offsets: {self.mag_offset}")

    def update(self):
        """读取传感器数据，应用校准和轴映射，更新姿态，返回 (roll, pitch, yaw, ax, ay, az)"""
        # 计算 dt
        now = time.time()
        dt = now - self.last_time
        self.last_time = now
        if dt <= 0.0 or dt > 0.1:
            dt = 0.01

        # 读取原始物理值（单位：加速度 g，陀螺仪 dps，磁力计 uT）
        ax, ay, az, gx, gy, gz = self.imu.read_accelerometer_gyro_data()
        mx, my, mz = self.imu.read_magnetometer_data()

        # 应用校准偏移
        ax_cal = ax - self.acc_offset[0]
        ay_cal = ay - self.acc_offset[1]
        az_cal = az - self.acc_offset[2]
        gx_cal = gx - self.gyro_offset[0]
        gy_cal = gy - self.gyro_offset[1]
        gz_cal = gz - self.gyro_offset[2]
        mx_cal = mx - self.mag_offset[0]
        my_cal = my - self.mag_offset[1]
        mz_cal = mz - self.mag_offset[2]

        # 轴映射（根据传感器实际安装方向调整）
        ax_map = ay_cal
        ay_map = ax_cal
        az_map = -az_cal

        gx_map = gy_cal
        gy_map = gx_cal
        gz_map = -gz_cal
        gx_rad = math.radians(gx_map)
        gy_rad = math.radians(gy_map)
        gz_rad = math.radians(gz_map)

        mx_map = my_cal
        my_map = mx_cal
        mz_map = -mz_cal

        # 调用 Mahony 滤波器更新
        self.filter.update(gx_rad, gy_rad, gz_rad,
                           ax_map, ay_map, az_map,
                           mx_map, my_map, mz_map,
                           dt)

        # 获取欧拉角
        self.roll, self.pitch, self.yaw = self.filter.get_euler()

        # 缓存校准后的加速度
        self.ax_cal = ax_cal
        self.ay_cal = ay_cal
        self.az_cal = az_cal

        return self.roll, self.pitch, self.yaw, ax_cal, ay_cal, az_cal

    # ---------- 兼容原有接口 ----------
    def get_angles(self):
        """返回整数角度（度）"""
        return int(self.roll), int(self.pitch), int(self.yaw)

    def get_acceleration_int(self):
        """返回整数加速度（放大100倍）"""
        ax = int(self.ax_cal * 100)
        ay = int(self.ay_cal * 100)
        az = int(self.az_cal * 100)
        return ax, ay, az

    def get_acceleration(self):
        return self.get_acceleration_int()

    def reset_angles(self):
        """重置姿态角为零，并重置 Mahony 滤波器"""
        self.roll = self.pitch = self.yaw = 0.0
        # 重新创建滤波器，保留原来的 kp, ki 和 sample_freq
        self.filter = MahonyFilter(self.filter.sample_freq,
                                   kp=self.filter.kp,
                                   ki=self.filter.ki)
        self.last_time = time.time()