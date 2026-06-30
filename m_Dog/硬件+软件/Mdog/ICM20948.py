# ICM20948.py
"""
ICM20948九轴传感器驱动模块，集成加速度计、陀螺仪和AK09916磁力计，提供原始数据读取、量程/采样率配置及温度读取功能
"""
import time
import math
from machine import I2C, Pin

# 寄存器地址定义
ICM20948_BANK_SEL = 0x7f
ICM20948_WHO_AM_I = 0x00
ICM20948_USER_CTRL = 0x03
ICM20948_PWR_MGMT_1 = 0x06
ICM20948_PWR_MGMT_2 = 0x07
ICM20948_INT_PIN_CFG = 0x0F
ICM20948_ACCEL_XOUT_H = 0x2D
ICM20948_GRYO_XOUT_H = 0x33
ICM20948_ACCEL_CONFIG = 0x14
ICM20948_GYRO_CONFIG_1 = 0x01
ICM20948_GYRO_SMPLRT_DIV = 0x00
ICM20948_ACCEL_SMPLRT_DIV_1 = 0x10
ICM20948_ACCEL_SMPLRT_DIV_2 = 0x11

# AK09916 磁力计地址
AK09916_I2C_ADDR = 0x0c
AK09916_WIA = 0x01
AK09916_ST1 = 0x10
AK09916_HXL = 0x11
AK09916_CNTL2 = 0x31
AK09916_CNTL3 = 0x32

CHIP_ID = 0xEA
AK09916_CHIP_ID = 0x09


class ICM20948:
    def __init__(self, i2c_addr=0x68, i2c_bus=None, scl=12, sda=11):
        """
        初始化 ICM20948
        i2c_addr: 设备地址，AD0 = 0（接地） → 地址为 0x68
        i2c_bus: 如果为 None，则自动创建 I2C 对象；否则使用传入的 I2C 实例
        scl, sda: 仅当 i2c_bus 为 None 时使用
        """
        self._addr = i2c_addr
        self._bank = -1

        if i2c_bus is None:
            self._bus = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=400000)
        else:
            self._bus = i2c_bus

        # 唤醒传感器并检查 ID
        self._set_bank(0)
        self._write_byte(ICM20948_PWR_MGMT_1, 0x01)   # 清除睡眠位
        time.sleep_ms(50)
        whoami = self._read_byte(ICM20948_WHO_AM_I)
        if whoami != CHIP_ID:
            raise RuntimeError("ICM20948 not found, WHO_AM_I=0x%02X" % whoami)

        # 配置加速度计和陀螺仪（默认量程16g，250dps）
        self._set_bank(2)
        self._write_byte(ICM20948_ACCEL_CONFIG, 0x18)   # ±16g
        self._write_byte(ICM20948_GYRO_CONFIG_1, 0x01)  # ±250dps，使能DLPF
        self._set_bank(0)
        self._write_byte(ICM20948_INT_PIN_CFG, 0x02)    # 使能I2C旁路模式
        time.sleep_ms(50)

        # 初始化磁力计 AK09916
        self._init_magnetometer()

    # ---------- 底层 I2C 读写 ----------
    def _write_byte(self, reg, value, addr=None):
        if addr is None:
            addr = self._addr
        self._bus.writeto_mem(addr, reg, bytes([value]))

    def _read_byte(self, reg, addr=None):
        if addr is None:
            addr = self._addr
        return self._bus.readfrom_mem(addr, reg, 1)[0]

    def _read_bytes(self, reg, length, addr=None):
        if addr is None:
            addr = self._addr
        return self._bus.readfrom_mem(addr, reg, length)

    def _set_bank(self, bank):
        """切换用户 Bank (0-3)"""
        if self._bank != bank:
            self._write_byte(ICM20948_BANK_SEL, bank << 4)
            self._bank = bank

    def _init_magnetometer(self):
        """初始化 AK09916 磁力计"""
        # 检查 ID
        whoami = self._read_byte(AK09916_WIA, AK09916_I2C_ADDR)
        if whoami != AK09916_CHIP_ID:
            raise RuntimeError("AK09916 not found, ID=0x%02X" % whoami)
        # 软复位
        self._write_byte(AK09916_CNTL3, 0x01, AK09916_I2C_ADDR)
        time.sleep_ms(10)
        # 设置为连续测量模式 100Hz
        self._write_byte(AK09916_CNTL2, 0x06, AK09916_I2C_ADDR)
        time.sleep_ms(10)

    # ---------- 公开方法（兼容原接口） ----------
    def read_accelerometer_gyro_data(self):
        """读取加速度计和陀螺仪数据，返回 (ax, ay, az, gx, gy, gz) 物理单位：
           加速度：g，陀螺仪：度/秒
        """
        self._set_bank(0)
        data = self._read_bytes(ICM20948_ACCEL_XOUT_H, 12)
        # 大端有符号16位
        ax = (data[0] << 8) | data[1]
        ay = (data[2] << 8) | data[3]
        az = (data[4] << 8) | data[5]
        gx = (data[6] << 8) | data[7]
        gy = (data[8] << 8) | data[9]
        gz = (data[10] << 8) | data[11]
        # 转换为有符号
        for v in (ax, ay, az, gx, gy, gz):
            if v > 32767:
                v -= 65536

        # 获取当前量程对应的灵敏度
        self._set_bank(2)
        acc_cfg = self._read_byte(ICM20948_ACCEL_CONFIG)
        acc_scale = (acc_cfg & 0x06) >> 1
        acc_sensitivity = [16384.0, 8192.0, 4096.0, 2048.0][acc_scale]

        gyro_cfg = self._read_byte(ICM20948_GYRO_CONFIG_1)
        gyro_scale = (gyro_cfg & 0x06) >> 1
        gyro_sensitivity = [131.0, 65.5, 32.8, 16.4][gyro_scale]

        self._set_bank(0)

        ax = ax / acc_sensitivity
        ay = ay / acc_sensitivity
        az = az / acc_sensitivity
        gx = gx / gyro_sensitivity
        gy = gy / gyro_sensitivity
        gz = gz / gyro_sensitivity
        return ax, ay, az, gx, gy, gz

    def read_magnetometer_data(self, timeout=1.0):
        """读取磁力计数据，返回 (mx, my, mz) 单位：uT
           注意：此方法会阻塞直到数据就绪
        """
        # 触发单次测量
        self._write_byte(AK09916_CNTL2, 0x01, AK09916_I2C_ADDR)
        start = time.ticks_ms()
        while True:
            st1 = self._read_byte(AK09916_ST1, AK09916_I2C_ADDR)
            if st1 & 0x01:
                break
            if time.ticks_diff(time.ticks_ms(), start) > timeout * 1000:
                raise RuntimeError("Magnetometer timeout")
            time.sleep_ms(1)

        data = self._read_bytes(AK09916_HXL, 6, AK09916_I2C_ADDR)
        # 小端序
        mx = (data[1] << 8) | data[0]
        my = (data[3] << 8) | data[2]
        mz = (data[5] << 8) | data[4]
        # 转换为有符号
        for v in (mx, my, mz):
            if v > 32767:
                v -= 65536
        # 转换为 uT（1 LSB = 0.15 uT）
        mx *= 0.15
        my *= 0.15
        mz *= 0.15
        return mx, my, mz

    # ---------- 配置函数（保持接口兼容） ----------
    def set_accelerometer_full_scale(self, scale=16):
        """设置加速度计量程：2,4,8,16 (g)"""
        mapping = {2:0, 4:1, 8:2, 16:3}
        if scale not in mapping:
            raise ValueError("Invalid accel scale")
        self._set_bank(2)
        val = self._read_byte(ICM20948_ACCEL_CONFIG) & 0b11111001
        val |= (mapping[scale] << 1)
        self._write_byte(ICM20948_ACCEL_CONFIG, val)

    def set_gyro_full_scale(self, scale=250):
        """设置陀螺仪量程：250,500,1000,2000 (度/秒)"""
        mapping = {250:0, 500:1, 1000:2, 2000:3}
        if scale not in mapping:
            raise ValueError("Invalid gyro scale")
        self._set_bank(2)
        val = self._read_byte(ICM20948_GYRO_CONFIG_1) & 0b11111001
        val |= (mapping[scale] << 1)
        self._write_byte(ICM20948_GYRO_CONFIG_1, val)

    def set_accelerometer_sample_rate(self, rate=125):
        """设置加速度计采样率 (Hz)"""
        self._set_bank(2)
        div = int((1125.0 / rate) - 1)
        self._write_byte(ICM20948_ACCEL_SMPLRT_DIV_1, (div >> 8) & 0xFF)
        self._write_byte(ICM20948_ACCEL_SMPLRT_DIV_2, div & 0xFF)

    def set_gyro_sample_rate(self, rate=125):
        """设置陀螺仪采样率 (Hz)"""
        self._set_bank(2)
        div = int((1125.0 / rate) - 1)
        self._write_byte(ICM20948_GYRO_SMPLRT_DIV, div)

    # ---------- 以下为可选的便捷方法 ----------
    def read_temperature(self):
        """读取温度（摄氏度）"""
        self._set_bank(0)
        data = self._read_bytes(ICM20948_ACCEL_XOUT_H + 6, 2)  # 温度寄存器在加速度之后
        temp_raw = (data[0] << 8) | data[1]
        if temp_raw > 32767:
            temp_raw -= 65536
        # 公式见数据手册
        temp_c = (temp_raw - 21) / 333.87 + 21
        return temp_c


# 测试代码（MicroPython 环境）
if __name__ == "__main__":
    imu = ICM20948(scl=22, sda=21)
    while True:
        ax, ay, az, gx, gy, gz = imu.read_accelerometer_gyro_data()
        mx, my, mz = imu.read_magnetometer_data()
        print("Accel: {:.2f} {:.2f} {:.2f} g".format(ax, ay, az))
        print("Gyro:  {:.2f} {:.2f} {:.2f} deg/s".format(gx, gy, gz))
        print("Mag:   {:.2f} {:.2f} {:.2f} uT".format(mx, my, mz))
        time.sleep(0.5)