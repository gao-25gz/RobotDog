from machine import I2C, Pin
import math
import time

class MPU6050:
    def __init__(self, scl=22, sda=21, address=0x68):
        # 使用静态I2C对象
        self.i2c = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=400000)
        self.addr = address
        
        # 使用元组而不是列表（不可变，内存更小）
        self.acc_offset = (0.0, 0.0, 0.0)
        self.gyro_offset = (0.0, 0.0, 0.0)
        
        # 角度状态
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.last_time = 0
        
        # 加速度值缓存
        self.ax_cal = 0.0
        self.ay_cal = 0.0
        self.az_cal = 0.0
        
        # 常量（避免重复计算）
        self.ACC_SCALE = 16384.0
        self.GYRO_SCALE = 131.0
        
        # 初始化
        self._init_sensor()
    
    def _init_sensor(self):
        # 唤醒传感器
        self.i2c.writeto_mem(self.addr, 0x6B, b'\x00')
        time.sleep_ms(100)
    
    def _bytes_to_int(self, high, low):
        # 更高效的处理方式
        value = (high << 8) | low
        return value - 65536 if value > 32767 else value
    
    def _read_raw(self):
        # 一次性读取，减少I2C调用
        data = self.i2c.readfrom_mem(self.addr, 0x3B, 14)
        
        # 直接解包，避免多次调用_bytes_to_int
        ax = self._bytes_to_int(data[0], data[1])
        ay = self._bytes_to_int(data[2], data[3])
        az = self._bytes_to_int(data[4], data[5])
        
        gx = self._bytes_to_int(data[8], data[9])
        gy = self._bytes_to_int(data[10], data[11])
        gz = self._bytes_to_int(data[12], data[13])
        
        return ax, ay, az, gx, gy, gz
    
    def calibrate(self, samples=300):  # 减少样本数，加速启动
        ax_sum = ay_sum = az_sum = 0.0
        gx_sum = gy_sum = gz_sum = 0.0
        
        for _ in range(samples):
            ax, ay, az, gx, gy, gz = self._read_raw()
            ax_sum += ax
            ay_sum += ay
            az_sum += az
            gx_sum += gx
            gy_sum += gy
            gz_sum += gz
        
        # 转为元组
        self.acc_offset = (
            ax_sum / samples,
            ay_sum / samples,
            (az_sum / samples) - self.ACC_SCALE
        )
        
        self.gyro_offset = (
            gx_sum / samples,
            gy_sum / samples,
            gz_sum / samples
        )
        
        # 校准后重置
        self.reset_angles()
    
    def update(self):
        """优化版本，减少内存分配和计算"""
        # 读取原始数据
        ax, ay, az, gx, gy, gz = self._read_raw()
        
        # 应用校准（避免创建临时变量）
        ax_cal = (ax - self.acc_offset[0]) / self.ACC_SCALE
        ay_cal = (ay - self.acc_offset[1]) / self.ACC_SCALE
        az_cal = (az - self.acc_offset[2]) / self.ACC_SCALE
        
        gx_cal = (gx - self.gyro_offset[0]) / self.GYRO_SCALE
        gy_cal = (gy - self.gyro_offset[1]) / self.GYRO_SCALE
        gz_cal = (gz - self.gyro_offset[2]) / self.GYRO_SCALE
        
        # 缓存加速度值
        self.ax_cal, self.ay_cal, self.az_cal = ax_cal, ay_cal, az_cal
        
        # 时间差计算
        current_time = time.ticks_us()
        dt = time.ticks_diff(current_time, self.last_time) * 0.000001
        self.last_time = current_time
        
        if dt <= 0.0:
            dt = 0.001
        
        # 从加速度计计算角度
        # 使用预先计算的平方和
        ay2_az2 = ay_cal * ay_cal + az_cal * az_cal
        
        # 避免除零
        if ay2_az2 < 0.001:
            ay2_az2 = 0.001
        
        acc_roll = math.degrees(math.atan2(ay_cal, az_cal))
        acc_pitch = math.degrees(math.atan2(-ax_cal, math.sqrt(ay2_az2)))
        
        # 使用固定的alpha值，避免条件判断
        alpha = 0.6
        roll_alpha = 0.8
        
        # Roll角
        self.roll = roll_alpha * (self.roll + gx_cal * dt) + (1.0 - roll_alpha) * acc_roll
        
        # Pitch角 - 简化版本
        # 尝试两种符号，选择变化更小的那个
        pitch_option1 = alpha * (self.pitch - gy_cal * dt) + (1.0 - alpha) * acc_pitch
        pitch_option2 = alpha * (self.pitch + gy_cal * dt) + (1.0 - alpha) * acc_pitch
        
        # 选择变化较小的那个
        diff1 = abs(pitch_option1 - acc_pitch)
        diff2 = abs(pitch_option2 - acc_pitch)
        
        self.pitch = pitch_option1 if diff1 < diff2 else pitch_option2
        
        # Yaw角
        self.yaw += gz_cal * dt
        
        # 角度标准化（优化版）
        self.roll = self._normalize_angle_fast(self.roll)
        self.pitch = self._normalize_angle_fast(self.pitch)
        self.yaw = self._normalize_angle_fast(self.yaw)
        
        # 不返回字典，减少内存分配
        return self.roll, self.pitch, self.yaw, ax_cal, ay_cal, az_cal
    
    
    def _normalize_angle_fast(self, angle):
        """更快的角度标准化"""
        # 使用取模运算，避免循环
        angle = angle % 360.0
        if angle > 180.0:
            angle -= 360.0
        return angle
    
    def get_angles(self):
        """直接返回整数角度，避免每次计算"""
        return (int(self.roll), int(self.pitch), int(self.yaw))
    
    def get_acceleration_int(self):
        """返回整数加速度（放大100倍）"""
        ax = int(self.ax_cal * 100)
        ay = int(self.ay_cal * 100)
        az = int(self.az_cal * 100)
        return (ax, ay, az)
    
    def get_acceleration(self):
        """保持兼容性"""
        if hasattr(self, 'ax_cal'):
            return (int(self.ax_cal*100), int(self.ay_cal*100), int(self.az_cal*100))
        return (0, 0, 0)
    
    def reset_angles(self):
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.last_time = time.ticks_us()