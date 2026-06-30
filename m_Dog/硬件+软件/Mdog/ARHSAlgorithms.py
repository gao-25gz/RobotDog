# ARHSAlgorithms.py
"""
Mahony 滤波器算法编写，供修正ICM20948的零点漂移
用于ICM20948BasicARHS.py调用
"""
import math


class MahonyFilter:
    """Mahony 姿态滤波器（使用 PI 补偿融合加速度计、陀螺仪、磁力计）"""
    def __init__(self, sample_freq, kp=10.0, ki=0.0):
        """
        sample_freq: 采样频率 (Hz)
        kp: 比例增益（默认 10.0）
        ki: 积分增益（默认 0.0，无积分补偿）
        """
        self.sample_freq = sample_freq
        self.kp = kp
        self.ki = ki
        self.q = [1.0, 0.0, 0.0, 0.0]   # 四元数 [w, x, y, z]
        self.e_int = [0.0, 0.0, 0.0]    # 积分误差累积

    def update(self, gx, gy, gz, ax, ay, az, mx, my, mz, dt):
        """
        更新四元数
        输入单位与 Madgwick 相同
        """
        q1, q2, q3, q4 = self.q

        # 归一化加速度计
        norm = math.sqrt(ax*ax + ay*ay + az*az)
        if norm == 0.0:
            return
        norm = 1.0 / norm
        ax *= norm
        ay *= norm
        az *= norm

        # 归一化磁力计
        norm = math.sqrt(mx*mx + my*my + mz*mz)
        if norm == 0.0:
            return
        norm = 1.0 / norm
        mx *= norm
        my *= norm
        mz *= norm

        # 辅助变量
        q1q1 = q1*q1
        q1q2 = q1*q2
        q1q3 = q1*q3
        q1q4 = q1*q4
        q2q2 = q2*q2
        q2q3 = q2*q3
        q2q4 = q2*q4
        q3q3 = q3*q3
        q3q4 = q3*q4
        q4q4 = q4*q4

        # 地磁场参考方向
        hx = (2.0*mx*(0.5 - q3q3 - q4q4) + 2.0*my*(q2q3 - q1q4) + 2.0*mz*(q2q4 + q1q3))
        hy = (2.0*mx*(q2q3 + q1q4) + 2.0*my*(0.5 - q2q2 - q4q4) + 2.0*mz*(q3q4 - q1q2))
        bx = math.sqrt(hx*hx + hy*hy)
        bz = (2.0*mx*(q2q4 - q1q3) + 2.0*my*(q3q4 + q1q2) + 2.0*mz*(0.5 - q2q2 - q3q3))

        # 估计重力方向和磁场方向
        vx = 2.0*(q2q4 - q1q3)
        vy = 2.0*(q1q2 + q3q4)
        vz = q1q1 - q2q2 - q3q3 + q4q4
        wx = 2.0*bx*(0.5 - q3q3 - q4q4) + 2.0*bz*(q2q4 - q1q3)
        wy = 2.0*bx*(q2q3 - q1q4) + 2.0*bz*(q1q2 + q3q4)
        wz = 2.0*bx*(q1q3 + q2q4) + 2.0*bz*(0.5 - q2q2 - q3q3)

        # 误差 = 测量方向与估计方向的叉积
        ex = (ay*vz - az*vy) + (my*wz - mz*wy)
        ey = (az*vx - ax*vz) + (mz*wx - mx*wz)
        ez = (ax*vy - ay*vx) + (mx*wy - my*wx)

        # 积分误差
        if self.ki > 0.0:
            self.e_int[0] += ex * dt
            self.e_int[1] += ey * dt
            self.e_int[2] += ez * dt
        else:
            self.e_int = [0.0, 0.0, 0.0]

        # 补偿陀螺仪
        gx += self.kp * ex + self.ki * self.e_int[0]
        gy += self.kp * ey + self.ki * self.e_int[1]
        gz += self.kp * ez + self.ki * self.e_int[2]

        # 四元数微分方程（一阶积分）
        pa = q2
        pb = q3
        pc = q4
        q1 += (-q2*gx - q3*gy - q4*gz) * (0.5 * dt)
        q2 += ( q1*gx + pb*gz - pc*gy) * (0.5 * dt)
        q3 += ( q1*gy - pa*gz + pc*gx) * (0.5 * dt)
        q4 += ( q1*gz + pa*gy - pb*gx) * (0.5 * dt)

        # 归一化
        norm = math.sqrt(q1*q1 + q2*q2 + q3*q3 + q4*q4)
        if norm == 0.0:
            norm = 1.0
        norm = 1.0 / norm
        self.q = [q1*norm, q2*norm, q3*norm, q4*norm]

    def get_euler(self):
        """与 Madgwick 相同的欧拉角计算"""
        q0, q1, q2, q3 = self.q
        sinr_cosp = 2.0 * (q0*q1 + q2*q3)
        cosr_cosp = 1.0 - 2.0 * (q1*q1 + q2*q2)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q0*q2 - q3*q1)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi/2, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2.0 * (q0*q3 + q1*q2)
        cosy_cosp = 1.0 - 2.0 * (q2*q2 + q3*q3)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)