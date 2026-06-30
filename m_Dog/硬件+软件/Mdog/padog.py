# padog.py
"""
机器狗运动控制主程序，集成步态调度（Trot/Walk/特技动作）、逆运动学计算、IMU姿态稳定补偿、舵机输出及电池电压监测，通过mainloop()循环执行实时控制。
ps:末尾有步态曲线生成函数swing_curve_generate和support_curve_generate，在GAIT中调用以生成动作
"""

# 加载预置参数
import SERVO
import GAIT
import IK
import time
from machine import Pin, PWM, ADC, Timer, I2C
import load_config
import gc
from ICM20948BasicARHS import ICM20948AHRS  # 使用 ICM20948 九轴融合
import stab

# 加载配置字典
cfg = load_config.load_config()
# 将配置注入到当前模块（padog.py）的全局变量
globals().update(cfg)

# 硬件初始化
adc = ADC(Pin(33))  # 电压引脚
pin_servo_vol = Pin(25, Pin.OUT)  # 舵机输出
buzzer = PWM(Pin(13), freq=0, duty=0)
pin_servo_vol.value(1)

# 创建 I2C 总线供 IMU 使用
i2c_imu = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)

# ========== APA102 LED 驱动 ==========############小灯相关
class APA102:
    def __init__(self, data_pin, clock_pin, num_leds=1)
        self.data = Pin(data_pin, Pin.OUT)
        self.clock = Pin(clock_pin, Pin.OUT)
        self.num_leds = num_leds
        self.buf = bytearray(4 + 4*num_leds + 4)  # start + LED*N + end
        # 构建起始帧
        self.buf[0:4] = b'\x00\x00\x00\x00'
        # 构建结束帧
        end_len = 4
        for i in range(4, 4+end_len):
            self.buf[-end_len + (i-4)] = 0xFF
        self.clear()

    def _write_frame(self):
        self.data.off()
        self.clock.off()
        for b in self.buf:
            for i in range(8):
                if (b >> (7 - i)) & 1:
                    self.data.on()
                else:
                    self.data.off()
                self.clock.on()
                self.clock.off()
        self.data.off()

    def set_led(self, index, r, g, b, brightness=0x1F):
        if index >= self.num_leds:
            return
        offset = 4 + index*4
        # 亮度格式: 0b11100000 | brightness (5 bit)
        self.buf[offset] = 0xE0 | (brightness & 0x1F)
        self.buf[offset+1] = b
        self.buf[offset+2] = g
        self.buf[offset+3] = r
        self._write_frame()

    def clear(self):
        for i in range(self.num_leds):
            self.set_led(i, 0, 0, 0)

# 全局状态变量（优化：减少全局变量数量）
class DogState:
    def __init__(self):
        self.t = 0
        self.TIME1 = 0
        self.init_x = 0
        self.init_y = -60
        self.X_S = 0
        self.X_goal = 0
        self.spd = 2
        self.spd_goal = 2
        self.H_goal = 60
        self.init_case = 0
        self.gait_mode = 2
        self.stop_run_node = 0
        self.IK_ERROR = 0
        self.normal_node = 0
        self.error_node = 0
        self.empty_power_count = 0
        self.Kp_V = 1
        self.act_tran_mov_kp = tran_mov_kp
        self.hamm = 0
        self.action = 0
        self.l = 1
        self.r = 1
        self.h1 = h1
        self.s1 = s1
        self.s2 = s2
        self.s3 = s3
        self.s4 = s4
        self.h2 = h2
        self.h3 = h3
        self.h4 = h4
        self.speed = speed
        self.imu = None # 使用ICM20948
        self.imureset = False
        self.Stabilizer = None

        # ========== 云台控制相关 ==========
        self.pan_speed = 0  # 左右速度指令 -3..3
        self.tilt_speed = 0  # 上下速度指令 -3..3
        self.pan_angle = 90  # 当前左右角度（中位90°）
        self.tilt_angle = 90  # 当前上下角度（中位90°）
        self.last_gimbal_time = time.ticks_ms()  # 上次更新时间（ms）
        self.gimbal_max_speed = 30  # 最大角速度 °/s（对应输入±2）
        # 限位
        self.pan_min = 0  # 左右最小角度（对应-90°）
        self.pan_max = 180  # 左右最大角度（对应+90°）
        self.tilt_min = 45  # 上下最小角度（对应-45°）
        self.tilt_max = 135  # 上下最大角度（对应+45°）
        # 舵机引脚（根据实际接线修改，确保不与腿舵机冲突）
        self.pan_pin = 15  # 左右舵机信号引脚###################测试用
        self.tilt_pin = 14  # 上下舵机信号引脚#######################

        self.led = None  # APA102 实例
        self.charging = False  # 充电标志（外部设置）#########################
        self.ble_config_mode = False  # 蓝牙配网标志（外部设置）###########################改！
        self.last_led_update = 0  # 用于闪烁计时


state = DogState()
#state.imu = MPU6050(scl=22, sda=21)
# 初始化 ICM20948 九轴融合器（采样率 100Hz，量程 16g，250dps）
state.imu = ICM20948AHRS(i2c_bus=i2c_imu, acc_fs=16, gyro_fs=250, sample_rate=100, kp=10.0, ki=0.0)

# 初始化 APA102 LED（引脚38=数据, 39=时钟）
state.led = APA102(data_pin=39, clock_pin=38, num_leds=1)

# 初始化云台舵机到中位
SERVO.angle(state.pan_pin, state.pan_angle)
SERVO.angle(state.tilt_pin, state.tilt_angle)


def get_battery_level():
    """获取当前7.4V电池电量百分比（0-100）"""
    try:
        # 初始化ADC（使用GPIO33，根据实际硬件调整）
        adc = ADC(Pin(33))
        adc.atten(ADC.ATTN_11DB)  # 测量范围0-3.6V
        adc.width(ADC.WIDTH_12BIT)  # 12位精度

        # 读取ADC值（0-4095）
        adc_value = adc.read()
        print('adcvalue', adc_value)

        # 转换为电压（假设使用适当的分压电路）
        # 7.4V电池需要使用分压电路，假设分压比为3:1
        voltage = read_voltage(adc_value)  # 乘以3是因为3:1分压
        print("vo", voltage)
        # 7.4V锂电池电压范围：6.0V-8.4V，对应0%-100%
        min_voltage = 5.5  # 放电截止电压
        max_voltage = 7.5  # 满电电压

        # 计算百分比
        voltage = max(min_voltage, min(voltage, max_voltage))  # 限制在有效范围
        battery_percent = (voltage - min_voltage) / (max_voltage - min_voltage) * 100
        print("voltage", voltage, "battery_percent", battery_percent)
        battery_percent = max(0, min(100, battery_percent))  # 限制在0-100范围内
        print(battery_percent)
        return int(battery_percent)

    except Exception as e:
        print("获取电池电量失败:", e)
        return 0


def sync_globals():
    globals()['l'] = state.l
    globals()['r'] = state.r
    globals()['spd_goal'] = state.spd_goal
    globals()['speed'] = state.speed
    globals()['gait_mode'] = state.gait_mode
    globals()['action'] = state.action
    globals()['init_case'] = state.init_case
    globals()['s1'] = state.s1;
    globals()['h1'] = state.h1
    globals()['s2'] = state.s2;
    globals()['h2'] = state.h2
    globals()['s3'] = state.s3;
    globals()['h3'] = state.h3
    globals()['s4'] = state.s4;
    globals()['h4'] = state.h4


# 电压拟合函数
def read_voltage(x):
    p1 = 0.0086
    p2 = 1.2
    return p1 * x + p2


# 舵机输出函数（优化：减少重复计算）
def servo_output(case, ham1, ham2, ham3, ham4, shank1, shank2, shank3, shank4):
    if case == 0:
        SERVO.angle(2, ham1 - 60 - state.h1)  # 腿1大腿
        SERVO.angle(3, shank1 + 70 - state.s1)  # 腿1小腿
        SERVO.angle(13, 240 - ham2 + state.h2)  # 腿2大腿
        SERVO.angle(12, 110 - shank2 + state.s2)  # 腿2小腿
        SERVO.angle(10, 240 - ham3 - state.h3)  # 腿3大腿
        SERVO.angle(11, 110 - shank3 - state.s3)  # 腿3小腿
        SERVO.angle(5, ham4 - 60 + state.h4)  # 腿4大腿
        SERVO.angle(4, shank4 + 70 + state.s4)  # 腿4小腿
    elif case == 1:
        SERVO.angle(2, 120 + state.h1)  # 腿1大腿
        SERVO.angle(3, 150 + state.s1)  # 腿1小腿
        SERVO.angle(13, 60 + state.h2)  # 腿2大腿
        SERVO.angle(12, 20 + state.s2)  # 腿2小腿
        SERVO.angle(10, 150 + state.h3)  # 腿3大腿
        SERVO.angle(11, 110 + state.s3)  # 腿3小腿
        SERVO.angle(5, 30 + state.h4)  # 腿4大腿
        SERVO.angle(4, 70 + state.s4)  # 腿4小腿


# 报警函数（优化：减少重复代码）
def alarm(mode=1):
    if mode == 1:
        buzzer.freq(1000)
        buzzer.duty(512)
        time.sleep_ms(100)
        buzzer.duty(0)
    elif mode == 2:
        for _ in range(3):
            buzzer.freq(800)
            buzzer.duty(512)
            time.sleep_ms(100)
            buzzer.duty(0)
            time.sleep_ms(100)
    elif mode == 3:
        for _ in range(2):
            buzzer.freq(400)
            buzzer.duty(512)
            time.sleep_ms(300)
            buzzer.duty(0)
            time.sleep_ms(100)
    elif mode == 4:
        buzzer.freq(600)
        buzzer.duty(512)
        time.sleep_ms(500)
        buzzer.duty(0)


# 控制器函数（优化：简化计算）
def controller(now, goal, k):
    diff = goal - now
    return now + diff * k

# LED状态更新函数
def update_led_state():
    """根据电池电量、充电标志、配网标志更新 LED 颜色和模式"""
    battery = get_battery_level()
    # 低电量阈值 20%
    low_battery = battery < 20

    # 优先级：蓝牙配网 > 充电 > 低电量 > 正常（灭）
    if state.ble_config_mode:
        # 闪烁：周期 500ms
        t = time.ticks_ms()
        if t - state.last_led_update > 250:  # 每250ms翻转一次
            state.last_led_update = t
            if (t // 250) % 2 == 0:
                state.led.set_led(0, 255, 0, 0)   # 红灯亮
            else:
                state.led.set_led(0, 0, 0, 0)     # 灭
    elif state.charging:
        state.led.set_led(0, 0, 255, 0)   # 绿灯
    elif low_battery:
        state.led.set_led(0, 255, 0, 0)   # 红灯
    else:
        state.led.set_led(0, 0, 0, 0)     # 关灯


# ==================云台控制函数======================
def set_gimbal_speed(pan, tilt):
    """设置云台速度指令（-2..2），由 web_c 调用"""
    state.pan_speed = max(-3, min(3, pan))
    state.tilt_speed = max(-3, min(3, tilt))

def update_gimbal():
    """根据速度积分更新云台角度并输出到舵机，需在主循环中周期性调用"""
    now = time.ticks_ms()
    if state.last_gimbal_time == 0:
        state.last_gimbal_time = now
        return

    dt = time.ticks_diff(now, state.last_gimbal_time) / 1000.0
    state.last_gimbal_time = now
    if dt <= 0 or dt > 0.1:   # 防异常
        dt = 0.02

    # 速度映射
    pan_vel = (state.pan_speed / 3.0) * state.gimbal_max_speed
    tilt_vel = (state.tilt_speed / 3.0) * state.gimbal_max_speed

    # 更新角度并限位
    new_pan = state.pan_angle + pan_vel * dt
    if new_pan < state.pan_min:
        new_pan = state.pan_min
    elif new_pan > state.pan_max:
        new_pan = state.pan_max
    state.pan_angle = new_pan

    new_tilt = state.tilt_angle + tilt_vel * dt
    if new_tilt < state.tilt_min:
        new_tilt = state.tilt_min
    elif new_tilt > state.tilt_max:
        new_tilt = state.tilt_max
    state.tilt_angle = new_tilt

    # 输出到舵机
    SERVO.angle(state.pan_pin, int(round(state.pan_angle)))
    SERVO.angle(state.tilt_pin, int(round(state.tilt_angle)))

def mainloop():
    global state

    # 更新LED状态
    update_led_state()

    if gc.mem_free() < 10000:
        gc.collect()

    # 速度控制
    state.spd = controller(state.spd, state.spd_goal, 1)

    # 更新云台（每次循环都调用）
    update_gimbal()



    # 步态选择
    try:
        if state.gait_mode == 0:  # Trot步态
            state.act_tran_mov_kp = tran_mov_kp
            if state.t >= 1:
                state.t = 0
            else:
                state.t += speed
            # data = state.imu.update()
            # P1 = stab.stab(*data)
            P_ = GAIT.trot(state.t, state.spd * 10, h, state.l, state.r)
            # P_=(P2[0],P2[1],P2[2],P2[3],P1[4]+P2[4],P1[5]+P2[5],P1[6]+P2[6],P1[7]+P2[7])

        elif state.gait_mode == 1:  # Walk步态
            state.act_tran_mov_kp = tran_mov_kp / 2
            P_ = GAIT.walk(state.t, state.spd * 10, h, state.l, state.r)

            if state.t >= 2.5:
                state.t = 0
            else:
                state.t += speed * 0.3

        elif state.gait_mode == 2:  # 特技动作
            if state.action == 1:  # 跳跃
                B_ = GAIT.jump(state.t)
                if state.t >= 1:
                    state.t = 0
                    P_ = (0, 0, 0, 0, 0, 0, 0, 0)
                    state.action = 0
                else:
                    state.t += speed * 0.2

            elif state.action == 2:  # 挥手
                B_ = GAIT.hands(state.t, 5)
                if state.t >= 1:
                    state.t = 0
                    P_ = (0, 0, 0, 0, 0, 0, 0, 0)
                    state.action = 0
                else:
                    state.t += speed * 0.1

            elif state.action == 3:  # 趴下
                B_ = GAIT.getdown(state.t)
                if state.t >= 2:
                    state.t = 0
                    print(get_battery_level())
                else:
                    state.t += speed * 0.5

            elif state.action == 4:
                if state.imureset == False:
                    servo_output(0, 128.43320634085083, 128.43320634085083, 128.43320634085083, 128.43320634085083,
                                 60.696486601999105, 60.696486601999105, 60.696486601999105, 60.696486601999105)
                    # 校准传感器（传感器必须水平静止）
                    state.imu.calibrate(samples=300)  # 可调整采样次数
                    state.imu.reset_angles()

                    state.imureset = True
                elif state.imureset == True:
                    data = state.imu.update()

                    P_ = stab.stab(*data)

            ##加上测试滚转角俯仰角偏航角

            else:
                P_ = (0, 0, 0, 0, 0, 0, 0, 0)

        # 若 IMU 已校准，获取姿态补偿量并叠加（ICM20948）
        if state.imureset:
            try:
                # 获取当前姿态 (roll, pitch, yaw, ax, ay, az)
                imu_data = state.imu.update()
                # 计算补偿量 comp = (dx1,dx2,dx3,dx4, dz1,dz2,dz3,dz4)
                comp = stab.stab(*imu_data)
                # 只叠加 Z 方向补偿（保持原注释逻辑）
                P_ = (P_[0] + comp[0], P_[1] + comp[1],
                      P_[2] + comp[2], P_[3] + comp[3],
                      P_[4] + comp[4], P_[5] + comp[5],
                      P_[6] + comp[6], P_[7] + comp[7])
            except Exception as e:
                print("IMU补偿失败:", e)
                # 失败时不叠加，保持原轨迹

        # 位置控制
        state.X_S = controller(state.X_S, state.X_goal, state.act_tran_mov_kp)

        # 逆运动学计算和舵机控制################?????????
        if state.action == 0 or state.action == 4:
            A_ = IK.IK(P_[0], P_[1], P_[2], P_[3],
                          P_[4] - state.H_goal, P_[5] - state.H_goal,
                          P_[6] - state.H_goal, P_[7] - state.H_goal)
            servo_output(state.init_case, A_[0], A_[1], A_[2], A_[3],
                         A_[4], A_[5], A_[6], A_[7])
        else:
            servo_output(state.init_case, B_[0], B_[1], B_[2], B_[3],
                         B_[4], B_[5], B_[6], B_[7])

        state.IK_ERROR = 0

    except Exception as e:
        state.IK_ERROR = 1
        print("运动控制错误:", e)
        # 避免导入sys以节省内存
        import sys
        sys.print_exception(e)


# 简化的步态曲线生成函数（减少计算量）
def swing_curve_generate(t, Tf, xt, zh, x0=0, z0=0, xv0=0):
    # 简化版本，减少计算复杂度
    if t < Tf / 4:
        xf = (-4 * xv0 / Tf) * t * t + xv0 * t + x0
    elif t < (3 * Tf) / 4:
        # 简化多项式计算
        t2 = t * t
        t3 = t2 * t
        xf = ((-4 * Tf * xv0 - 16 * xt + 16 * x0) * t3) / (Tf * Tf * Tf) + \
             ((7 * Tf * xv0 + 24 * xt - 24 * x0) * t2) / (Tf * Tf) + \
             ((-15 * Tf * xv0 - 36 * xt + 36 * x0) * t) / (4 * Tf) + \
             (9 * Tf * xv0 + 16 * xt) / 16
    else:
        xf = xt

    # Z轴简化计算
    if t < Tf / 2:
        zf = (16 * z0 - 16 * zh) * t * t * t / (Tf * Tf * Tf) + \
             (12 * zh - 12 * z0) * t * t / (Tf * Tf) + z0
    else:
        zf = (4 * z0 - 4 * zh) * t * t / (Tf * Tf) - \
             (4 * z0 - 4 * zh) * t / Tf + z0

    if zf <= 0:
        zf = 0

    return xf, zf, xf, t


def support_curve_generate(t, Tf, x_past, t_past, zf):
    average = x_past / (1 - Tf)
    xf = x_past - average * (t - t_past)
    return xf, zf
