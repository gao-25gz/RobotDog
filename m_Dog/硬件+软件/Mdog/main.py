'''
main主程序
ARHSAlgorithms 陀螺仪ICM20948滤波算法
BLEconnect 蓝牙配置，应更名为BLEconnect
EPD_display 墨水屏的显示模块
GAIT 步态和动作
ICM20948 陀螺仪的数据读写
ICM20948BasicARHS 陀螺仪输出数据
IK 逆解
load_config 加载数据
padog 运动控制，建议改名字
SERVO 舵机控制
stab 陀螺仪稳定
web_c网络控制，建议改名
'''





from machine import Timer, freq, Pin #machine模块，MicroPython 的标准库
from SERVO import release
import time # 导入时间模块
import gc # 垃圾回收模块
import json
from EPD_display import epd_display # 墨水屏显示函数



# 初始化硬件
release()
freq(240000000)

# 全局状态
IK_ERROR = 0
SYSTEM_STATE = "starting"

#####################################################################
# ---------- 按键长按配置 ----------
KEY_PIN = 0
LONG_PRESS_MS = 3000
key = Pin(KEY_PIN, Pin.IN, Pin.PULL_UP)
key_press_start = 0
key_long_pressed = False

def key_scan():
    global key_press_start, key_long_pressed
    current_state = key.value()
    if current_state == 0:   # 按下
        if key_press_start == 0:
            key_press_start = time.ticks_ms()
    else:                     # 释放
        if key_press_start != 0:
            press_duration = time.ticks_diff(time.ticks_ms(), key_press_start)
            if press_duration >= LONG_PRESS_MS and not key_long_pressed:
                key_long_pressed = True
                print("检测到长按，准备重新进入蓝牙配网模式")
            key_press_start = 0
############################################################################
 
def memory_check():
    """内存检查"""
    free = gc.mem_free()
    if free < 12000: # 如果空闲内存小于 12000 字节，则触发垃圾回收
        gc.collect()
        new_free = gc.mem_free()


def setup_motion_control():
    """设置运动控制"""
    import padog
    
    def motion_timer_callback(t):
        try:
            padog.mainloop()
        except Exception as e:
            print("运动控制错误: " + str(e))
    
    # 运动控制定时器 (20ms周期)  每隔 20ms 执行一次 padog.mainloop()
    motion_timer = Timer(1)
    motion_timer.init(period=20, mode=Timer.PERIODIC, callback=motion_timer_callback)
    return motion_timer

def start_ble_config():
    """启动BLE配置"""
    try:
        from BLEconnet import ble_main_loop
        return ble_main_loop()
    except Exception as e:
        print("BLE配置失败: " + str(e))
        return False

def check_wifi_config():
    """检查Wi-Fi配置并尝试连接"""
    try:
        # 读取配置文件
        with open("config.json", 'r') as f:
            config = json.load(f)
        
        ssid = config.get('ssid', '')
        password = config.get('password', '')
        
        # 检查配置是否有效
        if ssid and password and ssid != "0" and password != "0":
            print("发现已保存的Wi-Fi配置: " + ssid)
            
            # 尝试连接Wi-Fi
            try:
                from BLEconnet import connect_wifi, start_web_c
                success, message = connect_wifi(ssid, password)
                
                if success:
                    print("Wi-Fi连接成功: " + message)
                    # 启动web_c
                    start_web_c()
                    return True
                else:
                    print("Wi-Fi连接失败: " + str(message))
                    return False
            except Exception as e:
                print("连接Wi-Fi错误: " + str(e))
                return False
        else:
            print("未找到有效的Wi-Fi配置")
            return False
            
    except Exception as e:
        print("读取配置文件失败: " + str(e))
        return False

def main():
    global SYSTEM_STATE, IK_ERROR
    
    print("=== 四足机器人系统启动 ===")
    memory_check()

    # 调用墨水屏显示函数
    epd_display()
    
    # 启动运动控制
    motion_timer = setup_motion_control()
    SYSTEM_STATE = "motion_ready"
    print("运动控制已启动")
    
    # 检查Wi-Fi配置并尝试连接
    if check_wifi_config():
        # 如果Wi-Fi连接成功，直接进入Web服务模式
        SYSTEM_STATE = "web_running"
        print("Wi-Fi连接成功，进入Web服务模式")
        
        # 主监控循环
        counter = 0
        while True:
            time.sleep(1)
            counter += 1
            
            # 每30秒检查一次系统状态
            if counter % 30 == 0:
                memory_check()
                print("系统运行中... 状态: " + SYSTEM_STATE + ", 内存: " + str(gc.mem_free()))
    else:
        # 如果Wi-Fi连接失败或没有配置，进入BLE配置模式
        print("进入BLE配置模式...")
        if start_ble_config():
            # 阶段2: Web服务模式
            SYSTEM_STATE = "web_running"
            print("BLE配置成功，进入Web服务模式")
            
            # 主监控循环
            counter = 0
            while True:
                time.sleep(1)
                counter += 1
                
                # 每30秒检查一次系统状态
                if counter % 30 == 0:
                    memory_check()
                    print("系统运行中... 状态: " + SYSTEM_STATE + ", 内存: " + str(gc.mem_free()))
        else:
            print("系统启动失败")
            motion_timer.deinit()
            release()

if __name__ == "__main__":
    main()
