# EPD_display.py
# 墨水屏显示函数(EPD模块的顶层文件)
# 功能：显示机器狗状态：WiFi、蓝牙、时间、LOGO、电池电量

from EPD.EPD_GUI import EPD, Paint, WHITE, BLACK
import time
import network##############################
import gc
from padog import get_battery_level
from EPD.EPD_font import gImage_logo



# ----------------------------- 状态获取辅助函数 -----------------------------
def get_wifi_status():##################################
    """返回 (是否已连接, IP地址或None)"""
    wlan = network.WLAN(network.STA_IF)
    if wlan.isconnected():
        return True, wlan.ifconfig()[0]
    return False, None


def get_ble_status():
    """
    尝试从 BLEconnect 模块获取 BLE 配置状态。
    如果 BLE 已完成 Wi-Fi 配置并退出，返回 True；否则返回 False。
    """
    try:
        import BLEconnet
        # BLEconnect 中的 config_complete 标志位在配置成功后变为 True
        if hasattr(BLEconnet, 'config_complete'):
            return BLEconnet.config_complete
        # 若无该属性，检查是否有活动连接
        if hasattr(BLEconnet, 'current_conn_handle') and BLEconnet.current_conn_handle is not None:
            return True
    except Exception:
        pass
    return False


def get_current_time_str():#####################################
    """
    获取当前时间字符串（格式：HH:MM:SS 和 YYYY-MM-DD）
    若 RTC 时间未同步（年份<2020），返回 (None, None)
    """
    now = time.localtime()
    if now[0] < 2020:  # 未同步网络时间
        return None, None
    time_str = f"{now[3]:02d}:{now[4]:02d}:{now[5]:02d}"
    date_str = f"{now[0]}-{now[1]:02d}-{now[2]:02d}"
    return time_str, date_str


# ----------------------------- 主显示函数 -----------------------------
def epd_display(loop=False, refresh_interval=10):
    """
    在墨水屏上显示机器狗状态信息。

    参数:
        loop:           是否循环刷新（True=每隔 refresh_interval 秒刷新一次）
        refresh_interval: 循环刷新间隔（目前是10秒），仅在 loop=True 时有效
    """
    epd = EPD()
    paint = Paint(epd)

    # 初始化屏幕（必须最先调用）
    epd.init()

    def update_once():
        """执行一次完整绘制和刷新"""

        """执行一次完整绘制和刷新"""
        # 直接调用硬件清屏函数，不经过缓冲区
        # epd.display_clear()   # 应显示全白
        # 1. 初始化红色缓冲区为白色（无红色）
        paint.select_buffer('r')
        paint.clear(WHITE)  # 全 0xFF

        # 2. 绘制黑白层
        paint.select_buffer('bw')
        paint.clear(WHITE)

        paint.select_buffer('bw')
        paint.clear(WHITE)

        paint.draw_picture(0, 0, 152, 152, gImage_logo, BLACK, WHITE)

        # paint.draw_chinese(100, 40, "川哈工", 16, BLACK)


        # for x in range(152):
        #     paint._set_pixel(x, 0, BLACK)      # 上边缘全部画黑
        #     paint._set_pixel(x, 151, BLACK)    # 下边缘
        # for y in range(152):
        #     paint._set_pixel(0, y, BLACK)      # 左边缘
        #     paint._set_pixel(151, y, BLACK)    # 右边缘
        #
        #
        # paint.draw_rect(120, 105, 140, 125, BLACK, fill=True) # 实心矩形
        # paint.draw_circle(90, 115, 10, BLACK, fill=False)
        # paint.draw_string(10, 10, "Mdog", 16, BLACK)
        # paint.draw_chinese(20, 40, "郑州中景园电子", 16, BLACK)

        # ---------- 获取最新状态 ----------
        battery = get_battery_level()
        wifi_ok, wifi_ip = get_wifi_status()
        ble_ready = get_ble_status()
        time_str, date_str = get_current_time_str()

        # 1. 初始化红色缓冲区为白色（无红色）（此处很重要，先把红色通道清零，否则全屏幕只会出现红色，覆盖掉黑白字）
        paint.select_buffer('r')
        paint.clear(WHITE)  # 全 0xFF

        # 2. 绘制黑白层
        paint.select_buffer('bw')
        paint.clear(WHITE)

        # ---------- 黑白层（背景、文字、图标轮廓） ----------
        paint.select_buffer('bw')
        paint.clear(WHITE)

        # 1. LOGO（左上角）
        paint.draw_string(5, 5, "M-DOG", 16, BLACK)

        # 2. 电池电量（右上角）
        battery_text = f"Bat:{battery}%"
        # 简单计算文字宽度（每个字符约6像素，12点阵）
        text_width = len(battery_text) * 6
        paint.draw_string(152 - text_width - 5, 5, battery_text, 12, BLACK)

        # 3. WiFi 状态
        if wifi_ok:
            wifi_text = f"WiFi:{wifi_ip}"
        else:
            wifi_text = "WiFi:Disconnected"
        paint.draw_string(5, 30, wifi_text, 12, BLACK)

        # 4. 蓝牙状态
        ble_text = "BLE:Configured" if ble_ready else "BLE:Waiting"
        paint.draw_string(5, 50, ble_text, 12, BLACK)

        # 5. 底部版权信息（黑白层）
        paint.draw_string(5, 136, "Zhengzhou Jingyuan", 12, BLACK)

        # 6. 外边框
        paint.draw_rect(0, 0, 151, 151, BLACK, fill=False)

        # ---------- 红色层（高亮元素：时间、日期） ----------
        paint.select_buffer('r')
        paint.clear(WHITE)

        if time_str and date_str:
            # 显示时间（大号字体，若无24点阵则使用16）
            paint.draw_string(25, 70, time_str, 24, BLACK)
            paint.draw_string(25, 95, date_str, 16, BLACK)
        else:
            paint.draw_string(25, 70, "Time: N/A", 16, BLACK)

        # 底部装饰线（红色）
        paint.draw_rect(0, 120, 151, 121, BLACK, fill=True)

        # ---------- 更新物理屏幕 ----------
        epd.display()
        epd.update()

        # 首次更新
        update_once()

        if loop:
         # 循环刷新（注意：频繁刷新会缩短墨水屏寿命，建议间隔 >= 10 秒）
        while True:
            time.sleep(refresh_interval)
            update_once()
        else:
         # 单次显示后进入深度睡眠（降低功耗）
        epd.deep_sleep()


# ----------------------------- 测试入口 -----------------------------
if __name__ == "__main__":
# 单次显示，不循环
epd_display(loop=False)

# if __name__ == "__main__":
#     main()

# # ---- 红色层 ----
# paint.select_buffer('r')
# paint.clear(WHITE)
# paint.draw_string(8, 0, "1.54 inch E-Paper", 16, BLACK)
# paint.draw_string(4, 20, "Resolution:152x152", 16, BLACK)
# paint.draw_string(16, 40, "Test-2026/4/28", 16, BLACK)
# paint.draw_circle(60, 115, 10, BLACK, fill=True)      # 实心圆
# paint.draw_rect(12, 105, 32, 125, BLACK, fill=False)  # 空心矩形
#
# # ---- 黑白层 ----
# paint.select_buffer('bw')
# paint.clear(WHITE)
# paint.draw_watch(12, 60, num, 4, 2, 48, BLACK)        # 秒表显示
# paint.draw_rect(120, 105, 140, 125, BLACK, fill=True) # 实心矩形
# paint.draw_circle(90, 115, 10, BLACK, fill=False)     # 空心圆
# paint.draw_chinese(20, 136, "郑州中景园电子", 16, BLACK)
# paint.draw_rect(0, 0, 151, 151, BLACK, fill=False)    # 外框
