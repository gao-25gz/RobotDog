"""
EPD_GUI.py
驱动 for 1.54英寸 红黑白三色墨水屏 (152x152)
基于中景园电子STM32例程移植
"""

from machine import Pin, SPI
import time
import math
# 导入字体数据
from EPD.EPD_font import asc2_0806, asc2_1206, asc2_1608, asc2_2412, font_12x12, font_16x16, font_24x24, gImage_logo


# ====================== 硬件配置 ======================
# 请根据实际接线修改引脚号
EPD_SCL_PIN = 8   # SCL (时钟)
EPD_SDA_PIN = 7   # SDA (数据)
EPD_RES_PIN = 23   # RESET
EPD_DC_PIN  = 21    # 数据/命令选择
EPD_CS_PIN  = 20    # 片选 (低电平有效)
EPD_BUSY_PIN = 6   # 忙状态检测

# 屏幕尺寸
EPD_WIDTH  = 152
EPD_HEIGHT = 152
# 缓冲区大小：每像素1比特，152*152/8 = 2888字节
EPD_BUFFER_SIZE = EPD_WIDTH * EPD_HEIGHT // 8

# 颜色定义
WHITE = 0xFF   # 白色 (全1)
BLACK = 0x00   # 黑色 (全0)
RED   = 0x00   # 注意：红色通道在imageR中为0表示显示红色，实际由硬件决定，此处仅做兼容

class EPD:
    def __init__(self, spi=None, cs=None, dc=None, res=None, busy=None):
        """初始化硬件SPI (或软件SPI) 及控制引脚"""
        # 如果未提供spi对象，则创建硬件SPI
        if spi is None:
            self.spi = SPI(1, baudrate=4000000, polarity=0, phase=0,
                           sck=Pin(EPD_SCL_PIN), mosi=Pin(EPD_SDA_PIN))
        else:
            self.spi = spi

        self.cs = cs if cs else Pin(EPD_CS_PIN, Pin.OUT, value=1)
        self.dc = dc if dc else Pin(EPD_DC_PIN, Pin.OUT, value=0)
        self.res = res if res else Pin(EPD_RES_PIN, Pin.OUT, value=1)
        self.busy = busy if busy else Pin(EPD_BUSY_PIN, Pin.IN)

        # 图像缓冲区 (两个: 黑白 和 红)
        self.image_bw = bytearray(EPD_BUFFER_SIZE)
        self.image_r  = bytearray(EPD_BUFFER_SIZE)

    # ---------- 底层通信 ----------
    def _write_cmd(self, cmd):
        """发送命令"""
        self.cs.value(0)
        self.dc.value(0)  # 命令模式
        self.spi.write(bytearray([cmd]))
        self.cs.value(1)

    def _write_data(self, data):
        """发送单字节数据"""
        self.cs.value(0)
        self.dc.value(1)  # 数据模式
        self.spi.write(bytearray([data]))
        self.cs.value(1)

    def _write_data_buf(self, buf):
        """发送多字节数据缓冲区"""
        self.cs.value(0)
        self.dc.value(1)
        self.spi.write(buf)
        self.cs.value(1)

    def _wait_busy(self):
        """等待忙状态结束 (BUSY引脚低电平表示空闲)"""
        while self.busy.value() == 1:
            time.sleep_ms(5)

    def _reset(self):
        """硬件复位"""
        self.res.value(0)
        time.sleep_ms(10)
        self.res.value(1)
        time.sleep_ms(10)
        self._wait_busy()

    # ---------- 公开API ----------
    def init(self):
        """屏幕初始化"""
        self._reset()
        self._wait_busy()
        self._write_cmd(0x12)  # SWRESET 软复位
        self._wait_busy()

    def update(self):
        """刷新屏幕显示内容"""
        self._write_cmd(0x20)  # 激活显示
        self._wait_busy()

    def deep_sleep(self):
        """进入深度睡眠，降低功耗"""
        self._write_cmd(0x10)  # DEEP_SLEEP
        self._write_data(0x01)
        time.sleep_ms(200)

    def display(self, bw_buf=None, r_buf=None):
        """
        将缓冲区数据发送到屏幕
        bw_buf: 黑白图像缓冲区 (bytearray, 长度2888)
        r_buf:  红色图像缓冲区 (bytearray, 长度2888)
        若为None则使用内部存储的图像
        """
        if bw_buf is None:
            bw_buf = self.image_bw
        if r_buf is None:
            r_buf = self.image_r

        # 发送黑白图像 (0x24)
        self._write_cmd(0x24)
        self._write_data_buf(bw_buf)
        self._wait_busy()

        # 发送红色图像 (0x26)，注意需要取反
        self._write_cmd(0x26)
        # 对红色缓冲区逐字节取反后发送
        inverted = bytearray([~b & 0xFF for b in r_buf])
        self._write_data_buf(inverted)

    def clear_screen(self):
        """清屏 (全部显示白色)"""
        # 填充白色 (0xFF)
        white_buf = bytearray([0xFF] * EPD_BUFFER_SIZE)
        self.display(white_buf, white_buf)
        self.update()

    def display_clear(self):
        """清屏并刷新（硬件级，不经过缓冲区）"""
        self._write_cmd(0x24)
        for _ in range(EPD_BUFFER_SIZE):
            self._write_data(0xFF)
        self._wait_busy()
        self._write_cmd(0x26)
        for _ in range(EPD_BUFFER_SIZE):
            self._write_data(0x00)
        self.update()

    # ---------- 缓冲区操作 ----------
    def set_buffer_bw(self, buf):
        """设置黑白缓冲区 (直接替换)"""
        if len(buf) == EPD_BUFFER_SIZE:
            self.image_bw = buf

    def set_buffer_r(self, buf):
        """设置红色缓冲区"""
        if len(buf) == EPD_BUFFER_SIZE:
            self.image_r = buf

    def get_buffer_bw(self):
        return self.image_bw

    def get_buffer_r(self):
        return self.image_r


# ====================== 绘图类 (Paint) ======================
class Paint:
    def __init__(self, epd, color=WHITE):
        """
        epd: EPD对象
        color: 默认绘图颜色 (通常为BLACK)
        """
        self.epd = epd
        self.width = EPD_WIDTH
        self.height = EPD_HEIGHT
        self.color = color
        # 当前激活的缓冲区: 'bw' 或 'r'
        self.active_buffer = 'bw'
        self.fonts = {
            8: {'data': asc2_0806, 'width': 6, 'height': 8},
            12: {'data': asc2_1206, 'width': 6, 'height': 12},
            16: {'data': asc2_1608, 'width': 8, 'height': 16},
            24: {'data': asc2_2412, 'width': 12, 'height': 24},
        }

    def select_buffer(self, buffer_name):
        """选择绘制的目标缓冲区: 'bw' 或 'r'"""
        if buffer_name in ('bw', 'r'):
            self.active_buffer = buffer_name
        else:
            raise ValueError("buffer_name must be 'bw' or 'r'")

    def _get_buffer(self):
        """返回当前激活的缓冲区引用"""
        if self.active_buffer == 'bw':
            return self.epd.image_bw
        else:
            return self.epd.image_r

    def _set_pixel(self, x, y, color):
        """在激活缓冲区中设置单个像素 (x, y 坐标, 范围0~151)"""
        if x < 0 or x >= self.width or y < 0 or y >= self.height:
            return
        # 关键，防止镜像：
        x = self.width - 1 - x
        buf = self._get_buffer()
        # 计算字节索引和位偏移
        idx = (x // 8) + y * (self.width // 8)   # 每行宽度字节数 = 19
        bit = 7 - (x % 8)   # 高位在前 (与STM32例程一致)
        if color == BLACK:   # 黑色: 对应位写0
            buf[idx] &= ~(1 << bit)
        else:                # 白色: 对应位写1
            buf[idx] |= (1 << bit)



    def clear(self, color=WHITE):
        """清空当前激活缓冲区为指定颜色"""
        buf = self._get_buffer()
        fill_byte = 0xFF if color == WHITE else 0x00
        for i in range(len(buf)):
            buf[i] = fill_byte

    def draw_line(self, x0, y0, x1, y1, color=BLACK):
        """Bresenham画线算法"""
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            self._set_pixel(x0, y0, color)
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

    def draw_rect(self, x0, y0, x1, y1, color=BLACK, fill=False):
        """画矩形 (x0,y0 左上角, x1,y1 右下角)"""
        if fill:
            for y in range(y0, y1+1):
                self.draw_line(x0, y, x1, y, color)
        else:
            self.draw_line(x0, y0, x1, y0, color)
            self.draw_line(x0, y0, x0, y1, color)
            self.draw_line(x1, y0, x1, y1, color)
            self.draw_line(x0, y1, x1, y1, color)

    def draw_circle(self, cx, cy, radius, color=BLACK, fill=False):
        """画圆 (中点Bresenham算法)"""
        x = 0
        y = radius
        d = 3 - 2 * radius
        if fill:
            # 实心圆：绘制水平线
            while x <= y:
                for i in range(cx - y, cx + y + 1):
                    self._set_pixel(i, cy - x, color)
                    self._set_pixel(i, cy + x, color)
                for i in range(cx - x, cx + x + 1):
                    self._set_pixel(i, cy - y, color)
                    self._set_pixel(i, cy + y, color)
                if d < 0:
                    d += 4 * x + 6
                else:
                    d += 4 * (x - y) + 10
                    y -= 1
                x += 1
        else:
            # 空心圆
            while x <= y:
                self._set_pixel(cx + x, cy + y, color)
                self._set_pixel(cx - x, cy + y, color)
                self._set_pixel(cx + x, cy - y, color)
                self._set_pixel(cx - x, cy - y, color)
                self._set_pixel(cx + y, cy + x, color)
                self._set_pixel(cx - y, cy + x, color)
                self._set_pixel(cx + y, cy - x, color)
                self._set_pixel(cx - y, cy - x, color)
                if d < 0:
                    d += 4 * x + 6
                else:
                    d += 4 * (x - y) + 10
                    y -= 1
                x += 1

    def draw_char(self, x, y, ch, font_size=16, color=BLACK):
        """显示ASCII字符，纵向取模，分块绘制（与C例程完全一致）"""
        if font_size not in self.fonts:
            return
        font = self.fonts[font_size]
        if ch < 32 or ch > 126:
            return
        idx = ch - 32
        font_data = font['data'][idx]  # 字节列表
        char_width = font['width']  # 像素宽度 (8,6,12等)
        char_height = font['height']  # 像素高度 (16,12,24等)

        # 计算组数：每组最多8行，列数 = 宽度
        groups = (char_height + 7) // 8
        byte_index = 0
        for g in range(groups):
            rows_this_group = min(8, char_height - g * 8)
            for col in range(char_width):
                if byte_index >= len(font_data):
                    break
                byte = font_data[byte_index]
                # 纵向绘制该列的 rows_this_group 个像素
                for row in range(rows_this_group):
                    # 低位对应上方像素（与C代码 temp & 0x01 一致）
                    if (byte >> row) & 0x01:
                        self._set_pixel(x + col, y + g * 8 + row, color)
                    else:
                        self._set_pixel(x + col, y + g * 8 + row, WHITE)
                byte_index += 1

    def draw_string(self, x, y, text, font_size=16, color=BLACK):
        """显示字符串，字符间距为字体宽度"""
        if font_size not in self.fonts:
            return
        char_width = self.fonts[font_size]['width']
        for i, ch in enumerate(text):
            self.draw_char(x + i * char_width, y, ord(ch), font_size, color)

    def draw_number(self, x, y, num, length, font_size=16, color=BLACK, is_float=False, precision=0):
        """
        显示整数或浮点数 (补零对齐)
        num: 数值
        length: 总显示位数 (不含小数点)
        font_size: 字号
        precision: 小数位数，若为0则显示整数
        """
        if is_float:
            # 格式化浮点数
            fmt = "{:0{}.{}f}".format(num, length+precision+1, precision)
            # 去除开头的零填充效果，重新处理
            # 简单处理：直接显示
            self.draw_string(x, y, fmt, font_size, color)
        else:
            # 整数
            fmt = "{:0{}d}".format(num, length)
            self.draw_string(x, y, fmt, font_size, color)

        # 在 Paint 类中增加以下方法
    def draw_chinese(self, x, y, text, font_size=16, color=BLACK):
        if font_size == 12:
            font_data = font_12x12
            char_width = 12
            char_height = 12
            bytes_per_row = 2
        elif font_size == 16:
            font_data = font_16x16
            char_width = 16
            char_height = 16
            bytes_per_row = 2
        elif font_size == 24:
            font_data = font_24x24
            char_width = 24
            char_height = 24
            bytes_per_row = 3
        else:
            return

        for ch in text:
            if ch not in font_data:
                x += char_width
                continue
            data = font_data[ch]
            for row in range(char_height):
                for byte_idx in range(bytes_per_row):
                    byte = data[row * bytes_per_row + byte_idx]
                    for bit in range(8):  # bit=0 为 LSB
                        if (byte >> bit) & 0x01:  # LSB 对应左侧像素
                            self._set_pixel(x + byte_idx * 8 + bit, y + row, color)
                        else:
                            self._set_pixel(x + byte_idx * 8 + bit, y + row, WHITE)
            x += char_width


    def draw_picture(self, x, y, width, height, img_data, fg_color=BLACK, bg_color=WHITE):
        """

        :param img_data: 字节数组，存储顺序：先第一列从上到下所有字节，再第二列……
                        每个字节内高位(bit7)对应上方像素，低位(bit0)对应下方像素
        :param width, height: 图片宽高（像素），此处 height 必须是8的倍数（152是8的倍数）
        """
        start_time = time.time()  # 记录开始时间

        start_x = x
        start_y = y
        byte_idx = 0
        total_bytes = len(img_data)  # 应为 width * (height // 8)

        font_data = img_data

        set_pixel = self._set_pixel  # 本地引用
        fg = fg_color
        bg = bg_color

        char_width = width
        char_height = height
        bytes_per_row = int(height / 8)
        shift = 6  # 向右平移6字节(60%)

        # 处理一个字节中的8个位（高位在前）
        data = font_data
        for row in range(char_height):
            y_base = y + row
            for byte_idx in range(bytes_per_row):
                src_idx = int((byte_idx + shift) % bytes_per_row)

                byte = data[row * bytes_per_row + src_idx]
                x_base = x + byte_idx * 8

                # 手动展开8个bit，避免循环和移位计算
                # bit7 (最高位) -> 左侧像素
                if byte & 0x80:
                    set_pixel(x_base + 0, y_base, fg)
                else:
                    set_pixel(x_base + 0, y_base, bg)
                if byte & 0x40:
                    set_pixel(x_base + 1, y_base, fg)
                else:
                    set_pixel(x_base + 1, y_base, bg)
                if byte & 0x20:
                    set_pixel(x_base + 2, y_base, fg)
                else:
                    set_pixel(x_base + 2, y_base, bg)
                if byte & 0x10:
                    set_pixel(x_base + 3, y_base, fg)
                else:
                    set_pixel(x_base + 3, y_base, bg)
                if byte & 0x08:
                    set_pixel(x_base + 4, y_base, fg)
                else:
                    set_pixel(x_base + 4, y_base, bg)
                if byte & 0x04:
                    set_pixel(x_base + 5, y_base, fg)
                else:
                    set_pixel(x_base + 5, y_base, bg)
                if byte & 0x02:
                    set_pixel(x_base + 6, y_base, fg)
                else:
                    set_pixel(x_base + 6, y_base, bg)
                if byte & 0x01:
                    set_pixel(x_base + 7, y_base, fg)
                else:
                    set_pixel(x_base + 7, y_base, bg)

        end_time = time.time()  # 记录结束时间
        elapsed_ms = (end_time - start_time) * 1000
        print(f"draw_picture 执行耗时: {elapsed_ms:.2f} 毫秒")





