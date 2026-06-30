# BLEconnect.py
"""
BLE配置模块，用于接收手机端发送的Wi-Fi SSID和密码，连接网络后保存配置至config.json，并启动web_c线程进入Web控制模式。

"""


import bluetooth
import ubinascii
import time
import network
import gc
import sys
import json

# ==================== 内存优化 ====================
gc.collect()
print("BLE启动，内存:", gc.mem_free())

# ==================== UUID 定义 ====================
SERVICE_UUID_STR = "88000001-8800-8800-2026-88008800fafa"
CHAR_UUID_STR = "88000002-8800-8800-2026-88008800fafa"
NOTIFY_UUID_STR = "88000003-8800-8800-2026-88008800fafa"

_SERVICE_UUID = bluetooth.UUID(SERVICE_UUID_STR)
_CHAR_UUID = bluetooth.UUID(CHAR_UUID_STR)
_NOTIFY_UUID = bluetooth.UUID(NOTIFY_UUID_STR)

# ==================== 全局状态变量 ====================
ble = None
notif_enabled = False
current_conn_handle = None
rx_buffer = ""
config_complete = False
wifi_connected = False
start_time = time.ticks_ms()
timeout = 300000  # 5分钟超时
char_handle = None
notify_handle = None

# ==================== 工具函数 ====================
def memory_optimize():
    """内存优化"""
    gc.collect()
    free_mem = gc.mem_free()
    if free_mem < 10000:
        gc.collect()


def should_exit():
    """检查是否应该退出BLE进程"""
    if config_complete and wifi_connected:
        return True
    if time.ticks_diff(time.ticks_ms(), start_time) > timeout:
        print("BLE配置超时")
        return True
    return False

# ==================== BLE初始化 ====================
def init_ble():
    """初始化BLE"""
    global ble, char_handle, notify_handle
    memory_optimize()
    
    print('初始化BLE...')
    ble = bluetooth.BLE()
    ble.active(True)
    
    # 服务注册
    _CHAR = (_CHAR_UUID, bluetooth.FLAG_READ | bluetooth.FLAG_WRITE)
    _NOTIFY = (_NOTIFY_UUID, bluetooth.FLAG_READ | bluetooth.FLAG_NOTIFY)
    _SERVICE = (_SERVICE_UUID, (_CHAR, _NOTIFY))
    services = (_SERVICE,)
    ((char_handle, notify_handle),) = ble.gatts_register_services(services)
    
    print("BLE服务注册完成")
    return ble

def setup_advertising():
    """设置广播数据"""
    DEVICE_NAME = "M_dog"
    name_bytes = DEVICE_NAME.encode()
    
    # UUID处理
    uuid_clean = SERVICE_UUID_STR.replace('-', '').lower()
    uuid_bytes = ubinascii.unhexlify(uuid_clean)
    
    # 手动反转字节序
    uuid_le = bytearray()
    for i in range(len(uuid_bytes)-1, -1, -1):
        uuid_le.append(uuid_bytes[i])
    uuid_le = bytes(uuid_le)
    
    # 构建广播数据
    adv_data = bytearray()
    adv_data.extend(b'\x02\x01\x06')  # Flags
    adv_data.append(len(name_bytes) + 1)
    adv_data.append(0x09)
    adv_data.extend(name_bytes)
    adv_data.append(17)
    adv_data.append(0x07)
    adv_data.extend(uuid_le)
    
    return bytes(adv_data)

# ==================== 响应发送 ====================
def send_response(data):
    """发送响应"""
    global notif_enabled, current_conn_handle
        
    try:
        payload = json.dumps(data).encode('utf-8')
        
        # 分包发送
        offset = 0
        total_len = len(payload)
        
        while offset < total_len:
            chunk = payload[offset:offset + 20]
            ble.gatts_write(notify_handle, chunk)
            ble.gatts_notify(current_conn_handle, notify_handle)
            offset += len(chunk)
            time.sleep_ms(20)
            
    except Exception as e:
        print("发送响应失败:", e)

# ==================== Wi-Fi连接 ====================
def connect_wifi(ssid, password):
    """连接Wi-Fi"""
    global wifi_connected
    
    try:
        wlan = network.WLAN(network.STA_IF)
        
        wlan.active(False)
        wlan.active(True)
        wlan.connect(ssid, password)
        
        print("连接Wi-Fi:", ssid)
        
        # 等待连接
        for i in range(30):
            if wlan.isconnected():
                ip_address = wlan.ifconfig()[0]
                print("Wi-Fi连接成功，IP:", ip_address)
                wifi_connected = True
                return True, ip_address
            time.sleep(0.5)
            
        return False, "连接超时"
        
    except Exception as e:
        return False, "wifi"+str(e)

def save_wifi_config(ssid, password):
    """保存Wi-Fi配置"""
    try:
        # 读取现有配置
        config = {}
        try:
            with open("config.json", 'r') as f:
                config = json.load(f)
        except:
            pass
            
        # 更新配置
        config['ssid'] = ssid
        config['password'] = password
        
        # 保存配置
        with open("config.json", 'w') as f:
            json.dump(config, f)
        print("Wi-Fi配置已保存")
        
    except Exception as e:
        print("保存配置失败:", e)

# ==================== BLE事件处理 ====================
def process_json_command(json_str):
    """处理JSON命令"""
    global config_complete, rx_buffer
    
    try:
        req = json.loads(json_str)
        print("收到命令:", req)
        
        if req.get("action") == "setwifi":
            ssid = req.get("ssid", "")
            password = req.get("password", "")
            
            if ssid and password:
                success, message = connect_wifi(ssid, password)
                
                if success:
                    # 发送成功响应
                    resp = {"action": "setwifi", "status": 1, "message": message}
                    send_response(resp)
                    time.sleep(1)  # 确保响应发送完成
                    
                    # 保存配置
                    save_wifi_config(ssid, password)
                    
                    # 标记配置完成
                    config_complete = True
                    
                    # 断开BLE连接
                    if current_conn_handle is not None:
                        ble.gap_disconnect(current_conn_handle)
                    
                    # 停止广播
                    ble.gap_advertise(None)
                    time.sleep(0.1)
                    
                else:
                    resp = {"action": "setwifi", "status": 0, "message": 3}
                    send_response(resp)
                    rx_buffer = ""  # 清空缓冲区继续接收
                    
    except Exception as e:
        print("命令处理错误:", e)
        rx_buffer = ""

def ble_irq(event, data):
    """BLE事件回调"""
    global notif_enabled, current_conn_handle, rx_buffer, config_complete
    
    if config_complete:
        return  # 配置已完成，忽略事件
        
    memory_optimize()
    
    try:
        if event == 1:  # 连接
            conn_handle, _, addr = data
            current_conn_handle = conn_handle
            addr_str = ubinascii.hexlify(addr).decode()
            print("BLE连接:", addr_str)
            ble.gap_advertise(None)
            notif_enabled = False
            rx_buffer = ""
            
        elif event == 2:  # 断开
            current_conn_handle = None
            notif_enabled = False
            if not config_complete:
                # 重新广播
                adv_data = setup_advertising()
                ble.gap_advertise(100, adv_data=adv_data, connectable=True)
            rx_buffer = ""
            
        elif event == 3:  # 写入
            # 处理不同格式的数据
            if len(data) == 3:
                conn_handle, value_handle, raw = data
            elif len(data) == 2:
                data_length, value_handle = data
                conn_handle = current_conn_handle
                raw = ble.gatts_read(value_handle)
            else:
                return
                
            if value_handle == char_handle and conn_handle == current_conn_handle:
                text = raw.decode('utf-8')
                rx_buffer += text
                
                # 查找完整JSON
                if "{" in rx_buffer and "}" in rx_buffer:
                    start = rx_buffer.find("{")
                    end = rx_buffer.find("}", start)
                    
                    if end != -1:
                        json_str = rx_buffer[start:end+1]
                        process_json_command(json_str)
                        rx_buffer = ""
                        
    except Exception as e:
        print("BLE事件错误:", e)
        rx_buffer = ""

# ==================== 启动web_c ====================
def start_web_c():
    """启动web_c循环"""
    print("启动web_c循环...")

    import web_c
    import _thread
        
        # 在新线程中启动web_c
    _thread.start_new_thread(web_c.start_web_c_loop, ())
    print("web_c已启动")
# ==================== 主BLE循环 ====================
def ble_main_loop():
    """主BLE循环"""
    global ble, config_complete
    
    print("启动BLE配置模式...")
    
    # 初始化BLE
    ble = init_ble()
    adv_data = setup_advertising()
    
    # 设置事件回调
    ble.irq(ble_irq)
    
    # 开始广播
    ble.gap_advertise(100, adv_data=adv_data, connectable=True)
    print("BLE广播已启动")
    
    # 主循环
    last_mem_check = time.ticks_ms()
    while not should_exit():
        time.sleep_ms(100)  # 减少CPU占用
        
        # 定期内存检查
        if time.ticks_diff(time.ticks_ms(), last_mem_check) > 5000:
            memory_optimize()
            last_mem_check = time.ticks_ms()
            
        # 检查配置是否完成
        if config_complete and wifi_connected:
            print("BLE配置完成，准备退出")
            break
    
    # 清理资源
    try:
        ble.gap_advertise(None)
        time.sleep(0.1)
        ble.active(False)
        time.sleep(0.1)
    except:
        pass
    
    # 启动web_c
    if config_complete and wifi_connected:
        start_web_c()
        return True
    
    return False

# ==================== 执行入口 ====================
if __name__ == "__main__":
    # 读取config.json中的ssid和password字段
    result = ble_main_loop()
    if result:
        print("BLE进程成功完成")
    else:
        print("BLE进程失败")