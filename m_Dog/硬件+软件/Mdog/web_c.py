# web_c.py
"""
Web服务模块，提供HTTP API接口用于远程控制机器狗（运动模式、特技动作、参数调节、舵机校准），支持摄像头UDP发现及指令转发，作为控制端与padog运动主循环的桥梁。
"""
import socket
import time
import json
import padog
import load_config
import gc
import _thread
import ubinascii
import hashlib

# ==================== 内存优化配置 ====================
gc.collect()


# ==================== 全局状态 ====================
active_sockets = []
is_running = True
request_count = 0
last_mem_check = time.ticks_ms()

# 摄像头ip捕捉相关变量
_cached_camera_ip = None
_last_discover_time = 0

# ==================== 摄像头配置 ====================
CAMERA_PASSWORD = "admin"                     # 明文密码
CAMERA_PASSWORD_MD5 = hashlib.md5(CAMERA_PASSWORD.encode()).hexdigest()  # 32位小写
CAMERA_USER = "admin"
_cached_camera_ip = None

##########################################################摄像头相关
# 在文件开头（http_get 之前）添加
def url_encode(s):
    """简单的 URL 百分号编码（RFC 3986）"""
    result = []
    for ch in s:
        if ('A' <= ch <= 'Z') or ('a' <= ch <= 'z') or ('0' <= ch <= '9') or ch in '-_.~':
            result.append(ch)
        else:
            result.append('%{:02X}'.format(ord(ch)))
    return ''.join(result)
# 发送 HTTP GET 请求，返回响应体（字符串）
def http_get(url, timeout=5):
    """发送 HTTP GET 请求，返回响应体（字符串）"""
    try:
        # 解析 URL: http://ip:port/path?query
        if not url.startswith("http://"):
            raise ValueError("Only http:// supported")
        url = url[7:]  # 去掉 http://
        if '/' in url:
            host_part, path = url.split('/', 1)
            path = '/' + path
        else:
            host_part = url
            path = '/'
        if ':' in host_part:
            host, port = host_part.split(':')
            port = int(port)
        else:
            host = host_part
            port = 80

        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        sock.connect((host, port))

        request = f"GET {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n"
        sock.send(request.encode())

        # 读取响应，跳过 HTTP 头
        response = b""
        while True:
            chunk = sock.recv(256)
            if not chunk:
                break
            response += chunk
        sock.close()

        # 分离头部和正文（简单处理：找到第一个空行）
        header_end = response.find(b"\r\n\r\n")
        if header_end == -1:
            return ""
        body = response[header_end + 4:].decode('utf-8')
        return body
    except Exception as e:
        print("HTTP GET error:", e)
        return ""##############################

# ==================== 内存管理函数 ====================
def memory_guard():
    global last_mem_check
    current_time = time.ticks_ms()

    if time.ticks_diff(current_time, last_mem_check) > 5000 or request_count % 10 == 0:
        free_before = gc.mem_free()
        gc.collect()
        free_after = gc.mem_free()

        last_mem_check = current_time

def safe_json_loads(data):
    try:
        if len(data) > 1024:
            return None
        return json.loads(data)
    except:
        return None

def create_response(code, message, data=None): # 如下格式发送应答
    response_data = {
        "code": code,
        "message": message
    }
    if data is not None:
        response_data["data"] = data

    return json.dumps(response_data)

# ==================== 动作处理函数 ====================
def handle_stop_action():
    padog.state.l = 1
    padog.state.r = 1
    padog.state.spd_goal = 0
    padog.state.speed = 0.05
    padog.state.gait_mode = 2
    padog.state.action = 0
    return "停止成功"

def handle_run_action(data):
    if 'speed' in data and 'Speed_turn' in data:
        speed1 = data.get('speed', 0)
        speed_turn = data.get('Speed_turn', 0)

        if speed_turn == 0:
            padog.state.l = 1
            padog.state.r = 1
            padog.state.spd_goal = speed1 if speed1 != 0 else 0
            padog.state.gait_mode = 0 if speed1 != 0 else 2
        elif speed_turn == 1:
            padog.state.l = 0.5
            padog.state.r = 1
            padog.state.spd_goal = speed1 if speed1 != 0 else 1
            padog.state.gait_mode = 0
        elif speed_turn == -1:
            padog.state.l = 1
            padog.state.r = 0.5
            padog.state.spd_goal = speed1 if speed1 != 0 else 1
            padog.state.gait_mode = 0
        elif speed_turn == 2:
            padog.state.l = 0
            padog.state.r = 1
            padog.state.spd_goal = 1 if speed1 >= 0 else -1
            padog.state.gait_mode = 0
        elif speed_turn == -2:
            padog.state.l = 1
            padog.state.r = 0
            padog.state.spd_goal = 1 if speed1 >= 0 else -1
            padog.state.gait_mode = 0

        return "跑步模式"
    else:
        return "跑步模式"

def handle_walk_action(data):
    if 'speed' in data and 'Speed_turn' in data:
        speed1 = data.get('speed', 0)
        speed_turn = data.get('Speed_turn', 0)

        if speed_turn == 0:
            padog.state.l = 1
            padog.state.r = 1
            padog.state.spd_goal = speed1 if speed1 != 0 else 0
            padog.state.gait_mode = 1 if speed1 != 0 else 2
        elif speed_turn == 1:
            padog.state.l = 0.5
            padog.state.r = 1
            padog.state.spd_goal = speed1 if speed1 != 0 else 1
            padog.state.gait_mode = 1
        elif speed_turn == -1:
            padog.state.l = 1
            padog.state.r = 0.5
            padog.state.spd_goal = speed1 if speed1 != 0 else 1
            padog.state.gait_mode = 1
        elif speed_turn == 2:
            padog.state.l = 0
            padog.state.r = 1
            padog.state.spd_goal = 1 if speed1 >= 0 else -1
            padog.state.gait_mode = 1
        elif speed_turn == -2:
            padog.state.l = 1
            padog.state.r = 0
            padog.state.spd_goal = 1 if speed1 >= 0 else -1
            padog.state.gait_mode = 1

        return "走路模式"
    else:
        return "走路模式"


def handle_trick_action(action_name):
    padog.state.gait_mode = 2
    padog.state.speed = 0.05

    if action_name == 'jump':
        padog.state.action = 1
        return "跳跃动作"
    elif action_name == 'hands':
        padog.state.action = 2
        return "挥手动作"
    elif action_name == 'getdown':
        padog.state.action = 3
        return "趴下动作"
    elif action_name == 'getup':
        padog.state.action = 0
        return "站立动作"
    elif action_name == 'roll':
        padog.state.action = 4
        return "roll"
    else:
        return "未知动作"

# ==================== 校准处理函数 ====================
def handle_calibration_set():
    padog.state.l = 1
    padog.state.r = 1
    padog.state.spd_goal = 0
    padog.state.gait_mode = 2
    padog.state.action = 0
    padog.state.init_case = 1

    current_angles = {"current":[padog.state.s1, padog.state.h1, padog.state.s2, padog.state.h2,
                              padog.state.s3, padog.state.h3, padog.state.s4, padog.state.h4]}
    return current_angles

def handle_calibration_save():
    try:
        f = open("config.json", 'r')
        config = json.load(f)
        f.close()

        config['h1'] = padog.state.h1
        config['s1'] = padog.state.s1
        config['h2'] = padog.state.h2
        config['s2'] = padog.state.s2
        config['h3'] = padog.state.h3
        config['s3'] = padog.state.s3
        config['h4'] = padog.state.h4
        config['s4'] = padog.state.s4

        f = open("config.json", 'w')
        json.dump(config, f)
        f.close()
        return "保存成功"
    except Exception as e:
        return "保存失败: " + str(e)

def handle_calibration_reset():
    try:
        cfg = load_config.load_config()
        padog.state.h1 = cfg.get('h1', 0)
        padog.state.h2 = cfg.get('h2', 0)
        padog.state.h3 = cfg.get('h3', 0)
        padog.state.h4 = cfg.get('h4', 0)
        padog.state.s1 = cfg.get('s1', 0)
        padog.state.s2 = cfg.get('s2', 0)
        padog.state.s3 = cfg.get('s3', 0)
        padog.state.s4 = cfg.get('s4', 0)

        return "校准数据已重置"
    except Exception as e:
        return "重置失败: " + str(e)

def handle_calibration_adjust(servo_id, angle):
    if angle == 1:
        if servo_id == 1:
            padog.state.h1 += 1
        elif servo_id ==2 :
            padog.state.s1 += 1
        elif servo_id ==3 :
            padog.state.h2 += 1
        elif servo_id ==4 :
            padog.state.s2 += 1
        elif servo_id ==5 :
            padog.state.h3 += 1
        elif servo_id ==6 :
            padog.state.s3 += 1
        elif servo_id ==7 :
            padog.state.h4 += 1
        elif servo_id ==8 :
            padog.state.s4 += 1
    elif angle == -1:
        if servo_id == 1:
            padog.state.h1 -= 1
        elif servo_id ==2 :
            padog.state.s1 -= 1
        elif servo_id ==3 :
            padog.state.h2 -= 1
        elif servo_id ==4 :
            padog.state.s2 -= 1
        elif servo_id ==5 :
            padog.state.h3 -= 1
        elif servo_id ==6 :
            padog.state.s3 -= 1
        elif servo_id ==7 :
            padog.state.h4 -= 1
        elif servo_id ==8 :
            padog.state.s4 -= 1
    else:
        return "无效的舵机ID"

##########################################################摄像头相关
def forward_to_camera(json_data):
    """
    根据文档 1.4 节，通过 HTTP-CGI 转发指令到摄像头
    json_data: 前端发送的请求体（字典），必须包含 request_type 等字段
    """
    camera_ip = get_camera_ip()  # 从全局或配置获取
    if not camera_ip:
        return create_response(500, "Camera IP not configured", None)

    # 提取必要字段
    request_type = json_data.get("request_type")
    if not request_type:
        return create_response(400, "Missing request_type", None)

    # 构造 json 参数（除 request_type, request_id 之外的其他参数）
    # 注意：文档中 json 参数是一个 JSON 对象字符串，需要 URL 编码
    params = {k: v for k, v in json_data.items() if k not in ("request_type", "request_id")}
    json_param = url_encode(json.dumps(params)) if params else "{}"

    # 构造 URL
    url = f"http://{camera_ip}/action/cgi_action?user={CAMERA_USER}&pwd={CAMERA_PASSWORD_MD5}&action={request_type}&json={json_param}"

    print("   -> 请求摄像头:", url)
    resp_body = http_get(url)
    if not resp_body:
        return create_response(500, "Camera no response", None)

    try:
        camera_resp = json.loads(resp_body)
        # 文档中的 code 为 0 表示成功
        if camera_resp.get("code") == 0:
            return create_response(200, "success", camera_resp)
        else:
            return create_response(500, f"Camera error: {camera_resp.get('log', 'unknown')}", camera_resp)
    except:
        return create_response(500, "Invalid camera response", None)

'''
def forward_to_camera(json_data):###########
    """
    作为 TCP 客户端连接 8866 端口，发送 JSON 并接收回复
    """
    print("   -> 正在转发指令到摄像头...")

    # 1. 获取摄像头 IP
    camera_ip = discover_camera_ip()
    if not camera_ip:
        return create_response(500, "Camera Not Found", None)

    try:
        # 1. 连接摄像头 TCP 端口 8866
        """socket：这是一个 Python 内置模块，专门用来做网络通信的。
           socket.socket(...)：创建一个“套接字”对象。可以把套接字想象成一部电话机，有了它才能打电话（网络通信）。
           socket.AF_INET：表示使用 IPv4 地址（例如 192.168.1.188）。
           socket.SOCK_STREAM：表示使用 TCP 协议。TCP 就像打电话：先拨号建立连接，然后双方可靠地通话，说完挂断。"""
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setblocking(True) # 建议阻塞模式，确保发完再收

        #sock.connect(('0.0.0.0', 8866)) # '0.0.0.0'：表示“本机”。也就是连接到自己的电脑（机器狗）
        ############它连接的是本机，而不是真正的摄像头。摄像头的 IP 应该是 192.168.1.188 这样的地址。即本句让当前客户端程序（机器狗），连接到【本机】的 8866 端口上运行的服务器程序###########
        sock.connect((camera_ip, 8866))

        # 2. 发送 JSON 数据
        """sock.send(...)：通过已经建立的连接发送数据。
           json_data：这是函数传入的参数，比如是一个字典 {"GetDevStatus": {}}。
           .encode('utf-8')：网络传输只能传二进制字节，不能直接传字符串。.encode('utf-8') 就是把字符串转换成 UTF-8 编码的字节序列。
但这里有一个严重错误：json_data 在调用时可能是一个字典，而不是字符串。字典没有 encode 方法，所以这行会报错。
正确的做法应该是：json.dumps(json_data).encode('utf-8')，先用 json.dumps 把字典转成 JSON 字符串，再编码。"""
        # sock.send(json_data.encode('utf-8')) # 错误，修改
        json_str = json.dumps(json_data)  # 字典 -> JSON 字符串
        sock.send(json_str.encode('utf-8'))  # 字符串 -> 字节，发送
        print("   -> 发送内容: ",json_str)

        # 3. 接收摄像头的回复
        # 这里假设摄像头回复不会太大，一次性 recv
        # 摄像头应答不是 create_response 格式，是原始 JSON
        response = sock.recv(2048)
        print("   -> 收到回复",response)

        sock.close()# 关闭套接字，释放资源

        # # 4. 将摄像头的回复原样返回给 Web 端
        # #将接收到的字节数据（二进制）按照 UTF-8 编码解码成字符串
        # """注意：这里直接返回了摄像头回复的原始 JSON 字符串，没有做任何包装。
        # 而在其他地方，返回的都是类似 create_response(200, "成功", data) 的格式，会导致前后端格式不一致"""
        # return response.decode('utf-8')####################考虑修改

        # 4. 将摄像头回复包装成统一格式
        try:
            camera_data = json.loads(response.decode('utf-8'))
            return create_response(200, "success", camera_data)
        except json.JSONDecodeError:
            return create_response(500, "Invalid camera response")

    except Exception as e:
        print(f"   -> 转发失败: {e}")
        return create_response(500, "Camera Connection Failed")
        '''
# ==================== 请求处理核心函数 ====================
##########################################################摄像头相关（分支）
def process_request(request):
    global request_count
    request_count += 1

    try:
        lines = request.split('\r\n')
        if not lines:
            return None

        request_line = lines[0]
        parts = request_line.split(' ')
        if len(parts) < 3:
            return None

        method, path, _ = parts

        body = ""
        for i, line in enumerate(lines):
            if line == '' and i + 1 < len(lines):
                body = lines[i + 1]
                break

        if method == 'GET' and path == '/api/v1/device/info':
            battery = padog.get_battery_level()
            device_info = {
                "device_id": "dog-001",
                "model": "M_dog",
                "capabilities": ["walk_run", "getdown_up", "stop", "hands", "jump", "roll"],
                "spd": 51,
                "battery": battery,
                "fw_version": "1.0.0"
            }
            return create_response(200, "获取成功", device_info)

        elif method == 'GET' and path == '/api/v1/device/status':
            battery = padog.get_battery_level()
            speed = padog.state.speed
            device_info = {
                "spd": speed,
                "battery": battery,
            }
            return create_response(200, "获取成功", device_info)

        elif method == 'POST' and path == '/api/v1/device/action':
            data = safe_json_loads(body)
            if not data or 'action' not in data:
                return create_response(400, "无效请求")

            action = data['action']
            result_msg = ""

            if action == 'stop':
                result_msg = handle_stop_action()
            elif action == 'run':
                result_msg = handle_run_action(data)
            elif action == 'walk':
                result_msg = handle_walk_action(data)
            elif action in ['jump', 'hands', 'getdown', 'getup', 'roll']:
                result_msg = handle_trick_action(action)
            else:
                return create_response(400, "未知动作")

            return create_response(200, result_msg)

        elif method == 'POST' and path == '/api/v1/device/calibration_action':
            data = safe_json_loads(body)
            if not data or 'action' not in data:
                return create_response(400, "无效请求")

            action = data['action']
            result_data = None

            if action == 'set':
                result_data = {"current_angle":[padog.state.s1, padog.state.h1, padog.state.s2, padog.state.h2,
                              padog.state.s3, padog.state.h3, padog.state.s4, padog.state.h4]}
            elif action == 'save':
                result_msg = handle_calibration_save()
                result_data = {"current_angle":[padog.state.s1, padog.state.h1, padog.state.s2, padog.state.h2,
                              padog.state.s3, padog.state.h3, padog.state.s4, padog.state.h4]}
            elif action == 'reset':
                result_msg = handle_calibration_reset()
                result_data = {"current_angle":[padog.state.s1, padog.state.h1, padog.state.s2, padog.state.h2,
                              padog.state.s3, padog.state.h3, padog.state.s4, padog.state.h4]}
            elif action == 'quit':
                padog.state.init_case = 0
                result_data ={"current_angle":[padog.state.s1, padog.state.h1, padog.state.s2, padog.state.h2,
                              padog.state.s3, padog.state.h3, padog.state.s4, padog.state.h4]}
            else:
                return create_response(400, "未知校准动作")

            return create_response(200, "执行成功", result_data)

        elif method == 'POST' and path == '/api/v1/device/calibration':
            data = safe_json_loads(body)
            if not data or 'servoID' not in data or 'angle' not in data:
                return create_response(400, "无效请求")

            servo_id = data['servoID']
            angle = data['angle']
            result_msg = handle_calibration_adjust(servo_id, angle)

            return create_response(200, result_msg, {"servoID": servo_id})

        elif method == 'POST' and path == '/api/v1/device/parameter':
            data = safe_json_loads(body)
            if data and 'spd' in data:  # 修复：添加了完整的条件判断
                padog.state.speed = data['spd'] / 2000.0
                return create_response(200, "参数设置成功")
            else:
                return create_response(400, "无效参数")
        # 如果请求的方法是 POST 并且 请求的路径是 /api/v1/device/camera，那么就进入这个分支，执行后面的代码
        elif method == 'POST' and path == '/api/v1/device/camera':
            data = safe_json_loads(body)
            # 比如 body 字符串是 '{"GetDevStatus": {}}'，经过 safe_json_loads 后，会得到 Python 字典：{"GetDevStatus": {}}。
            # 这样就可以像操作普通字典一样，用 data['GetDevStatus'] 来访问里面的内容。
            return forward_to_camera(data) #TCP/IP


        else:
            return create_response(404, "接口不存在")

    except Exception as e:
        print("请求处理错误: " + str(e))
        return create_response(500, "服务器内部错误")

def send_http_response(client, response_data):# 转发给web端
    # client：客户端的连接对象。可以理解为“电话线”，通过它可以和 Web 小程序通话。
    # response_data：要发送的数据，通常是已经处理好的 JSON 字符串（"code"+"message"+"data":{...}）。
    """"HTTP/1.1 200 OK"：状态行，表示使用 HTTP/1.1 协议，状态码是 200，状态描述是 OK（表示一切正常）。
                \r\n：换行，表示状态行结束，接下来是头部。
                "Content-Type: application/json"：头部，告诉客户端（Web 小程序）返回的内容是 JSON 格式。
                \r\n：另一个换行，这个头部结束。
                "Connection: close"：头部，表示服务器发送完响应后就关闭连接，不保持长连接。
                \r\n\r\n：两个换行，第一个结束最后一个头部，第二个空行表示头部结束，接下来就是响应体。
                + response_data：把响应体（response_data）拼接到空行后面"""
    # try:
    #     if response_data:  # 修复：使用正确的变量名
    #         response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n" + response_data
    #         client.send(response.encode('utf-8')) # response.encode('utf-8')：把字符串转换成 UTF-8 编码的字节数据
    #
    #     else:
    #         error_response = create_response(500, "处理失败")
    #         response = "HTTP/1.1 500 Internal Server Error\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n" + error_response
    #         client.send(response.encode('utf-8'))
    # except Exception as e:
    #     print("发送响应错误: " + str(e))

    # 加上跨域允许头
    try:
        if response_data:
            response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n" + response_data
            client.send(response.encode('utf-8'))
        else:
            error_response = create_response(500, "处理失败")
            response = "HTTP/1.1 500 Internal Server Error\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n" + error_response
            client.send(response.encode('utf-8'))
    except Exception as e:
        print("发送响应错误: " + str(e))

##########################################################摄像头相关
def handle_client_request(client):#处理 Web 客户端的请求
    try:
        client.setblocking(False) # 非阻塞模式

        start_time = time.ticks_ms()
        request_data = b"" # 创建一个空的字节串（b""），用来存放逐步接收到的数据

        # 只要时间没超过 5 秒，就一直尝试接收数据
        while time.ticks_diff(time.ticks_ms(), start_time) < 5000:
            try:
                chunk = client.recv(256)
                if chunk: # 如果 chunk 不为空,即收到了数据
                    request_data += chunk
                    if b'\r\n\r\n' in request_data:  # 修复：使用正确的变量名
                        break
                else:
                    time.sleep_ms(10)
            except OSError:
                time.sleep_ms(10)

        if not request_data:  # 修复：使用正确的变量名
            return

        # request = request_data.decode('utf-8') # 将收到的字节数据按 UTF-8 编码解码成字符串，得到 HTTP 请求的文本

        request_str = request_data.decode('utf-8')
        # 解析请求行
        lines = request_str.split('\r\n')
        if not lines:
            return
        request_line = lines[0]
        parts = request_line.split(' ')
        if len(parts) < 2:
            return
        method, path = parts[0], parts[1]

        # 获取客户端 IP（用于摄像头识别）
        try:
            client_ip = client.getpeername()[0]
        except:
            client_ip = "unknown"

        # ---------- 摄像头 HTTP 接入模式（文档 1.3 节）----------
        if method == 'POST' and path == '/taskRequest':
            # 摄像头主动请求任务 → 记录 IP 并返回空闲指令
            set_camera_ip(client_ip)  # 缓存摄像头 IP
            print(f"   -> 摄像头 taskRequest 来自 {client_ip}，已更新 IP")
            # 空闲指令响应（文档第 18-19 页）
            resp_body = json.dumps({
                "request_type": "idleTime",
                "time_stamp": int(time.time())
            })
            response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n" + resp_body
            client.send(response.encode('utf-8'))
            return

        elif method == 'POST' and path == '/taskResult':
            # 摄像头上报任务执行结果（无需返回内容，或返回空 200）
            # 可选：记录日志，但不影响主逻辑
            print(f"   -> 摄像头 taskResult 来自 {client_ip}")
            response = "HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n"
            client.send(response.encode('utf-8'))
            return

        # ---------- Web 前端 API 请求 ----------
        # 其他所有请求（如 /api/v1/...）交给 process_request 处理
        response_data = process_request(request_str)
        send_http_response(client, response_data)

        # response_data = process_request(request) # 调用 process_request ，把请求字符串传给它，它会解析并执行相应操作，返回一个 JSON 字符串作为响应
        # send_http_response(client, response_data) # 把生成的响应数据通过同一个连接发送回 Web 小程序


    except Exception as e:
        print("处理客户端错误: " + str(e))
    finally:
        try:
            client.close()
        except:
            pass

        memory_guard()
def handle_camera_request(client):# camera应答
    print("   -> 8866: 收到摄像头连接")
    try:
        client.setblocking(False) # 非阻塞
        data = b"" # 空字节串，用来存储收到的数据
        # 接收摄像头发来的 JSON (或者转发给摄像头的指令)
        for _ in range(50):
            try:
                chunk = client.recv(1024)
                if chunk:
                    data += chunk
                    # 假设 JSON 结束标志，或者简单接收所有
                    if len(data) > 4: # 简单判断
                         break
                else:
                    break
            except OSError:
                time.sleep_ms(10)

        if data:
            print(f"   -> 8866: 收到数据 {data}")
            # 这里可以加解析逻辑，如果需要 8866 主动上报状态给 Web
            # 但目前需求是 Web 主动问，所以这里主要是透传回复
            client.send(b'{"status": "ok", "msg": "received"}') ####################################
        client.close()
    except Exception as e:
        print("摄像头处理错误: " + str(e))
        client.close()


# ==================== 摄像头ip处理函数 ====================
##########################################################摄像头相关
def set_camera_ip(ip):
    global _cached_camera_ip
    _cached_camera_ip = ip
    print(f"   -> 摄像头 IP 已更新: {ip}")

def get_camera_ip():
    return _cached_camera_ip

# def discover_camera_ip():
#     """
#     通过 UDP 广播发现摄像头，返回摄像头 IP 地址（字符串）。
#     若发现失败则返回 None。
#     """
#     global _cached_camera_ip, _last_discover_time
#
#     # 如果缓存中的IP未过期，直接使用缓存，否则重新广播询问
#     now = time.time()
#     if _cached_camera_ip and (now - _last_discover_time) < 60:
#         print(f"   -> 使用缓存的摄像头 IP: {_cached_camera_ip}")
#         return _cached_camera_ip
#
#     print("   -> 正在通过 UDP 广播发现摄像头...")
#     try:
#         # 创建 UDP 套接字，允许广播
#         sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#         sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
#         sock.settimeout(2) # UDP 发现等待超时（总2秒）
#
#         # 发送发现请求（可自定义协议，此处发送 "DISCOVER_CAMERA" 字符串）
#         # 摄像头需监听 UDP 8867（？此处可改） 端口，收到此消息后回复自己的 IP（可以是纯 IP 或 JSON）
#         discover_msg = b"DISCOVER_CAMERA"
#         sock.sendto(discover_msg, ('255.255.255.255', CAMERA_DISCOVER_PORT))
#
#         # 等待回复
#         data, addr = sock.recvfrom(1024)
#         sock.close()
#
#         # 解析回复：假设摄像头回复的是纯 IP 字符串，如 "192.168.1.188"
#         # 若回复是 JSON 格式（如 {"ip":"192.168.1.188"}），则按 JSON 解析
#         reply_str = data.decode('utf-8').strip()
#         try:
#             # 尝试解析为 JSON
#             reply_json = json.loads(reply_str)
#             camera_ip = reply_json.get('ip')
#             if camera_ip:
#                 print(f"   -> 发现摄像头 (JSON): {camera_ip}")
#                 _cached_camera_ip = camera_ip
#                 _last_discover_time = now
#                 return camera_ip
#         except json.JSONDecodeError:
#             # 不是 JSON，则直接作为 IP 地址
#             # 简单验证 IP 格式（可选）
#             if reply_str.count('.') == 3:
#                 print(f"   -> 发现摄像头 (纯IP): {reply_str}")
#                 _cached_camera_ip = reply_str
#                 _last_discover_time = now
#                 return reply_str
#             else:
#                 print(f"   -> 摄像头回复格式错误: {reply_str}")
#                 return None
#
#     except socket.timeout:
#         print("   -> 发现摄像头超时，请检查摄像头是否在线且支持 UDP 发现协议")
#         return None
#     except Exception as e:
#         print(f"   -> 发现摄像头失败: {e}")
#         return None
# ==================== 服务器主循环 ====================
def start_web_c_loop():
    global active_sockets, is_running

    print("启动多路Web服务...")

    # 配置列表：在这里定义你要监听的 IP 和 端口
    # 你可以随意添加更多组
    server_configs = [
        {'ip': '0.0.0.0', 'port': 80}, # 模拟 IP1
        #{'ip': '0.0.0.0', 'port': 8866}  # 模拟 IP2

    ]
    # 监听本机的 8866 端口
    """但根据之前的分析，摄像头是作为 TCP Server 监听 8866，而机器狗应该作为 Client 去连接摄像头。
    所以这里监听 8866 是角色颠倒的，导致后面自环问题。"""

    # 用来存放所有创建成功的监听套接字
    try:
        # --- 1. 初始化阶段：创建并绑定所有 Socket ---
        for cfg in server_configs:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

            # 绑定具体的 IP 和端口
            s.bind((cfg['ip'], cfg['port']))
            s.listen(1)
            s.setblocking(False) # 设置为非阻塞

            active_sockets.append(s)
            print("监听已启动",cfg['ip'],cfg['port'])

        idle_count = 0
        while is_running:
            connection_handled = False # 标记本轮是否处理了连接

            # 遍历每一个正在监听的 Socket
            for s in active_sockets:
                try:
                    # 尝试接受连接
                    client, addr = s.accept()

                    connection_handled = True

                    server_addr = s.getsockname()

                    # 打印详细信息
                    print("-" * 30)
                    print("新连接建立！")
                    # print("服务器监听端:",{server_addr}:{server_addr}) # 告诉你是哪个 IP 连上的
                    # print("客户端来源:", {addr}:{addr})             # 告诉你是谁连进来的
                    print(f"服务器监听端: {server_addr}")
                    print(f"客户端来源: {addr}")

                    print("-" * 30)
                    # if s.getsockname()==80:
                    #     handle_client_request(client)
                    # elif s.getsockname()==8866:##############不会被执行
                    #     handle_camera_request(client)
                    port = s.getsockname()[1] # s.getsockname() 返回的是元组 ('0.0.0.0', 80)，与整数 80 比较永远为 False
                    if port == 80:
                        handle_client_request(client)
                except OSError:
                    pass
            # --- 3. 空闲处理 ---
                if not connection_handled:
                    idle_count += 1
                    if idle_count % 100 == 0:
                        print("所有服务都在等待连接中...")
                        memory_guard()
                    time.sleep_ms(10)


    except Exception as e:
        print("Web服务启动失败: " + str(e))
    finally:
        # 关闭所有 Socket
        for s in active_sockets:
            try:
                s.close()
            except:
                pass
        print("Web服务已停止")

def stop_web_c_loop():
    global is_running, active_sockets
    is_running = False

    for s in active_sockets:
        s.close()

def start_web_service():
    print("启动Web服务...")
    start_web_c_loop()

if __name__ == "__main__":
    start_web_service()