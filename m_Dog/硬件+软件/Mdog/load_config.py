# load_config.py
"""
文件加载模块，从config.json中读取机器狗运行参数，返回字典
"""
import json

def load_config(filename='config.json'):
    """从 JSON 文件读取配置，返回字典"""
    try:
        with open(filename, 'r') as f:
            return json.load(f)
    except OSError:
        print("配置文件不存在")
        return {}
    except ValueError as e:
        print(" JSON 解析错误:",e)
        return {}