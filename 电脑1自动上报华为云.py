# -*- coding: utf-8 -*-
"""
电脑1运行：读板子串口的温湿度 -> 每5秒自动发到华为云 IoTDA
凭证已填好，装在电脑1上直接跑即可。

用法：
1) 装库：pip install paho-mqtt pyserial
2) 关闭 HiSpark Studio 的串口监视器（它独占 COM4，不关会报"端口被占用"）
3) 运行：python 电脑1自动上报华为云.py
"""

import json
import re
import ssl
import time

import serial
from paho.mqtt import client as mqtt

# 兼容新旧版 paho-mqtt：2.x 必须指定 callback_api_version，1.x 没这个参数
try:
    from paho.mqtt.enums import CallbackAPIVersion
    _PAHO_V2 = True
except ImportError:
    _PAHO_V2 = False


def make_client():
    if _PAHO_V2:
        return mqtt.Client(callback_api_version=CallbackAPIVersion.VERSION1,
                           client_id=CLIENT_ID, protocol=mqtt.MQTTv311)
    return mqtt.Client(client_id=CLIENT_ID, protocol=mqtt.MQTTv311)

# ==================== 已从凭证文件填好，一般不用改 ====================
COM_PORT = "COM4"        # 板子串口号
BAUD = 115200            # 波特率

BROKER = "7c200279ce.st1.iotda-device.cn-north-4.myhuaweicloud.com"
CLIENT_ID = "6b1a6e2b7f2e6c302fb5855c_pet_nest_01_0_0_2026121314"
USERNAME = "6b1a6e2b7f2e6c302fb5855c_pet_nest_01"
PASSWORD = "37b729a908d909cfa7204cebfef2999f87a3b980e3bee967f130372a52b2db8b"
DEVICE_ID = "6b1a6e2b7f2e6c302fb5855c_pet_nest_01"   # = username，用来拼 topic

TOPIC = "$oc/devices/" + DEVICE_ID + "/sys/properties/report"
REPORT_PERIOD = 5        # 任务书要求每5秒上报一次
# ====================================================================

# 匹配串口里的这行：[pet_sensor] #22 T=22.5 H=50.4
PATTERN = re.compile(r"T=(-?\d+\.\d+)\s+H=(\d+\.\d+)")


def on_connect(client, userdata, flags, rc, *args):
    # 兼容 paho-mqtt 1.x(4参数) 和 2.x(5参数)
    code = rc if isinstance(rc, int) else getattr(rc, "value", rc)
    if code == 0:
        print("[MQTT] 连接华为云成功")
    else:
        print("[MQTT] 连接失败 code=%s" % code)


def connect_mqtt():
    """先试 8883(TLS加密，凭证文件指定的)，连不上再退回 1883(明文)"""
    try:
        client = make_client()
        client.username_pw_set(USERNAME, PASSWORD)
        client.on_connect = on_connect
        client.tls_set(cert_reqs=ssl.CERT_NONE)   # 跳过服务器证书校验，简化配置
        client.tls_insecure_set(True)
        client.connect(BROKER, 8883, 60)
        print("[MQTT] 用 8883(加密) 连接中...")
    except Exception as e:
        print("[MQTT] 8883 连不上(%s)，改用 1883(明文)..." % e)
        client = make_client()
        client.username_pw_set(USERNAME, PASSWORD)
        client.on_connect = on_connect
        client.connect(BROKER, 1883, 60)
        print("[MQTT] 用 1883(明文) 连接中...")
    client.loop_start()
    return client


def main():
    client = connect_mqtt()

    ser = serial.Serial(COM_PORT, BAUD, timeout=1)
    print("[串口] 已打开 %s baud=%d" % (COM_PORT, BAUD))
    print("[提示] 现在捂住传感器，看下面是否读到数据...")
    print("[提示] 若云端没数据，先看上面 MQTT 是不是显示'连接成功'")

    last_t = None
    last_h = None
    last_send = 0.0

    while True:
        try:
            line = ser.readline().decode("utf-8", "ignore").strip()
        except Exception:
            line = ""

        if line:
            m = PATTERN.search(line)
            if m:
                last_t = float(m.group(1))
                last_h = float(m.group(2))
                print("[串口] 读到 T=%.1f H=%.1f" % (last_t, last_h))

        # 每5秒把最新一次数据发到云端
        if last_t is not None and (time.time() - last_send) >= REPORT_PERIOD:
            payload = {
                "services": [{
                    "service_id": "Terminal",
                    "properties": {"temp": last_t, "hum": last_h}
                }]
            }
            text = json.dumps(payload, ensure_ascii=False)
            client.publish(TOPIC, text, qos=1)
            print("[上报] %s -> 云端" % text)
            last_send = time.time()

        time.sleep(0.05)


if __name__ == "__main__":
    main()
