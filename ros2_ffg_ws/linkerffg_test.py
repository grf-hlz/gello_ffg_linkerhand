#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
双串口动态优化测试工具 - 自动适应设备响应特性
"""

import serial
import time
import sys
import signal
from datetime import datetime
import threading

# ===== 配置参数 =====
PORT1 = '/dev/ttyUSB0'     # 第一个串口
PORT2 = '/dev/ttyUSB1'     # 第二个串口
BAUDRATE = 2000000          # 波特率
TARGET_INTERVAL = 0.06      # 目标发送间隔（秒）- 20次/秒
MIN_INTERVAL = 0.03         # 最小间隔（50次/秒）
MAX_INTERVAL = 0.1          # 最大间隔（10次/秒）
READ_DELAY = 0.01          # 初始读取延迟（5ms）- 很短，让设备自己决定
TIMEOUT = 0.01              # 串口超时（10ms）
ADAPTIVE = True             # 是否启用自适应
TARGET_RESPONSE_RATE = 100   # 目标响应率（%）
# ===================

# 统计变量
total_sent1 = 0
total_received1 = 0
total_errors1 = 0
device1_online = False
last_resp1 = None
resp_times1 = []            # 响应时间记录

total_sent2 = 0
total_received2 = 0
total_errors2 = 0
device2_online = False
last_resp2 = None
resp_times2 = []            # 响应时间记录

start_time = None
running = True
current_interval = TARGET_INTERVAL

def hex_dump(data):
    """将字节转换为十六进制字符串"""
    if not data:
        return "无响应"
    return ' '.join(f'{b:02X}' for b in data)

def signal_handler(sig, frame):
    """处理Ctrl+C"""
    global running
    print("\n\n" + "=" * 90)
    print("🛑 收到停止信号，正在统计结果...")
    running = False

def print_stats():
    """打印详细统计信息"""
    global start_time, current_interval
    
    elapsed = time.time() - start_time
    
    print("\n" + "=" * 90)
    print("📊 双串口测试统计报告")
    print("=" * 90)
    print(f"⏱️  测试时长: {elapsed:.2f} 秒")
    print(f"📌 当前间隔: {current_interval*1000:.1f}ms ({1/current_interval:.0f}次/秒)")
    print("-" * 90)
    
    # 设备1统计
    status1 = "✅ 在线" if device1_online else "❌ 离线"
    success_rate1 = (total_received1 / total_sent1 * 100) if total_sent1 > 0 else 0
    print(f"📌 设备1 ({PORT1}) {status1}:")
    if device1_online:
        print(f"   📤 发送: {total_sent1} 次")
        print(f"   📥 接收: {total_received1} 次")
        print(f"   ❌ 错误: {total_errors1}")
        print(f"   📈 响应率: {success_rate1:.1f}%")
        print(f"   ⚡ 速率: {total_sent1/elapsed:.1f} 次/秒")
        
        # 响应时间统计
        if resp_times1:
            avg_time = sum(resp_times1) / len(resp_times1) * 1000
            max_time = max(resp_times1) * 1000
            print(f"   ⏱️  响应时间: 平均{avg_time:.2f}ms 最大{max_time:.2f}ms")
    
    # 设备2统计
    status2 = "✅ 在线" if device2_online else "❌ 离线"
    success_rate2 = (total_received2 / total_sent2 * 100) if total_sent2 > 0 else 0
    print(f"📌 设备2 ({PORT2}) {status2}:")
    if device2_online:
        print(f"   📤 发送: {total_sent2} 次")
        print(f"   📥 接收: {total_received2} 次")
        print(f"   ❌ 错误: {total_errors2}")
        print(f"   📈 响应率: {success_rate2:.1f}%")
        print(f"   ⚡ 速率: {total_sent2/elapsed:.1f} 次/秒")
        
        # 响应时间统计
        if resp_times2:
            avg_time = sum(resp_times2) / len(resp_times2) * 1000
            max_time = max(resp_times2) * 1000
            print(f"   ⏱️  响应时间: 平均{avg_time:.2f}ms 最大{max_time:.2f}ms")
    
    print("=" * 90)

def open_serial_port(port, baudrate, timeout):
    """打开串口"""
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout
        )
        if ser.is_open:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            return ser
    except Exception as e:
        print(f"⚠️  无法打开 {port}: {e}")
    return None

def read_response(ser, send_time):
    """读取响应并返回响应时间"""
    if not ser:
        return None, 0
    
    try:
        # 非阻塞读取
        if ser.in_waiting > 0:
            data = ser.read(ser.in_waiting)
            if data:
                resp_time = time.time() - send_time
                return data, resp_time
    except:
        pass
    
    # 再试一次（很短的延迟）
    time.sleep(0.002)  # 2ms
    try:
        if ser.in_waiting > 0:
            data = ser.read(ser.in_waiting)
            if data:
                resp_time = time.time() - send_time
                return data, resp_time
    except:
        pass
    
    return None, 0

def adjust_interval():
    """根据响应率动态调整发送间隔"""
    global current_interval
    
    if not ADAPTIVE:
        return current_interval
    
    # 计算总体响应率
    total_sent = total_sent1 + total_sent2
    total_recv = total_received1 + total_received2
    
    if total_sent < 20:  # 样本太少，不调整
        return current_interval
    
    response_rate = total_recv / total_sent * 100
    
    # 根据响应率调整间隔
    if response_rate < TARGET_RESPONSE_RATE * 0.7:  # 响应率太低
        new_interval = min(current_interval * 1.2, MAX_INTERVAL)
        if new_interval != current_interval:
            print(f"\n📉 响应率{response_rate:.1f}%偏低，增加间隔至{new_interval*1000:.1f}ms\n")
        return new_interval
    elif response_rate > TARGET_RESPONSE_RATE * 1.2:  # 响应率很高
        new_interval = max(current_interval * 0.8, MIN_INTERVAL)
        if new_interval != current_interval:
            print(f"\n📈 响应率{response_rate:.1f}%很高，减小间隔至{new_interval*1000:.1f}ms\n")
        return new_interval
    
    return current_interval

def test_dual_serial():
    """主测试函数"""
    global start_time, running, device1_online, device2_online
    global total_sent1, total_received1, total_errors1
    global total_sent2, total_received2, total_errors2
    global resp_times1, resp_times2, current_interval
    
    send_data = bytes([0x5D, 0x01, 0x00, 0x5E])
    
    signal.signal(signal.SIGINT, signal_handler)
    
    print("=" * 90)
    print("🚀 双串口动态优化测试工具")
    print("=" * 90)
    print(f"📌 设备1: {PORT1}")
    print(f"📌 设备2: {PORT2}")
    print(f"📌 波特率: {BAUDRATE}")
    print(f"📌 初始间隔: {TARGET_INTERVAL*1000:.1f}ms ({1/TARGET_INTERVAL:.0f}次/秒)")
    print(f"📌 读取延迟: {READ_DELAY*1000:.1f}ms")
    print(f"📌 自适应: {'开启' if ADAPTIVE else '关闭'}")
    print(f"📤 发送数据: {hex_dump(send_data)}")
    print("-" * 90)
    print("⏺️  按 Ctrl+C 停止测试")
    print("=" * 90)
    
    # 打开串口
    ser1 = open_serial_port(PORT1, BAUDRATE, TIMEOUT)
    ser2 = open_serial_port(PORT2, BAUDRATE, TIMEOUT)
    
    device1_online = ser1 is not None
    device2_online = ser2 is not None
    
    if ser1:
        print(f"✅ 设备1 {PORT1} 连接成功")
    if ser2:
        print(f"✅ 设备2 {PORT2} 连接成功")
    
    if not ser1 and not ser2:
        print("❌ 没有设备可测试")
        return
    
    start_time = time.time()
    seq = 0
    last_adjust_time = time.time()
    current_interval = TARGET_INTERVAL
    
    print("\n📡 开始测试...\n")
    
    # 预热阶段 - 让设备稳定
    print("⏳ 预热中...", end="", flush=True)
    for i in range(5):
        if ser1:
            ser1.write(send_data)
        if ser2:
            ser2.write(send_data)
        time.sleep(0.1)
    print("完成\n")
    
    try:
        while running:
            loop_start = time.time()
            seq += 1
            
            # 发送并接收设备1
            resp1 = None
            if ser1:
                try:
                    send_time = time.time()
                    ser1.write(send_data)
                    total_sent1 += 1
                    
                    resp1, resp_time = read_response(ser1, send_time)
                    if resp1:
                        total_received1 += 1
                        resp_times1.append(resp_time)
                        last_resp1 = resp1
                except Exception as e:
                    total_errors1 += 1
            
            # 发送并接收设备2
            resp2 = None
            if ser2:
                try:
                    send_time = time.time()
                    ser2.write(send_data)
                    total_sent2 += 1
                    
                    resp2, resp_time = read_response(ser2, send_time)
                    if resp2:
                        total_received2 += 1
                        resp_times2.append(resp_time)
                        last_resp2 = resp2
                except Exception as e:
                    total_errors2 += 1
            
            # 每10次打印一次
            if seq % 10 == 1 or seq <= 10:
                current_time = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                
                # 计算当前响应率
                rate1 = (total_received1 / total_sent1 * 100) if total_sent1 > 0 else 0
                rate2 = (total_received2 / total_sent2 * 100) if total_sent2 > 0 else 0
                
                # 显示状态
                status1 = "✅" if resp1 else "⚠️"
                status2 = "✅" if resp2 else "⚠️"
                
                resp_str1 = hex_dump(resp1)[:30] if resp1 else "无响应"
                resp_str2 = hex_dump(resp2)[:30] if resp2 else "无响应"
                
                print(f"[{current_time}] 第{seq:6d}次 | "
                      f"设备1:{status1} {rate1:3.0f}% {resp_str1:30} | "
                      f"设备2:{status2} {rate2:3.0f}% {resp_str2}")
            
            # 动态调整间隔
            if ADAPTIVE and time.time() - last_adjust_time > 2.0:  # 每2秒调整一次
                new_interval = adjust_interval()
                if new_interval != current_interval:
                    current_interval = new_interval
                last_adjust_time = time.time()
            
            # 精确控制间隔
            loop_time = time.time() - loop_start
            if loop_time < current_interval:
                time.sleep(current_interval - loop_time)
            
    except KeyboardInterrupt:
        pass
    finally:
        if ser1:
            ser1.close()
        if ser2:
            ser2.close()
        
        print_stats()

if __name__ == "__main__":
    test_dual_serial()