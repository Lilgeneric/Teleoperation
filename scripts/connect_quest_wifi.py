#!/usr/bin/env python3
"""Connect this project's authorized Quest over LAN; never access the robot.

First use / after a Quest reboot: keep the authorized USB cable connected.
Later reconnects use the last verified IP, or --ip when DHCP changes it.
"""
import argparse
from datetime import datetime, timezone
import ipaddress
import json
from pathlib import Path
import re
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
ADB = ROOT / 'scripts/adb.sh'
CONFIG = ROOT / 'config/quest_wifi.json'
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--ip', help='Quest IPv4 address, without a port')
parser.add_argument('--serial', help='首次登记时使用 adb devices 显示的 Quest USB 序列号')
args = parser.parse_args()


def adb(*arguments, timeout=12):
    try:
        result = subprocess.run([str(ADB), *arguments], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                timeout=timeout)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(
            f'ADB {arguments[0]} 在 {timeout} 秒内未完成；端口已可达时仍超时，请检查头显调试授权。'
        ) from error
    if result.returncode:
        raise RuntimeError(result.stdout.strip() or f'adb exit {result.returncode}')
    return result.stdout.strip()


try:
    devices = adb('devices')
    ready = {parts[0] for line in devices.splitlines()
             if len(parts := line.split()) >= 2 and parts[1] == 'device'}
    saved = json.loads(CONFIG.read_text()) if CONFIG.exists() else {}
    serial = saved.get('serial') or args.serial
    if not serial or (args.serial and (args.serial != serial or serial not in ready or ':' in serial)):
        raise RuntimeError('首次登记请连接并授权 USB，再使用 --serial 指定 Quest USB 序列号。')
    usb = serial in ready
    selected_ip = args.ip
    if usb:
        address = adb('-s', serial, 'shell', 'ip', '-4', 'addr', 'show', 'wlan0')
        match = re.search(r'\binet\s+(\d+\.\d+\.\d+\.\d+)/', address)
        if not match:
            raise RuntimeError('USB 已连接，但 Quest 的 Wi-Fi 尚未取得 IPv4。请在头显快捷设置连接工作站所在局域网，再重试。')
        if selected_ip and selected_ip!=match.group(1):
            raise RuntimeError(f'指定地址与已连接头显的无线地址 {match.group(1)} 不同')
        selected_ip = match.group(1)
    selected_ip = selected_ip or saved.get('ip')
    if not selected_ip:
        raise RuntimeError('未找到 Quest Wi-Fi 地址。请先用 USB 连接并授权，或传入 --ip 头显地址。')
    address = ipaddress.IPv4Address(selected_ip)
    if address.is_unspecified or address.is_loopback or address.is_multicast or address.is_link_local:
        raise RuntimeError('请使用 Quest 所在路由器分配的 IPv4 地址。')
    selected_ip = str(address)
    endpoint = selected_ip + ':5555'
    route = json.loads(subprocess.check_output(['ip','-j','route','get',selected_ip],text=True))[0]
    if route.get('type')=='local' or route.get('dev')=='lo':
        raise RuntimeError(f'{selected_ip} 当前属于工作站。请 USB 接回已联网的 Quest 以更新地址，或传入 --ip 头显地址。')
    if endpoint not in ready:
        if usb and adb('-s',serial,'shell','getprop','service.adb.tcp.port')!='5555':
            print(adb('-s', serial, 'tcpip', '5555'), flush=True)
        # A reachable host is not proof that adbd is listening. Probe just
        # this selected endpoint before invoking an ADB connect that can hang.
        port_error = None
        for attempt in range(4 if usb else 1):
            try:
                with socket.create_connection((selected_ip, 5555), timeout=3):
                    pass
                port_error = None
                break
            except OSError as error:
                port_error = error
                if usb:
                    time.sleep(.4)
        if port_error is not None:
            raise RuntimeError(
                f'{endpoint} 的 TCP 端口不可达（{port_error}）。'
                '能 ping 通不代表无线调试已开启，也不能证明旧 IP 仍属于 Quest。'
                '请用 USB 接回并授权，脚本会读取最新 IP 并重新启用 tcpip 5555；'
                '若 USB 初始化后仍不通，再检查路由器客户端隔离或防火墙。'
            )
        # adbd may restart just after the first TCP probe succeeds.
        last_connect = ''
        for attempt in range(4 if usb else 2):
            last_connect = adb('connect', endpoint, timeout=8)
            if 'connected to ' in last_connect or 'already connected to ' in last_connect:
                break
            time.sleep(.5)
        else:
            raise RuntimeError(last_connect or f'ADB 无法连接 {endpoint}')
        print(last_connect, flush=True)
    actual_serial = adb('-s', endpoint, 'shell', 'getprop', 'ro.serialno')
    if actual_serial != serial:
        raise RuntimeError(f'无线端点不是项目已登记的 Quest；拒绝保存配置：{actual_serial!r}')
    config = {
        'version': 1, 'updated_utc': datetime.now(timezone.utc).isoformat(),
        'transport': 'adb_tcp_wifi', 'ip': selected_ip, 'port': 5555,
        'endpoint': endpoint, 'serial': actual_serial,
        'host_interface': route.get('dev'), 'host_source_ip': route.get('prefsrc'),
        'requires_usb_bootstrap_after_headset_reboot': True,
    }
    with tempfile.NamedTemporaryFile(mode='w',dir=CONFIG.parent,delete=False) as output:
        temporary=Path(output.name)
        output.write(json.dumps(config,indent=2)+'\n')
    temporary.replace(CONFIG)
    print(f'Quest Wi-Fi 已连接：{endpoint}，序列号已核验。', flush=True)
    print(f'主机网络：{config["host_interface"]} / {config["host_source_ip"]}')
except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
    print(f'Quest Wi-Fi 连接失败：{error}', file=sys.stderr)
    print('确认 Quest 与电脑同一局域网；若头显已重启，先用 USB 连接并授权后重试。', file=sys.stderr)
    raise SystemExit(2)
