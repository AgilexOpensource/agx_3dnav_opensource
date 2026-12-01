#!/usr/bin/env python3
"""生成 MID360 运行时配置：复制模板，再用 livox_ros_driver2 的 get_lidar_host 填入主机与雷达 IP。

用法：livox_auto_ip.py <模板 JSON> <输出 JSON> [网卡名]

get_lidar_host 在指定网卡上用 Livox SDK 广播发现雷达，把该网卡的 IPv4 写成 host_ip、
发现的雷达 IP 写进 lidar_configs。没给网卡名时依次尝试本机已启用的 IPv4 网卡
（192.168.1.x 网段与有线网卡优先）。都找不到雷达时输出保持模板内容并打印警告，
退出码仍为 0，驱动照常按模板启动。
"""

import json
import os
import shutil
import subprocess
import sys

from ament_index_python.packages import get_package_prefix

ATTEMPT_TIMEOUT = 8.0
VIRTUAL_PREFIXES = ('lo', 'docker', 'br-', 'veth', 'virbr', 'tun', 'tap')


def interfaces():
    """[(网卡名, IPv4)]，按尝试顺序排好。"""
    output = subprocess.run(['ip', '-4', '-o', 'addr', 'show', 'up'],
                            capture_output=True, text=True, check=False).stdout
    found = []
    for line in output.splitlines():
        fields = line.split()
        if len(fields) < 4 or fields[2] != 'inet':
            continue
        name, address = fields[1], fields[3].split('/')[0]
        if not name.startswith(VIRTUAL_PREFIXES):
            found.append((name, address))
    return sorted(found, key=lambda item: (
        not item[1].startswith('192.168.1.'), not item[0].startswith(('en', 'eth')), item[0]))


def route_device(address):
    fields = subprocess.run(['ip', 'route', 'get', address],
                            capture_output=True, text=True, check=False).stdout.split()
    return fields[fields.index('dev') + 1] if 'dev' in fields else ''


def detect(tool, output, interface):
    environment = dict(os.environ, LIVOX_NETWORK_INTERFACE=interface)
    try:
        result = subprocess.run([tool, output], env=environment, capture_output=True,
                                text=True, timeout=ATTEMPT_TIMEOUT, check=False)
    except subprocess.TimeoutExpired:
        return False
    return 'Updated lidar IP' in result.stdout


def main():
    if len(sys.argv) < 3:
        print(__doc__, file=sys.stderr)
        return 2
    template, output = sys.argv[1], sys.argv[2]
    interface = sys.argv[3].strip() if len(sys.argv) > 3 else ''
    tool = os.path.join(get_package_prefix('livox_ros_driver2'), 'lib', 'livox_ros_driver2',
                        'get_lidar_host')
    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)

    candidates = [interface] if interface else [name for name, _ in interfaces()]
    for candidate in candidates:
        shutil.copyfile(template, output)
        if not detect(tool, output, candidate):
            continue
        with open(output, encoding='utf-8') as stream:
            config = json.load(stream)
        host_info = next(iter(config.values()))['host_net_info']
        host_info = host_info[0] if isinstance(host_info, list) else host_info
        host = next((value for key, value in host_info.items() if key.endswith('ip')), '?')
        lidar = config['lidar_configs'][0]['ip']
        print(f'[livox_auto_ip] {candidate}: host_ip={host} lidar_ip={lidar} -> {output}')
        device = route_device(lidar)
        if device and device != candidate:
            print(f'[livox_auto_ip] 警告：到 {lidar} 的路由走 {device}，不是 {candidate}；'
                  '检查网卡地址与网段', file=sys.stderr)
        return 0

    shutil.copyfile(template, output)
    tried = ', '.join(candidates) or '无可用网卡'
    print(f'[livox_auto_ip] 警告：没有发现雷达（已试 {tried}），按模板 {template} 启动；'
          '检查雷达供电、网线与主机网卡的 IPv4 地址', file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
