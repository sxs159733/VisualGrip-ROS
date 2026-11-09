#!/usr/bin/env python3
"""Read-only deployment checks. Never connect to a robot or camera."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def check_integrity():
    count = 0
    for line in (ROOT/'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        expected, name = line.split('  ', 1)
        relative = Path(name)
        if relative.is_absolute() or '..' in relative.parts:
            raise RuntimeError('非法校验路径：'+name)
        path = ROOT/relative
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for part in iter(lambda: stream.read(1024*1024), b''):
                digest.update(part)
        if digest.hexdigest() != expected:
            raise RuntimeError('文件校验失败：'+name)
        count += 1
    return count


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ready', action='store_true', help='Also check installed ROS and local Wine prefix')
    p.add_argument('--skip-integrity', action='store_true', help='For a deliberately edited configuration/source tree')
    args = p.parse_args()
    if sys.platform != 'linux' or platform.machine() not in ('x86_64', 'amd64'):
        raise RuntimeError('本包只支持 Linux x86_64，目标 Ubuntu 24.04。')
    if not args.skip_integrity:
        print('完整性检查：'+str(check_integrity())+' 个文件通过')
    helper = ROOT/'visualgrip/build/camera_native'
    result = subprocess.run(['ldd', str(helper)], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if result.returncode or 'not found' in result.stdout:
        raise RuntimeError('相机本机助手依赖缺失：\n'+result.stdout)
    sdk = ROOT/'.tools/mecheye-sdk-2.6.0/opt/mech-mind/mech-eye-sdk/lib/libMechEyeApi.so'
    library_line = next((s for s in result.stdout.splitlines() if 'libMechEyeApi.so =>' in s), '')
    loaded = library_line.split('=>', 1)[-1].strip().rsplit(' (', 1)[0]
    if not library_line or Path(loaded).resolve() != sdk.resolve():
        raise RuntimeError('相机助手没有加载本包内的 SDK：'+library_line)
    config = json.loads((ROOT/'integrated_grasp/config/integration.json').read_text())
    print('实机启用标记：'+str({k: config[k] for k in ('real_enabled', 'joint_mapping_verified', 'gripper_io_mapping_verified')}))
    if args.ready:
        python = ROOT/'.pixi/envs/default/bin/python'
        if not python.exists():
            raise RuntimeError('尚未安装 ROS 环境，请先运行 bash 部署安装.sh。')
        if not (ROOT/'visualgrip/prefix/.visualgrip-initialized').is_file():
            raise RuntimeError('本机 Wine 环境尚未初始化，请运行 bash 部署安装.sh。')
        subprocess.run([str(python), '-c', 'import numpy, rclpy, yaml, launch, launch_ros; print("ROS Python imports: PASS")'], check=True)
    print('DEPLOYMENT_CHECK=PASS（未连接硬件）')


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
