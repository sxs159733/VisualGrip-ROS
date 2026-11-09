#!/usr/bin/env python3
"""Install this deployment in its extracted location. No device connections."""
import argparse
import ctypes.util
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
WINE = ROOT/'.tools/visualgrip-wine10/usr/lib/wine/wine64'
PREFIX = ROOT/'visualgrip/prefix'
DEPENDENCIES = [
    'python3', 'ca-certificates', 'libgl1', 'libglu1-mesa', 'libx11-6', 'libxext6',
    'libxrender1', 'libxrandr2', 'libxcursor1', 'libxi6', 'libxinerama1', 'libxfixes3',
    'libfreetype6', 'libfontconfig1', 'libasound2t64', 'libpulse0', 'libgomp1',
    'libvulkan1', 'libgnutls30t64', 'libunwind8', 'liblzma5',
]


def wine_environment():
    env = dict(os.environ, WINEPREFIX=str(PREFIX), WINEARCH='win64',
               WINEDLLOVERRIDES='mscoree,mshtml,winemenubuilder=', WINEDEBUG='-all')
    env.pop('VISUALGRIP_BRIDGE_PORT', None)
    return env


def platform_check():
    if sys.platform != 'linux' or platform.machine() not in ('x86_64', 'amd64'):
        raise RuntimeError('本部署包需要 Linux x86_64，目标环境为 Ubuntu 24.04 桌面版。')
    if os.geteuid() == 0:
        raise RuntimeError('请以普通用户运行安装脚本。只有 --system-deps 的 apt 步骤会请求 sudo。')


def libraries_check():
    missing = [name for name in ('X11', 'Xext', 'GL', 'fontconfig', 'freetype', 'asound', 'gomp', 'unwind', 'lzma')
               if ctypes.util.find_library(name) is None]
    if missing:
        raise RuntimeError('缺少系统库：'+', '.join(missing)+
                           '。Ubuntu 24.04 可运行 bash 部署安装.sh --system-deps。')


def init_wine():
    platform_check()
    libraries_check()
    if not os.environ.get('DISPLAY'):
        raise RuntimeError('需要桌面显示环境 DISPLAY。请在 Ubuntu 桌面终端中运行。')
    marker = PREFIX/'.visualgrip-initialized'
    env = wine_environment()
    if PREFIX.exists() and any(PREFIX.iterdir()) and not marker.exists() and not (PREFIX/'drive_c/windows/system32/kernel32.dll').is_file():
        backup = PREFIX.with_name('prefix.incomplete-'+str(time.time_ns()))
        PREFIX.rename(backup)
        print('保留不完整的初始化目录：'+backup.name, flush=True)
    system32 = PREFIX/'drive_c/windows/system32'
    system32.mkdir(parents=True, exist_ok=True)
    # Debian Wine 10 imports native zlib1.dll even during first wineboot.
    # Supply it before initialization; the original workstation already had it in its prefix.
    shutil.copy2(ROOT/'.tools/mingw64/usr/x86_64-w64-mingw32/lib/zlib1.dll', system32/'zlib1.dll')
    if not marker.exists():
        print('初始化本部署包独立的 Wine 环境……', flush=True)
        subprocess.run([str(WINE), 'wineboot.exe', '-u'], env=env, check=True, timeout=120)
        subprocess.run([str(WINE.parent/'wineserver'), '-w'], env=env, check=True, timeout=120)
    fonts = PREFIX/'drive_c/windows/Fonts'
    fonts.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT/'.tools/fonts/NotoSansCJK-Regular.ttc', fonts/'NotoSansCJK-Regular.ttc')
    # Distribute an open font instead of copying the original workstation's Windows fonts.
    subprocess.run([str(WINE), 'reg.exe', 'add',
                    r'HKLM\Software\Microsoft\Windows NT\CurrentVersion\Fonts',
                    '/v', 'Noto Sans CJK SC (TrueType)', '/t', 'REG_SZ',
                    '/d', 'NotoSansCJK-Regular.ttc', '/f'], env=env, check=True, timeout=30)
    for name in ('Microsoft YaHei', 'MS Shell Dlg', 'MS Shell Dlg 2'):
        subprocess.run([str(WINE), 'reg.exe', 'add',
                        r'HKLM\Software\Microsoft\Windows NT\CurrentVersion\FontSubstitutes',
                        '/v', name, '/t', 'REG_SZ', '/d', 'Noto Sans CJK SC', '/f'],
                       env=env, check=True, timeout=30)
    marker.write_text('Created locally for VisualGrip ROS deployment.\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--system-deps', action='store_true', help='Install Ubuntu system libraries with sudo apt')
    parser.add_argument('--wine-only', action='store_true', help='Initialize only the local Wine prefix')
    parser.add_argument('--offline', action='store_true', help='Use an already populated Pixi package cache')
    args = parser.parse_args()
    platform_check()
    if args.system_deps:
        subprocess.run(['sudo', 'apt-get', 'update'], check=True)
        subprocess.run(['sudo', 'apt-get', 'install', '-y', *DEPENDENCIES], check=True)
    if not args.wine_only:
        print('按 pixi.lock 恢复 ROS 环境；首次需要联网，请保持本目录位置固定。', flush=True)
        env = dict(os.environ)
        env.setdefault('PIXI_CACHE_DIR', str(ROOT/'.tools/pixi-cache'))
        command = [str(ROOT/'.tools/pixi'), 'install', '--locked']
        if args.offline:
            command.append('--offline')
        subprocess.run(command, cwd=ROOT, env=env, check=True)
    init_wine()
    if not args.wine_only:
        subprocess.run([sys.executable, str(ROOT/'check_deployment.py'), '--ready'], check=True)
        (ROOT/'.deployment-ready.json').write_text(json.dumps({
            'schema': 1, 'installed_at': str(ROOT), 'mode': 'virtual_by_default',
        }, indent=2)+'\n', encoding='utf-8')
        print('安装完成。运行：bash 启动.sh', flush=True)


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, subprocess.SubprocessError, OSError) as exc:
        print('部署失败：'+str(exc), file=sys.stderr)
        sys.exit(2)
