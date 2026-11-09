#!/usr/bin/env python3
"""Start independent VisualGrip/RViz windows and own only processes created here."""
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent


def rpc_ping():
    try:
        with socket.create_connection(('127.0.0.1',18764),timeout=.3) as s:
            s.sendall(b'{"op":"ping"}\n')
            return json.loads(s.makefile('rb').readline())
    except (OSError,ValueError):return None


def camera_ping():
    try:
        with socket.create_connection(('127.0.0.1',18762),timeout=1) as s:
            s.sendall(b'ping\n')
            if s.recv(64)!=b'VISUALGRIP_CAMERA_1\n':raise RuntimeError('Unexpected service on port 18762')
            return True
    except ConnectionRefusedError:return False


def main():
    (HERE/'logs').mkdir(exist_ok=True);(HERE/'runtime').mkdir(exist_ok=True)
    executable=HERE/'app/VisualGripIntegrated.exe'
    if not executable.exists():subprocess.run(['bash',str(HERE/'build.sh')],check=True)
    # Existing and integrated UI must not control the same DRFL sessions concurrently.
    lock=(ROOT/'visualgrip/logs/app.lock').open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise RuntimeError('请先关闭原 VisualGrip 窗口或已启动的整合版')
    if rpc_ping() is not None:raise RuntimeError('ROS bridge already running; close the previous integration session')
    children=[];logs=[]
    def start(command,name,**kwargs):
        output=(HERE/'logs'/name).open('ab');logs.append(output)
        process=subprocess.Popen(command,stdout=output,stderr=subprocess.STDOUT,start_new_session=True,**kwargs);children.append(process);return process
    try:
        if not camera_ping():
            # Reuse the existing Linux SDK helper; never acquire a second camera driver.
            service=start(['/usr/bin/python3',str(ROOT/'visualgrip/camera_service.py')],'camera.log')
            for _ in range(60):
                if service.poll() is not None:raise RuntimeError('Camera service exited; see logs/camera.log')
                if camera_ping():break
                time.sleep(.1)
            else:raise RuntimeError('Camera service timeout')
        # No previous capture or pending command is automatically replayed after restart.
        (HERE/'runtime/capture.bin').unlink(missing_ok=True)
        ros=start(['bash',str(HERE/'start_ros.sh')]+sys.argv[1:],'ros.log')
        for _ in range(200):
            if ros.poll() is not None:raise RuntimeError('ROS launch failed; see integrated_grasp/logs/ros.log')
            if rpc_ping():break
            time.sleep(.1)
        else:raise RuntimeError('ROS bridge startup timeout')
        environment=dict(os.environ,WINEPREFIX=str(ROOT/'visualgrip/prefix'),WINEARCH='win64',
            WINEDLLOVERRIDES='mscoree,mshtml,winemenubuilder=',WINEDEBUG='-all')
        ui=start([str(ROOT/'.tools/visualgrip-wine10/usr/lib/wine/wine64'),str(executable)],'visualgrip.log',cwd=HERE/'app',env=environment)
        while ui.poll() is None:
            if ros.poll() is not None:
                raise RuntimeError('ROS/RViz session exited; close VisualGrip and inspect logs/ros.log')
            time.sleep(.3)
        return ui.returncode
    finally:
        for child in reversed(children):
            if child.poll() is None:
                try:os.killpg(child.pid,signal.SIGTERM)
                except ProcessLookupError:pass
        for child in children:
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:os.killpg(child.pid,signal.SIGKILL)
                except ProcessLookupError:pass
        for log in logs:log.close()
if __name__=='__main__':
    try:sys.exit(main())
    except KeyboardInterrupt:sys.exit(130)
    except Exception as exc:print(str(exc),file=sys.stderr);sys.exit(2)
