"""Launch RViz briefly in virtual mode; never open a camera or robot session."""
from pathlib import Path
import os
import signal
import subprocess
import time
HERE=Path(__file__).resolve().parents[1]
with (HERE/'logs/rviz_smoke.log').open('w') as log:
    p=subprocess.Popen(['bash',str(HERE/'start_ros.sh')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        time.sleep(10)
        if p.poll() is not None:raise RuntimeError('RViz launch exited; inspect logs/rviz_smoke.log')
        log.flush()
        content=(HERE/'logs/rviz_smoke.log').read_text()
        if '[ERROR]' in content or 'Could not load' in content:raise RuntimeError('RViz loading error; inspect logs/rviz_smoke.log')
        print('RVIZ_PLUGINS_AND_MESHES_PASS_10S; default virtual; no device commands')
    finally:
        if p.poll() is None:
            os.killpg(p.pid,signal.SIGINT)
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL)
