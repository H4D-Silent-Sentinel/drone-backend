"""Portable local service launcher, used by Start Tracker.bat."""

import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.error
import urllib.request
import webbrowser

TRACKER = Path(__file__).resolve().parents[2]
OPERATOR = TRACKER.parent / "operator"
ROOT = TRACKER
DASHBOARD = OPERATOR / "dashboard" / "app.py"
DOWNLINK = OPERATOR / "capture" / "downlink.py"
if not DASHBOARD.is_file():
    DASHBOARD = TRACKER / "dashboard" / "app.py"
sys.path.insert(0, str(ROOT))
from scripts.launch.check_requirements import main as check_requirements


def reachable(url):
    try:
        with urllib.request.urlopen(url, timeout=2) as response:
            return response.status == 200
    except (OSError, urllib.error.URLError):
        return False


def stop_owned(children):
    for child in reversed(children):
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def run():
    if check_requirements():
        return 1
    env = dict(os.environ)
    env['DRONE_BACKEND'] = str(ROOT)
    env['VISUAL_TRACKER'] = str(ROOT)
    env['PYTHONPATH'] = str(ROOT) + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    for key, folder in [('HF_HOME', 'huggingface'), ('MPLCONFIGDIR', 'matplotlib'),
                        ('YOLO_CONFIG_DIR', 'ultralytics')]:
        env[key] = str(ROOT / '.venv' / folder)
    print(f'Tracker from drone-backend: {ROOT}', flush=True)
    env['PORT'] = env.get('PORT', '8001')
    env['VLM_URL'] = 'http://127.0.0.1:8002/verify'
    env['DRONE_URL'] = 'http://127.0.0.1:8090'
    dashboard_url = f"http://127.0.0.1:{env['PORT']}"
    vlm_url = 'http://127.0.0.1:8002/health'
    children = []
    dashboard = vlm = None

    def start(*args):
        child = subprocess.Popen([sys.executable, '-u', *args], cwd=ROOT, env=env)
        children.append(child)
        return child

    try:
        if not reachable(env['DRONE_URL'] + '/cameras'):
            print('Starting the drone camera tracker…', flush=True)
            start('-m', 'on_drone.main', '--http', '8090', '--autonomous')
        if DOWNLINK.is_file():
            print('Opening visual and radar capture together…', flush=True)
            start(str(DOWNLINK), "--http", "8091")
        if not reachable(dashboard_url + '/api/clips'):
            dashboard = start(str(DASHBOARD))
        deadline = time.monotonic() + 120
        while not reachable(dashboard_url + '/api/clips'):
            if dashboard is not None and dashboard.poll() is not None:
                raise RuntimeError('Dashboard stopped before it was ready. See the error above.')
            if time.monotonic() >= deadline:
                raise RuntimeError('Dashboard startup timed out. See the messages above.')
            time.sleep(.25)
        with urllib.request.urlopen(dashboard_url + '/live/set?verify=true&paused=false', timeout=15):
            pass
        browser_url = f"http://localhost:{env['PORT']}/#live"
        print(f'Ready: {browser_url}', flush=True)
        print('In Live, click Start camera and allow camera access in your browser.', flush=True)
        print('Keep this window open. Ctrl-C stops services started here.', flush=True)
        webbrowser.open(browser_url)
        vlm_ready = False
        while True:
            if dashboard is not None and dashboard.poll() is not None:
                raise RuntimeError('Dashboard stopped. See the messages above.')
            if vlm is not None and vlm.poll() is not None:
                print('Verification service stopped; dashboard remains available. See the error above.', flush=True)
                vlm = None
            if not vlm_ready and reachable(vlm_url):
                print('VLM ready. Verification is available.', flush=True)
                vlm_ready = True
            time.sleep(1)
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError) as error:
        print(f'Cannot run tracker: {error}', file=sys.stderr)
        return 1
    finally:
        stop_owned(children)


if __name__ == '__main__':
    sys.exit(run())
