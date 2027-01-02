#!/usr/bin/env python3
"""Run Webots and attach the project idle controller to external Robot 2."""
import os
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]
webots_home = Path(os.environ.get("WEBOTS_HOME", "/usr/local/webots"))
world = root / "install/color_sorting_assignment/share/color_sorting_assignment/worlds/sorting_arena.wbt"
robot2_controller = root / "src/color_sorting_assignment/controllers/robot2_idle/robot2_idle.py"
external_launcher = webots_home / "webots-controller"

webots = subprocess.Popen(
    ["webots", "--stdout", "--stderr", "--mode=realtime", "--port=1235",
     "--extern-urls", str(world)],
    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
)
controllers = []
pending_url = None
try:
    assert webots.stdout is not None
    for line in webots.stdout:
        print(line, end="", flush=True)
        url = line.strip()
        if url.startswith("ipc://"):
            pending_url = url
        elif url.startswith("tcp://") and pending_url:
            env = os.environ.copy()
            env["WEBOTS_HOME"] = str(webots_home)
            controllers.append(subprocess.Popen([
                str(external_launcher), "--port=1235",
                "--robot-name=Robot 2 - raised platform - Custom platform robot",
                "--stdout-redirect", "--stderr-redirect", str(robot2_controller),
            ], env=env))
            pending_url = None
    raise SystemExit(webots.wait())
finally:
    for controller in controllers:
        if controller.poll() is None:
            controller.terminate()
            try:
                controller.wait(timeout=2)
            except subprocess.TimeoutExpired:
                controller.kill()
