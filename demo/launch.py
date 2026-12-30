"""Launch an isolated GPU simulator and serve the local homepage. Ctrl-C stops both."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import signal
import sys
import time
import uuid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=Path.home() / "Data/dynamimic")
    parser.add_argument("--image", default="dynahom-interactive:local")
    parser.add_argument("--base-image", default="dynamimic-isaaclab:20260708")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--stage", type=int, choices=range(5), help="Default: checkpoint's saved stage")
    parser.add_argument("--steps", type=int, default=0)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or args.steps < 0:
        parser.error("Port must be 1–65535 and steps must be nonnegative")
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    root = args.project_root.resolve()
    checkpoint = root / "outputs/2026-11-00/单手3.pth"
    if not checkpoint.is_file():
        parser.error(f"Checkpoint missing: {checkpoint}")
    site = Path(__file__).resolve().parents[1]
    if subprocess.run(["docker", "image", "inspect", args.image],
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode:
        subprocess.run(["docker", "build", "--build-arg", f"BASE_IMAGE={args.base_image}",
                        "-t", args.image, str(site / "demo")], check=True)
    name = "dynahom-demo-" + uuid.uuid4().hex[:10]
    frontend = None
    logs = None
    created = False
    graphics = []
    icd = Path("/usr/share/vulkan/icd.d/nvidia_icd.json")
    if icd.is_file():
        graphics = ["-e", f"VK_ICD_FILENAMES={icd}", "-v", f"{icd}:{icd}:ro"]
    egl = Path("/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
    if egl.is_file():
        graphics += ["-v", f"{egl}:{egl}:ro"]
    try:
        subprocess.run(["docker", "run", "--detach", "--rm", "--name", name,
            "--gpus", "all", "--shm-size", "2g",
            "-e", "NVIDIA_DRIVER_CAPABILITIES=all", "-e", "ACCEPT_EULA=Y",
            "-e", "PYTHONUNBUFFERED=1", "-e", "DISPLAY=", *graphics,
            "-v", "dynahom-demo-kit-cache:/opt/lab/lib/python3.11/site-packages/isaacsim/kit/cache",
            "-v", "dynahom-demo-ov-cache:/root/.cache/ov",
            "-p", "127.0.0.1::8766",
            "-v", f"{root}:/dynamimic:ro", "-v", f"{site}:/homepage:ro", "-w", "/dynamimic",
            args.image, "/opt/lab/bin/python", "/homepage/demo/worker.py",
            "--host", "0.0.0.0", "--headless",
            *(["--stage", str(args.stage)] if args.stage is not None else []),
            "--steps", str(args.steps)], check=True, stdout=subprocess.DEVNULL)
        created = True
        result = subprocess.run(["docker", "inspect", name], check=True, capture_output=True, text=True)
        port = json.loads(result.stdout)[0]["NetworkSettings"]["Ports"]["8766/tcp"][0]["HostPort"]
        frontend = subprocess.Popen([sys.executable, str(site / "demo/server.py"),
            "--port", str(args.port), "--backend", f"http://127.0.0.1:{port}"])
        logs = subprocess.Popen(["docker", "logs", "--follow", name])
        while frontend.poll() is None and logs.poll() is None:
            time.sleep(.5)
        if frontend.poll() not in (None, 0):
            raise RuntimeError("Homepage server failed; check whether the port is already in use")
        if logs.poll() is not None:
            print("Simulator stopped. See the log above for its result.", file=sys.stderr)
    except KeyboardInterrupt:
        print("Stopping the local demo…", flush=True)
    finally:
        if frontend is not None and frontend.poll() is None:
            frontend.terminate()
            frontend.wait(timeout=5)
        if created:
            subprocess.run(["docker", "stop", "--timeout", "15", name],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if logs is not None:
            logs.wait(timeout=20)


if __name__ == "__main__":
    main()
