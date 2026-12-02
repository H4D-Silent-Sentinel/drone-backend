"""Open the packaged Visual Tracker desktop app for the current platform."""

from pathlib import Path
import platform
import subprocess
import sys

from scripts.launch.check_requirements import main as check_requirements

TRACKER = Path(__file__).resolve().parents[2]
OPERATOR = TRACKER.parent / "operator"
ROOT = OPERATOR if (OPERATOR / "desktop").is_dir() else TRACKER


def app_path(dist, system, machine):
    arm64 = machine.lower() in ("arm64", "aarch64")
    if system == "Darwin":
        return dist / ("mac-arm64" if arm64 else "mac") / "Visual Tracker.app"
    if system == "Windows":
        return dist / ("win-arm64-unpacked" if arm64 else "win-unpacked") / "Visual Tracker.exe"
    if system == "Linux":
        return dist / ("linux-arm64-unpacked" if arm64 else "linux-unpacked") / "visual-tracker-desktop"
    raise ValueError(f"Unsupported desktop platform: {system}")


def main():
    if check_requirements():
        return 1
    try:
        system = platform.system()
        target = app_path(ROOT / "desktop" / "dist", system, platform.machine())
        if not target.exists():
            electron = ROOT / "desktop" / "node_modules" / ".bin" / "electron"
            if electron.is_file():
                print("Opening the standalone app. It asks for the camera and sends frames to the drone tracker.")
                subprocess.Popen([str(electron), str(ROOT / "desktop")], start_new_session=True)
                return 0
            from scripts.launch.start_tracker import run
            print("Desktop app is not installed. Starting the operator window with the drone-backend tracker.")
            return run()
        if system == "Darwin":
            subprocess.run(["open", str(target)], check=True)
        else:
            subprocess.Popen([str(target)], cwd=ROOT)
        return 0
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print(f"Could not start Visual Tracker: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
