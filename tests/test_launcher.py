from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from scripts.launch import start_desktop as launcher


class DesktopLauncherTests(unittest.TestCase):
    def test_packages_for_each_platform(self):
        dist = Path("desktop/dist")
        packages = {
            ("Darwin", "arm64"): "mac-arm64/Visual Tracker.app",
            ("Darwin", "x86_64"): "mac/Visual Tracker.app",
            ("Windows", "AMD64"): "win-unpacked/Visual Tracker.exe",
            ("Windows", "ARM64"): "win-arm64-unpacked/Visual Tracker.exe",
            ("Linux", "x86_64"): "linux-unpacked/visual-tracker-desktop",
            ("Linux", "aarch64"): "linux-arm64-unpacked/visual-tracker-desktop",
        }
        for (system, arch), package in packages.items():
            with self.subTest(system=system, arch=arch):
                self.assertEqual(launcher.app_path(dist, system, arch), dist / package)

    @patch.object(launcher, "check_requirements", return_value=1)
    @patch.object(launcher.subprocess, "run")
    def test_missing_requirements_stops_before_opening_the_app(self, run, check):
        self.assertEqual(launcher.main(), 1)
        run.assert_not_called()

    @patch.object(launcher, "check_requirements", return_value=0)
    @patch.object(launcher.platform, "system", return_value="Darwin")
    @patch.object(launcher.platform, "machine", return_value="arm64")
    @patch.object(launcher.subprocess, "run")
    def test_mac_uses_launch_services_for_the_app_camera_identity(self, run, machine, system, check):
        with TemporaryDirectory() as folder, patch.object(launcher, "ROOT", Path(folder)):
            target = launcher.app_path(Path(folder) / "desktop/dist", "Darwin", "arm64")
            target.mkdir(parents=True)
            self.assertEqual(launcher.main(), 0)
            run.assert_called_once_with(["open", str(target)], check=True)
