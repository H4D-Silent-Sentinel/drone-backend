import subprocess
import unittest
from unittest.mock import MagicMock, patch

from scripts.launch import start_tracker as launcher


class PortableLauncherTests(unittest.TestCase):
    def test_stops_only_owned_running_children_with_timeout_fallback(self):
        exited, running = MagicMock(), MagicMock()
        exited.poll.return_value = 0
        running.poll.return_value = None
        running.wait.side_effect = [subprocess.TimeoutExpired('child', 5), 0]
        launcher.stop_owned([exited, running])
        exited.terminate.assert_not_called()
        running.terminate.assert_called_once()
        running.kill.assert_called_once()

    @patch.object(launcher, 'check_requirements', return_value=1)
    @patch.object(launcher.subprocess, 'Popen')
    def test_missing_requirements_starts_nothing(self, popen, check):
        self.assertEqual(launcher.run(), 1)
        popen.assert_not_called()

    @patch.object(launcher, 'check_requirements', return_value=0)
    @patch.object(launcher, 'reachable', side_effect=lambda url: '/health' not in url and '8090' not in url)
    @patch.object(launcher.subprocess, 'Popen')
    @patch.object(launcher.urllib.request, 'urlopen')
    @patch.object(launcher.webbrowser, 'open')
    @patch.object(launcher.time, 'sleep', side_effect=KeyboardInterrupt)
    def test_opens_existing_dashboard_while_owned_vlm_loads(self, sleep, browser, urlopen, popen, reachable, check):
        popen.return_value.poll.return_value = None
        self.assertEqual(launcher.run(), 0)
        started = [call.args[0][1:] for call in popen.call_args_list]
        self.assertEqual(started[0][:3], ['-u', '-m', 'on_drone.main'])
        self.assertTrue(any(str(part).endswith('downlink.py') for args in started for part in args))
        browser.assert_called_once()
        self.assertIn('/#live', browser.call_args.args[0])
        self.assertIn('verify=true', urlopen.call_args.args[0])
        self.assertEqual(popen.return_value.terminate.call_count, len(started))

    @patch.object(launcher, 'check_requirements', return_value=0)
    @patch.object(launcher, 'reachable', return_value=True)
    @patch.object(launcher.subprocess, 'Popen')
    @patch.object(launcher.urllib.request, 'urlopen')
    @patch.object(launcher.webbrowser, 'open')
    @patch.object(launcher.time, 'sleep', side_effect=KeyboardInterrupt)
    def test_reused_services_are_never_terminated(self, sleep, browser, urlopen, popen, reachable, check):
        self.assertEqual(launcher.run(), 0)
        started = [call.args[0][1:] for call in popen.call_args_list]
        if launcher.DOWNLINK.is_file():
            self.assertEqual(len(started), 1)
            self.assertTrue(any(str(part).endswith('downlink.py') for part in started[0]))
        else:
            self.assertEqual(started, [])
        popen.return_value.terminate.assert_not_called()
