from importlib.metadata import PackageNotFoundError
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from scripts.launch.check_requirements import check_requirements


class RequirementsCheckTests(unittest.TestCase):
    def test_missing_wrong_version_and_platform_markers(self):
        with tempfile.TemporaryDirectory() as folder:
            requirements = Path(folder) / 'requirements.txt'
            requirements.write_text(
                '# comment\nmissing==1.0\nwrong==2.0\nok>=1.0 # comment\n'
                'skipped==1.0; sys_platform == "nonexistent"\n'
            )

            def installed(name):
                if name == 'missing':
                    raise PackageNotFoundError(name)
                self.assertNotEqual(name, 'skipped')
                return '1.5'

            with patch('scripts.launch.check_requirements.version', side_effect=installed):
                problems = check_requirements(requirements)
            self.assertEqual(len(problems), 2)
            self.assertIn('missing: missing', problems[0])
            self.assertIn('wrong: installed 1.5, requires ==2.0', problems[1])

    def test_satisfied_requirements_pass(self):
        with tempfile.TemporaryDirectory() as folder:
            requirements = Path(folder) / 'requirements.txt'
            requirements.write_text('example==1.0\n')
            with patch('scripts.launch.check_requirements.version', return_value='1.0'):
                self.assertEqual(check_requirements(requirements), [])
