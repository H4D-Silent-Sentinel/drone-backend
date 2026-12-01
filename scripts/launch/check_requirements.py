"""Fail startup early when the launcher's environment is incomplete."""

from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
import sys


INSTALL_COMMAND = (r".venv\Scripts\python.exe -m pip install -r requirements.txt"
                   if sys.platform == "win32" else
                   "uv pip install --python .venv/bin/python -r requirements.txt")


def check_requirements(path):
    try:
        from packaging.requirements import Requirement
    except ImportError:
        return ["packaging is missing; cannot validate installed requirements"]

    problems = []
    for line in path.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        requirement = Requirement(line)
        if requirement.marker and not requirement.marker.evaluate():
            continue
        try:
            installed = version(requirement.name)
        except PackageNotFoundError:
            problems.append(f"{requirement.name}: missing (requires {requirement.specifier or 'any version'})")
            continue
        if not requirement.specifier.contains(installed, prereleases=True):
            problems.append(f"{requirement.name}: installed {installed}, requires {requirement.specifier}")
    return problems


def main():
    path = Path(__file__).resolve().parents[2] / "requirements.txt"
    try:
        problems = check_requirements(path)
    except (OSError, ValueError) as error:
        problems = [f"Cannot check requirements.txt: {error}"]
    if not problems:
        return 0
    print("Visual Tracker cannot start: requirements are missing or incompatible.", file=sys.stderr)
    for problem in problems:
        print(f"  - {problem}", file=sys.stderr)
    print(f"\nRun this from the project folder:\n  {INSTALL_COMMAND}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
