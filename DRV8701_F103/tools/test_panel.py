#!/usr/bin/env python3
"""Compatibility entry point for the current car firmware integration tests.

The old v1.6 panel layout and compile-time CPR tests are retired. This wrapper
runs tests/run_firmware_tests.py against the current GNU ARM ELF, including
five-page navigation, guided commissioning, protocol v2 and stop interlocks.

From the repository root:
    python3 tools/build.py --target car
    python3 DRV8701_F103/tools/test_panel.py

Install the test dependencies from tests/requirements.txt first. Keil AXF
images and the old --encoder-cpr option are not supported by this entry point.
The emulator does not replace tests on physical hardware.
"""

import argparse
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[2]
RUNNER = ROOT / "tests" / "run_firmware_tests.py"
DEFAULT_ELF = ROOT / "build" / "car" / "DRV8701_F103.elf"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--elf", type=Path, default=DEFAULT_ELF,
                        help="current GNU ARM car ELF (default: build/car/DRV8701_F103.elf)")
    args = parser.parse_args()
    elf = args.elf.resolve()
    if elf.suffix.lower() != ".elf":
        parser.error("use a current GNU ARM .elf; the retired Keil AXF layout test is not run")
    if not elf.is_file():
        parser.error(f"firmware not found: {elf}; first run python3 tools/build.py --target car")
    if not RUNNER.is_file():
        parser.error(f"current integration test entry point not found: {RUNNER}")
    print("Retired v1.6 panel tests: forwarding to tests/run_firmware_tests.py", flush=True)
    return subprocess.run([sys.executable, str(RUNNER), str(elf)], cwd=ROOT,
                          check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
