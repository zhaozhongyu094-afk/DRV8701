#!/usr/bin/env python3
"""Compile the real INA3221 and power monitor with deterministic I2C errors."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
base=root/'DRV8701_F103'
with tempfile.TemporaryDirectory(prefix='drv-power-') as directory:
    executable=Path(directory)/'test_power'
    command=['gcc','-std=c99','-Wall','-Wextra','-Werror','-O1','-g',
             '-fsanitize=undefined','-fno-sanitize-recover=all']
    command += [f'-I{root/"tests/power_stubs"}',f'-I{base/"Devices/Inc"}',
                f'-I{base/"Services/Inc"}',f'-I{base/"Config/Inc"}',f'-I{root/"Shared"}']
    command += [str(root/'tests/test_power.c'),str(base/'Devices/Src/ina3221.c'),
                str(base/'Services/Src/power_monitor.c'),'-o',str(executable)]
    subprocess.run(command,check=True)
    subprocess.run([str(executable)],check=True)
