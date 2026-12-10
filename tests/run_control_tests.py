#!/usr/bin/env python3
"""Compile actual control services with deterministic board/Flash injection stubs."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
base=root/'DRV8701_F103'
with tempfile.TemporaryDirectory(prefix='drv-control-') as d:
    for source,profile in (('test_control', ['-DAPP_ENABLE_CALIBRATION_WIZARD=1']),
                           ('test_quick_control', ['-DAPP_ENABLE_CALIBRATION_WIZARD=0'])):
        binary=Path(d)/source
        command=['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-int-to-pointer-cast','-O1','-g','-fsanitize=undefined','-fno-sanitize-recover=all']
        command += profile
        command += [f'-I{root/"tests/control_stubs"}',f'-I{root/"Shared"}',f'-I{base/"Services/Inc"}',f'-I{base/"BSP/Inc"}',f'-I{base/"Config/Inc"}']
        command += [str(root/'tests'/f'{source}.c')]
        command += [str(base/'Services/Src'/f'{name}.c') for name in ('vehicle_control','motor_control','parameters','wheel_calibration')]
        command += ['-o',str(binary)]
        subprocess.run(command,check=True)
        subprocess.run([str(binary)],check=True)
