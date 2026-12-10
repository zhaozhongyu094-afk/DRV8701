#!/usr/bin/env python3
"""Exercise the car panel and capture native OLED frames with optional local calibration."""
from pathlib import Path
import subprocess
import tempfile
import argparse
import os

ROOT = Path(__file__).resolve().parents[1]
p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--output',type=Path,default=ROOT/'build'/'ui_snapshots')
args = p.parse_args()
args.output.mkdir(parents=True,exist_ok=True)
includes = ['tests/ui_stubs','DRV8701_F103/App/Inc','DRV8701_F103/BSP/Inc',
            'DRV8701_F103/Services/Inc','DRV8701_F103/Devices/Inc','DRV8701_F103/Config/Inc','Shared']
with tempfile.TemporaryDirectory(prefix='drv-ui-') as tmp:
    command = ['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-format-truncation','-O1',
               '-DOLED_TEST','-fsanitize=address,undefined','-fno-omit-frame-pointer']
    command += ['-I'+str(ROOT/i) for i in includes]
    command += [str(ROOT/f) for f in ['tests/test_ui.c','DRV8701_F103/App/Src/panel.c',
                                    'DRV8701_F103/App/Src/ui.c','DRV8701_F103/Devices/Src/ssd1306.c']]
    # Capture the configured product once. Also compile the menu without the
    # optional wizard; the same navigation/diagnostic assertions must pass.
    profiles = [('configured', [], args.output),
                ('no_wizard', ['-DAPP_ENABLE_CALIBRATION_WIZARD=0'], Path(tmp)/'no_wizard')]
    for name, flags, directory in profiles:
        directory.mkdir(parents=True,exist_ok=True)
        executable = Path(tmp)/('test_ui_'+name)
        print(f'Testing UI profile: {name}', flush=True)
        subprocess.run(command+flags+['-o',str(executable)],check=True)
        subprocess.run([str(executable),str(directory.resolve())],check=True,
                       env={**os.environ,"ASAN_OPTIONS":"detect_leaks=0"})
try:
    from PIL import Image
except ImportError:
    print('Pillow unavailable: native 128x64 PBM snapshots retained.')
else:
    for source in args.output.glob('*.pbm'):
        with Image.open(source) as image:
            assert image.size==(128,64)
            image.convert('1').save(source.with_suffix('.png'))
        source.unlink()
    print(f'Native 128x64 PNG snapshots: {args.output}')
