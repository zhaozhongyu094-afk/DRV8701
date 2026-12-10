"""Run actual remote sources with hardware and protocol fixtures."""
from pathlib import Path
import subprocess
import tempfile
import os
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    def run(name, sources):
        exe=Path(tmp)/name
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
                        '-fsanitize=undefined,address','-g',
                        '-I'+str(root/'tests/remote_stubs'),'-I'+str(root/'Shared'),
                        '-I'+str(root/'Handheld_F103/Config/Inc'),'-I'+str(root/'Handheld_F103/Core/Inc'),
                        *(str(root/p) for p in sources),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True,env={**os.environ,"ASAN_OPTIONS":"detect_leaks=0"})
    protocol_math=['Shared/car_protocol_v2.c','Handheld_F103/Core/Src/stick_math.c']
    run('remote_logic',['tests/remote_logic_test.c',*protocol_math])
    run('remote_rocker',['tests/remote_rocker_test.c',
        'Handheld_F103/Core/Src/Rocker.c','Handheld_F103/Core/Src/stick_math.c'])
    run('remote_menu',['tests/remote_menu_test.c',*protocol_math])
    run('remote_direct',['tests/remote_simple_test.c',*protocol_math])
    run('remote_keys',['tests/remote_keys_test.c','Handheld_F103/Core/Src/Key.c'])
    run('remote_dashboard',['tests/remote_dashboard_test.c',
        'Handheld_F103/Core/Src/Dashboard.c','Handheld_F103/Core/Src/OLED_Data.c'])
    run('remote_radio',['tests/remote_radio_test.c','Handheld_F103/Core/Src/NRF24L01.c'])
