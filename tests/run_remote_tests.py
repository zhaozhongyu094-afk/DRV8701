"""Compile and run actual shared protocol / joystick math on the host."""
from pathlib import Path
import subprocess
import tempfile
import os
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    exe=Path(tmp)/'remote_logic'
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-fsanitize=undefined,address','-g',
                    '-I'+str(root/'Shared'),'-I'+str(root/'Handheld_F103/Core/Inc'),
                    str(root/'tests/remote_logic_test.c'),str(root/'Shared/car_protocol_v2.c'),str(root/'Handheld_F103/Core/Src/stick_math.c'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True,env={**os.environ,"ASAN_OPTIONS":"detect_leaks=0"})

    exe=Path(tmp)/'remote_menu'
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-fsanitize=undefined,address','-g',
                    '-I'+str(root/'tests/remote_stubs'),'-I'+str(root/'Shared'),'-I'+str(root/'Handheld_F103/Config/Inc'),'-I'+str(root/'Handheld_F103/Core/Inc'),
                    str(root/'tests/remote_menu_test.c'),str(root/'Shared/car_protocol_v2.c'),str(root/'Handheld_F103/Core/Src/stick_math.c'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True,env={**os.environ,"ASAN_OPTIONS":"detect_leaks=0"})

    exe=Path(tmp)/'remote_keys'
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-fsanitize=undefined,address','-g',
                    '-I'+str(root/'tests/remote_stubs'),'-I'+str(root/'Handheld_F103/Core/Inc'),
                    str(root/'tests/remote_keys_test.c'),str(root/'Handheld_F103/Core/Src/Key.c'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True,env={**os.environ,"ASAN_OPTIONS":"detect_leaks=0"})
