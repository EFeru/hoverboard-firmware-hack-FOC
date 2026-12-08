"""Exercise Make profile selection and incremental builds without a programmer."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def check(root):
    root = Path(root).resolve()
    with tempfile.TemporaryDirectory() as tools:
        for name in ('st-flash', 'pio', 'openocd'):
            stub = Path(tools) / name
            stub.write_text(f'#!/bin/sh\necho {name} "$@"\n')
            stub.chmod(0o755)
        env = dict(os.environ, PATH=tools + os.pathsep + os.environ['PATH'])

        def make(profile, *args):
            cmd = ['make', '--no-print-directory', f'VARIANT={profile}', f'BUILD_DIR={root}',
                   'EXTRA_CFLAGS=', 'PYTHON=echo', *args]
            return subprocess.check_output(cmd, env=env, text=True)

        for profile in ('VARIANT_USART', 'BALL_PIT_USART', 'BALL_PIT_USART_EMPTY_DONOR'):
            make(profile, '-s', 'all')
            upload = make(profile, '-s', 'flash').strip()
            if profile == 'VARIANT_USART':
                assert upload == f'st-flash --reset write {root / profile}/hover.bin 0x8000000', upload
            else:
                assert upload == f'tools/upload_ball_pit.py {root / profile}/hover.elf', upload

        no_symbols = Path(tools) / 'unknown-nm'
        no_symbols.write_text('#!/bin/sh\nexit 0\n')
        no_symbols.chmod(0o755)
        unknown = make('VARIANT_USART', '-s', f'PREFIX={tools}/unknown-', 'flash').strip()
        assert unknown == f'tools/upload_ball_pit.py {root}/VARIANT_USART/hover.elf', unknown

        rebuild = make('BALL_PIT_USART', '-n', '-W', 'Inc/wheel_limits.h', 'all')
        assert 'Src/wheel_limits.c' in rebuild and 'Src/main.c' in rebuild and 'hover.elf' in rebuild, rebuild
        assert 'Src/BLDC_controller_data.c' not in rebuild, rebuild
        changed = make('BALL_PIT_USART', '-n', 'EXTRA_CFLAGS=-DBALL_PIT_TRACK_MM=800', 'all')
        assert 'Src/wheel_limits.c' in changed, changed
        # A marker in the actual ELF must also protect a build selected through compiler flags.
        flags = 'EXTRA_CFLAGS=-DBALL_PIT_USART'
        make('VARIANT_USART', '-s', flags, 'all')
        flagged = make('VARIANT_USART', '-s', flags, 'flash').strip()
        assert flagged.startswith(f'tools/upload_ball_pit.py {root}/VARIANT_USART-') and flagged.endswith('/hover.elf'), flagged


if __name__ == '__main__':
    check(sys.argv[1])
    print('Make selects the matching upload path, isolates profiles and rebuilds changed limits.')
