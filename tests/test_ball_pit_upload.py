"""Upload regression with the real candidate ELF and checker, substituting only the ST-LINK."""
import contextlib
import io
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

from elftools.elf.elffile import ELFFile
from test_ball_pit_settings import BLANK, HEADER1, PAGE0, changed, entries, record, store

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from upload_ball_pit import candidate, upload


def check(elf, donor, expect_write, swap=False, bad_backup=False):
    memory = bytearray(donor)
    programmed = []
    calls = []
    real_run = subprocess.run

    def probe(argv, *, cwd=None, check=True):
        if argv[0] != 'fake-openocd':
            return real_run(argv, cwd=cwd, check=check)
        commands = argv[-1].split('; ')
        assert argv[1:-1] == ['-s', 'scripts', '-f', 'interface/stlink.cfg', '-f', 'target/stm32f1x.cfg', '-c']
        assert commands[:2] == ['init', 'reset halt'] and '0x1ffff7e0' in commands[2]
        if calls and swap:
            memory[8] ^= 1
        calls.append(commands)
        for command in commands[3:-1]:
            args = command.split()
            if args[0] == 'dump_image':
                assert args[1:] == ['donor.bin', '0x08000000', '0x40000'] and len(calls) == 1
                (cwd / args[1]).write_bytes(memory[:-2] if bad_backup else memory)
            elif args[0] == 'verify_image':
                data = (cwd / args[1]).read_bytes()
                off = int(args[2], 0) - 0x08000000
                if data != memory[off:off+len(data)]:
                    raise subprocess.CalledProcessError(1, argv)
            elif args[:3] == ['flash', 'write_image', 'erase']:
                assert commands[3] == 'verify_image donor.bin 0x08000000 bin' and len(calls) == 2
                assert args[4:] == ['0x08000000', 'bin']
                data = (cwd / args[3]).read_bytes()
                assert len(data) <= PAGE0
                programmed.append(data)
                memory[:len(data)] = data
            else:
                assert args == ['reset', 'run'], args
        assert commands[-1] == 'shutdown'

    with tempfile.TemporaryDirectory() as tmp, patch('subprocess.run', probe), contextlib.redirect_stdout(io.StringIO()):
        root = Path(tmp)/'backups'
        try:
            upload(elf, 'fake-openocd', 'scripts', root)
        except (ValueError, subprocess.CalledProcessError):
            assert not expect_write
        else:
            assert expect_write and calls[-1][-2] == 'reset run'
            assert 'verify_image' in calls[-1][-3] and '0x08010000' in calls[-1][-3]
        backup, = root.glob('*/donor.bin')
        assert backup.read_bytes() == bytes(donor[:-2] if bad_backup else donor)
        assert programmed == ([bytes(candidate(elf)[0])] if expect_write else [])
        assert memory[PAGE0:] == donor[PAGE0:]


if __name__ == '__main__':
    normal, empty = sys.argv[1:]
    # A loadable segment that would touch the donor settings must fail before opening the probe.
    with tempfile.TemporaryDirectory() as tmp:
        oversized = Path(tmp)/'oversized.elf'
        oversized.write_bytes(Path(normal).read_bytes())
        with oversized.open('r+b') as f:
            elf = ELFFile(f)
            data_segment = max(i for i, s in enumerate(elf.iter_segments())
                               if s['p_type'] == 'PT_LOAD' and s['p_filesz'])
            f.seek(elf['e_phoff'] + data_segment * elf['e_phentsize'] + 12)  # ELF32 p_paddr
            f.write(struct.pack('<I', 0x08000000 + PAGE0))
        try:
            candidate(oversized)
        except ValueError as exc:
            assert 'load range' in str(exc)
        else:
            raise AssertionError('Accepted image overlapping settings')
    saved = store(0, entries(record()))
    check(normal, saved, True)
    check(empty, BLANK, True)
    check(normal, BLANK, False)
    check(empty, saved, False)
    check(empty, changed(BLANK, HEADER1, 0xeeee), False)
    check(normal, saved, False, swap=True)
    check(normal, saved, False, bad_backup=True)
    print('Verified image bounds, backup, readback comparison, preserved sectors and commissioning policies.')
