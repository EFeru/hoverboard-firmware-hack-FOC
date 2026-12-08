"""Guarded ST-LINK upload for BALL_PIT_USART. Preserve a verified full donor readback."""
import os
import shlex
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from elftools.elf.elffile import ELFFile

ROOT = Path(__file__).resolve().parents[1]
FLASH = 0x08000000
SETTINGS = 0x10000


def candidate(path):
    with open(path, 'rb') as f:
        elf = ELFFile(f)
        regions = sorted((s['p_paddr'] - FLASH, s.data()) for s in elf.iter_segments()
                         if s['p_type'] == 'PT_LOAD' and s['p_filesz'])
        if not regions or regions[0][0] != 0:
            raise ValueError('Missing wheel-board vector table')
        image = bytearray()
        for start, data in regions:
            if start < len(image) or start + len(data) > SETTINGS:
                raise ValueError('Firmware load range overlaps donor storage or another segment')
            image.extend(b'\xff' * (start - len(image)))
            image.extend(data)
        symtab = elf.get_section_by_name('.symtab')
        symbols = symtab.get_symbol_by_name('ball_pit_policy') if symtab else None
        if not symbols or len(symbols) != 1:
            raise ValueError('Expected an unstripped BALL_PIT_USART ELF')
        offset = symbols[0]['st_value'] - FLASH
        if not 0 <= offset <= len(image) - 4:
            raise ValueError('Commissioning policy outside candidate image')
        key, allow_empty = struct.unpack_from('<HH', image, offset)
        if allow_empty not in (0, 1):
            raise ValueError('Invalid commissioning policy')
        return image, key, allow_empty


def upload(elf, openocd='openocd', scripts=None, backups=ROOT/'.donor-backups'):
    image, key, allow_empty = candidate(elf)
    backups.mkdir(mode=0o700, exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix='donor-', dir=backups))
    print(f'Donor backup: {backup / "donor.bin"}', flush=True)
    board = [openocd]
    if scripts:
        board.extend(['-s', scripts])
    board.extend(['-f', 'interface/stlink.cfg', '-f', 'target/stm32f1x.cfg'])
    probe = 'init; reset halt; if {[lindex [read_memory 0x1ffff7e0 16 1] 0] != 256} {error {Expected a 256 KiB donor}}; '
    verify_backup = 'verify_image donor.bin 0x08000000 bin; '
    def run_board(commands):
        subprocess.run(board + ['-c', probe + commands + 'shutdown'], cwd=backup, check=True)

    run_board('dump_image donor.bin 0x08000000 0x40000; ' + verify_backup)
    donor = (backup / 'donor.bin').read_bytes()
    if len(donor) != 256 * 1024:
        raise ValueError('Incomplete donor backup')
    with tempfile.TemporaryDirectory(prefix='upload-', dir=backup) as tmp:
        work = Path(tmp)
        checker = work / 'check-settings'
        subprocess.run([*shlex.split(os.environ.get('HOST_CC', 'cc')), '-std=c11', '-I', str(ROOT/'Inc'),
                        str(ROOT/'tools/check_donor_settings.c'), str(ROOT/'Src/ball_pit_settings.c'),
                        '-o', str(checker)], check=True)
        subprocess.run([str(checker), str(backup/'donor.bin'), str(key), str(allow_empty)], check=True)
        (work/'firmware.bin').write_bytes(image)
        (work/'preserved.bin').write_bytes(donor[SETTINGS:])
        # Compare the complete donor readback again before erasing application sectors.
        run_board(verify_backup + f'flash write_image erase {work.name}/firmware.bin 0x08000000 bin; '
                  f'verify_image {work.name}/firmware.bin 0x08000000 bin; '
                  f'verify_image {work.name}/preserved.bin 0x08010000 bin; reset run; ')


if __name__ == '__main__':
    upload(*sys.argv[1:])
