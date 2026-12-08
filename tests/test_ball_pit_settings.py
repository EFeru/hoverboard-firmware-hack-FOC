"""Exercise the actual boot gate, flash reader, UART receiver and final motor outputs in two ARM firmware images."""
import math
import struct
import sys

from elftools.dwarf.dwarf_expr import DWARFExprParser
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_R12, UC_ARM_REG_SP

FLASH, RAM = 0x08000000, 0x20000000
PAGE0, ERASE1, HEADER1, JOURNAL1 = 0x10000, 0x18000, 0x20000, 0x30000
PAGE = 2048
BLANK = b'\xff' * (256 * 1024)
DEFAULTS = (12000, 835)  # 15 A in controller units; floor(2.5 km/h on 254 mm tyres × 16 RPM units)
REGS = (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)


def record(current=6000, speed=80):
    return [0x1002, current, speed, 2, -1000, 0, 1000, 2, -1000, 0, 1000]


def entries(values):
    return list(enumerate(values, 1000))


def store(page, pairs):
    data = bytearray(BLANK)
    struct.pack_into('<H', data, PAGE0 if page == 0 else HEADER1, 0)
    offset = PAGE0 + 4 if page == 0 else JOURNAL1
    for i, (address, value) in enumerate(pairs):
        struct.pack_into('<HH', data, offset + 4*i, value & 0xffff, address)
    return data


def changed(data, offset, value):
    data = bytearray(data)
    struct.pack_into('<H', data, offset, value)
    return data


def fixtures(allow_empty):
    saved = entries(record())
    empty = DEFAULTS if allow_empty else None
    yield 'erased', BLANK, empty
    yield 'formatted empty', store(0, []), empty
    yield 'formatted empty on second page', store(1, []), empty
    yield 'complete', store(0, saved), (6000, 80)
    yield 'tighter current only', store(0, entries(record(2400, 2400))), (2400, DEFAULTS[1])
    yield 'saved 10 RPM ceiling', store(0, entries(record(12000, 160))), (12000, 160)
    yield 'tighter speed only', store(0, entries(record(16000, 64))), (12000, 64)
    yield 'newest complete save', store(0, saved + entries(record(16000, 2400))), DEFAULTS
    # The donor transfers the overflowing field first, copies the other fields, then finishes the save.
    for pivot in (0, 5, 10):
        prefix = [saved[pivot]] + saved[:pivot] + saved[pivot+1:]
        yield f'completed rollover at {pivot}', store(1, prefix + saved[pivot+1:]), (6000, 80)
        if pivot < 10:
            yield f'interrupted save after rollover at {pivot}', store(1, prefix + saved[pivot+1:-1]), None
    yield 'incomplete first save', store(0, saved[:-1]), None
    yield 'incomplete second save', store(0, saved + saved[:4]), None
    yield 'missing field', store(0, saved[:4] + saved[5:]), None
    yield 'torn data before address', store(0, saved + [(0xffff, 0x1002)]), None
    yield 'foreign field', store(0, saved + [(1011, 2)]), None
    yield 'both pages valid', changed(store(0, saved), HEADER1, 0), None
    yield 'interrupted transfer', changed(store(0, saved), HEADER1, 0xeeee), None
    yield 'bad header', changed(BLANK, PAGE0, 0x1234), None
    yield 'trace of erase at wrong address', changed(BLANK, ERASE1+PAGE-2, 0), None
    yield 'dirty last halfword of second header page', changed(BLANK, HEADER1+PAGE-2, 0), None
    yield 'dirty last halfword of second data page', changed(BLANK, JOURNAL1+PAGE-2, 0), None
    yield 'gap then a valid-looking entry', changed(store(0, saved), PAGE0+PAGE-2, 1000), None
    for field, value in [(0, 0x1102), (1, 0), (1, -1), (2, 0), (2, -1), (2, 1),
                         (3, 0x0102), (4, 0), (5, 20), (5, 200), (6, -1000), (7, 1), (8, 0), (9, -200), (10, 0)]:
        row = record()
        row[field] = value
        yield f'invalid field {field} = {value}', store(0, entries(row)), None


class Image:
    def __init__(self, path):
        with open(path, 'rb') as f:
            elf = ELFFile(f)
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
            self.segments = [(s['p_vaddr'], s.data()) for s in elf.iter_segments()
                             if s['p_type'] == 'PT_LOAD' and s['p_filesz']]
            assert all(s['p_paddr'] + s['p_filesz'] <= FLASH + PAGE0 for s in elf.iter_segments()
                       if s['p_type'] == 'PT_LOAD' and s['p_filesz'])
            dwarf = elf.get_dwarf_info()
            self.offsets = {}
            for variable, members in ((b'rtP_Right', ('i_max', 'n_max')), (b'rtY_Right', ('n_mot', 'z_errCode')),
                                      (b'rtDW_Right', ('z_ctrlMod',)), (b'huart2', ('hdmatx',))):
                var = next(d for cu in dwarf.iter_CUs() for d in cu.iter_DIEs()
                           if d.tag == 'DW_TAG_variable' and d.attributes.get('DW_AT_name')
                           and d.attributes['DW_AT_name'].value == variable)
                while var.tag != 'DW_TAG_structure_type':
                    var = var.get_DIE_from_attribute('DW_AT_type')
                for d in var.iter_children():
                    name = d.attributes['DW_AT_name'].value.decode()
                    if name not in members:
                        continue
                    attr = d.attributes['DW_AT_data_member_location']
                    if attr.form.startswith('DW_FORM_block'):
                        op, = DWARFExprParser(dwarf.structs).parse_expr(attr.value)
                        assert op.op_name == 'DW_OP_plus_uconst'
                        self.offsets[name] = op.args[0]
                    else:
                        self.offsets[name] = attr.value

    def cpu(self, data, density=256):
        cpu = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
        cpu.mem_map(FLASH, len(BLANK))
        cpu.mem_map(RAM, 48 * 1024)
        cpu.mem_map(0x40000000, 0x24000)
        cpu.mem_map(0x1ffff000, 0x1000)
        cpu.mem_write(FLASH, bytes(data))
        cpu.mem_write(0x1ffff7e0, struct.pack('<H', density))
        for addr, body in self.segments:
            cpu.mem_write(addr, body)
        return cpu

    def donor_rollover(self):
        cpu = self.cpu(BLANK)
        sym = self.symbols
        # Model only physical NOR halfword programming and page erase. The donor manages its own journal.
        def program(emu, *_):
            addr, value = emu.reg_read(REGS[1]), emu.reg_read(REGS[2]) & 0xffff
            old, = struct.unpack('<H', emu.mem_read(addr, 2))
            assert (old & value) == value
            emu.mem_write(addr, struct.pack('<H', value))
        def erase(emu, *_):
            addr, pages = struct.unpack('<II', emu.mem_read(emu.reg_read(REGS[0]) + 8, 8))
            assert pages == 1 and addr % PAGE == 0
            emu.mem_write(addr, b'\xff' * PAGE)
        for name, effect in (('HAL_FLASH_Program', program), ('HAL_FLASHEx_Erase', erase)):
            addr = sym[name] & ~1
            cpu.mem_write(addr, b'\x00\x20\x70\x47')
            cpu.hook_add(UC_HOOK_CODE, effect, begin=addr, end=addr)
        def write(name, *args):
            cpu.reg_write(UC_ARM_REG_SP, RAM + 0xbff0)
            cpu.reg_write(UC_ARM_REG_LR, FLASH + 0xfff1)
            for reg, value in zip(REGS, args):
                cpu.reg_write(reg, value & 0xffff)
            cpu.emu_start(sym[name] | 1, FLASH + 0xfff0, count=500000)
            assert cpu.reg_read(UC_ARM_REG_PC) == FLASH + 0xfff0 and cpu.reg_read(REGS[0]) == 0
        write('EE_Init')
        for _ in range(46):
            for pair in entries(record(9000, 144)):
                write('EE_WriteVariable', *pair)
        for number, pair in enumerate(entries(record(4500, 96))):
            write('EE_WriteVariable', *pair)
            if number == 5:
                interrupted = bytes(cpu.mem_read(FLASH, len(BLANK)))
        completed = bytes(cpu.mem_read(FLASH, len(BLANK)))
        assert completed[HEADER1:HEADER1+2] == bytes(2) and completed[PAGE0:PAGE0+PAGE] == BLANK[:PAGE]
        return interrupted, completed

    def boot(self, data, expected, density=256, motion=False):
        cpu = self.cpu(data, density)
        sym = self.symbols
        # Substitute only peripheral setup, pin reads, UART DMA startup, sound and delays.
        for name in ('HAL_Init', 'HAL_NVIC_SetPriorityGrouping', 'HAL_NVIC_SetPriority', 'SystemClock_Config',
                     'MX_GPIO_Init', 'MX_TIM_Init', 'MX_ADC1_Init', 'MX_ADC2_Init', 'HAL_GPIO_WritePin',
                     'HAL_GPIO_ReadPin', 'HAL_ADC_Start', 'poweronMelody', 'HAL_Delay', 'beepShort', 'UART2_Init',
                     'HAL_UART_Receive_DMA', 'UART_DisableRxErrors'):
            if name in sym:
                cpu.mem_write(sym[name] & ~1, b'\x00\x20\x70\x47')  # return 0
        # A boot-time erase/format is itself a failure, even if a later boot would appear blank.
        def flash_write(*_):
            raise AssertionError('boot tried to erase or program donor flash')
        for name in ('HAL_FLASHEx_Erase', 'HAL_FLASH_Program'):
            if name in sym:
                cpu.hook_add(UC_HOOK_CODE, flash_write, begin=sym[name] & ~1, end=sym[name] & ~1)
        cpu.mem_write(sym['buzzerTimer'], struct.pack('<I', 1000))
        cpu.reg_write(UC_ARM_REG_SP, RAM + 0xbff0)
        def run(start, end):
            cpu.emu_start(start | 1, end & ~1, count=250000)
            assert cpu.reg_read(UC_ARM_REG_PC) == end & ~1, ('execution stopped early', hex(cpu.reg_read(UC_ARM_REG_PC)), hex(end))
        def call(name, *args):
            context = cpu.context_save()
            cpu.reg_write(UC_ARM_REG_SP, RAM + 0xb000)
            cpu.reg_write(UC_ARM_REG_LR, FLASH + 0xfff1)
            for reg, value in zip(REGS, args):
                cpu.reg_write(reg, value & 0xffffffff)
            run(sym[name], FLASH + 0xfff0)
            cpu.context_restore(context)
        def command(steer, speed, header=0xabcd, corrupt=False):
            raw = struct.pack('<HhhH', header, steer, speed, (header ^ steer ^ speed ^ corrupt) & 0xffff)
            cpu.mem_write(RAM + 0xa000, raw)
            call('usart_process_command', RAM + 0xa000, sym['commandL'], 2)
        def signed_pair(var):
            return struct.unpack('<hh', cpu.mem_read(sym[var], 4))
        run(sym['main'], sym['readCommand'])
        dispatch = cpu.context_save()
        if motion:  # power-up without a valid frame cannot energize either drive
            run(sym['readCommand'], sym['wheel_limits_update'])
            assert not cpu.mem_read(sym['enable'], 1)[0] and not cpu.mem_read(sym['ctrlModReq'], 1)[0]
            cpu.context_restore(dispatch)
        command(0, 0)
        run(sym['readCommand'], sym['wheel_limits_update'])
        assert bool(cpu.mem_read(sym['enable'], 1)[0]) == (expected is not None)
        assert bool(cpu.reg_read(REGS[2])) == (expected is not None)
        assert cpu.reg_read(REGS[3]) == 0 and struct.unpack('<i', cpu.mem_read(cpu.reg_read(UC_ARM_REG_SP), 4))[0] == 0
        if expected is not None:
            for motor in ('rtP_Left', 'rtP_Right'):
                actual = tuple(struct.unpack('<h', cpu.mem_read(sym[motor] + self.offsets[f], 2))[0]
                               for f in ('i_max', 'n_max'))
                assert actual == expected, (motor, actual, expected)
        for value in (0, -1, 1, -1000, 1000):
            for steer, speed in ((value, 0), (0, value)):
                command(steer, speed)
                call('readCommand')
                cmds = signed_pair('input1')[1], signed_pair('input2')[1]
                assert cmds == ((steer, speed) if expected is not None else (0, 0)), cmds
        command(0, 0)
        call('readCommand')
        for steer, speed, header, corrupt in ((1, 0, 0xabce, False), (0, 0, 0xabce, True),
                                              (0, 0, 0xabcf, False), (0, -1001, 0xabcd, False)):
            before = bytes(cpu.mem_read(sym['commandL'], 8))
            cpu.mem_write(sym['timeoutCntSerial_L'], struct.pack('<H', 77))
            command(steer, speed, header, corrupt)
            assert bytes(cpu.mem_read(sym['commandL'], 8)) == before
            assert struct.unpack('<H', cpu.mem_read(sym['timeoutCntSerial_L'], 2))[0] == 77
        command(0, 0, 0xabce)
        assert bytes(cpu.mem_read(sym['commandL'], 8)) == bytes.fromhex('ce ab 00 00 00 00 ce ab')
        command(0, 1000)  # two ISR deliveries before the foreground gets its turn
        call('readCommand')
        assert cpu.mem_read(sym['ballPitHardStop'], 1)[0] == 1
        call('readCommand')
        assert cpu.mem_read(sym['ballPitHardStop'], 1)[0] == 0
        cpu.context_restore(dispatch)
        command(0, 1000)
        run(sym['readCommand'], sym['wheel_limits_update'])
        assert bool(cpu.mem_read(sym['enable'], 1)[0]) == (expected is not None)
        assert cpu.reg_read(REGS[3]) == 0
        assert struct.unpack('<i', cpu.mem_read(cpu.reg_read(UC_ARM_REG_SP), 4))[0] == (1000 if expected else 0)

        if motion:
            # Feed real frames, run the real foreground loop down to the two PWM variables,
            # and decode their targets with the motor model's signed fixed-point conversion.
            gain = expected[1] * 32 // 125
            tick = 0
            def cycle(steer=None, speed=0, header=0xabcd, dt=25):
                nonlocal tick
                tick = (tick + dt) & 0xffffffff
                cpu.context_restore(dispatch)
                cpu.mem_write(sym['uwTick'], struct.pack('<I', tick))
                if steer is not None:
                    command(steer, speed, header)
                run(sym['readCommand'], sym['sideboardLeds'])
                left, right = (struct.unpack('<i', cpu.mem_read(sym[v], 4))[0] for v in ('pwml', 'pwmr'))
                return (left * gain >> 8, -(right * gain >> 8))
            for _ in range(520):
                wheels = cycle(0, 1000)
            assert wheels == (832, 832), wheels
            for _ in range(380):
                wheels = cycle(0, -500)  # full reverse from the ESP32
            assert wheels == (-167, -167), wheels
            for _ in range(160):
                wheels = cycle(0, -250)
            assert wheels == (-83, -83), wheels
            for _ in range(200):
                wheels = cycle(1000, 0)
            assert wheels[0] == -wheels[1] and 0 < wheels[0] <= 39, wheels
            for header, bounds in ((0xabcd, (97, 104)), (0xabce, (75, 81))):
                for _ in range(580):
                    wheels = cycle(0, 1000)
                assert wheels == (832, 832)
                for n in range(1, 140):
                    wheels = cycle(0, 0, header)
                    if wheels == (0, 0):
                        break
                assert bounds[0] <= n <= bounds[1], (hex(header), n)

            def mode():
                return cpu.mem_read(sym['ctrlModReq'], 1)[0]

            def release_reported(left_mode, right_mode):
                # Sample the actual outgoing UART frame. The simulated PWM interrupts supply each motor's mode.
                probe = self.cpu(BLANK)
                for reg in (*range(UC_ARM_REG_R0, UC_ARM_REG_R12 + 1), UC_ARM_REG_SP, UC_ARM_REG_LR):
                    probe.reg_write(reg, cpu.reg_read(reg))
                probe.mem_write(RAM, bytes(cpu.mem_read(RAM, 48 * 1024)))
                for side, actual_mode in (('Left', left_mode), ('Right', right_mode)):
                    probe.mem_write(sym['rtDW_' + side] + self.offsets['z_ctrlMod'], bytes([actual_mode]))
                probe.mem_write(sym['huart2'] + self.offsets['hdmatx'], struct.pack('<I', RAM + 0xa800))
                probe.mem_write(RAM + 0xa800, struct.pack('<I', 0x40020000))  # idle DMA channel
                probe.mem_write(sym['main_loop_counter'], bytes(4))
                send = sym['HAL_UART_Transmit_DMA'] & ~1
                probe.emu_start(sym['sideboardLeds'] | 1, send, count=20000)
                assert probe.reg_read(UC_ARM_REG_PC) == send and probe.reg_read(REGS[2]) == 18
                words = struct.unpack('<9H', probe.mem_read(probe.reg_read(REGS[1]), 18))
                checksum = 0
                for word in words:
                    checksum ^= word
                assert words[0] == 0xabcd and checksum == 0
                return bool(words[7] & 0x8000)

            def measured(left, right):
                for side, rpm in (('Left', left), ('Right', right)):
                    cpu.mem_write(sym['rtY_' + side] + self.offsets['n_mot'], struct.pack('<h', rpm))

            def lose_link(steer, speed):
                for _ in range(520):
                    start = cycle(steer, speed)
                command(steer, speed)  # last good frame, just after the foreground ran
                for n in range(160):
                    if n == 80:
                        command(0, 0, 0xabce, corrupt=True)
                    assert cycle(dt=5) == start and mode() == 2
                assert not cpu.mem_read(sym['timeoutFlgSerial'], 1)[0]
                cycle(dt=5)  # 161st service, 805 ms since the last frame
                assert cpu.mem_read(sym['timeoutFlgSerial'], 1)[0]
                assert mode() == 2 and cpu.mem_read(sym['ballPitHardStop'], 1)[0], 'timeout must brake in speed mode'
                assert signed_pair('input1')[1] == signed_pair('input2')[1] == 0
                return start

            measured(52, -52)
            wheels = lose_link(0, 1000)
            metres_per_second_per_q4 = math.pi * 0.254 / (60 * 16)
            distance = 0.805 * wheels[0] * metres_per_second_per_q4
            for n in range(1, 420):
                previous = wheels
                wheels = cycle(dt=5)  # silence throughout the full braking trajectory
                assert mode() == 2 and 0 <= wheels[0] <= previous[0] and wheels[0] == wheels[1]
                distance += 0.005 * (previous[0] + wheels[0]) / 2 * metres_per_second_per_q4
                if wheels == (0, 0):
                    break
            assert 1850 <= n * 5 <= 2000, n  # hard profile; normal would take about 2.5 s
            assert 1.20 < distance < 1.25, distance
            print(f'Last Forward to zero target: {(805 + n * 5) / 1000:.3f} s, {distance:.3f} m commanded')
            # A single slow wheel holds the brake even after a zero target; a brief zero is insufficient.
            measured(0, -3)
            for _ in range(120):
                assert cycle(dt=5) == (0, 0) and mode() == 2
            measured(0, 0)
            for _ in range(80):
                assert cycle(dt=5) == (0, 0) and mode() == 2
            measured(1, 0)
            assert cycle(dt=5) == (0, 0) and mode() == 2
            measured(0, 0)
            for _ in range(100):
                assert cycle(dt=5) == (0, 0) and mode() == 2
            assert not release_reported(0, 0)
            assert cycle(dt=5) == (0, 0) and mode() == 0
            assert not release_reported(0, 2)
            assert not release_reported(2, 0)
            assert release_reported(0, 0), 'missing wheel-board release confirmation'
            cpu.mem_write(sym['rtY_Right'] + self.offsets['z_errCode'], b'\x01')
            assert not release_reported(0, 0)
            cpu.mem_write(sym['rtY_Right'] + self.offsets['z_errCode'], b'\x00')
            measured(4, -4)  # pushing by hand in Freewheel cannot rearm the motor board
            assert cycle(dt=5) == (0, 0) and mode() == 0
            measured(0, 0)

            # A live Forward received during a timed-out pivot must wait for both wheels to stop.
            measured(2, 2)
            start = lose_link(1000, 0)
            assert start[0] == -start[1] and start[0] > 0
            for _ in range(100):
                wheels = cycle(0, 1000)
                assert wheels[0] == -wheels[1] and mode() == 2
            assert wheels == (0, 0)
            measured(0, 0)
            for _ in range(100):
                wheels = cycle(0, 1000)
            assert wheels[0] == wheels[1] and wheels[0] > 0

            # A stop packet followed by silence must finish. Timeout escalates a normal stop in flight.
            for header, time_range in ((0xabce, (1850, 2000)), (0xabcd, (2000, 2500))):
                for _ in range(520):
                    wheels = cycle(0, 1000)
                assert wheels == (832, 832)
                command(0, 0, header)
                for n in range(1, 520):
                    previous = wheels
                    wheels = cycle(dt=5)
                    assert mode() == 2 and wheels[0] == wheels[1] and 0 <= previous[0] - wheels[0] <= 19
                    if n == 161:
                        assert cpu.mem_read(sym['ballPitHardStop'], 1)[0]
                    if wheels == (0, 0):
                        break
                assert time_range[0] <= n * 5 <= time_range[1], (hex(header), n)

            # A motor fault takes precedence even while reverse timeout braking is active.
            for _ in range(120):
                cycle(dt=5)
            assert mode() == 0
            measured(-10, 10)
            assert lose_link(0, -500) == (-167, -167)
            cpu.mem_write(sym['rtY_Right'] + self.offsets['z_errCode'], b'\x01')
            assert cycle(dt=5) == (0, 0) and mode() == 0
            cpu.mem_write(sym['rtY_Right'] + self.offsets['z_errCode'], b'\x00')
            assert cycle(dt=5) == (0, 0) and mode() == 0
        if 'saveConfig' in sym:
            call('saveConfig')
        assert bytes(cpu.mem_read(FLASH+PAGE0, len(BLANK)-PAGE0)) == data[PAGE0:]


if __name__ == '__main__':
    required, blank_allowed, stock = sys.argv[1:]
    interrupted, completed = Image(stock).donor_rollover()
    for path, allow_empty in ((required, False), (blank_allowed, True)):
        image = Image(path)
        cases = list(fixtures(allow_empty))
        cases.extend([('original writer interrupted', interrupted, None),
                      ('original writer completed', completed, (4500, 96))])
        for name, data, expected in cases:
            try:
                for _ in range(2):
                    image.boot(data, expected)
            except Exception as exc:
                raise AssertionError(f'{path}: {name}') from exc
        image.boot(store(0, entries(record())), None, density=128)
        image.boot(store(0, entries(record(12000, 2400))), DEFAULTS, motion=True)
        assert not {'EE_Init', 'EE_WriteVariable', 'HAL_FLASH_Program', 'HAL_FLASHEx_Erase',
                    'updateCurSpdLim', 'adcCalibLim'}.intersection(image.symbols)
        print(f'{len(cases)} storage fixtures passed twice, plus wrong density; empty defaults = {allow_empty}')
