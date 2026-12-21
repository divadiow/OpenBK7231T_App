"""Run the linked Beken init code up to pin selection, with mocked RTOS and I/O."""
import sys
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR

with open(sys.argv[1], 'rb') as f:
    elf = ELFFile(f)
    images = [(s['p_vaddr'], s.data()) for s in elf.iter_segments() if s['p_type'] == 'PT_LOAD']
    syms = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()
            if s['st_info']['type'] == 'STT_FUNC' and s['st_value']}
names = {v & ~1: k for k, v in syms.items()}

def verify(entry, line):
    cpu = Uc(UC_ARCH_ARM, UC_MODE_ARM)
    cpu.mem_map(0, 0x1000000)
    for addr, data in images:
        cpu.mem_write(addr, data)
    cpu.reg_write(UC_ARM_REG_SP, 0xEF0000)
    cpu.reg_write(UC_ARM_REG_LR, 0xF00001)
    seen, pins, calls = [], [], []
    def hook(u, pc, size, _):
        name = names.get(pc, '')
        if not name:
            return
        calls.append(name)
        a, b, c = [u.reg_read(r) for r in (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2)]
        result = 0
        if name == 'spi_ctrl':
            if a == 0xe250007:  # CMD_SPI_SET_LINE_MODE
                seen.append(u.mem_read(b, 1)[0])
                return  # Execute the real NSSMD and mux selection.
            if a == 0xe250008:
                result = 3250000
        elif name == 'sddev_control':
            if b == 0xcaa0002:  # CMD_GPIO_ENABLE_SECOND
                pins.append(u.mem_read(c, 1)[0])
        elif name in ('__wrap_zalloc', 'os_zalloc', 'zalloc', 'pvPortMalloc', '__wrap_malloc', 'malloc', 'os_malloc'):
            result = 0xD00000
        elif name not in ('rtos_init_semaphore', 'rtos_init_mutex', 'peri_busy_count_add',
                          'peri_busy_count_dec', 'bk_gpio_config_mode', 'HLW8112_Init',
                          'HLW8112_InitReg', 'bk_printf', 'os_printf', '__wrap_printf',
                          'global_int_disable', 'global_int_restore'):
            return
        u.reg_write(UC_ARM_REG_R0, result)
        u.reg_write(UC_ARM_REG_PC, u.reg_read(UC_ARM_REG_LR))

    cpu.hook_add(UC_HOOK_CODE, hook)
    try:
        cpu.emu_start(syms[entry], 0xF00000, count=50000)
    finally:
        print(entry, 'line', seen, 'GPIO groups', pins, 'trace', calls[-35:])
    assert seen == [line]
    assert pins == ([18, 19] if line else [17])
    assert (int.from_bytes(cpu.mem_read(0x802700, 4), 'little') >> 17) & 1 == line
    print('PASS', entry, 'P14/P16/P17' if line else 'P14-P17 including CS')

if sys.argv[2] == 'hlw8112':
    verify('HLW8112SPI_Init', 0)
else:
    verify('SPIDMA_Init', 1)
