import pyrtl
from dataclasses import dataclass

def mem_async_read32(
    mem: pyrtl.MemBlock,
    addrwidth: int,
    addr: pyrtl.WireVector,
) -> pyrtl.WireVector:
    return pyrtl.concat_list([mem[(addr+i)[0:addrwidth]] for i in range(0, 4)])

def mem_write32(
    mem: pyrtl.MemBlock,
    addrwidth: int,
    we: pyrtl.WireVector,
    addr: pyrtl.WireVector,
    data: pyrtl.WireVector
) -> pyrtl.WireVector:
    for i in range(4):
        mem[(addr + i)[:addrwidth]] <<= pyrtl.MemBlock.EnabledWrite(
            data=data[8*i : 8*i + 8],
            enable=we,
        )

@dataclass
class ControlUnit:
    dpctl_word:        pyrtl.Register   # 10 bit
    ir:                pyrtl.Register   # 32 bit
    pc:                pyrtl.Register   # 32 bit
    carry_flag_in:     pyrtl.WireVector # 1 bit
    carry_flag_out:    pyrtl.WireVector # 1 bit
    overflow_flag_in:  pyrtl.WireVector # 1 bit
    overflow_flag_out: pyrtl.WireVector # 1 bit
    zero_flag:         pyrtl.WireVector # 1 bit
    sign_flag:         pyrtl.WireVector # 1 bit
    hlt_out:           pyrtl.Output     # 1 bit

def make_control_unit(prog: list[int], uprog: list[int]) -> ControlUnit:
    IM_ADDRWIDTH=10
    im = pyrtl.RomBlock(
        name="IM",
        bitwidth=8,
        addrwidth=IM_ADDRWIDTH,
        max_read_ports=4,
        asynchronous=True,
        romdata=prog,
    )
    ucode = pyrtl.RomBlock(
        name="ucode",
        bitwidth=13,
        addrwidth=6,
        asynchronous=True,
        romdata=uprog,
    )

    upc               = pyrtl.Register(name="uPC", bitwidth=6)
    upc_sel           = pyrtl.Register(name="uPC_sel", bitwidth=1)
    pc                = pyrtl.Register(name="PC", bitwidth=32)
    ir                = pyrtl.Register(name="IR", bitwidth=32)
    dpctl_word        = pyrtl.Register(name="DPCTL", bitwidth=10)
    carry_flag        = pyrtl.Register(name="CF", bitwidth=1)
    carry_flag_in     = pyrtl.WireVector(bitwidth=1)
    carry_flag_out    = pyrtl.WireVector(bitwidth=1)
    overflow_flag     = pyrtl.Register(name="VF", bitwidth=1)
    overflow_flag_in  = pyrtl.WireVector(bitwidth=1)
    overflow_flag_out = pyrtl.WireVector(bitwidth=1)
    zero_flag         = pyrtl.WireVector(name="ZF", bitwidth=1)
    sign_flag         = pyrtl.WireVector(name="SF", bitwidth=1)
    hlt_out           = pyrtl.Output(name="halt", bitwidth=1)

    ctl_word         = pyrtl.WireVector(name="ctl", bitwidth=13)
    ctl_carry_set    = pyrtl.WireVector(bitwidth=1)
    ctl_carry_val    = pyrtl.WireVector(bitwidth=1)
    ctl_overflow_set = pyrtl.WireVector(bitwidth=1)
    ctl_overflow_val = pyrtl.WireVector(bitwidth=1)
    ctl_hlt          = pyrtl.WireVector(bitwidth=1)
    ctl_upc_sel      = ctl_word[0:1]
    ctl_pc_sel       = ctl_word[1:3]
    with pyrtl.conditional_assignment:
        with ctl_word[9:13] == 0b1111:
            dpctl_word.next  |= 0
            ctl_hlt          |= ctl_word[3:4]
            ctl_overflow_val |= ctl_word[4:5]
            ctl_overflow_set |= ctl_word[5:6]
            ctl_carry_val    |= ctl_word[6:7]
            ctl_carry_set    |= ctl_word[7:8]
        with pyrtl.otherwise:
            dpctl_word.next  |= ctl_word[3:13]
            ctl_hlt          |= 0
            ctl_overflow_val |= 0
            ctl_overflow_set |= 0
            ctl_carry_val    |= 0
            ctl_carry_set    |= 0
            
    im_out       = mem_async_read32(im, IM_ADDRWIDTH, pc)
    ir.next      <<= im_out
    instr_len    = im_out[6:8]
    instr_opcode = im_out[0:5]

    entry        = pyrtl.concat(instr_opcode, pyrtl.Const(0, bitwidth=1))
    uaddr        = pyrtl.mux(upc_sel, entry, upc)
    upc.next     <<= uaddr + 1
    upc_sel.next <<= ctl_upc_sel
    ctl_word     <<= ucode[uaddr]

    carry_flag_out     <<= carry_flag
    overflow_flag_out  <<= overflow_flag
    carry_flag.next    <<= pyrtl.mux(ctl_carry_set, carry_flag_in, ctl_carry_val)
    overflow_flag.next <<= pyrtl.mux(ctl_overflow_set, overflow_flag_in, ctl_overflow_val)
    hlt_out            <<= ctl_hlt

    br_mask      = ir[0:4]
    br_inv       = ir[4:5]
    flags        = pyrtl.concat(carry_flag, overflow_flag, zero_flag, sign_flag)
    flags_masked = (flags & br_mask) != 0
    branch       = pyrtl.mux(br_inv, flags_masked, ~flags_masked) != 0

    with pyrtl.conditional_assignment:
        with ctl_pc_sel == 0:
            pc.next |= pc
        with ctl_pc_sel == 1:
            pc.next |= pc + instr_len
        with ctl_pc_sel == 2:
            pc.next |= pc + 4
        with ctl_pc_sel == 3:
            pc.next |= pyrtl.mux(branch, pc + 4, im_out)

    return ControlUnit(
        dpctl_word,
        ir,
        pc,
        carry_flag_in,
        carry_flag_out,
        overflow_flag_in,
        overflow_flag_out,
        zero_flag,
        sign_flag,
        hlt_out,
    )

@dataclass
class DataPath:
    dm: pyrtl.MemBlock


def make_data_path(cu: ControlUnit) -> DataPath:
    acc = pyrtl.Register(name="ACC", bitwidth=32)
    tmp = pyrtl.Register(name="TMP", bitwidth=32)

    DM_ADDRWIDTH=10
    dm = pyrtl.MemBlock(
        name="dm",
        bitwidth=8,
        addrwidth=DM_ADDRWIDTH,
        max_read_ports=4,
        max_write_ports=4,
        asynchronous=True,
    )

    def alu(
        a: pyrtl.WireVector,
        b: pyrtl.WireVector,
        op_sel: pyrtl.WireVector,
        carry_in: pyrtl.WireVector,
        carry_out: pyrtl.WireVector,
        overflow_in: pyrtl.WireVector,
        overflow_out: pyrtl.WireVector
    ) -> pyrtl.WireVector:
        def add_sub(a: pyrtl.WireVector, b: pyrtl.WireVector, sub: pyrtl.WireVector):
            rhs = pyrtl.select(sub, truecase=~b, falsecase=b)
            propagate = a ^ rhs
            generate = a & rhs
            carries = [sub]
            for bit in range(len(a)):
                carries.append(generate[bit] | (propagate[bit] & carries[bit]))

            result = propagate ^ pyrtl.concat_list(carries[:-1])
            carry_or_borrow = carries[-1] ^ sub
            overflow = carries[-2] ^ carries[-1]
            return result, carry_or_borrow, overflow

        is_sub = op_sel == 2
        arith_res, arith_c, arith_v = add_sub(a, b, is_sub)

        res = pyrtl.WireVector(bitwidth=32)

        with pyrtl.conditional_assignment:
            with op_sel == 0:
                res          |= b
                carry_out    |= carry_in
                overflow_out |= overflow_in
            with (op_sel == 1) | is_sub:
                res          |= arith_res
                carry_out    |= arith_c
                overflow_out |= arith_v
            with pyrtl.otherwise:
                res          |= 0
                carry_out    |= carry_in
                overflow_out |= overflow_in
        return res

    dpctl_acc_we      = cu.dpctl_word[0:1]
    dpctl_b_sel       = cu.dpctl_word[1:2]
    dpctl_dm_addr_sel = cu.dpctl_word[2:5]
    dpctl_dm_we       = cu.dpctl_word[5:6]
    dpctl_alu_op      = cu.dpctl_word[6:10]
    dpctl_dm_we.name = 'dm_we'

    op16 = cu.ir[8:24].zero_extended(bitwidth=32)
    op32 = cu.ir
    rel8 = cu.pc - 2 + cu.ir[8:16].sign_extended(bitwidth=32)

    dm_addr = pyrtl.mux(dpctl_dm_addr_sel, acc, op32, op16, rel8, tmp, default=0)
    dm_addr.name = 'dm_addr'
    dm_out  = mem_async_read32(dm, DM_ADDRWIDTH, dm_addr)
    mem_write32(dm, DM_ADDRWIDTH, dpctl_dm_we, dm_addr, acc)

    tmp.next <<= dm_out
    b        = pyrtl.mux(dpctl_b_sel, op32, dm_out)
    b.name   = "alu_b"
    alu_res  = alu(
        acc,
        b,
        dpctl_alu_op,
        cu.carry_flag_out,
        cu.carry_flag_in,
        cu.overflow_flag_out,
        cu.overflow_flag_in,
    )
    acc.next     <<= pyrtl.mux(dpctl_acc_we, acc, alu_res)
    cu.zero_flag <<= (acc == 0)
    cu.sign_flag <<= acc[31:32]

    return DataPath(dm)

class UInstr1:
    def __init__(self, label=''):
        self.label = label
        self._pretty = ''
        self._alu_op = 0
        self._dm_we = 0
        self._addr_sel = 0
        self._b_sel = 0
        self._acc_we = 0
        self._pc_sel = 0
        self._upc_sel = 0

    def alu(self, s):
        ALU_OPS = (
            "pass_b",
            "+",
            "-",
            "*",
            "/",
            "%",
            "<<",
            ">>",
            "&",
            "|",
            "^",
            "~"
        )
        self._alu_op = ALU_OPS.index(s)
        self._pretty += f' alu_op={s}({self._alu_op:04b})'
        return self

    def wr_dm(self):
        self._dm_we = 1
        self._pretty += ' dm_we=1'
        return self

    def addr(self, s):
        self._addr_sel = ["acc", "op32", "op16", "rel8", "tmp"].index(s)
        self._pretty += f' addr_sel={s}({self._addr_sel:03b})'
        return self

    def b(self, s):
        self._b_sel = ["op32", "dm"].index(s)
        self._pretty += f' b_sel={s}({self._b_sel:01b})'
        return self

    def wr_acc(self):
        self._acc_we = 1
        self._pretty += f' acc_we=1'
        return self

    def pc(self, s):
        self._pc_sel = ["pc", "pc+len", "pc+4", "branch"].index(s)
        self._pretty += f' pc_sel={s}({self._pc_sel:02b})'
        return self

    def upc(self, s):
        self._upc_sel = ["opcode", "next"].index(s)
        self._pretty += f' upc_sel={s}({self._upc_sel:01b})'
        return self

    def __str__(self) -> str:
        return self._pretty

    def assemble(self) -> int:
        return self._upc_sel \
             | (self._pc_sel << 1) \
             | (self._acc_we << 3) \
             | (self._b_sel << 4) \
             | (self._addr_sel << 5) \
             | (self._dm_we << 8) \
             | (self._alu_op << 9)

class UInstr2:
    def __init__(self, label=''):
        self.label = label
        self._pretty = ''
        self._carry = 0
        self._overflow = 0
        self._hlt = 0
        self._pc_sel = 0
        self._upc_sel = 0

    def carry(self, v):
        self._carry = 0b10 | [0, 1].index(v)
        self._pretty += f' carry={"set" if v else "clear"}({self._carry:02b})'
        return self

    def overflow(self, v):
        self._overflow = 0b10 | [0, 1].index(v)
        self._pretty += f' overflow={"set" if v else "clear"}({self._overflow:02b})'
        return self

    def halt(self):
        self._hlt = 1
        self._pretty += f' hlt=1'
        return self

    def pc(self, s):
        self._pc_sel = ["pc", "pc+len", "pc+4", "branch"].index(s)
        self._pretty += f' pc_sel={s}({self._pc_sel:02b})'
        return self

    def upc(self, s):
        self._upc_sel = ["opcode", "next"].index(s)
        self._pretty += f' upc_sel={s}({self._upc_sel:01b})'
        return self

    def __str__(self) -> str:
        return self._pretty

    def assemble(self) -> int:
        return self._upc_sel \
             | (self._pc_sel << 1) \
             | (self._hlt << 3) \
             | (self._overflow << 4) \
             | (self._carry << 6) \
             | (0b1111 << 9)

uprog = [
    # 0x00 / 0b000000
    UInstr1('halt').upc('next'),
    UInstr2().halt(),

    # 0x02 / 0b000010
    UInstr1('bltz').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x04 / 0b000100
    UInstr1('beqz').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x06 / 0b000110
    UInstr1('load_imm').pc('pc+len').upc('next'),
    UInstr1().b('op32').wr_acc().pc('pc+4'),

    # 0x08 / 0b001000
    UInstr1('bvs').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x0a / 0b001010
    UInstr1('load_addr').pc('pc+len').upc('next'),
    UInstr1().addr('op32').b('dm').wr_acc().pc('pc+4'),

    # 0x0c / 0b001100
    UInstr1('store_addr').pc('pc+len').upc('next'),
    UInstr1().addr('op32').wr_dm().pc('pc+4'),

    # 0x0e / 0b001110
    UInstr1('load_acc').addr('acc').b('dm').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x10 / 0b010000
    UInstr1('bcs').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x12 / 0b010010
    UInstr1('load').addr('rel8').b('dm').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x14 / 0b010100
    UInstr1('store').addr('rel8').wr_dm().pc('pc+len'),
    UInstr1(),

    # 0x16 / 0b010110
    UInstr2('clc').carry(0).pc('pc+len'),
    UInstr1(),

    # 0x18 / 0b011000
    UInstr1('add').addr('op16').b('dm').alu('+').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x1a / 0b011010
    UInstr1('sub').addr('op16').b('dm').alu('-').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x1c / 0b011100
    UInstr2('clv').overflow(0).pc('pc+len'),
    UInstr1(),

    # 0x1e / 0b011110
    UInstr1('mul').addr('op16').b('dm').alu('*').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x20 / 0b100000
    UInstr1('jmp').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x22 / 0b100010
    UInstr1('bgez').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x24 / 0b100100
    UInstr1('bnez').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x26 / 0b100110
    UInstr1('bgtz').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x28 / 0b101000
    UInstr1('bvc').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x2a / 0b101010
    UInstr1('div').addr('op16').b('dm').alu('/').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x2c / 0b101100
    UInstr1('rem').addr('op16').b('dm').alu('%').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x2e / 0b101110
    UInstr1('shiftl').addr('op16').b('dm').alu('<<').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x30 / 0b110000
    UInstr1('bcc').pc('pc+len').upc('next'),
    UInstr1().pc('branch'),

    # 0x32 / 0b110010
    UInstr1('shiftr').addr('op16').b('dm').alu('>>').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x34 / 0b110100
    UInstr1('and').addr('op16').b('dm').alu('&').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x36 / 0b110110
    UInstr1('or').addr('op16').b('dm').alu('|').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x38 / 0b111000
    UInstr1('xor').addr('op16').b('dm').alu('^').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x3a / 0b111010
    UInstr1('not').alu('~').wr_acc().pc('pc+len'),
    UInstr1(),

    # 0x3c / 0b111100
    UInstr1('store_ind').pc('pc+len').upc('next'),
    UInstr1().addr('op32').upc('next'),

    # 0x3e / 0b111110
    UInstr1('store_ind2').addr('tmp').wr_dm().pc('pc+4'),
    UInstr1(),
]

OPCODE_BYTES = {
    'halt': 0x40, 'bltz': 0x41, 'beqz': 0x42, 'load_imm': 0x43,
    'bvs': 0x44, 'load_addr': 0x45, 'store_addr': 0x46, 'load_acc': 0x47,
    'bcs': 0x48, 'load': 0x89, 'store': 0x8a, 'clc': 0x4b,
    'add': 0xcc, 'sub': 0xcd, 'clv': 0x4e, 'mul': 0xcf,
    'jmp': 0x50, 'bgez': 0x51, 'bnez': 0x52, 'bgtz': 0x53,
    'bvc': 0x54, 'div': 0xd5, 'rem': 0xd6, 'shiftl': 0xd7,
    'bcc': 0x58, 'shiftr': 0xd9, 'and': 0xda, 'or': 0xdb,
    'xor': 0xdc, 'not': 0x5d, 'store_ind': 0x5e,
}


class Instr:
    def __init__(self, label=''):
        self.label = label
        self.mnemonic = None
        self.operand = None
        self._bytes = b''

    def _op(self, mnemonic, operand=None, width=0):
        data = b''
        if width:
            signed = width == 1 or (width == 4 and operand < 0)
            try:
                data = operand.to_bytes(width, 'little', signed=signed)
            except OverflowError as exc:
                raise ValueError(f'{mnemonic} operand {operand} does not fit its {width}-byte field') from exc
        self._bytes = bytes([OPCODE_BYTES[mnemonic]]) + data
        self.mnemonic = mnemonic
        self.operand = operand
        return self

    def assemble(self):
        return self._bytes

    def pretty(self, pc):
        encoded = self.assemble().hex(' ')
        text = self.mnemonic
        if self.mnemonic in ('load', 'store'):
            address = (pc + self.operand) & 0xffffffff
            text += f' {self.operand:+d}  (0x{address:08x})'
        elif self.mnemonic == 'load_imm':
            text += f' {self.operand}'
        elif self.operand is not None:
            text += f' 0x{self.operand & 0xffffffff:08x}'
        return f'{pc:08x}  {encoded:14}  {self.label:12}  {text}'

    def load_imm(self, value):
        return self._op('load_imm', value, 4)

    def load(self, displacement):
        return self._op('load', displacement, 1)

    def store(self, displacement):
        return self._op('store', displacement, 1)

    def load_addr(self, address):
        return self._op('load_addr', address, 4)

    def store_addr(self, address):
        return self._op('store_addr', address, 4)

    def store_ind(self, address):
        return self._op('store_ind', address, 4)

    def load_acc(self):
        return self._op('load_acc')

    def add(self, address):
        return self._op('add', address, 2)

    def sub(self, address):
        return self._op('sub', address, 2)

    def mul(self, address):
        return self._op('mul', address, 2)

    def div(self, address):
        return self._op('div', address, 2)

    def rem(self, address):
        return self._op('rem', address, 2)

    def clv(self):
        return self._op('clv')

    def clc(self):
        return self._op('clc')

    def shiftl(self, address):
        return self._op('shiftl', address, 2)

    def shiftr(self, address):
        return self._op('shiftr', address, 2)

    def and_(self, address):
        return self._op('and', address, 2)

    def or_(self, address):
        return self._op('or', address, 2)

    def xor(self, address):
        return self._op('xor', address, 2)

    def not_(self):
        return self._op('not')

    def jmp(self, address):
        return self._op('jmp', address, 4)

    def beqz(self, address):
        return self._op('beqz', address, 4)

    def bnez(self, address):
        return self._op('bnez', address, 4)

    def bgtz(self, address):
        return self._op('bgtz', address, 4)

    def bgez(self, address):
        return self._op('bgez', address, 4)

    def bltz(self, address):
        return self._op('bltz', address, 4)

    def bvs(self, address):
        return self._op('bvs', address, 4)

    def bvc(self, address):
        return self._op('bvc', address, 4)

    def bcs(self, address):
        return self._op('bcs', address, 4)

    def bcc(self, address):
        return self._op('bcc', address, 4)

    def halt(self):
        return self._op('halt')


def assemble_program(program):
    return b''.join(instruction.assemble() for instruction in program)


def format_program(program):
    pc = 0
    lines = []
    for instr in program:
        lines.append(instr.pretty(pc))
        pc = (pc + len(instr.assemble()))
    return '\n'.join(lines)


CURSOR, LENGTH, ONE, CH_SIZE = 0x10, 0x14, 0x18, 0x1c
RESULT_PTR, BYTE_TEST, RESULT, STRING = 0x20, 0x30, 0x80, 0x100


def strlen_data(text=b'cat'):
    words = {ONE: 1, CH_SIZE: 4, RESULT_PTR: RESULT, BYTE_TEST: 0}
    for i, char in enumerate(text + b'\0'):
        words[STRING + 4*i] = char
    return {addr + i: byte for addr, value in words.items()
            for i, byte in enumerate(value.to_bytes(4, 'little'))}


def strlen_program():
    return [
        Instr().load_imm(STRING),
        Instr('strlen').store_addr(CURSOR),
        Instr().load_imm(0),
        Instr().store_addr(LENGTH),
        Instr('loop').load_addr(CURSOR),       # 0x14
        Instr().load_acc(),                    # DM[cursor]
        Instr().store_addr(BYTE_TEST + 3),
        Instr().load_addr(BYTE_TEST),
        Instr().beqz(0x48),
        Instr().load_addr(CURSOR),
        Instr().add(CH_SIZE),
        Instr().store_addr(CURSOR),
        Instr().load_addr(LENGTH),
        Instr().add(ONE),
        Instr().store_addr(LENGTH),
        Instr().jmp(0x14),
        Instr('done').load_addr(LENGTH),       # 0x48
        Instr().store_ind(RESULT_PTR),         # DM[DM[RESULT_PTR]] = length
        Instr().load_addr(RESULT_PTR),
        Instr().load_acc(),                    # ACC = DM[DM[RESULT_PTR]]
        Instr().halt(),
    ]

def run_until_halt(sim, max_cycles=100):
    for cycle in range(1, max_cycles + 1):
        sim.step()
        if sim.inspect("halt"):
            return cycle
    raise TimeoutError(f"CPU did not halt within {max_cycles} cycles")


if __name__ == '__main__':
    for addr, uinstr in enumerate(uprog):
        print(f'{uinstr.label:16} {addr:06b}: {uinstr.assemble():013b} {uinstr}')

    program = strlen_program()
    print(format_program(program))
    image = assemble_program(program).ljust(1024, b'\x00')
    cu = make_control_unit(list(image), [u.assemble() for u in uprog])
    dp = make_data_path(cu)
    sim = pyrtl.Simulation(memory_value_map={dp.dm: strlen_data()})
    cycles = run_until_halt(sim)
    print(f"Halted on cycle {cycles}, ACC = {sim.inspect('ACC')}")
    sim.tracer.print_vcd(file=open('/tmp/acc32.vcd', 'w'))

