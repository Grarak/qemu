# Toshiba MeP-c5 interpreter

The core of the Vita's Cmep ("F00D") security processor. QEMU builds one `TARGET_ARCH` per
binary, so this cannot be a CPU target; it is an interpreter device instead, wired up by
`../psp2-cmep.c`.

| File | What |
|---|---|
| `mep-insn.in` | the instruction table: bit pattern, assembled operands, C body |
| `gen-mep-insn.py` | turns that into `mep-insn.h` - one function per instruction plus a decode table bucketed by major opcode |
| `mep-core.c/.h` | fetch, decode, execute, the control bus (INTC), exceptions and interrupts. No QEMU headers, so it also builds standalone |
| `test-mep.c` | standalone driver: loads a flat binary into a stub Cmep address space with a UART and runs it |
| `gen-isa-test.py` | emits a self-checking MeP assembly program; the expected values are computed in Python from the manual, independently of `mep-core.c` |
| `gen-ivc2.py` | turns SID's `mep-cop1-*-decode.cxx` and `-sem.cxx` into `mep-ivc2.h`: the IVC2 coprocessor slot decoder, one function per instruction |
| `mep-ivc2.c`, `mep-ivc2-cop.c.inc` | the IVC2 coprocessor (Venezia's MPEs): SID's queued register writes and its `ivc2_*` helpers, ported to C. GPL, since SID is |
| `test-ivc2.c` | standalone IVC2 checks with hand-computed expectations: `gcc -O2 -Wall -o test-ivc2 test-ivc2.c mep-ivc2.c` |
| `LICENSE.mepulator` | mepulator's MIT licence; the DSL and 88 of the instructions came from it |

Build and run the standalone driver:

    python3 gen-mep-insn.py mep-insn.in mep-insn.h
    gcc -O2 -Wall -Wextra -Wno-unused-parameter -o test-mep mep-core.c mep-ivc2.c test-mep.c

    ./test-mep "$FW_ROOT"/SLB2_dec/secure_kernel.bin 0x800000 --pc 0x800100
    ./test-mep "$FW_ROOT"/SLB2_dec/second_loader.bin 0x800000

`--trace` logs every instruction, `--trace-mmio` every access outside RAM, `--max N` bounds the
run.

## The ISA test

55 self-checking tests over the arithmetic, bit-in-memory, coprocessor, control-bus and
repeat/erepeat instructions. Each computes a value into `$1` and compares it against a constant
that `gen-isa-test.py` worked out in Python from the MeP manual, so a shared misunderstanding
between the test and `mep-core.c` is not possible. Clean output is exactly `END`; a failing test
prints `E<nn>` with its index first.

    python3 gen-isa-test.py isa-test.s
    mep-elf-as -o isa-test.o isa-test.s
    mep-elf-ld -Ttext=0x40000 -o isa-test.elf isa-test.o
    mep-elf-objcopy -O binary isa-test.elf isa-test.bin
    ./test-mep isa-test.bin 0x40000

It caught the one decode bug worth naming: the inherited generator built its mask from the first
halfword only, so `abs`, `min`, `max` and `minu` - which differ only in the second - all decoded
as `abs`. Masks are 32 bits now.

## Adding an instruction

Do not transcribe encodings by hand. SID's `sid/component/cgen-cpu/mep/mep-core1-decode.cxx` has the
mask and match of every instruction; render those into this DSL's bit-pattern syntax.
Then write the body, and check coverage against `mep-elf-objdump` on real code.

## The DSL

    0001_nnnn_mmmm_0100                 <- first halfword, MSB first, '_' ignored
    mul {
            ...C...                     <- closing brace must be unindented
    }

    1100_nnnn_mmmm_0000 iiii_iiii_iiii_iiii
    imm16 = iiii_iiii_iiii_iiii         <- optional: assemble letter runs, high part first
    add3_imm16 {
            GR(n) = GR(m) + SignExt(imm16, 16, 32);
    }

Each letter run becomes a `uint32_t` of that name. A field split across the two halfwords is not
contiguous in the fetched word, so give the halves different letters and join them with `||`
(`disp24 = hhhh_hhhh_hhhh_hhhh||lll_llll||0`). Entries are separated by two blank lines.

Available in a body: `GR(n)`/`GRN(sp)`, `CR(n)`/`CRN(psw)`, `CP(n)` (64-bit), `Load1/2/4/8`,
`Store1/2/4/8`, `BRA(addr)`, `SignExt`, `GetBits`, `SetBit`, `mep_exception`, `mep_cbus_read`,
`mep_cbus_write`, `mep_cdisp10`, `mep_mod`, `LOG`, and `cpu` itself.

The Cmep hardware is described in psp2-lle's `docs/security/cmep.md`.
