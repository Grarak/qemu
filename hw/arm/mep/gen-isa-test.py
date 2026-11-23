#!/usr/bin/env python3
"""Emit a self-checking MeP assembly program for the interpreter.

Each test leaves a value in $1; the expected value is computed here, in Python,
from the MeP manual's definition of the instruction rather than from the C in
mep-core.c, so the two are independent.  The program prints "E<nn>" for every
test whose result differs and "END" when it is through, so clean output is
exactly "END".

    python3 gen-isa-test.py isa-test.s
    mep-elf-as -o isa-test.o isa-test.s && mep-elf-ld -Ttext=0x40000 -o isa-test.elf isa-test.o
    mep-elf-objcopy -O binary isa-test.elf isa-test.bin
    ./test-mep isa-test.bin 0x40000
"""

import sys

M = 0xFFFFFFFF


def s32(v):
    v &= M
    return v - (1 << 32) if v & 0x80000000 else v


TESTS = []


def test(name, body, expected):
    TESTS.append((name, body.strip("\n"), expected & M))


# --- multiply -------------------------------------------------------------
A, B = 0x12345678, 0x9ABCDEF0
prod_s = s32(A) * s32(B)
prod_u = A * B

test("mul.lo", f"""
    LI $2, {A}
    LI $3, {B}
    mul $2, $3
    ldc $1, $lo
""", prod_s)
test("mul.hi", f"""
    LI $2, {A}
    LI $3, {B}
    mul $2, $3
    ldc $1, $hi
""", (prod_s >> 32) & M)
test("mulu.hi", f"""
    LI $2, {A}
    LI $3, {B}
    mulu $2, $3
    ldc $1, $hi
""", (prod_u >> 32) & M)
test("mulr", f"""
    LI $1, {A}
    LI $3, {B}
    mulr $1, $3
""", prod_s)
test("mulru", f"""
    LI $1, {A}
    LI $3, {B}
    mulru $1, $3
""", prod_u)

# --- divide ---------------------------------------------------------------
N, D = -1000003, 7
q = int(N / D)                      # C truncates toward zero
r = N - q * D
test("div.lo", f"""
    LI $2, {N & M}
    LI $3, {D}
    div $2, $3
    ldc $1, $lo
""", q)
test("div.hi", f"""
    LI $2, {N & M}
    LI $3, {D}
    div $2, $3
    ldc $1, $hi
""", r)
test("div.ovf", """
    LI $2, 0x80000000
    LI $3, 0xFFFFFFFF
    div $2, $3
    ldc $1, $lo
""", 0x80000000)
test("divu.lo", f"""
    LI $2, {0xFFFF0000}
    LI $3, 7
    divu $2, $3
    ldc $1, $lo
""", 0xFFFF0000 // 7)
test("divu.hi", f"""
    LI $2, {0xFFFF0000}
    LI $3, 7
    divu $2, $3
    ldc $1, $hi
""", 0xFFFF0000 % 7)

# --- min/max/abs ----------------------------------------------------------
test("abs", """
    LI $1, 5
    LI $2, 12
    abs $1, $2
""", 7)
test("min", """
    LI $1, 0xFFFFFFFB
    LI $2, 3
    min $1, $2
""", 0xFFFFFFFB)
test("max", """
    LI $1, 0xFFFFFFFB
    LI $2, 3
    max $1, $2
""", 3)
test("minu", """
    LI $1, 0xFFFFFFFB
    LI $2, 3
    minu $1, $2
""", 3)

# --- overflow checks and shift-add ---------------------------------------
test("advck3.yes", """
    LI $2, 0x7FFFFFFF
    LI $3, 1
    advck3 $0, $2, $3
    mov $1, $0
""", 1)
test("advck3.no", """
    LI $2, 0x7FFFFFFE
    LI $3, 1
    advck3 $0, $2, $3
    mov $1, $0
""", 0)
test("sbvck3.yes", """
    LI $2, 0x80000000
    LI $3, 1
    sbvck3 $0, $2, $3
    mov $1, $0
""", 1)
test("sl1ad3", """
    LI $2, 0x11112222
    LI $3, 0x00000005
    sl1ad3 $0, $2, $3
    mov $1, $0
""", (0x11112222 * 2 + 5) & M)
test("sl2ad3", """
    LI $2, 0x11112222
    LI $3, 0x00000005
    sl2ad3 $0, $2, $3
    mov $1, $0
""", (0x11112222 * 4 + 5) & M)

# --- saturating, clip, leading zeros, average, multiply-accumulate --------
test("sadd.ovf", """
    LI $1, 0x7FFFFFFF
    LI $2, 0x00000010
    sadd $1, $2
""", 0x7FFFFFFF)
test("sadd.plain", """
    LI $1, 0x00001000
    LI $2, 0x00000010
    sadd $1, $2
""", 0x1010)
test("saddu.ovf", """
    LI $1, 0xFFFFFFF0
    LI $2, 0x00000020
    saddu $1, $2
""", 0xFFFFFFFF)
test("ssub.undf", """
    LI $1, 0x80000000
    LI $2, 0x00000010
    ssub $1, $2
""", 0x80000000)
test("ssubu.undf", """
    LI $1, 0x00000010
    LI $2, 0x00000020
    ssubu $1, $2
""", 0)
test("maxu", """
    LI $1, 0xFFFFFFFB
    LI $2, 3
    maxu $1, $2
""", 0xFFFFFFFB)
test("ldz.zero", """
    LI $2, 0
    ldz $1, $2
""", 32)
test("ldz.some", """
    LI $2, 0x00081234
    ldz $1, $2
""", 12)
test("ave", f"""
    LI $1, {0xFFFFFFF9}
    LI $2, 4
    ave $1, $2
""", ((s32(0xFFFFFFF9) + 4 + 1) >> 1) & M)
test("clip", """
    LI $1, 0x00001234
    clip $1, 8
""", 0x7F)
test("clip.neg", f"""
    LI $1, {0xFFFFF000}
    clip $1, 8
""", 0xFFFFFF80)
test("clipu", """
    LI $1, 0x00001234
    clipu $1, 8
""", 0xFF)
test("clipu.neg", f"""
    LI $1, {0xFFFFF000}
    clipu $1, 8
""", 0)
test("maddr", f"""
    LI $2, 0
    stc $2, $hi
    LI $2, 100
    stc $2, $lo
    LI $1, 7
    LI $3, 6
    maddr $1, $3
""", 142)
test("madd.hi", f"""
    LI $2, 0
    stc $2, $hi
    LI $2, 0
    stc $2, $lo
    LI $2, {0x40000000}
    LI $3, 4
    madd $2, $3
    ldc $1, $hi
""", (0x40000000 * 4) >> 32)

# --- fsft / ssarb ---------------------------------------------------------
sar = 12
test("fsft", f"""
    LI $2, {sar}
    stc $2, $sar
    LI $1, 0x12345678
    LI $3, 0xABCDEF01
    fsft $1, $3
""", ((((0x12345678 << 32) | 0xABCDEF01) << sar) >> 32) & M)
# little endian: SAR = 32 - ((disp + rm) & 3) * 8
test("ssarb", """
    LI $3, 0x00000006
    ssarb 1($3)
    ldc $1, $sar
""", 32 - ((1 + 6) & 3) * 8)

# --- extend ---------------------------------------------------------------
test("extb", """
    LI $1, 0x123456F0
    extb $1
""", 0xFFFFFFF0)
test("extub", """
    LI $1, 0x123456F0
    extub $1
""", 0xF0)
test("exth", """
    LI $1, 0x1234F678
    exth $1
""", 0xFFFFF678)
test("extuh", """
    LI $1, 0x1234F678
    extuh $1
""", 0xF678)

# --- shifts and compares --------------------------------------------------
test("sra", """
    LI $1, 0x80000000
    sra $1, 4
""", 0xF8000000)
test("srl", """
    LI $1, 0x80000000
    srl $1, 4
""", 0x08000000)
test("sll3", """
    LI $2, 0x00001234
    sll3 $0, $2, 8
    mov $1, $0
""", 0x00123400)
test("sll.reg", """
    LI $1, 0x00001234
    LI $2, 8
    sll $1, $2
""", 0x00123400)
test("slt3", """
    LI $2, 0xFFFFFFFF
    LI $3, 1
    slt3 $0, $2, $3
    mov $1, $0
""", 1)
test("sltu3", """
    LI $2, 0xFFFFFFFF
    LI $3, 1
    sltu3 $0, $2, $3
    mov $1, $0
""", 0)

# --- memory, bit-in-memory, tas ------------------------------------------
test("sw.lw", """
    LA $2, scratch
    LI $3, 0xDEADBEEF
    sw $3, ($2)
    lw $1, ($2)
""", 0xDEADBEEF)
test("sh.lhu", """
    LA $2, scratch
    LI $3, 0xDEADBEEF
    sh $3, ($2)
    lhu $1, ($2)
""", 0xBEEF)
test("sb.lb", """
    LA $2, scratch
    LI $3, 0x000000EF
    sb $3, ($2)
    lb $1, ($2)
""", 0xFFFFFFEF)
test("bsetm", """
    LA $2, scratch
    LI $3, 0x00000081
    sb $3, ($2)
    bsetm ($2), 1
    lbu $1, ($2)
""", 0x83)
test("bclrm", """
    LA $2, scratch
    LI $3, 0x00000081
    sb $3, ($2)
    bclrm ($2), 7
    lbu $1, ($2)
""", 0x01)
test("bnotm", """
    LA $2, scratch
    LI $3, 0x00000081
    sb $3, ($2)
    bnotm ($2), 0
    lbu $1, ($2)
""", 0x80)
test("btstm", """
    LA $2, scratch
    LI $3, 0x00000081
    sb $3, ($2)
    btstm $0, ($2), 7
    mov $1, $0
""", 0x80)
test("tas.old", """
    LA $2, scratch
    LI $3, 0x00000055
    sb $3, ($2)
    tas $1, ($2)
""", 0x55)
test("tas.new", """
    LA $2, scratch
    LI $3, 0x00000055
    sb $3, ($2)
    tas $4, ($2)
    lbu $1, ($2)
""", 1)

# --- coprocessor data bus registers --------------------------------------
test("swcp.lwcp", """
    LA $2, scratch
    LI $3, 0xCAFEBABE
    sw $3, ($2)
    lwcp $c5, ($2)
    LA $4, scratch8
    swcp $c5, ($4)
    lw $1, ($4)
""", 0xCAFEBABE)
test("lmcp.smcp", """
    LA $2, scratch
    LI $3, 0x11223344
    sw $3, ($2)
    LI $3, 0x55667788
    sw $3, 4($2)
    lmcp $c7, ($2)
    LA $4, scratch8
    smcp $c7, ($4)
    lw $1, 4($4)
""", 0x55667788)
test("lwcpi.post", """
    LA $2, scratch
    lwcpi $c3, ($2+)
    mov $1, $2
    LA $3, scratch
    sub $1, $3
""", 4)
test("lmcpi.post", """
    LA $2, scratch
    lmcpi $c3, ($2+)
    mov $1, $2
    LA $3, scratch
    sub $1, $3
""", 8)
test("swcp.disp16", """
    LA $2, scratch
    LI $3, 0x0BADF00D
    sw $3, ($2)
    lwcp $c2, ($2)
    LA $4, scratch8
    add3 $4, $4, -16
    swcp $c2, 16($4)
    LA $5, scratch8
    lw $1, ($5)
""", 0x0BADF00D)

# --- control bus (the on-core interrupt controller) ----------------------
test("stcb.ldcb", """
    LI $1, 0x0000BEEF
    stcb $1, 0x2
    LI $1, 0
    ldcb $1, 0x2
""", 0x0000BEEF)
test("stcb.ldcb.reg", """
    LI $2, 3
    LI $1, 0x00001234
    stcb $1, ($2)
    LI $1, 0
    ldcb $1, ($2)
""", 0x00001234)

# --- control flow ---------------------------------------------------------
test("bsr.ret", """
    LI $1, 0
    bsr addfive
""", 5)
test("beqi", """
    LI $1, 1
    LI $2, 3
    beqi $2, 3, 1f
    LI $1, 0
1:
""", 1)
test("bnei", """
    LI $1, 1
    LI $2, 3
    bnei $2, 3, 1f
    bra 2f
1:  LI $1, 0
2:
""", 1)
test("bgei", """
    LI $1, 0
    LI $2, 0xFFFFFFFF
    bgei $2, 0, 1f
    LI $1, 1
1:
""", 1)
test("blti", """
    LI $1, 0
    LI $2, 0xFFFFFFFF
    blti $2, 0, 1f
    bra 2f
1:  LI $1, 1
2:
""", 1)
test("jmp.reg", """
    LI $1, 0
    LA $2, 1f
    jmp $2
    LI $1, 9
1:  add3 $1, $1, 1
""", 1)

# --- repeat ---------------------------------------------------------------
test("repeat", """
    LI $1, 0
    LI $2, 4
    repeat $2, 1f
    add3 $1, $1, 3
1:  add3 $1, $1, 10
""", 5 * 13)
test("erepeat", """
    LI $1, 0
    LI $3, 6
    erepeat 1f
    add3 $1, $1, 1
1:  add3 $3, $3, -1
    beqz $3, 2f
    bra 1f
2:
""", 6)


def emit(path):
    with open(path, "w") as f:
        w = f.write
        w("""/* Generated by gen-isa-test.py - do not edit. */

    .macro LI reg, val          /* numeric constant */
    movh \\reg, ((\\val) >> 16) & 0xffff
    or3 \\reg, \\reg, (\\val) & 0xffff
    .endm

    .macro LA reg, sym          /* address of a symbol */
    movh \\reg, %hi(\\sym)
    add3 \\reg, \\reg, %lo(\\sym)
    .endm

    .text
    .global _start
_start:
    LA $sp, stack_top
    LI $gp, 0
    LI $11, 0                   /* failure count */
    LI $10, 0xE2030070          /* UART0 write register */
""")
        for i, (name, body, expected) in enumerate(TESTS):
            w("\n    /* %d: %s */\n" % (i, name))
            for line in body.split("\n"):
                w("    %s\n" % line.strip() if line.strip() else "\n")
            w("    LI $12, 0x%08X\n" % expected)
            w("    beq $1, $12, 8f\n")
            w("    LI $9, %d\n" % i)
            w("    bsr report\n")
            w("8:\n")

        w("""
    LI $1, 'E'
    bsr putc
    LI $1, 'N'
    bsr putc
    LI $1, 'D'
    bsr putc
    LI $1, 10
    bsr putc
    halt

/* $1 = character */
putc:
    sb $1, ($10)
    ret

/* $9 = failing test number; clobbers $1, $2, $9, $lp - called only at top level */
report:
    ldc $1, $lp
    stc $1, $tmp
    add3 $11, $11, 1
    LI $1, 'E'
    bsr putc
    mov $2, $9
    srl $2, 4
    mov $1, $2
    bsr puthex
    mov $1, $9
    bsr puthex
    LI $1, 10
    bsr putc
    ldc $1, $tmp
    stc $1, $lp
    ret

/* low nibble of $1 as a hex digit */
puthex:
    ldc $2, $lp
    stc $2, $sar
    and3 $1, $1, 0xf
    blti $1, 10, 1f
    add3 $1, $1, 'a' - 10
    bra 2f
1:  add3 $1, $1, '0'
2:  sb $1, ($10)
    ldc $2, $sar
    stc $2, $lp
    ret

addfive:
    add3 $1, $1, 5
    ret

    .data
    .align 8
scratch:
    .long 0, 0
scratch8:
    .long 0, 0
    .space 64
stack_bottom:
    .space 4096
stack_top:
    .long 0
""")
    print("%d tests -> %s" % (len(TESTS), path))


if __name__ == "__main__":
    emit(sys.argv[1] if len(sys.argv) > 1 else "isa-test.s")
