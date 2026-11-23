#!/usr/bin/env python3
"""Turn mep-insn.in into psp2-mep-insn.h: one C function per instruction plus a
decode table bucketed by major opcode.

The .in syntax and this generator started as mepulator's src/insn.in and
src/generate_insn.py (MIT, Copyright (c) 2018 Ilya Zhuravlev, see
LICENSE.mepulator); the instruction set has since been completed, its encodings
agree with SID's core decoder, and the table is now sorted and bucketed.

    <halfword bit pattern> [<halfword bit pattern>]     ; MSB first, '_' ignored
    [<name> = <letter runs joined by ||>]               ; assembled operands
    <insn name> {
            <C body>
    }
"""

import re
import sys


def halfwords(bits, fixed_only):
    """Fold the MSB-first halfword patterns into one value laid out the way the
    core fetches them: halfword k occupies bits 16*k of the 32-bit word."""
    out = 0
    for k, hw in enumerate(bits):
        hw = hw.replace("_", "")
        digits = "".join(('1' if c in '01' else '0') if fixed_only else
                         (c if c in '01' else '0') for c in hw)
        out |= int(digits, 2) << (16 * k)
    return out


def generate_mask(bits):
    return halfwords(bits, True)


def generate_match(bits):
    return halfwords(bits, False)


def find_bits(s):
    """s is the whole instruction LSB-first; returns [(letter, start, len)]."""
    bit_start = dict()
    bit_end = dict()
    cur = None
    s += '0'  # so a run reaching the end still closes
    for x, c in enumerate(s):
        if cur == c:
            continue
        if cur and cur not in ['0', '1']:
            bit_end[cur] = x
        cur = c
        if cur in bit_start:
            raise Exception("non-continuous bit in {}".format(s))
        if cur not in ['0', '1']:
            bit_start[cur] = x

    return [(bit, bit_start[bit], bit_end[bit] - bit_start[bit]) for bit in bit_start]


def main():
    # --slots: the input describes coprocessor slot words rather than core
    # instructions, so entries carry a leading slot name and the table is not
    # bucketed by major opcode.
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    slots_mode = "--slots" in sys.argv

    with open(args[0], "r") as fin:
        data = fin.read()

    entries = []
    for desc in data.split("\n\n\n"):
        desc = [l for l in desc.split("\n") if l.strip() or l == ""]
        while desc and not desc[0].strip():
            desc = desc[1:]
        if not desc:
            continue
        code = desc[0].split(" ")
        slot = None
        if slots_mode:
            slot, code = code[0], code[1:]
        # skip a file header or any other prose block
        if not code or not all(re.fullmatch(r'[01a-zA-Z_]{4,}', w) for w in code):
            continue

        mask = generate_mask(code)
        match = generate_match(code)

        code = "".join([s[::-1] for s in code]).replace("_", "")
        bits = find_bits(code)
        decode_bits = ""
        for bit, start, sz in sorted(bits, key=lambda b: b[1]):
            decode_bits += "    uint32_t %s = GetBits(insn, %d, %d);\n" % (bit, start, sz)

        x = 0
        get_vars = ""
        for line in desc[1:]:
            x += 1
            if "{" in line:
                break
            line = line.replace(" ", "").replace("_", "")
            var_name, stmt = line.split("=")
            parts = stmt.split("||")[::-1]
            off = 0
            out = []
            for part in parts:
                var = "0b%s" % part if part[0] in ['0', '1'] else part[0]
                out.append("(%s << %d)" % (var, off))
                off += len(part)
            get_vars += "    uint32_t %s = %s;\n" % (var_name, " | ".join(out))

        name = desc[x].split(" {")[0]
        body = ""
        for line in desc[x + 1:]:
            if line == "}":            # an unindented brace closes the body
                break
            body += line + "\n"

        entries.append({
            'slot': slot,
            'name': name,
            'sz': len(code) // 8,
            'mask': mask,
            'match': match,
            'code': "MEP_INSN(%s)\n{\n%s%s%s}\n\n" % (name, decode_bits, get_vars, body),
        })

    names = [e['name'] for e in entries]
    if len(set(names)) != len(names):
        dupes = sorted({n for n in names if names.count(n) > 1})
        raise Exception("duplicate instruction names: %s" % ", ".join(dupes))

    # Every instruction fixes its major opcode (the top four bits of the first
    # halfword, i.e. bits 12..15 of the little-endian fetch), so bucket on it and
    # try the most specific patterns first.
    if not slots_mode:
        for e in entries:
            if (e['mask'] & 0xF000) != 0xF000:
                raise Exception("%s does not fix the major opcode" % e['name'])
            e['major'] = (e['match'] & 0xF000) >> 12
        entries.sort(key=lambda e: (e['major'], -bin(e['mask']).count('1'), e['name']))
    else:
        entries.sort(key=lambda e: (e['slot'], -bin(e['mask']).count('1'), e['name']))

    with open(args[1], "w") as fout:
        fout.write("/* Generated by gen-mep-insn.py from mep-insn.in - do not edit. */\n\n")
        for e in entries:
            fout.write(e['code'])

        if slots_mode:
            fout.write("static const MepSlotInsn mep_ivc2_table[] = {\n")
            for e in entries:
                fout.write("    { MEP_SLOT_%s, 0x%08x, 0x%08x, i_%s, \"%s\" },\n"
                           % (e['slot'], e['mask'], e['match'], e['name'], e['name']))
            fout.write("};\n")
        else:
            fout.write("static const MepInsn mep_insn_table[] = {\n")
            for e in entries:
                fout.write("    { %d, 0x%08x, 0x%08x, i_%s, \"%s\" },\n"
                           % (e['sz'], e['mask'], e['match'], e['name'], e['name']))
            fout.write("};\n\n")

            fout.write("/* first and last table index for each major opcode */\n")
            fout.write("static const uint8_t mep_insn_major[16][2] = {\n")
            for major in range(16):
                idx = [i for i, e in enumerate(entries) if e['major'] == major]
                lo, hi = (idx[0], idx[-1] + 1) if idx else (0, 0)
                fout.write("    { %d, %d },\n" % (lo, hi))
            fout.write("};\n")

    print("%d instructions -> %s" % (len(entries), args[1]))


if __name__ == "__main__":
    main()
