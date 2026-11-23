#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Generate mep-ivc2.h, the IVC2 coprocessor slot decoder, from the MeP decoders
of Red Hat's SID simulator (sid/component/cgen-cpu/mep, GPL-2.0-or-later).

    python3 gen-ivc2.py SID/component/cgen-cpu/mep > mep-ivc2.h

Each coprocessor instruction set SID decodes is one slot: cop1_16 is P0S, cop1_32
C3, cop1_48 P0 and cop1_64 P1.  mep-cop1-*-decode.cxx gives an instruction's mask,
match and field extraction, and mep-cop1-*-sem.cxx what it does; nearly all of
that is a call of an ivc2_* helper in mep-ivc2.c, which are ported from SID too.
Slot words are the 32-bit values SID's decoders see: bit 0 is the most significant.
"""

import os
import re
import sys

SLOTS = ((16, 'P0S'), (32, 'C3'), (48, 'P0'), (64, 'P1'))


def balanced(text, start):
    """The index just past the parenthesis or brace opening at text[start]."""
    pairs = {'(': ')', '[': ']', '{': '}'}
    close, depth = pairs[text[start]], 0
    for i in range(start, len(text)):
        if text[i] == text[start]:
            depth += 1
        elif text[i] == close:
            depth -= 1
            if not depth:
                return i + 1
    raise ValueError('unbalanced')


def split_args(text):
    out, depth, cur = [], 0, ''
    for c in text:
        if c in '([':
            depth += 1
        elif c in ')]':
            depth -= 1
        if c == ',' and not depth:
            out.append(cur.strip())
            cur = ''
        else:
            cur += c
    return out + ([cur.strip()] if cur.strip() else [])


class Isa:
    def __init__(self, sid, bits, slot):
        self.bits, self.slot = bits, slot
        self.prefix = 'mepcop1_%d' % bits
        dec = open(os.path.join(sid, 'mep-cop1-%d-decode.cxx' % bits)).read()
        self.sem_text = open(os.path.join(sid, 'mep-cop1-%d-sem.cxx' % bits)).read()
        self.decode = {}        # INSN -> (mask, match, sfmt)
        for mask, match, insn, sfmt in re.findall(
                r'if \(\(entire_insn & (0x[0-9a-f]+)\) == (0x[0-9a-f]+)\)\s*'
                r'\{ itype = MEPCOP1_%d_INSN_(\w+); %s_extract_(sfmt_\w+) ' % (bits, self.prefix), dec):
            entry = (int(mask, 16), int(match, 16), sfmt)
            if self.decode.setdefault(insn, entry) != entry:
                raise ValueError('%s decodes two ways' % insn)
        self.fields = {}        # sfmt -> {FLD name: C expression}
        for m in re.finditer(r'\n%s_extract_(sfmt_\w+) \(%s_scache\* abuf[^{]*\{' % (self.prefix, self.prefix), dec):
            body = dec[m.end():balanced(dec, m.end() - 1)]
            local = {}
            for name, expr in re.findall(r'^\s*(f_\w+) = (.+);$', body, re.M):
                local[name] = self.field_expr(expr, local)
            fld = {}
            for name, expr in re.findall(r'^\s*FLD \((\w+)\) = (.+);$', body, re.M):
                gpr = re.fullmatch(r'& current_cpu->hardware\.h_gpr\[(\w+)\]', expr)
                fld[name] = local[gpr.group(1)] if gpr else local[expr]
            self.fields[m.group(1)] = fld

    @staticmethod
    def field_expr(expr, local):
        expr = re.sub(r'EXTRACT_MSB0_UINT \(insn, 32, (\d+), (\d+)\)', r'field(insn, \1, \2)', expr)
        expr = re.sub(r'EXTRACT_MSB0_SINT \(insn, 32, (\d+), (\d+)\)', r'sfield(insn, \1, \2)', expr)
        return re.sub(r'\bf_\w+', lambda v: local[v.group(0)], expr)

    def functions(self):
        """(label, INSN, sem body) for each instruction, in SID's order."""
        for m in re.finditer(r'// \*{10} ([\w.-]+):[^\n]*\n\nsem_status\n%s_sem_(\w+) \(' % self.prefix, self.sem_text):
            if m.group(1) == 'x-invalid':
                continue
            start = self.sem_text.index('\n{', m.end()) + 1
            yield m.group(1), m.group(2).upper(), self.sem_text[start:balanced(self.sem_text, start)]


class Sem:
    def __init__(self, fields):
        self.fields = fields

    def value(self, x):
        x = x.strip()
        while x.startswith('(') and balanced(x, 0) == len(x):
            x = x[1:-1].strip()
        x = re.sub(r'^\((?:UINT|INT|USI|SI)\) ', '', x)
        m = re.match(r'current_cpu->hardware\.h_cr64\[', x)
        if m and balanced(x, m.end() - 1) == len(x):
            return 'cr(%s)' % self.value(x[m.end():-1])
        m = re.match(r'current_cpu->hardware\.h_ccr_ivc2\[', x)
        if m and balanced(x, m.end() - 1) == len(x):
            return 'ccr(%s)' % self.value(x[m.end():-1])
        m = re.fullmatch(r'\* FLD \((i_\w+)\)', x)
        if m:
            return '(uint64_t)(int64_t)(int32_t)GR(%s)' % self.fields[m.group(1)]
        m = re.fullmatch(r'FLD \((\w+)\)', x)
        if m:
            return self.fields[m.group(1)]
        if x == 'pc':
            return 'pc'
        if re.fullmatch(r'0x[0-9a-fA-F]+|\d+', x):
            return '0x%xULL' % int(x, 0)
        m = re.fullmatch(r'current_cpu->(\w+) \((.*)\)', x, re.S)
        if m:
            args = [self.value(a) for a in split_args(m.group(2))]
            if m.group(1) == 'h_ccr_ivc2_get':
                return 'ccr(%s)' % args[0]
            return '%s(%s)' % (m.group(1), ', '.join(['cpu'] + args))
        m = re.fullmatch(r'([A-Z0-9]+) \((.*)\)', x, re.S)
        if m:
            a = [self.value(v) for v in split_args(m.group(2))]
            op = m.group(1)
            if op == 'ORDI':
                return '(%s | %s)' % (a[0], a[1])
            if op == 'ANDDI':
                return '(%s & %s)' % (a[0], a[1])
            if op == 'SLLDI':
                return '(%s << %s)' % (a[0], a[1])
            if op == 'SRLDI':
                return '((uint64_t)%s >> %s)' % (a[0], a[1])
            if op == 'ZEXTSIDI':
                return '(uint64_t)(uint32_t)%s' % a[0]
            if op == 'MAKEDI':
                return '(((uint64_t)%s << 32) | (uint32_t)%s)' % (a[0], a[1])
            raise ValueError('operation ' + op)
        raise ValueError('expression ' + x)

    def lines(self, body):
        out = []
        for s in re.split(r';\s*\n|\{|\}', body):
            s = ' '.join(s.split())
            if not s or s.startswith(('sem_status', 'return', 'if (UNLIKELY', 'current_cpu->trace_stream',
                                      'current_cpu->done_insn', 'current_cpu->check_option_cp',
                                      '#', 'unsigned long long', 'PCADDR', 'mepcop1_')):
                continue
            s = s.rstrip(';')
            m = re.fullmatch(r'[A-Z]+ opval = (.*)', s)
            if m:
                value = self.value(m.group(1))
                continue
            m = re.fullmatch(r'current_cpu->h_cr64_set \((.*), opval\)', s)
            if m:
                out.append('cw(%s, %s);' % (self.value(m.group(1)), value))
                continue
            m = re.fullmatch(r'current_cpu->h_ccr_ivc2_set \((.*), opval\)', s)
            if m:
                out.append('ccw(%s, %s);' % (self.value(m.group(1)), value))
                continue
            m = re.fullmatch(r'\* FLD \((i_\w+)\) = opval', s) or \
                re.fullmatch(r'current_cpu->hardware\.h_gpr\[FLD \((\w+)\)\] = opval', s)
            if m:
                out.append('GR(%s) = (uint32_t)(%s);' % (self.fields[m.group(1)], value))
                continue
            if s.startswith('current_cpu->ivc2_'):
                out.append('%s;' % self.value(s))
                continue
            raise ValueError('statement ' + s)
        return out


def main():
    sid = sys.argv[1]
    out = ['/*', ' * Generated by gen-ivc2.py from the MeP decoders of Red Hat\'s SID simulator;',
           ' * do not edit.', ' *', ' * SPDX-License-Identifier: GPL-2.0-or-later', ' */', '']
    table, bodies = [], {}
    for bits, slot in SLOTS:
        isa = Isa(sid, bits, slot)
        for label, insn, body in isa.functions():
            mask, match, sfmt = isa.decode[insn]
            name = label.replace('-', '_').replace('.', '_')
            lines = Sem(isa.fields[sfmt]).lines(body)
            if bodies.setdefault(name, lines) != lines:
                name = '%s_%s' % (name, slot)
                if bodies.setdefault(name, lines) != lines:
                    raise ValueError('two bodies for ' + name)
            table.append('    { MEP_SLOT_%s, 0x%08x, 0x%08x, g_%s, "%s" },' % (slot, mask, match, name, label))
    for name, lines in bodies.items():
        out.append('static void g_%s(MepCpu *cpu, uint32_t insn, uint32_t pc)' % name)
        out.append('{')
        out += ['    ' + l for l in lines]
        out.append('}')
        out.append('')
    out.append('static const MepSlotInsn mep_ivc2_table[] = {')
    out += table
    out.append('};')
    print('\n'.join(out))


if __name__ == '__main__':
    main()
