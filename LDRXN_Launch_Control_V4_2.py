#!/usr/bin/env python3
"""Launch Control by LDRXN — ME7.5 fixed-target Launch Control, portable-by-detection, Python 3.10+, standard library.

This variant keeps the LC ignition-retard/cut behavior from Adjustable_LC_Patcher_v2,
but removes all on-car RPM programming logic.

Target RPM and all thresholds live in a fixed FLASH calibration block editable in TunerPro XDF.
There is no 2x brake + 3x clutch sequence, no tachometer sweep, no runtime RPM capture,
and no private RAM allocation for a mutable LC target.

The patch stores a self-description marker in flash. Re-opening a BIN patched by this
version detects the existing LC and allows the flash settings to be changed safely
without stacking a second installation.

LC activation:
- selected input (clutch or brake) active,
- vehicle speed below the configured threshold,
- accelerator position at or above the configured threshold,
- coolant temperature at or above the configured minimum.

Behavior around the fixed target:
- lower ignition-retard window below target,
- upper ignition-retard window above target,
- output cut above target + upper window through the same OEM output-disable overlay
  used by the Adjustable LC integration.

This remains a BENCH build. Supported hook structures are detected dynamically from the
matching ME7Info .ecu and BIN. Unknown variants abort instead of guessing.
"""
from __future__ import annotations

import argparse
import csv
import xml.etree.ElementTree as ET
import hashlib
import json
import math
import os
import re
import shlex
import shutil
import struct
import subprocess
import sys
from dataclasses import dataclass, asdict
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

VERSION = '0.4.2-bench-xdf8-console'
FLASH_BASE = 0x800000
SIZE = 0x100000
MARKER = b'FIXEDLC_STATIC_V4\0'
LEGACY_V3_MARKER = b'FIXEDLC_STATIC_V3\0'
CAL_MAGIC = b'LC4\xA5'
CAL_SIZE = 20
CAL_OFFSETS = {
    'rpm': 4, 'speed': 6, 'accelerator_percent': 8, 'minimum_temperature': 10,
    'lower_window': 12, 'upper_window': 14, 'lower_angle': 16,
    'upper_angle': 17, 'activation_trigger': 18,
}
TRIGGERS = {'Clutch': 0, 'Brake': 1}
LEGACY_MARKERS = (b'FIXEDLC_STATIC_V1\0', b'FIXEDLC_STATIC_V2\0')
META_VERSION = 4
HOOK_ROLES = ('angle', 'cut', 'knock')
CONFIG_FIELDS = ('rpm', 'speed', 'accelerator_percent', 'minimum_temperature', 'lower_window', 'upper_window', 'lower_angle', 'upper_angle')
UC, EQ, NE, ULT, UGE, UGT, ULE = 0, 2, 3, 8, 9, 14, 15


class PatchError(RuntimeError):
    pass


def require(condition, message):
    if not condition:
        raise PatchError(message)


def u16(value):
    require(0 <= value <= 0xFFFF, f'16-bit value out of range: {value}')
    return value.to_bytes(2, 'little')


def align(value, boundary=16):
    return (value + boundary - 1) & -boundary


def far_call(offset):
    require(0 <= offset < SIZE and offset % 2 == 0, 'Invalid CALLS destination')
    addr = FLASH_BASE + offset
    return bytes((0xDA, addr >> 16)) + u16(addr & 0xFFFF)


def far_jump(offset):
    return b'\xFA' + far_call(offset)[1:]


@dataclass(frozen=True)
class Signal:
    name: str
    alias: str
    address: int
    size: int
    mask: int
    unit: str
    signed: int
    inverse: int
    factor: str
    offset: str

    def raw(self, physical, *, signed=False):
        require(self.inverse == 0, f'{self.name}: inverse conversion unsupported')
        a, b = Decimal(self.factor), Decimal(self.offset)
        require(a.is_finite() and b.is_finite() and a > 0,
                f'{self.name}: invalid conversion')
        value = (Decimal(str(physical)) + b) / a  # ME7Logger phys=A*raw-B
        raw = int(value.to_integral_value(rounding=ROUND_HALF_UP))
        bits = self.size * 8
        low, high = (-(1 << (bits - 1)), (1 << (bits - 1)) - 1) if signed else (0, (1 << bits) - 1)
        require(low <= raw <= high, f'{self.name}: {physical} is outside signal range')
        return raw & ((1 << bits) - 1)

    def physical(self, raw):
        if self.signed and raw & (1 << (8 * self.size - 1)):
            raw -= 1 << (8 * self.size)
        return float(Decimal(self.factor) * raw - Decimal(self.offset))


def read_ecu(path):
    text = path.read_text(encoding='latin-1')
    entries, identity = {}, {}
    section = ''
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith((';', '#')):
            continue
        if line.startswith('[') and line.endswith(']'):
            section = line[1:-1].casefold()
            continue
        if section == 'identification' and '=' in line:
            key, value = line.split('=', 1)
            identity[key.strip().casefold()] = value.split(';', 1)[0].strip().strip('{}').strip()
        if section != 'measurements':
            continue
        parts = []
        def protect(m):
            parts.append(m.group(1))
            return f'@@{len(parts)-1}@@'
        protected = re.sub(r'\{([^}]*)\}', protect, line)
        cols = next(csv.reader([protected], skipinitialspace=True))
        cols = [c.strip() for c in cols]
        cols = [parts[int(c[2:-2])] if re.fullmatch(r'@@\d+@@', c) else c for c in cols]
        if len(cols) < 10:
            continue
        try:
            sig = Signal(cols[0], cols[1], int(cols[2], 16), int(cols[3]),
                         int(cols[4], 16), cols[5], int(cols[6]), int(cols[7]),
                         str(Decimal(cols[8])), str(Decimal(cols[9])))
        except (ValueError, ArithmeticError) as exc:
            raise PatchError(f'.ecu line {lineno}: invalid measurement') from exc
        key = sig.name.casefold()
        entries.setdefault(key, []).append(sig)
    require(entries, 'No [Measurements] in .ecu')
    return entries, identity


def resolve(entries, names, *, alias=None, bit=False, sizes=(1, 2)):
    found = []
    for name in names:
        if name.casefold() in entries:
            found = entries[name.casefold()]
            break
    if not found and alias:
        found = [s for group in entries.values() for s in group if s.alias.casefold() == alias.casefold()]
    require(found, f'Missing .ecu signal: {" / ".join(names)}')
    keys = {(s.address, s.size, s.mask, s.signed, s.inverse, s.factor, s.offset) for s in found}
    require(len(keys) == 1, f'Ambiguous .ecu signal {names[0]}')
    s = found[0]
    require(s.size in sizes and 0 <= s.address < FLASH_BASE and
            (s.address & 0xFFFF) + s.size <= 0x10000,
            f'{s.name}: unsupported memory address/width')
    if s.size == 2:
        require(s.address % 2 == 0, f'{s.name}: unaligned WORD')
    if bit:
        require(s.mask > 0 and s.mask < 1 << (8 * s.size) and s.mask & (s.mask - 1) == 0,
                f'{s.name}: a single-bit mask is required')
        require(s.inverse==0 and s.signed==0 and Decimal(s.factor)==1 and Decimal(s.offset)==0,
                f'{s.name}: unsupported bit polarity/conversion')
    else:
        require(s.mask == 0, f'{s.name}: scalar signal must have mask 0')
        require(s.inverse == 0 and Decimal(s.factor).is_finite() and Decimal(s.factor) > 0
                and Decimal(s.offset).is_finite(), f'{s.name}: unsupported conversion')
    return s



def resolve_pedal(entries):
    """Resolve accelerator position like Launch_V2/Setzi: prefer wped, else derive wped=dwped+2."""
    if 'wped' in entries:
        return resolve(entries, ['wped'], sizes=(1, 2))
    if 'dwped' in entries:
        base = resolve(entries, ['dwped'], sizes=(1, 2))
        # Launch_V2 derives wped at dwped + 2. Keep the same 0..100 % byte scaling
        # used by the Setzi-compatible implementation when no explicit wped symbol exists.
        address = base.address + 2
        require(0 <= address < FLASH_BASE and (address & 0xFFFF) + 1 <= 0x10000,
                'Derived wped address is invalid')
        return Signal('wped', 'derived from dwped + 2', address, 1, 0, '%', 0, 0,
                      str(Decimal(100) / Decimal(255)), '0')
    raise PatchError('Missing .ecu signal: wped / dwped')


def signals_from_ecu(entries):
    """Resolve and validate the signals required by fixed FLASH-calibrated LC."""
    require(not any(re.fullmatch(r'zwoutar_\d+',key) and int(key.rsplit('_',1)[1])>=4
                    for key in entries), 'Only the four-cylinder ignition array is supported')
    s = {
        'rpm': resolve(entries, ['nmot_w'], sizes=(2,)),
        'rpm_coarse': resolve(entries, ['nmot'], sizes=(1,)),
        'speed': resolve(entries, ['vfzg', 'vfzg_w', 'vfzroh_w']),
        'pedal': resolve_pedal(entries),
        'temperature': resolve(entries, ['tmot', 'tmotlin', 'tmot_w', 'wtmot_w'],
                               alias='CoolantTemperature', sizes=(1, 2)),
        'clutch': resolve(entries, ['B_kuppl'], alias='CondClutchPedalSwitch', bit=True),
        'brake': resolve(entries, ['B_br'], bit=True),
        'knock': resolve(entries, ['B_kr'], bit=True),
        'angle': resolve(entries, ['zwout'], sizes=(1,)),
    }
    for i in range(4):
        s[f'angle{i}'] = resolve(entries, [f'zwoutar_{i}'], sizes=(1,))
    require(not s['rpm'].signed and not s['speed'].signed and not s['pedal'].signed and
            not s['temperature'].signed,
            'RPM, speed, accelerator position and coolant temperature must be unsigned')
    require((s['brake'].address,s['brake'].mask) != (s['clutch'].address,s['clutch'].mask),
            'Brake and clutch resolve to the same signal')
    for key in ['angle'] + [f'angle{i}' for i in range(4)]:
        a = s[key]
        require(a.signed == 1 and (a.factor, a.offset) == (s['angle'].factor, s['angle'].offset),
                'Ignition outputs must share the same signed BYTE conversion')
    addrs = [s[f'angle{i}'].address for i in range(4)]
    require(addrs == list(range(addrs[0], addrs[0] + 4)), 'Unsupported ignition array layout')
    return s


def check_identity(binary, identity):
    for key in ('hwnumber', 'swnumber', 'partnumber', 'swversion'):
        require(identity.get(key), f'.ecu is missing identification {key}')
    hw,sw=identity['hwnumber'],identity['swnumber']
    require(re.fullmatch(r'\d{10}',hw) and re.fullmatch(r'\d{10}',sw),
            'Unsupported Bosch HW/SW identification format')
    # Bosch stores one HW/SW pair, either contiguous or separated by one NUL.
    hw_bytes, sw_bytes = hw.encode('ascii'), sw.encode('ascii')
    require(hw_bytes + sw_bytes in binary or hw_bytes + b'\x00' + sw_bytes in binary,
            f'.ecu / BIN Bosch HW/SW identity mismatch (expected HW {hw}, SW {sw})')
    pn, version = identity['partnumber'].encode('ascii'), identity['swversion'].encode('ascii')
    positions = [m.start() for m in re.finditer(re.escape(pn), binary)]
    require(any(binary[p + len(pn):p + len(pn) + 64].split(b'\0',1)[0].rstrip().endswith(b' '+version)
                for p in positions),
            '.ecu / BIN SWVersion mismatch near identification record')


def matches(binary, pattern):
    return [m for m in re.finditer(pattern, binary, re.S) if m.start() % 2 == 0]


def unique(items, name):
    require(len(items) == 1, f'{name}: expected one supported match, found {len(items)}')
    return items[0]


def detect_dpp(binary):
    # Full startup sequence. A boot-time DPP0=0 is permitted; runtime DPP0
    # must point into the flash image, not into the internal ROM alias.
    pattern = rb'\xE6\x00(..)\xE6\x01(..)\xE6\x02(..)\xE6\x03(..)'
    candidates = set()
    for m in matches(binary, pattern):
        values = tuple(int.from_bytes(g, 'little') for g in m.groups())
        if values[0] * 0x4000 >= FLASH_BASE and values[3] == 3 and all(x < 1024 for x in values):
            candidates.add(values)
    return unique(sorted(candidates), 'runtime DPP initialization')


def near_address(physical, dpp):
    values = [(i << 14) | (physical & 0x3FFF) for i, page in enumerate(dpp)
              if page == physical >> 14]
    return unique(values, f'near addressing for 0x{physical:06X}')


@dataclass(frozen=True)
class Hook:
    role: str
    offset: int
    original: bytes
    context_start: int
    context: bytes
    kind: str = 'call'


def hook_patch(hook, destination):
    require(hook.kind in ('call', 'jump'), 'Unknown hook transfer type')
    return far_call(destination) if hook.kind == 'call' else far_jump(destination)


def bit_operand(signal):
    a, mask = signal.address, signal.mask
    if signal.size == 1 and a & 1:
        a -= 1
        mask <<= 8
    bit = mask.bit_length() - 1
    if 0xFD00 <= a <= 0xFDFE and a % 2 == 0:
        return (a - 0xFD00) // 2, bit
    require(False, f'{signal.name}: supported bit operation needs a bit in FD00..FDFE')


def reject_existing_reference(binary):
    # Distinctive LC decision sequence from the supplied reference. Addresses
    # remain wildcarded, so a relocated copy is also rejected.
    pattern = (rb'\x9A.\x63.\xD7\x00..\xF3\xF8..\xD7\x00..\x43\xF8..'
               rb'\x9D\x2F\xF2\xF5..\xD7\x00..\xF2\xF4..\x40\x54\x9D\x0B')
    require(not matches(binary,pattern),
            'Existing reference Adjustable LC detected. Use a BIN before LC installation; patches cannot be stacked.')


def detect_hooks(binary, sig, dpp, entries):
    """Locate only the ignition, cut and B_kr hooks needed by fixed-target LC."""
    hooks = []

    arr = re.escape(u16(near_address(sig['angle0'].address, dpp)))
    anglepat = (rb'\xE6\xFC' + arr +
                rb'\xF3\xF8..\x3D\x02\xB4\x0C..\xA9\x8C\xB1\x80\xF7\xF8..\x98\x60\xDB\x00')
    m = unique(matches(binary, anglepat), 'LC ignition output hook')
    p = m.start()
    scalar = re.escape(u16(near_address(sig['angle'].address, dpp)))
    scalarpat = (rb'\xE6\xF4' + scalar +
                 rb'\xF6\xF4..\xE6\xF5..\xF6\xF5..\xA9\xA4\xC0\xA5\xF6\xF5..')
    unique(matches(binary, scalarpat), 'zwout output-pointer registration')
    hooks.append(Hook('angle', p, binary[p:p + 4], m.start(), m.group()))

    helperpat = (rb'\xF0\x4C\xC0\x84\xE0\x15\x4C\x54\x75\xFA(..)'
                 rb'\xF3\xF8\1\x2D\x04\xE7\xFA\x9A\x00\xF7\xFA(..)\xDB\x00'
                 rb'\xF0\x4C\xC0\x84\xE0\x15\x4C\x54\xB1\xA0\x65\xFA\1'
                 rb'\xF3\xF8\1\x3D\x04\xE7\xFA\x65\x00\xF7\xFA\2\xDB\x00')
    helper = unique(matches(binary, helperpat), 'OEM output disable-mask helpers')
    command = helper.group(2)
    cutpat = (rb'\x88\x90\xDA...\xF3\xF8' + re.escape(command) +
              rb'\x47\xF8\x9A\x00\x3D\x05\xE6\xF4\xFF\x00\xF6\xF4(..)'
              rb'\x0D\x02\xF6\x8E\1')
    m = unique(matches(binary, cutpat), 'OEM output disable-command consumer')
    p = m.start() + 6
    hooks.append(Hook('cut', p, binary[p:p + 4], m.start(), m.group()))

    kq,kb = bit_operand(sig['knock'])
    coarse = re.escape(u16(near_address(sig['rpm_coarse'].address,dpp)))
    gatepat = (rb'\xC2\xF4..\x66\xF4\x10\x00\x2D\x02' +
               re.escape(bytes((kb<<4|15,kq,0x0D,1,kb<<4|14,kq,0x9A,kq,9,kb<<4))) +
               rb'\xF3\xF8' + coarse + rb'\xD7\x40(..)\x43\xF8(..)\xFD\x02')
    gate = unique(matches(binary,gatepat), 'B_kr LC branch')
    page,operand=(int.from_bytes(g,'little') for g in gate.groups())
    require(FLASH_BASE <= (page<<14)+(operand&0x3FFF) < FLASH_BASE+len(binary),
            'B_kr threshold is outside flash')
    p=gate.start()+10
    hooks.append(Hook('knock',p,binary[p:p+4],gate.start(),gate.group(),'jump'))

    require(len({h.offset for h in hooks}) == len(hooks), 'Overlapping hooks')
    for h in hooks:
        for p in range(max(0,h.offset-256), min(len(binary)-4,h.offset+256),2):
            op = binary[p]
            target = None
            if op & 15 == 13:
                target = p+2+int.from_bytes(binary[p+1:p+2],'little',signed=True)*2
            elif op in (0x8A,0x9A,0xAA,0xBA):
                target = p+4+int.from_bytes(binary[p+2:p+3],'little',signed=True)*2
            if target == h.offset+2:
                raise PatchError(f'{h.role}: possible branch into overwritten instruction @0x{p:06X}')

    details = {'dpp': list(dpp), 'disable_helpers': helper.start(),
               'disable_mask_operand': int.from_bytes(helper.group(1),'little'),
               'disable_command_operand': int.from_bytes(command,'little'),
               'disable_output_mask_operand': int.from_bytes(m.group(1),'little'),
               'knock_gate':gate.start()+10}
    return hooks, details


@dataclass(frozen=True)
class Config:
    rpm: float = 3500
    speed: float = 3.75
    accelerator_percent: float = 90.0
    minimum_temperature: float = 75.0
    lower_window: float = 100
    upper_window: float = 100
    lower_angle: float = -20.25
    upper_angle: float = -30.0
    activation_trigger: str = 'Clutch'

    def validate(self, sig):
        require(self.activation_trigger in TRIGGERS, 'Activation must be Clutch or Brake')
        require(all(math.isfinite(float(getattr(self,k))) for k in CONFIG_FIELDS),
                'Parameters must be finite')
        require(1000 <= self.rpm <= 8000, 'Fixed LC RPM must be 1000..8000')
        require(0 < self.speed <= 20, 'LC speed threshold must be >0 and <=20 km/h')
        require(0 <= self.accelerator_percent <= 100, 'Accelerator threshold must be 0..100 percent')
        require(0 <= self.minimum_temperature <= 120, 'Minimum coolant temperature must be 0..120 degC')
        require(0 < self.lower_window < self.rpm, 'Invalid lower RPM window')
        require(0 < self.upper_window <= 1000, 'Invalid upper RPM window')
        require(-90 <= self.lower_angle <= 0 and -90 <= self.upper_angle <= 0,
                'Ignition angle must be -90..0 degrees')
        rpm, speed, pedal, temperature, ang = (sig['rpm'], sig['speed'], sig['pedal'],
                                              sig['temperature'], sig['angle'])
        delta = lambda v: int((Decimal(str(v))/Decimal(rpm.factor)).to_integral_value(rounding=ROUND_HALF_UP))
        raw = {
            'target': rpm.raw(self.rpm),
            'speed': speed.raw(self.speed),
            'pedal': pedal.raw(self.accelerator_percent),
            'temperature': temperature.raw(self.minimum_temperature),
            'lower': delta(self.lower_window),
            'upper': delta(self.upper_window),
            'angle_low': ang.raw(self.lower_angle,signed=True),
            'angle_high': ang.raw(self.upper_angle,signed=True),
            'trigger': TRIGGERS[self.activation_trigger],
        }
        require(raw['speed'] > 0 and raw['lower'] > 0 and raw['upper'] > 0,
                'Parameter rounds to zero')
        require(raw['target'] > raw['lower'] and raw['target'] + raw['upper'] <= 0xFFFF,
                'RPM calculation would overflow')
        return raw


def pack_calibration(raw):
    b=bytearray(CAL_SIZE)
    b[:4]=CAL_MAGIC
    for key, val in (("rpm", raw['target']), ("speed",raw['speed']),
                     ("accelerator_percent",raw['pedal']),
                     ("minimum_temperature",raw['temperature']),
                     ("lower_window",raw['lower']), ("upper_window",raw['upper'])):
        struct.pack_into('<H',b,CAL_OFFSETS[key],val)
    b[CAL_OFFSETS['lower_angle']]=raw['angle_low']
    b[CAL_OFFSETS['upper_angle']]=raw['angle_high']
    b[CAL_OFFSETS['activation_trigger']]=raw['trigger']
    b[19]=0xFF
    return bytes(b)


def read_calibration(binary, address, sig):
    require(0 <= address <= len(binary)-CAL_SIZE, 'Invalid calibration address')
    b=binary[address:address+CAL_SIZE]
    require(b[:4]==CAL_MAGIC, 'LC FLASH calibration header missing or corrupted')
    def rd(k): return struct.unpack_from('<H',b,CAL_OFFSETS[k])[0]
    trigger=b[CAL_OFFSETS['activation_trigger']]
    require(trigger in (0,1), 'Invalid activation input in FLASH calibration (must be 0 or 1)')
    ang=sig['angle']
    config=Config(
        rpm=sig['rpm'].physical(rd('rpm')),
        speed=sig['speed'].physical(rd('speed')),
        accelerator_percent=sig['pedal'].physical(rd('accelerator_percent')),
        minimum_temperature=sig['temperature'].physical(rd('minimum_temperature')),
        lower_window=float(Decimal(rd('lower_window'))*Decimal(sig['rpm'].factor)),
        upper_window=float(Decimal(rd('upper_window'))*Decimal(sig['rpm'].factor)),
        lower_angle=ang.physical(b[CAL_OFFSETS['lower_angle']]),
        upper_angle=ang.physical(b[CAL_OFFSETS['upper_angle']]),
        activation_trigger='Clutch' if trigger==0 else 'Brake',
    )
    require(pack_calibration(config.validate(sig))==bytes(b[:19])+b'\xFF',
            'Invalid or out-of-range calibration bytes; check the XDF edits')
    return config


class Assembler:
    """Small C166 emitter; all jumps stay in one 64 KiB code segment."""
    def __init__(self, base):
        self.base, self.code, self.labels, self.fixups = base, bytearray(), {}, []

    def emit(self, *parts):
        for x in parts:
            self.code.extend(bytes((x,)) if isinstance(x,int) else x)

    def label(self, name):
        require(name not in self.labels, f'Duplicate label {name}')
        self.labels[name] = len(self.code)

    def jump(self, cc, target):
        pos=len(self.code)
        self.emit(0xEA,cc<<4,b'\0\0')
        self.fixups.append((pos+2,target))

    def imm(self, reg, value):
        self.emit(0xE6,0xF0+reg,u16(value))

    def cmp(self, reg, value):
        self.emit(0x46,0xF0+reg,u16(value))

    def alu_imm(self, opcode, reg, value):
        self.emit(opcode,0xF0+reg,u16(value))

    def mem(self, opcode, register, address):
        self.emit(0xD7,0x00,u16(address>>16))  # EXTS #segment,#1
        self.emit(opcode,register,u16(address&0xFFFF))

    def load(self, reg, address, size=2):
        self.mem(0xF2 if size==2 else 0xC2,0xF0+reg,address)

    def store(self, address, reg=4, size=2):
        require(reg <= 7 or size==2, 'Byte store requires RL0..RL7')
        self.mem(0xF6 if size==2 else 0xF7,0xF0+reg if size==2 else 0xF0+reg*2,address)

    def setmem(self, address, value):
        self.imm(4,value)
        self.store(address)

    def signal(self, reg, sig):
        # MOVB to RLx does not clear RHx. Zero the WORD first for all BYTE signals,
        # otherwise the 16-bit comparisons can be corrupted by stale upper bytes.
        if sig.size == 1:
            self.imm(reg, 0)
        self.load(reg,sig.address,sig.size)

    def flash(self, reg, file_offset, *, size=2):
        if size == 1:
            self.imm(reg,0)
        self.load(reg, FLASH_BASE + file_offset, size)

    def reg_alu(self, opcode, dst, src):
        require(0 <= dst <= 15 and 0 <= src <= 15, 'Invalid GPR')
        self.emit(opcode, (dst << 4) | src)

    def bit_test(self, sig, *, clear=None, set_=None):
        self.signal(4,sig)
        self.alu_imm(0x66,4,sig.mask)
        if clear is not None:
            self.jump(EQ,clear)
        if set_ is not None:
            self.jump(NE,set_)

    def save(self):
        self.emit(0xEC,0x88)  # PUSH PSW, before flag-changing instructions
        for reg in (4,5,6):
            self.emit(0xEC,0xF0+reg)

    def restore(self):
        for reg in (6,5,4):
            self.emit(0xFC,0xF0+reg)
        self.emit(0xFC,0x88)

    def rets(self):
        self.emit(0xDB,0x00)

    def finish(self):
        for pos,label in self.fixups:
            require(label in self.labels,f'Unknown label {label}')
            dest=self.base+self.labels[label]
            require(dest>>16 == self.base>>16, 'Code crosses a 64 KiB segment')
            self.code[pos:pos+2]=u16(dest&0xFFFF)
        require(len(self.code)%2==0,'Odd instruction alignment')
        return bytes(self.code)



def emit_active(a, sig, cal, fail, prefix):
    """Activation from FLASH calibration, including 0=clutch / 1=brake."""
    a.flash(4,cal+CAL_OFFSETS['activation_trigger'],size=1)
    a.cmp(4,0); a.jump(EQ,prefix+'_clutch')
    a.cmp(4,1); a.jump(NE,fail)  # invalid selector must NOT activate LC
    a.bit_test(sig['brake'],clear=fail)
    a.jump(UC,prefix+'_trigger_ok')
    a.label(prefix+'_clutch')
    a.bit_test(sig['clutch'],clear=fail)
    a.label(prefix+'_trigger_ok')

    for signal_name, offset_key, cc in (
        ('speed','speed',UGE), ('pedal','accelerator_percent',ULT),
        ('temperature','minimum_temperature',ULT)
    ):
        a.flash(5,cal+CAL_OFFSETS[offset_key])
        a.signal(4,sig[signal_name])
        a.reg_alu(0x40,4,5)  # CMP R4,R5
        a.jump(cc,fail)
    a.flash(5,cal+CAL_OFFSETS['rpm'])  # fixed target from FLASH, never RAM


def emit_angle(a,sig,cal,original):
    a.label('angle'); a.save()
    emit_active(a,sig,cal,'angle_exit','angle_gate')
    a.signal(4,sig['rpm']); a.reg_alu(0x40,4,5); a.jump(UGE,'angle_upper')
    a.flash(6,cal+CAL_OFFSETS['lower_window'])
    a.reg_alu(0x20,5,6)  # SUB R5,R6 -> target - lower window
    a.reg_alu(0x40,4,5); a.jump(ULT,'angle_exit')
    a.flash(4,cal+CAL_OFFSETS['lower_angle'],size=1)
    a.jump(UC,'angle_write')
    a.label('angle_upper')
    a.flash(6,cal+CAL_OFFSETS['upper_window'])
    a.reg_alu(0x00,5,6)  # ADD R5,R6 -> target + upper window
    a.signal(4,sig['rpm']); a.reg_alu(0x40,4,5); a.jump(UGE,'angle_exit')
    a.flash(4,cal+CAL_OFFSETS['upper_angle'],size=1)
    a.label('angle_write'); a.cmp(4,0); a.jump(EQ,'angle_exit')
    for key in ['angle0','angle1','angle2','angle3','angle']:
        a.store(sig[key].address,4,1)
    a.label('angle_exit'); a.restore(); a.emit(original); a.rets()


def emit_cut_condition(a,sig,cal,fail,prefix):
    emit_active(a,sig,cal,fail,prefix)
    a.flash(6,cal+CAL_OFFSETS['upper_window'])
    a.reg_alu(0x00,5,6)
    a.signal(4,sig['rpm']); a.reg_alu(0x40,4,5); a.jump(ULT,fail)


def emit_cut(a,sig,cal,original):
    a.label('cut'); a.save()
    emit_cut_condition(a,sig,cal,'cut_stock','cut_gate')
    # Identical OEM output-disable command overlay as Adjustable LC.
    a.restore(); a.emit(0xE7,0xF8,0x9A,0); a.rets()
    a.label('cut_stock'); a.restore(); a.emit(original); a.rets()


def emit_knock(a,sig,cal,hook):
    a.label('knock'); a.save()
    emit_cut_condition(a,sig,cal,'knock_stock','knock_gate')
    a.restore(); a.emit(far_jump(hook.offset+4))
    a.label('knock_stock'); a.restore(); a.emit(hook.original[:2])
    a.emit(far_jump(hook.offset+6))


def code_cave(binary, size):
    for start in (0xA0000,0x70000,0x20000):
        pos=start
        while pos+size <= len(binary):
            p=binary.find(b'\xFF'*size,pos)
            if p < 0: break
            p=align(p)
            if p//0x10000 != (p+size-1)//0x10000:
                pos=align(p,0x10000); continue
            if p+size<=len(binary) and binary[p:p+size]==b'\xFF'*size:
                return p
            pos=p+16
    raise PatchError(f'No aligned code cave of {size} bytes in one 64 KiB segment')



def generate(base,sig,hooks,cal_address):
    a=Assembler(base)
    originals={h.role:h.original for h in hooks}
    emit_angle(a,sig,cal_address,originals['angle'])
    emit_cut(a,sig,cal_address,originals['cut'])
    emit_knock(a,sig,cal_address,next(h for h in hooks if h.role=='knock'))
    return a.finish(),{name:base+a.labels[name] for name in originals}


@dataclass(frozen=True)
class InstalledPatch:
    metadata_offset: int
    metadata_length: int
    code_start: int
    code_length: int
    calibration_address: int
    hooks: tuple
    code_hash: bytes


@dataclass(frozen=True)
class LegacyV3Patch:
    metadata_offset: int
    metadata_length: int
    code_start: int
    code_length: int
    config: Config
    hooks: tuple


def metadata_length():
    return len(MARKER) + 12 + len(HOOK_ROLES)*8 + 16


def pack_metadata(code_start,code,cal_address,hooks):
    by_role={h.role:h for h in hooks}
    require(set(by_role)==set(HOOK_ROLES),'Unexpected LC hooks')
    out=bytearray(MARKER)
    out+=struct.pack('<HIHI',META_VERSION,code_start,len(code),cal_address)
    for role in HOOK_ROLES:
        h=by_role[role]
        require(len(h.original)==4,'Original hook must be 4 bytes')
        out+=struct.pack('<I',h.offset)+h.original
    out+=hashlib.sha256(code).digest()[:16]
    require(len(out)==metadata_length(),'Incorrect metadata size')
    return bytes(out)


def detect_installed_patch(binary):
    positions=[]; pos=0
    while True:
        pos=binary.find(MARKER,pos)
        if pos<0: break
        positions.append(pos);pos+=1
    if not positions:
        return None
    require(len(positions)==1,'Multiple Fixed LC V4 markers detected')
    m=positions[0]
    require(m+metadata_length()<=len(binary),'Truncated Fixed LC metadata')
    cursor=m+len(MARKER)
    ver,start,length,cal=struct.unpack_from('<HIHI',binary,cursor);cursor+=12
    require(ver==META_VERSION,'Unsupported Fixed LC metadata version')
    require(0<=start<cal and 0<length<=cal-start and cal+CAL_SIZE==m,
            'Invalid Fixed LC code/calibration location')
    require(cal==start+align(length),'Unexpected calibration alignment')
    hooks=[]
    for role in HOOK_ROLES:
        hook=struct.unpack_from('<I',binary,cursor)[0];cursor+=4
        orig=bytes(binary[cursor:cursor+4]);cursor+=4
        require(0<=hook<=len(binary)-4,f'{role}: invalid hook offset')
        hooks.append(Hook(role,hook,orig,0,b'','jump' if role=='knock' else 'call'))
    digest=bytes(binary[cursor:cursor+16]);cursor+=16
    require(cursor==m+metadata_length(),'LC metadata parse length mismatch')
    code=bytes(binary[start:start+length])
    require(hashlib.sha256(code).digest()[:16]==digest,'LC code hash mismatch: unsafe BIN')
    require(binary[cal:cal+4]==CAL_MAGIC,'LC calibration header missing')
    return InstalledPatch(m,metadata_length(),start,length,cal,tuple(hooks),digest)


def detect_legacy_v3(binary):
    positions=[];pos=0
    while True:
        pos=binary.find(LEGACY_V3_MARKER,pos)
        if pos<0:break
        positions.append(pos);pos+=1
    if not positions:return None
    require(len(positions)==1,'Multiple V3 markers detected')
    m=positions[0]
    span=len(LEGACY_V3_MARKER)+8+3*8+8*8+8
    require(m+span<=len(binary),'V3 metadata truncated')
    cursor=m+len(LEGACY_V3_MARKER)
    ver,start,length=struct.unpack_from('<HIH',binary,cursor);cursor+=8
    require(ver==3 and 0<=start<m and start+align(length)==m,
            'Invalid V3 metadata/code location')
    hooks=[]
    for role in HOOK_ROLES:
        off=struct.unpack_from('<I',binary,cursor)[0];cursor+=4
        original=bytes(binary[cursor:cursor+4]);cursor+=4
        require(0<=off<=len(binary)-4,'Invalid legacy V3 hook address')
        hooks.append(Hook(role,off,original,0,b'','jump' if role=='knock' else 'call'))
    values={}
    for field in CONFIG_FIELDS:
        values[field]=struct.unpack_from('<d',binary,cursor)[0];cursor+=8
    digest=bytes(binary[cursor:cursor+8]);cursor+=8
    require(hashlib.sha256(binary[start:start+length]).digest()[:8]==digest,
            'Legacy V3 code checksum mismatch; refusing migration')
    require(all(b==0xFF for b in binary[start+length:m]),
            'Legacy V3 code padding not empty; refusing migration')
    for hook in hooks:
        op=binary[hook.offset:hook.offset+4]
        require(op[0]==(0xFA if hook.kind=='jump' else 0xDA),
                'Legacy V3 hook transfer opcode mismatch')
        dest=((op[1]<<16)|(op[3]<<8)|op[2]) & 0xFFFFF
        require(start<=dest<start+length,'Legacy V3 hook target outside code cave')
    return LegacyV3Patch(m,span,start,length,Config(**values),tuple(hooks))


def restore_legacy_v3(binary,patch):
    out=bytearray(binary)
    for h in patch.hooks:
        out[h.offset:h.offset+4]=h.original
    out[patch.code_start:patch.metadata_offset+patch.metadata_length]=b'\xFF'*(patch.metadata_offset+patch.metadata_length-patch.code_start)
    return bytes(out)


def xdf_xml(cal,sig,identity):
    """TunerPro 1.70 XDF constants point to editable raw FLASH calibration."""
    root=ET.Element('XDFFORMAT',{'version':'1.70'})
    h=ET.SubElement(root,'XDFHEADER')
    ET.SubElement(h,'deftitle').text='Launch Control by LDRXN V4.1'
    ET.SubElement(h,'description').text=(
        'Bench-only ECU LC calibration: RPM, speed, accelerator, coolant and ignition windows/angles. '
        'The activation input (clutch or brake) is configured ONLY with Launch Control by LDRXN patcher, not XDF. '
        'Save an edited BIN and correct its checksum again with ME7Sum. '
        'Only for BIN patched by the matching LDRXN V4/V4.1 code.')
    ET.SubElement(h,'author').text='LDRXN'
    ET.SubElement(h,'baseoffset',{'offset':'0','subtract':'0'})
    ET.SubElement(h,'defaults',{'datasizeinbits':'8','sigdigits':'3','outputtype':'1',
                                'signed':'0','lsbfirst':'1'})
    ET.SubElement(h,'region',{'type':'0xFFFFFFFF','startaddress':'0x0',
                              'size':'0x100000','regionflags':'0x0','name':'ME7.5 1MiB BIN'})
    def add(title,desc,key,bits,signed,factor,offset,units,decimals=2):
        entry=ET.SubElement(root,'XDFCONSTANT',{'uniqueid':hex(0x9000+len(root))})
        ET.SubElement(entry,'title').text=title
        ET.SubElement(entry,'description').text=desc
        ET.SubElement(entry,'units').text=units
        ET.SubElement(entry,'decimalpl').text=str(decimals)
        ET.SubElement(entry,'EMBEDDEDDATA',{
            'mmedaddress':f'0x{cal+CAL_OFFSETS[key]:X}',
            'mmedtypeflags':f'0x{(1 if signed else 0) | (2 if bits==16 else 0):02X}',
            'mmedelementsizebits':str(bits),
            'mmedmajorstridebits':'0','mmedminorstridebits':'0'})
        eq='X' + (f'*{factor}' if factor != 1 else '')
        if offset:
            eq+=f'{"-" if offset>0 else "+"}{abs(offset)}'
        ma=ET.SubElement(entry,'MATH',{'equation':eq})
        ET.SubElement(ma,'VAR',{'id':'X'})
    def factor(signal):return Decimal(signal.factor)
    def bias(signal):return Decimal(signal.offset)
    rpm=sig['rpm'];spd=sig['speed'];ped=sig['pedal'];temp=sig['temperature'];ang=sig['angle']
    add('Launch RPM','Fixed target RPM in FLASH. No on-car programming.',
        'rpm',16,False,factor(rpm),bias(rpm),'RPM',0)
    add('Vehicle speed threshold','LC active only BELOW this speed.',
        'speed',16,False,factor(spd),bias(spd),'km/h')
    add('Accelerator threshold','LC requires accelerator >= this value.',
        'accelerator_percent',16,False,factor(ped),bias(ped),'%',2)
    add('Minimum coolant temperature','LC requires coolant >= threshold.',
        'minimum_temperature',16,False,factor(temp),bias(temp),'degC',2)
    add('Lower retard window','Retard starts at target minus lower window.',
        'lower_window',16,False,factor(rpm),Decimal(0),'RPM')
    add('Upper retard window','Cut starts at target plus upper window.',
        'upper_window',16,False,factor(rpm),Decimal(0),'RPM')
    add('Lower ignition angle','Ignition angle in lower RPM window. Signed 8-bit.',
        'lower_angle',8,True,factor(ang),bias(ang),'deg',2)
    add('Upper ignition angle','Ignition angle in upper RPM window. Signed 8-bit.',
        'upper_angle',8,True,factor(ang),bias(ang),'deg',2)
    ET.indent(root,space='  ')
    return ET.tostring(root,encoding='utf-8',xml_declaration=True)


def _report(binary,out,identity,config,raw,sig,hooks,wrappers,cave,reserved,metadata,detected,operation):
    hook_rows=[{'role':h.role,'offset':h.offset,'original':h.original.hex(' '),
                'patched':hook_patch(h,wrappers[h.role]).hex(' '),'kind':h.kind,
                'context_start':h.context_start,'context':h.context.hex(' ')} for h in hooks]
    protected=[[cave,cave+reserved]]+[[h.offset,h.offset+4] for h in hooks]
    return {
        'application':'Launch Control by LDRXN',
        'version':VERSION,
        'operation':operation,
        'status':'BENCH / CHECKSUM REQUIRED',
        'identity':identity,
        'input_sha256':hashlib.sha256(binary).hexdigest(),
        'output_sha256':hashlib.sha256(out).hexdigest(),
        'parameters':asdict(config),
        'raw_parameters':raw,
        'signals':{k:asdict(v) for k,v in sig.items()},
        'detected':detected,
        'code':{'start':cave,'length':len(bytes(out[cave:metadata]).rstrip(b'\xFF')) if metadata>cave else 0,
                'reserved':reserved,'metadata':metadata,'metadata_length':metadata_length(),'wrappers':wrappers, 'calibration_address':metadata-CAL_SIZE},
        'hooks':hook_rows,
        'protected_regions':protected,
        'controls':(
            f"Fixed target {config.rpm:g} RPM; {config.activation_trigger}; accelerator >= {config.accelerator_percent:g}%; "
            f"coolant >= {config.minimum_temperature:g} degC; active below {config.speed:g} km/h"
        ),
        'integration':(
            'Target RPM and all LC thresholds are fixed in FLASH calibration (XDF editable). There is no mutable '
            'target RAM, pedal programming sequence, brake capture or tach sweep. Ignition retard and cut '
            'retain the Adjustable-LC mechanism: zwout/zwoutar retard windows plus the OEM output-disable '
            'command overlay and the same B_kr branch behavior. Accelerator position and minimum coolant '
            'temperature are activation gates only; they do not replace the Adjustable LC cut/retard mechanism.'
        ),
        'validation_limits':[
            'Supported hook structures only, not all ME7.5 software.',
            'The B_kr hook reproduces one reference branch, not a guarantee that all knock paths are inhibited.',
            'No ECU, CAN, hardware-stack timing or vehicle validation by this program. XDF edits require new checksums and revalidation.',
            'NLS from the Setzi/Launch_V2 implementation is not installed by this fixed-target LC patch.'
        ]
    }


def build(binary,entries,identity,config):
    require(len(binary)==SIZE,'Expected a 1 MiB ME7.5 BIN')
    require(MARKER not in binary,'This BIN already contains the V4 LC patch')
    require(not any(marker in binary for marker in LEGACY_MARKERS+(LEGACY_V3_MARKER,)),
            'Other LC marker detected: migrate supported V3 or use a clean BIN')
    reject_existing_reference(binary)
    check_identity(binary,identity)
    sig=signals_from_ecu(entries)
    dpp=detect_dpp(binary)
    raw=config.validate(sig)
    hooks,detected=detect_hooks(binary,sig,dpp,entries)
    dummy_cal=0xE100
    provisional,_=generate(0,sig,hooks,dummy_cal)
    size=align(len(provisional))+CAL_SIZE+metadata_length()
    cave=code_cave(binary,size)
    cal=cave+align(len(provisional))
    code,wrappers=generate(cave,sig,hooks,cal)
    require(len(code)==len(provisional),'Generated code length changed with relocation')
    out=bytearray(binary)
    for hook in hooks:
        require(binary[hook.context_start:hook.context_start+len(hook.context)]==hook.context,
                'Hook context changed')
        require(not (cave<=hook.offset<cave+size),'Code cave overlaps hook')
    out[cave:cave+len(code)]=code
    out[cal:cal+CAL_SIZE]=pack_calibration(raw)
    metadata=cal+CAL_SIZE
    meta=pack_metadata(cave,code,cal,hooks)
    out[metadata:metadata+len(meta)]=meta
    for hook in hooks:
        out[hook.offset:hook.offset+4]=hook_patch(hook,wrappers[hook.role])
    require(len(out)==SIZE,'Output size changed')
    allowed=[(cave,cave+size)]+[(h.offset,h.offset+4) for h in hooks]
    require(all(any(a<=i<b for a,b in allowed) for i,(x,y) in enumerate(zip(binary,out)) if x!=y),
            'Unexpected bytes changed')
    # End-to-end verification on the actual generated bytes.
    inst=detect_installed_patch(bytes(out))
    require(inst is not None and inst.calibration_address==cal,'V4 detection verification failed')
    require(read_calibration(out,cal,sig).activation_trigger==config.activation_trigger,
            'V4 trigger round-trip verification failed')
    detected=dict(detected)
    detected['existing_fixed_lc']=False
    report=_report(binary,out,identity,config,raw,sig,hooks,wrappers,cave,size,metadata,detected,'install')
    report['code']['length']=len(code)
    report['code']['calibration_address']=cal
    report['code']['calibration_size']=CAL_SIZE
    return bytes(out),report


def reconfigure(binary,entries,identity,installed,config):
    require(len(binary)==SIZE,'Expected a 1 MiB ME7.5 BIN')
    check_identity(binary,identity)
    sig=signals_from_ecu(entries)
    prev=read_calibration(binary,installed.calibration_address,sig)
    raw=config.validate(sig)
    hooks=list(installed.hooks)
    code,wrappers=generate(installed.code_start,sig,hooks,installed.calibration_address)
    require(len(code)==installed.code_length,'Installed code length mismatch')
    require(bytes(binary[installed.code_start:installed.code_start+installed.code_length])==code,
            'Installed LC code does not match the generated code for the matching .ecu')
    for hook in hooks:
        require(bytes(binary[hook.offset:hook.offset+4])==hook_patch(hook,wrappers[hook.role]),
                f'{hook.role}: installed hook does not match V4 metadata')
    out=bytearray(binary)
    out[installed.calibration_address:installed.calibration_address+CAL_SIZE]=pack_calibration(raw)
    new=read_calibration(out,installed.calibration_address,sig)
    require(new.activation_trigger==config.activation_trigger,'Trigger mismatch after configuration')
    detected={'existing_fixed_lc':True,'metadata_version':META_VERSION,
              'previous_parameters':asdict(prev)}
    reserved=(installed.metadata_offset+installed.metadata_length)-installed.code_start
    report=_report(binary,out,identity,config,raw,sig,hooks,wrappers,
                   installed.code_start,reserved,installed.metadata_offset,detected,'reconfigure')
    report['code']['length']=installed.code_length
    report['code']['calibration_address']=installed.calibration_address
    report['code']['calibration_size']=CAL_SIZE
    return bytes(out),report


def make_text_report(report):
    rows=[f'Launch Control by LDRXN {VERSION}',report['status'],'',
          'Identity: '+str(report['identity']),
          'Controls: '+report['controls'],'','Signals (.ecu):']
    for role,s in report['signals'].items():
        rows.append(f"  {role:10} {s['name']:18} 0x{s['address']:06X} size={s['size']} mask=0x{s['mask']:04X} factor={s['factor']}")
    rows += ['', 'Hooks (file offsets):']
    for h in report['hooks']:
        dst=report['code']['wrappers'][h['role']]
        rows.append(f"  {h['role']:10} 0x{h['offset']:06X}: {h['original']} -> 0x{dst:06X} ({h['kind']})")
    c=report['code']
    rows += ['',f"Code: 0x{c['start']:06X}..0x{c['start']+c['length']-1:06X}",
             '','Parameters:']
    rows += [f'  {k}: {v}' for k,v in report['parameters'].items()]
    rows += ['','Raw encoded parameters: '+str(report['raw_parameters']),
             '',report['integration'],'','Validation limits:']
    rows += ['  '+x for x in report['validation_limits']]
    rows += ['', 'Input SHA256: '+report['input_sha256'],'Output SHA256: '+report['output_sha256']]
    return '\n'.join(rows)+'\n'


def resolve_ecu_path(binary_path, explicit):
    if explicit:
        return explicit.expanduser().resolve()
    exact=binary_path.with_suffix('.ecu')
    if exact.is_file():return exact
    choices=list(binary_path.parent.glob('*.ecu'))
    require(len(choices)==1,'Specify the matching .ecu using --ecu FILE')
    return choices[0]


def checksum_output_for(patched: Path) -> Path:
    """Create a distinct corrected-file name from the uncorrected patched BIN."""
    return patched.with_name(patched.stem + '_CSOK.bin')


def output_path_for(inp, explicit):
    """Return a collision-free uncorrected BIN path, including its CSOK sibling.

    Reconfiguring test_LC.bin or test_LC_CSOK.bin creates test_LC_2.bin,
    test_LC_2_CSOK.bin, etc. The input file is never replaced.
    """
    if explicit:
        out = explicit.expanduser().resolve()
        require(out.suffix.casefold() == '.bin', 'Output filename must end in .bin')
        require(out != inp, 'Output must differ from input')
        require(out != checksum_output_for(out), 'Output filename collision')
        siblings = (out, checksum_output_for(out), out.with_suffix('.log'), out.with_suffix('.json'), out.with_suffix('.xdf'))
        require(not any(p.exists() for p in siblings),
                'The requested output BIN, CSOK BIN, LOG or JSON already exists')
        require(inp not in siblings, 'Output paths would overwrite the input BIN')
        return out

    name = inp.stem
    match = re.fullmatch(r'(.+)_LC(?:_\d+)?(?:_CSOK)?', name, re.IGNORECASE)
    base = match.group(1) + '_LC' if match else name + '_LC'
    for index in range(1, 100000):
        suffix = '' if index == 1 else f'_{index}'
        patched = inp.with_name(base + suffix + '.bin')
        siblings = (patched, checksum_output_for(patched),
                    patched.with_suffix('.log'), patched.with_suffix('.json'), patched.with_suffix('.xdf'))
        if inp not in siblings and not any(p.exists() for p in siblings):
            return patched
    raise PatchError('Could not find a free output filename')


def run_checksum(tool: Path, src: Path, dst: Path):
    """Run ME7Sum from the BIN directory with *relative* BIN filenames.

    Older Windows ME7Sum builds treat leading '/' as an option prefix, so
    passing /home/user/... is interpreted as -h. Only filenames are passed.
    No checksum file is accepted unless ME7Sum returns 0 and size is correct.
    """
    require(tool.is_file(), f'me7sum executable not found: {tool}')
    require(src.is_file(), f'Patched BIN not found: {src}')
    require(src.parent == dst.parent, 'ME7Sum input and output must be in the same directory')
    require(not dst.exists(), 'ME7Sum output already exists; refusing overwrite')
    if tool.suffix.casefold() == '.exe' and os.name != 'nt':
        wine = shutil.which('wine')
        require(wine is not None, 'Windows me7sum.exe needs Wine on Linux')
        executable = f'./{tool.name}' if tool.parent == src.parent else str(tool)
        cmd = [wine, executable, src.name, dst.name]
    else:
        executable = f'./{tool.name}' if tool.parent == src.parent else str(tool)
        cmd = [executable, src.name, dst.name]
    display_cmd = shlex.join(cmd)
    console_section('Checksum correction')
    console_status('INFO', f'Working directory: {src.parent}')
    console_status('CHECKSUM', display_cmd)
    try:
        result = subprocess.run(cmd, cwd=str(src.parent), capture_output=True,
                                text=True, errors='replace', timeout=90)
    except (OSError, subprocess.TimeoutExpired) as exc:
        dst.unlink(missing_ok=True)
        raise PatchError(f'ME7Sum failed to start: {exc}\nCommand: {display_cmd}') from exc
    log = (result.stdout or '') + (result.stderr or '')
    if result.returncode != 0 or not dst.is_file():
        dst.unlink(missing_ok=True)  # Remove incomplete/invalid corrected files.
        raise PatchError(
            f'ME7Sum failed (exit={result.returncode}).\n'
            f'Command: {display_cmd}\nME7Sum output:\n{log[-5000:]}'
        )
    checked = dst.read_bytes()
    if len(checked) != SIZE:
        dst.unlink(missing_ok=True)
        raise PatchError(f'ME7Sum produced {len(checked)} bytes; expected {SIZE}')
    return checked, f'Command: {display_cmd}\nExit: 0\n' + log


def write_reports(patched: Path, report: dict):
    report_path = patched.with_suffix('.json')
    log_path = patched.with_suffix('.log')
    with report_path.open('xb') as f:
        f.write(json.dumps(report, indent=2, ensure_ascii=False).encode('utf-8'))
    with log_path.open('xb') as f:
        f.write(make_text_report(report).encode('utf-8'))
    return log_path, report_path


def parse_trigger(value):
    options={'clutch':'Clutch','brake':'Brake','manual':'Clutch',
             'dsg':'Brake','1':'Clutch','2':'Brake'}
    result=options.get(value.casefold())
    if result is None:
        raise argparse.ArgumentTypeError('Choose Clutch or Brake (also 1 or 2)')
    return result


def parser():
    p=argparse.ArgumentParser(
        description='Launch Control by LDRXN V4.1 — Fixed FLASH LC; trigger in patcher, 8 parameters in TunerPro XDF.'
    )
    p.add_argument('bin_file',type=Path,nargs='?')
    p.add_argument('--ecu',type=Path,help='Matching ME7Info .ecu definition')
    p.add_argument('--output','-o',type=Path,help='New output BIN; input is never overwritten')
    p.add_argument('--dry-run',action='store_true',help='Build in memory; no output files')
    p.add_argument('--defaults','--non-interactive',action='store_true',
                   help='Use defaults / existing parameters without prompts')
    for name in CONFIG_FIELDS:
        p.add_argument('--'+name.replace('_','-'),type=float,default=None,
                       help=f'Default: {getattr(Config(),name)}')
    p.add_argument('--trigger','--activation-trigger',dest='activation_trigger',
                   type=parse_trigger,
                   choices=('Clutch','Brake'),help='Clutch (manual) or Brake (DSG)')
    p.add_argument('--no-color',action='store_true',help='Disable ANSI terminal colors')
    p.add_argument('--me7sum',type=Path,help='Optional ME7Sum executable (checksum at end)')
    return p


# ------------------------- Console presentation -------------------------
# Uses only the Python standard library. ANSI colors are enabled for interactive
# terminals and may be disabled with NO_COLOR=1 or --no-color.
_CLI_COLOR = False


def console_color(text, color='blue', *, bold=False):
    if not _CLI_COLOR:
        return str(text)
    colors = {'blue': '94', 'cyan': '96', 'green': '92', 'yellow': '93',
              'red': '91', 'muted': '90', 'white': '97'}
    prefix = '1;' if bold else ''
    return f'\x1b[{prefix}{colors.get(color, "94")}m{text}\x1b[0m'


def console_width():
    return max(68, min(100, shutil.get_terminal_size(fallback=(90, 25)).columns - 2))


def console_banner():
    width = console_width()
    inner = width - 2
    print()
    print(console_color('╔' + '═' * inner + '╗', 'blue', bold=True))
    for text,color in (
        ('LAUNCH CONTROL BY LDRXN', 'white'),
        ('ME7.5  •  FIXED RPM  •  ADJUSTABLE RETARD & CUT', 'cyan'),
        ('V4.1  |  FLASH CONFIGURATION  |  TUNERPRO XDF', 'white'),
    ):
        text = text[:inner - 2]
        print(console_color('║', 'blue', bold=True) +
              console_color(' ' + text.center(inner - 2) + ' ', color, bold=(color == 'white')) +
              console_color('║', 'blue', bold=True))
    print(console_color('╚' + '═' * inner + '╝', 'blue', bold=True))
    print()


def console_section(label):
    width = console_width()
    print()
    print(console_color('─' * width, 'blue'))
    print(console_color('  ' + label.upper(), 'cyan', bold=True))
    print(console_color('─' * width, 'blue'))


def console_status(kind, message):
    colors = {'OK': 'green', 'INFO': 'cyan', 'WARN': 'yellow',
              'ERROR': 'red', 'CHECKSUM': 'blue', 'PATCH': 'green'}
    word = str(kind).upper()
    prefix = console_color(f'[{word:>8}]', colors.get(word,'white'), bold=True)
    print(f'{prefix} {message}')


def console_field(key, value, *, indent=2):
    print(' ' * indent + console_color(f'{key:<28}', 'muted') + str(value))


def console_report(report):
    """Pretty terminal view; JSON and .log retain the full plain-text report."""
    console_section('ECU identification')
    for key in ('partnumber','hwnumber','swnumber','swversion','engineid'):
        if report['identity'].get(key):
            console_field(key.replace('number',' number').upper(), report['identity'][key])
    console_section('Launch Control setup')
    labels = (
        ('rpm','LC target RPM','RPM'),
        ('speed','Speed threshold','km/h'),
        ('accelerator_percent','Accelerator threshold','%'),
        ('minimum_temperature','Minimum coolant temperature','°C'),
        ('lower_window','Lower retard window','RPM'),
        ('upper_window','Upper retard window','RPM'),
        ('lower_angle','Lower ignition angle','°'),
        ('upper_angle','Upper ignition angle','°'),
        ('activation_trigger','Trigger (patcher only)',''),
    )
    for key,title,unit in labels:
        val=report['parameters'][key]
        shown = f'{val:g}' if isinstance(val,(int,float)) else str(val)
        console_field(title, f'{shown} {unit}'.rstrip())
    console_section('ECU signals / ME7Info')
    for role,sig in report['signals'].items():
        console_field(role.upper(), f"{sig['name']:<17}  0x{sig['address']:06X}")
    console_section('C167 injection hooks')
    for hook in report['hooks']:
        dest=report['code']['wrappers'][hook['role']]
        console_field(hook['role'].upper(), f"0x{hook['offset']:06X} -> 0x{dest:06X} ({hook['kind']})")
    code=report['code']
    console_field('Code / calibration',
                  f"0x{code['start']:06X} / 0x{code['calibration_address']:06X}")
    console_section('Bench verification')
    console_status('WARN','This is BENCH code, NOT verified on an ECU or in a vehicle.')
    console_status('INFO','No FTOMN/tsrldyn cut; OEM output-disable overlay + retard windows.')
    console_status('INFO','XDF exposes 8 numeric parameters; trigger changes only in patcher.')
    console_status('INFO','Full technical details and hashes will be saved to .log / .json.')


def _ask_float(prompt, previous):
    while True:
        shown = f'{previous:g}' if isinstance(previous, (int,float)) else str(previous)
        raw = input(console_color(f'  {prompt:<31}', 'white') +
                    console_color(f'[{shown}]: ', 'cyan')).strip().replace(',', '.')
        if not raw:
            return previous
        try:
            value = float(raw)
        except ValueError:
            console_status('WARN','Enter a number (e.g. 4000 or 75.5).')
            continue
        if not math.isfinite(value):
            console_status('WARN','Value must be finite.')
            continue
        return value


def _prompt_config(values, *, existing=False):
    console_section('LC configuration' if not existing else 'Edit existing LC configuration')
    if existing:
        console_status('OK','LC detected. Existing parameters loaded from FLASH.')
    else:
        console_status('INFO','New LC installation; defaults shown in brackets.')
    console_status('INFO','Press ENTER to keep current value.')
    print()
    for name,prompt in (
        ('rpm','Launch RPM'), ('speed','Speed threshold [km/h]'),
        ('accelerator_percent','Accelerator threshold [%]'),
        ('minimum_temperature','Min. coolant temperature [°C]'),
        ('lower_window','Lower retard window [RPM]'),
        ('upper_window','Upper retard window [RPM]'),
        ('lower_angle','Lower ignition angle [°]'),
        ('upper_angle','Upper ignition angle [°]'),
    ):
        values[name]=_ask_float(prompt,values[name])
    print()
    print(console_color('  ACTIVATION INPUT', 'cyan', bold=True))
    print('    ' + console_color('1','blue',bold=True) + '  Clutch  |  manual gearbox')
    print('    ' + console_color('2','blue',bold=True) + '  Brake   |  DSG gearbox')
    current=values['activation_trigger']
    while True:
        chosen=input(console_color(f'  Select trigger [1/2] [{1 if current=="Clutch" else 2}]: ','cyan')).strip()
        if chosen in ('','1','2'):
            break
        console_status('WARN','Select 1 or 2.')
    if chosen:
        values['activation_trigger']='Clutch' if chosen=='1' else 'Brake'
    return values


def main(argv=None):
    args=parser().parse_args(argv)
    global _CLI_COLOR
    _CLI_COLOR=(not args.no_color and not os.environ.get('NO_COLOR') and sys.stdout.isatty())
    console_banner()
    console_status('INFO', f'Build: {VERSION}')
    if args.bin_file is None:
        require(sys.stdin.isatty(),'BIN path is required')
        args.bin_file=Path(input('BIN file: ').strip().strip('"'))

    inp=args.bin_file.expanduser().resolve()
    require(inp.is_file(),f'BIN not found: {inp}')
    binary=inp.read_bytes()
    require(len(binary)==SIZE,'Expected a 1 MiB ME7.5 BIN')

    ecu=resolve_ecu_path(inp,args.ecu)
    require(ecu.is_file(),f'.ecu not found: {ecu}')
    console_section('Input files')
    console_field('BIN', inp.name)
    console_field('ECU', ecu.name)
    entries,identity=read_ecu(ecu)
    check_identity(binary, identity)
    console_status('OK', '1 MiB ME7.5 BIN and matching ECU definition loaded')
    installed=detect_installed_patch(binary)
    legacy=detect_legacy_v3(binary) if installed is None else None
    if not installed and not legacy:
        require(not any(m in binary for m in LEGACY_MARKERS),
                'Unsupported V1/V2 LC marker. Use original BIN once for V4.')
    sig=signals_from_ecu(entries)
    old_config=(read_calibration(binary,installed.calibration_address,sig) if installed
                else legacy.config if legacy else Config())

    values=asdict(old_config)
    values.update({k:getattr(args,k) for k in values if getattr(args,k) is not None})

    if not args.defaults and sys.stdin.isatty():
        values=_prompt_config(values,existing=installed is not None or legacy is not None)

    config=Config(**values)
    if installed:
        console_status('OK','V4 installation detected — RECONFIGURATION MODE')
        output,report=reconfigure(binary,entries,identity,installed,config)
    elif legacy:
        console_status('WARN','Legacy V3 detected — controlled migration to V4 FLASH format')
        clean=restore_legacy_v3(binary,legacy)
        output,report=build(clean,entries,identity,config)
        report['operation']='migrate_v3_to_v4'
        report['input_sha256']=hashlib.sha256(binary).hexdigest()
        report['detected']['legacy_v3_migration']=True
    else:
        console_status('INFO','No LDRXN LC detected — INSTALLATION MODE')
        output,report=build(binary,entries,identity,config)

    report['input_file']=inp.name
    report['ecu_file']=ecu.name
    console_report(report)

    if args.dry_run:
        console_status('OK','DRY RUN: analysis only; no files written')
        return 0

    out=output_path_for(inp,args.output)
    require(out.parent.is_dir(), 'Output directory does not exist')
    corrected_path=checksum_output_for(out)
    xdf_path=out.with_suffix('.xdf')

    # Always preserve the patched, uncorrected BIN under its meaningful name.
    # This file must NEVER be treated as flash-ready until checksum succeeds.
    with out.open('xb') as f:
        f.write(output)
    console_section('Generated files')
    console_status('OK', f'BIN (checksum not yet verified): {out.name}')
    # The XDF points to a real, runtime-read calibration block in the BIN.
    xdf_bytes=xdf_xml(report['code']['calibration_address'],sig,identity)
    with xdf_path.open('xb') as f:
        f.write(xdf_bytes)
    report['xdf_file']=xdf_path.name
    console_status('OK',f'XDF generated: {xdf_path.name} (8 editable parameters; trigger patcher-only)')

    report['raw_output_file']=out.name
    report['raw_output_sha256']=hashlib.sha256(output).hexdigest()
    report['corrected_output_file']=None
    report['checksum_status']='NOT RUN'

    tool=args.me7sum
    if tool is None:
        for folder in (Path(__file__).resolve().parent,inp.parent):
            for name in ('me7sum.exe','me7sum'):
                if (folder/name).is_file():
                    tool=folder/name
                    break
            if tool:
                break

    checksum_failure=None
    if tool:
        try:
            checked, checksum_log=run_checksum(tool.expanduser().resolve(), out, corrected_path)
            regions=[tuple(x) for x in report['protected_regions']]
            if not all(checked[a:b]==output[a:b] for a,b in regions):
                corrected_path.unlink(missing_ok=True)
                raise PatchError('ME7Sum changed LC code/metadata/hooks; corrected file rejected')
            report['checksum_tool_log']=checksum_log
            report['checksum_status']='ME7SUM COMPLETED / ME7Check still recommended'
            report['status']='BENCH / me7sum completed / vehicle validation pending'
            report['corrected_output_file']=corrected_path.name
            report['output_sha256']=hashlib.sha256(checked).hexdigest()
        except PatchError as exc:
            checksum_failure=str(exc)
            report['checksum_status']='FAILED'
            report['status']='BENCH / CHECKSUM FAILED — DO NOT FLASH'
            report['checksum_error']=checksum_failure
    else:
        report['checksum_status']='NOT RUN: me7sum not found'
        report['status']='BENCH / CHECKSUM NOT CORRECTED — DO NOT FLASH'

    log_path, json_path=write_reports(out,report)
    console_section('Result')
    console_field('Patched BIN',out.name)
    if report['corrected_output_file']:
        console_status('OK',f'Corrected BIN: {corrected_path.name}')
    else:
        console_status('WARN','No CSOK file: checksum not completed successfully')
    for label,path in [('XDF (8 parameters)',xdf_path),('Technical report',log_path),('JSON report',json_path)]:
        console_field(label,path.name)
    console_status('WARN',report['status'])
    if checksum_failure:
        raise PatchError(checksum_failure + '\nThe uncorrected *_LC.bin is preserved only for diagnosis.')
    return 0 if report['corrected_output_file'] else 2


if __name__=='__main__':
    try:
        raise SystemExit(main())
    except (PatchError,OSError,ValueError) as exc:
        print('\x1b[91m[ ERROR ]\x1b[0m ' + str(exc) if sys.stderr.isatty() and not os.environ.get('NO_COLOR') else '[ ERROR ] '+str(exc),file=sys.stderr)
        raise SystemExit(2)
    except KeyboardInterrupt:
        print('\n[ INFO ] Cancelled',file=sys.stderr)
        raise SystemExit(130)
