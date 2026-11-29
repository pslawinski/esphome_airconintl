"""
Algorithmic generator for Hisense / Aircon International (AEH-W4A1) RS485 frames,
checked byte-for-byte against every canned message in messages.h.

Frame (before byte-stuffing):
  F4 F5 | 00 40 LEN | 00 00 01 01 FE 01 00 00 | CMD | body... | CK_HI CK_LO | F4 FB
  LEN = number of bytes after LEN up to (not including) the checksum
  CK  = 16-bit sum of bytes from index 2 through the end of the body
  Any 0xF4 between the F5 and the trailing F4 FB is sent twice (F4 F4).

Field encoding: every settable field is written as ((value << 1) | 1) << shift.
The low bit is a "change this field" flag. A zero flag means "leave it alone",
which is why a 0x65 frame can change one field without touching the others.
"""
import re
import sys

CMD_SET = 0x65
CMD_QUERY = 0x66

# name: (frame byte index, bit shift). Indexes are into the unstuffed frame.
FIELDS = {
    "fan":       (16, 0),  # 0=auto 1=quiet 2=low 3=med 4=high
    "sleep":     (17, 0),  # 0=off, 1..4
    "power":     (18, 2),  # 0=off 1=on
    "mode":      (18, 4),  # 0=fan 1=heat 2=cool 3=dry
    "temp":      (19, 0),  # setpoint, in the unit the AC is set to
    "unit_f":    (23, 0),  # 0=C 1=F
    "u23_2":     (23, 2),  # unknown; set (=0) in almost every canned command
    "u24_0":     (24, 0),  # unknown; only in 'off'
    "u29_0":     (29, 0),  # unknown; only in 'off'
    "u31_0":     (31, 0),  # unknown; in vertical swing cmds
    "u31_4":     (31, 4),  # unknown; in mode cmds
    "u32_0":     (32, 0),  # unknown; in mode cmds and 'off'
    "h_swing":   (32, 4),  # 0=fixed 1=swing
    "v_swing":   (32, 6),  # 0=fixed 1=swing
    "u33_0":     (33, 0),  # unknown; only in 'off'
    "turbo":     (33, 2),
    "eco":       (33, 4),
    "u33_6":     (33, 6),  # unknown; only in 'off'
    "u35_0":     (35, 0),  # unknown; only in 'off'
    "quiet":     (35, 4),  # paired with fan=quiet
    "display":   (36, 6),
    "u37_2":     (37, 2),  # unknown; in horizontal swing cmds
    "u37_4":     (37, 4),  # unknown; in horizontal swing cmds
}

PREFIX = [0x00, 0x40, None, 0x00, 0x00, 0x01, 0x01, 0xFE, 0x01, 0x00, 0x00]


def build(cmd=CMD_SET, body_len=32, raw=None, **fields):
    f = [0] * (2 + len(PREFIX) + 1 + body_len)   # F4 F5 + prefix + cmd + body
    f[0], f[1] = 0xF4, 0xF5
    f[2:2 + len(PREFIX)] = [b or 0 for b in PREFIX]
    f[4] = len(f) - 5                            # bytes after LEN
    f[13] = cmd
    for name, val in fields.items():
        idx, shift = FIELDS[name]
        f[idx] |= ((val << 1) | 1) << shift
    for idx, val in (raw or {}).items():        # escape hatch for raw bytes
        f[idx] = val
    ck = sum(f[2:]) & 0xFFFF
    f += [ck >> 8, ck & 0xFF]
    # byte-stuff everything after F4 F5
    out = f[:2]
    for b in f[2:]:
        out += [b, 0xF4] if b == 0xF4 else [b]
    return bytes(out + [0xF4, 0xFB])


# What each canned message expresses, written against the generator API.
# Several canned "single" commands also set side fields (for example, the mode
# commands also set a temperature and turn sleep off). The specs reproduce
# those side fields exactly so the bytes match.
S = dict(u23_2=0)
SPEC = {
    "on":  dict(power=1, **S),
    "off": dict(power=0, sleep=0, u24_0=0, u29_0=0, u32_0=0, u33_0=0,
                turbo=0, eco=0, u33_6=0, u35_0=0, **S),
    "mode_cool": dict(mode=2, temp=26, fan=0, sleep=0, u31_4=0, u32_0=0, turbo=0, quiet=0, **S),
    "mode_heat": dict(mode=1, temp=23, fan=0, sleep=0, u31_4=0, u32_0=0, turbo=0, quiet=0, **S),
    "mode_fan":  dict(mode=0, temp=25, fan=3, sleep=0, u31_4=0, u32_0=0, turbo=0, quiet=0, **S),
    "mode_dry":  dict(mode=3, temp=25, fan=0, sleep=0, u31_4=0, u32_0=0, turbo=0, quiet=0, **S),
    "speed_mute": dict(fan=1, sleep=0, turbo=0, quiet=1, **S),
    "speed_low":  dict(fan=2, sleep=0, turbo=0, quiet=0, **S),
    "speed_med":  dict(fan=3, sleep=0, turbo=0, quiet=0, **S),
    "speed_max":  dict(fan=4, sleep=0, turbo=0, quiet=0, **S),
    "speed_auto": dict(fan=0, sleep=0, turbo=0, quiet=0, **S),
    "turbo_on":   dict(fan=0, sleep=0, turbo=1, eco=0, u33_6=0, quiet=0, **S),
    "turbo_off":  dict(fan=0, sleep=0, turbo=0, eco=0, u33_6=0, quiet=0, **S),
    "energysave_on":  dict(turbo=0, eco=1, **S),
    "energysave_off": dict(turbo=0, eco=0, **S),
    "display_on":  dict(display=1, **S),
    "display_off": dict(display=0, **S),
    "sleep_off": dict(fan=0, sleep=0, turbo=0, quiet=0, **S),
    "vert_dir":   dict(u31_0=0, v_swing=0, **S),
    "vert_swing": dict(u31_0=0, v_swing=1, **S),
    "hor_dir":    dict(h_swing=0, u37_2=0, u37_4=0, **S),
    "hor_swing":  dict(h_swing=1, u37_2=0, u37_4=0, **S),
    "temp_to_F": dict(unit_f=1, **S),
    "temp_to_C": dict(unit_f=0, **S),
    "temp_to_F_reset_temp": dict(temp=61),
    "temp_to_C_reset_temp": dict(temp=16),
}
for n in range(1, 5):
    SPEC[f"sleep_{n}"] = dict(fan=2, sleep=n, turbo=0, quiet=0, **S)
for t in range(16, 33):
    SPEC[f"temp_{t}_C"] = dict(temp=t, **S)
for t in range(61, 91):
    SPEC[f"temp_{t}_F"] = dict(temp=t, **S)
SPEC["request_status"] = ("query",)


def gen(name):
    spec = SPEC[name]
    if spec == ("query",):
        return build(cmd=CMD_QUERY, body_len=3)
    return build(**spec)


def load_canned(path):
    src = open(path).read()
    out = {}
    for name, body in re.findall(r"uint8_t (\w+)\[\] = \{(.*?)\};", src, re.S):
        out[name] = bytes(int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", body))
    return out


if __name__ == "__main__":
    canned = load_canned(sys.argv[1])
    ok = bad = 0
    for name, want in canned.items():
        if name not in SPEC:
            print(f"NO SPEC   {name}")
            bad += 1
            continue
        got = gen(name)
        if got == want:
            ok += 1
        else:
            bad += 1
            print(f"MISMATCH  {name}")
            print("  want", want.hex(" "))
            print("  got ", got.hex(" "))
    print(f"\n{ok}/{len(canned)} canned messages reproduced byte-for-byte, {bad} failed")

    # A combined command that has no canned equivalent: cool, 72F, fan low, in one frame.
    combo = build(power=1, mode=2, temp=72, fan=2, **S)
    print("\nExample (not canned) on+cool+72F+low in one frame:\n ", combo.hex(" ").upper())
