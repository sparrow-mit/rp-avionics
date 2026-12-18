#!/usr/bin/env python3
"""Convert a flat binary (objcopy -O binary) to UF2. No dependencies.

  make_uf2.py --family rp2040|rp2350 [--base 0x10000000] in.bin out.uf2

For rp2350 flash images (base in 0x10000000..0x10FFFFFF), prepends the exact
512-byte RP2XXX_ABSOLUTE block at 0x10FFFF00 emitted by official picotool to
work around BootROM erratum RP2350-E10 on RP2350-A2 silicon.
"""
import argparse
import struct
import sys

FAMILIES = {
    "rp2040": 0xE48BFF56,
    "rp2350": 0xE48BFF59,   # RP2350_ARM_S (Arm Secure)
}
FAMILY_RP2XXX_ABSOLUTE = 0xE48BFF57
MAGIC0, MAGIC1, MAGIC_END = 0x0A324655, 0x9E5D5157, 0x0AB16F30
FLAG_FAMILY = 0x00002000
FLAG_EXT_TAGS = 0x00008000
EXT_RP2_IGNORE_BLOCK = 0x9957E304
RP2350_E10_ABS_ADDR = 0x10FFFF00
PAYLOAD = 256


def make_rp2350_e10_block() -> bytes:
    """Exact match for picotool elf2uf2.cpp gen_abs_block(0x10ffff00)."""
    header = struct.pack(
        "<8I",
        MAGIC0,
        MAGIC1,
        FLAG_FAMILY | FLAG_EXT_TAGS,
        RP2350_E10_ABS_ADDR,
        PAYLOAD,
        0,
        2,
        FAMILY_RP2XXX_ABSOLUTE,
    )
    data = (
        b"\xef" * PAYLOAD
        + struct.pack("<I", EXT_RP2_IGNORE_BLOCK)
        + b"\x00" * (476 - PAYLOAD - 4)
    )
    return header + data + struct.pack("<I", MAGIC_END)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--family", required=True, choices=sorted(FAMILIES))
    ap.add_argument("--base", default="0x10000000")
    ap.add_argument("input")
    ap.add_argument("output")
    args = ap.parse_args()

    base = int(args.base, 0)
    with open(args.input, "rb") as f:
        data = f.read()
    if len(data) % PAYLOAD:
        data += b"\x00" * (PAYLOAD - len(data) % PAYLOAD)
    blocks = len(data) // PAYLOAD

    out = bytearray()
    if args.family == "rp2350" and 0x10000000 <= base < 0x11000000:
        out += make_rp2350_e10_block()

    for n in range(blocks):
        chunk = data[n * PAYLOAD:(n + 1) * PAYLOAD]
        header = struct.pack("<8I", MAGIC0, MAGIC1, FLAG_FAMILY, base + n * PAYLOAD,
                             PAYLOAD, n, blocks, FAMILIES[args.family])
        out += header + chunk + b"\x00" * (476 - PAYLOAD) + struct.pack("<I", MAGIC_END)
    with open(args.output, "wb") as f:
        f.write(out)
    extra = " (+1 RP2350-E10 abs block)" if len(out) // 512 > blocks else ""
    print(f"{args.output}: {blocks} blocks{extra}, family 0x{FAMILIES[args.family]:08X}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
