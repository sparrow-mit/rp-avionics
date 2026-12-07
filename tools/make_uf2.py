#!/usr/bin/env python3
"""Convert a flat binary (objcopy -O binary) to UF2. No dependencies.

  make_uf2.py --family rp2040|rp2350 [--base 0x10000000] in.bin out.uf2
"""
import argparse
import struct
import sys

FAMILIES = {
    "rp2040": 0xE48BFF56,
    "rp2350": 0xE48BFF59,   # RP2350 Arm Secure
}
MAGIC0, MAGIC1, MAGIC_END = 0x0A324655, 0x9E5D5157, 0x0AB16F30
FLAG_FAMILY = 0x00002000
PAYLOAD = 256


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
    for n in range(blocks):
        chunk = data[n * PAYLOAD:(n + 1) * PAYLOAD]
        header = struct.pack("<8I", MAGIC0, MAGIC1, FLAG_FAMILY, base + n * PAYLOAD,
                             PAYLOAD, n, blocks, FAMILIES[args.family])
        out += header + chunk + b"\x00" * (476 - PAYLOAD) + struct.pack("<I", MAGIC_END)
    with open(args.output, "wb") as f:
        f.write(out)
    print(f"{args.output}: {blocks} blocks, family 0x{FAMILIES[args.family]:08X}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
