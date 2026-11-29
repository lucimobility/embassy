#!/usr/bin/env python3
"""Stamp an MCXN image as a versioned CRC image for internal-flash dual image boot.

The input is a plain binary of an image linked at address 0, such as
`arm-none-eabi-objcopy -O binary firmware.elf firmware.bin`. The header goes in
the reserved vector table entries at 0x20 (length), 0x24 (CRC XIP image type
with the version in bits 31:16) and 0x28 (CRC-32/MPEG-2 of the image without
the CRC field), as `embassy_mcxa::rom::image` describes. Those entries must be
zero in the input.

Usage: stamp_image.py IN.bin OUT.bin VERSION
"""

import struct
import sys

LENGTH, TYPE, CRC = 0x20, 0x24, 0x28
CRC_XIP_IMAGE = 0x05
VERSION_INCLUDED = 1 << 10


def crc32_mpeg2(data: bytes, crc: int = 0xFFFFFFFF) -> int:
    for b in data:
        crc ^= b << 24
        for _ in range(8):
            crc = ((crc << 1) ^ 0x04C11DB7) if crc & 0x80000000 else crc << 1
            crc &= 0xFFFFFFFF
    return crc


def stamp(image: bytearray, version: int) -> int:
    while len(image) % 4:
        image.append(0)
    struct.pack_into("<I", image, LENGTH, len(image))
    struct.pack_into("<I", image, TYPE, CRC_XIP_IMAGE | VERSION_INCLUDED | version << 16)
    crc = crc32_mpeg2(bytes(image[CRC + 4 :]), crc32_mpeg2(bytes(image[:CRC])))
    struct.pack_into("<I", image, CRC, crc)
    return crc


def main() -> None:
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    src, dst, version = sys.argv[1], sys.argv[2], int(sys.argv[3], 0)
    if not 0 < version <= 0xFFFF:
        sys.exit("VERSION must be 1 to 65535")
    image = bytearray(open(src, "rb").read())
    for offset in (LENGTH, TYPE, CRC):
        (word,) = struct.unpack_from("<I", image, offset)
        if word:
            sys.exit(f"word at {offset:#x} is {word:#x}, not a reserved zero vector")
    crc = stamp(image, version)
    open(dst, "wb").write(image)
    print(f"{dst}: {len(image)} bytes, version {version}, CRC {crc:#010x}")


if __name__ == "__main__":
    main()
