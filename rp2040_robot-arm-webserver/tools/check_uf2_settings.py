"""Reject UF2 files that could overwrite persistent arm data or servo settings."""
from pathlib import Path
import struct
import sys

FLASH_BASE = 0x10000000
SETTINGS_START = FLASH_BASE + 2 * 1024 * 1024 - 28672


def verify(data):
    if not data or len(data) % 512:
        raise ValueError('Invalid UF2 length')
    written = 0
    for offset in range(0, len(data), 512):
        block = data[offset:offset + 512]
        magic1, magic2, flags, address, size = struct.unpack_from('<5I', block)
        end = struct.unpack_from('<I', block, 508)[0]
        if (magic1, magic2, end) != (0x0A324655, 0x9E5D5157, 0x0AB16F30):
            raise ValueError('Invalid UF2 block signature')
        if flags & 1:  # Informational blocks do not write main flash.
            continue
        if not 0 < size <= 476 or address < FLASH_BASE or address + size > SETTINGS_START:
            raise ValueError(f'UF2 write at 0x{address:08x} overlaps settings or is outside application flash')
        written += 1
    if not written:
        raise ValueError('UF2 contains no application flash blocks')


if __name__ == '__main__':
    verify(Path(sys.argv[1]).read_bytes())
    print('UF2 verified: persistent arm data and servo settings are untouched')
