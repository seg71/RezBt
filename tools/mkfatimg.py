#!/usr/bin/env python3
"""Build a small read-only FAT12 image (512 byte sectors, no partition table).

The firmware exposes this image as a USB drive, so it only has to be readable
by a PC: files land in the root directory, long file names are supported.

    mkfatimg.py --output storage.bin [--label NAME] [--max-size BYTES] FILE...
"""
import argparse
import os
import struct
import sys
import time
import zlib

SECTOR = 512
ROOT_ENTRIES = 64
RESERVED = 1
FAT_COUNT = 2
MAX_FAT12_CLUSTERS = 4084
MIN_CLUSTERS = 64


def short_name(name):
    base, _, ext = name.rpartition('.') if '.' in name else (name, '', '')
    base, ext = base.upper(), ext.upper()
    ok = set('ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-')
    if not (0 < len(base) <= 8 and len(ext) <= 3 and set(base + ext) <= ok):
        sys.exit(f'{name}: only names that fit the 8.3 scheme are supported')
    return (base.ljust(8) + ext.ljust(3)).encode('ascii')


def lfn_entries(name, alias):
    """Directory entries that carry the mixed-case name, in on-disk order."""
    checksum = 0
    for byte in alias:
        checksum = ((checksum >> 1) | ((checksum & 1) << 7)) + byte & 0xFF
    units = list(struct.unpack(f'<{len(name)}H', name.encode('utf-16-le')))
    if len(units) % 13:
        units.append(0)
        units += [0xFFFF] * (-len(units) % 13)
    entries = []
    for seq in range(len(units) // 13):
        part = units[seq * 13:seq * 13 + 13]
        order = (seq + 1) | (0x40 if seq == len(units) // 13 - 1 else 0)
        entries.append(struct.pack('<B5HBBB6HH2H', order, *part[:5], 0x0F, 0, checksum, *part[5:11], 0, *part[11:]))
    return entries[::-1]


def dos_time(timestamp):
    t = time.localtime(timestamp)
    return (t.tm_hour << 11) | (t.tm_min << 5) | (t.tm_sec // 2), ((t.tm_year - 1980) << 9) | (t.tm_mon << 5) | t.tm_mday


def build(files, label, max_size):
    contents = [(os.path.basename(path), open(path, 'rb').read(), os.path.getmtime(path)) for path in files]
    used = sum(max(1, -(-len(data) // SECTOR)) for _, data, _ in contents)
    clusters = max(MIN_CLUSTERS, used + 8)
    if clusters > MAX_FAT12_CLUSTERS:
        sys.exit(f'files need {used} clusters, FAT12 holds {MAX_FAT12_CLUSTERS}')
    fat_sectors = -(-((clusters + 2) * 3 // 2 + 1) // SECTOR)
    root_sectors = ROOT_ENTRIES * 32 // SECTOR
    data_start = RESERVED + FAT_COUNT * fat_sectors + root_sectors
    total = data_start + clusters
    if max_size and total * SECTOR > max_size:
        sys.exit(f'image needs {total * SECTOR} bytes, only {max_size} available')

    label = label.upper().ljust(11)[:11].encode('ascii')
    serial = zlib.crc32(b''.join(data for _, data, _ in contents))
    image = bytearray(total * SECTOR)
    image[0:62] = struct.pack('<3s8sHBHBHHBHHHIIBBBI11s8s', b'\xEB\x3C\x90', b'MSDOS5.0', SECTOR, 1, RESERVED,
                              FAT_COUNT, ROOT_ENTRIES, total, 0xF8, fat_sectors, 63, 255, 0, 0, 0x80, 0, 0x29,
                              serial, label, b'FAT12   ')
    image[510:512] = b'\x55\xAA'

    fat = [0xFF8, 0xFFF] + [0] * clusters
    now_time, now_date = dos_time(time.time())
    directory = [struct.pack('<11sB10xHHHI', label, 0x08, now_time, now_date, 0, 0)]
    cluster = 2
    for name, data, mtime in contents:
        alias = short_name(name)
        count = max(1, -(-len(data) // SECTOR))
        for i in range(count):
            fat[cluster + i] = 0xFFF if i == count - 1 else cluster + i + 1
        offset = (data_start + cluster - 2) * SECTOR
        image[offset:offset + len(data)] = data
        if alias != (name.rpartition('.')[0].ljust(8) + name.rpartition('.')[2].ljust(3)).encode('ascii', 'replace'):
            directory += lfn_entries(name, alias)
        ftime, fdate = dos_time(mtime)
        # read-only + archive
        directory.append(struct.pack('<11sBBBHHHHHHHI', alias, 0x21, 0, 0, ftime, fdate, fdate, 0, ftime, fdate,
                                     cluster, len(data)))
        cluster += count
    if len(directory) > ROOT_ENTRIES:
        sys.exit('too many files for the root directory')

    packed = bytearray(fat_sectors * SECTOR)
    for index, value in enumerate(fat):
        pos = index * 3 // 2
        if index % 2:
            packed[pos] |= (value << 4) & 0xF0
            packed[pos + 1] = value >> 4
        else:
            packed[pos] = value & 0xFF
            packed[pos + 1] |= value >> 8
    for copy in range(FAT_COUNT):
        start = (RESERVED + copy * fat_sectors) * SECTOR
        image[start:start + len(packed)] = packed
    root = (RESERVED + FAT_COUNT * fat_sectors) * SECTOR
    image[root:root + 32 * len(directory)] = b''.join(directory)
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--output', required=True)
    parser.add_argument('--label', default='REZBT')
    parser.add_argument('--max-size', type=lambda v: int(v, 0), default=0)
    parser.add_argument('files', nargs='+')
    args = parser.parse_args()
    image = build(args.files, args.label, args.max_size)
    with open(args.output, 'wb') as out:
        out.write(image)
    print(f'{args.output}: {len(image)} bytes, {len(args.files)} file(s)')


if __name__ == '__main__':
    main()
