"""Structural preflight for SimBox. A real Windows launch remains required."""
from pathlib import Path
import struct
import sys


def check(path):
    data = path.read_bytes()

    def read(fmt, pos):
        return struct.unpack_from('<' + fmt, data, pos)

    def require(ok, message):
        if not ok:
            raise ValueError(f'{path.name}: {message}')

    offset, = read('I', 60)
    sig, machine, count = read('4sHH', offset)
    require(data[:2] == b'MZ' and sig == b'PE\0\0' and machine == 0x8664, 'expected a Windows AMD64 executable')
    require(1 <= count <= 96, f'{count} sections, Windows accepts at most 96')
    opt = offset + 24
    require(read('H', opt)[0] == 0x20b and read('H', opt + 68)[0] == 2, 'expected PE32+ GUI')
    entry, = read('I', opt + 16)
    align, raw = read('II', opt + 32)
    end, headers = read('II', opt + 56)
    start = opt + read('H', offset + 20)[0]
    require(start + 40 * count <= headers <= len(data) and align and raw, 'invalid header size or alignment')
    prev = (headers + align - 1) // align * align
    code = False
    sections = []
    for i in range(count):
        pos = start + 40 * i
        size, rva, stored, at = read('IIII', pos + 8)
        flags, = read('I', pos + 36)
        require(prev == rva and size, f'invalid address for section {i}')
        require(not stored or (at % raw == 0 and headers <= at and at + stored <= len(data)), 'invalid raw range')
        prev = rva + (max(size, stored) + align - 1) // align * align
        if rva <= entry < rva + size:
            code = bool(flags & 0x20000000)
        sections.append((rva, rva + size))
    require(code and prev == end, 'invalid entry point or image size')
    for i in (1, 5, 12):
        rva, size = read('II', opt + 112 + 8 * i)
        require(size and any(b <= rva and rva + size <= e for b, e in sections), f'invalid directory {i}')
    print(f'{path.name}  AMD64 GUI  {count} sections  {len(data)} bytes')


if __name__ == '__main__':
    check(Path(sys.argv[1]))
