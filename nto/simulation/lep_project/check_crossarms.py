#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Профиль опоры по высоте: где траверсы. python3 check_crossarms.py models/support.stl"""
import struct, sys, collections

def main():
    path = sys.argv[1]
    with open(path, 'rb') as f:
        head = f.read(200)
    is_ascii = head.lstrip().lower().startswith(b'solid')
    bands = collections.defaultdict(lambda: [0.0, 0.0, 0])

    def add(x, y, z):
        b = int(y // 50) * 50
        m = bands[b]
        m[0] = max(m[0], abs(z))
        m[1] = max(m[1], abs(x))
        m[2] += 1

    if is_ascii:
        with open(path, 'r', errors='ignore') as f:
            for line in f:
                p = line.split()
                if len(p) == 4 and p[0].lower() == 'vertex':
                    add(float(p[1]), float(p[2]), float(p[3]))
    else:
        with open(path, 'rb') as f:
            f.read(80)
            n = struct.unpack('<I', f.read(4))[0]
            for _ in range(n):
                f.read(12)
                for _ in range(3):
                    add(*struct.unpack('<3f', f.read(12)))
                f.read(2)

    print("  y, мм | max|z| (консоли) | max|x| (корпус) | точек")
    for b in sorted(bands):
        mz, mx, c = bands[b]
        print(f"{b:5d}-{b+50:5d} | {mz:8.1f} | {mx:8.1f} | {c}")

if __name__ == '__main__':
    main()
