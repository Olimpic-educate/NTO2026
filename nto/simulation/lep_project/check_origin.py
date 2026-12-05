#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Подписанные диапазоны STL: python3 check_origin.py файл.stl"""
import struct, sys

def main():
    path = sys.argv[1]
    with open(path, "rb") as f:
        head = f.read(200)
    is_ascii = head.lstrip().lower().startswith(b"solid")
    bands = {}
    gmin = [1e30] * 3
    gmax = [-1e30] * 3

    def add(x, y, z):
        for i, v in enumerate((x, y, z)):
            gmin[i] = min(gmin[i], v)
            gmax[i] = max(gmax[i], v)
        b = int(y // 100) * 100
        m = bands.setdefault(b, [1e30, -1e30, 1e30, -1e30])
        m[0] = min(m[0], x); m[1] = max(m[1], x)
        m[2] = min(m[2], z); m[3] = max(m[3], z)

    if is_ascii:
        with open(path, "r", errors="ignore") as f:
            for line in f:
                p = line.split()
                if len(p) == 4 and p[0].lower() == "vertex":
                    add(*map(float, p[1:4]))
    else:
        with open(path, "rb") as f:
            f.read(80)
            n = struct.unpack("<I", f.read(4))[0]
            for _ in range(n):
                f.read(12)
                for _ in range(3):
                    add(*struct.unpack("<3f", f.read(12)))
                f.read(2)

    print("Общие диапазоны (мм):")
    for i, name in enumerate("XYZ"):
        c = (gmin[i] + gmax[i]) / 2
        print(f"  {name}: {gmin[i]:.1f} .. {gmax[i]:.1f}  (центр {c:.1f})")
    print("Полосы высоты Y: диапазон X и диапазон Z")
    for b in sorted(bands):
        m = bands[b]
        print(f"{b:5d}-{b+100:5d} | X: {m[0]:7.1f}..{m[1]:7.1f} | Z: {m[2]:7.1f}..{m[3]:7.1f}")

if __name__ == "__main__":
    main()
