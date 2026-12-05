#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Крайние точки ярусов: python3 check_tips.py models/support.stl"""
import struct, sys

BANDS = [(800, 950), (1100, 1250)]

def main():
    path = sys.argv[1]
    with open(path, "rb") as f:
        head = f.read(200)
    is_ascii = head.lstrip().lower().startswith(b"solid")

    def verts():
        if is_ascii:
            with open(path, "r", errors="ignore") as f:
                for line in f:
                    p = line.split()
                    if len(p) == 4 and p[0].lower() == "vertex":
                        yield float(p[1]), float(p[2]), float(p[3])
        else:
            with open(path, "rb") as f:
                f.read(80)
                n = struct.unpack("<I", f.read(4))[0]
                for _ in range(n):
                    f.read(12)
                    for _ in range(3):
                        yield struct.unpack("<3f", f.read(12))
                    f.read(2)

    for lo, hi in BANDS:
        pts = [(x, z) for x, y, z in verts() if lo <= y <= hi]
        pts.sort(key=lambda p: -(p[0] ** 2 + p[1] ** 2))
        print(f"Ярус {lo}-{hi} мм — 8 самых дальних точек (x, z):")
        for x, z in pts[:8]:
            r = (x ** 2 + z ** 2) ** 0.5
            print(f"   x={x:7.1f}  z={z:7.1f}   радиус={r:6.1f}")
        print()

if __name__ == "__main__":
    main()
