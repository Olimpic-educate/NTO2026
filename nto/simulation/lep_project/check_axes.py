#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Оси консолей: python3 check_axes.py models/support.stl"""
import struct, sys

BANDS = [(800, 950), (1100, 1250)]   # ярусы по высоте Y, мм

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
        data = {0: [], 2: []}   # 0 = X, 2 = Z
        for x, y, z in verts():
            if lo <= y <= hi:
                if abs(x) > 350: data[0].append((x, z))
                if abs(z) > 350: data[2].append((z, x))
        for axis, pts in data.items():
            name = "X (вдоль линии)" if axis == 0 else "Z (поперёк линии)"
            other = "Z" if axis == 0 else "X"
            if pts:
                vs = [p[0] for p in pts]
                os_ = [abs(p[1]) for p in pts]
                print(f"ярус {lo}-{hi} | выступы по {name}: {len(pts)} вершин, "
                      f"диапазон {min(vs):.0f}..{max(vs):.0f} мм, "
                      f"ширина балки по {other}: {min(os_):.0f}..{max(os_):.0f} мм")
            else:
                print(f"ярус {lo}-{hi} | выступов по {name} дальше 350 мм: нет")
        print()

if __name__ == "__main__":
    main()
