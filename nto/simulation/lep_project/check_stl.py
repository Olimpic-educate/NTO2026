#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Проверка габаритов STL (бинарный и ASCII): python3 check_stl.py файл.stl"""
import struct, sys

def read_ascii(path):
    """Разбор текстового STL: вершины в строках 'vertex x y z'."""
    mins = [1e30] * 3
    maxs = [-1e30] * 3
    n = 0
    with open(path, "r", errors="ignore") as f:
        for line in f:
            parts = line.split()
            if len(parts) == 4 and parts[0].lower() == "vertex":
                x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                for i, v in enumerate((x, y, z)):
                    if v < mins[i]: mins[i] = v
                    if v > maxs[i]: maxs[i] = v
                n += 1
    return n, mins, maxs

def read_binary(path):
    """Разбор бинарного STL: 50 байт на треугольник."""
    with open(path, "rb") as f:
        f.read(80)  # заголовок
        n = struct.unpack("<I", f.read(4))[0]
        mins = [1e30] * 3
        maxs = [-1e30] * 3
        for _ in range(n):
            f.read(12)  # нормаль
            for _ in range(3):
                x, y, z = struct.unpack("<3f", f.read(12))
                for i, v in enumerate((x, y, z)):
                    if v < mins[i]: mins[i] = v
                    if v > maxs[i]: maxs[i] = v
            f.read(2)  # attribute byte count
    return n, mins, maxs

def main():
    if len(sys.argv) < 2:
        print("Использование: python3 check_stl.py <файл.stl>")
        return
    path = sys.argv[1]
    # определяем формат: бинарный STL начинается с 80 байт заголовка,
    # обычно не совпадающего со словом solid; ASCII начинается с 'solid'
    is_ascii = False
    try:
        with open(path, "rb") as f:
            head = f.read(200)
            if head.lstrip().lower().startswith(b"solid"):
                is_ascii = True
    except OSError as e:
        print("Не удалось открыть файл:", e)
        return
    try:
        if is_ascii:
            n, mins, maxs = read_ascii(path)
            fmt = "ASCII"
        else:
            n, mins, maxs = read_binary(path)
            fmt = "бинарный"
    except (struct.error, UnicodeDecodeError):
        # если ASCII-проверка ошибочна, пробуем как бинарный
        n, mins, maxs = read_binary(path)
        fmt = "бинарный (переопределён)"
    dims = [round(a - b, 3) for a, b in zip(maxs, mins)]
    print(f"Файл: {path} ({fmt})")
    print(f"Вершин/треугольников: {n}")
    print(f"Габариты (X, Y, Z): {dims}")
    print(f"min: {[round(v, 3) for v in mins]}")
    print(f"max: {[round(v, 3) for v in maxs]}")

if __name__ == "__main__":
    main()
