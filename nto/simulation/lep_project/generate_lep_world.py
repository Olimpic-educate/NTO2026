#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Генератор случайного мира с опорами ЛЭП для Gazebo (НТО, задание А).
Запуск: python3 generate_lep_world.py --seed 42
Выход:  lep_world.sdf + world_description.json (эталонное описание для проверки).
"""
import argparse, json, math, random

# ================== НАСТРОЙКИ ==================
SUPPORT_MESH   = "/home/clover/lep_project/models/support.stl"
INSULATOR_MESH = "/home/clover/lep_project/models/insulator.stl"
MESH_SCALE     = "0.001 0.001 0.001"          # "0.001 0.001 0.001", если STL в миллиметрах

MAP_SIZE   = 12.0                 # сторона квадратной карты ArUco, м
MAP_MARGIN = 1.0                  # запас от края карты

TRAVERSE_Z   = (1.2, 0.9)         # высоты верхнего и нижнего ярусов траверс
CONSOLE_HALF = 0.497                # концы консолей на +/-0.6 м (между концами 1.2 м)
INS_LEN      = 0.183              # длина подвесного изолятора

WIRE_R    = 0.004                 # радиус провода, м
WIRE_SAG  = 0.05                 # провис, доля пролёта (0.0 — прямые провода)
WIRE_SEG  = 8                     # сегментов на провод

# Позиции изоляторов в системе опоры (X вдоль линии, Y поперёк, Z вверх).
# Лицевая сторона (с табличкой) смотрит вдоль -X.
# При взгляде на лицевую сторону: 1 — верхняя правая, 2 — верхняя левая,
# 3 — нижняя левая, 4 — нижняя правая. z = высота ЦЕНТРА изолятора.
UPPER_HALF = 0.646   # конец верхней траверсы: 456.7·√2 мм
LOWER_HALF = 0.703   # конец нижней траверсы: 496.9·√2 мм

INSULATOR_OFFSETS = {
    "1": (-UPPER_HALF, 0.0, TRAVERSE_Z[0]),
    "2": ( UPPER_HALF, 0.0, TRAVERSE_Z[0]),
    "3": ( LOWER_HALF, 0.0, TRAVERSE_Z[1]),
    "4": (-LOWER_HALF, 0.0, TRAVERSE_Z[1]),
}
# Сдвиг центра STL изолятора от точки подвеса. Если origin в крюке — нули.
INSULATOR_ORIGIN = (0.0, 0.0, 0.0)

PLATE_Z    = 0.6     # высота центра таблички
PLATE_OFF    = 0.46  # от оси опоры до поверхности таблички — подгоните под модель

COLOR_STATE = {"black": "исправен", "brown": "износ", "red": "дефект"}
COLORS = {"black": (0.05, 0.05, 0.05),
          "brown": (0.45, 0.24, 0.10),
          "red":   (0.80, 0.05, 0.05)}
COLOR_NAMES = list(COLORS)
# ===============================================


def f(v):
    return f"{v:.6f}"


def rpy_from_direction(vx, vy, vz):
    """rpy, поворачивающие ось Z цилиндра вдоль вектора v."""
    n = math.sqrt(vx * vx + vy * vy + vz * vz)
    vx, vy, vz = vx / n, vy / n, vz / n
    ax, ay = -vy, vx
    if math.hypot(ax, ay) < 1e-9:
        return (math.pi, 0.0, 0.0) if vz < 0 else (0.0, 0.0, 0.0)
    angle = math.acos(max(-1.0, min(1.0, vz)))
    k = math.hypot(ax, ay)
    ax, ay = ax / k, ay / k
    sh, ch = math.sin(angle / 2), math.cos(angle / 2)
    x, y, z, w = ax * sh, ay * sh, 0.0, ch
    roll  = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw   = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (roll, pitch, yaw)


def support_model(name, x, y, yaw):
    return f'''    <model name="{name}">
      <static>true</static>
      <pose>{f(x)} {f(y)} 0 1.5708 0 {f(yaw + 0.785398)}</pose>
      <link name="link">
        <visual name="v"><geometry><mesh><uri>file://{SUPPORT_MESH}</uri><scale>{MESH_SCALE}</scale></mesh></geometry></visual>
        <collision name="c"><geometry><mesh><uri>file://{SUPPORT_MESH}</uri><scale>{MESH_SCALE}</scale></mesh></geometry></collision>
      </link>
    </model>
'''


def insulator_model(name, x, y, z, yaw, color):
    r, g, b = COLORS[color]
    return f'''    <model name="{name}">
      <static>true</static>
      <pose>{f(x)} {f(y)} {f(z)} 0 1.5708 {f(yaw)}</pose>
      <link name="link">
        <visual name="v">
          <geometry><mesh><uri>file://{INSULATOR_MESH}</uri><scale>{MESH_SCALE}</scale></mesh></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>
        <collision name="c"><geometry><mesh><uri>file://{INSULATOR_MESH}</uri><scale>{MESH_SCALE}</scale></mesh></geometry></collision>
      </link>
    </model>
'''


def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def _plate_sdf(name, pose, size, color):
    return f"""
  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{size}</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      <collision name="c">
        <geometry><box><size>{size}</size></box></geometry>
      </collision>
    </link>
  </model>
"""

def plate_models(name, x, y, yaw):
    R = 0.20261                  # расстояние от оси опоры до плоскости таблички
    A = math.radians(181.07)     # разворот таблички относительно направления линии
    px = x + R * math.cos(yaw + A - math.pi / 2)
    py = y + R * math.sin(yaw + A - math.pi / 2)
    pyaw = yaw + A
    return f"""
  <model name="{name}_plate">
    <static>true</static>
    <pose>{f(px)} {f(py)} 0.906764 0 0 {f(pyaw)}</pose>
    <link name="link">
      <visual name="blue">
        <pose>0 -0.003 0 1.5708 0 0</pose>
        <geometry><box><size>0.198 0.198 0.006</size></box></geometry>
        <material><ambient>0.1 0.2 0.85 1</ambient><diffuse>0.1 0.2 0.85 1</diffuse></material>
      </visual>
      <visual name="grey">
        <pose>0 0.003 0 1.5708 0 0</pose>
        <geometry><box><size>0.2 0.2 0.006</size></box></geometry>
        <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material>
      </visual>
    </link>
  </model>
"""
def wire_models(prefix, p1, p2):
    """Участок провода между нижними концами изоляторов: полилиния с провисом."""
    dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    sag = WIRE_SAG * length
    out, prev = [], p1
    for k in range(1, WIRE_SEG + 1):
        t = k / WIRE_SEG
        cur = (p1[0] + t * dx, p1[1] + t * dy, p1[2] + t * dz - 4 * sag * t * (1 - t))
        sx, sy, sz = cur[0] - prev[0], cur[1] - prev[1], cur[2] - prev[2]
        seg = math.sqrt(sx * sx + sy * sy + sz * sz)
        if seg > 1e-6:
            r, p, y = rpy_from_direction(sx, sy, sz)
            out.append(f'''    <model name="{prefix}_{k}">
      <static>true</static>
      <pose>{f((prev[0] + cur[0]) / 2)} {f((prev[1] + cur[1]) / 2)} {f((prev[2] + cur[2]) / 2)} {f(r)} {f(p)} {f(y)}</pose>
      <link name="link">
        <visual name="v">
          <geometry><cylinder><radius>{WIRE_R}</radius><length>{f(seg)}</length></cylinder></geometry>
          <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
        </visual>
      </link>
    </model>
''')
        prev = cur
    return out


def random_line(rng, half):
    """Направление и 3 опоры: соседние >= 1 м, крайние 5..10 м, всё в карте."""
    m = MAP_MARGIN + CONSOLE_HALF + 0.3
    for _ in range(3000):
        yaw = rng.uniform(0, 2 * math.pi)
        L  = rng.uniform(5.0, 10.0)
        d1 = rng.uniform(1.6, L - 1.6)
        d2 = L - d1
        cx, cy = math.cos(yaw), math.sin(yaw)
        x1 = rng.uniform(-half + m, half - m)
        y1 = rng.uniform(-half + m, half - m)
        pts = [(x1, y1), (x1 + d1 * cx, y1 + d1 * cy), (x1 + L * cx, y1 + L * cy)]
        if all(-half + m <= v <= half - m for p in pts for v in p):
            return pts, (d1, d2), yaw
    raise SystemExit("Линия не влезает в карту: увеличьте MAP_SIZE или уменьшите MAP_MARGIN")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--out", default="lep_world.sdf")
    ap.add_argument("--desc", default="world_description.json")
    args = ap.parse_args()

    rng = random.Random(args.seed)
    half = MAP_SIZE / 2.0

    pts, gaps, yaw = random_line(rng, half)

    # 12 цветов: по одному гарантированно на каждый цвет + 9 случайных
    colors = COLOR_NAMES + [rng.choice(COLOR_NAMES) for _ in range(9)]
    rng.shuffle(colors)

    ca, sa = math.cos(yaw), math.sin(yaw)

    # мировые координаты изоляторов: attach (подвес), center (центр STL), bottom (провод)
    insulators = {}
    for si, (sx, sy) in enumerate(pts):
        insulators[si] = {}
        for num, (ox, oy, oz) in INSULATOR_OFFSETS.items():
            ax_ = sx + ox * ca - oy * sa
            ay_ = sy + ox * sa + oy * ca
            center = (ax_ + INSULATOR_ORIGIN[0],
                      ay_ + INSULATOR_ORIGIN[1],
                      oz + INSULATOR_ORIGIN[2])
            bottom = (ax_, ay_, oz - INS_LEN)
            insulators[si][num] = {"attach": (ax_, ay_), "center": center, "bottom": bottom}

    # контроль границ карты
    for p in list(pts) + [v["center"] for si in insulators for v in insulators[si].values()]:
        if not (-half <= p[0] <= half and -half <= p[1] <= half):
            raise SystemExit("Объект вне карты ArUco — перезапустите с другим сидом")

    # ---------- SDF ----------
    sdf = [f'''<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="lep_random">
    <physics name="default" type="ode">
      <max_step_size>0.005</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <gravity>0 0 -9.8066</gravity>
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- Замените на свою модель пола с текстурой ArUco-маркеров -->
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{MAP_SIZE} {MAP_SIZE}</size></plane></geometry></collision>
        <visual name="v">
          <geometry><plane><normal>0 0 1</normal><size>{MAP_SIZE} {MAP_SIZE}</size></plane></geometry>
          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material>
        </visual>
      </link>
    </model>
''']

    for i, (x, y) in enumerate(pts):
        sdf.append(support_model(f"support_{i}", x, y, yaw))
        sdf.append(plate_models(f"plate_{i}", x, y, yaw))

    ci = 0
    for si in sorted(insulators):
        for num in sorted(insulators[si]):
            c = insulators[si][num]["center"]
            col = colors[ci]; ci += 1
            insulators[si][num]["color"] = col
            insulators[si][num]["state"] = COLOR_STATE[col]
            sdf.append(insulator_model(f"insulator_{si}_{num}", c[0], c[1], c[2], yaw, col))

    for si in range(2):
        for num in sorted(INSULATOR_OFFSETS):
            sdf.extend(wire_models(f"wire_{si}_{num}_s",
                                   insulators[si][num]["bottom"],
                                   insulators[si + 1][num]["bottom"]))

    sdf.append("  </world>\n</sdf>\n")
    with open(args.out, "w", encoding="utf-8") as fh:
        fh.write("".join(sdf))

    # ---------- эталонное описание мира (критерий 4.3) ----------
    fx, fy = -ca, -sa   # лицевая сторона смотрит против направления линии
    desc = {
        "aruco_map": {"size": MAP_SIZE, "origin": "центр карты совпадает с началом мира Gazebo"},
        "line_direction_deg": round(math.degrees(yaw), 3),
        "span_lengths_m": [round(gaps[0], 3), round(gaps[1], 3)],
        "color_state_table": COLOR_STATE,
        "supports": [],
    }
    for si, (x, y) in enumerate(pts):
        desc["supports"].append({
            "id": f"support_{si}",
            "base_center": [round(x, 4), round(y, 4), 0.0],
            "front_side_dir": [round(fx, 4), round(fy, 4)],
            "insulators": {
                num: {"number": int(num), "color": v["color"], "state": v["state"],
                      "center": [round(v["center"][0], 4), round(v["center"][1], 4),
                                 round(v["center"][2], 4)]}
                for num, v in sorted(insulators[si].items())
            },
        })
    with open(args.desc, "w", encoding="utf-8") as fh:
        json.dump(desc, fh, ensure_ascii=False, indent=2)

    hist = {c: colors.count(c) for c in COLOR_NAMES}
    print(f"Мир: {args.out}, описание: {args.desc}")
    print(f"Направление линии: {math.degrees(yaw):.1f}°, пролёты {gaps[0]:.2f} и {gaps[1]:.2f} м")
    for i, p in enumerate(pts):
        print(f"Опора {i}: x={p[0]:.2f}, y={p[1]:.2f}")
    print(f"Изоляторы: {hist} (всего 12, все три цвета есть), проводов: 8")


if __name__ == "__main__":
    main()