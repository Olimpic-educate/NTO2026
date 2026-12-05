# fix_plate.py - финал: табличка привязана к yaw опоры, работает при любом seed
import re

src = open('generate_lep_world.py', encoding='utf-8').read()

new_func = '''def plate_models(name, x, y, yaw):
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
'''

pat = re.compile(r'^def plate_models\b.*?(?=^def |\Z)', re.M | re.S)
src2, n = pat.subn(new_func, src)
if n != 1:
    print("ОШИБКА: функция plate_models не найдена, файл не тронут")
else:
    open('generate_lep_world.py', 'w', encoding='utf-8').write(src2)
    print("OK: таблички привязаны к yaw линии (R=0.20261, A=181.07)")
