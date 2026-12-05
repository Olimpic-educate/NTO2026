# NTO Flying Robotics — обследование ЛЭП

Репозиторий содержит исходники генератора тестовой ЛЭП, скрипт настройки Clover 4 / Gazebo и ROS 1 пакет `lep_inspection` для обследования опор и публикации результатов в `/insulators`.

> **Статус интеграции симуляции.** Файлы генерации ЛЭП и настройки Clover сейчас ещё не объединены в один Gazebo world. `setup_sim.py` генерирует ArUco-карту и добавляет фронтальную камеру в Clover 4, но не запускает `generate_lep_world.py` и не переносит его модели опор/изоляторов в `lep_aruco.world`. Генератор ЛЭП, в свою очередь, создаёт отдельный SDF-мир с серым полом, без Clover/PX4 и без ArUco-карты. Поэтому перед сквозным испытанием нужно объединить геометрию ЛЭП с миром Clover + ArUco. До этого можно отдельно проверить генератор ЛЭП и отдельно — Clover, ArUco и камеру.

## Содержимое репозитория

```text
.
├── README.md
├── .gitignore
├── simulation/
│   ├── setup_sim.py              # генерирует ArUco map, патчит Clover launch и добавляет forward_camera
│   └── lep_project/
│       ├── generate_lep_world.py # генератор случайного мира ЛЭП
│       ├── run_gen.sh            # запускает отдельный Gazebo-мир ЛЭП
│       ├── models/
│       │   ├── support.stl
│       │   └── insulator.stl
│       └── вспомогательные check_*.py / fix_plate.py
└── ros/
    └── lep_inspection/           # catkin-пакет ROS Noetic
        ├── package.xml
        ├── CMakeLists.txt
        ├── launch/inspection.launch
        ├── config/inspection.yaml
        ├── scripts/lep_inspection_node.py
        └── README.md
```

`world_description.json` не хранится в репозитории: генератор создаёт его локально как эталонное описание случайного мира. ROS-нода не должна читать этот файл или использовать его координаты/цвета для распознавания.

## Требования

Инструкция рассчитана на Clover 4 VM:

- Ubuntu 20.04;
- ROS 1 Noetic;
- Gazebo Classic и PX4 SITL;
- catkin workspace `~/catkin_ws`;
- исходники Clover в `~/catkin_ws/src/clover`;
- пользователь VM по умолчанию `clover`.

В актуальной инструкции Clover симулятор запускается командой `roslaunch clover_simulation simulator.launch` после `source ~/catkin_ws/devel/setup.bash`; команда запускает Gazebo, PX4 SITL и Clover ROS nodes. См. [официальную инструкцию Clover по симуляции](https://clover.klever-doc.tech/en/simulation_usage.html).

Если в VM другой пользователь или Clover находится в другом каталоге, сначала поправьте пути в `simulation/setup_sim.py` и `simulation/lep_project/generate_lep_world.py`.

## 1. Получить репозиторий в Clover VM

Сначала отправьте проект в GitHub (см. раздел «Как добавить файлы в GitHub» ниже). Затем в терминале Clover VM:

```bash
cd ~
git clone https://github.com/Olimpic-educate/NTO2026.git nto-flying-robotics
```

Если репозиторий уже клонирован, вместо `git clone` выполните:

```bash
cd ~/nto-flying-robotics
git pull
```

## 2. Установить ROS-пакет в catkin workspace

Скопируйте пакет `lep_inspection` в `catkin_ws/src`:

```bash
cp -r ~/nto-flying-robotics/ros/lep_inspection ~/catkin_ws/src/
```

Убедитесь, что Clover ROS workspace существует:

```bash
ls ~/catkin_ws/src/clover
```

Соберите workspace:

```bash
source /opt/ros/noetic/setup.bash
cd ~/catkin_ws
catkin_make -j1
source ~/catkin_ws/devel/setup.bash
```

Проверьте, что ROS находит пакет:

```bash
rospack find lep_inspection
```

Команда должна вывести путь внутри `~/catkin_ws/src/lep_inspection`.

## 3. Подготовить файлы генератора ЛЭП

Генератор использует абсолютные пути `/home/clover/lep_project/models/support.stl` и `/home/clover/lep_project/models/insulator.stl`. Поэтому при стандартном пользователе VM `clover` скопируйте папку так:

```bash
mkdir -p ~/lep_project
cp -r ~/nto-flying-robotics/simulation/lep_project/. ~/lep_project/
```

Сгенерировать отдельный тестовый SDF-мир можно так:

```bash
cd ~/lep_project
python3 generate_lep_world.py --seed 42 --out lep_world_42.sdf
```

Или запустить генератор вместе с отдельным Gazebo:

```bash
cd ~/lep_project
chmod +x run_gen.sh
./run_gen.sh 42
```

`run_gen.sh` запускает отдельный Gazebo без Clover/PX4. Не используйте его одновременно с Clover simulator как способ запуска миссии. Это только отдельная проверка геометрии, пока миры не объединены.

## 4. Настроить Clover, ArUco-карту и фронтальную камеру

Скрипт `simulation/setup_sim.py` рассчитан на пути Clover по умолчанию и должен запускаться **внутри Clover VM**, после сборки catkin workspace. Он:

1. создаёт `lep_map.txt` с ArUco-маркерами;
2. копирует карту в пакет `aruco_pose`;
3. меняет настройки `aruco.launch` на эту карту и включает `aruco_map`;
4. вызывает `aruco_gen` и создаёт `lep_aruco.world`;
5. переключает `simulator.launch` на этот world;
6. добавляет `forward_camera` в `clover4.xacro`.

Запуск:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
python3 ~/nto-flying-robotics/simulation/setup_sim.py
```

Перед изменением исходников Clover скрипт создаёт резервные копии `*.bak` для файлов, которые патчит. Повторный запуск в целом рассчитан на уже настроенную среду, но после обновления Clover проверьте вывод скрипта и соответствие путей.

**Важно:** этот скрипт пока не добавляет опоры, изоляторы и провода из `generate_lep_world.py` в `lep_aruco.world`. Он также не копирует STL-модели в `/home/clover/lep_project` — этот шаг выполнен отдельно в разделе 3.

## 5. Запустить Clover SITL и проверить окружение

В первом терминале:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roslaunch clover_simulation simulator.launch 2>&1 | tee /tmp/sim.log
```

Во втором терминале проверьте наличие камеры, карты и сервисов:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash

rostopic list | grep -E 'forward_camera|main_camera'
rostopic info /forward_camera/image_raw
rostopic info /forward_camera/camera_info
rostopic hz /forward_camera/image_raw
rosservice list | grep -E 'get_telemetry|navigate|land'
rosrun tf tf_echo aruco_map forward_camera_optical_frame
```

Имена топиков и TF-frame должны совпадать с тем, что реально создано в URDF/Xacro. При необходимости измените параметры в `ros/lep_inspection/config/inspection.yaml`:

- `front_image_topic`;
- `front_info_topic`;
- `front_camera_frame`;
- `map_frame`.

До первого полёта откройте изображение:

```bash
rqt_image_view
```

Выберите `/forward_camera/image_raw` и убедитесь, что изображение действительно фронтальное, синяя табличка видна, а TF до `aruco_map` существует.

## 6. Запустить ноду обследования

После успешной проверки камеры и TF откройте ещё один терминал:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roslaunch lep_inspection inspection.launch
```

Нода должна перейти в состояние `IDLE`. Запуск миссии выполняется отдельно:

```bash
rosservice call /start_mission
```

Посмотреть результаты:

```bash
rostopic echo /insulators
rostopic echo /lep_inspection_node/status
```

Запрос остановки с попыткой возврата в точку старта и посадки:

```bash
rosservice call /stop_mission
```

`/kill_switch` — аварийный disarm в SITL, а не штатная посадка. Не используйте его для обычного завершения миссии.

Формат `/insulators` — `std_msgs/String`, в поле `data` передаётся JSON. Подробное описание параметров и ограничений находится в [`ros/lep_inspection/README.md`](ros/lep_inspection/README.md).

## 7. Что нужно завершить перед полноценным end-to-end тестом

- Объединить модели из случайного SDF ЛЭП с ArUco-world, который создаёт `setup_sim.py`, сохранив Clover/PX4 модель и корректную физику Gazebo.
- Проверить физический размер и расположение ArUco-карты относительно координат генератора ЛЭП.
- Убедиться, что `forward_camera` действительно публикует ожидаемые image/camera_info topics и имеет корректный TF.
- Проверить HSV-пороги, распознавание табличек, расстояния и координаты на реальных кадрах Gazebo.
- Только после этих проверок проводить полный полёт миссии.

Не считайте успешный запуск `roslaunch` подтверждением корректности распознавания всех 12 изоляторов: параметры зрения в `inspection.yaml` являются начальными и требуют калибровки на кадрах симуляции.

## Как добавить файлы в GitHub с Windows

### Вариант A — через GitHub Desktop (удобнее всего)

1. Установите и откройте GitHub Desktop, войдите в аккаунт.
2. `File → Clone repository` и выберите созданный репозиторий.
3. Распакуйте этот проектный архив в локальную папку репозитория так, чтобы `README.md`, `.gitignore`, `simulation/` и `ros/` оказались в корне локального репозитория.
4. В GitHub Desktop проверьте список Changes. Убедитесь, что добавлены STL-модели, `setup_sim.py`, файлы генератора и вся папка `ros/lep_inspection`.
5. В поле Summary напишите, например, `Add LEP simulator setup and ROS inspection node`.
6. Нажмите `Commit to main`, затем `Push origin`.

### Вариант B — через терминал

Клонируйте свой пустой репозиторий:

```bash
git clone <URL_ВАШЕГО_РЕПОЗИТОРИЯ>
cd <ПАПКА_РЕПОЗИТОРИЯ>
```

Скопируйте в эту папку содержимое подготовленного архива проекта. В корне должны появиться `README.md`, `.gitignore`, `simulation/` и `ros/`.

Проверьте изменения:

```bash
git status
git add README.md .gitignore simulation ros
git status
git commit -m "Add LEP simulator setup and ROS inspection node"
git push -u origin main
```

Если основная ветка называется не `main`, замените `main` на её фактическое имя.

Не добавляйте в Git:

- Clover VM `.ova`;
- каталоги `catkin_ws/build`, `devel`, `install`;
- временные `lep_world_*.sdf` и `world_description.json`;
- логи Gazebo и ROS.

STL-модели из проекта весят меньше лимита GitHub в 100 MB на один файл, поэтому обычный Git для них подходит; Git LFS не требуется.
