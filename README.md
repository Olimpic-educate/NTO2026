# НТО 2026 · Летающая робототехника · A. Почти как на финале

Система обследования макета ЛЭП в Gazebo Classic + ROS 1 Noetic + Clover 4 SITL. Генератор создаёт три решётчатые опоры, двенадцать подвесных изоляторов и два пролёта по четыре провода. Нода ищет опоры по фронтальной камере, оценивает их координаты в `aruco_map`, классифицирует цвет и публикует результаты. Веб-интерфейс управляет миссией через ROS-сервисы.

**Статус:** генерация, синтаксис Python/XML/JS и геометрические тесты проверены локально. Полёт в Gazebo/PX4, реальные кадры и TF в конкретной VM ещё не проверены. Перед сдачей обязательны шаги 5–9. Проект предназначен только для симулятора, не для реального БПЛА.

## 1. Окружение

Установите образ Clover 4 (Ubuntu 20.04, ROS Noetic, Gazebo Classic, PX4 SITL) согласно [документации симуляции Clover](https://clover.klever-doc.tech/en/simulation_usage.html). Условие допускает разные платформы; этот проект рассчитан именно на Clover 4 и его API `simple_offboard`, а не проверен на Clover 5. Используйте поддерживаемый вашим организатором образ VMware/UTM. Внутри VM ожидается `~/catkin_ws/src/clover` с исходниками. Для другого пути укажите `--clover-root`.

Проверьте штатный симулятор до установки проекта: `source ~/catkin_ws/devel/setup.bash`, затем `roslaunch clover_simulation simulator.launch`. Убедитесь, что Gazebo открывается; завершите его Ctrl+C. Не запускайте два экземпляра одновременно.

## 2. Получение проекта

После загрузки исправленной версии в репозиторий команды:

```bash
cd ~
git clone https://github.com/Olimpic-educate/NTO2026.git nto-flying-robotics
cd ~/nto-flying-robotics/nto
```

Если вы получили исправленную версию ZIP, а не обновлённый репозиторий, распакуйте её, скопируйте исправленные `README.md` и каталог `nto/` в локальную копию репозитория и удалите перечисленные в `AUDIT.md` устаревшие файлы. **Пока архив не загружен, исходный GitHub содержит старые файлы.** Все команды ниже предполагают, что исправленная версия находится в `~/nto-flying-robotics`.

```bash
sudo apt update
sudo apt install python3-numpy python3-opencv python3-setuptools python3-catkin-pkg ros-noetic-cv-bridge ros-noetic-tf ros-noetic-tf2-ros ros-noetic-mavros-msgs
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
```

Зависимости Clover/PX4 должны уже присутствовать в образе. Если `apt` не работает из-за окончания поддержки Ubuntu 20.04/ROS Noetic, используйте репозитории и версии, настроенные в образе организатора, а не заменяйте ROS произвольной версией.

## 3. Сборка ROS-пакета

```bash
cd ~/nto-flying-robotics/nto
# Для старой копии пакета: сначала переместите её за пределы catkin_ws/src.
# Не оставляйте в src два пакета с одинаковым именем.
cp -r ros/lep_inspection ~/catkin_ws/src/
chmod +x ~/catkin_ws/src/lep_inspection/scripts/*.py
cd ~/catkin_ws
catkin_make -j1
source devel/setup.bash
rospack find lep_inspection
```

## 4. Генерация единого мира Clover + ArUco + ЛЭП

Выполнять при остановленном симуляторе.

```bash
source ~/catkin_ws/devel/setup.bash
cd ~/nto-flying-robotics/nto
python3 simulation/setup_sim.py
# Или воспроизводимый тест, не для подгонки алгоритма:
# python3 simulation/setup_sim.py --seed 42
```

Скрипт:

- создаёт регулярную карту из 225 маркеров DICT_4X4_250 размером 0,40 м, центры от -7 до +7 м с шагом 1 м; `aruco_map` совпадает с системой координат мира;
- вызывает штатный `aruco_gen`, проверяет число и координаты визуальных маркеров;
- добавляет геометрию ЛЭП в тот же world, сохраняя физику Clover;
- включает ArUco в `clover.launch` и `aruco.launch`, настраивает выбор карты и мира;
- добавляет фронтальную камеру 960×720 и фиксированный оптический TF в `clover4.xacro` (нижняя камера остаётся штатной);
- сохраняет исходные изменяемые launch/xacro в `*.nto.bak` при первом запуске.

Результаты: `~/catkin_ws/src/clover/clover_simulation/resources/worlds/lep_aruco.world`, `~/catkin_ws/src/clover/aruco_pose/map/lep_map.txt`, `simulation/world_description.json`. Последний файл — **только для проверки**, нода и UI его не читают. Seed записан в эталон. Повторный запуск генерирует новый мир; не меняйте seed, пока идёт миссия.

Если пути/макросы вашего образа отличаются, скрипт может завершиться ошибкой вместо молчаливого пропуска настройки. Сверьте фактическую версию Clover, не заменяйте неизвестные файлы вслепую. Проверены интерфейсы upstream Clover: [simulator.launch](https://github.com/CopterExpress/clover/blob/master/clover_simulation/launch/simulator.launch), [aruco.launch](https://github.com/CopterExpress/clover/blob/master/clover/launch/aruco.launch), [камера](https://github.com/CopterExpress/clover/blob/master/clover_description/urdf/sensors/rpi_cam.urdf.xacro), [camera_sensor](https://github.com/CopterExpress/clover/blob/master/clover_description/urdf/camera_sensor.urdf.xacro).

Для отдельного теста геометрии, без полёта:

```bash
cd ~/nto-flying-robotics/nto/simulation/lep_project
bash run_gen.sh 42
```

Это отдельный Gazebo, **не** запуск миссии.

## 5. Запуск симулятора и проверка камер

Терминал 1:

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch clover_simulation simulator.launch 2>&1 | tee /tmp/nto-sim.log
```

Терминал 2:

```bash
source ~/catkin_ws/devel/setup.bash
rostopic list | grep -E 'main_camera|forward_camera|aruco'
rostopic hz /main_camera/image_raw
# Ctrl+C, затем:
rostopic hz /forward_camera/image_raw
# Ctrl+C, затем:
rostopic echo -n 1 /main_camera/camera_info
rostopic echo -n 1 /forward_camera/camera_info
rosrun tf tf_echo base_link forward_camera_optical
# Ctrl+C, затем:
rosservice list | grep -E 'get_telemetry|navigate|land|mavros/cmd/command'
rosservice call /get_telemetry "frame_id: 'aruco_map'"
```

В upstream Clover optical frame называется `forward_camera_optical` (без `_frame`); leading slash в заголовке убирается. Проверьте фактический `header.frame_id` и TF. Нижняя камера должна смотреть вниз, фронтальная — вдоль +X корпуса. Откройте обе в `rqt_image_view` (если он установлен) или через доступный image viewer. При необходимости отдельно проверьте `rosrun tf tf_echo aruco_map forward_camera_optical` после взлёта: на земле ArUco может не определяться. Система сначала пытается получить `aruco_map` до взлёта; если маркеры не видны на земле, предусмотрен вертикальный старт в `body` с использованием штатной локализации Clover, затем захват `aruco_map` на высоте. В горизонтальном полёте используется только `aruco_map`.

## 6. Миссия и веб-интерфейс

Терминал 3:

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch lep_inspection inspection.launch
```

Откройте браузер **внутри VM**: `http://127.0.0.1:8088/`. Для другого порта: `roslaunch lep_inspection inspection.launch web_port:=8090`. Сервер слушает только loopback. Никаких внешних JS-библиотек, Flask, интернета или rosbridge для UI не требуется.

- **Старт**: запуск миссии уже работающей ROS-ноды; блокируется во время миссии.
- **Стоп**: прекращает поиск/осмотр, выполняет возврат и одну посадку (при недоступной навигации — попытка посадки на месте).
- **Kill switch**: аварийная команда disarm PX4 SITL через MAVROS (`MAV_CMD_COMPONENT_ARM_DISARM`, force magic). Если PX4 отклоняет команду, предпринимается штатный возврат и посадка. Только симуляция. Не используйте для обычного завершения.

В терминале 4 можно отдельно смотреть топик:

```bash
source ~/catkin_ws/devel/setup.bash
rostopic echo /insulators
```

Альтернативное управление без браузера:

```bash
rosservice call /start_mission
rosservice call /stop_mission
# Только в аварийной проверке, в SITL:
# rosservice call /kill_switch
```

## 7. Алгоритм и формат результатов

Генератор задаёт локальную ось +X вдоль линии, +Z вверх. Синяя сторона смотрит в -X. Направление вправо для наблюдателя перед табличкой — -Y. Изоляторы: 1 = верх справа, 2 = верх слева, 3 = низ слева, 4 = низ справа. Консоли на ±0,60 м, высоты 1,20 и 0,90 м. Середина изолятора на 0,075 м ниже точки подвеса. Плоскость синей стороны на высоте 0,60 м, смещена наружу от центра на 0,2351 м. Эти постоянные размеры допустимо использовать, случайные координаты и цвета — нет.

1. Поиск по сетке на высоте 2,2 м с обзором в четырёх направлениях. Выделение синего четырёхугольника, IPPE PnP по известному размеру 0,2 м, проверка физической вертикали, оценка направления и центра основания. Дополнительная оценка дальности через пересечение луча с плоскостью высоты таблички.
2. Преобразование оптических координат в `aruco_map` по TF на момент кадра. Объединение соседних наблюдений в треки и медианная фильтрация координат. Подтверждение минимум тремя кадрами.
3. Порядок обхода — по направлению от синей стороны первой опоры вдоль линии. Перелёт между точками над всеми конструкциями, снижение сбоку от линии. Осмотр с двух передних косых ракурсов; при необходимости — с заднего, сохраняя номера по ранее обнаруженному направлению лицевой стороны.
4. Проекция четырёх известных относительных позиций в изображение, HSV-классификация цвета в окрестности проекции, голосование минимум по четырём кадрам. Если уверенность недостаточна — запись не публикуется. Метод требует калибровки на кадрах Gazebo.
5. Возврат на исходную позицию, одна штатная команда посадки, проверка disarm. `FINISHED` — 3 подтверждённые опоры и 12 записей; это **не гарантия** точности распознавания. `FINISHED_PARTIAL`, `FAILED_RETURN`, `LANDING_FAILED`, `STOPPED`, `KILLED` — отдельные состояния.

`/insulators` имеет тип `std_msgs/String`, latched snapshot JSON. Например, структура (числа условные):

```json
{"schema_version":1,"frame_id":"aruco_map","mission_status":"INSPECT P01","active":true,"supports_detected":1,"insulators_detected":1,"supports":[{"id":"P01","x":1.23,"y":-0.45,"front_direction":[-1,0]}],"insulators":[{"support_id":"P01","support_x":1.23,"support_y":-0.45,"number":1,"color":"red","state":"Дефект"}]}
```

Все записи одной опоры используют одну оценку координат; ключ `(support_id, number)` не дублируется. GUI получает этот snapshot через ROS-подписку и HTTP; схема проводов реконструируется по обнаруженным опорам (четыре линии показаны схематически, т.к. верхний и нижний провод в 2D совпадают). АрUco на карте — фиксированная конфигурация сетки, не эталон обнаружения.

## 8. Проверки перед сдачей

Офлайн (из каталога `nto`):

```bash
python3 -m unittest discover -s tests -v
```

Тесты проверяют 150 seed, число моделей и цветов, расстояния, ориентацию, номера, концы проводов, воспроизводимость, объединение SDF, PnP на синтетических проекциях, нумерацию спереди/сзади и классификацию чистых цветовых областей. Эти тесты не заменяют полёт.

После реальной миссии, отдельно от ноды:

```bash
cd ~/nto-flying-robotics/nto
python3 tests/capture_results.py results.json
python3 tests/evaluate.py simulation/world_description.json results.json
```

Оценщик сопоставляет обнаруженные опоры с эталонными взаимно однозначно: максимум пар в допуске 0,2 м, затем минимум суммарной ошибки. Отдельно считает номера/цвета/состояния. Не импортировать его в ноду. Проверить минимум 5 разных случайных миров, зафиксировать seed, отчёт и случаи отказов. Желательно довести до 3/3 и 12/12 без корректировки порогов под конкретный seed.

Проверить также вручную:

- Осмотреть модель опоры с четырёх сторон, проверить соединения, материалы, опорные пластины и отсутствие просвечивания синей стороны.
- Посмотреть все 12 изоляторов с камеры. При недостоверной классификации калибровать `vision.py` на серии **разных** миров, не использовать эталон в миссии.
- Проверить свежесть `CameraInfo`, TF, качество ArUco на краях карты, в точке посадки и на высотах осмотра.
- Проверить запуск, недоступность кнопки «Старт» в активной миссии, «Стоп» и отдельно Kill switch на новом тесте.
- Убедиться, что дрон не задевает опоры/провода, возвращается домой, реально дизармится. При ошибках сначала исправить интеграцию.

## 9. Сдача

Запишите видео настоящей миссии (не имитацию): в кадре одновременно Gazebo с постоянно видимым дроном, терминал с `roslaunch lep_inspection inspection.launch`, вывод `/insulators` и браузер. Не закрывайте Gazebo за окнами терминалов; удобно записывать весь экран OBS. Сохраните ссылку на видео в README, когда оно снято. Не публикуйте приватные данные или токены.

Формат ответа в системе НТО:

```text
https://github.com/Olimpic-educate/NTO2026 <контакт Telegram или VK>
```

Перед отправкой убедитесь, что репозиторий публичный или доступен `@bart02`, а в корне находится этот README. Контакт и ссылка на фактическую видеозапись добавляются командой; здесь они не придуманы.

## Структура

```text
README.md
AUDIT.md
nto/
  simulation/setup_sim.py
  simulation/lep_project/generate_lep_world.py
  simulation/lep_project/run_gen.sh
  ros/lep_inspection/
    package.xml, CMakeLists.txt, setup.py
    config/inspection.yaml, launch/inspection.launch
    src/lep_inspection/vision.py
    scripts/lep_inspection_node.py, scripts/web_node.py
    web/index.html
  tests/test_offline.py, evaluate.py, capture_results.py
```
