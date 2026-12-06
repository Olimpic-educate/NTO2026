# lep_inspection

См. [общую инструкцию](../../../README.md), разделы 5–8. Пакет ROS Noetic запускает `lep_inspection_node.py` и локальный `web_node.py` через `inspection.launch`. Оба используют `/insulators`; ни один не загружает `world_description.json`. Настройки полёта — `config/inspection.yaml`, геометрия и обработка изображения — `src/lep_inspection/vision.py`. Только SITL. Проверено офлайн, сквозной полёт ещё предстоит проверить.
