# Autonomous Harvesting Robot

Исследовательский прототип HUMAC для визуальной навигации и RGB-D-картирования на Jetson с ROS 1. Робот распознаёт макеты пальмовых стволов, направляется к ним и сохраняет их координаты.

[English README](README.md) · [Панель оператора](https://github.com/kemalgeldi/humac-robot-dashboard)

<img src="media/images/robot-prototype.jpg" alt="Робот HUMAC и макеты пальмовых стволов в лаборатории" width="500">

## Демонстрации

| Навигация робота | Панель оператора и распознавание |
| --- | --- |
| [![Робот движется между макетами стволов](media/images/navigation-preview.jpg)](media/videos/robot-navigation.mp4) | [![Панель оператора с камерой и картой](media/images/dashboard-preview.jpg)](media/videos/dashboard-perception.mp4) |
| [Видео навигации (75 с)](media/videos/robot-navigation.mp4) | [Видео панели (63 с)](media/videos/dashboard-perception.mp4) |

![Распознавание макетов пальмовых стволов моделью YOLO](media/images/tree-detection.jpg)

## Возможности

- Распознавание макетов пальмовых стволов с помощью обученной модели YOLOv8.
- Наведение по положению цели в кадре и остановка по порогу ширины рамки.
- Автомат состояний миссии для поиска, сближения, выдержки и манёвра.
- Расчёт координат стволов в системе `map` по совмещённым RGB-D кадрам и преобразованиям TF2.
- Хранение координат найденных стволов вместе с координатами GNSS в SQLite.
- Публикация маркеров RViz, изображения с разметкой и телеметрии миссии.

## Стек и структура репозитория

Python, ROS 1, Ultralytics YOLOv8, OpenCV, NumPy, TF2 и SQLite.

```text
visual_servo/
  package.xml                   Зависимости ROS
  CMakeLists.txt                Сборка catkin и установка узла
  scripts/unified_mapper.py     Основной контроллер и картирование
experiments/                    Три ранние версии навигации и картирования
media/                          Фото, превью и видео MP4
docs/MEDIA.md                   Сведения о медиа
requirements-reference.txt      Список Python-зависимостей
```

## Топики ROS

| Топик | Тип сообщения | Направление и назначение |
| --- | --- | --- |
| `/camera/color/image_raw` | `sensor_msgs/Image` | Вход · RGB-кадры |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | Вход · Совмещённые 16-битные кадры глубины |
| `/fix` | `sensor_msgs/NavSatFix` | Вход · Координаты GNSS |
| `/start_mission` | `std_msgs/String` | Вход · Команды миссии |
| `/emergency_stop` | `std_msgs/String` | Вход · Запросы программной остановки и снятия блокировки |
| `/cmd_vel` | `geometry_msgs/Twist` | Выход · Команды скорости платформы |
| `/yolo/detections` | `vision_msgs/Detection2DArray` | Выход · Топик сообщений распознавания |
| `/harvest_markers` | `visualization_msgs/MarkerArray` | Выход · Маркеры стволов на карте |
| `/current_state` | `std_msgs/String` | Выход · Метка состояния миссии |
| `/trees_done` | `std_msgs/Int32` | Выход · Счётчик завершённых выдержек |
| `/fps` | `std_msgs/Float32` | Выход · Частота обновления изображения с разметкой |
| `/gps/fps` | `sensor_msgs/NavSatFix` | Выход · Ретрансляция GNSS |
| `/camera/processed_hud` | `sensor_msgs/Image` | Выход · Изображение с разметкой |

### Метки состояний

| ID | Метка |
| --- | --- |
| 0 | `SEARCH` |
| 1 | `APPROACH` |
| 2 | `HARVEST` |
| 3 | `MANEUVER` |
| 4 | `MANUAL` |
| 5 | `STOPPED` |
| 6 | `PERMISSION` |
| 7 | `PAUSED` |

Узел запускается в состоянии `PERMISSION` и принимает команды `START`, `PAUSE`, `RESUME` и `RESET`. В состоянии `HARVEST` прототип ждёт три секунды и увеличивает счётчик.

## Быстрый запуск

Узел рассчитан на Jetson с ROS 1, топиками RGB-D камеры и преобразованиями TF2 в систему `map`. Веса модели YOLO и обучающий датасет хранятся отдельно от репозитория.

В совместимом Python-окружении с установленными зависимостями ROS поместите `visual_servo/` в `src/` рабочего пространства catkin. Веса нужны по пути `/model_weights/best.pt`, а каталог `/home/jetson/tree_database` должен быть доступен на запись.

Из корня рабочего пространства catkin, при запущенном ROS master и отключённом питании приводов:

```bash
catkin_make
source devel/setup.bash
rosrun visual_servo unified_mapper.py
```

### Безопасность

При стендовой проверке используйте один источник команд скорости. Для испытаний с включёнными приводами нужны тайм-аут команд на контроллере и независимая физическая аварийная остановка.

## Проверка исходников

GitHub Actions проверяет синтаксис Python, XML пакета ROS и локальные ссылки в документации.

```bash
python3 -m compileall -q visual_servo/scripts experiments
python3 -c "import xml.etree.ElementTree as ET; ET.parse('visual_servo/package.xml')"
```
