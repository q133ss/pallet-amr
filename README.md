# Складской робот с ИИ-диспетчером

[![Ввод команды, подъём груза и объезд препятствия в Gazebo](media/demo.gif)](media/warehouse-delivery.mp4)

На фразу «Забери третью коробку и оставь её в зоне B» локальная модель Qwen3 выдаёт задание **03 → B**. Робот находит тележку по метке ArUco, поднимает её, объезжает препятствие, оставляет груз в зоне B и возвращается на зарядку.

[Полная запись](media/warehouse-delivery.mp4) · [Зависимости](docs/setup.md) · [Запуск ИИ-диспетчера](docs/setup.md#свободные-команды) · [Проверка](docs/setup.md#проверка)

## Быстрый старт

Ubuntu 24.04, ROS 2 Jazzy и Gazebo Harmonic. Команды выполняются из корня репозитория.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch warehouse_amr warehouse.launch.py demo:=true
```

Быстрый старт отправляет готовое задание. Для команды как на GIF запустите [локальную модель](docs/setup.md#свободные-команды). Маршрут строит Nav2 по карте и данным лидара, для картирования есть SLAM Toolbox.
