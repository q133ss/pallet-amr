# Складской робот с подъёмником

[![Ввод команды, подъём груза и объезд препятствия в Gazebo](media/demo.gif)](media/warehouse-delivery.mp4)

Робот получает команду «Доставь коробку №3 в зону B», находит тележку по метке ArUco и заезжает под неё. Он поднимает груз, объезжает препятствие, опускает тележку в зоне B и возвращается на зарядку.

[Полная запись, 1:07](media/warehouse-delivery.mp4) · [Зависимости и запуск](docs/setup.md) · [Проверка](docs/setup.md#проверка)

## Быстрый старт

Ubuntu 24.04, ROS 2 Jazzy и Gazebo Harmonic. Команды выполняются из корня репозитория.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch warehouse_amr warehouse.launch.py demo:=true
```

Маршрут строит Nav2 по карте и данным лидара. Для построения своей карты есть режим SLAM Toolbox. Задания можно отправлять через ROS 2 или командой в терминале, как на GIF.
