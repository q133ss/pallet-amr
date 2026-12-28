# Зависимости и запуск

На Ubuntu 24.04 с установленным ROS 2 Jazzy установите пакеты проекта.

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-rviz2 \
  ros-jazzy-gz-ros2-control ros-jazzy-diff-drive-controller \
  ros-jazzy-joint-state-broadcaster ros-jazzy-robot-localization \
  ros-jazzy-slam-toolbox ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-cv-bridge python3-colcon-common-extensions python3-opencv python3-pil
source /opt/ros/jazzy/setup.bash
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

`ros2 launch warehouse_amr warehouse.launch.py demo:=true` запускает склад и сразу отправляет робота за грузом № 3. Для ручной команды запустите склад с `demo_obstacle:=true` вместо `demo:=true`. Во втором терминале подключите окружение и отправьте задание.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 run warehouse_amr deliver 'Доставь коробку №3 в зону B'
```

Через действие ROS 2 то же задание отправляется так.

```bash
ros2 action send_goal /warehouse/deliver warehouse_amr/action/Deliver \
  '{cargo_id: 3, destination: B}' --feedback
```

Добавьте `rviz:=true`, чтобы открыть карту и маршрут. Для запуска без окон используйте `gui:=false rviz:=false`. Чтобы вернуть груз на исходное место и повторить демонстрацию, перезапустите симуляцию.

## Карта склада

Демонстрация использует карту статической геометрии склада. Для построения карты запустите сцену с `mode:=slam rviz:=true` и задавайте цели в RViz по мере открытия проходов. Сохраните карту командой `ros2 run nav2_map_server map_saver_cli -f "$PWD/warehouse_map"`. Для навигации по ней укажите `mode:=nav map:="$PWD/warehouse_map.yaml"`.

## Проверка

В записанном прогоне тележка поднялась на **14,7 см**, робот объехал препятствие, разгрузил тележку в зоне B и остановился в **12 см** от центра зарядной станции. Полная миссия заняла **117,7 с симуляции**. Состояние зарядки моделируется. [Данные прогона](../media/verification.json)

Запустите чистую сцену с `gui:=false rviz:=false demo_obstacle:=true` и выполните `python3 tools/verify_mission.py /tmp/warehouse-verification.json` в терминале с окружением проекта. Скрипт отправит задание и сверит результат с положениями моделей в Gazebo.

Для записи добавьте `film:=true shadows:=true` и до отправки задания запустите `ros2 run warehouse_amr record_demo /tmp/warehouse-capture`. После возврата робота остановите запись через Ctrl+C. При установленных `ffmpeg` и `fonts-dejavu-core` команда `python3 tools/edit_showcase.py /tmp/warehouse-capture media` соберёт ролик и анимацию со вводом команды.

Основа шасси и конфигурация Nav2 взяты из [Autonomous Mobile Robot](https://github.com/q133ss/embedded-robotics-portfolio/tree/main/autonomous-mobile-robot) под лицензией MIT.
