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

## Свободные команды

ИИ-диспетчер запускает Qwen3-1.7B локально через llama-server. На Ubuntu 24.04 x64 можно использовать готовый выпуск для CPU. Вес модели около 1,8 ГБ. [Модель Qwen3](https://huggingface.co/Qwen/Qwen3-1.7B-GGUF) · [Документация llama-server](https://github.com/ggml-org/llama.cpp/blob/master/tools/server/README.md)

```bash
mkdir -p ~/.cache/pallet-amr-ai
cd ~/.cache/pallet-amr-ai
curl -fLO https://github.com/ggml-org/llama.cpp/releases/download/b13368/llama-b13368-bin-ubuntu-x64.tar.gz
tar -xzf llama-b13368-bin-ubuntu-x64.tar.gz
curl -fLO https://huggingface.co/Qwen/Qwen3-1.7B-GGUF/resolve/90862c4b9d2787eaed51d12237eafdfe7c5f6077/Qwen3-1.7B-Q8_0.gguf
./llama-b13368/llama-server -m Qwen3-1.7B-Q8_0.gguf --alias pallet-amr-qwen \
  --host 127.0.0.1 --port 8088 -c 2048 -t 4 -tb 4 -ngl 0 --jinja
```

Запустите склад с `demo_obstacle:=true`. В другом терминале с окружением проекта отправьте фразу.

```bash
ros2 run warehouse_amr deliver 'Забери третью коробку и оставь её в зоне B'
```

Модель возвращает номер груза и зону. Клиент сверяет их с фразой и передаёт задание через ROS 2. `--preview` показывает результат разбора без запуска робота, а `--llm` принудительно отправляет фразу модели. Короткая команда `3 B` работает сразу, без сервера модели.

### Примеры команд

- «В зону С, пожалуйста, перевези вторую коробку» → 02 → C.
- «Груз номер один нужен в зоне Б. Подвези его, пожалуйста» → 01 → B.
- «Когда будет удобно, доставь коробку под номером 03 в C» → 03 → C.
- «Поставь коробку 2 в зону B, как освободишься» → 02 → B.
- «Не перевози третью коробку в B» → задание не отправляется.

## Карта склада

Демонстрация использует карту статической геометрии склада. Для построения карты запустите сцену с `mode:=slam rviz:=true` и задавайте цели в RViz по мере открытия проходов. Сохраните карту командой `ros2 run nav2_map_server map_saver_cli -f "$PWD/warehouse_map"`. Для навигации по ней укажите `mode:=nav map:="$PWD/warehouse_map.yaml"`.

## Проверка

В записанном прогоне робот получил свободную команду, поднял тележку на **14,6 см**, объехал препятствие, опустил груз в зоне B и остановился в **13 см** от центра зарядной станции. Миссия заняла **118,1 с симуляции**. Состояние зарядки моделируется. [Данные прогона](../media/verification.json)

Запустите чистую сцену с `gui:=false rviz:=false demo_obstacle:=true` и выполните `python3 tools/verify_mission.py /tmp/warehouse-verification.json` в терминале с окружением проекта. Скрипт отправит задание и сверит результат с положениями моделей в Gazebo.

Чтобы проверить весь путь от свободной фразы до доставки, запустите тот же скрипт с `--observe` перед отправкой команды ИИ-диспетчеру. Он дождётся доставки груза № 03 в зону B и проверит подъём, объезд и возврат на базу.

Для записи добавьте `film:=true shadows:=true` и до отправки задания запустите `ros2 run warehouse_amr record_demo /tmp/warehouse-capture`. После возврата робота остановите запись через Ctrl+C. При установленных `ffmpeg` и `fonts-dejavu-core` команда `python3 tools/edit_showcase.py /tmp/warehouse-capture media` соберёт ролик и анимацию со вводом команды.

Основа шасси и конфигурация Nav2 взяты из [Autonomous Mobile Robot](https://github.com/q133ss/embedded-robotics-portfolio/tree/main/autonomous-mobile-robot) под лицензией MIT.
