# Автономный робот-пылесос в ROS 2

## Обзор проекта

Проект симулирует робота-пылесоса в ROS 2 с Gazebo. Робот ездит по комнате, избегает препятствий с помощью лидара и строит карту с SLAM.

## Технологический стек

- ROS 2 Jazzy
- Ignition Gazebo
- Python 3
- slam_toolbox

## Компоненты

- **URDF-модель**: Робот с колесами, лидаром.
- **Мир Gazebo**: Комната с препятствиями.
- **Узлы ROS**:
  - mission_manager: Управляет движением.
  - safety_node: Защита от столкновений.
  - robot_state_publisher: Публикует TF.
  - ros_gz_bridge: Мост между Gazebo и ROS.
  - slam_toolbox: Строит карту.

## Установка и запуск

### Предварительные требования
- ROS 2 Jazzy
- slam_toolbox: `sudo apt install ros-jazzy-slam-toolbox`

### Сборка
```
cd ~/ros2_ws
colcon build --packages-select cleaning_robot
source install/setup.bash
```

### Запуск
```
ros2 launch cleaning_robot ignition_simulation.launch.py
```

### Активация SLAM
```
ros2 lifecycle set /slam_toolbox configure
ros2 lifecycle set /slam_toolbox activate
```

### Визуализация
```
rviz2
```

## Файлы проекта

- package.xml: Метаинформация
- setup.py: Entrypoints
- urdf/cleaning_robot.urdf: Модель робота
- worlds/cleaning_world.sdf: Мир Gazebo
- launch/ignition_simulation.launch.py: Запуск
- cleaning_robot/mission_manager.py: Логика движения
- cleaning_robot/safety_node.py: Безопасность
│   ├── ignition_simulation.launch.py    # Главный launch-файл
│   ├── simulation_old.launch.py         # Старая версия (не используется)
│   └── simulation.launch.py
│
├── cleaning_robot/
│   ├── __init__.py
│   ├── mission_manager.py               # Основная логика поведения (ГЛАВНЫЙ)
│   ├── safety_node.py                   # Защита от столкновений
│   ├── robot_state_publisher.py         # (используется из ROS2 пакета)
│   ├── odometry_publisher.py            # Дополнительная одометрия (опционально)
│   ├── world_publisher.py               # Публикация мира
│   ├── mock_scan_publisher.py           # Заглушка лидара (для тестирования)
│   ├── diff_drive_controller.py         # DiffDrive контроллер
│   └── webots_controller.py             # Старый контроллер для Webots
│
├── controllers/
│   ├── __init__.py
│   ├── diff_drive_controller/
│   │   └── __init__.py
│   └── ros2/
│       └── ros2.py                      # ROS контроллер для Webots (старый)
│
├── resource/
│   └── cleaning_robot                   # Ресурс пакета
│
└── test/
    ├── test_copyright.py
    ├── test_flake8.py
    └── test_pep257.py
```

---

## 12. Использованные технологии и концепции

### Роботика
- **Дифференциальный привод (Differential Drive)** - движение двумя независимыми колесами
- **Кинематика** - прямая (из скоростей → позиция) и обратная (траектория → скорости)
- **Одометрия** - интегрирование скоростей для оценки позиции
- **SLAM (Simultaneous Localization and Mapping)** - одновременная локализация и картирование
- **Сенсорное слияние** - использование лидара + одометрии

### ROS 2 концепции
- **Узлы (Nodes)** - отдельные процессы с собственным ROS context
- **Топики (Topics)** - асинхронная коммуникация pub/sub
- **Сервисы (Services)** - синхронная request/response коммуникация
- **Трансформации (TF2)** - управление координатными системами
- **Жизненный цикл (Lifecycle)** - управление состоянием узлов (unconfigured → configure → activate)
- **Переназначение топиков (Remappings)** - flexibilidad в архитектуре
- **Параметры (Parameters)** - конфигурация узлов

### Симуляция
- **Физический движок (ODE)** - реалистичная симуляция физики
- **Рендеринг (Ogre2)** - графическая визуализация
- **Плагины Gazebo** - расширение функциональности
- **Взаимодействие симулятор ↔ ROS** - через мосты

### Программирование
- **Объектно-ориентированное программирование (Python)** - классы для узлов
- **Обработка событий** - callbacks для подписок
- **Таймеры (Timers)** - периодическое выполнение (10Hz control loop)
- **Обработка исключений** - graceful shutdown

---

## 13. Команды для работы с проектом

```bash
# Сборка
colcon build --packages-select cleaning_robot

# Запуск симуляции
ros2 launch cleaning_robot ignition_simulation.launch.py

# Активация SLAM
ros2 lifecycle set /slam_toolbox configure
ros2 lifecycle set /slam_toolbox activate

# Мониторинг
ros2 node list
ros2 topic list
ros2 topic echo /model/cleaning_robot/scan
ros2 topic hz /model/cleaning_robot/scan

# Визуализация
rviz2

# Логирование
ros2 run rqt_console rqt_console

# TF мониторинг
ros2 run tf2_ros tf2_monitor

# Сохранение карты (если SLAM работает)
ros2 service call /slam_toolbox/save_map slam_toolbox_msgs/srv/SaveMap "{file_name: my_map}"
