# swerve_plant

JointState echo 仿真 plant + Web 俯视图。本包只做仿真接口与可视化，不含控制器。

## 启动

```bash
source ~/workspace/sculptor_dazu_wbc/install/setup.bash
ros2 launch swerve_plant plant.launch.py
# Web: http://127.0.0.1:8765/
```

```bash
ros2 launch swerve_plant plant.launch.py enable_web:=false
ros2 launch swerve_plant plant.launch.py web_port:=8766
```

话题与关节名见 `config/swerve_plant.yaml`。外部节点（如控制器）需自行订阅/发布相同话题对接。

## 包内结构

```
swerve_plant/
├── joint_plant_node.py
├── web_server.py
├── config/swerve_plant.yaml
├── launch/plant.launch.py
└── web/
```

## 编译

```bash
colcon build --packages-select swerve_plant
```
