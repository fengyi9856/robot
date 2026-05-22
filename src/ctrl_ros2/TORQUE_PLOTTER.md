# 机器人力矩实时绘制系统

这个模块提供了机器人关节力矩指令的实时可视化功能。

## 功能特性

- **实时绘制**: 6个关节的力矩曲线同时显示
- **自适应缩放**: Y轴根据力矩范围自动调整
- **滚动时间窗口**: 始终显示最近10秒的数据
- **高性能**: 支持每秒最多3000个数据点的刷新
- **模块化设计**: 可以独立运行或集成到ROS2系统中

## 文件说明

### Python脚本

#### 1. `torque_plotter_demo.py` (演示版本)
一个独立的演示脚本,无需ROS2运行环境或C++编译。

```bash
python3 torque_plotter_demo.py
```

**特点**:
- 自动生成模拟的力矩数据
- 可以立即运行,无需任何依赖安装
- 理想用于测试和理解绘图功能

### C++源文件

#### 1. `torque_buffer.hpp` / `torque_buffer.cpp`
线程安全的力矩数据缓冲区类:
- 支持并发读写
- 自动旧数据丢弃(FIFO缓冲)
- 存储时间戳和6维力矩向量

#### 2. `mujoco_node.cpp` (修改)
在MuJoCo仿真主循环中增加力矩发布:
- 从控制器获取计算的力矩指令
- 发布为ROS消息
- 实时性: 与仿真同步

### ROS消息定义

#### `TorqueState.msg`
定义力矩状态消息:
```
float64 timestamp    # 仿真时间戳
float64[] torques    # 6个关节的力矩值 [N·m]
```

## 系统架构

```
MuJoCo Simulator
    ↓ (每个仿真步长)
Controller 计算力矩指令
    ↓
mujoco_node 发布 /torque_state 话题
    ↓
torque_plotter.py 订阅并绘制
    ↓
matplotlib 实时显示图表
```

## 使用方法

### 方法1: 运行演示版本(推荐快速测试)

```bash
# 无需任何编译或ROS2
python3 src/ctrl_ros2/scripts/torque_plotter_demo.py
```

这会显示一个实时更新的6个子图窗口,每个关节一个图。

### 方法2: 集成到ROS2系统中

1. **编译项目**:
```bash
cd /home/fy/ros2Project
source /opt/ros/humble/setup.bash
colcon build --packages-select ctrl_ros2
source install/setup.bash
```

2. **启动仿真和绘图节点**:
```bash
ros2 launch ctrl_ros2 torque_plot.launch.py
```

或分别启动:
```bash
# 终端1: 启动仿真
ros2 launch ctrl_ros2 mujoco_sim.launch.py

# 终端2: 启动绘图
ros2 run ctrl_ros2 torque_plotter.py
```

3. **监控ROS话题** (可选):
```bash
# 查看发布的力矩数据
ros2 topic echo /torque_state
```

## 界面说明

图表窗口显示6个子图:
- **左上**: 关节1 (肩部)
- **中上**: 关节2 
- **右上**: 关节3
- **左下**: 关节4 (腕部)
- **中下**: 关节5
- **右下**: 关节6

每个子图:
- **X轴**: 时间(秒),显示最近10秒
- **Y轴**: 力矩指令(N·m),自动缩放以显示完整范围
- **网格**: 便于读取数值
- **曲线**: 彩色线条表示该关节的力矩指令

## 数据说明

### 力矩限制

根据硬件配置,各关节的力矩限制为:
- 关节1-2: ±60 N·m
- 关节3: ±30 N·m
- 关节4-6: ±10 N·m

超出范围的指令会被自动限制。

### 更新率

- **仿真步频**: 1000Hz (mujoco_node)
- **发布频率**: 60Hz (torque_state话题)
- **显示刷新**: ~20Hz (matplotlib animation)

### 缓冲区大小

- **演示版本**: 600个数据点 (~10秒@60Hz)
- **ROS版本**: 3000个数据点 (~50秒@60Hz)

## 常见问题

### Q: 画面卡顿或刷新缓慢?
A: 这通常是matplotlib的性能问题,特别是在大窗口或低性能硬件上。尝试:
- 减小窗口大小
- 降低matplotlib中的blit功能
- 在高性能硬件上运行

### Q: 如何导出或保存数据?
A: 修改脚本以添加日志功能:
```python
# 在update_plot中添加
with open('torque_log.csv', 'a') as f:
    f.write(f"{self.current_time},{','.join(map(str, tau))}\n")
```

### Q: 能否同时显示目标力矩和实际力矩?
A: 可以!修改绘图脚本,在每个子图中添加多条线:
```python
line_cmd, = ax.plot([], [], 'b-', label='Command')
line_act, = ax.plot([], [], 'r--', label='Actual')
```

### Q: 如何改变刷新频率?
A: 修改FuncAnimation中的interval参数(单位:ms):
```python
FuncAnimation(..., interval=50)  # 20Hz
FuncAnimation(..., interval=100) # 10Hz  
```

## 技术细节

### 力矩计算

力矩由以下部分组成:

```
τ = τ_gravity + τ_command
  = NLE(q, dq) + J^T * F_end_effector
```

其中:
- NLE: 非线性效应(重力、科氏力等)
- J: 雅可比矩阵
- F: 末端执行器期望力/力矩

### 平滑滤波

对末端速度和力矩应用低通滤波以减少抖动:

```
x_filtered = α * x_new + (1-α) * x_prev
```

其中 α = 0.3

### 力矩率限制

防止过快的力矩变化:
- 最大变化率: 0.1 N·m/ms

## 扩展功能建议

1. **对比多条曲线**: 显示计划、命令和实际力矩
2. **力矩导数**: 显示力矩变化率(功率)
3. **统计信息**: 平均值、峰值、RMS等
4. **数据导出**: 保存为CSV/HDF5格式
5. **多关节对比**: 在一个图中显示多个关节
6. **频域分析**: FFT显示频率谱
7. **阈值告警**: 当力矩超过限制时警告

## 许可证

与ctrl_ros2项目相同的许可证(Apache 2.0)

## 联系方式

如有问题,请参考主项目文档或创建issue。
