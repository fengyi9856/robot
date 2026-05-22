# 力矩实时绘制 - 快速开始指南

## 🚀 最快方式 (1 分钟)

在项目根目录运行:

```bash
./start_torque_plotter.sh
```

然后选择选项 `1` 进入演示模式。图表窗口会立即显示 6 个关节的实时力矩曲线。

## 📊 演示版本

### 直接运行

```bash
python3 src/ctrl_ros2/scripts/torque_plotter_demo.py
```

### 特点
- ✅ 无需 ROS2
- ✅ 无需编译 C++  
- ✅ 自动生成逼真的模拟力矩数据
- ✅ 支持所有操作系统

### 演示数据说明
- 每个关节有不同频率的正弦波运动
- 应用了现实的力矩限制 (60, 60, 30, 10, 10, 10 N·m)
- 添加了 1% 的高斯噪声模拟传感器噪声

## 🔧 与 ROS2 集成

### 前置条件
- 已安装 ROS 2 Humble
- 安装依赖: `pip3 install matplotlib numpy`

### 方法A: 使用 Launch 文件

```bash
# 终端 1: 启动仿真+绘图
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ctrl_ros2 torque_plot.launch.py
```

### 方法B: 分开启动

```bash
# 终端 1: 启动仿真节点
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ctrl_ros2 mujoco_sim.launch.py

# 终端 2: 启动绘图节点  
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 src/ctrl_ros2/scripts/torque_plotter.py
```

## 📈 图表说明

显示 2×3 网格，共 6 个子图，每个对应一个关节:

```
┌────────────────┬────────────────┬────────────────┐
│   关节1        │   关节2        │   关节3        │
│ (肩部展开)     │ (肩部伸缩)     │ (肘部)         │
├────────────────┼────────────────┼────────────────┤
│   关节4        │   关节5        │   关节6        │
│ (腕部旋转1)    │ (腕部旋转2)    │ (腕部旋转3)    │
└────────────────┴────────────────┴────────────────┘
```

每个子图显示:
- **蓝色曲线**: 控制指令的力矩
- **X轴**: 时间(秒), 显示最近10秒
- **Y轴**: 力矩值(N·m), 自动缩放
- **网格**: 便于数值读取

## ⚙️ 性能信息

| 参数 | 值 |
|------|-----|
| 仿真步长 | 1000 Hz |
| 力矩发布频率 | 60 Hz |
| 显示刷新频率 | ~20 Hz |
| 缓冲区容量 | 600-3000 点 |
| 时间窗口 | 10-50 秒 |

## 🔍 实时数据监控

查看发布的力矩话题:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /torque_state
```

输出示例:
```
---
timestamp: 123.456
torques:
- 12.34
- -5.67
- 8.90
- 2.11
- -1.22
- 0.33
---
```

## 💾 记录数据

### 方法1: 使用 ROS2 bag

```bash
# 记录话题
ros2 bag record /torque_state

# 回放数据
ros2 bag play rosbag2_*
```

### 方法2: Python 脚本存储 CSV

修改 `torque_plotter.py` 中的 `torque_callback`:

```python
def torque_callback(self, msg):
    # ... 现有代码 ...
    
    # 添加:
    if not hasattr(self, 'log_file'):
        self.log_file = open('torque_log.csv', 'w')
        self.log_file.write('time,tau1,tau2,tau3,tau4,tau5,tau6\n')
    
    self.log_file.write(f"{msg.timestamp},{','.join(map(str, msg.torques))}\n")
```

## 🎨 自定义选项

### 改变显示范围

编辑 `torque_plotter_demo.py`:

```python
# 改变显示窗口宽度 (秒)
self.axes[i].set_xlim([max(0, times[-1] - 20), times[-1] + 0.5])  # 改为20秒

# 改变 Y 轴范围
self.axes[i].set_ylim([-100, 100])  # 自定义范围
```

### 改变刷新频率

```python
# 在 FuncAnimation 中
FuncAnimation(..., interval=100)  # 改为 100ms (10Hz)
```

### 改变颜色

```python
self.colors = ['#FF5733', '#33FF57', ...]  # 使用十六进制颜色
```

## 🐛 故障排除

### 问题1: "No module named 'matplotlib'"

```bash
pip3 install matplotlib
```

### 问题2: "Cannot connect to ROS topics"

确保已执行:
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 问题3: 画面闪烁或卡顿

- 关闭其他应用释放资源
- 减小窗口大小
- 尝试 Qt 后端: `export MPLBACKEND=Qt5Agg`

### 问题4: 无法找到仿真数据

确认 `mujoco_node` 正在运行:
```bash
ros2 node list
ros2 topic list
```

## 📚 文件清单

```
/home/fy/ros2Project/
├── start_torque_plotter.sh           # 启动脚本
├── TORQUE_PLOTTER_QUICKSTART.md     # 本文件
├── src/ctrl_ros2/
│   ├── TORQUE_PLOTTER.md            # 详细文档
│   ├── scripts/
│   │   ├── torque_plotter_demo.py   # 演示版本
│   │   └── torque_plotter.py        # ROS2 版本
│   ├── msg/
│   │   └── TorqueState.msg          # 力矩消息定义
│   ├── include/
│   │   └── torque_buffer.hpp        # C++ 缓冲区类
│   ├── algorithm/
│   │   └── torque_buffer.cpp        # C++ 实现
│   └── launch/
│       └── torque_plot.launch.py    # Launch 文件
```

## 🎯 接下来做什么

1. **运行演示**: `./start_torque_plotter.sh` → 选择 1
2. **集成到项目**: 运行 `colcon build` 使用 ROS2 版本
3. **导出数据**: 使用 `ros2 bag record` 保存数据
4. **分析数据**: 导入 CSV 并用 Python/MATLAB 分析

## 📞 需要帮助?

- 查看详细文档: `TORQUE_PLOTTER.md`
- 查看源代码注释
- 运行 demo 版本测试基本功能

---

**提示**: 第一次运行可能较慢,因为 matplotlib 在初始化渲染后端。后续运行会快得多。
