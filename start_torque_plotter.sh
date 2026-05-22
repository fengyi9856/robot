#!/bin/bash
# 力矩实时绘图 - 快速启动脚本

echo "==========================================="
echo "机器人力矩实时绘制系统"
echo "==========================================="
echo ""

# 检查Python是否可用
if ! command -v python3 &> /dev/null; then
    echo "❌ 错误: 未找到python3,请先安装Python 3"
    exit 1
fi

# 检查matplotlib是否安装
if ! python3 -c "import matplotlib" 2>/dev/null; then
    echo "⚠️  matplotlib 未安装,正在尝试安装..."
    pip3 install matplotlib
fi

# 检查numpy是否安装
if ! python3 -c "import numpy" 2>/dev/null; then
    echo "⚠️  numpy 未安装,正在尝试安装..."
    pip3 install numpy
fi

echo ""
echo "✓ 环境检查完成"
echo ""
echo "选择运行模式:"
echo "  1) 演示模式 (推荐) - 自动生成模拟数据,无需ROS2"
echo "  2) ROS2模式 - 从实际仿真获取数据(需要编译)"
echo ""
read -p "请选择 (1 或 2): " choice

case $choice in
    1)
        echo ""
        echo "启动演示模式..."
        echo "提示: 窗口将显示6个关节的力矩实时曲线"
        echo ""
        python3 "$(dirname "$0")/scripts/torque_plotter_demo.py"
        ;;
    2)
        echo ""
        echo "启动ROS2模式..."
        echo "确保已经运行: colcon build && source install/setup.bash"
        echo ""
        source /opt/ros/humble/setup.bash
        source install/setup.bash 2>/dev/null || {
            echo "❌ 错误: 未找到install/setup.bash"
            echo "请先运行: colcon build"
            exit 1
        }
        python3 "$(dirname "$0")/src/ctrl_ros2/scripts/torque_plotter.py"
        ;;
    *)
        echo "❌ 无效选择"
        exit 1
        ;;
esac
