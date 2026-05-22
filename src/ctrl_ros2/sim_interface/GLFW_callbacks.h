#pragma once
#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <Eigen/Dense>

class UIctr {
public:
    UIctr(mjModel* m, mjData* d);
    ~UIctr() = default;

    void iniGLFW();
    void createWindow(const char* title, bool saveVideo=false);
    void updateScene();
    void Close();

    void enableTracking() { isTrack = true; }
    bool runSim = true;

    // GLFW callbacks -> 转发
    void Keyboard(int key, int scancode, int act, int mods);
    void Mouse_button(int button, int act, int mods);
    void Mouse_move(double xpos, double ypos);
    void Scroll(double xoffset, double yoffset);

    GLFWwindow* window = nullptr;

private:
    mjModel* mj_model;
    mjData*  mj_data;

    mjvCamera cam;
    mjvOption opt;
    mjvScene  scn;
    mjrContext con;

    // ⭐ 关键：拖拽系统
    mjvPerturb pert;

    // selection
    int selbody = -1;
    int selgeom = -1;

    // profiler
    bool show_profiler = false;

    // 键盘交互状态
    bool show_help = false;                    // 显示帮助信息
    bool show_collision_info = false;          // 显示详细碰撞信息
    bool collision_display_mode = 0;           // 0=禁用, 1=点, 2=力, 3=两者
    
    // 力的交互状态
    bool force_mode = false;                   // 力施加模式
    bool apply_force_at_ee = false;            // 是否在末端施加力（默认质心）
    double force_magnitude = 100.0;              // 力的大小
    Eigen::Vector3f force_direction;           // 力的方向（归一化）
    bool mouse_force_active = false;           // 鼠标拖拽施力激活
    Eigen::Vector3f mouse_force_world = Eigen::Vector3f::Zero();
    float mouse_force_sensitivity = 250.0f;    // 鼠标拖拽力灵敏度
    
    // 可视化选项
    bool show_wireframe = false;
    bool show_axes = false;
    bool show_grid = false;
    
    // 鼠标状态
    bool button_left=false, button_middle=false, button_right=false;
    double lastx=0, lasty=0;

    bool isTrack = false;

    int width = 1200;
    int height = 900;
    
    // 私有方法
    void printHelpInfo();
    void updateCollisionStats();
    void applyForceToSelectedBody(const Eigen::Vector3f& override_force = Eigen::Vector3f::Zero(), bool at_ee = false);
};