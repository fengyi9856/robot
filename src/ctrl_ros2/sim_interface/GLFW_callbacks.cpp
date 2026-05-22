/*
This is part of OpenLoong Dynamics Control, an open project for the control of biped robot,
Copyright (C) 2024-2025 Humanoid Robot (Shanghai) Co., Ltd.
Feel free to use in any purpose, and cite OpenLoong-Dynamics-Control in any style, to contribute to the advancement of the community.
 <https://atomgit.com/openloong/openloong-dyn-control.git>
 <web@openloong.org.cn>
*/
#include "GLFW_callbacks.h"
#include <cstdio>

// ===== GLFW static callbacks =====
static void keyboard(GLFWwindow* w,int k,int s,int a,int m){
    ((UIctr*)glfwGetWindowUserPointer(w))->Keyboard(k,s,a,m);
}
static void mouse_button(GLFWwindow* w,int b,int a,int m){
    ((UIctr*)glfwGetWindowUserPointer(w))->Mouse_button(b,a,m);
}
static void mouse_move(GLFWwindow* w,double x,double y){
    ((UIctr*)glfwGetWindowUserPointer(w))->Mouse_move(x,y);
}
static void scroll(GLFWwindow* w,double x,double y){
    ((UIctr*)glfwGetWindowUserPointer(w))->Scroll(x,y);
}
static void close_cb(GLFWwindow* w){
    ((UIctr*)glfwGetWindowUserPointer(w))->Close();
}

// ===== ctor =====
UIctr::UIctr(mjModel* m, mjData* d)
: mj_model(m), mj_data(d)
{
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);
    mjv_defaultPerturb(&pert);
    force_direction << 0.0f, 0.0f, 0.0f;  // 初始化为零向量
}

// ===== init =====
void UIctr::iniGLFW(){
    if(!glfwInit()) mju_error("GLFW init failed");
}

void UIctr::createWindow(const char* title, bool){
    window = glfwCreateWindow(width,height,title,nullptr,nullptr);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    mjv_makeScene(mj_model,&scn,2000);
    mjr_makeContext(mj_model,&con,mjFONTSCALE_150);

    // camera
    cam.azimuth = 150;
    cam.elevation = -16;
    cam.distance = 3;
    cam.lookat[2] = 1.0;

    if(isTrack){
        cam.type = mjCAMERA_TRACKING;
        cam.trackbodyid = 1;
    }

    // callbacks
    glfwSetWindowUserPointer(window,this);
    glfwSetKeyCallback(window,keyboard);
    glfwSetMouseButtonCallback(window,mouse_button);
    glfwSetCursorPosCallback(window,mouse_move);
    glfwSetScrollCallback(window,scroll);
    glfwSetWindowCloseCallback(window,close_cb);
}

// ===== Helper: print help info =====
void UIctr::printHelpInfo(){
    printf("\n========== MuJoCo Interactive Controls ==========\n");
    printf("[Basic Controls]\n");
    printf("  SPACE         - Pause/Resume simulation\n");
    printf("  BACKSPACE     - Reset simulation\n");
    printf("  ESC           - Exit program\n");
    printf("\n[Visualization Toggles]\n");
    printf("  H             - Toggle help info\n");
    printf("  F2            - Toggle profiler\n");
    printf("  C             - Toggle contact points\n");
    printf("  V             - Toggle contact forces\n");
    printf("  M             - Toggle inertia display\n");
    printf("  J             - Toggle joints display\n");
    printf("  T             - Toggle tendons display\n");
    printf("  L             - Toggle lights display\n");
    printf("  G             - Toggle static geometry\n");
    printf("  B             - Toggle bounding boxes\n");
    printf("  W             - Toggle wireframe mode\n");
    printf("  A             - Toggle world axes\n");
    printf("\n[Contact Info]\n");
    printf("  I             - Toggle detailed contact info\n");
    printf("  P             - Print contact statistics\n");
    printf("\n[Force Interaction]\n");
    printf("  F             - Toggle force apply mode\n");
    printf("  E             - Toggle force location (Center/End Effector)\n");
    printf("\n[Mouse Controls]\n");
    printf("  Left drag     - Rotate view\n");
    printf("  Right drag    - Pan view\n");
    printf("  Scroll wheel  - Zoom view\n");
    printf("  Ctrl+Left drag - Move selected body\n");
    printf("  Left drag while force mode ON - apply force to selected body\n");
    printf("  Left click    - Select body\n");
    printf("===============================================\n\n");
}

// ===== 辅助函数：更新碰撞统计 =====
void UIctr::updateCollisionStats(){
    if(!show_collision_info) return;
    
    printf("\n----- Contact Statistics -----\n");
    printf("Total contacts: %d\n", mj_data->ncon);
    printf("Solver iterations: %d\n", *mj_data->solver_niter);
    
    if(mj_data->ncon > 0){
        printf("\nContact details:\n");
        double total_force = 0.0;
        for(int i = 0; i < mj_data->ncon; i++){
            mjContact* con = mj_data->contact + i;
            
            int geom1_id = con->geom1;
            int geom2_id = con->geom2;
            
            double force = 0.0;
            for(int j = 0; j < 6; j++){
                force += mj_data->efc_force[con->efc_address + j] * 
                        mj_data->efc_force[con->efc_address + j];
            }
            force = std::sqrt(force);
            total_force += force;
            
            if(i < 10){
                printf("  Contact #%d: geom%d <-> geom%d, force: %.3f N\n", 
                       i, geom1_id, geom2_id, force);
            }
        }
        printf("Total contact force: %.3f N\n", total_force);
    }
    printf("----------------------\n\n");
}

// ===== 辅助函数：施加力到选中物体 =====
void UIctr::applyForceToSelectedBody(const Eigen::Vector3f& override_force, bool at_ee){
    if(!force_mode || selbody < 0) return;
    
    // 在选中物体或其末端处施加力
    int body_id = selbody;
    
    // 创建力的向量
    mjtNum force[3];
    if(mouse_force_active && override_force.squaredNorm() > 0.0f){
        force[0] = (mjtNum)override_force.x();
        force[1] = (mjtNum)override_force.y();
        force[2] = (mjtNum)override_force.z();
    } else {
        Eigen::Vector3f dir_normalized = force_direction.normalized();
        force[0] = (mjtNum)(dir_normalized.x() * force_magnitude);
        force[1] = (mjtNum)(dir_normalized.y() * force_magnitude);
        force[2] = (mjtNum)(dir_normalized.z() * force_magnitude);
    }
    
    // 获取施加力的位置
    mjtNum point[3];
    
    if(at_ee || apply_force_at_ee){
        // 施加到末端执行器（Link6）
        // 使用 mj_name2id 查找 Link6 的 body ID
        int ee_body_id = mj_name2id(mj_model, mjOBJ_BODY, "Link6");
        if(ee_body_id >= 0){
            point[0] = mj_data->xpos[3*ee_body_id];
            point[1] = mj_data->xpos[3*ee_body_id + 1];
            point[2] = mj_data->xpos[3*ee_body_id + 2];
            body_id = ee_body_id;
        } else {
            // 如果找不到 Link6，使用选中物体的质心
            point[0] = mj_data->xpos[3*body_id];
            point[1] = mj_data->xpos[3*body_id + 1];
            point[2] = mj_data->xpos[3*body_id + 2];
        }
    } else {
        // 施加到选中物体的质心
        point[0] = mj_data->xpos[3*body_id];
        point[1] = mj_data->xpos[3*body_id + 1];
        point[2] = mj_data->xpos[3*body_id + 2];
    }
    
    // 施加力，显式设置零力矩
    mjtNum torque[3] = {0.0, 0.0, 0.0};
    mj_applyFT(mj_model, mj_data, force, torque, point, body_id, mj_data->qfrc_applied);
}

// ===== keyboard =====
void UIctr::Keyboard(int key,int,int act,int){
    if(act!=GLFW_PRESS) return;

    switch(key){
        case GLFW_KEY_SPACE: 
            runSim = !runSim; 
            break;

        case GLFW_KEY_BACKSPACE:
            mj_resetData(mj_model,mj_data);
            mj_forward(mj_model,mj_data);
            printf("Simulation reset\n");
            break;

        // ===== Help and info =====
        case GLFW_KEY_H:
            show_help = !show_help;
            if(show_help) printHelpInfo();
            break;

        case GLFW_KEY_P:
            updateCollisionStats();
            break;

        case GLFW_KEY_I:
            show_collision_info = !show_collision_info;
            printf("Detailed contact info: %s\n", show_collision_info ? "ON" : "OFF");
            break;

        // ===== Visualization toggles =====
        case GLFW_KEY_F2:
            show_profiler = !show_profiler;
            printf("Profiler: %s\n", show_profiler ? "ON" : "OFF");
            break;

        case GLFW_KEY_C:
            opt.flags[mjVIS_CONTACTPOINT] ^= 1;
            printf("Contact points: %s\n", opt.flags[mjVIS_CONTACTPOINT] ? "ON" : "OFF");
            break;

        case GLFW_KEY_V:
            opt.flags[mjVIS_CONTACTFORCE] ^= 1;
            printf("Contact forces: %s\n", opt.flags[mjVIS_CONTACTFORCE] ? "ON" : "OFF");
            break;

        case GLFW_KEY_M:
            opt.flags[mjVIS_INERTIA] ^= 1;
            printf("Inertia display: %s\n", opt.flags[mjVIS_INERTIA] ? "ON" : "OFF");
            break;

        case GLFW_KEY_J:
            opt.flags[mjVIS_JOINT] ^= 1;
            printf("Joints display: %s\n", opt.flags[mjVIS_JOINT] ? "ON" : "OFF");
            break;

        case GLFW_KEY_T:
            opt.flags[mjVIS_TENDON] ^= 1;
            printf("Tendons display: %s\n", opt.flags[mjVIS_TENDON] ? "ON" : "OFF");
            break;

        case GLFW_KEY_L:
            opt.flags[mjVIS_LIGHT] ^= 1;
            printf("Lights display: %s\n", opt.flags[mjVIS_LIGHT] ? "ON" : "OFF");
            break;

        case GLFW_KEY_G:
            opt.flags[mjVIS_STATIC] ^= 1;
            printf("Static geometry: %s\n", opt.flags[mjVIS_STATIC] ? "ON" : "OFF");
            break;

        case GLFW_KEY_B:
            opt.flags[mjVIS_CONTACTFORCE] ^= 1;
            printf("Bounding boxes: %s\n", opt.flags[mjVIS_CONTACTFORCE] ? "ON" : "OFF");
            break;

        case GLFW_KEY_W:
            show_wireframe = !show_wireframe;
            opt.flags[mjRND_WIREFRAME] = show_wireframe;
            printf("Wireframe mode: %s\n", show_wireframe ? "ON" : "OFF");
            break;

        case GLFW_KEY_A:
            show_axes = !show_axes;
            printf("Axes display: %s\n", show_axes ? "ON" : "OFF");
            break;

        // ===== Force interaction =====
        case GLFW_KEY_F:
            force_mode = !force_mode;
            printf("Force mode: %s (selected body ID: %d)\n", 
                   force_mode ? "ON" : "OFF", selbody);
            break;

        case GLFW_KEY_E:
            apply_force_at_ee = !apply_force_at_ee;
            printf("Force apply location: %s\n", 
                   apply_force_at_ee ? "End Effector (Link6)" : "Body Center");
            break;

        case GLFW_KEY_ESCAPE:
            runSim = false;
            break;
    }
}

// ===== mouse click =====
void UIctr::Mouse_button(int button,int act,int){
    button_left   = glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS;
    button_middle = glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_MIDDLE)==GLFW_PRESS;
    button_right  = glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_RIGHT)==GLFW_PRESS;

    glfwGetCursorPos(window,&lastx,&lasty);

    // ⭐ selection
    if(act==GLFW_PRESS){
        mjrRect viewport{0,0,0,0};
        glfwGetFramebufferSize(window,&viewport.width,&viewport.height);

        // 计算aspectratio和相对坐标
        mjtNum aspectratio = (mjtNum)viewport.width / viewport.height;
        mjtNum relx = lastx / viewport.width;
        mjtNum rely = (viewport.height - lasty) / viewport.height;
        
        mjtNum selpnt[3];
        int geomid[1], flexid[1], skinid[1];

        mjv_select(mj_model,mj_data,&opt,aspectratio,relx,rely,&scn,selpnt,geomid,flexid,skinid);

        selbody = geomid[0] >= 0 ? mj_model->geom_bodyid[geomid[0]] : -1;

        if(selbody>=0){
            printf("Selected body: %s (ID: %d)\n", 
                   mj_model->names + mj_model->name_jntadr[selbody], selbody);
            pert.select = selbody;
            pert.active = mjPERT_TRANSLATE;
        }

        if(button==GLFW_MOUSE_BUTTON_LEFT && force_mode && selbody>=0){
            mouse_force_active = true;
            mouse_force_world.setZero();
        }
    }

    if(button==GLFW_MOUSE_BUTTON_LEFT && act==GLFW_RELEASE){
        mouse_force_active = false;
        mouse_force_world.setZero();
    }
}

// ===== mouse move =====
void UIctr::Mouse_move(double xpos,double ypos){
    if(!button_left && !button_middle && !button_right) return;

    double dx = xpos-lastx;
    double dy = ypos-lasty;
    lastx=xpos; lasty=ypos;

    int w,h;
    glfwGetWindowSize(window,&w,&h);

    if(force_mode && mouse_force_active && selbody>=0 && button_left){
        Eigen::Vector3f cam_forward(
            scn.camera[0].forward[0],
            scn.camera[0].forward[1],
            scn.camera[0].forward[2]);
        Eigen::Vector3f cam_up(
            scn.camera[0].up[0],
            scn.camera[0].up[1],
            scn.camera[0].up[2]);
        Eigen::Vector3f cam_right = cam_forward.cross(cam_up);
        if(cam_right.norm() > 1e-6f) cam_right.normalize();

        Eigen::Vector3f drag((float)(dx / (double)w), (float)(-dy / (double)h), 0.0f);
        Eigen::Vector3f force_world = cam_right * drag.x() + cam_up * drag.y();

        if(force_world.squaredNorm() > 1e-8f){
            force_world.normalize();
            float drag_strength = std::sqrt((float)(dx*dx + dy*dy));
            mouse_force_world = force_world * (float)(force_magnitude * drag_strength * mouse_force_sensitivity / h);
        } else {
            mouse_force_world.setZero();
        }
        return;
    }

    bool shift = glfwGetKey(window,GLFW_KEY_LEFT_SHIFT)==GLFW_PRESS;
    bool ctrl  = glfwGetKey(window,GLFW_KEY_LEFT_CONTROL)==GLFW_PRESS;

    mjtMouse action;
    if(button_right)
        action = shift? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    else if(button_left)
        action = shift? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    else
        action = mjMOUSE_ZOOM;

    if(ctrl && selbody>=0){
        mjv_movePerturb(mj_model,mj_data,action,
                        dx/h,dy/h,&scn,&pert);
    }else{
        mjv_moveCamera(mj_model,action,dx/h,dy/h,&scn,&cam);
    }
}

// ===== scroll =====
void UIctr::Scroll(double,double y){
    mjv_moveCamera(mj_model,mjMOUSE_ZOOM,0,0.05*y,&scn,&cam);
}

// ===== render =====
void UIctr::updateScene(){
    mjrRect viewport{0,0,0,0};
    glfwGetFramebufferSize(window,&viewport.width,&viewport.height);

    // ⭐ perturb 生效
    mjv_applyPerturbPose(mj_model,mj_data,&pert,0);
    mjv_applyPerturbForce(mj_model,mj_data,&pert);

    // ⭐ 施加力
    if(force_mode && selbody >= 0){
        if(mouse_force_active && mouse_force_world.squaredNorm() > 1e-8f){
            applyForceToSelectedBody(mouse_force_world);
        } else if(!mouse_force_active && force_direction.squaredNorm() > 1e-8f){
            applyForceToSelectedBody();
        }
        // 如果没有有力，不施加任何力
    }

    mjv_updateScene(mj_model,mj_data,&opt,nullptr,&cam,mjCAT_ALL,&scn);
    mjr_render(viewport,&scn,&con);

    // overlay - basic status
    char buf[256];
    sprintf(buf,"Time: %.3f | Sim: %s", mj_data->time, runSim ? "RUNNING" : "PAUSED");
    mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,viewport,buf,nullptr,&con);

    // overlay - selected body and force status
    if(selbody >= 0){
        Eigen::Vector3f applied_force = Eigen::Vector3f::Zero();
        if(force_mode){
            if(mouse_force_active){
                applied_force = mouse_force_world;
            } else if(force_direction.squaredNorm() > 1e-8f){
                applied_force = force_direction.normalized() * (float)force_magnitude;
            }
        }

        sprintf(buf,"Selected: %s | Force: %s (mag: %.2f N)%s", 
                mj_model->names + mj_model->name_jntadr[selbody],
                force_mode ? "ON" : "OFF",
                force_magnitude,
                mouse_force_active ? " [drag]" : "");
        mjr_overlay(mjFONT_NORMAL,mjGRID_TOPRIGHT,viewport,buf,nullptr,&con);

        if(force_mode){
            char fbuf[256];
            sprintf(fbuf,"Applied F: [%.2f, %.2f, %.2f] N", 
                    applied_force.x(),
                    applied_force.y(),
                    applied_force.z());
            mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOMLEFT,viewport,fbuf,nullptr,&con);
        }
    }

    // overlay - profiler
    if(show_profiler){
        char p[256];
        sprintf(p,"Iter: %d\nContacts: %d\nConstraints: %d",
                *mj_data->solver_niter,
                mj_data->ncon,
                mj_data->nefc);
        mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOMLEFT,viewport,p,nullptr,&con);
    }

    // overlay - help hint
    if(!show_help){
        sprintf(buf,"Press H for help");
        mjr_overlay(mjFONT_SHADOW,mjGRID_BOTTOMRIGHT,viewport,buf,nullptr,&con);
    }

    glfwSwapBuffers(window);
    glfwPollEvents();
}

// ===== close =====
void UIctr::Close(){
    mjr_freeContext(&con);
    mjv_freeScene(&scn);
    glfwTerminate();
}