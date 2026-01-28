/**
 * @file hexapod_core.c
 * @brief 六足机器人核心控制实现
 */

#include "hexapod_core.h"
#include "hexapod_math.h"
#include <string.h>

/* 静态函数声明 */
static void compute_leg_ik(hexapod_t *robot, leg_index_t leg_index);
static void update_servos(hexapod_t *robot);

/**
 * @brief 初始化六足机器人
 */
bool hexapod_init(hexapod_t *robot, const leg_config_t *configs)
{
    if (!robot || !configs) {
        return false;
    }
    
    /* 清零 */
    memset(robot, 0, sizeof(hexapod_t));
    
    /* 复制腿部配置 */
    memcpy(robot->leg_configs, configs, sizeof(leg_config_t) * CNT_LEGS);
    
    /* 初始化控制状态 */
    robot->state.robot_on = false;
    robot->state.prev_robot_on = false;
    robot->state.balance_mode = false;
    robot->state.gait_type = GAIT_RIPPLE_12;
    robot->state.gait_step = 0;
    robot->state.leg_lift_height = DEFAULT_LEG_LIFT_HEIGHT;
    robot->state.speed_control = DEFAULT_GAIT_SPEED;
    
    /* 初始化步态 */
    hexapod_gait_init();
    hexapod_gait_select(GAIT_RIPPLE_12, &robot->state);
    
    /* 初始化腿部角度 */
    for (int i = 0; i < CNT_LEGS; i++) {
        robot->state.coxa_init_angle[i] = configs[i].coxa_angle;
    }
    
    /* 初始化硬件 */
    if (!hal_servo_init()) {
        return false;
    }
    
    hal_debug_init();
    
    robot->initialized = true;
    robot->servos_enabled = false;
    robot->last_update_time = hal_get_tick_ms();
    
    hal_debug_printf("Hexapod initialized\r\n");
    
    return true;
}

/**
 * @brief 使能/禁用舵机
 */
void hexapod_enable_servos(hexapod_t *robot, bool enable)
{
    if (!robot) return;
    
    robot->servos_enabled = enable;
    
    if (!enable) {
        hal_servo_free_all();
    }
}

/**
 * @brief 设置机身位置
 */
void hexapod_set_body_position(hexapod_t *robot, const coord3d_t *pos)
{
    if (!robot || !pos) return;
    robot->state.body_pos = *pos;
}

/**
 * @brief 设置机身旋转
 */
void hexapod_set_body_rotation(hexapod_t *robot, const coord3d_t *rot)
{
    if (!robot || !rot) return;
    robot->state.body_rot = *rot;
}

/**
 * @brief 设置行走参数
 */
void hexapod_set_travel(hexapod_t *robot, const coord3d_t *travel)
{
    if (!robot || !travel) return;
    robot->state.travel_length = *travel;
}

/**
 * @brief 设置抬腿高度
 */
void hexapod_set_leg_lift_height(hexapod_t *robot, int16_t height)
{
    if (!robot) return;
    robot->state.leg_lift_height = height;
}

/**
 * @brief 设置步态类型
 */
void hexapod_set_gait(hexapod_t *robot, gait_type_t gait_type)
{
    if (!robot) return;
    hexapod_gait_select(gait_type, &robot->state);
}

/**
 * @brief 设置平衡模式
 */
void hexapod_set_balance_mode(hexapod_t *robot, bool enable)
{
    if (!robot) return;
    robot->state.balance_mode = enable;
}

/**
 * @brief 紧急停止
 */
void hexapod_emergency_stop(hexapod_t *robot)
{
    if (!robot) return;
    
    robot->state.robot_on = false;
    robot->state.travel_length.x = 0;
    robot->state.travel_length.y = 0;
    robot->state.travel_length.z = 0;
    
    hal_servo_free_all();
}

/**
 * @brief 获取当前状态
 */
const control_state_t* hexapod_get_state(const hexapod_t *robot)
{
    if (!robot) return NULL;
    return &robot->state;
}

/**
 * @brief 计算单腿逆运动学
 */
static void compute_leg_ik(hexapod_t *robot, leg_index_t leg_index)
{
    if (!robot || leg_index >= CNT_LEGS) return;
    
    /* 获取步态序列位置 */
    coord3d_t gait_pos;
    int16_t lift_height;
    
    hexapod_gait_sequence(&robot->state, leg_index, &gait_pos, &lift_height);
    
    /* 计算目标足端位置 */
    coord3d_t target_foot;
    const leg_config_t *cfg = &robot->leg_configs[leg_index];
    
    /* 初始位置 + 步态偏移 */
    target_foot.x = cfg->init_pos_x + gait_pos.x;
    target_foot.y = cfg->init_pos_y + gait_pos.y;
    target_foot.z = cfg->init_pos_z + gait_pos.z;
    
    /* IK解算 */
    ik_solution_t solution;
    bool ok = hexapod_ik_complete(&target_foot,
                                 &robot->state.body_pos,
                                 &robot->state.body_rot,
                                 leg_index,
                                 cfg,
                                 &solution);
    
    if (ok && robot->servos_enabled) {
        /* 设置舵机角度 */
        uint8_t servo_id_coxa = hal_get_servo_id(leg_index, 0);
        uint8_t servo_id_femur = hal_get_servo_id(leg_index, 1);
        uint8_t servo_id_tibia = hal_get_servo_id(leg_index, 2);
        
        hal_servo_set_angle(servo_id_coxa, solution.coxa_angle, 
                           robot->state.speed_control);
        hal_servo_set_angle(servo_id_femur, solution.femur_angle,
                           robot->state.speed_control);
        hal_servo_set_angle(servo_id_tibia, solution.tibia_angle,
                           robot->state.speed_control);
    }
}

/**
 * @brief 更新所有舵机
 */
static void update_servos(hexapod_t *robot)
{
    if (!robot || !robot->servos_enabled) return;
    
    /* 批量更新所有腿 */
    for (leg_index_t i = 0; i < CNT_LEGS; i++) {
        compute_leg_ik(robot, i);
    }
}

/**
 * @brief 主控制循环
 */
void hexapod_update(hexapod_t *robot)
{
    if (!robot || !robot->initialized) return;
    
    uint32_t current_time = hal_get_tick_ms();
    uint32_t elapsed = current_time - robot->last_update_time;
    
    /* 控制周期检查 */
    if (elapsed < CONTROL_LOOP_PERIOD_MS) {
        return;
    }
    
    robot->last_update_time = current_time;
    
    /* 检查电池电压 */
    if (!hal_check_battery()) {
        hal_debug_printf("Low battery!\r\n");
        hexapod_emergency_stop(robot);
        return;
    }
    
    /* 读取输入 */
    hal_input_update(&robot->state);
    
    /* 机器人开关状态变化处理 */
    if (robot->state.robot_on && !robot->state.prev_robot_on) {
        /* 从关闭到开启 */
        hal_debug_printf("Robot ON\r\n");
        robot->servos_enabled = true;
    }
    else if (!robot->state.robot_on && robot->state.prev_robot_on) {
        /* 从开启到关闭 */
        hal_debug_printf("Robot OFF\r\n");
        robot->servos_enabled = false;
        hal_servo_free_all();
    }
    
    robot->state.prev_robot_on = robot->state.robot_on;
    
    /* 如果机器人开启 */
    if (robot->state.robot_on) {
        /* 检查是否需要步进 */
        bool need_step = (robot->state.travel_length.x != 0) ||
                        (robot->state.travel_length.y != 0) ||
                        (robot->state.travel_length.z != 0);
        
        if (need_step || robot->state.force_gait_step_cnt) {
            /* 步态步进 */
            hexapod_gait_step(&robot->state);
            
            if (robot->state.force_gait_step_cnt > 0) {
                robot->state.force_gait_step_cnt--;
            }
        }
        
        /* 更新舵机 */
        update_servos(robot);
    }
}

/**
 * @brief 执行单步
 */
void hexapod_single_step(hexapod_t *robot)
{
    if (!robot) return;
    
    hexapod_gait_step(&robot->state);
    update_servos(robot);
}

/**
 * @brief 获取腿部XZ平面长度
 */
uint16_t hexapod_get_legs_xz_length(const hexapod_t *robot)
{
    if (!robot) return 0;
    
    /* 使用第一条腿的初始位置计算 */
    const leg_config_t *cfg = &robot->leg_configs[LEG_RR];
    int32_t x = cfg->init_pos_x;
    int32_t z = cfg->init_pos_z;
    
    return (uint16_t)hexapod_sqrt(x * x + z * z);
}

/**
 * @brief 调整腿部位置
 */
void hexapod_adjust_leg_positions(hexapod_t *robot, uint16_t xz_length)
{
    if (!robot || xz_length == 0) return;
    
    uint16_t current_length = hexapod_get_legs_xz_length(robot);
    if (current_length == 0) return;
    
    /* 按比例缩放所有腿的初始位置 */
    int32_t scale = (int32_t)xz_length * 100 / current_length;
    
    for (int i = 0; i < CNT_LEGS; i++) {
        leg_config_t *cfg = &robot->leg_configs[i];
        cfg->init_pos_x = (cfg->init_pos_x * scale) / 100;
        cfg->init_pos_z = (cfg->init_pos_z * scale) / 100;
    }
}

/**
 * @brief 重置腿部初始角度
 */
void hexapod_reset_leg_init_angles(hexapod_t *robot)
{
    if (!robot) return;
    
    for (int i = 0; i < CNT_LEGS; i++) {
        robot->state.coxa_init_angle[i] = robot->leg_configs[i].coxa_angle;
    }
}

/**
 * @brief 旋转腿部初始角度
 */
void hexapod_rotate_leg_init_angles(hexapod_t *robot, int16_t delta_angle)
{
    if (!robot) return;
    
    for (int i = 0; i < CNT_LEGS; i++) {
        robot->state.coxa_init_angle[i] += delta_angle;
    }
}

/**
 * @brief 调整到机身高度
 */
void hexapod_adjust_to_body_height(hexapod_t *robot)
{
    if (!robot) return;
    
    /* 根据机身高度调整所有腿的Y坐标 */
    for (int i = 0; i < CNT_LEGS; i++) {
        robot->leg_configs[i].init_pos_y = -robot->state.body_pos.y;
    }
}
