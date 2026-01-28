/**
 * @file hexapod_gait.c
 * @brief 六足机器人步态控制实现
 */

#include "hexapod_gait.h"
#include <string.h>

/* 预定义步态表 */
static const gait_t gait_table[GAIT_MAX] = {
    /* GAIT_RIPPLE_12 - 波纹步态12步 */
    {
        .nom_gait_speed = 100,
        .steps_in_gait = 12,
        .nr_lifted_pos = 3,
        .front_down_pos = 2,
        .lift_div_factor = 2,
        .tl_div_factor = 8,
        .half_lift_height = 3,
        .gait_leg_nr = {1, 3, 5, 7, 9, 11}  // RR, RM, RF, LR, LM, LF
    },
    
    /* GAIT_TRIPOD_6 - 三脚步态6步 */
    {
        .nom_gait_speed = 150,
        .steps_in_gait = 6,
        .nr_lifted_pos = 2,
        .front_down_pos = 1,
        .lift_div_factor = 2,
        .tl_div_factor = 4,
        .half_lift_height = 3,
        .gait_leg_nr = {4, 1, 0, 1, 4, 5}
    },
    
    /* GAIT_TRIPOD_8 - 三脚步态8步 */
    {
        .nom_gait_speed = 150,
        .steps_in_gait = 8,
        .nr_lifted_pos = 3,
        .front_down_pos = 2,
        .lift_div_factor = 2,
        .tl_div_factor = 5,
        .half_lift_height = 3,
        .gait_leg_nr = {5, 1, 0, 1, 5, 6}
    },
    
    /* GAIT_WAVE_24 - 波浪步态24步 */
    {
        .nom_gait_speed = 80,
        .steps_in_gait = 24,
        .nr_lifted_pos = 3,
        .front_down_pos = 2,
        .lift_div_factor = 2,
        .tl_div_factor = 20,
        .half_lift_height = 3,
        .gait_leg_nr = {1, 5, 9, 13, 17, 21}
    },
    
    /* GAIT_TRIPOD_4 - 快速三脚步态4步 */
    {
        .nom_gait_speed = 200,
        .steps_in_gait = 4,
        .nr_lifted_pos = 1,
        .front_down_pos = 1,
        .lift_div_factor = 2,
        .tl_div_factor = 3,
        .half_lift_height = 1,
        .gait_leg_nr = {3, 1, 0, 1, 3, 2}
    }
};

/**
 * @brief 初始化步态系统
 */
void hexapod_gait_init(void)
{
    /* 步态表已静态定义，无需初始化 */
}

/**
 * @brief 获取预定义步态
 */
const gait_t* hexapod_gait_get(gait_type_t gait_type)
{
    if (gait_type >= GAIT_MAX) {
        return &gait_table[GAIT_RIPPLE_12];  // 默认步态
    }
    return &gait_table[gait_type];
}

/**
 * @brief 选择步态
 */
void hexapod_gait_select(gait_type_t gait_type, control_state_t *ctrl_state)
{
    if (!ctrl_state) return;
    
    const gait_t *new_gait = hexapod_gait_get(gait_type);
    memcpy(&ctrl_state->gait_cur, new_gait, sizeof(gait_t));
    ctrl_state->gait_type = gait_type;
    ctrl_state->gait_step = 0;  // 重置步态步数
}

/**
 * @brief 步态步进
 */
void hexapod_gait_step(control_state_t *ctrl_state)
{
    if (!ctrl_state) return;
    
    ctrl_state->gait_step++;
    if (ctrl_state->gait_step >= ctrl_state->gait_cur.steps_in_gait) {
        ctrl_state->gait_step = 0;
    }
}

/**
 * @brief 获取腿部在步态周期中的位置
 */
bool hexapod_gait_get_leg_position(const control_state_t *ctrl_state,
                                   leg_index_t leg_index,
                                   uint8_t *gait_pos)
{
    if (!ctrl_state || !gait_pos || leg_index >= CNT_LEGS) {
        return false;
    }
    
    const gait_t *gait = &ctrl_state->gait_cur;
    
    /* 计算该腿在步态周期中的位置 */
    int16_t leg_step = ctrl_state->gait_step - gait->gait_leg_nr[leg_index];
    
    /* 归一化到 [0, steps_in_gait) */
    while (leg_step < 0) {
        leg_step += gait->steps_in_gait;
    }
    while (leg_step >= gait->steps_in_gait) {
        leg_step -= gait->steps_in_gait;
    }
    
    *gait_pos = (uint8_t)leg_step;
    
    /* 判断是否在抬腿阶段 */
    return (leg_step < gait->nr_lifted_pos);
}

/**
 * @brief 步态序列计算
 */
bool hexapod_gait_sequence(const control_state_t *ctrl_state,
                          leg_index_t leg_index,
                          coord3d_t *leg_pos,
                          int16_t *lift_height)
{
    if (!ctrl_state || !leg_pos || !lift_height || leg_index >= CNT_LEGS) {
        return false;
    }
    
    uint8_t gait_pos;
    bool is_lifting = hexapod_gait_get_leg_position(ctrl_state, leg_index, &gait_pos);
    
    const gait_t *gait = &ctrl_state->gait_cur;
    
    if (is_lifting) {
        /* 抬腿阶段 */
        int16_t lift_factor = gait_pos * 2 / gait->lift_div_factor;
        
        /* 计算抬腿高度（抛物线轨迹） */
        if (gait_pos < gait->nr_lifted_pos / 2) {
            /* 上升阶段 */
            *lift_height = ctrl_state->leg_lift_height * lift_factor / gait->nr_lifted_pos;
        } else {
            /* 下降阶段 */
            int16_t down_factor = gait->nr_lifted_pos - gait_pos;
            *lift_height = ctrl_state->leg_lift_height * down_factor * 2 / gait->nr_lifted_pos;
        }
        
        /* 计算X-Z平面的运动 */
        /* 从后向前移动 */
        int32_t travel_x = -ctrl_state->travel_length.x / 2;
        int32_t travel_z = -ctrl_state->travel_length.z / 2;
        
        travel_x += (ctrl_state->travel_length.x * gait_pos) / gait->nr_lifted_pos;
        travel_z += (ctrl_state->travel_length.z * gait_pos) / gait->nr_lifted_pos;
        
        leg_pos->x = travel_x;
        leg_pos->z = travel_z;
        leg_pos->y = -(*lift_height);  // 负值表示向上
        
        return true;
    } 
    else {
        /* 地面支撑阶段 */
        *lift_height = 0;
        
        /* 计算在地面的运动轨迹 */
        int16_t ground_pos = gait_pos - gait->nr_lifted_pos;
        
        /* 从前向后移动（与抬起时相反） */
        int32_t travel_x = ctrl_state->travel_length.x / 2;
        int32_t travel_z = ctrl_state->travel_length.z / 2;
        
        travel_x -= (ctrl_state->travel_length.x * ground_pos) / gait->tl_div_factor;
        travel_z -= (ctrl_state->travel_length.z * ground_pos) / gait->tl_div_factor;
        
        leg_pos->x = travel_x;
        leg_pos->z = travel_z;
        leg_pos->y = 0;
        
        return false;
    }
}
