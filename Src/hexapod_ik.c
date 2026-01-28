/**
 * @file hexapod_ik.c
 * @brief 六足机器人逆运动学解算实现
 */

#include "hexapod_ik.h"
#include "hexapod_math.h"
#include <string.h>

/**
 * @brief 检查角度限位
 */
bool hexapod_ik_check_angle_limit(int16_t angle, int16_t min_angle, int16_t max_angle)
{
    return (angle >= min_angle) && (angle <= max_angle);
}

/**
 * @brief 单腿三自由度逆运动学解算
 * 使用几何法求解Coxa、Femur、Tibia三个关节角度
 */
bool hexapod_ik_leg(const coord3d_t *target_pos, 
                    const leg_config_t *leg_cfg,
                    ik_solution_t *solution)
{
    if (!target_pos || !leg_cfg || !solution) {
        return false;
    }
    
    /* 初始化结果 */
    memset(solution, 0, sizeof(ik_solution_t));
    
    /* 提取目标坐标 */
    int32_t pos_x = target_pos->x;
    int32_t pos_y = target_pos->y;
    int32_t pos_z = target_pos->z;
    
    /* 步骤1：计算Coxa角度（水平旋转关节） */
    int16_t coxa_angle = hexapod_atan4(pos_z, pos_x);
    
    /* 步骤2：计算Coxa在XZ平面的投影长度 */
    int32_t coxa_feet_dist = hexapod_sqrt(pos_x * pos_x + pos_z * pos_z);
    
    /* 减去Coxa长度，得到Femur-Tibia平面的X投影 */
    int32_t ik_feet_dist = coxa_feet_dist - leg_cfg->coxa_length;
    
    /* 步骤3：在Femur-Tibia平面求解 */
    /* 计算足端到Femur关节的距离 */
    uint32_t ik_feet_dist_sq = ik_feet_dist * ik_feet_dist;
    uint32_t ik_a1_sq = pos_y * pos_y;
    uint32_t ik_a_sq = ik_feet_dist_sq + ik_a1_sq;
    uint32_t ik_a = hexapod_sqrt(ik_a_sq);
    
    /* 使用余弦定理计算角度 */
    int32_t femur_len = leg_cfg->femur_length;
    int32_t tibia_len = leg_cfg->tibia_length;
    
    /* 计算Tibia角度 */
    /* cos(tibia) = (femur² + tibia² - a²) / (2 * femur * tibia) */
    int32_t cos_tibia_num = femur_len * femur_len + tibia_len * tibia_len - ik_a_sq;
    int32_t cos_tibia_den = 2 * femur_len * tibia_len;
    
    if (cos_tibia_den == 0) {
        solution->solution_error = true;
        return false;
    }
    
    int16_t cos_tibia = (int16_t)((cos_tibia_num * 10000) / cos_tibia_den);
    
    /* 检查cos值是否有效 */
    if (cos_tibia > 10000 || cos_tibia < -10000) {
        solution->solution_error = true;
        return false;
    }
    
    int16_t tibia_angle = hexapod_acos(cos_tibia);
    tibia_angle = 900 - tibia_angle;  // 转换为舵机角度
    
    /* 计算Femur角度 */
    /* 先计算辅助角度 */
    int16_t angle_a1 = hexapod_atan4(pos_y, ik_feet_dist);
    
    /* cos(angle_a2) = (femur² + a² - tibia²) / (2 * femur * a) */
    int32_t cos_a2_num = femur_len * femur_len + ik_a_sq - tibia_len * tibia_len;
    int32_t cos_a2_den = 2 * femur_len * ik_a;
    
    if (cos_a2_den == 0) {
        solution->solution_error = true;
        return false;
    }
    
    int16_t cos_a2 = (int16_t)((cos_a2_num * 10000) / cos_a2_den);
    
    if (cos_a2 > 10000 || cos_a2 < -10000) {
        solution->solution_error = true;
        return false;
    }
    
    int16_t angle_a2 = hexapod_acos(cos_a2);
    int16_t femur_angle = angle_a1 + angle_a2 - 900;  // 转换为舵机角度
    
    /* 应用舵机方向和偏移 */
    if (leg_cfg->coxa_invert) {
        coxa_angle = -coxa_angle;
    }
    if (leg_cfg->femur_invert) {
        femur_angle = -femur_angle;
    }
    if (leg_cfg->tibia_invert) {
        tibia_angle = -tibia_angle;
    }
    
    /* 应用舵机校准偏移 */
    femur_angle += leg_cfg->femur_horn_offset;
    tibia_angle += leg_cfg->tibia_horn_offset;
    
    /* 检查角度限位 */
    bool in_limit = true;
    if (!hexapod_ik_check_angle_limit(coxa_angle, leg_cfg->coxa_min, leg_cfg->coxa_max)) {
        solution->solution_warning = true;
        in_limit = false;
    }
    if (!hexapod_ik_check_angle_limit(femur_angle, leg_cfg->femur_min, leg_cfg->femur_max)) {
        solution->solution_warning = true;
        in_limit = false;
    }
    if (!hexapod_ik_check_angle_limit(tibia_angle, leg_cfg->tibia_min, leg_cfg->tibia_max)) {
        solution->solution_warning = true;
        in_limit = false;
    }
    
    /* 保存结果 */
    solution->coxa_angle = coxa_angle;
    solution->femur_angle = femur_angle;
    solution->tibia_angle = tibia_angle;
    
    return in_limit;
}

/**
 * @brief 机身逆运动学
 * 计算机身姿态变化对足端位置的影响
 */
void hexapod_ik_body(const coord3d_t *body_pos,
                     const coord3d_t *body_rot,
                     leg_index_t leg_index,
                     const leg_config_t *leg_cfg,
                     coord3d_t *leg_pos)
{
    if (!body_pos || !body_rot || !leg_cfg || !leg_pos) {
        return;
    }
    
    /* 获取腿部在机身坐标系的偏移 */
    int32_t offset_x = leg_cfg->offset_x;
    int32_t offset_z = leg_cfg->offset_z;
    
    /* 旋转变换：先绕Z轴（横滚），再绕Y轴（航向），最后绕X轴（俯仰） */
    int16_t sin_b = hexapod_sin(body_rot->z);  // Roll
    int16_t cos_b = hexapod_cos(body_rot->z);
    int16_t sin_a = hexapod_sin(body_rot->y);  // Yaw
    int16_t cos_a = hexapod_cos(body_rot->y);
    int16_t sin_g = hexapod_sin(body_rot->x);  // Pitch
    int16_t cos_g = hexapod_cos(body_rot->x);
    
    /* 计算腿部新位置（考虑机身旋转） */
    /* 这里简化计算，只考虑主要的旋转影响 */
    int32_t total_x = offset_x + body_pos->x;
    int32_t total_z = offset_z + body_pos->z;
    
    /* Z轴旋转（横滚）的影响 */
    int32_t body_ik_x = (total_x * cos_a - total_z * sin_a) / 10000;
    int32_t body_ik_z = (total_x * sin_a + total_z * cos_a) / 10000;
    int32_t body_ik_y = body_pos->y;
    
    /* X轴旋转（俯仰）的影响 */
    int32_t temp_y = (body_ik_z * sin_g + body_ik_y * cos_g) / 10000;
    int32_t temp_z = (body_ik_z * cos_g - body_ik_y * sin_g) / 10000;
    
    /* Y轴旋转（横滚）的影响 */
    body_ik_x = (body_ik_x * cos_b + temp_y * sin_b) / 10000;
    body_ik_y = (temp_y * cos_b - body_ik_x * sin_b) / 10000;
    body_ik_z = temp_z;
    
    /* 输出结果 */
    leg_pos->x = body_ik_x;
    leg_pos->y = body_ik_y;
    leg_pos->z = body_ik_z;
}

/**
 * @brief 完整IK解算（机身+腿部）
 */
bool hexapod_ik_complete(const coord3d_t *target_foot,
                        const coord3d_t *body_pos,
                        const coord3d_t *body_rot,
                        leg_index_t leg_index,
                        const leg_config_t *leg_cfg,
                        ik_solution_t *solution)
{
    /* 计算机身姿态影响 */
    coord3d_t body_offset;
    hexapod_ik_body(body_pos, body_rot, leg_index, leg_cfg, &body_offset);
    
    /* 计算相对于机身的足端位置 */
    coord3d_t relative_pos;
    relative_pos.x = target_foot->x - body_offset.x;
    relative_pos.y = target_foot->y - body_offset.y;
    relative_pos.z = target_foot->z - body_offset.z;
    
    /* 腿部IK解算 */
    return hexapod_ik_leg(&relative_pos, leg_cfg, solution);
}
