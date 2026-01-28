/**
 * @file main_example.c
 * @brief 六足机器人主程序使用示例
 * @note 展示如何使用核心库
 */

#include "hexapod_core.h"
#include "hexapod_config_example.h"
#include "hexapod_hal.h"

/* 全局机器人实例 */
static hexapod_t g_robot;

/**
 * @brief 系统初始化
 */
void system_init(void)
{
    /* TODO: STM32系统初始化 */
    /* - 时钟配置
     * - GPIO初始化
     * - UART初始化
     * - 定时器初始化
     * - ADC初始化（用于电池电压检测）
     */
}

/**
 * @brief 机器人初始化
 */
bool robot_init(void)
{
    /* 获取默认配置 */
    leg_config_t leg_configs[CNT_LEGS];
    hexapod_get_default_config(leg_configs);
    
    /* 初始化机器人 */
    if (!hexapod_init(&g_robot, leg_configs)) {
        hal_debug_printf("Robot init failed!\r\n");
        return false;
    }
    
    /* 设置初始参数 */
    hexapod_set_leg_lift_height(&g_robot, 50);  // 抬腿高度50mm
    hexapod_set_gait(&g_robot, GAIT_RIPPLE_12); // 使用波纹步态
    
    hal_debug_printf("Robot initialized successfully!\r\n");
    return true;
}

/**
 * @brief 主函数
 */
int main(void)
{
    /* 系统初始化 */
    system_init();
    
    /* 机器人初始化 */
    if (!robot_init()) {
        while(1) {
            /* 初始化失败，LED闪烁报错 */
            hal_led_blink(0, 5);
            hal_delay_ms(1000);
        }
    }
    
    /* 启动提示音 */
    uint16_t startup_notes[] = {1000, 1500, 2000};
    uint16_t startup_durations[] = {100, 100, 200};
    hal_play_sound(3, startup_notes, startup_durations);
    
    hal_debug_printf("System ready!\r\n");
    hal_debug_printf("Press 'O' to turn on robot\r\n");
    
    /* 主循环 */
    while (1) {
        /* 更新机器人状态（包含IK计算和舵机控制） */
        hexapod_update(&g_robot);
        
        /* 可选：添加其他周期性任务 */
        
        /* 短暂延时（实际控制周期由hexapod_update内部管理） */
        hal_delay_ms(5);
    }
}

/* ==================== 使用示例 ==================== */

/**
 * @brief 示例1：简单的前进后退控制
 */
void example_simple_walk(void)
{
    coord3d_t travel;
    
    /* 前进 */
    travel.x = 50;   // 向前50mm
    travel.y = 0;    // 不旋转
    travel.z = 0;    // 不左右移动
    hexapod_set_travel(&g_robot, &travel);
    
    /* 等待3秒 */
    hal_delay_ms(3000);
    
    /* 停止 */
    travel.x = 0;
    travel.y = 0;
    travel.z = 0;
    hexapod_set_travel(&g_robot, &travel);
    
    /* 等待1秒 */
    hal_delay_ms(1000);
    
    /* 后退 */
    travel.x = -50;  // 向后50mm
    hexapod_set_travel(&g_robot, &travel);
    
    /* 等待3秒 */
    hal_delay_ms(3000);
    
    /* 停止 */
    travel.x = 0;
    hexapod_set_travel(&g_robot, &travel);
}

/**
 * @brief 示例2：旋转和平移组合
 */
void example_rotation_walk(void)
{
    coord3d_t travel;
    
    /* 向前走并右转 */
    travel.x = 40;   // 向前
    travel.y = 200;  // 右转（0.1度单位）
    travel.z = 0;
    hexapod_set_travel(&g_robot, &travel);
    
    hal_delay_ms(5000);
    
    /* 向左平移 */
    travel.x = 0;
    travel.y = 0;
    travel.z = 30;   // 向左平移
    hexapod_set_travel(&g_robot, &travel);
    
    hal_delay_ms(3000);
    
    /* 停止 */
    travel.x = 0;
    travel.y = 0;
    travel.z = 0;
    hexapod_set_travel(&g_robot, &travel);
}

/**
 * @brief 示例3：改变机身姿态
 */
void example_body_pose(void)
{
    coord3d_t body_pos, body_rot;
    
    /* 抬高机身 */
    body_pos.x = 0;
    body_pos.y = 30;  // 抬高30mm
    body_pos.z = 0;
    hexapod_set_body_position(&g_robot, &body_pos);
    
    hal_delay_ms(2000);
    
    /* 机身前倾 */
    body_rot.x = 150;  // 俯仰15度（0.1度单位）
    body_rot.y = 0;
    body_rot.z = 0;
    hexapod_set_body_rotation(&g_robot, &body_rot);
    
    hal_delay_ms(2000);
    
    /* 机身左倾 */
    body_rot.x = 0;
    body_rot.y = 0;
    body_rot.z = 150;  // 横滚15度
    hexapod_set_body_rotation(&g_robot, &body_rot);
    
    hal_delay_ms(2000);
    
    /* 恢复正常 */
    body_pos.y = 0;
    body_rot.x = 0;
    body_rot.y = 0;
    body_rot.z = 0;
    hexapod_set_body_position(&g_robot, &body_pos);
    hexapod_set_body_rotation(&g_robot, &body_rot);
}

/**
 * @brief 示例4：切换步态
 */
void example_gait_change(void)
{
    /* 使用波纹步态（慢速稳定） */
    hexapod_set_gait(&g_robot, GAIT_RIPPLE_12);
    hal_debug_printf("Gait: Ripple\r\n");
    
    coord3d_t travel = {30, 0, 0};
    hexapod_set_travel(&g_robot, &travel);
    hal_delay_ms(5000);
    
    /* 切换到三脚步态（快速） */
    hexapod_set_gait(&g_robot, GAIT_TRIPOD_6);
    hal_debug_printf("Gait: Tripod\r\n");
    hal_delay_ms(5000);
    
    /* 切换到波浪步态（超慢） */
    hexapod_set_gait(&g_robot, GAIT_WAVE_24);
    hal_debug_printf("Gait: Wave\r\n");
    hal_delay_ms(5000);
    
    /* 停止 */
    travel.x = 0;
    hexapod_set_travel(&g_robot, &travel);
}

/* ==================== 中断处理示例 ==================== */

/**
 * @brief 定时器中断（用于精确控制周期）
 * @note 可选：如果需要精确的20ms控制周期
 */
void TIM_PeriodElapsedCallback(void)
{
    /* 在定时器中断中调用更新函数 */
    hexapod_update(&g_robot);
}

/* ==================== 注意事项 ==================== */
/*
 * 1. 确保在调用hexapod_update前已经初始化所有硬件
 * 2. travel值的单位是mm，角度单位是0.1度
 * 3. 建议在实际使用前先测试单腿运动
 * 4. 首次使用时应该逐步增加travel值，避免突然大幅度运动
 * 5. 注意监控电池电压，电压过低时自动停止
 * 6. 可以通过hal_debug_printf输出调试信息
 * 7. 建议添加紧急停止按钮，调用hexapod_emergency_stop
 */
