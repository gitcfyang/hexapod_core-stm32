# 六足机器人核心库 - STM32移植版

本项目是从Lynxmotion Phoenix六足机器人代码提取的核心控制库，经过重构和模块化设计，适配STM32等平台。

## 文件结构

```
hexapod_core/
├── Inc
│   ├── hexapod_config_example.h # 配置示例
│   ├── hexapod_core.h           # 核心控制模块
│   ├── hexapod_gait.h           # 步态控制模块
│   ├── hexapod_hal.h            # 硬件抽象层接口
│   ├── hexapod_ik.h             # 逆运动学解算模块
│   ├── hexapod_math.h           # 数学运算库（三角函数查找表）
│   └── hexapod_types.h          # 核心数据类型定义
└── Src
    ├── hexapod_core.c
    ├── hexapod_gait.c
    ├── hexapod_hal_stm32.c      # STM32硬件实现模板
    ├── hexapod_ik.c
    ├── hexapod_math.c
    └── main_example.c           # 主程序使用示例

```

## 模块说明

### 1. hexapod_types.h
定义了所有核心数据结构：
- `coord3d_t`: 三维坐标
- `gait_t`: 步态定义
- `control_state_t`: 控制状态
- `leg_config_t`: 腿部配置
- `ik_solution_t`: IK解算结果

### 2. hexapod_math
数学运算库，包含：
- 三角函数查找表（sin, cos, acos）
- 平方根运算
- 四象限反正切
- 平滑控制函数

### 3. hexapod_ik
逆运动学模块，负责：
- 单腿3自由度IK解算
- 机身姿态IK
- 角度限位检查

### 4. hexapod_gait
步态控制模块，提供：
- 5种预定义步态（波纹、三脚、波浪等）
- 步态序列生成
- 抬腿轨迹计算

### 5. hexapod_core
核心控制模块，实现：
- 机器人初始化
- 主控制循环
- 状态管理
- 参数设置接口

### 6. hexapod_hal
硬件抽象层，需要用户实现：
- 舵机控制接口
- 定时器接口
- 电源管理接口
- 输入设备接口
- 调试输出接口

## 使用步骤

### 步骤1：配置机器人参数

编辑 `hexapod_config_example.h`，修改以下参数：

```c
// 腿部尺寸（单位：mm）
#define LEG_COXA_LENGTH     29
#define LEG_FEMUR_LENGTH    76
#define LEG_TIBIA_LENGTH    106

// 机身尺寸和偏移
#define BODY_OFFSET_RR_X    -43
#define BODY_OFFSET_RR_Z    82
// ... 其他参数
```

### 步骤2：实现硬件抽象层

在 `hexapod_hal_stm32.c` 中实现所有HAL接口：

```c
bool hal_servo_init(void) {
    // 初始化舵机控制器
    // PWM/UART/I2C等
}

bool hal_servo_set_angle(uint8_t servo_id, int16_t angle, uint16_t move_time) {
    // 设置舵机角度
    // 角度单位：0.1度
}

uint32_t hal_get_tick_ms(void) {
    return HAL_GetTick();  // STM32 HAL
}

// ... 其他接口实现
```

### 步骤3：主程序编写

参考 `main_example.c`：

```c
#include "hexapod_core.h"
#include "hexapod_config_example.h"

hexapod_t robot;

int main(void) {
    // 系统初始化
    HAL_Init();
    SystemClock_Config();
    
    // 获取配置并初始化机器人
    leg_config_t configs[CNT_LEGS];
    hexapod_get_default_config(configs);
    hexapod_init(&robot, configs);
    
    // 设置参数
    hexapod_set_gait(&robot, GAIT_RIPPLE_12);
    hexapod_set_leg_lift_height(&robot, 50);
    
    // 主循环
    while(1) {
        hexapod_update(&robot);
        HAL_Delay(5);
    }
}
```

### 步骤4：控制机器人

```c
// 开启机器人
robot.state.robot_on = true;

// 设置行走参数
coord3d_t travel = {
    .x = 50,   // 向前50mm
    .y = 0,    // 不旋转
    .z = 0     // 不横移
};
hexapod_set_travel(&robot, &travel);

// 调整机身姿态
coord3d_t body_rot = {
    .x = 100,  // 俯仰10度
    .y = 0,
    .z = 0
};
hexapod_set_body_rotation(&robot, &body_rot);
```

## 支持的步态

1. **GAIT_RIPPLE_12** - 波纹步态12步（稳定、慢速）
2. **GAIT_TRIPOD_6** - 三脚步态6步（平衡速度）
3. **GAIT_TRIPOD_8** - 三脚步态8步（平稳）
4. **GAIT_WAVE_24** - 波浪步态24步（超慢、超稳定）
5. **GAIT_TRIPOD_4** - 快速三脚步态4步（快速）

## 硬件接口选项

### 舵机控制方案

1. **PWM直接驱动**
   - 适合：标准舵机
   - 需要：多个PWM通道（18个）
   - 优点：简单直接
   - 缺点：占用大量定时器资源

2. **SSC-32舵机控制器**
   - 适合：Lynxmotion SSC-32
   - 需要：1个UART
   - 优点：简单、可靠
   - 缺点：需要额外硬件

3. **PCA9685 PWM控制器**
   - 适合：I2C PWM模块
   - 需要：1个I2C接口
   - 优点：节省MCU资源
   - 缺点：需要额外模块

### 输入设备选项

1. **PS2手柄** - SPI接口
2. **蓝牙模块** - UART接口
3. **串口命令** - UART接口
4. **WiFi模块** - UART/SPI接口

## 调试建议

1. **单腿测试**
   ```c
   // 只测试一条腿的运动
   compute_leg_ik(&robot, LEG_RR);
   ```

2. **步态可视化**
   - 通过串口输出当前步态位置
   - 使用LED指示当前抬起的腿

3. **逐步增加复杂度**
   - 先测试静态姿态
   - 再测试单方向移动
   - 最后测试复杂运动

## 性能优化

- 控制周期：20ms（50Hz）
- IK计算：使用查找表优化三角函数
- 整数运算：避免浮点运算
- 批量舵机控制：减少通信开销

## 常见问题

### Q1: 舵机抖动
- 检查电源是否充足
- 检查PWM频率是否正确（50Hz）
- 减小移动速度

### Q2: 机器人不稳定
- 调整重心高度（body_pos.y）
- 尝试更稳定的步态（GAIT_WAVE_24）
- 减小抬腿高度

### Q3: 角度超限
- 检查腿部尺寸配置
- 检查舵机限位设置
- 调整初始位置

## 移植说明

本库从Arduino/AVR平台移植而来，主要改动：

1. 移除Arduino依赖
2. 使用标准C99
3. 分离硬件接口
4. 优化数据结构
5. 模块化设计

## 许可证

本代码基于原始Phoenix项目，遵循其开源协议。

## 参考资料

- [Lynxmotion Phoenix Project](https://www.lynxmotion.com/)
- [Inverse Kinematics for Hexapod](https://www.robotshop.com/community/forum/)
- [Gait Generation](https://en.wikipedia.org/wiki/Gait)

## 作者

- 原始代码：Jeroen Janssen (Xan), Kurt Eckhardt (KurtE), Kåre Halvorsen (Zenta)
- STM32移植：kitty794

## 更新日志

### v1.0 (2026)
- 初始移植版本
- 模块化重构
- STM32适配
