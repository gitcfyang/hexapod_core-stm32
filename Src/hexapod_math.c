/**
 * @file hexapod_math.c
 * @brief 六足机器人数学运算库实现
 */

#include "hexapod_math.h"

/* 反余弦查找表 - 三段分段提高精度 */
/* Cos 0 to 0.9，步进 0.0079 rad (1/127) */
static const uint8_t acos_table_1[ACOS_TABLE_SIZE_1] = {
    255,254,252,251,250,249,247,246,245,243,242,241,240,238,237,236,234,233,232,231,229,228,227,225,
    224,223,221,220,219,217,216,215,214,212,211,210,208,207,206,204,203,201,200,199,197,196,195,193,
    192,190,189,188,186,185,183,182,181,179,178,176,175,173,172,170,169,167,166,164,163,161,160,158,
    157,155,154,152,150,149,147,146,144,142,141,139,137,135,134,132,130,128,127,125,123,121,119,117,
    115,113,111,109,107,105,103,101,98,96,94,92,89,87,84,81,79,76,73,73,73,72,72,72,71,71,71
};

/* Cos 0.9 to 0.99，步进 0.0008 rad (0.1/127) */
static const uint8_t acos_table_2[ACOS_TABLE_SIZE_2] = {
    70,70,70,70,69,69,69,68,68,68,67,67,67,66,66,66,65,65,65,64,64,64,63,63,63,62,62,62,61,61,61,60,60,59,
    59,59,58,58,58,57,57,57,56,56,55,55,55,54,54,53,53,53,52,52,51,51,51,50,50,49,49,48,48,47,47,47,
    46,46,45,45,44,44,43,43,42,42,41,41,40,40,39,39,38,37,37,36,36,35,34,34,33,33,32,31,31,30,29,28,
    28,27,26,25,24,23,23,23,23,22,22,22,22,21,21,21,21,20,20,20,19,19,19,19,18,18,18
};

/* Cos 0.99 to 1，步进 0.0002 rad (0.01/64) */
static const uint8_t acos_table_3[ACOS_TABLE_SIZE_3] = {
    17,17,17,17,16,16,16,15,15,15,14,14,13,13,13,12,12,11,11,10,10,9,9,8,7,6,6,5,3,0,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
};

/* 正弦查找表 - 90度，精度0.5度 (181个值，0-180度) */
static const uint16_t sin_table[SIN_TABLE_SIZE] = {
    0, 87, 174, 261, 348, 436, 523, 610, 697, 784, 871, 958, 1045, 1132, 1218, 1305, 1391, 1478, 1564,
    1650, 1736, 1822, 1908, 1993, 2079, 2164, 2249, 2334, 2419, 2503, 2588, 2672, 2756, 2840, 2923, 3007,
    3090, 3173, 3255, 3338, 3420, 3502, 3583, 3665, 3746, 3826, 3907, 3987, 4067, 4146, 4226, 4305, 4383,
    4461, 4539, 4617, 4694, 4771, 4848, 4924, 4999, 5075, 5150, 5224, 5299, 5372, 5446, 5519, 5591, 5664,
    5735, 5807, 5877, 5948, 6018, 6087, 6156, 6225, 6293, 6360, 6427, 6494, 6560, 6626, 6691, 6755, 6819,
    6883, 6946, 7009, 7071, 7132, 7193, 7253, 7313, 7372, 7431, 7489, 7547, 7604, 7660, 7716, 7771, 7826,
    7880, 7933, 7986, 8038, 8090, 8141, 8191, 8241, 8290, 8338, 8386, 8433, 8480, 8526, 8571, 8616, 8660,
    8703, 8746, 8788, 8829, 8870, 8910, 8949, 8987, 9025, 9063, 9099, 9135, 9170, 9205, 9238, 9271, 9304,
    9335, 9366, 9396, 9426, 9455, 9483, 9510, 9537, 9563, 9588, 9612, 9636, 9659, 9681, 9702, 9723, 9743,
    9762, 9781, 9799, 9816, 9832, 9848, 9862, 9876, 9890, 9902, 9914, 9925, 9935, 9945, 9953, 9961, 9969,
    9975, 9981, 9986, 9990, 9993, 9996, 9998, 9999, 10000
};

/**
 * @brief 获取正弦值
 */
int16_t hexapod_sin(int16_t angle)
{
    int16_t abs_angle = angle;
    bool negative = false;
    
    /* 处理负角度 */
    if (angle < 0) {
        abs_angle = -angle;
        negative = true;
    }
    
    /* 角度归一化到0-3600范围 */
    while (abs_angle >= 3600) {
        abs_angle -= 3600;
    }
    
    /* 根据象限确定符号和查表索引 */
    int16_t result;
    if (abs_angle <= 1800) {  // 0-180度
        /* 查表：角度/10 * 2 = 索引 (0.5度步进) */
        uint16_t index = (abs_angle * 2 + 10) / 20;  // 四舍五入
        if (index >= SIN_TABLE_SIZE) index = SIN_TABLE_SIZE - 1;
        result = sin_table[index];
    } else {  // 180-360度
        abs_angle = 3600 - abs_angle;
        uint16_t index = (abs_angle * 2 + 10) / 20;
        if (index >= SIN_TABLE_SIZE) index = SIN_TABLE_SIZE - 1;
        result = -sin_table[index];
    }
    
    return negative ? -result : result;
}

/**
 * @brief 获取余弦值
 */
int16_t hexapod_cos(int16_t angle)
{
    /* cos(x) = sin(90° + x) */
    return hexapod_sin(angle + 900);
}

/**
 * @brief 获取反余弦值
 */
int16_t hexapod_acos(int16_t cos_val)
{
    /* 输入范围：-10000 到 10000 */
    if (cos_val > 10000) cos_val = 10000;
    if (cos_val < -10000) cos_val = -10000;
    
    /* 处理负值情况 */
    bool negative = false;
    if (cos_val < 0) {
        cos_val = -cos_val;
        negative = true;
    }
    
    uint8_t angle_raw;
    
    /* 根据cos值选择合适的查找表 */
    if (cos_val <= 9000) {  // 0 - 0.9
        uint16_t index = (10000 - cos_val) * (ACOS_TABLE_SIZE_1 - 1) / 10000;
        if (index >= ACOS_TABLE_SIZE_1) index = ACOS_TABLE_SIZE_1 - 1;
        angle_raw = acos_table_1[index];
    } 
    else if (cos_val <= 9900) {  // 0.9 - 0.99
        uint16_t index = (cos_val - 9000) * (ACOS_TABLE_SIZE_2 - 1) / 900;
        if (index >= ACOS_TABLE_SIZE_2) index = ACOS_TABLE_SIZE_2 - 1;
        angle_raw = acos_table_2[index];
    } 
    else {  // 0.99 - 1
        uint16_t index = (cos_val - 9900) * (ACOS_TABLE_SIZE_3 - 1) / 100;
        if (index >= ACOS_TABLE_SIZE_3) index = ACOS_TABLE_SIZE_3 - 1;
        angle_raw = acos_table_3[index];
    }
    
    /* 转换为0.1度单位 (angle_raw是弧度*255/π的值) */
    int16_t angle = (int16_t)angle_raw * 1800 / 255;
    
    /* 处理负值 */
    return negative ? (1800 - angle) : angle;
}

/**
 * @brief 整数平方根（牛顿迭代法）
 */
uint32_t hexapod_sqrt(uint32_t value)
{
    if (value == 0) return 0;
    
    uint32_t x = value;
    uint32_t y = (x + 1) / 2;
    
    while (y < x) {
        x = y;
        y = (x + value / x) / 2;
    }
    
    return x;
}

/**
 * @brief 四象限反正切
 */
int16_t hexapod_atan4(int32_t y, int32_t x)
{
    /* 简化版ATAN4实现 */
    if (x == 0) {
        return (y >= 0) ? 900 : -900;  // 90° or -90°
    }
    
    /* 计算反正切近似值 */
    int32_t abs_y = (y < 0) ? -y : y;
    int32_t angle;
    
    if (x >= 0) {
        int32_t r = ((x - abs_y) * 100) / (x + abs_y);
        angle = 450 - (r * 450) / 100;  // 45° - r*45°
    } else {
        int32_t r = ((x + abs_y) * 100) / (abs_y - x);
        angle = 1350 - (r * 450) / 100;  // 135° - r*45°
    }
    
    return (y < 0) ? -angle : angle;
}

/**
 * @brief 平滑控制函数
 */
int16_t smooth_control(int16_t ctrl_input, int16_t ctrl_output, uint8_t divider)
{
    if (divider == 0) divider = 1;
    
    int16_t delta = ctrl_input - ctrl_output;
    int16_t step = delta / divider;
    
    /* 确保至少有一些移动 */
    if (delta != 0 && step == 0) {
        step = (delta > 0) ? 1 : -1;
    }
    
    return ctrl_output + step;
}
