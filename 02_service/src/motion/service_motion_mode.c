/**
 * @file service_motion_mode.c
 * @brief 运动模式控制实现 - 霍尔控制 + 超时保护 + 电流检测
 */

#include "service_motion_mode.h"

#include "common.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "middleware_gatt_svc.h"
#include "service_motor_boost.h"
#include "bsp_sensor.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdlib.h>
#include <string.h>
#include "bsp_bat_adc.h"

#undef TAG
#define TAG "MOTION"

/*==============================================================================
 * 静态变量
 *============================================================================*/
static uint16_t current_running_speed = 0;

static const motion_mode_t *current_mode = NULL;
static volatile bool is_running = false;
static TaskHandle_t motion_task_handle = NULL;

static motion_config_t current_config = {.mode_id = 0, .step_index = 255, .speed = SPEED_MID, .is_configured = false};

/*==============================================================================
 * 辅助函数
 *============================================================================*/
static const char *get_speed_name(uint16_t speed)
{
    if (speed == SPEED_LOW)
        return "LOW";
    if (speed == SPEED_MID)
        return "MID";
    if (speed == SPEED_HIGH)
        return "HIGH";
    return "UNKNOWN";
}

static bool is_valid_speed(uint16_t speed) { return (speed == SPEED_LOW || speed == SPEED_MID || speed == SPEED_HIGH); }

static uint16_t get_valid_speed(uint16_t speed, uint16_t default_speed)
{
    if (speed == 0)
        return default_speed;
    if (is_valid_speed(speed))
        return speed;
    ESP_LOGW(TAG, "Invalid speed: %d, using default: %d", speed, default_speed);
    return default_speed;
}

/* 统一起步序列：先停、换向、再加载 PWM（调用点复用，避免重复代码） */
static void motor_start_dir(bool forward, uint16_t speed)
{
    motor_boost_stop();
    motor_boost_set_direction(forward);
    vTaskDelay(pdMS_TO_TICKS(50));
    motor_boost_set_target_pwm(speed);
    motor_boost_start();
}

/*==============================================================================
 * 模式数据
 * 行程以 cm 表（stroke_cm_t，单位 0.1cm）为权威源，运行时按
 * pulses = cm × PULSES_PER_CM (= HALL_PULSES_PER_REV / 13.82) 换算；
 * mode_step_t 里的 origin_to_a/b 仅作兼容兜底，新数据只需维护 cm 表。
 * 注意：往复机构 A、B 必须相等，否则每个循环净漂移 (A-B) 个脉冲
 * ============================================================================*/

// ===== 模式1: 跑步 (9步) =====
// 标定基准：轮径 44mm，轮周长 13.82cm，圆板 6 脉冲/圈
// 系数：0.434 脉冲/cm（1 脉冲 ≈ 2.30cm），脉冲字段只作兼容兜底，
// 实际行程以 cm_running（0.1cm）为准
static const mode_step_t steps_running[9] = {
    {1, 7, 7, 180, SPEED_MID},    // 16cm 往复
    {2, 6, 6, 60, SPEED_HIGH},    // 13cm 往复
    {3, 4, 4, 60, SPEED_MID},     // 9cm 往复
    {4, 1, 1, 60, SPEED_MID},     // 2cm 往复
    {5, 4, 4, 60, SPEED_MID},     // 10cm 往复
    {6, 4, 4, 60, SPEED_MID},     // 9cm 往复
    {7, 5, 5, 180, SPEED_MID},    // 11cm 往复
    {8, 11, 11, 60, SPEED_MID},   // 26cm 往复
    {9, 3, 3, 60, SPEED_MID}      // 7cm 往复
};

/* 0.1cm 行程表：与 steps_running 一一对应（6 脉冲/圈做不到 1cm 分辨率时的补充） */
typedef struct
{
    uint16_t a_cm10; /**< 正程行程 (0.1cm) */
    uint16_t b_cm10; /**< 反程行程 (0.1cm) */
} stroke_cm_t;

static const stroke_cm_t cm_running[9] = {
    {160, 160}, // 16cm
    {130, 130}, // 13cm
    {90, 90},   // 9cm
    {20, 20},   // 2cm
    {100, 100}, // 10cm
    {90, 90},   // 9cm
    {110, 110}, // 11cm
    {260, 260}, // 26cm
    {70, 70}    // 7cm
};
const motion_mode_t mode_running = {0, "RUNNING", steps_running, 9};

static const stroke_cm_t cm_standing[7] = {
    {100, 70}, {140, 160}, {150, 150}, {100, 140}, {30, 70}, {60, 140}, {250, 50}};
static const stroke_cm_t cm_climbing[8] = {
    {90, 130}, {100, 200}, {150, 100}, {70, 100}, {150, 150}, {70, 80}, {30, 70}, {110, 130}};
static const stroke_cm_t cm_sitting[8] = {
    {80, 80}, {150, 150}, {110, 120}, {50, 50}, {20, 20}, {20, 50}, {30, 40}, {50, 50}};
static const stroke_cm_t cm_back_training[7] = {
    {70, 80}, {120, 120}, {40, 60}, {80, 70}, {60, 90}, {30, 30}, {40, 20}};
static const stroke_cm_t cm_leg_training[7] = {
    {80, 80}, {50, 50}, {150, 150}, {90, 90}, {250, 50}, {90, 60}, {80, 80}};
static const stroke_cm_t cm_glute_training[7] = {
    {300, 250}, {300, 450}, {300, 390}, {300, 320}, {300, 260}, {300, 180}, {300, 160}};
static const stroke_cm_t cm_cycling[10] = {
    {300, 400}, {300, 260}, {300, 150}, {300, 180}, {400, 300},
    {300, 410}, {300, 150}, {300, 200}, {300, 290}, {300, 180}};
static const stroke_cm_t cm_butterfly[15] = {
    {300, 210}, {300, 440}, {300, 350}, {300, 280}, {300, 380},
    {300, 340}, {300, 260}, {300, 310}, {300, 260}, {300, 140},
    {300, 200}, {300, 350}, {300, 350}, {300, 260}, {300, 340}};
static const stroke_cm_t cm_breaststroke[14] = {
    {300, 420}, {300, 370}, {300, 230}, {300, 280}, {300, 320},
    {300, 270}, {300, 270}, {300, 370}, {300, 240}, {300, 440},
    {300, 230}, {300, 260}, {300, 250}, {300, 260}};
static const stroke_cm_t cm_backstroke[13] = {
    {300, 250}, {300, 380}, {300, 240}, {300, 350}, {300, 270},
    {300, 330}, {300, 270}, {300, 220}, {300, 450}, {300, 450},
    {300, 230}, {300, 260}, {300, 260}};
static const stroke_cm_t cm_freestyle[15] = {
    {300, 170}, {300, 240}, {300, 230}, {300, 270}, {300, 280},
    {300, 270}, {300, 280}, {300, 450}, {300, 190}, {300, 190},
    {300, 190}, {300, 450}, {300, 340}, {300, 250}, {300, 350}};
static const stroke_cm_t cm_tennis[23] = {
    {300, 180}, {300, 250}, {300, 400}, {300, 230}, {300, 240},
    {300, 340}, {300, 280}, {300, 260}, {300, 280}, {300, 260},
    {300, 260}, {300, 340}, {300, 340}, {300, 240}, {300, 370},
    {300, 280}, {300, 280}, {300, 440}, {300, 140}, {300, 170},
    {300, 430}, {300, 230}, {300, 400}};
static const stroke_cm_t cm_golf[15] = {
    {300, 180}, {300, 470}, {300, 450}, {300, 340}, {300, 360},
    {300, 370}, {300, 230}, {300, 370}, {300, 400}, {300, 200},
    {300, 320}, {300, 270}, {300, 250}, {300, 240}, {300, 250}};
static const stroke_cm_t cm_table_tennis[20] = {
    {300, 430}, {300, 350}, {300, 240}, {300, 360}, {300, 160},
    {300, 440}, {300, 430}, {300, 440}, {300, 380}, {300, 260},
    {300, 250}, {300, 310}, {300, 330}, {300, 390}, {300, 240},
    {300, 250}, {300, 340}, {300, 250}, {300, 370}, {300, 240}};
static const stroke_cm_t cm_skiing[16] = {
    {300, 370}, {300, 150}, {300, 170}, {300, 170}, {300, 400},
    {300, 200}, {300, 230}, {300, 370}, {300, 370}, {300, 230},
    {300, 370}, {300, 340}, {300, 270}, {300, 200}, {300, 340},
    {300, 230}};
static const stroke_cm_t cm_volleyball[15] = {
    {300, 220}, {300, 210}, {300, 210}, {300, 150}, {300, 200},
    {300, 390}, {300, 390}, {300, 250}, {300, 180}, {300, 340},
    {300, 230}, {300, 340}, {300, 260}, {300, 240}, {300, 350}};

/* 返回某模式的 0.1cm 行程表（按 mode_id 索引，未知模式回退到脉冲字段） */
static const stroke_cm_t *mode_cm_table(const motion_mode_t *mode)
{
    switch (mode->mode_id)
    {
    case 0:
        return cm_running;
    case 1:
        return cm_standing;
    case 2:
        return cm_climbing;
    case 3:
        return cm_sitting;
    case 4:
        return cm_back_training;
    case 5:
        return cm_leg_training;
    case 6:
        return cm_glute_training;
    case 7:
        return cm_cycling;
    case 8:
        return cm_butterfly;
    case 9:
        return cm_breaststroke;
    case 10:
        return cm_backstroke;
    case 11:
        return cm_freestyle;
    case 12:
        return cm_tennis;
    case 13:
        return cm_golf;
    case 14:
        return cm_table_tennis;
    case 15:
        return cm_skiing;
    case 16:
        return cm_volleyball;
    default:
        return NULL;
    }
}

/* 取第 idx 步的 0.1cm 行程；无表时返回 false */
static bool get_stroke_cm(const motion_mode_t *mode, uint8_t idx, uint16_t *a_cm10, uint16_t *b_cm10)
{
    const stroke_cm_t *t = mode_cm_table(mode);
    if (t == NULL || idx >= mode->step_count)
        return false;

    *a_cm10 = t[idx].a_cm10;
    *b_cm10 = t[idx].b_cm10;
    return (*a_cm10 > 0);
}

/* 0.1cm → 脉冲数（保留小数，供 move_distance 做时间补偿） */
static float cm10_to_pulses(uint16_t cm10)
{
    return ((float)cm10 / 10.0f) * PULSES_PER_CM;
}

// ===== 模式2: 久站 (7步) =====
static const mode_step_t steps_standing[7] = {
    {1, 420, 294, 120, SPEED_LOW}, // 10cm, 7cm
    {2, 588, 672, 60, SPEED_LOW},  // 14cm, 16cm
    {3, 630, 630, 60, SPEED_MID},  // 15cm, 15cm
    {4, 420, 588, 60, SPEED_LOW},  // 10cm, 14cm
    {5, 126, 294, 120, SPEED_LOW}, // 3cm, 7cm
    {6, 252, 588, 60, SPEED_MID},  // 6cm, 14cm
    {7, 1050, 210, 60, SPEED_MID}  // 25cm, 5cm
};
const motion_mode_t mode_standing = {1, "STANDING", steps_standing, 7};

// ===== 模式3: 爬山 (8步) =====
static const mode_step_t steps_climbing[8] = {
    {1, 378, 546, 60, SPEED_LOW},  // 9cm, 13cm
    {2, 420, 840, 60, SPEED_LOW},  // 10cm, 20cm
    {3, 630, 420, 120, SPEED_MID}, // 15cm, 10cm
    {4, 294, 420, 120, SPEED_MID}, // 7cm, 10cm
    {5, 630, 630, 120, SPEED_LOW}, // 15cm, 15cm
    {6, 294, 336, 60, SPEED_LOW},  // 7cm, 8cm
    {7, 126, 294, 60, SPEED_MID},  // 3cm, 7cm
    {8, 462, 546, 120, SPEED_MID}  // 11cm, 13cm
};
const motion_mode_t mode_climbing = {2, "CLIMBING", steps_climbing, 8};

// ===== 模式4: 久坐 (8步) =====
static const mode_step_t steps_sitting[8] = {
    {1, 336, 336, 60, SPEED_LOW},  // 8cm, 8cm
    {2, 630, 630, 60, SPEED_MID},  // 15cm, 15cm
    {3, 462, 504, 120, SPEED_LOW}, // 11cm, 12cm
    {4, 210, 210, 60, SPEED_LOW},  // 5cm, 5cm
    {5, 84, 84, 60, SPEED_LOW},    // 2cm, 2cm
    {6, 84, 210, 60, SPEED_LOW},   // 2cm, 5cm
    {7, 126, 168, 60, SPEED_LOW},  // 3cm, 4cm
    {8, 210, 210, 60, SPEED_MID}   // 5cm, 5cm
};
const motion_mode_t mode_sitting = {3, "SITTING", steps_sitting, 8};

// ===== 模式5: 背部训练 (7步) =====
static const mode_step_t steps_back_training[7] = {
    {1, 294, 336, 60, SPEED_LOW},  // 7cm, 8cm
    {2, 504, 504, 120, SPEED_LOW}, // 12cm, 12cm
    {3, 168, 252, 60, SPEED_LOW},  // 4cm, 6cm
    {4, 336, 294, 60, SPEED_LOW},  // 8cm, 7cm
    {5, 252, 378, 60, SPEED_LOW},  // 6cm, 9cm
    {6, 126, 126, 60, SPEED_LOW},  // 3cm, 3cm
    {7, 168, 84, 60, SPEED_LOW}    // 4cm, 2cm
};
const motion_mode_t mode_back_training = {4, "BACK_TRAINING", steps_back_training, 7};

// ===== 模式6: 腿部训练 (7步) =====
static const mode_step_t steps_leg_training[7] = {
    {1, 336, 336, 60, SPEED_LOW},   // 8cm, 8cm
    {2, 210, 210, 60, SPEED_LOW},   // 5cm, 5cm
    {3, 630, 630, 60, SPEED_MID},   // 15cm, 15cm
    {4, 378, 378, 120, SPEED_MID},  // 9cm, 9cm
    {5, 1050, 210, 120, SPEED_MID}, // 25cm, 5cm
    {6, 378, 252, 60, SPEED_LOW},   // 9cm, 6cm
    {7, 336, 336, 60, SPEED_LOW}    // 8cm, 8cm
};
const motion_mode_t mode_leg_training = {5, "LEG_TRAINING", steps_leg_training, 7};

// ===== 模式7: 臀部训练 (7步) =====
static const mode_step_t steps_glute_training[7] = {
    {1, 1260, 1050, 190, SPEED_MID},  // 30cm, 25cm
    {2, 1260, 1890, 500, SPEED_HIGH}, // 30cm, 45cm
    {3, 1260, 1638, 260, SPEED_MID},  // 30cm, 39cm
    {4, 1260, 1344, 230, SPEED_MID},  // 30cm, 32cm
    {5, 1260, 1092, 230, SPEED_MID},  // 30cm, 26cm
    {6, 1260, 756, 400, SPEED_MID},   // 30cm, 18cm
    {7, 1260, 672, 490, SPEED_MID}    // 30cm, 16cm
};
const motion_mode_t mode_glute_training = {6, "GLUTE_TRAINING", steps_glute_training, 7};

// ===== 模式8: 骑行 (10步) =====
static const mode_step_t steps_cycling[10] = {
    {1, 1260, 1680, 360, SPEED_MID}, // 30cm, 40cm
    {2, 1260, 1092, 360, SPEED_MID}, // 30cm, 26cm
    {3, 1260, 630, 480, SPEED_MID},  // 30cm, 15cm
    {4, 1260, 756, 320, SPEED_MID},  // 30cm, 18cm
    {5, 1680, 1260, 300, SPEED_MID}, // 40cm, 30cm
    {6, 1260, 1722, 300, SPEED_MID}, // 30cm, 41cm
    {7, 1260, 630, 500, SPEED_MID},  // 30cm, 15cm
    {8, 1260, 840, 400, SPEED_MID},  // 30cm, 20cm
    {9, 1260, 1218, 200, SPEED_MID}, // 30cm, 29cm
    {10, 1260, 756, 450, SPEED_MID}  // 30cm, 18cm
};
const motion_mode_t mode_cycling = {7, "CYCLING", steps_cycling, 10};

// ===== 模式9: 蝶泳 (15步) =====
static const mode_step_t steps_butterfly[15] = {
    {1, 1260, 882, 280, SPEED_MID},   // 30cm, 21cm
    {2, 1260, 1848, 410, SPEED_MID},  // 30cm, 44cm
    {3, 1260, 1470, 250, SPEED_MID},  // 30cm, 35cm
    {4, 1260, 1176, 280, SPEED_MID},  // 30cm, 28cm
    {5, 1260, 1596, 280, SPEED_MID},  // 30cm, 38cm
    {6, 1260, 1428, 150, SPEED_MID},  // 30cm, 34cm
    {7, 1260, 1092, 150, SPEED_MID},  // 30cm, 26cm
    {8, 1260, 1302, 110, SPEED_MID},  // 30cm, 31cm
    {9, 1260, 1092, 110, SPEED_MID},  // 30cm, 26cm
    {10, 1260, 588, 400, SPEED_MID},  // 30cm, 14cm
    {11, 1260, 840, 270, SPEED_MID},  // 30cm, 20cm
    {12, 1260, 1470, 250, SPEED_MID}, // 30cm, 35cm
    {13, 1260, 1470, 250, SPEED_MID}, // 30cm, 35cm
    {14, 1260, 1092, 250, SPEED_MID}, // 30cm, 26cm
    {15, 1260, 1428, 250, SPEED_MID}  // 30cm, 34cm
};
const motion_mode_t mode_butterfly = {8, "BUTTERFLY", steps_butterfly, 15};

// ===== 模式10: 蛙泳 (14步) =====
static const mode_step_t steps_breaststroke[14] = {
    {1, 1260, 1764, 400, SPEED_MID},  // 30cm, 42cm
    {2, 1260, 1554, 280, SPEED_MID},  // 30cm, 37cm
    {3, 1260, 966, 280, SPEED_MID},   // 30cm, 23cm
    {4, 1260, 1176, 110, SPEED_MID},  // 30cm, 28cm
    {5, 1260, 1344, 110, SPEED_MID},  // 30cm, 32cm
    {6, 1260, 1134, 150, SPEED_MID},  // 30cm, 27cm
    {7, 1260, 1134, 150, SPEED_MID},  // 30cm, 27cm
    {8, 1260, 1554, 240, SPEED_MID},  // 30cm, 37cm
    {9, 1260, 1008, 240, SPEED_MID},  // 30cm, 24cm
    {10, 1260, 1848, 400, SPEED_MID}, // 30cm, 44cm
    {11, 1260, 966, 270, SPEED_MID},  // 30cm, 23cm
    {12, 1260, 1092, 250, SPEED_MID}, // 30cm, 26cm
    {13, 1260, 1050, 250, SPEED_MID}, // 30cm, 25cm
    {14, 1260, 1092, 240, SPEED_MID}  // 30cm, 26cm
};
const motion_mode_t mode_breaststroke = {9, "BREASTSTROKE", steps_breaststroke, 14};

// ===== 模式11: 仰泳 (13步) =====
static const mode_step_t steps_backstroke[13] = {
    {1, 1260, 1050, 240, SPEED_MID},  // 30cm, 25cm
    {2, 1260, 1596, 280, SPEED_MID},  // 30cm, 38cm
    {3, 1260, 1008, 280, SPEED_MID},  // 30cm, 24cm
    {4, 1260, 1470, 180, SPEED_MID},  // 30cm, 35cm
    {5, 1260, 1134, 180, SPEED_MID},  // 30cm, 27cm
    {6, 1260, 1386, 110, SPEED_MID},  // 30cm, 33cm
    {7, 1260, 1134, 110, SPEED_MID},  // 30cm, 27cm
    {8, 1260, 924, 270, SPEED_MID},   // 30cm, 22cm
    {9, 1260, 1890, 400, SPEED_MID},  // 30cm, 45cm
    {10, 1260, 1890, 490, SPEED_MID}, // 30cm, 45cm
    {11, 1260, 966, 250, SPEED_MID},  // 30cm, 23cm
    {12, 1260, 1092, 250, SPEED_MID}, // 30cm, 26cm
    {13, 1260, 1092, 250, SPEED_MID}  // 30cm, 26cm
};
const motion_mode_t mode_backstroke = {10, "BACKSTROKE", steps_backstroke, 13};

// ===== 模式12: 自由泳 (15步) =====
static const mode_step_t steps_freestyle[15] = {
    {1, 1260, 714, 400, SPEED_MID},   // 30cm, 17cm
    {2, 1260, 1008, 280, SPEED_MID},  // 30cm, 24cm
    {3, 1260, 966, 280, SPEED_MID},   // 30cm, 23cm
    {4, 1260, 1134, 160, SPEED_MID},  // 30cm, 27cm
    {5, 1260, 1176, 160, SPEED_MID},  // 30cm, 28cm
    {6, 1260, 1134, 160, SPEED_MID},  // 30cm, 27cm
    {7, 1260, 1176, 160, SPEED_MID},  // 30cm, 28cm
    {8, 1260, 1890, 400, SPEED_MID},  // 30cm, 45cm
    {9, 1260, 798, 300, SPEED_MID},   // 30cm, 19cm
    {10, 1260, 798, 300, SPEED_MID},  // 30cm, 19cm
    {11, 1260, 798, 270, SPEED_MID},  // 30cm, 19cm
    {12, 1260, 1890, 400, SPEED_MID}, // 30cm, 45cm
    {13, 1260, 1428, 240, SPEED_MID}, // 30cm, 34cm
    {14, 1260, 1050, 240, SPEED_MID}, // 30cm, 25cm
    {15, 1260, 1470, 240, SPEED_MID}  // 30cm, 35cm
};
const motion_mode_t mode_freestyle = {11, "FREESTYLE", steps_freestyle, 15};

// ===== 模式13: 网球 (23步) =====
static const mode_step_t steps_tennis[23] = {
    {1, 1260, 756, 490, SPEED_MID},   // 30cm, 18cm
    {2, 1260, 1050, 250, SPEED_MID},  // 30cm, 25cm
    {3, 1260, 1680, 280, SPEED_MID},  // 30cm, 40cm
    {4, 1260, 966, 280, SPEED_MID},   // 30cm, 23cm
    {5, 1260, 1008, 280, SPEED_MID},  // 30cm, 24cm
    {6, 1260, 1428, 150, SPEED_MID},  // 30cm, 34cm
    {7, 1260, 1176, 160, SPEED_MID},  // 30cm, 28cm
    {8, 1260, 1092, 100, SPEED_MID},  // 30cm, 26cm
    {9, 1260, 1176, 100, SPEED_MID},  // 30cm, 28cm
    {10, 1260, 1092, 150, SPEED_MID}, // 30cm, 26cm
    {11, 1260, 1092, 150, SPEED_MID}, // 30cm, 26cm
    {12, 1260, 1428, 190, SPEED_MID}, // 30cm, 34cm
    {13, 1260, 1428, 190, SPEED_MID}, // 30cm, 34cm
    {14, 1260, 1008, 240, SPEED_MID}, // 30cm, 24cm
    {15, 1260, 1554, 240, SPEED_MID}, // 30cm, 37cm
    {16, 1260, 1176, 120, SPEED_MID}, // 30cm, 28cm
    {17, 1260, 1176, 120, SPEED_MID}, // 30cm, 28cm
    {18, 1260, 1848, 500, SPEED_MID}, // 30cm, 44cm
    {19, 1260, 588, 500, SPEED_MID},  // 30cm, 14cm
    {20, 1260, 714, 450, SPEED_MID},  // 30cm, 17cm
    {21, 1260, 1806, 450, SPEED_MID}, // 30cm, 43cm
    {22, 1260, 966, 320, SPEED_MID},  // 30cm, 23cm
    {23, 1260, 1680, 400, SPEED_MID}  // 30cm, 40cm
};
const motion_mode_t mode_tennis = {12, "TENNIS", steps_tennis, 23};

// ===== 模式14: 高尔夫 (15步) =====
static const mode_step_t steps_golf[15] = {
    {1, 1260, 756, 400, SPEED_MID},   // 30cm, 18cm
    {2, 1260, 1974, 480, SPEED_MID},  // 30cm, 47cm
    {3, 1260, 1890, 490, SPEED_MID},  // 30cm, 45cm
    {4, 1260, 1428, 240, SPEED_MID},  // 30cm, 34cm
    {5, 1260, 1512, 280, SPEED_MID},  // 30cm, 36cm
    {6, 1260, 1554, 320, SPEED_MID},  // 30cm, 37cm
    {7, 1260, 966, 360, SPEED_MID},   // 30cm, 23cm
    {8, 1260, 1554, 360, SPEED_MID},  // 30cm, 37cm
    {9, 1260, 1680, 480, SPEED_MID},  // 30cm, 40cm
    {10, 1260, 840, 480, SPEED_MID},  // 30cm, 20cm
    {11, 1260, 1344, 150, SPEED_MID}, // 30cm, 32cm
    {12, 1260, 1134, 150, SPEED_MID}, // 30cm, 27cm
    {13, 1260, 1050, 240, SPEED_MID}, // 30cm, 25cm
    {14, 1260, 1008, 240, SPEED_MID}, // 30cm, 24cm
    {15, 1260, 1050, 240, SPEED_MID}  // 30cm, 25cm
};
const motion_mode_t mode_golf = {13, "GOLF", steps_golf, 15};

// ===== 模式15: 乒乓球 (20步) =====
static const mode_step_t steps_table_tennis[20] = {
    {1, 1260, 1806, 400, SPEED_MID},  // 30cm, 43cm
    {2, 1260, 1470, 230, SPEED_MID},  // 30cm, 35cm
    {3, 1260, 1008, 270, SPEED_MID},  // 30cm, 24cm
    {4, 1260, 1512, 290, SPEED_MID},  // 30cm, 36cm
    {5, 1260, 672, 490, SPEED_MID},   // 30cm, 16cm
    {6, 1260, 1848, 490, SPEED_MID},  // 30cm, 44cm
    {7, 1260, 1806, 450, SPEED_MID},  // 30cm, 43cm
    {8, 1260, 1848, 450, SPEED_MID},  // 30cm, 44cm
    {9, 1260, 1596, 300, SPEED_MID},  // 30cm, 38cm
    {10, 1260, 1092, 150, SPEED_MID}, // 30cm, 26cm
    {11, 1260, 1050, 150, SPEED_MID}, // 30cm, 25cm
    {12, 1260, 1302, 110, SPEED_MID}, // 30cm, 31cm
    {13, 1260, 1386, 110, SPEED_MID}, // 30cm, 33cm
    {14, 1260, 1638, 280, SPEED_MID}, // 30cm, 39cm
    {15, 1260, 1008, 280, SPEED_MID}, // 30cm, 24cm
    {16, 1260, 1050, 190, SPEED_MID}, // 30cm, 25cm
    {17, 1260, 1428, 190, SPEED_MID}, // 30cm, 34cm
    {18, 1260, 1050, 230, SPEED_MID}, // 30cm, 25cm
    {19, 1260, 1554, 230, SPEED_MID}, // 30cm, 37cm
    {20, 1260, 1008, 230, SPEED_MID}  // 30cm, 24cm
};
const motion_mode_t mode_table_tennis = {14, "TABLE_TENNIS", steps_table_tennis, 20};

// ===== 模式16: 滑雪 (16步) =====
static const mode_step_t steps_skiing[16] = {
    {1, 1260, 1554, 500, SPEED_MID},  // 30cm, 37cm
    {2, 1260, 630, 500, SPEED_MID},   // 30cm, 15cm
    {3, 1260, 714, 450, SPEED_MID},   // 30cm, 17cm
    {4, 1260, 714, 450, SPEED_MID},   // 30cm, 17cm
    {5, 1260, 1680, 480, SPEED_MID},  // 30cm, 40cm
    {6, 1260, 840, 480, SPEED_MID},   // 30cm, 20cm
    {7, 1260, 966, 280, SPEED_MID},   // 30cm, 23cm
    {8, 1260, 1554, 280, SPEED_MID},  // 30cm, 37cm
    {9, 1260, 1554, 310, SPEED_MID},  // 30cm, 37cm
    {10, 1260, 966, 350, SPEED_MID},  // 30cm, 23cm
    {11, 1260, 1554, 350, SPEED_MID}, // 30cm, 37cm
    {12, 1260, 1428, 180, SPEED_MID}, // 30cm, 34cm
    {13, 1260, 1134, 180, SPEED_MID}, // 30cm, 27cm
    {14, 1260, 840, 400, SPEED_MID},  // 30cm, 20cm
    {15, 1260, 1428, 230, SPEED_MID}, // 30cm, 34cm
    {16, 1260, 966, 350, SPEED_MID}   // 30cm, 23cm
};
const motion_mode_t mode_skiing = {15, "SKIING", steps_skiing, 16};

// ===== 模式17: 排球 (15步) =====
static const mode_step_t steps_volleyball[15] = {
    {1, 1260, 924, 310, SPEED_MID},   // 30cm, 22cm
    {2, 1260, 882, 370, SPEED_MID},   // 30cm, 21cm
    {3, 1260, 882, 370, SPEED_MID},   // 30cm, 21cm
    {4, 1260, 630, 490, SPEED_MID},   // 30cm, 15cm
    {5, 1260, 840, 370, SPEED_MID},   // 30cm, 20cm
    {6, 1260, 1638, 360, SPEED_MID},  // 30cm, 39cm
    {7, 1260, 1638, 500, SPEED_MID},  // 30cm, 39cm
    {8, 1260, 1050, 300, SPEED_MID},  // 30cm, 25cm
    {9, 1260, 756, 400, SPEED_MID},   // 30cm, 18cm
    {10, 1260, 1428, 240, SPEED_MID}, // 30cm, 34cm
    {11, 1260, 966, 270, SPEED_MID},  // 30cm, 23cm
    {12, 1260, 1428, 150, SPEED_MID}, // 30cm, 34cm
    {13, 1260, 1092, 150, SPEED_MID}, // 30cm, 26cm
    {14, 1260, 1008, 230, SPEED_MID}, // 30cm, 24cm
    {15, 1260, 1470, 150, SPEED_MID}  // 30cm, 35cm
};
const motion_mode_t mode_volleyball = {16, "VOLLEYBALL", steps_volleyball, 15};

// ===== 模式列表 =====
static const motion_mode_t *all_modes[] = {&mode_running, &mode_standing, &mode_climbing,
                                           &mode_sitting, &mode_back_training, &mode_leg_training,
                                           &mode_glute_training, &mode_cycling, &mode_butterfly,
                                           &mode_breaststroke, &mode_backstroke, &mode_freestyle,
                                           &mode_tennis, &mode_golf, &mode_table_tennis,
                                           &mode_skiing, &mode_volleyball, NULL};

/*==============================================================================
 * 核心函数: 霍尔控制单次运动
 *============================================================================*/
/* 霍尔无信号保护：连续这么久没有新脉冲就判定传感器失效 */
#define HALL_LOST_TIMEOUT_MS 3000
/* 行程采样周期 */
#define PULSE_POLL_MS 5
/* 停机后滑行测量时长 */
#define COAST_SETTLE_MS 150
/* 无历史速度时的脉冲周期兜底值 (us)，约 300ms/脉冲 */
#define PERIOD_FALLBACK_US 300000.0f

/* 跨行程学习量：停机滑行脉冲数、脉冲周期 */
static float s_coast_pulses = 0.0f;
static float s_period_us = 0.0f;

/**
 * @brief 停机并学习滑行脉冲
 */
static void stop_and_learn(void)
{
    int32_t stop_count = sensor_get_count();
    motor_boost_stop();
    vTaskDelay(pdMS_TO_TICKS(COAST_SETTLE_MS));

    float extra = (float)(sensor_get_count() - stop_count);
    if (extra < 0.0f)
        extra = 0.0f;

    s_coast_pulses = 0.7f * s_coast_pulses + 0.3f * extra;
    if (s_coast_pulses > 1.5f)
        s_coast_pulses = 1.5f;
}

/**
 * @brief 单程运动：走 pulses_f 个脉冲（支持小数）
 *
 * 6 脉冲/圈的霍尔只能给出 2.3cm 的整数刻度，所以策略是：
 *   - 整脉冲部分用电平计数闭环
 *   - 小数部分用"上一个脉冲周期 × 余量"计时补足
 *   - 停机滑行量在线学习并在下一次目标里扣除
 *
 * @param is_forward      true 正转，false 反转
 * @param pulses_f        目标脉冲数（可带小数）
 * @param speed           速度档位 (PWM)
 * @param step_start_time 步骤开始的时间戳（ms）
 * @param duration_sec    步骤总时长（秒）
 * @return true = 达标, false = 超时 / 被停止 / 霍尔失效
 */
static bool move_distance(bool is_forward, float pulses_f, uint16_t speed,
                          uint32_t step_start_time, uint16_t duration_sec)
{
    if (pulses_f <= 0.01f)
    {
        ESP_LOGW(TAG, "distance = 0, skip");
        return true;
    }

    int32_t start_count = sensor_get_count();

    /* 制动点 = 目标 - 已学到的滑行量 */
    float stop_f = pulses_f - s_coast_pulses;
    if (stop_f < 0.3f)
        stop_f = 0.3f;

    uint32_t whole = (uint32_t)stop_f;
    float frac = stop_f - (float)whole;
    if (frac < 0.05f)
        frac = 0.0f;

    /* 先停再换向，避免 smooth_switch 的 350ms 空转 */
    motor_start_dir(is_forward, speed);

    ESP_LOGI(TAG, "Move %s: %.2f pulses (%.1fcm) whole=%lu frac=%.2f coast=%.2f",
             is_forward ? "FWD" : "REV", pulses_f, pulses_f / PULSES_PER_CM,
             (unsigned long)whole, frac, s_coast_pulses);

    uint16_t approach_pwm = (uint16_t)((speed * 2U) / 3U);
    bool braking = false;
    uint32_t last_done = 0;
    uint32_t last_progress_ms = esp_timer_get_time() / 1000;
    float period_us = (s_period_us > 1000.0f) ? s_period_us : PERIOD_FALLBACK_US;
    float last_dt_us = 0.0f; // 最近一次实测脉冲间隔（反映当前实际速度）
    int64_t t_prev_pulse_us = 0;
    int64_t t_whole_us = 0;

    while (1)
    {
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(PULSE_POLL_MS));

        // 检查是否被外部停止
        if (!is_running)
        {
            motor_boost_stop();
            return false;
        }

        int32_t delta = sensor_get_count() - start_count;
        uint32_t done = (delta > 0) ? (uint32_t)delta : 0;

        // 脉冲周期估计（第一个间隔含加速段，丢弃）
        if (done != last_done)
        {
            int64_t now_us = esp_timer_get_time();
            if (t_prev_pulse_us != 0)
            {
                float dt = (float)(now_us - t_prev_pulse_us);
                if (dt > 0.0f && dt < 5000000.0f)
                {
                    period_us = 0.7f * period_us + 0.3f * dt;
                    last_dt_us = dt;
                }
            }
            t_prev_pulse_us = now_us;
            last_done = done;
            last_progress_ms = (uint32_t)(now_us / 1000);
            if (done >= whole && t_whole_us == 0)
                t_whole_us = now_us;
        }

        // 整脉冲到了 → 判断小数余量的时间是否跑够
        if (done >= whole)
        {
            bool finished = false;

            if (frac <= 0.0f)
            {
                finished = true;
            }
            else
            {
                if (t_whole_us == 0)
                    t_whole_us = esp_timer_get_time();

                // 末段按"当前实际速度"（最近一次实测间隔）折算余量时间
                float frac_period = (last_dt_us > 0.0f) ? last_dt_us : period_us;
                if ((float)(esp_timer_get_time() - t_whole_us) >= frac * frac_period)
                    finished = true;
            }

            if (finished)
            {
                stop_and_learn();
                s_period_us = period_us;
                ESP_LOGI(TAG, "reach: %lu pulses (%.1fcm) coast=%.2f",
                         (unsigned long)done, (float)done / PULSES_PER_CM, s_coast_pulses);

                /* 逐程核对"目标脉冲 vs 实测脉冲"（含停机滑行），验证霍尔行程用 */
                {
                    int32_t actual = sensor_get_count() - start_count;
                    if (actual < 0)
                        actual = -actual;

                    ESP_LOGI(TAG, "VERIFY %s: target=%.2fpl actual=%ldpl err=%+.2fpl",
                             is_forward ? "FWD" : "REV", pulses_f, (long)actual,
                             (float)actual - pulses_f);
                }
                return true;
            }
        }

        // 剩最后 1 个脉冲 → 降速，减小惯性冲过
        if (!braking && (done + 1) >= whole)
        {
            braking = true;
            motor_boost_set_target_pwm(approach_pwm);
        }

        // 霍尔无信号保护（制动段速度低，放宽超时）
        uint32_t lost_timeout = braking ? (HALL_LOST_TIMEOUT_MS * 3U) : HALL_LOST_TIMEOUT_MS;
        if ((esp_timer_get_time() / 1000) - last_progress_ms > lost_timeout)
        {
            motor_boost_stop();
            ESP_LOGE(TAG, "HALL NO SIGNAL! %lu/%lu pulses, abort",
                     (unsigned long)done, (unsigned long)whole);
            return false;
        }

        // 检查步骤总时间
        uint32_t elapsed = (esp_timer_get_time() / 1000) - step_start_time;
        if (elapsed >= (uint32_t)duration_sec * 1000)
        {
            ESP_LOGW(TAG, "Step duration reached! %lu/%lu pulses, %lu ms",
                     (unsigned long)done, (unsigned long)whole, elapsed);
            motor_boost_stop();
            return false;
        }
    }
}
/*==============================================================================
 * 核心函数: 等待负载检测
 *============================================================================*/
static bool wait_for_load_detection(uint16_t speed)
{
    ESP_LOGI(TAG, "Homing: waiting for load (current > %.2fA)...", CURRENT_THRESHOLD_A);

    // 先正向低速转动 (经 motor_boost, 开环)
    motor_start_dir(true, speed);

    // 电流采样自检：转起来后仍读不到电流 → 采样链路失效，放弃归位，避免盲推
    vTaskDelay(pdMS_TO_TICKS(300));
    float probe = bat_adc_get_current_a();
    if (probe < (CURRENT_THRESHOLD_A * 0.2f))
    {
        motor_boost_stop();
        ESP_LOGE(TAG, "Current sense invalid (%.3fA), skip homing", probe);
        return true;
    }

    uint32_t start_time = esp_timer_get_time() / 1000;

    while (1)
    {
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(50));

        if (!is_running)
        {
            motor_boost_stop();
            return false;
        }

        // 检测电流
        if (bat_adc_is_load_detected())
        {
            motor_boost_stop();
            vTaskDelay(pdMS_TO_TICKS(200));
            ESP_LOGI(TAG, "✅ Load detected! Current > %.2fA", CURRENT_THRESHOLD_A);
            return true;
        }

        // 超时保护: 5秒
        uint32_t elapsed = (esp_timer_get_time() / 1000) - start_time;
        if (elapsed >= 5000)
        {
            motor_boost_stop();
            ESP_LOGW(TAG, "⚠️ Load detection timeout, continuing");
            return true;
        }
    }
}

/*==============================================================================
 * 核心函数: 执行单个步骤 (霍尔控制 + 电流检测 + 超时保护)
 *============================================================================*/
static void do_reciprocating_motion(const mode_step_t *step, uint16_t a_cm10, uint16_t b_cm10, uint16_t speed)
{
    if (!step || !is_running)
    {
        return;
    }

    // 0.1cm 行程为权威源；为 0 时回退到脉冲字段（兼容未知模式）
    float stroke_fwd = a_cm10 ? cm10_to_pulses(a_cm10) : (float)step->origin_to_a;
    float stroke_rev = b_cm10 ? cm10_to_pulses(b_cm10) : (float)step->origin_to_b;

    if (a_cm10 > 0)
        ESP_LOGI(TAG, "Step %d: FWD=%.1fcm REV=%.1fcm (%.2f/%.2f pulses), %ds, %s(%d)",
                 step->step, stroke_fwd / PULSES_PER_CM, stroke_rev / PULSES_PER_CM,
                 stroke_fwd, stroke_rev, step->duration_sec, get_speed_name(speed), speed);
    else
        ESP_LOGI(TAG, "Step %d: A=%lu B=%lu pulses, %ds, %s(%d)",
                 step->step, step->origin_to_a, step->origin_to_b,
                 step->duration_sec, get_speed_name(speed), speed);

    // 往复机构 A、B 不相等 → 每个循环净漂移，先告警
    if (stroke_rev != stroke_fwd)
    {
        ESP_LOGW(TAG, "Step %d: A!=B, drift %.1fcm per cycle",
                 step->step, (stroke_fwd - stroke_rev) / PULSES_PER_CM);
    }

    // 1. 记录步骤起点（结束时回到这里，避免下一步起点漂移）
    int32_t step_start_count = sensor_get_count();

    // 2. 记录步骤开始时间
    uint32_t step_start_time = esp_timer_get_time() / 1000;
    bool go_to_a = true;

    char start_msg[32];
    snprintf(start_msg, sizeof(start_msg), "Step%d Start", step->step);
    send_motion_status(current_conn_handle, start_msg);

    // 3. 循环: 正程 ↔ 反程，直到步骤总时间到，或被停止
    while (is_running)
    {
        esp_task_wdt_reset();

        // 每次循环前检查步骤总时间
        uint32_t elapsed = (esp_timer_get_time() / 1000) - step_start_time;
        if (elapsed >= (uint32_t)step->duration_sec * 1000)
        {
            ESP_LOGI(TAG, "Step duration completed (%lu ms)", elapsed);
            break;
        }

        float target = go_to_a ? stroke_fwd : stroke_rev;

        // 单程运动：达标返回 true，超时/停止/无信号返回 false
        if (!move_distance(go_to_a, target, speed, step_start_time, step->duration_sec))
        {
            break;
        }

        // 换向
        go_to_a = !go_to_a;
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    // 4. 步骤结束：把位置补回步骤起点（被用户停止时不回位）
    motor_boost_stop();
    vTaskDelay(pdMS_TO_TICKS(100));

    if (is_running)
    {
        int32_t net = sensor_get_count() - step_start_count;
        if (net >= 1 || net <= -1)
        {
            ESP_LOGI(TAG, "Restore to step origin: %ld pulses (%.1fcm)",
                     (long)net, (float)net / PULSES_PER_CM);

            uint32_t t0 = esp_timer_get_time() / 1000;
            bool fwd = (net < 0);
            float dist = (float)((net < 0) ? -net : net);
            if (!move_distance(fwd, dist, speed, t0, 30))
                ESP_LOGW(TAG, "Position restore incomplete");
        }
    }

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "Step %d COMPLETED", step->step);
    ESP_LOGI(TAG, "========================================");
}
/*==============================================================================
 * 单步任务
 *============================================================================*/
/* 参数异常时统一回收任务 */
static void abort_motion_task(void *arg)
{
    ESP_LOGE(TAG, "current_mode is NULL");
    vPortFree(arg);
    esp_task_wdt_delete(NULL);
    vTaskDelete(NULL);
}

/* 任务正常结束：清状态、释放参数、删除自身 */
static void finish_motion_task(void *arg)
{
    is_running = false;
    current_mode = NULL;
    motion_task_handle = NULL;

    vPortFree(arg);
    esp_task_wdt_delete(NULL);
    vTaskDelete(NULL);
}

static void step_task(void *arg)
{
    esp_task_wdt_add(NULL);

    uint16_t *params = (uint16_t *)arg;
    uint8_t step_index = (uint8_t)params[0];
    uint16_t speed = params[1];

    const motion_mode_t *mode = current_mode;
    if (!mode)
    {
        abort_motion_task(arg);
        return;
    }

    const mode_step_t *step = &mode->steps[step_index];

    uint16_t a_cm10 = 0, b_cm10 = 0;
    get_stroke_cm(mode, step_index, &a_cm10, &b_cm10);

    ESP_LOGI(TAG, "=== [%s] Step %d Start ===", mode->name, step->step);

    // 单步模式也只归位一次，随后进入纯往复
    wait_for_load_detection(speed);

    do_reciprocating_motion(step, a_cm10, b_cm10, speed);

    ESP_LOGI(TAG, "=== [%s] Step %d Completed ===", mode->name, step->step);

    finish_motion_task(arg);
}

/*==============================================================================
 * 完整模式任务 (依次执行所有步骤)
 *============================================================================*/
static void full_mode_task(void *arg)
{
    esp_task_wdt_add(NULL);

    uint16_t *params = (uint16_t *)arg;
    uint16_t speed = *params;

    // 重新获取模式
    const motion_mode_t *mode = current_mode;
    if (!mode)
    {
        abort_motion_task(arg);
        return;
    }

    ESP_LOGI(TAG, "=== [%s] Full Mode Start ===", mode->name);
    ESP_LOGI(TAG, "Total steps: %d, Speed: %s(%d)", mode->step_count, get_speed_name(speed), speed);

    // 整个模式只在开头归位一次；每个步骤结束会自己回到步骤起点
    wait_for_load_detection(speed);

    for (int i = 0; i < mode->step_count; i++)
    {
        if (!is_running)
        {
            ESP_LOGI(TAG, "Stopped by user at step %d", i + 1);
            break;
        }

        const mode_step_t *step = &mode->steps[i];

        uint16_t a_cm10 = 0, b_cm10 = 0;
        get_stroke_cm(mode, (uint8_t)i, &a_cm10, &b_cm10);

        ESP_LOGI(TAG, "--- Step %d/%d ---", i + 1, mode->step_count);

        do_reciprocating_motion(step, a_cm10, b_cm10, speed);

        if (!is_running)
        {
            ESP_LOGI(TAG, "Stopped by user at step %d", i + 1);
            break;
        }

        if (i < mode->step_count - 1)
        {
            ESP_LOGI(TAG, "Pausing before next step...");
            motor_boost_stop();

            if (is_running)
            {
                esp_task_wdt_reset();
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            if (!is_running)
            {
                ESP_LOGI(TAG, "Stopped during delay");
                break;
            }
        }
    }

    if (is_running)
    {
        ESP_LOGI(TAG, "=== [%s] All Steps Completed! ===", mode->name);
    }
    else
    {
        ESP_LOGI(TAG, "=== [%s] Stopped by user ===", mode->name);
    }

    motor_boost_stop();
    finish_motion_task(arg);
}

/*==============================================================================
 * 公共函数
 *============================================================================*/

const motion_mode_t *motion_mode_get(uint8_t mode_id)
{
    for (int i = 0; all_modes[i] != NULL; i++)
    {
        if (all_modes[i]->mode_id == mode_id)
        {
            return all_modes[i];
        }
    }
    return NULL;
}

/* 统一创建运动任务（单步/整模式共用） */
static bool start_motion_task(TaskFunction_t fn, const char *name, uint16_t p0, uint16_t p1)
{
    uint16_t *params = (uint16_t *)pvPortMalloc(2 * sizeof(uint16_t));
    if (!params)
    {
        ESP_LOGE(TAG, "Memory alloc failed");
        is_running = false;
        current_mode = NULL;
        return false;
    }
    params[0] = p0;
    params[1] = p1;

    if (xTaskCreate(fn, name, 8192, params, 3, &motion_task_handle) != pdPASS)
    {
        ESP_LOGE(TAG, "Task create failed");
        is_running = false;
        current_mode = NULL;
        vPortFree(params);
        return false;
    }
    return true;
}

bool motion_mode_start_step(uint8_t mode_id, uint8_t step_index, uint16_t speed)
{
    const motion_mode_t *mode = motion_mode_get(mode_id);
    if (!mode)
    {
        ESP_LOGE(TAG, "Mode %d not found", mode_id);
        return false;
    }

    if (step_index >= mode->step_count)
    {
        ESP_LOGE(TAG, "Step %d out of range (max %d)", step_index, mode->step_count - 1);
        return false;
    }

    if (is_running)
    {
        ESP_LOGW(TAG, "Already running");
        return false;
    }

    current_mode = mode;
    speed = get_valid_speed(speed, mode->steps[step_index].default_speed);
    is_running = true;

    char task_name[16];
    snprintf(task_name, sizeof(task_name), "M%dS%d", mode_id, step_index + 1);

    return start_motion_task(step_task, task_name, step_index, speed);
}

bool motion_mode_start_full(uint8_t mode_id, uint16_t speed)
{
    const motion_mode_t *mode = motion_mode_get(mode_id);
    if (!mode)
    {
        ESP_LOGE(TAG, "Mode %d not found", mode_id);
        return false;
    }

    if (is_running)
    {
        ESP_LOGW(TAG, "Already running");
        return false;
    }

    current_mode = mode;
    speed = get_valid_speed(speed, mode->steps[0].default_speed);   /* 0 → 默认速度 */
    is_running = true;

    char task_name[16];
    snprintf(task_name, sizeof(task_name), "M%dFull", mode_id);

    return start_motion_task(full_mode_task, task_name, speed, 0);
}

void motion_mode_stop(void)
{
    if (!is_running)
    {
        ESP_LOGW(TAG, "Not running");
        return;
    }

    ESP_LOGI(TAG, "Stopping [%s]...", current_mode ? current_mode->name : "Unknown");

    is_running = false;
    motor_boost_stop();

    if (motion_task_handle != NULL)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
        motion_task_handle = NULL;
    }
    current_mode = NULL;
}

bool motion_mode_is_active(void) { return is_running; }

const char *motion_mode_get_current_name(void) { return current_mode ? current_mode->name : "None"; }

uint8_t motion_mode_get_count(void)
{
    uint8_t count = 0;
    while (all_modes[count] != NULL)
        count++;
    return count;
}

const char *motion_mode_get_name(uint16_t mode_id)
{
    const motion_mode_t *mode = motion_mode_get(mode_id);
    return mode ? mode->name : "Unknown";
}

/*==============================================================================
 * BLE配置接口
 *============================================================================*/

bool motion_mode_set_config(uint8_t mode_id, uint8_t step_index, uint16_t speed)
{
    if (is_running)
    {
        motion_mode_stop();
    }

    const motion_mode_t *mode = motion_mode_get(mode_id);
    if (!mode)
    {
        ESP_LOGE(TAG, "Mode %d not found", mode_id);
        return false;
    }

    if (step_index != 255 && step_index >= mode->step_count)
    {
        ESP_LOGE(TAG, "Step %d out of range (max %d)", step_index, mode->step_count - 1);
        return false;
    }

    if (!is_valid_speed(speed))
    {
        ESP_LOGW(TAG, "Invalid speed: %d, using MID", speed);
        speed = SPEED_MID;
    }

    current_config.mode_id = mode_id;
    current_config.step_index = step_index;
    current_config.speed = speed;
    current_config.is_configured = true;

    ESP_LOGI(TAG, "Config saved: Mode=%d, Step=%d, Speed=%s(%d)", mode_id, step_index == 255 ? 0 : step_index + 1,
             get_speed_name(speed), speed);

    return true;
}

bool motion_mode_start_configured(void)
{
    if (!current_config.is_configured)
    {
        ESP_LOGE(TAG, "No config! Use motion_mode_set_config first");
        return false;
    }

    if (is_running)
    {
        ESP_LOGW(TAG, "Already running");
        return false;
    }

    uint8_t mode_id = current_config.mode_id;
    uint8_t step_index = current_config.step_index;
    uint16_t speed = current_config.speed;

    ESP_LOGI(TAG, "Starting configured: Mode=%d, Step=%d, Speed=%s(%d)", mode_id,
             step_index == 255 ? 0 : step_index + 1, get_speed_name(speed), speed);

    if (step_index == 255)
    {
        return motion_mode_start_full(mode_id, speed);
    }
    else
    {
        return motion_mode_start_step(mode_id, step_index, speed);
    }
}

const motion_config_t *motion_mode_get_config(void) { return &current_config; }

void motion_mode_clear_config(void)
{
    current_config.is_configured = false;
    ESP_LOGI(TAG, "Config cleared");
}

uint8_t motion_mode_get_step_count(uint8_t mode_id)
{
    const motion_mode_t *mode = motion_mode_get(mode_id);
    return mode ? mode->step_count : 0;
}

bool motion_mode_set_running_speed(uint16_t speed)
{
    motor_boost_status_t st;
    motor_boost_get_status(&st);
    if (!st.is_running)
    {
        ESP_LOGW(TAG, "Motor not running, cannot change speed");
        return false;
    }

    if (!is_valid_speed(speed))
    {
        ESP_LOGW(TAG, "Invalid speed: %d", speed);
        return false;
    }

    if (speed == current_running_speed)
    {
        ESP_LOGI(TAG, "Speed already %s(%d)", get_speed_name(speed), speed);
        return true;
    }

    motor_boost_set_target_pwm(speed);

    ESP_LOGI(TAG, "Speed change requested: %s(%d)", get_speed_name(speed), speed);
    return true;
}

void motion_mode_set_current_speed(uint16_t speed)
{
    current_running_speed = speed;
    ESP_LOGI(TAG, "Current speed set to: %s(%d)", get_speed_name(speed), speed);
}