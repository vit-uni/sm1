/**
 * @file motion_mode.c
 * @brief 运动模式控制实现 - 霍尔控制 + 超时保护 + 电流检测
 */

#include "motion_mode.h"

#include "common.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "gatt_svc.h"
#include "motor.h"
#include "motor_boost.h"
#include "sensor.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdlib.h>
#include <string.h>
#include "driver/bat_adc.h"

#undef TAG
#define TAG "MOTION"

/*==============================================================================
 * 静态变量
 *============================================================================*/
static uint16_t current_running_speed = 0;
static bool speed_change_requested = false;
static uint16_t requested_speed = 0;

static const motion_mode_t *current_mode = NULL;
static bool is_running = false;
static TaskHandle_t motion_task_handle = NULL;

static motion_config_t current_config = {.mode_id = 0, .step_index = 255, .speed = SPEED_MID, .is_configured = false};

extern uint16_t current_conn_handle;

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

/*==============================================================================
 * 模式数据 (所有距离已换算为霍尔脉冲数)
 * 换算公式: 脉冲数 = 距离(cm) / 0.5cm/圈 × 21脉冲/圈
 * ============================================================================*/

// ===== 模式1: 跑步 (9步) =====
static const mode_step_t steps_running[9] = {
    {1, 672, 672, 180, SPEED_MID}, // 16cm
    {2, 546, 546, 60, SPEED_HIGH}, // 13cm
    {3, 378, 336, 60, SPEED_MID},  // 9cm, 8cm
    {4, 84, 672, 60, SPEED_MID},   // 2cm, 16cm
    {5, 420, 588, 60, SPEED_MID},  // 10cm, 14cm
    {6, 378, 378, 60, SPEED_MID},  // 9cm, 9cm
    {7, 462, 882, 180, SPEED_MID}, // 11cm, 21cm
    {8, 1092, 42, 60, SPEED_MID},  // 26cm, 1cm
    {9, 294, 420, 60, SPEED_MID}   // 7cm, 10cm
};
const motion_mode_t mode_running = {0, "RUNNING", steps_running, 9};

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
/**
 * @brief 单次运动：从当前位置朝目标方向转，直到霍尔数到 target_pulses
 *        或者步骤总时间到，就退出。
 * @param is_forward      true 正转，false 反转
 * @param target_pulses   目标霍尔脉冲数
 * @param speed           速度档位
 * @param step_start_time 步骤开始的时间戳（ms）
 * @param duration_sec    步骤总时长（秒）
 * @return true  = 霍尔达标，正常换向
 *         false = 步骤时间到，或者被停止，退出步骤
 */
static bool move_once_with_hall(bool is_forward, uint32_t target_pulses, uint16_t speed,
                                 uint32_t step_start_time, uint16_t duration_sec)
{
    if (target_pulses == 0)
    {
        ESP_LOGW(TAG, "target_pulses = 0, skip");
        return true;
    }

    // 重置霍尔计数器
    sensor_clear_count();

    ESP_LOGI(TAG, "Move %s: target=%lu pulses, step_duration=%u s",
             is_forward ? "FWD" : "REV", target_pulses, duration_sec);

    // 启动电机
    motor_boost_smooth_switch(is_forward, 0.0f, 300);
    motor_boost_set_target_pwm(speed);
    motor_boost_start();

    while (1)
    {
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(20));

        // 检查是否被外部停止
        if (!is_running)
        {
            motor_boost_stop();
            return false;
        }

        // 检查霍尔计数
        uint32_t current_pulses = sensor_get_count();
        if (current_pulses >= target_pulses)
        {
            ESP_LOGI(TAG, "✅ Hall target reached: %lu pulses", current_pulses);
            motor_boost_stop();
            vTaskDelay(pdMS_TO_TICKS(100));
            return true;
        }

        // 检查步骤总时间
        uint32_t elapsed = (esp_timer_get_time() / 1000) - step_start_time;
        if (elapsed >= (uint32_t)duration_sec * 1000)
        {
            ESP_LOGW(TAG, "⏰ Step duration reached! %lu/%lu pulses, %lu ms",
                     current_pulses, target_pulses, elapsed);
            motor_boost_stop();
            vTaskDelay(pdMS_TO_TICKS(100));
            return false;
        }
    }
}
/*==============================================================================
 * 核心函数: 等待负载检测
 *============================================================================*/
static bool wait_for_load_detection(uint16_t speed)
{
    ESP_LOGI(TAG, "Waiting for load (current > %.2fA)...", CURRENT_THRESHOLD_A);

    // 先正向低速转动 (经 motor_boost, 开环)
    motor_boost_smooth_switch(true, 0.0f, 300);
    motor_boost_set_target_pwm(speed);
    motor_boost_start();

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
static void do_reciprocating_motion(const mode_step_t *step, uint16_t speed)
{
    if (!step || !is_running)
    {
        return;
    }

    uint32_t pulses_to_a = step->origin_to_a;
    uint32_t pulses_to_b = step->origin_to_b;

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "Step %d: A=%lu pulses, B=%lu pulses", step->step, pulses_to_a, pulses_to_b);
    ESP_LOGI(TAG, "Duration: %d sec, Speed: %s(%d)", step->duration_sec, get_speed_name(speed), speed);
    ESP_LOGI(TAG, "========================================");

    // 1. 等待负载检测
    if (!wait_for_load_detection(speed))
    {
        return;
    }

    // 2. 记录步骤开始时间
    uint32_t step_start_time = esp_timer_get_time() / 1000;
    bool go_to_a = true;

    char start_msg[32];
    snprintf(start_msg, sizeof(start_msg), "Step%d Start", step->step);
    send_motion_status(current_conn_handle, start_msg);

    // 3. 循环: A ↔ B，直到步骤总时间到，或被停止
    while (is_running)
    {
        esp_task_wdt_reset();

        // 每次循环前检查步骤总时间
        uint32_t elapsed = (esp_timer_get_time() / 1000) - step_start_time;
        if (elapsed >= (uint32_t)step->duration_sec * 1000)
        {
            ESP_LOGI(TAG, "⏰ Step duration completed (%lu ms)", elapsed);
            break;
        }

        uint32_t target = go_to_a ? pulses_to_a : pulses_to_b;

        // 单次运动：霍尔达标返回 true，步骤时间到返回 false
        if (!move_once_with_hall(go_to_a, target, speed, step_start_time, step->duration_sec))
        {
            break;
        }

        // 换向
        go_to_a = !go_to_a;
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    // 4. 步骤结束
    motor_boost_stop();
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "Step %d COMPLETED", step->step);
    ESP_LOGI(TAG, "========================================");
}
/*==============================================================================
 * 单步任务
 *============================================================================*/
static void step_task(void *arg)
{
    esp_task_wdt_add(NULL);

    uint16_t *params = (uint16_t *)arg;
    uint8_t step_index = (uint8_t)params[0];
    uint16_t speed = params[1];

    const motion_mode_t *mode = current_mode;
    if (!mode)
    {
        ESP_LOGE(TAG, "current_mode is NULL");
        vPortFree(arg);
        esp_task_wdt_delete(NULL);
        vTaskDelete(NULL);
        return;
    }

    const mode_step_t *step = &mode->steps[step_index];

    ESP_LOGI(TAG, "=== [%s] Step %d Start ===", mode->name, step->step);
    ESP_LOGI(TAG, "   A=%lu pulses, B=%lu pulses, Duration=%ds, Speed=%s(%d)", step->origin_to_a, step->origin_to_b,
             step->duration_sec, get_speed_name(speed), speed);

    do_reciprocating_motion(step, speed);

    ESP_LOGI(TAG, "=== [%s] Step %d Completed ===", mode->name, step->step);

    is_running = false;
    current_mode = NULL;
    motion_task_handle = NULL;

    vPortFree(arg);
    esp_task_wdt_delete(NULL);
    vTaskDelete(NULL);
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
        ESP_LOGE(TAG, "current_mode is NULL");
        vPortFree(arg);
        esp_task_wdt_delete(NULL);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "=== [%s] Full Mode Start ===", mode->name);
    ESP_LOGI(TAG, "Total steps: %d, Speed: %s(%d)", mode->step_count, get_speed_name(speed), speed);

    for (int i = 0; i < mode->step_count && i < 16; i++)
    {
        if (!is_running)
        {
            ESP_LOGI(TAG, "Stopped by user at step %d", i + 1);
            break;
        }

        const mode_step_t *step = &mode->steps[i];
        ESP_LOGI(TAG, "--- Step %d/%d: A=%lu pulses, B=%lu pulses, %ds ---", i + 1, mode->step_count, step->origin_to_a,
                 step->origin_to_b, step->duration_sec);

        do_reciprocating_motion(step, speed);

        if (!is_running)
        {
            ESP_LOGI(TAG, "Stopped by user at step %d", i + 1);
            break;
        }

        if (is_running && i < mode->step_count - 1)
        {
            ESP_LOGI(TAG, "Pausing before next step...");
            motor_boost_stop();
            for (int j = 0; j < 1; j++)
            {
                if (!is_running)
                    break;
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
    is_running = false;
    current_mode = NULL;
    motion_task_handle = NULL;

    vPortFree(arg);
    esp_task_wdt_delete(NULL);
    vTaskDelete(NULL);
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

    uint16_t *params = (uint16_t *)pvPortMalloc(4);
    if (!params)
    {
        ESP_LOGE(TAG, "Memory alloc failed");
        is_running = false;
        current_mode = NULL;
        return false;
    }
    params[0] = step_index;
    params[1] = speed;

    char task_name[16];
    snprintf(task_name, sizeof(task_name), "M%dS%d", mode_id, step_index + 1);

    BaseType_t rc = xTaskCreate(step_task, task_name, 8192, params, 3, &motion_task_handle);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "Task create failed");
        is_running = false;
        current_mode = NULL;
        vPortFree(params);
        return false;
    }

    return true;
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

    if (speed == 0)
    {
        speed = mode->steps[0].default_speed;
    }
    speed = get_valid_speed(speed, mode->steps[0].default_speed);

    current_mode = mode;
    is_running = true;

    uint16_t *params = (uint16_t *)pvPortMalloc(sizeof(uint16_t));
    if (!params)
    {
        ESP_LOGE(TAG, "Memory alloc failed");
        is_running = false;
        current_mode = NULL;
        return false;
    }
    *params = speed;

    char task_name[16];
    snprintf(task_name, sizeof(task_name), "M%dFull", mode_id);

    BaseType_t rc = xTaskCreate(full_mode_task, task_name, 8192, params, 3, &motion_task_handle);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "Task create failed");
        is_running = false;
        current_mode = NULL;
        vPortFree(params);
        return false;
    }

    return true;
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
    requested_speed = speed;
    speed_change_requested = true;

    ESP_LOGI(TAG, "Speed change requested: %s(%d)", get_speed_name(speed), speed);
    return true;
}

void motion_mode_set_current_speed(uint16_t speed)
{
    current_running_speed = speed;
    ESP_LOGI(TAG, "Current speed set to: %s(%d)", get_speed_name(speed), speed);
}