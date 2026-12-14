#include "bsp_ws2812.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "WS2812";

/* ========== RMT 配置 ========== */
#define WS2812_RMT_RESOLUTION_HZ 10000000 // 10MHz，1 tick = 0.1us
#define WS2812_RMT_MEM_BLOCK_SYMBOLS 64

/* WS2812 时序（单位：0.1us） */
#define WS2812_T0H 3
#define WS2812_T0L 9
#define WS2812_T1H 9
#define WS2812_T1L 3
#define WS2812_RESET_US 300

/* ========== 颜色定义（GRB 顺序，但这里用 RGB 表达，底层自动转） ========== */
/* 蓝绿色：偏青绿，像电量指示那种 */
#define COLOR_NORMAL_R 0
#define COLOR_NORMAL_G 255
#define COLOR_NORMAL_B 180

/* 天蓝色：偏浅蓝 */
#define COLOR_CHARGE_R 0
#define COLOR_CHARGE_G 180
#define COLOR_CHARGE_B 255

/* 红色：异常 */
#define COLOR_ERROR_R 255
#define COLOR_ERROR_G 0
#define COLOR_ERROR_B 0

/* ========== 内部变量 ========== */
static rmt_channel_handle_t s_rmt_chan = NULL;
static rmt_encoder_handle_t s_rmt_encoder = NULL;
static uint8_t s_brightness = 100;
static bool s_inited = false;

/* 颜色缓冲区：每颗灯 3 字节（G R B） */
static uint8_t s_pixel_buf[WS2812_LED_NUM * 3];

/* ========== 自定义 RMT 编码器 ========== */
typedef struct
{
    rmt_encoder_t base;
    rmt_encoder_t *bytes_encoder;
    rmt_encoder_t *copy_encoder;
    int state;
    rmt_symbol_word_t reset_code;
} ws2812_encoder_t;

static size_t ws2812_encode(rmt_encoder_t *encoder,
                            rmt_channel_handle_t channel,
                            const void *primary_data,
                            size_t data_size,
                            rmt_encode_state_t *ret_state)
{
    ws2812_encoder_t *enc = __containerof(encoder, ws2812_encoder_t, base);
    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    rmt_encode_state_t state = RMT_ENCODING_RESET;
    size_t encoded_symbols = 0;

    switch (enc->state)
    {
    case 0:
        encoded_symbols += enc->bytes_encoder->encode(
            enc->bytes_encoder, channel, primary_data, data_size, &session_state);
        if (session_state & RMT_ENCODING_COMPLETE)
        {
            enc->state = 1;
        }
        if (session_state & RMT_ENCODING_MEM_FULL)
        {
            state |= RMT_ENCODING_MEM_FULL;
            goto out;
        }
        // fallthrough
    case 1:
        encoded_symbols += enc->copy_encoder->encode(
            enc->copy_encoder, channel, &enc->reset_code,
            sizeof(enc->reset_code), &session_state);
        if (session_state & RMT_ENCODING_COMPLETE)
        {
            enc->state = RMT_ENCODING_RESET;
            state |= RMT_ENCODING_COMPLETE;
        }
        if (session_state & RMT_ENCODING_MEM_FULL)
        {
            state |= RMT_ENCODING_MEM_FULL;
            goto out;
        }
        break;
    }

out:
    *ret_state = state;
    return encoded_symbols;
}

static esp_err_t ws2812_encoder_reset(rmt_encoder_t *encoder)
{
    ws2812_encoder_t *enc = __containerof(encoder, ws2812_encoder_t, base);
    rmt_encoder_reset(enc->bytes_encoder);
    rmt_encoder_reset(enc->copy_encoder);
    enc->state = RMT_ENCODING_RESET;
    return ESP_OK;
}

static esp_err_t ws2812_encoder_del(rmt_encoder_t *encoder)
{
    ws2812_encoder_t *enc = __containerof(encoder, ws2812_encoder_t, base);
    if (enc->bytes_encoder)
        rmt_del_encoder(enc->bytes_encoder);
    if (enc->copy_encoder)
        rmt_del_encoder(enc->copy_encoder);
    free(enc);
    return ESP_OK;
}

static esp_err_t ws2812_encoder_new(rmt_encoder_handle_t *ret_encoder)
{
    ws2812_encoder_t *enc = calloc(1, sizeof(ws2812_encoder_t));
    if (!enc)
        return ESP_ERR_NO_MEM;

    enc->base.encode = ws2812_encode;
    enc->base.reset = ws2812_encoder_reset;
    enc->base.del = ws2812_encoder_del;

    rmt_bytes_encoder_config_t bytes_cfg = {
        .bit0 = {.level0 = 1, .duration0 = WS2812_T0H, .level1 = 0, .duration1 = WS2812_T0L},
        .bit1 = {.level0 = 1, .duration0 = WS2812_T1H, .level1 = 0, .duration1 = WS2812_T1L},
        .flags.msb_first = 1,
    };
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&bytes_cfg, &enc->bytes_encoder));

    rmt_copy_encoder_config_t copy_cfg = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_cfg, &enc->copy_encoder));

    enc->reset_code = (rmt_symbol_word_t){
        .level0 = 0,
        .duration0 = WS2812_RESET_US * 10,
        .level1 = 0,
        .duration1 = 0,
    };

    *ret_encoder = &enc->base;
    return ESP_OK;
}

/* ========== 初始化 ========== */
esp_err_t ws2812_init(void)
{
    if (s_inited)
        return ESP_OK;

    ESP_LOGI(TAG, "初始化 WS2812 (GPIO%d, %d 颗灯)", WS2812_GPIO, WS2812_LED_NUM);

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = WS2812_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = WS2812_RMT_RESOLUTION_HZ,
        .mem_block_symbols = WS2812_RMT_MEM_BLOCK_SYMBOLS,
        .trans_queue_depth = 4,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &s_rmt_chan));

    ESP_ERROR_CHECK(ws2812_encoder_new(&s_rmt_encoder));

    ESP_ERROR_CHECK(rmt_enable(s_rmt_chan));

    memset(s_pixel_buf, 0, sizeof(s_pixel_buf));
    ws2812_refresh();

    s_inited = true;
    ESP_LOGI(TAG, "WS2812 初始化完成");
    return ESP_OK;
}

void ws2812_deinit(void)
{
    if (!s_inited)
        return;
    ws2812_clear();
    if (s_rmt_chan)
    {
        rmt_disable(s_rmt_chan);
        rmt_del_channel(s_rmt_chan);
        s_rmt_chan = NULL;
    }
    if (s_rmt_encoder)
    {
        rmt_del_encoder(s_rmt_encoder);
        s_rmt_encoder = NULL;
    }
    s_inited = false;
}

/* ========== 底层控制 ========== */
void ws2812_set_pixel(uint32_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index >= WS2812_LED_NUM)
        return;

    if (s_brightness < 100)
    {
        r = (uint32_t)r * s_brightness / 100;
        g = (uint32_t)g * s_brightness / 100;
        b = (uint32_t)b * s_brightness / 100;
    }

    s_pixel_buf[index * 3 + 0] = g; // WS2812 顺序 GRB
    s_pixel_buf[index * 3 + 1] = r;
    s_pixel_buf[index * 3 + 2] = b;
}

void ws2812_set_all(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint32_t i = 0; i < WS2812_LED_NUM; i++)
    {
        ws2812_set_pixel(i, r, g, b);
    }
}

void ws2812_refresh(void)
{
    if (!s_inited)
        return;

    rmt_transmit_config_t tx_cfg = {.loop_count = 0};
    rmt_transmit(s_rmt_chan, s_rmt_encoder, s_pixel_buf, sizeof(s_pixel_buf), &tx_cfg);
    rmt_tx_wait_all_done(s_rmt_chan, portMAX_DELAY);
}

void ws2812_clear(void)
{
    ws2812_set_all(0, 0, 0);
    ws2812_refresh();
}

void ws2812_set_brightness(uint8_t percent)
{
    if (percent > 100)
        percent = 100;
    s_brightness = percent;
}

/* ========== 四种状态显示 ========== */

/* 普通状态：蓝绿色，亮 level 颗（1~6） */
void ws2812_show_normal(uint8_t level)
{
    if (level < 1)
        level = 1;
    if (level > WS2812_LED_NUM)
        level = WS2812_LED_NUM;

    for (uint32_t i = 0; i < WS2812_LED_NUM; i++)
    {
        if (i < level)
        {
            ws2812_set_pixel(i, COLOR_NORMAL_R, COLOR_NORMAL_G, COLOR_NORMAL_B);
        }
        else
        {
            ws2812_set_pixel(i, 0, 0, 0);
        }
    }
    ws2812_refresh();
}

/* 充电状态：天蓝色，只亮第1颗，闪烁一次 */
void ws2812_show_charging(void)
{
    /* 先清空 */
    ws2812_set_all(0, 0, 0);
    ws2812_refresh();

    /* 第1颗亮 */
    ws2812_set_pixel(0, COLOR_CHARGE_R, COLOR_CHARGE_G, COLOR_CHARGE_B);
    ws2812_refresh();
}

/* 充满状态：天蓝色，第1颗常亮 */
void ws2812_show_full(void)
{
    ws2812_set_all(0, 0, 0);
    ws2812_set_pixel(0, COLOR_CHARGE_R, COLOR_CHARGE_G, COLOR_CHARGE_B);
    ws2812_refresh();
}

/* 异常状态：红色，全亮 */
void ws2812_show_error(void)
{
    ws2812_set_all(COLOR_ERROR_R, COLOR_ERROR_G, COLOR_ERROR_B);
    ws2812_refresh();
}

/* ========== 统一入口 ========== */
void ws2812_show_state(ws2812_state_t state, uint8_t level)
{
    switch (state)
    {
    case WS2812_STATE_NORMAL:
        ws2812_show_normal(level);
        break;
    case WS2812_STATE_CHARGING:
        ws2812_show_charging();
        break;
    case WS2812_STATE_FULL:
        ws2812_show_full();
        break;
    case WS2812_STATE_ERROR:
        ws2812_show_error();
        break;
    default:
        break;
    }
}