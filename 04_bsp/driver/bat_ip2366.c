#include "driver/bat_ip2366.h"
#include "driver/bat_hw.h"
#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"

static const char *TAG = "IP2366";
static bool s_present = false;

/* 寄存器地址 TODO: 按数据手册核对 */
#define REG_ADC_VBAT    0x0020
#define REG_ADC_IBAT    0x0022
#define REG_ADC_TEMP    0x0028
#define REG_STATUS      0x0030
#define REG_FAULT       0x0032

/**
 * @brief 读 16 位寄存器
 */
static esp_err_t ip2366_read_reg(uint16_t reg, uint16_t *val)
{
    uint8_t addr_buf[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF) };
    uint8_t data_buf[2] = {0};

    esp_err_t ret = i2c_master_write_read_device(
        I2C_MASTER_NUM, IP2366_I2C_ADDR,
        addr_buf, 2, data_buf, 2, pdMS_TO_TICKS(100));

    if (ret == ESP_OK) {
        *val = ((uint16_t)data_buf[0] << 8) | data_buf[1];
    }
    return ret;
}

/**
 * @brief 初始化 I2C 并检测 IP2366
 */
esp_err_t ip2366_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_MASTER_NUM, I2C_MODE_MASTER,
                                       0, 0, 0));

    uint16_t dummy;
    if (ip2366_read_reg(REG_STATUS, &dummy) == ESP_OK) {
        s_present = true;
        ESP_LOGI(TAG, "检测到 IP2366 @0x%02X", IP2366_I2C_ADDR);
    } else {
        s_present = false;
        ESP_LOGW(TAG, "未检测到 IP2366，降级为电压趋势");
    }
    return ESP_OK;
}

bool ip2366_is_present(void) { return s_present; }

/**
 * @brief 读完整状态
 */
esp_err_t ip2366_read_status(ip2366_status_t *st)
{
    memset(st, 0, sizeof(*st));
    if (!s_present) return ESP_ERR_NOT_FOUND;

    uint16_t raw;

    if (ip2366_read_reg(REG_ADC_VBAT, &raw) != ESP_OK) return ESP_FAIL;
    st->vbat_mv = raw;

    if (ip2366_read_reg(REG_ADC_IBAT, &raw) != ESP_OK) return ESP_FAIL;
    st->ibat_ma = (int16_t)raw;

    if (ip2366_read_reg(REG_ADC_TEMP, &raw) != ESP_OK) return ESP_FAIL;
    st->temp_c = (int16_t)raw;

    if (ip2366_read_reg(REG_STATUS, &raw) != ESP_OK) return ESP_FAIL;
    st->chg_state = raw & 0x07;

    if (ip2366_read_reg(REG_FAULT, &raw) != ESP_OK) return ESP_FAIL;
    st->fault = raw & 0x1F;

    st->valid = true;
    return ESP_OK;
}