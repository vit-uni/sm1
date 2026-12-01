#include "bsp_i2c.h"

#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"

#undef TAG
#define TAG "BSP_I2C"

#define BSP_I2C_MAX_DEVICES 4

typedef struct {
    uint8_t addr;
    i2c_master_dev_handle_t handle;
} bsp_i2c_dev_t;

static i2c_master_bus_handle_t s_bus;
static bsp_i2c_dev_t s_devs[BSP_I2C_MAX_DEVICES];
static size_t s_dev_count;

static esp_err_t bsp_i2c_get_device(uint8_t addr, i2c_master_dev_handle_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    for (size_t i = 0; i < s_dev_count; i++) {
        if (s_devs[i].addr == addr) {
            *out = s_devs[i].handle;
            return ESP_OK;
        }
    }

    if (s_bus == NULL) {
        esp_err_t ret = bsp_i2c_init();
        if (ret != ESP_OK) {
            return ret;
        }
    }

    if (s_dev_count >= BSP_I2C_MAX_DEVICES) {
        return ESP_ERR_NO_MEM;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = BSP_I2C_CLK_HZ,
        .scl_wait_us = 0,
        .flags.disable_ack_check = 0,
    };

    i2c_master_dev_handle_t handle = NULL;
    esp_err_t ret = i2c_master_bus_add_device(s_bus, &dev_cfg, &handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "add device 0x%02X failed: %s", addr, esp_err_to_name(ret));
        return ret;
    }

    s_devs[s_dev_count].addr = addr;
    s_devs[s_dev_count].handle = handle;
    s_dev_count++;
    ESP_LOGD(TAG, "device 0x%02X attached", addr);
    *out = handle;
    return ESP_OK;
}

esp_err_t bsp_i2c_init(void)
{
    if (s_bus != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BSP_I2C_PORT,
        .sda_io_num = BSP_I2C_SDA_GPIO,
        .scl_io_num = BSP_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags.enable_internal_pullup = 1,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (ret != ESP_OK) {
        s_bus = NULL;
        ESP_LOGE(TAG, "bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_dev_count = 0;
    memset(s_devs, 0, sizeof(s_devs));
    ESP_LOGI(TAG, "I2C%d ready: SCL=GPIO%d SDA=GPIO%d %luHz",
             (int)BSP_I2C_PORT, (int)BSP_I2C_SCL_GPIO, (int)BSP_I2C_SDA_GPIO,
             (unsigned long)BSP_I2C_CLK_HZ);
    return ESP_OK;
}

esp_err_t bsp_i2c_deinit(void)
{
    if (s_bus == NULL) {
        return ESP_OK;
    }

    for (size_t i = 0; i < s_dev_count; i++) {
        if (s_devs[i].handle != NULL) {
            i2c_master_bus_rm_device(s_devs[i].handle);
        }
    }
    s_dev_count = 0;
    memset(s_devs, 0, sizeof(s_devs));

    esp_err_t ret = i2c_del_master_bus(s_bus);
    s_bus = NULL;
    return ret;
}

esp_err_t bsp_i2c_probe(uint8_t addr)
{
    esp_err_t ret = bsp_i2c_init();
    if (ret != ESP_OK) {
        return ret;
    }

    return i2c_master_probe(s_bus, addr, BSP_I2C_TIMEOUT_MS);
}

esp_err_t bsp_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = bsp_i2c_get_device(addr, &dev);
    if (ret != ESP_OK) {
        return ret;
    }

    return i2c_master_transmit(dev, data, len, BSP_I2C_TIMEOUT_MS);
}

esp_err_t bsp_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    if (data == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = bsp_i2c_get_device(addr, &dev);
    if (ret != ESP_OK) {
        return ret;
    }

    return i2c_master_receive(dev, data, len, BSP_I2C_TIMEOUT_MS);
}

esp_err_t bsp_i2c_write_read(uint8_t addr,
                             const uint8_t *wr_data,
                             size_t wr_len,
                             uint8_t *rd_data,
                             size_t rd_len)
{
    if (wr_data == NULL || wr_len == 0 || rd_data == NULL || rd_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = bsp_i2c_get_device(addr, &dev);
    if (ret != ESP_OK) {
        return ret;
    }

    return i2c_master_transmit_receive(dev, wr_data, wr_len, rd_data, rd_len,
                                       BSP_I2C_TIMEOUT_MS);
}
