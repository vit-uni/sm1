#include "hal_i2c.h"

#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"

#undef TAG
#define TAG "HAL_I2C"

/* ============================================================================
 * 实现说明（配合 hal_i2c.h 阅读）
 * ============================================================================
 *
 * 1) 为什么要缓存「从机设备句柄」
 *    ESP-IDF 新版 I2C 主机驱动（driver/i2c_master.h）是「总线 + 设备」两级模型：
 *    每次 i2c_master_transmit() 之前，必须先 i2c_master_bus_add_device() 拿到设备句柄。
 *    如果每个事务都 add/rm 一次，会产生内存分配与总线加锁开销，且 100ms 级轮询下
 *    容易触发资源碎片。因此这里用一张小表缓存 (addr → handle)，按地址首次出现时注册。
 *
 * 2) 容量上限
 *    板级 I2C 上预计只有 IP2366 一个从设备，4 个槽位足够；
 *    超出时返回 ESP_ERR_NO_MEM（而不是覆盖旧句柄，避免把正在用的设备踢掉）。
 *
 * 3) 自动初始化
 *    hal_i2c_get_device() 在发现总线未初始化时会先调用 hal_i2c_init()，
 *    因此上层即使忘记调 init 也不会拿到空句柄崩溃。
 *
 * 4) 线程安全
 *    当前实现未加互斥：设备表的 add 只在首次访问某地址时发生，
 *    调用方（电池服务）是单任务周期采样，实际无并发写。若将来多任务访问同一总线，
 *    需要在此加锁（或保证各任务只访问各自地址）。
 * ========================================================================== */

#define HAL_I2C_MAX_DEVICES 4   /* 同时挂在总线上的从机数量上限（本板只需 1 个） */

/* 从机地址 → 设备句柄 的缓存项 */
typedef struct {
    uint8_t addr;                      /* 7 位从机地址（不含读写位） */
    i2c_master_dev_handle_t handle;    /* ESP-IDF 设备句柄 */
} hal_i2c_dev_t;

static i2c_master_bus_handle_t s_bus;
static hal_i2c_dev_t s_devs[HAL_I2C_MAX_DEVICES];
static size_t s_dev_count;

/**
 * @brief 取（或首次注册）指定从机地址的设备句柄
 *
 * 查找顺序：缓存命中直接返回 → 总线未初始化则先 init → 有空槽则 add_device 并缓存。
 *
 * @param addr 7 位从机地址（不含读写位）
 * @param out  输出设备句柄，不能为 NULL
 *
 * @return ESP_OK 成功；ESP_ERR_INVALID_ARG out 为空；
 *         ESP_ERR_NO_MEM 槽位已满；其他为 add_device 的失败原因
 */
static esp_err_t hal_i2c_get_device(uint8_t addr, i2c_master_dev_handle_t *out)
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
        esp_err_t ret = hal_i2c_init();
        if (ret != ESP_OK) {
            return ret;
        }
    }

    if (s_dev_count >= HAL_I2C_MAX_DEVICES) {
        return ESP_ERR_NO_MEM;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = HAL_I2C_CLK_HZ,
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

/**
 * @brief 初始化 I2C 主机总线（幂等）
 *
 * 关键配置逐项说明：
 *   - i2c_port        : 使用 I2C_NUM_0；
 *   - sda/scl_io_num  : 取自 hal_i2c.h，硬件改板只改那一处；
 *   - clk_source      : APB 时钟源（默认），保证 100kHz 精度；
 *   - glitch_ignore_cnt=7 : 滤除小于 7 个 APB 周期的毛刺，长走线/杜邦线场景更稳；
 *   - trans_queue_depth=0 : 同步事务模式（本项目全是阻塞式一问一答，不需要队列）；
 *   - enable_internal_pullup=1 : 使用芯片内部上拉。若板上有 4.7k 外部上拉，
 *     可将其改为 0 以降低总线电容影响（当前保留内部上拉，兼容未接外部上拉的样机）。
 */
esp_err_t hal_i2c_init(void)
{
    if (s_bus != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = HAL_I2C_PORT,             /* 控制器编号：0 = I2C_NUM_0（S3 有 I2C0/I2C1 两组） */
        .sda_io_num = HAL_I2C_SDA_GPIO,       /* 数据线：GPIO6，宏定义在 hal_i2c.h，改板只改那一处 */
        .scl_io_num = HAL_I2C_SCL_GPIO,       /* 时钟线：GPIO5，同上 */
        .clk_source = I2C_CLK_SRC_DEFAULT,    /* 时钟源：APB（默认），100kHz 定时精度由它保证 */
        .glitch_ignore_cnt = 7,               /* 毛刺过滤：窄于 7 个 APB 周期的脉冲视为干扰丢弃 */
        .intr_priority = 0,                   /* 中断优先级：0 = 交给驱动自动选（1~3） */
        .trans_queue_depth = 0,               /* 事务队列深度：0 = 同步阻塞模式，一问一答无需队列 */
        .flags.enable_internal_pullup = 1,    /* 内部上拉：1 = 开启，兼容未焊外部 4.7k 上拉的样机 */
    };

    esp_err_t ret = i2c_new_master_bus(&bus_cfg, &s_bus);       //ESP-IDF 总线创建，将结构体bus_cfg参数写入底层
    if (ret != ESP_OK) {
        s_bus = NULL;
        ESP_LOGE(TAG, "bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_dev_count = 0;
    memset(s_devs, 0, sizeof(s_devs));
    ESP_LOGI(TAG, "I2C%d ready: SCL=GPIO%d SDA=GPIO%d %luHz",
             (int)HAL_I2C_PORT, (int)HAL_I2C_SCL_GPIO, (int)HAL_I2C_SDA_GPIO,
             (unsigned long)HAL_I2C_CLK_HZ);
    return ESP_OK;
}

/**
 * @brief 释放总线与全部从机句柄
 *
 * 顺序：先逐个 rm_device（否则 i2c_del_master_bus 会因仍有设备挂载而报错），
 *       再删总线，最后清缓存表。
 */
esp_err_t hal_i2c_deinit(void)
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

/**
 * @brief 探测从机是否存在（只发地址帧）
 *
 * 不注册设备句柄，直接用总线句柄发地址；返回 ESP_ERR_NOT_FOUND 表示无应答。
 * 注意：某些器件在 INT 为低（忙）时会 NACK，此时 probe 失败不代表器件没焊。
 */
esp_err_t hal_i2c_probe(uint8_t addr)
{
    esp_err_t ret = hal_i2c_init(); //继续检查IIC是否初始化
    if (ret != ESP_OK) {
        return ret;
    }

    // ESP-IDF的总线接口：确认从机地址addr上有没有从机应答(ACK)
    return i2c_master_probe(s_bus, addr, HAL_I2C_TIMEOUT_MS);
}

/**
 * @brief 连续写（START → addr+W → data → STOP）
 *
 * 写寄存器时 data[0] = 寄存器地址，data[1..] = 数据；本层不解析内容。
 */
esp_err_t hal_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = hal_i2c_get_device(addr, &dev);
    if (ret != ESP_OK) {
        return ret;
    }

    return i2c_master_transmit(dev, data, len, HAL_I2C_TIMEOUT_MS);
}

/**
 * @brief 连续读（START → addr+R → data → STOP），不先写寄存器地址
 *
 * 读寄存器请用 hal_i2c_write_read()，否则从机不知道要读哪个地址。
 */
esp_err_t hal_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    if (data == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = hal_i2c_get_device(addr, &dev);
    if (ret != ESP_OK) {
        return ret;
    }

    return i2c_master_receive(dev, data, len, HAL_I2C_TIMEOUT_MS);
}

/**
 * @brief 先说后读（Repeated START），寄存器读取的标准实现
 *
 * 兼容性说明：
 *   部分老驱动库需要软件拆成「transmit + 延时 + receive」两步，
 *   那样会释放总线（出现 STOP），不符合 IP2366 手册「读请求发出后到数据返回
 *   不可插入其他事务」的要求。ESP32-S3 的 I2C 外设原生支持 Repeated START，
 *   i2c_master_transmit_receive() 一次完成，中途不产生 STOP，因此这里直接用硬件能力。
 */
esp_err_t hal_i2c_write_read(uint8_t addr,
                             const uint8_t *wr_data,
                             size_t wr_len,
                             uint8_t *rd_data,
                             size_t rd_len)
{
    if (wr_data == NULL || wr_len == 0 || rd_data == NULL || rd_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = hal_i2c_get_device(addr, &dev);
    if (ret != ESP_OK) {
        return ret;
    }

    return i2c_master_transmit_receive(dev, wr_data, wr_len, rd_data, rd_len,
                                       HAL_I2C_TIMEOUT_MS);
}
