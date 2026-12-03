#include "mq_6b.h"
#include "RTOS_Communicate.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MQ6B";

/* 初始化状态标记 */
static bool MQ6B_Init_Flag = false;

/* 预热起始时间戳 (ms) */
static uint32_t MQ6B_Warmup_Start_Ms = 0;

/* 软件消抖计数器 */
static int s_gas_cnt = 0;    /* 连续检测到可燃气体的次数 */
static int s_clear_cnt = 0;  /* 连续无气体的次数         */

/* ============================================================
 *  内部静态函数
 * ============================================================ */

/**
 * @brief 判断是否处于预热阶段
 */
static bool MQ6B_Is_Warming_Up(void)
{
    uint32_t elapsed = xTaskGetTickCount() * portTICK_PERIOD_MS - MQ6B_Warmup_Start_Ms;
    return (elapsed < MQ6B_WARMUP_TIME_MS);
}

/* ============================================================
 *  公开 API 实现
 * ============================================================ */

esp_err_t MQ6B_Init(void)
{
    if (MQ6B_Init_Flag)
    {
        ESP_LOGW(TAG, "MQ-6B 已初始化, 跳过重复初始化");
        return ESP_OK;
    }

    /* 配置 GPIO35 为浮空输入 (LM393 模块板已自带外部上拉) */
    gpio_config_t ioConf = {
        .pin_bit_mask = (1ULL << MQ6B_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };

    esp_err_t ret = gpio_config(&ioConf);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "MQ-6B GPIO%d 输入配置失败: %s", MQ6B_GPIO, esp_err_to_name(ret));
        return ret;
    }

    MQ6B_Init_Flag = true;
    MQ6B_Warmup_Start_Ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

    ESP_LOGI(TAG, "MQ-6B 初始化完成 (GPIO%d 数字量输入, 低电平=可燃气体, 预热 %d ms)",
             MQ6B_GPIO, MQ6B_WARMUP_TIME_MS);
    return ESP_OK;
}

esp_err_t MQ6B_Read_Level(int *level)
{
    if (!MQ6B_Init_Flag)
    {
        ESP_LOGE(TAG, "MQ-6B 未初始化, 请先调用 MQ6B_Init()");
        return ESP_ERR_INVALID_STATE;
    }

    if (level == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    *level = gpio_get_level(MQ6B_GPIO);
    return ESP_OK;
}

esp_err_t MQ6B_Read_Data(MQ6B_Data_t *data)
{
    if (data == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    int level = 1;
    esp_err_t ret = MQ6B_Read_Level(&level);
    if (ret != ESP_OK)
    {
        data->valid = false;
        return ret;
    }

    /* 软件消抖: 连续 MQ6B_DEBOUNCE_COUNT 次电平一致才确认状态变化 */
    if (level == MQ6B_ACTIVE_LEVEL)
    {
        /* 检测到可燃气体 (低电平) */
        if (s_gas_cnt < MQ6B_DEBOUNCE_COUNT)
        {
            s_gas_cnt++;
        }
        s_clear_cnt = 0;
    }
    else
    {
        /* 无气体 (高电平) */
        if (s_clear_cnt < MQ6B_DEBOUNCE_COUNT)
        {
            s_clear_cnt++;
        }
        s_gas_cnt = 0;
    }

    bool detected = (s_gas_cnt >= MQ6B_DEBOUNCE_COUNT);

    data->level = level;
    data->gas_detected = detected;
    data->valid = !MQ6B_Is_Warming_Up();  /* 预热期间数据标记为无效 */

    return ESP_OK;
}

/* ============================================================
 *  MQ-6B 任务函数
 * ============================================================ */

void MQ6B_Task(void *pvParameters)
{
    ESP_LOGI(TAG, "--- 初始化 MQ-6B ---");
    esp_err_t ret = MQ6B_Init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "MQ-6B 初始化失败! err=0x%X", ret);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "MQ-6B 预热中 (%d ms)...", MQ6B_WARMUP_TIME_MS);

    while (1)
    {
        MQ6B_Data_t data;
        ret = MQ6B_Read_Data(&data);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "MQ-6B 读取数据失败! err=0x%X", ret);
            vTaskDelay(pdMS_TO_TICKS(MQ6B_TASK_PERIOD_MS));
            continue;
        }

        /* 串口日志输出 */
        if (data.valid)
        {
            ESP_LOGI(TAG, "MQ-6B DATA: level=%d, %s",
                     data.level,
                     data.gas_detected ? "⚠ 检测到可燃气体!" : "正常");
        }
        else
        {
            ESP_LOGI(TAG, "MQ-6B 预热中: level=%d", data.level);
        }

        /* 数据上报到 RTOS_Communicate 共享模块 */
        Comm_MQ6B_Data_t commData;
        commData.raw = (uint16_t)data.level;
        commData.voltage = 0.0f;
        commData.concentration = 0.0f;
        commData.gas_detected = data.gas_detected;
        commData.valid = data.valid;
        Comm_Put_MQ6B_Data(&commData);

        vTaskDelay(pdMS_TO_TICKS(MQ6B_TASK_PERIOD_MS));
    }
    vTaskDelete(NULL);
}
