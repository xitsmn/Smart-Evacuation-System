#include "pd333.h"
#include "RTOS_Communicate.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "PD333";

/* 初始化状态标记 */
static bool PD333_Init_Flag = false;

/* 软件消抖计数器 */
static int s_flame_cnt = 0;   /* 连续检测到火焰的次数 */
static int s_clear_cnt = 0;   /* 连续无火焰的次数     */

/* ============================================================
 *  公开 API 实现
 * ============================================================ */

esp_err_t PD333_Init(void)
{
    if (PD333_Init_Flag)
    {
        ESP_LOGW(TAG, "PD333 已初始化, 跳过重复初始化");
        return ESP_OK;
    }

    /* 配置 GPIO32 为浮空输入 (LM393 模块板已自带外部上拉) */
    gpio_config_t ioConf = {
        .pin_bit_mask = (1ULL << PD333_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };

    esp_err_t ret = gpio_config(&ioConf);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "PD333 GPIO%d 输入配置失败: %s", PD333_GPIO, esp_err_to_name(ret));
        return ret;
    }

    PD333_Init_Flag = true;
    ESP_LOGI(TAG, "PD333 初始化完成 (GPIO%d 数字量输入, 低电平=火焰)",
             PD333_GPIO);
    return ESP_OK;
}

esp_err_t PD333_Read_Level(int *level)
{
    if (!PD333_Init_Flag)
    {
        ESP_LOGE(TAG, "PD333 未初始化, 请先调用 PD333_Init()");
        return ESP_ERR_INVALID_STATE;
    }

    if (level == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    *level = gpio_get_level(PD333_GPIO);
    return ESP_OK;
}

esp_err_t PD333_Read_Data(PD333_Data_t *data)
{
    if (data == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    int level = 1;
    esp_err_t ret = PD333_Read_Level(&level);
    if (ret != ESP_OK)
    {
        data->valid = false;
        return ret;
    }

    /* 软件消抖: 连续 PD333_DEBOUNCE_COUNT 次电平一致才确认状态变化 */
    if (level == PD333_ACTIVE_LEVEL)
    {
        /* 检测到火焰 (低电平) */
        if (s_flame_cnt < PD333_DEBOUNCE_COUNT)
        {
            s_flame_cnt++;
        }
        s_clear_cnt = 0;
    }
    else
    {
        /* 无火焰 (高电平) */
        if (s_clear_cnt < PD333_DEBOUNCE_COUNT)
        {
            s_clear_cnt++;
        }
        s_flame_cnt = 0;
    }

    bool detected = (s_flame_cnt >= PD333_DEBOUNCE_COUNT);

    data->level = level;
    data->flame_detected = detected;
    data->valid = true;

    return ESP_OK;
}

/* ============================================================
 *  PD333 任务函数
 * ============================================================ */

void PD333_Task(void *pvParameters)
{
    ESP_LOGI(TAG, "--- 初始化 PD333 ---");
    esp_err_t ret = PD333_Init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "PD333 初始化失败! err=0x%X", ret);
        vTaskDelete(NULL);
        return;
    }

    while (1)
    {
        PD333_Data_t data;
        ret = PD333_Read_Data(&data);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "PD333 读取数据失败! err=0x%X", ret);
            vTaskDelay(pdMS_TO_TICKS(PD333_TASK_PERIOD_MS));
            continue;
        }

        /* 串口日志输出 */
        ESP_LOGI(TAG, "PD333 DATA: level=%d, %s",
                 data.level,
                 data.flame_detected ? "🔥 检测到火焰!" : "无火焰");

        /* 数据上报到 RTOS_Communicate 共享模块 */
        Comm_PD333_Data_t commData;
        commData.raw = (uint16_t)data.level;
        commData.voltage = 0.0f;
        commData.flame_detected = data.flame_detected;
        commData.valid = data.valid;
        Comm_Put_PD333_Data(&commData);

        vTaskDelay(pdMS_TO_TICKS(PD333_TASK_PERIOD_MS));
    }
    vTaskDelete(NULL);
}
