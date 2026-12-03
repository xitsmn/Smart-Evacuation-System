#ifndef __PD333_H__
#define __PD333_H__

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

/* ============================================================
 *  PD333 硬件配置宏
 * ============================================================ */

/* PD333 模块为 LM393 比较器数字量输出 (DO), 接 GPIO32 读取电平 */
#define PD333_GPIO              GPIO_NUM_32

/*
 * LM393 模块输出特性:
 *   - 开集电极输出, 模块板已自带外部上拉电阻
 *   - 检测到火焰 -> DO 输出低电平 (0)
 *   - 无火焰       -> DO 输出高电平 (1)
 * 因此 GPIO 用浮空输入 (GPIO_PULL_NONE) 即可。
 */
#define PD333_ACTIVE_LEVEL      0       /* 有效电平: 低电平=检测到火焰 */

/* 软件消抖: 连续 N 次采样电平一致才确认状态变化。
 * 电路无迟滞且阈值裕量仅约 25mV, 环境红外易引起阈值附近抖动,
 * 故需软件消抖抑制误报。周期 500ms × 3 = 1.5s 确认。 */
#define PD333_DEBOUNCE_COUNT    3

/* 采样任务周期 */
#define PD333_TASK_PERIOD_MS    500

/* ============================================================
 *  PD333 数据结构
 * ============================================================ */
typedef struct {
    int      level;             /* GPIO 电平 (0=低, 1=高)     */
    bool     flame_detected;    /* 是否检测到火焰 (低电平有效) */
    bool     valid;             /* 数据有效性                 */
} PD333_Data_t;

/* ============================================================
 *  PD333 公开 API 函数声明
 * ============================================================ */

/**
 * @brief 初始化 PD333 红外火焰传感器 (GPIO 数字量输入)
 *
 * 将 GPIO32 配置为浮空输入 (模块板已带上拉)。
 *
 * @return esp_err_t    ESP_OK 表示成功
 */
esp_err_t PD333_Init(void);

/**
 * @brief 读取 PD333 输出电平 (数字量)
 *
 * @param level  输出参数, GPIO 电平 (0=低, 1=高)
 * @return esp_err_t    ESP_OK 表示成功
 */
esp_err_t PD333_Read_Level(int *level);

/**
 * @brief 读取 PD333 完整数据 (电平 + 火焰标志)
 *
 * @param data  输出参数, 指向数据缓冲区
 * @return esp_err_t    ESP_OK 表示成功
 */
esp_err_t PD333_Read_Data(PD333_Data_t *data);

/**
 * @brief PD333 任务函数 (读取数据 + 串口日志 + 数据上报)
 *
 * @param pvParameters  未使用
 */
void PD333_Task(void *pvParameters);

#endif
