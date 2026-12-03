#ifndef __MQ_6B_H__
#define __MQ_6B_H__

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

/* ============================================================
 *  MQ-6B 硬件配置宏
 * ============================================================ */

/* MQ-6B 模块为 LM393 比较器数字量输出 (DO), 接 GPIO35 读取电平 */
#define MQ6B_GPIO               GPIO_NUM_35

/*
 * LM393 模块输出特性:
 *   - 开集电极输出, 模块板已自带外部上拉电阻
 *   - 检测到可燃气体 -> DO 输出低电平 (0)
 *   - 无气体           -> DO 输出高电平 (1)
 * 因此 GPIO 用浮空输入 (GPIO_PULL_NONE) 即可。
 */
#define MQ6B_ACTIVE_LEVEL       0       /* 有效电平: 低电平=检测到可燃气体 */

/* 软件消抖: 连续 N 次采样电平一致才确认状态变化。
 * LM393 无迟滞, 信号在阈值附近抖动时输出反复翻转, 需消抖。
 * 周期 1s × 3 = 3s 确认。 */
#define MQ6B_DEBOUNCE_COUNT     3

/* 预热时间: 传感器上电后需预热, 期间读数不稳定 */
#define MQ6B_WARMUP_TIME_MS     60000   /* 预热时间 60s */

/* 采样任务周期 */
#define MQ6B_TASK_PERIOD_MS     1000

/* ============================================================
 *  MQ-6B 数据结构
 * ============================================================ */
typedef struct {
    int      level;             /* GPIO 电平 (0=低, 1=高)         */
    bool     gas_detected;      /* 是否检测到可燃气体 (低电平有效) */
    bool     valid;             /* 数据有效性                     */
} MQ6B_Data_t;

/* ============================================================
 *  MQ-6B 公开 API 函数声明
 * ============================================================ */

/**
 * @brief 初始化 MQ-6B 传感器 (GPIO 数字量输入)
 *
 * 将 GPIO35 配置为浮空输入 (模块板已带上拉)。
 *
 * @return esp_err_t    ESP_OK 表示成功
 */
esp_err_t MQ6B_Init(void);

/**
 * @brief 读取 MQ-6B 输出电平 (数字量)
 *
 * @param level  输出参数, GPIO 电平 (0=低, 1=高)
 * @return esp_err_t    ESP_OK 表示成功
 */
esp_err_t MQ6B_Read_Level(int *level);

/**
 * @brief 读取 MQ-6B 完整数据 (电平 + 报警标志)
 *
 * @param data  输出参数, 指向数据缓冲区
 * @return esp_err_t    ESP_OK 表示成功
 */
esp_err_t MQ6B_Read_Data(MQ6B_Data_t *data);

/**
 * @brief MQ-6B 任务函数 (读取数据 + 串口日志 + 数据上报)
 *
 * @param pvParameters  未使用
 */
void MQ6B_Task(void *pvParameters);

#endif
