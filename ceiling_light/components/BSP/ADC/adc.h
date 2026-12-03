#ifndef __ADC_H__
#define __ADC_H__

#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"
#include "hal/adc_types.h"

// --- ADC硬件配置宏 ---
#define ADC_UNIT                   ADC_UNIT_1           // ADC1
#define ADC_ATTEN                  ADC_ATTEN_DB_12      // 衰减12dB, 量程约0~3.1V
#define ADC_BITWIDTH               ADC_BITWIDTH_12      // 12位分辨率, 0~4095
#define ADC_REF_VOLTAGE_MV         3100                 // 参考电压 (mV), 对应ADC_ATTEN_DB_12

// --- 传感器通道定义 (ADC1) ---
// ESP32 ADC1 引脚 -> 通道映射:
//   GPIO36/SENSOR_VP -> ADC1_CH0 (VBUS 分压检测)
//
// 注: MQ-6B (GPIO35) 与 PD333 (GPIO32) 均为 LM393 数字量输出 (DO) 模块,
//     已改用 GPIO 数字读取 (见 mq_6b.h / pd333.h), 不再占用 ADC 通道。
#define ADC_CH_VBUS                ADC_CHANNEL_0        // GPIO36, VBUS 电压检测

// 为保持向后兼容, 保留旧宏定义 (VBUS 检测通道)
#define ADC_CHANNEL                ADC_CH_VBUS

// --- 分压电路参数 (VBUS 检测) ---
// VBUS ---[R1=30K]--- ADC_PIN ---[R2=7.5K]--- GND
// V_ADC = VBUS * R2/(R1+R2) = VBUS * 1/5
// VBUS  = V_ADC * 5
#define ADC_DIVIDER_R1_KOHM        30                   // 上拉电阻 (kΩ), 接VBUS
#define ADC_DIVIDER_R2_KOHM        7.5f                 // 下拉电阻 (kΩ), 接GND
#define ADC_DIVIDER_RATIO          ((ADC_DIVIDER_R1_KOHM + ADC_DIVIDER_R2_KOHM) / ADC_DIVIDER_R2_KOHM)  // 分压比 = 5

/**
 * @brief 初始化ADC模块 (ADC1, 支持多通道)
 *
 * 初始化 ADC1 单元并配置所有用到的通道 (VBUS/MQ-6B/PD333)。
 *
 * @return esp_err_t    ESP_OK表示成功
 */
esp_err_t Adc_Init(void);

/**
 * @brief 读取指定通道的ADC原始值 (12位: 0~4095)
 *
 * @param channel       ADC通道号 (ADC_CH_VBUS)
 * @param rawValue      输出参数, 原始ADC值
 * @return esp_err_t    ESP_OK表示成功
 */
esp_err_t Adc_Read_Raw_Channel(adc_channel_t channel, int *rawValue);

/**
 * @brief 读取指定通道的引脚电压值 (单位: mV)
 *
 * @param channel       ADC通道号
 * @param voltageMv     输出参数, 引脚电压 (mV)
 * @return esp_err_t    ESP_OK表示成功
 */
esp_err_t Adc_Read_Voltage_Channel(adc_channel_t channel, int *voltageMv);

/**
 * @brief 读取ADC原始值 (12位: 0~4095)
 *
 * @deprecated 向后兼容接口, 等价于 Adc_Read_Raw_Channel(ADC_CH_VBUS, ...)
 *
 * @param rawValue      输出参数, 原始ADC值
 * @return esp_err_t    ESP_OK表示成功
 */
esp_err_t Adc_Read_Raw(int *rawValue);

/**
 * @brief 读取ADC引脚电压值 (单位: mV)
 *
 * @deprecated 向后兼容接口, 等价于 Adc_Read_Voltage_Channel(ADC_CH_VBUS, ...)
 *
 * @param voltageMv     输出参数, ADC引脚电压 (mV)
 * @return esp_err_t    ESP_OK表示成功
 */
esp_err_t Adc_Read_Pin_Voltage(int *voltageMv);

/**
 * @brief 读取VBUS总线电压值 (单位: mV)
 *
 * 根据分压电路参数计算VBUS实际电压:
 *   VBUS = V_ADC_PIN × (R1+R2)/R2 = V_ADC_PIN × 5
 *
 * @param voltageMv     输出参数, VBUS电压 (mV)
 * @return esp_err_t    ESP_OK表示成功
 */
esp_err_t Adc_Read_Vbus_Voltage(int *voltageMv);

/**
 * @brief 反初始化ADC模块 (释放资源)
 *
 * @return esp_err_t    ESP_OK表示成功
 */
esp_err_t Adc_Deinit(void);

#endif
