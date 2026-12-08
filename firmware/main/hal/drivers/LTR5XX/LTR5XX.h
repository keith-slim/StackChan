/* SPDX-License-Identifier: MIT
 * Copyright (c) 2023 M5Stack
 * Adapted from M5CoreS3 LTR5XX at d516287642eab7baaf17a87fd330fdf4ffb01359.
 */
#ifndef __LTR5XX_H__
#define __LTR5XX_H__

#include "driver/i2c_master.h"
#include <stdint.h>

/* LTR553/LTR556 register parameters; ESP-IDF port for StackChan. */
#define LTR55X_ADDR 0x23

/*===========================================================================*/
/*LTR55X Registers operating parameters*/
#define LTR5XX_ALS_STAND_BY_MODE 0
#define LTR5XX_ALS_ACTIVE_MODE   1

#define LTR5XX_ALS_GAIN_1X  0x00  // default
#define LTR5XX_ALS_GAIN_2X  0x01
#define LTR5XX_ALS_GAIN_4X  0x02
#define LTR5XX_ALS_GAIN_8X  0x03
#define LTR5XX_ALS_GAIN_48X 0x06
#define LTR5XX_ALS_GAIN_96X 0x07

// als measurement time must be set to be equal or larger than integration time
#define LTR5XX_ALS_INTEGRATION_TIME_50MS  0x01
#define LTR5XX_ALS_INTEGRATION_TIME_100MS 0x00  // default
#define LTR5XX_ALS_INTEGRATION_TIME_150MS 0x04
#define LTR5XX_ALS_INTEGRATION_TIME_200MS 0x02
#define LTR5XX_ALS_INTEGRATION_TIME_250MS 0x05
#define LTR5XX_ALS_INTEGRATION_TIME_300MS 0x06
#define LTR5XX_ALS_INTEGRATION_TIME_350MS 0x07
#define LTR5XX_ALS_INTEGRATION_TIME_400MS 0x03

#define LTR5XX_ALS_MEASUREMENT_RATE_50MS   0x00
#define LTR5XX_ALS_MEASUREMENT_RATE_100MS  0x01
#define LTR5XX_ALS_MEASUREMENT_RATE_200MS  0x02
#define LTR5XX_ALS_MEASUREMENT_RATE_500MS  0x03  // default
#define LTR5XX_ALS_MEASUREMENT_RATE_1000MS 0x04
#define LTR5XX_ALS_MEASUREMENT_RATE_2000MS 0x05

#define LTR5XX_LED_CURRENT_DUTY_PER25  0x00
#define LTR5XX_LED_CURRENT_DUTY_PER50  0x01
#define LTR5XX_LED_CURRENT_DUTY_PER75  0x02
#define LTR5XX_LED_CURRENT_DUTY_PER100 0x03  // default

#define LTR5XX_PS_MEASUREMENT_RATE_10MS   0x08
#define LTR5XX_PS_MEASUREMENT_RATE_50MS   0x00
#define LTR5XX_PS_MEASUREMENT_RATE_70MS   0x01
#define LTR5XX_PS_MEASUREMENT_RATE_100MS  0x02  // default
#define LTR5XX_PS_MEASUREMENT_RATE_200MS  0x03
#define LTR5XX_PS_MEASUREMENT_RATE_500MS  0x04
#define LTR5XX_PS_MEASUREMENT_RATE_1000MS 0x05
#define LTR5XX_PS_MEASUREMENT_RATE_2000MS 0x06

/*LTR507 Registers operating parameters*/

/*LTR55X and LTR507 common Registers operating parameters*/
#define LTR5XX_PS_STAND_BY_MODE 0
#define LTR5XX_PS_ACTIVE_MODE   1

#define LTR5XX_LED_PULSE_FREQ_30KHZ  0x00
#define LTR5XX_LED_PULSE_FREQ_40KHZ  0x01
#define LTR5XX_LED_PULSE_FREQ_50KHZ  0x02
#define LTR5XX_LED_PULSE_FREQ_60KHZ  0x03  // default
#define LTR5XX_LED_PULSE_FREQ_70KHZ  0x04
#define LTR5XX_LED_PULSE_FREQ_80KHZ  0x05
#define LTR5XX_LED_PULSE_FREQ_90KHZ  0x06
#define LTR5XX_LED_PULSE_FREQ_100KHZ 0x07

#define LTR5XX_LED_PEAK_CURRENT_5MA   0x00
#define LTR5XX_LED_PEAK_CURRENT_10MA  0x01
#define LTR5XX_LED_PEAK_CURRENT_20MA  0x02
#define LTR5XX_LED_PEAK_CURRENT_50MA  0x03  // LTR507 default
#define LTR5XX_LED_PEAK_CURRENT_100MA 0x04  // LTR55X default

#define LTR5XX_INTERRUPT_TRIGGER 1

#define LTR5XX_INTERRUPT_POLARITY_LOGIC_0 \
    0  // interrupt tigger INT PIN is low level(INT PIN must Connect pull-up
       // resistor to VDD) default
#define LTR5XX_INTERRUPT_POLARITY_LOGIC_1 \
    1  // interrupt tigger INT PIN is high level(INT PIN must Connect pull-down
       // resistor to GND)

#define LTR5XX_INTERRUPT_MODE_INACTIVE \
    0  // interrupt pin is inactive/high impedance state (default)
#define LTR5XX_INTERRUPT_MODE_PS_TRIGGER  1  // only ps can tigger interrupt
#define LTR5XX_INTERRUPT_MODE_ALS_TRIGGER 2  // only als can tigger interrupt
#define LTR5XX_INTERRUPT_MODE_PS_ALS_TRIGGER \
    3  // both ps and als can tigger interrupt

#define LTR5XX_EVERY_VALUE_OUTSIDE_TIGGER_INTERRUPT \
    0  // every ps value outside threshold range
#define LTR5XX_2_VALUES_OUTSIDE_TIGGER_INTERRUPT  1
#define LTR5XX_3_VALUES_OUTSIDE_TIGGER_INTERRUPT  2
#define LTR5XX_4_VALUES_OUTSIDE_TIGGER_INTERRUPT  3
#define LTR5XX_5_VALUES_OUTSIDE_TIGGER_INTERRUPT  4
#define LTR5XX_6_VALUES_OUTSIDE_TIGGER_INTERRUPT  5
#define LTR5XX_7_VALUES_OUTSIDE_TIGGER_INTERRUPT  6
#define LTR5XX_8_VALUES_OUTSIDE_TIGGER_INTERRUPT  7
#define LTR5XX_9_VALUES_OUTSIDE_TIGGER_INTERRUPT  8
#define LTR5XX_10_VALUES_OUTSIDE_TIGGER_INTERRUPT 9
#define LTR5XX_11_VALUES_OUTSIDE_TIGGER_INTERRUPT 10
#define LTR5XX_12_VALUES_OUTSIDE_TIGGER_INTERRUPT 11
#define LTR5XX_13_VALUES_OUTSIDE_TIGGER_INTERRUPT 12
#define LTR5XX_14_VALUES_OUTSIDE_TIGGER_INTERRUPT 13
#define LTR5XX_15_VALUES_OUTSIDE_TIGGER_INTERRUPT 14
#define LTR5XX_16_VALUES_OUTSIDE_TIGGER_INTERRUPT 15
/*===========================================================================*/

// sensor base initialization parameters
typedef struct _Ltr5xx_Init_Basic_Para {
    uint8_t ps_led_pulse_freq;
    uint8_t ps_led_duty_cycle;
    uint8_t ps_measurement_rate;
    uint8_t ps_led_peak_current;
    uint8_t ps_led_n_pulses;

    uint8_t als_gain;
    uint8_t als_integration_time;
    uint8_t als_measurement_rate;
} Ltr5xx_Init_Basic_Para;

/* Default config for sensor base initialization parameters */
#define LTR5XX_BASE_PARA_CONFIG_DEFAULT                                      \
    {                                                                        \
        LTR5XX_LED_PULSE_FREQ_60KHZ, LTR5XX_LED_CURRENT_DUTY_PER100,         \
            LTR5XX_PS_MEASUREMENT_RATE_100MS, LTR5XX_LED_PEAK_CURRENT_100MA, \
            1, /*ps_led_n_pulses:1~15  default:1*/                           \
            LTR5XX_ALS_GAIN_1X, LTR5XX_ALS_INTEGRATION_TIME_100MS,           \
            LTR5XX_ALS_MEASUREMENT_RATE_500MS                                \
    }


// sensor interrupt initialization parameters
typedef struct _Ltr5xx_Init_Interrupt_Para {
    uint8_t interrupt_polarity;
    uint8_t interrupt_mode;
    uint16_t ps_upper_threshold;
    uint16_t ps_lower_threshold;
    uint16_t als_upper_threshold;
    uint16_t als_lower_threshold;
    uint8_t ps_n_values_outside_trigger;
    uint8_t als_n_values_outside_trigger;
} Ltr5xx_Init_Interrupt_Para;

/* Default config for sensor interrupt initialization parameters */
#define LTR5XX_INTERRUPT_PARA_CONFIG_DEFAULT                                           \
    {                                                                                  \
        LTR5XX_INTERRUPT_POLARITY_LOGIC_0,  /*interrupt tigger INT PIN is low          \
                                               level(INT PIN must Connect              \
                                               pull-up resistor to VDD) default        \
                                             */                                        \
            LTR5XX_INTERRUPT_MODE_INACTIVE, /*interrupt pin is inactive/high           \
                                               impedance state (default)*/             \
            0x07FF,                         /*ps_upper_threshold default*/             \
            0x0000,                         /*ps_lower_threshold default*/             \
            0xFFFF,                         /*als_upper_threshold default*/            \
            0x0000,                         /*als_lower_threshold default*/            \
            LTR5XX_EVERY_VALUE_OUTSIDE_TIGGER_INTERRUPT, /*ps_n_values_outside_trigger \
                                                            default*/                  \
            LTR5XX_EVERY_VALUE_OUTSIDE_TIGGER_INTERRUPT /*als_n_values_outside_trigger \
                                                           default*/                   \
    }

class LTR5XX {
   public:
    explicit LTR5XX(i2c_master_bus_handle_t bus, uint8_t address = LTR55X_ADDR);
    ~LTR5XX();
    LTR5XX(const LTR5XX&) = delete;
    LTR5XX& operator=(const LTR5XX&) = delete;
    bool begin(Ltr5xx_Init_Basic_Para *init_base_para);
    bool begin(Ltr5xx_Init_Interrupt_Para *init_interrupt_para);
    bool setPsMode(uint8_t mode);
    bool setPsSaturationIndicator(bool enabled);
    bool getPsValue(uint16_t& value, bool* saturated = nullptr);
    bool setAlsMode(uint8_t mode);
    // Raw channels, not lux. CH0 includes visible + IR; CH1 primarily IR.
    bool getAlsChannels(uint16_t& ch0, uint16_t& ch1);
    bool getAlsValue(uint16_t& value); // upstream raw channel mean
    bool getStatus(uint8_t& value);
    bool getPsIRQ(uint8_t& value);
    bool getAlsIRQ(uint8_t& value);

   private:
    i2c_master_bus_handle_t _bus;
    i2c_master_dev_handle_t _device = nullptr;
    uint8_t _address;
    bool attach();
    bool ltr5xx_read(uint8_t start_reg_addr, uint8_t *pdata, uint8_t size);
    bool ltr5xx_write(uint8_t start_reg_addr, uint8_t *pdata, uint8_t size);
    bool ps_set_led_pulse_freq(uint8_t value);
    bool ps_set_led_duty_cycle(uint8_t value);
    bool ps_set_led_peak_current(uint8_t value);
    bool ps_set_n_pulses(uint8_t value);
    bool ps_set_meas_rate(uint8_t value);
    bool als_set_gain(uint8_t value);
    bool als_set_integration_time(uint8_t value);
    bool als_set_measure_rate(uint8_t value);
    bool ltr5xx_set_interrupt_polarity(uint8_t polarity);
    bool ltr5xx_set_interrupt_mode(uint8_t mode);
    bool ps_set_threshold(uint16_t ps_upper_threshold,
                          uint16_t ps_lower_threshold);
    bool als_set_threshold(uint16_t als_upper_threshold,
                           uint16_t als_lower_threshold);
    bool ltr5xx_set_n_values_outside_trigger_interrupt(
        uint8_t ps_n_values_outside_trigger,
        uint8_t als_n_values_outside_trigger);
};

#endif
