/***********************************************************************************************************************
 * File Name    : sci_i2c_ep.h
 * Description  : Contains data structures and functions used in sci_i2c_ep.c for triple MPU-6050s on BGK-RA6E2
 **********************************************************************************************************************/
/***********************************************************************************************************************
* Copyright (c) 2023 - 2024 Renesas Electronics Corporation and/or its affiliates
*
* SPDX-License-Identifier: BSD-3-Clause
***********************************************************************************************************************/

#ifndef SCI_I2C_EP_H_
#define SCI_I2C_EP_H_

#include <stdbool.h>
#include <stdint.h>
#include "hal_data.h"

/* Triple-sensor + PMOD2 DA14531 BLE + SG90 Servo configuration:
 *   MPU1:    P100 (D15 SCL)  / P101 (D14 SDA)  - GPIO open-drain SW-I2C
 *   MPU2:    P105 (D2  SCL)  / P408 (D3  SDA)  - GPIO open-drain SW-I2C (freed D0/D1 for PMOD2)
 *   MPU3:    P110 (D12 SCL9) / P109 (D11 SDA9) - Hardware SCI9 I2C
 *   DA14531: P411 (PMOD2-2 TXD0) / P410 (PMOD2-3 RXD0) - Hardware SCI0 UART (57600/115200 auto)
 *   SG90:    P301 (D10 PWM)
 */
#define MPU_SENSOR_COUNT            (3U)
#define SCI9_I2C_PIN_CFG            ((uint32_t) IOPORT_CFG_DRIVE_MID | (uint32_t) IOPORT_CFG_NMOS_ENABLE | \
                                     (uint32_t) IOPORT_CFG_PERIPHERAL_PIN | (uint32_t) IOPORT_PERIPHERAL_SCI1_3_5_7_9)
#define SW_I2C_PIN_HIGH_CFG         ((uint32_t) IOPORT_CFG_PULLUP_ENABLE | (uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT)
#define SW_I2C_PIN_LOW_CFG          ((uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT | (uint32_t) IOPORT_CFG_PORT_OUTPUT_LOW)
#define SW_I2C_HALF_BIT_US          (5U)
#define BUS_SWITCH_SETTLE_US        (20U)

/* DA14531 BLE UART configuration on PMOD2 (SCI0) */
#define BLE_UART_TX_PIN             (BSP_IO_PORT_04_PIN_11) /* PMOD2 Pin 2 (TXD0 -> DA14531 RX) */
#define BLE_UART_RX_PIN             (BSP_IO_PORT_04_PIN_10) /* PMOD2 Pin 3 (RXD0 <- DA14531 TX) */
#define BLE_UART_RTS_PIN            (BSP_IO_PORT_01_PIN_02) /* PMOD2 Pin 4 (Host RTS -> DA14531 CTS) */
#define BLE_UART_CTS_PIN            (BSP_IO_PORT_01_PIN_03) /* PMOD2 Pin 1 (Host CTS <- DA14531 RTS) */
#define BLE_UART_RST_PIN            (BSP_IO_PORT_04_PIN_07) /* PMOD2 Pin 8 (Reset, keep high-Z input) */
#define BLE_UART_TX_PIN_CFG         ((uint32_t) IOPORT_CFG_DRIVE_MID | (uint32_t) IOPORT_CFG_PERIPHERAL_PIN | \
                                     (uint32_t) IOPORT_PERIPHERAL_SCI0_2_4_6_8)
#define BLE_UART_RX_PIN_CFG         ((uint32_t) IOPORT_CFG_PULLUP_ENABLE | (uint32_t) IOPORT_CFG_PERIPHERAL_PIN | \
                                     (uint32_t) IOPORT_PERIPHERAL_SCI0_2_4_6_8)
#define BLE_DEVICE_NAME             "moto123"
#define BLE_STREAM_DIVIDER          (5U)    /* Send BLE packet every 5 * 20 ms = 100 ms (10 Hz) */

/* MPU-6050 7-bit I2C addresses */
#define MPU6050_I2C_ADDR_AD0_LOW    (0x68U)
#define MPU6050_I2C_ADDR_AD0_HIGH   (0x69U)

/* MPU-6050 register addresses */
#define MPU6050_REG_SMPLRT_DIV      (0x19U)
#define MPU6050_REG_CONFIG          (0x1AU)
#define MPU6050_REG_GYRO_CONFIG     (0x1BU)
#define MPU6050_REG_ACCEL_CONFIG    (0x1CU)
#define MPU6050_REG_INT_PIN_CFG     (0x37U)
#define MPU6050_REG_INT_ENABLE      (0x38U)
#define MPU6050_REG_INT_STATUS      (0x3AU)
#define MPU6050_REG_ACCEL_XOUT_H    (0x3BU)
#define MPU6050_REG_PWR_MGMT_1      (0x6BU)
#define MPU6050_REG_WHO_AM_I        (0x75U)

/* MPU-6050 / MPU-6500 WHO_AM_I and configuration values */
#define MPU6050_WHO_AM_I_VAL        (0x68U)
#define MPU6500_WHO_AM_I_VAL        (0x70U)
#define MPU9250_WHO_AM_I_VAL        (0x71U)
#define MPU6050_PWR_DEVICE_RESET    (0x80U)
#define MPU6050_PWR_CLKSEL_PLL_X    (0x01U)  /* Wake from sleep, PLL with X-axis gyro reference */
#define MPU6050_DLPF_CFG_44HZ       (0x03U)  /* 1 kHz internal sample rate, ~44 Hz bandwidth */
#define MPU6050_SMPLRT_DIV_50HZ     (0x13U)  /* 1000 Hz / (1 + 19) = 50 Hz output rate */
#define MPU6050_GYRO_FS_250DPS      (0x00U)  /* +/- 250 deg/s */
#define MPU6050_ACCEL_FS_2G         (0x00U)  /* +/- 2 g */
#define MPU6050_INT_LATCH_EN        (0x20U)  /* Active-high push-pull, latched until INT_STATUS read */
#define MPU6050_INT_DATA_RDY        (0x01U)  /* Data Ready interrupt bit */

/* MPU-6050 / MPU-6500 conversion factors for +/- 2 g and +/- 250 dps */
#define MPU6050_ACCEL_SENSITIVITY   (16384.0F)
#define MPU6050_GYRO_SENSITIVITY    (131.0F)
#define MPU6050_TEMP_SENSITIVITY    (340.0F)
#define MPU6050_TEMP_OFFSET_C       (36.53F)
#define MPU6500_TEMP_SENSITIVITY    (333.87F)
#define MPU6500_TEMP_OFFSET_C       (21.0F)
#define SENSOR_RESET_VALUE          (0.0F)

/* Burst read layout starting at ACCEL_XOUT_H (0x3B): 3 accel + 1 temp + 3 gyro (16-bit big-endian each) */
#define SENSOR_DATA_SIZE            (14U)
#define ACCEL_X_OFFSET              (0U)
#define ACCEL_Y_OFFSET              (2U)
#define ACCEL_Z_OFFSET              (4U)
#define TEMP_OFFSET                 (6U)
#define GYRO_X_OFFSET               (8U)
#define GYRO_Y_OFFSET               (10U)
#define GYRO_Z_OFFSET               (12U)

/* Timing constants */
#define SENSOR_POWERUP_DELAY_MS     (150U)
#define SENSOR_RESET_DELAY_MS       (100U)
#define STREAM_LOOP_DELAY_MS        (20U)    /* 50 Hz spine telemetry & servo loop */
#define SERVO_PERIOD_US             (20000U) /* 50 Hz SG90 servo PWM period */
#define OFFLINE_RETRY_TICKS         (25U)    /* Retry offline sensors every 25 * 20 ms = 0.5 s */
#define SENSOR_MAX_CONSEC_ERRS      (5U)     /* Tolerate transient I2C spikes before marking offline */

/* SG90 Servo PWM output pin (Arduino D10 = P301) + onboard alert indicator LED2 (P112) */
#define HAPTIC_MOTOR_PIN            (BSP_IO_PORT_03_PIN_01)
#define HAPTIC_LED_PIN              (BSP_IO_PORT_01_PIN_12)
#define HAPTIC_OUT_PIN_CFG          ((uint32_t) IOPORT_CFG_DRIVE_HIGH | \
                                     (uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT | \
                                     (uint32_t) IOPORT_CFG_PORT_OUTPUT_LOW)
#define SERVO_IDLE_PULSE_US         (600U)   /* ~0 deg rest position */
#define SERVO_ALERT_PULSE_US        (2400U)  /* ~180 deg alert extreme */
#define SERVO_SWEEP_HALF_TICKS      (20U)    /* 20 * 20 ms = 0.4 s per ~180 deg swing */

/* Autonomous 10-second slouch detector parameters */
#define SLOUCH_SETTLE_MS            (1000U)  /* Wait 1 s after boot before baseline capture */
#define SLOUCH_CAL_SAMPLES          (25U)    /* Average 25 samples (~0.5 s) for neutral baseline */
#define SLOUCH_LPF_ALPHA            (0.25F)  /* Gravity LPF factor at 50 Hz */
#define SLOUCH_ANGLE_ON_DEG         (20.0F)  /* Enter slouch state above 20 deg tilt */
#define SLOUCH_ANGLE_OFF_DEG        (15.0F)  /* Exit slouch state below 15 deg hysteresis */
#define SLOUCH_HOLD_MS              (10000U) /* Vibrate haptic motor if slouch >= 10 seconds */
#define SLOUCH_CLEAR_MS             (1200U)  /* Require 1.2 s steady upright to reset slouch timer */

/* I2C transfer constants */
#define I2C_ONE_BYTE                (1U)
#define I2C_TWO_BYTE                (2U)
#define I2C_DATA_BYTE               (SENSOR_DATA_SIZE)
#define I2C_TIMEOUT_UNIT            (BSP_DELAY_UNITS_MILLISECONDS)
#define I2C_TIMEOUT_DIV             (1U)
#define I2C_WAIT_TIMEOUT_MS         (30U)

/* RTT output string buffer size */
#define SENSOR_STR_SIZE             (192U)

/* Converted + raw MPU-6050 measurement structure */
typedef struct st_mpu6050_data
{
    int16_t raw_ax;
    int16_t raw_ay;
    int16_t raw_az;
    int16_t raw_gx;
    int16_t raw_gy;
    int16_t raw_gz;
    float   accel_x_g;
    float   accel_y_g;
    float   accel_z_g;
    float   gyro_x_dps;
    float   gyro_y_dps;
    float   gyro_z_dps;
    float   temp_c;
} mpu6050_data_t;

/* Per-sensor descriptor for independent multi-bus operation */
typedef struct st_mpu6050_dev
{
    const char                     * p_name;
    const char                     * p_pins_label;
    const i2c_master_instance_t    * p_i2c;
    volatile i2c_master_event_t    * p_event;
    bool                             use_sw_i2c;
    bsp_io_port_pin_t                scl_pin;
    bsp_io_port_pin_t                sda_pin;
    uint8_t                          i2c_addr;
    uint8_t                          who_am_i;
    bool                             online;
    bool                             has_data;
    uint8_t                          err_count;
    mpu6050_data_t                   data;
} mpu6050_dev_t;

/* Public function declarations */
void sci_i2c_entry(void);

#endif /* SCI_I2C_EP_H_ */
