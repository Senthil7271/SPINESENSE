/***********************************************************************************************************************
 * File Name    : sci_i2c_ep.c
 * Description  : Three independent MPU-6050 IMUs via SCI0 (pin-muxed) and SCI9 on BGK-RA6E2
 **********************************************************************************************************************/
/***********************************************************************************************************************
* Copyright (c) 2023 - 2024 Renesas Electronics Corporation and/or its affiliates
*
* SPDX-License-Identifier: BSD-3-Clause
***********************************************************************************************************************/
#include <math.h>
#include "common_utils.h"
#include "sci_i2c_ep.h"

/*******************************************************************************************************************//**
 * @addtogroup r_sci_i2c_ep
 * @{
 **********************************************************************************************************************/

/* Per-sensor slouch baseline & low-pass filtered gravity state */
typedef struct st_slouch_sensor_state
{
    bool     has_cal;
    uint8_t  cal_count;
    float    cal_sum_x;
    float    cal_sum_y;
    float    cal_sum_z;
    float    cal_gx;
    float    cal_gy;
    float    cal_gz;
    float    cal_pitch_deg;
    float    cal_roll_deg;
    bool     has_lpf;
    float    lpf_gx;
    float    lpf_gy;
    float    lpf_gz;
    float    last_pitch_deg;
    float    last_roll_deg;
    float    last_tilt_deg;
} slouch_sensor_state_t;

/* Global Variables */
static volatile i2c_master_event_t g_sci9_i2c_event = (i2c_master_event_t)RESET_VALUE;
static volatile bool g_sensor_ready_flag = false;
static slouch_sensor_state_t g_slouch_sensors[MPU_SENSOR_COUNT];
static uint32_t g_slouch_ms = 0U;
static uint32_t g_upright_ms = 0U;
static float    g_max_tilt_deg = 0.0F;
static bool     g_slouch_latched = false;
static bool     g_haptic_active = false;
static bool     g_host_override = false;
static bool     g_host_haptic_on = false;

/* DA14531 BLE UART state (PMOD2 on SCI0) */
static bool     g_ble_codeless = false;
static bool     g_ble_connected = false;
static bool     g_ble_binary_mode = false;
static char     g_ble_rx_buf[96];
static uint8_t  g_ble_rx_len = 0U;

static mpu6050_dev_t g_sensors[MPU_SENSOR_COUNT] =
{
    {
        .p_name       = "MPU1",
        .p_pins_label = "D15/D14 (P100/P101, SW-I2C)",
        .p_i2c        = NULL,
        .p_event      = NULL,
        .use_sw_i2c   = true,
        .scl_pin      = BSP_IO_PORT_01_PIN_00,
        .sda_pin      = BSP_IO_PORT_01_PIN_01,
        .i2c_addr     = MPU6050_I2C_ADDR_AD0_LOW,
        .who_am_i     = RESET_VALUE,
        .online       = false,
        .has_data     = false,
        .data         = {0, 0, 0, 0, 0, 0,
                         SENSOR_RESET_VALUE, SENSOR_RESET_VALUE, SENSOR_RESET_VALUE,
                         SENSOR_RESET_VALUE, SENSOR_RESET_VALUE, SENSOR_RESET_VALUE,
                         SENSOR_RESET_VALUE}
    },
    {
        .p_name       = "MPU2",
        .p_pins_label = "D2/D3   (P105/P408, SW-I2C)",
        .p_i2c        = NULL,
        .p_event      = NULL,
        .use_sw_i2c   = true,
        .scl_pin      = BSP_IO_PORT_01_PIN_05,
        .sda_pin      = BSP_IO_PORT_04_PIN_08,
        .i2c_addr     = MPU6050_I2C_ADDR_AD0_LOW,
        .who_am_i     = RESET_VALUE,
        .online       = false,
        .has_data     = false,
        .data         = {0, 0, 0, 0, 0, 0,
                         SENSOR_RESET_VALUE, SENSOR_RESET_VALUE, SENSOR_RESET_VALUE,
                         SENSOR_RESET_VALUE, SENSOR_RESET_VALUE, SENSOR_RESET_VALUE,
                         SENSOR_RESET_VALUE}
    },
    {
        .p_name       = "MPU3",
        .p_pins_label = "D12/D11 (P110/P109, SCI9)",
        .p_i2c        = &g_sci9_i2c_master,
        .p_event      = &g_sci9_i2c_event,
        .use_sw_i2c   = false,
        .scl_pin      = BSP_IO_PORT_01_PIN_10,
        .sda_pin      = BSP_IO_PORT_01_PIN_09,
        .i2c_addr     = MPU6050_I2C_ADDR_AD0_LOW,
        .who_am_i     = RESET_VALUE,
        .online       = false,
        .has_data     = false,
        .data         = {0, 0, 0, 0, 0, 0,
                         SENSOR_RESET_VALUE, SENSOR_RESET_VALUE, SENSOR_RESET_VALUE,
                         SENSOR_RESET_VALUE, SENSOR_RESET_VALUE, SENSOR_RESET_VALUE,
                         SENSOR_RESET_VALUE}
    }
};

/* Private function declarations */
static fsp_err_t sci_i2c_open_bus(const i2c_master_instance_t * p_i2c);
static fsp_err_t sci_i2c_recover_bus(const i2c_master_instance_t * p_i2c);
static fsp_err_t sci_i2c_wait_event(const mpu6050_dev_t * p_dev, const i2c_master_event_t event);
static fsp_err_t sensor_select_bus(uint8_t idx);
static void sw_i2c_scl(const mpu6050_dev_t * p_dev, bool high);
static void sw_i2c_sda(const mpu6050_dev_t * p_dev, bool high);
static bool sw_i2c_read_sda(const mpu6050_dev_t * p_dev);
static void sw_i2c_start(const mpu6050_dev_t * p_dev);
static void sw_i2c_stop(const mpu6050_dev_t * p_dev);
static void sw_i2c_bus_clear(const mpu6050_dev_t * p_dev);
static bool sw_i2c_write_byte(const mpu6050_dev_t * p_dev, uint8_t byte);
static uint8_t sw_i2c_read_byte(const mpu6050_dev_t * p_dev, bool send_ack);
static fsp_err_t sw_i2c_write_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t value);
static fsp_err_t sw_i2c_read_bytes(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t * p_data, uint32_t length);
static fsp_err_t sensor_init_hardware(void);
static fsp_err_t sensor_write_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t value);
static fsp_err_t sensor_read_bytes(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t * p_data, uint32_t length);
static fsp_err_t sensor_read_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t * p_value);
static fsp_err_t sensor_set_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t value);
static fsp_err_t sensor_configure_mpu(uint8_t idx, bool verbose);
static fsp_err_t sensor_poll_and_read(uint8_t idx, bool * p_updated);
static fsp_err_t sensor_convert_data(const uint8_t * p_raw, uint8_t who_am_i, mpu6050_data_t * p_data);
static void sensor_print_spine_frame(uint32_t t_ms);
static void dwt_timer_init(void);
static uint64_t dwt_elapsed_us(uint64_t * p_accum_cycles, uint32_t * p_last_cyccnt);
static void dwt_delay_us(uint32_t delay_us);
static void servo_emit_pwm_pulse(bool alert_active);
static void haptic_set_output(bool active);
static void slouch_reset_calibration(void);
static void slouch_process_step(uint32_t t_ms, uint32_t dt_ms);
static void host_apply_cmd_byte(uint8_t ch);
static void rtt_poll_host_commands(void);
static void ble_uart_set_baud(uint32_t baud);
static void ble_uart_write_str(const char * p_str);
static void ble_handle_rx_line(const char * p_line);
static void ble_uart_poll_rx(void);
static void ble_da14531_init(void);
static void ble_send_spine_telemetry(uint32_t t_ms);
static void sensor_deinit(void);
static int16_t parse_be16(const uint8_t * p_buf);
static void handle_error(fsp_err_t err, const char * err_str);

/* Callback function implementations */

/*******************************************************************************************************************//**
 *  @brief      sci0 i2c master callback function (unused when SCI0 serves as PMOD2 BLE UART)
 *  @param[in]  p_args
 *  @retval     None
 **********************************************************************************************************************/
void sci_i2c_master_callback(i2c_master_callback_args_t * p_args)
{
    FSP_PARAMETER_NOT_USED(p_args);
}

/*******************************************************************************************************************//**
 *  @brief      sci9 i2c master callback function
 *  @param[in]  p_args
 *  @retval     None
 **********************************************************************************************************************/
void sci_i2c9_master_callback(i2c_master_callback_args_t * p_args)
{
    if (NULL != p_args)
    {
        g_sci9_i2c_event = p_args->event;
    }
}

/*******************************************************************************************************************//**
 *  @brief      external IRQ callback function
 *  @param[in]  p_args
 *  @retval     None
 **********************************************************************************************************************/
void external_irq_callback(external_irq_callback_args_t * p_args)
{
    if (NULL != p_args)
    {
        if (g_external_irq_cfg.channel == p_args->channel)
        {
            g_sensor_ready_flag = true;
        }
    }
}

/* Private function implementations */

/*******************************************************************************************************************//**
 *  @brief       Convert two big-endian bytes to a signed 16-bit integer
 *  @param[in]   p_buf   Pointer to 2-byte big-endian buffer (MSB first)
 *  @retval      Signed 16-bit integer value
 **********************************************************************************************************************/
static int16_t parse_be16(const uint8_t * p_buf)
{
    uint16_t raw = (uint16_t)(((uint16_t)p_buf[0] << BIT_SHIFT_8) | (uint16_t)p_buf[1]);
    return (int16_t)raw;
}

/*******************************************************************************************************************//**
 *  @brief       Open an SCI I2C master instance
 *  @param[in]   p_i2c          I2C master instance pointer
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sci_i2c_open_bus(const i2c_master_instance_t * p_i2c)
{
    return p_i2c->p_api->open(p_i2c->p_ctrl, p_i2c->p_cfg);
}

/*******************************************************************************************************************//**
 *  @brief       Recover an SCI I2C peripheral and DTC state after a timeout or bus fault
 *  @param[in]   p_i2c          I2C master instance pointer
 *  @retval      FSP_SUCCESS    Upon successful recovery
 **********************************************************************************************************************/
static fsp_err_t sci_i2c_recover_bus(const i2c_master_instance_t * p_i2c)
{
    i2c_master_status_t status = {.open = false};

    if ((FSP_SUCCESS == p_i2c->p_api->statusGet(p_i2c->p_ctrl, &status)) && status.open)
    {
        (void)p_i2c->p_api->close(p_i2c->p_ctrl);
    }

    return sci_i2c_open_bus(p_i2c);
}

/*******************************************************************************************************************//**
 *  @brief       Wait for expected SCI I2C master callback event on the given sensor's bus
 *  @param[in]   p_dev          Sensor descriptor
 *  @param[in]   event          i2c master event to wait for
 *  @retval      FSP_SUCCESS    Upon successful operation
 *  @retval      FSP_ERR_ABORTED / FSP_ERR_TIMEOUT on NACK or bus stall
 **********************************************************************************************************************/
static fsp_err_t sci_i2c_wait_event(const mpu6050_dev_t * p_dev, const i2c_master_event_t event)
{
    uint8_t timeout = I2C_WAIT_TIMEOUT_MS;

    while (event != *(p_dev->p_event))
    {
        if (I2C_MASTER_EVENT_ABORTED == *(p_dev->p_event))
        {
            (void)sci_i2c_recover_bus(p_dev->p_i2c);
            return FSP_ERR_ABORTED;
        }

        if (RESET_VALUE == timeout)
        {
            (void)sci_i2c_recover_bus(p_dev->p_i2c);
            return FSP_ERR_TIMEOUT;
        }

        timeout--;
        R_BSP_SoftwareDelay(I2C_TIMEOUT_DIV, I2C_TIMEOUT_UNIT);
    }

    return FSP_SUCCESS;
}

/*******************************************************************************************************************//**
 *  @brief       Select the sensor's I2C bus (pin-muxing SCI0 when shared) and set its slave address
 *  @param[in]   idx            Sensor index in g_sensors[]
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sensor_select_bus(uint8_t idx)
{
    fsp_err_t             err   = FSP_SUCCESS;
    const mpu6050_dev_t * p_dev = &g_sensors[idx];

    if (p_dev->use_sw_i2c)
    {
        err = R_IOPORT_PinCfg(&g_ioport_ctrl, p_dev->scl_pin, SW_I2C_PIN_HIGH_CFG);
        if (FSP_SUCCESS != err)
        {
            return err;
        }
        return R_IOPORT_PinCfg(&g_ioport_ctrl, p_dev->sda_pin, SW_I2C_PIN_HIGH_CFG);
    }

    err = R_IOPORT_PinCfg(&g_ioport_ctrl, p_dev->scl_pin, SCI9_I2C_PIN_CFG);
    if (FSP_SUCCESS != err)
    {
        return err;
    }
    err = R_IOPORT_PinCfg(&g_ioport_ctrl, p_dev->sda_pin, SCI9_I2C_PIN_CFG);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    return p_dev->p_i2c->p_api->slaveAddressSet(p_dev->p_i2c->p_ctrl, p_dev->i2c_addr, I2C_MASTER_ADDR_MODE_7BIT);
}

/*******************************************************************************************************************//**
 *  @brief       GPIO open-drain Software I2C helpers for MPU1 (D15/D14) and MPU2 (D2/D3)
 **********************************************************************************************************************/
static void sw_i2c_scl(const mpu6050_dev_t * p_dev, bool high)
{
    if (high)
    {
        (void)R_IOPORT_PinCfg(&g_ioport_ctrl, p_dev->scl_pin, SW_I2C_PIN_HIGH_CFG);
        for (uint16_t w = 0U; w < 200U; w++)
        {
            bsp_io_level_t lvl = BSP_IO_LEVEL_HIGH;
            (void)R_IOPORT_PinRead(&g_ioport_ctrl, p_dev->scl_pin, &lvl);
            if (BSP_IO_LEVEL_HIGH == lvl)
            {
                break;
            }
            dwt_delay_us(5U);
        }
    }
    else
    {
        (void)R_IOPORT_PinCfg(&g_ioport_ctrl, p_dev->scl_pin, SW_I2C_PIN_LOW_CFG);
    }
}

static void sw_i2c_sda(const mpu6050_dev_t * p_dev, bool high)
{
    (void)R_IOPORT_PinCfg(&g_ioport_ctrl, p_dev->sda_pin, high ? SW_I2C_PIN_HIGH_CFG : SW_I2C_PIN_LOW_CFG);
}

static bool sw_i2c_read_sda(const mpu6050_dev_t * p_dev)
{
    bsp_io_level_t lvl = BSP_IO_LEVEL_HIGH;
    (void)R_IOPORT_PinRead(&g_ioport_ctrl, p_dev->sda_pin, &lvl);
    return (BSP_IO_LEVEL_HIGH == lvl);
}

static void sw_i2c_start(const mpu6050_dev_t * p_dev)
{
    sw_i2c_sda(p_dev, true);
    sw_i2c_scl(p_dev, true);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_sda(p_dev, false);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_scl(p_dev, false);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
}

static void sw_i2c_stop(const mpu6050_dev_t * p_dev)
{
    sw_i2c_sda(p_dev, false);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_scl(p_dev, true);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_sda(p_dev, true);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
}

static void sw_i2c_bus_clear(const mpu6050_dev_t * p_dev)
{
    sw_i2c_sda(p_dev, true);
    for (uint8_t k = 0U; k < 9U; k++)
    {
        sw_i2c_scl(p_dev, true);
        dwt_delay_us(SW_I2C_HALF_BIT_US);
        sw_i2c_scl(p_dev, false);
        dwt_delay_us(SW_I2C_HALF_BIT_US);
    }
    sw_i2c_stop(p_dev);
}

static bool sw_i2c_write_byte(const mpu6050_dev_t * p_dev, uint8_t byte)
{
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        sw_i2c_sda(p_dev, (0U != (byte & 0x80U)));
        dwt_delay_us(SW_I2C_HALF_BIT_US);
        sw_i2c_scl(p_dev, true);
        dwt_delay_us(SW_I2C_HALF_BIT_US);
        sw_i2c_scl(p_dev, false);
        dwt_delay_us(SW_I2C_HALF_BIT_US);
        byte = (uint8_t)(byte << 1U);
    }
    sw_i2c_sda(p_dev, true);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_scl(p_dev, true);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    bool ack = !sw_i2c_read_sda(p_dev);
    sw_i2c_scl(p_dev, false);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    return ack;
}

static uint8_t sw_i2c_read_byte(const mpu6050_dev_t * p_dev, bool send_ack)
{
    uint8_t val = 0U;

    sw_i2c_sda(p_dev, true);
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        val = (uint8_t)(val << 1U);
        dwt_delay_us(SW_I2C_HALF_BIT_US);
        sw_i2c_scl(p_dev, true);
        dwt_delay_us(SW_I2C_HALF_BIT_US);
        if (sw_i2c_read_sda(p_dev))
        {
            val |= 0x01U;
        }
        sw_i2c_scl(p_dev, false);
        dwt_delay_us(SW_I2C_HALF_BIT_US);
    }
    sw_i2c_sda(p_dev, !send_ack);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_scl(p_dev, true);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_scl(p_dev, false);
    dwt_delay_us(SW_I2C_HALF_BIT_US);
    sw_i2c_sda(p_dev, true);
    return val;
}

static fsp_err_t sw_i2c_write_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t value)
{
    uint8_t dev_w = (uint8_t)(p_dev->i2c_addr << 1U);

    sw_i2c_start(p_dev);
    if (!sw_i2c_write_byte(p_dev, dev_w) ||
        !sw_i2c_write_byte(p_dev, addr)  ||
        !sw_i2c_write_byte(p_dev, value))
    {
        sw_i2c_stop(p_dev);
        return FSP_ERR_ABORTED;
    }
    sw_i2c_stop(p_dev);
    return FSP_SUCCESS;
}

static fsp_err_t sw_i2c_read_bytes(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t * p_data, uint32_t length)
{
    uint8_t dev_w = (uint8_t)(p_dev->i2c_addr << 1U);
    uint8_t dev_r = (uint8_t)(dev_w | 0x01U);

    sw_i2c_start(p_dev);
    if (!sw_i2c_write_byte(p_dev, dev_w) || !sw_i2c_write_byte(p_dev, addr))
    {
        sw_i2c_stop(p_dev);
        return FSP_ERR_ABORTED;
    }
    sw_i2c_start(p_dev);
    if (!sw_i2c_write_byte(p_dev, dev_r))
    {
        sw_i2c_stop(p_dev);
        return FSP_ERR_ABORTED;
    }
    for (uint32_t i = 0U; i < length; i++)
    {
        p_data[i] = sw_i2c_read_byte(p_dev, (i + 1U) < length);
    }
    sw_i2c_stop(p_dev);
    return FSP_SUCCESS;
}

/*******************************************************************************************************************//**
 *  @brief       Initialize ICU External IRQ, SCI9 I2C master, and SG90 servo pin
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sensor_init_hardware(void)
{
    fsp_err_t err = FSP_SUCCESS;

    err = R_ICU_ExternalIrqOpen(&g_external_irq_ctrl, &g_external_irq_cfg);
    APP_ERR_RETURN(err, "R_ICU_ExternalIrqOpen API failed\r\n");

    err = R_ICU_ExternalIrqEnable(&g_external_irq_ctrl);
    APP_ERR_RETURN(err, "R_ICU_ExternalIrqEnable API failed\r\n");

    err = sci_i2c_open_bus(&g_sci9_i2c_master);
    APP_ERR_RETURN(err, "SCI9 I2C Open API failed\r\n");

    err = R_IOPORT_PinCfg(&g_ioport_ctrl, HAPTIC_MOTOR_PIN, HAPTIC_OUT_PIN_CFG);
    APP_ERR_RETURN(err, "SG90 servo PWM pin (D10 / P301) PinCfg failed\r\n");

    err = R_IOPORT_PinCfg(&g_ioport_ctrl, HAPTIC_LED_PIN, HAPTIC_OUT_PIN_CFG);
    APP_ERR_RETURN(err, "Haptic LED2 pin (P112) PinCfg failed\r\n");

    haptic_set_output(false);

    return err;
}

/*******************************************************************************************************************//**
 *  @brief       Write a single byte to an MPU-6050 register via its SCI I2C bus
 *  @param[in]   p_dev          Sensor descriptor
 *  @param[in]   addr           register address
 *  @param[in]   value          value to write to register
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sensor_write_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t value)
{
    if (p_dev->use_sw_i2c)
    {
        return sw_i2c_write_reg(p_dev, addr, value);
    }

    fsp_err_t err                   = FSP_SUCCESS;
    uint8_t   i2c_buf[I2C_TWO_BYTE] = {addr, value};

    *(p_dev->p_event) = (i2c_master_event_t)RESET_VALUE;

    err = p_dev->p_i2c->p_api->write(p_dev->p_i2c->p_ctrl, i2c_buf, I2C_TWO_BYTE, false);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    return sci_i2c_wait_event(p_dev, I2C_MASTER_EVENT_TX_COMPLETE);
}

/*******************************************************************************************************************//**
 *  @brief       Read one or more consecutive bytes from MPU-6050 registers via its SCI I2C bus
 *  @param[in]   p_dev          Sensor descriptor
 *  @param[in]   addr           starting register address
 *  @param[out]  p_data         buffer to store read bytes
 *  @param[in]   length         number of bytes to read
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sensor_read_bytes(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t * p_data, uint32_t length)
{
    if (p_dev->use_sw_i2c)
    {
        return sw_i2c_read_bytes(p_dev, addr, p_data, length);
    }

    fsp_err_t err      = FSP_SUCCESS;
    uint8_t   reg_addr = addr;

    *(p_dev->p_event) = (i2c_master_event_t)RESET_VALUE;

    err = p_dev->p_i2c->p_api->write(p_dev->p_i2c->p_ctrl, &reg_addr, I2C_ONE_BYTE, true);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sci_i2c_wait_event(p_dev, I2C_MASTER_EVENT_TX_COMPLETE);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    *(p_dev->p_event) = (i2c_master_event_t)RESET_VALUE;

    err = p_dev->p_i2c->p_api->read(p_dev->p_i2c->p_ctrl, p_data, length, false);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    return sci_i2c_wait_event(p_dev, I2C_MASTER_EVENT_RX_COMPLETE);
}

/*******************************************************************************************************************//**
 *  @brief       Read a single register from an MPU-6050
 *  @param[in]   p_dev          Sensor descriptor
 *  @param[in]   addr           register address
 *  @param[out]  p_value        pointer to store register value
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sensor_read_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t * p_value)
{
    return sensor_read_bytes(p_dev, addr, p_value, I2C_ONE_BYTE);
}

/*******************************************************************************************************************//**
 *  @brief       Write a register and verify the written value by reading back
 *  @param[in]   p_dev          Sensor descriptor
 *  @param[in]   addr           register address
 *  @param[in]   value          value to write and verify
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sensor_set_reg(const mpu6050_dev_t * p_dev, uint8_t addr, uint8_t value)
{
    fsp_err_t err        = FSP_SUCCESS;
    uint8_t   read_value = RESET_VALUE;

    err = sensor_write_reg(p_dev, addr, value);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_read_reg(p_dev, addr, &read_value);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    if (value != read_value)
    {
        return FSP_ERR_WRITE_FAILED;
    }

    return FSP_SUCCESS;
}

/*******************************************************************************************************************//**
 *  @brief       Probe (0x68 then 0x69) and configure one MPU-6050 sensor independently
 *  @param[in]   idx            Sensor index in g_sensors[]
 *  @param[in]   verbose        Print probe diagnostics when true (initial boot probe)
 *  @retval      FSP_SUCCESS    Upon successful configuration
 **********************************************************************************************************************/
static fsp_err_t sensor_configure_mpu(uint8_t idx, bool verbose)
{
    fsp_err_t       err       = FSP_SUCCESS;
    uint8_t         sensor_id = RESET_VALUE;
    uint8_t         dummy     = RESET_VALUE;
    mpu6050_dev_t * p_dev     = &g_sensors[idx];

    p_dev->online   = false;
    p_dev->has_data = false;
    p_dev->i2c_addr = MPU6050_I2C_ADDR_AD0_LOW;

    err = sensor_select_bus(idx);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    if (p_dev->use_sw_i2c)
    {
        sw_i2c_bus_clear(p_dev);
    }

    err = sensor_read_reg(p_dev, MPU6050_REG_WHO_AM_I, &sensor_id);
    if (FSP_SUCCESS != err)
    {
        p_dev->i2c_addr = MPU6050_I2C_ADDR_AD0_HIGH;
        err = sensor_select_bus(idx);
        if (FSP_SUCCESS == err)
        {
            if (p_dev->use_sw_i2c)
            {
                sw_i2c_bus_clear(p_dev);
            }
            err = sensor_read_reg(p_dev, MPU6050_REG_WHO_AM_I, &sensor_id);
        }
        if (FSP_SUCCESS != err)
        {
            if (verbose)
            {
                APP_PRINT("[%s @ %s] Not detected (err=0x%x) - continuing independently\r\n",
                          p_dev->p_name, p_dev->p_pins_label, err);
                APP_PRINT_WAIT;
            }
            return err;
        }
    }

    if ((MPU6050_WHO_AM_I_VAL != sensor_id) &&
        (MPU6500_WHO_AM_I_VAL != sensor_id) &&
        (MPU9250_WHO_AM_I_VAL != sensor_id))
    {
        if (verbose)
        {
            APP_PRINT("[%s @ %s] Unexpected WHO_AM_I=0x%02X (expected 0x68/0x70/0x71)\r\n",
                      p_dev->p_name, p_dev->p_pins_label, sensor_id);
            APP_PRINT_WAIT;
        }
        return FSP_ERR_INVALID_DATA;
    }

    p_dev->who_am_i = sensor_id;

    /* Reset internal registers and wait for reset completion */
    err = sensor_write_reg(p_dev, MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_DEVICE_RESET);
    if (FSP_SUCCESS != err)
    {
        return err;
    }
    R_BSP_SoftwareDelay(SENSOR_RESET_DELAY_MS, BSP_DELAY_UNITS_MILLISECONDS);

    err = sensor_set_reg(p_dev, MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_CLKSEL_PLL_X);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_set_reg(p_dev, MPU6050_REG_CONFIG, MPU6050_DLPF_CFG_44HZ);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_set_reg(p_dev, MPU6050_REG_SMPLRT_DIV, MPU6050_SMPLRT_DIV_50HZ);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_set_reg(p_dev, MPU6050_REG_GYRO_CONFIG, MPU6050_GYRO_FS_250DPS);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_set_reg(p_dev, MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_FS_2G);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_set_reg(p_dev, MPU6050_REG_INT_PIN_CFG, MPU6050_INT_LATCH_EN);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_set_reg(p_dev, MPU6050_REG_INT_ENABLE, MPU6050_INT_DATA_RDY);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_read_reg(p_dev, MPU6050_REG_INT_STATUS, &dummy);
    if (FSP_SUCCESS != err)
    {
        if (verbose)
        {
            APP_PRINT("[%s @ %s] Config step failed (err=0x%x)\r\n",
                      p_dev->p_name, p_dev->p_pins_label, err);
            APP_PRINT_WAIT;
        }
        return err;
    }
    FSP_PARAMETER_NOT_USED(dummy);

    p_dev->online    = true;
    p_dev->err_count = 0U;
    APP_PRINT("[%s @ %s] Online at 0x%02X (WHO_AM_I=0x%02X)\r\n",
              p_dev->p_name, p_dev->p_pins_label, p_dev->i2c_addr, sensor_id);
    APP_PRINT_WAIT;

    return FSP_SUCCESS;
}

/*******************************************************************************************************************//**
 *  @brief       Check one sensor's INT_STATUS and burst-read 14 bytes if new data is ready
 *  @param[in]   idx            Sensor index in g_sensors[]
 *  @param[out]  p_updated      Set to true if new sample was read
 *  @retval      FSP_SUCCESS    Upon successful poll/read (or not ready yet)
 **********************************************************************************************************************/
static fsp_err_t sensor_poll_and_read(uint8_t idx, bool * p_updated)
{
    fsp_err_t       err        = FSP_SUCCESS;
    uint8_t         int_status = RESET_VALUE;
    uint8_t         raw_data[SENSOR_DATA_SIZE] = {RESET_VALUE};
    mpu6050_dev_t * p_dev      = &g_sensors[idx];

    *p_updated = false;

    err = sensor_select_bus(idx);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    err = sensor_read_reg(p_dev, MPU6050_REG_INT_STATUS, &int_status);
    if (FSP_SUCCESS != err)
    {
        if (p_dev->use_sw_i2c)
        {
            sw_i2c_bus_clear(p_dev);
        }
        else
        {
            (void)sci_i2c_recover_bus(p_dev->p_i2c);
        }
        p_dev->err_count++;
        if (p_dev->err_count >= SENSOR_MAX_CONSEC_ERRS)
        {
            p_dev->online   = false;
            p_dev->has_data = false;
            APP_PRINT("[%s @ %s] Communication lost (err=0x%x), will retry\r\n",
                      p_dev->p_name, p_dev->p_pins_label, err);
        }
        return err;
    }

    if (MPU6050_INT_DATA_RDY != (int_status & MPU6050_INT_DATA_RDY))
    {
        p_dev->err_count = 0U;
        return FSP_SUCCESS;
    }

    err = sensor_read_bytes(p_dev, MPU6050_REG_ACCEL_XOUT_H, raw_data, I2C_DATA_BYTE);
    if (FSP_SUCCESS != err)
    {
        if (p_dev->use_sw_i2c)
        {
            sw_i2c_bus_clear(p_dev);
        }
        else
        {
            (void)sci_i2c_recover_bus(p_dev->p_i2c);
        }
        p_dev->err_count++;
        if (p_dev->err_count >= SENSOR_MAX_CONSEC_ERRS)
        {
            p_dev->online   = false;
            p_dev->has_data = false;
            APP_PRINT("[%s @ %s] Burst read failed (err=0x%x), will retry\r\n",
                      p_dev->p_name, p_dev->p_pins_label, err);
        }
        return err;
    }

    err = sensor_convert_data(raw_data, p_dev->who_am_i, &p_dev->data);
    if (FSP_SUCCESS == err)
    {
        p_dev->err_count = 0U;
        p_dev->has_data  = true;
        *p_updated       = true;
    }

    return err;
}

/*******************************************************************************************************************//**
 *  @brief       Convert 14-byte big-endian MPU-6050 raw output to physical units (g, C, dps)
 *  @param[in]   p_raw          pointer to 14-byte raw data buffer
 *  @param[out]  p_data         pointer to converted measurement structure
 *  @retval      FSP_SUCCESS    Upon successful operation
 **********************************************************************************************************************/
static fsp_err_t sensor_convert_data(const uint8_t * p_raw, uint8_t who_am_i, mpu6050_data_t * p_data)
{
    if ((NULL == p_raw) || (NULL == p_data))
    {
        APP_ERR_RETURN(FSP_ERR_INVALID_POINTER, "Null pointer detected\r\n");
    }

    p_data->raw_ax = parse_be16(&p_raw[ACCEL_X_OFFSET]);
    p_data->raw_ay = parse_be16(&p_raw[ACCEL_Y_OFFSET]);
    p_data->raw_az = parse_be16(&p_raw[ACCEL_Z_OFFSET]);
    p_data->raw_gx = parse_be16(&p_raw[GYRO_X_OFFSET]);
    p_data->raw_gy = parse_be16(&p_raw[GYRO_Y_OFFSET]);
    p_data->raw_gz = parse_be16(&p_raw[GYRO_Z_OFFSET]);

    p_data->accel_x_g  = (float)p_data->raw_ax / MPU6050_ACCEL_SENSITIVITY;
    p_data->accel_y_g  = (float)p_data->raw_ay / MPU6050_ACCEL_SENSITIVITY;
    p_data->accel_z_g  = (float)p_data->raw_az / MPU6050_ACCEL_SENSITIVITY;

    if ((MPU6500_WHO_AM_I_VAL == who_am_i) || (MPU9250_WHO_AM_I_VAL == who_am_i))
    {
        p_data->temp_c = ((float)parse_be16(&p_raw[TEMP_OFFSET]) / MPU6500_TEMP_SENSITIVITY) + MPU6500_TEMP_OFFSET_C;
    }
    else
    {
        p_data->temp_c = ((float)parse_be16(&p_raw[TEMP_OFFSET]) / MPU6050_TEMP_SENSITIVITY) + MPU6050_TEMP_OFFSET_C;
    }

    p_data->gyro_x_dps = (float)p_data->raw_gx / MPU6050_GYRO_SENSITIVITY;
    p_data->gyro_y_dps = (float)p_data->raw_gy / MPU6050_GYRO_SENSITIVITY;
    p_data->gyro_z_dps = (float)p_data->raw_gz / MPU6050_GYRO_SENSITIVITY;

    return FSP_SUCCESS;
}

/*******************************************************************************************************************//**
 *  @brief       Emit one compact 50 Hz CSV telemetry frame for the host 29-joint spine fusion pipeline
 *  @param[in]   t_ms           Elapsed stream timestamp in milliseconds
 **********************************************************************************************************************/
static void sensor_print_spine_frame(uint32_t t_ms)
{
    uint32_t mask = 0U;

    for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
    {
        if (g_sensors[idx].online && g_sensors[idx].has_data)
        {
            mask |= (1UL << idx);
        }
    }

    if (0U == mask)
    {
        return;
    }

    APP_PRINT("SPINE,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
              (unsigned long)t_ms, (unsigned long)mask,
              (int)g_sensors[0].data.raw_ax, (int)g_sensors[0].data.raw_ay, (int)g_sensors[0].data.raw_az,
              (int)g_sensors[0].data.raw_gx, (int)g_sensors[0].data.raw_gy, (int)g_sensors[0].data.raw_gz,
              (int)g_sensors[1].data.raw_ax, (int)g_sensors[1].data.raw_ay, (int)g_sensors[1].data.raw_az,
              (int)g_sensors[1].data.raw_gx, (int)g_sensors[1].data.raw_gy, (int)g_sensors[1].data.raw_gz,
              (int)g_sensors[2].data.raw_ax, (int)g_sensors[2].data.raw_ay, (int)g_sensors[2].data.raw_az,
              (int)g_sensors[2].data.raw_gx, (int)g_sensors[2].data.raw_gy, (int)g_sensors[2].data.raw_gz);
}

/*******************************************************************************************************************//**
 *  @brief       Initialize ARM Cortex-M33 DWT cycle counter for accurate millisecond timestamps
 **********************************************************************************************************************/
static void dwt_timer_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/*******************************************************************************************************************//**
 *  @brief       Compute total elapsed microseconds safely using 64-bit cycle accumulation
 **********************************************************************************************************************/
static uint64_t dwt_elapsed_us(uint64_t * p_accum_cycles, uint32_t * p_last_cyccnt)
{
    uint32_t now_cyc = DWT->CYCCNT;
    uint32_t delta   = now_cyc - (*p_last_cyccnt);

    *p_last_cyccnt  = now_cyc;
    *p_accum_cycles += (uint64_t)delta;

    uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    if (0U == cycles_per_us)
    {
        cycles_per_us = 200U;
    }

    return (*p_accum_cycles) / (uint64_t)cycles_per_us;
}

/*******************************************************************************************************************//**
 *  @brief       Accurate sub-microsecond busy-wait using DWT->CYCCNT for clean SG90 servo pulses
 **********************************************************************************************************************/
static void dwt_delay_us(uint32_t delay_us)
{
    uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    if (0U == cycles_per_us)
    {
        cycles_per_us = 200U;
    }

    uint32_t target_cycles = delay_us * cycles_per_us;
    uint32_t start_cyc     = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start_cyc) < target_cycles)
    {
        /* wait */
    }
}

/*******************************************************************************************************************//**
 *  @brief       Emit 50 Hz PWM pulse on Arduino D10 (P301): steady ~0 deg idle, repeated ~0<->180 deg sweeps on alert
 **********************************************************************************************************************/
static void servo_emit_pwm_pulse(bool alert_active)
{
    static uint16_t s_sweep_tick = 0U;
    uint32_t        pulse_us     = SERVO_IDLE_PULSE_US;

    if (alert_active)
    {
        uint16_t phase = s_sweep_tick % (uint16_t)(2U * SERVO_SWEEP_HALF_TICKS);
        pulse_us = (phase < SERVO_SWEEP_HALF_TICKS) ? SERVO_ALERT_PULSE_US : SERVO_IDLE_PULSE_US;
        s_sweep_tick++;
    }
    else
    {
        s_sweep_tick = 0U;
    }

    (void)R_IOPORT_PinWrite(&g_ioport_ctrl, HAPTIC_MOTOR_PIN, BSP_IO_LEVEL_HIGH);
    dwt_delay_us(pulse_us);
    (void)R_IOPORT_PinWrite(&g_ioport_ctrl, HAPTIC_MOTOR_PIN, BSP_IO_LEVEL_LOW);
}

/*******************************************************************************************************************//**
 *  @brief       Update SG90 alert state and mirror onto onboard LED2 (P112)
 **********************************************************************************************************************/
static void haptic_set_output(bool active)
{
    bsp_io_level_t led_level = active ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW;

    g_haptic_active = active;
    (void)R_IOPORT_PinWrite(&g_ioport_ctrl, HAPTIC_LED_PIN, led_level);
    if (!active)
    {
        (void)R_IOPORT_PinWrite(&g_ioport_ctrl, HAPTIC_MOTOR_PIN, BSP_IO_LEVEL_LOW);
    }
}

/*******************************************************************************************************************//**
 *  @brief       Clear MCU slouch baseline so sensors recapture upright neutral gravity vectors
 **********************************************************************************************************************/
static void slouch_reset_calibration(void)
{
    for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
    {
        g_slouch_sensors[idx].has_cal        = false;
        g_slouch_sensors[idx].cal_count      = 0U;
        g_slouch_sensors[idx].cal_sum_x      = 0.0F;
        g_slouch_sensors[idx].cal_sum_y      = 0.0F;
        g_slouch_sensors[idx].cal_sum_z      = 0.0F;
        g_slouch_sensors[idx].cal_pitch_deg  = 0.0F;
        g_slouch_sensors[idx].cal_roll_deg   = 0.0F;
        g_slouch_sensors[idx].has_lpf        = false;
        g_slouch_sensors[idx].last_pitch_deg = 0.0F;
        g_slouch_sensors[idx].last_roll_deg  = 0.0F;
        g_slouch_sensors[idx].last_tilt_deg  = 0.0F;
    }
    g_slouch_ms      = 0U;
    g_upright_ms     = 0U;
    g_max_tilt_deg   = 0.0F;
    g_slouch_latched = false;
    haptic_set_output(false);
}

/*******************************************************************************************************************//**
 *  @brief       Update 10-second continuous slouch detector across online MPUs and drive SG90 servo alert state
 **********************************************************************************************************************/
static void slouch_process_step(uint32_t t_ms, uint32_t dt_ms)
{
    if (g_host_override)
    {
        if (g_host_haptic_on != g_haptic_active)
        {
            haptic_set_output(g_host_haptic_on);
        }
        return;
    }

    if (t_ms < SLOUCH_SETTLE_MS)
    {
        return;
    }

    float max_tilt_deg = 0.0F;
    bool  any_ready    = false;

    for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
    {
        slouch_sensor_state_t * p_s = &g_slouch_sensors[idx];

        if (!(g_sensors[idx].online && g_sensors[idx].has_data))
        {
            p_s->last_pitch_deg = 0.0F;
            p_s->last_roll_deg  = 0.0F;
            p_s->last_tilt_deg  = 0.0F;
            continue;
        }

        float ax = g_sensors[idx].data.accel_x_g;
        float ay = g_sensors[idx].data.accel_y_g;
        float az = g_sensors[idx].data.accel_z_g;
        float norm = sqrtf((ax * ax) + (ay * ay) + (az * az));
        if ((norm < 0.5F) || (norm > 1.8F))
        {
            continue;
        }

        float ux = ax / norm;
        float uy = ay / norm;
        float uz = az / norm;

        if (!p_s->has_lpf)
        {
            p_s->lpf_gx  = ux;
            p_s->lpf_gy  = uy;
            p_s->lpf_gz  = uz;
            p_s->has_lpf = true;
        }
        else
        {
            float one_minus = 1.0F - SLOUCH_LPF_ALPHA;
            p_s->lpf_gx = (one_minus * p_s->lpf_gx) + (SLOUCH_LPF_ALPHA * ux);
            p_s->lpf_gy = (one_minus * p_s->lpf_gy) + (SLOUCH_LPF_ALPHA * uy);
            p_s->lpf_gz = (one_minus * p_s->lpf_gz) + (SLOUCH_LPF_ALPHA * uz);
            float lnorm = sqrtf((p_s->lpf_gx * p_s->lpf_gx) + (p_s->lpf_gy * p_s->lpf_gy) + (p_s->lpf_gz * p_s->lpf_gz));
            if (lnorm > 1e-4F)
            {
                p_s->lpf_gx /= lnorm;
                p_s->lpf_gy /= lnorm;
                p_s->lpf_gz /= lnorm;
            }
        }

        float cur_pitch_deg = atan2f(-p_s->lpf_gz, sqrtf((p_s->lpf_gx * p_s->lpf_gx) + (p_s->lpf_gy * p_s->lpf_gy))) * (180.0F / 3.14159265F);
        float cur_roll_deg  = atan2f(p_s->lpf_gx, sqrtf((p_s->lpf_gy * p_s->lpf_gy) + (p_s->lpf_gz * p_s->lpf_gz))) * (180.0F / 3.14159265F);

        if (!p_s->has_cal)
        {
            p_s->cal_sum_x += p_s->lpf_gx;
            p_s->cal_sum_y += p_s->lpf_gy;
            p_s->cal_sum_z += p_s->lpf_gz;
            p_s->cal_count++;
            if (p_s->cal_count >= SLOUCH_CAL_SAMPLES)
            {
                float cnorm = sqrtf((p_s->cal_sum_x * p_s->cal_sum_x) +
                                    (p_s->cal_sum_y * p_s->cal_sum_y) +
                                    (p_s->cal_sum_z * p_s->cal_sum_z));
                if (cnorm > 1e-4F)
                {
                    p_s->cal_gx        = p_s->cal_sum_x / cnorm;
                    p_s->cal_gy        = p_s->cal_sum_y / cnorm;
                    p_s->cal_gz        = p_s->cal_sum_z / cnorm;
                    p_s->cal_pitch_deg = atan2f(-p_s->cal_gz, sqrtf((p_s->cal_gx * p_s->cal_gx) + (p_s->cal_gy * p_s->cal_gy))) * (180.0F / 3.14159265F);
                    p_s->cal_roll_deg  = atan2f(p_s->cal_gx, sqrtf((p_s->cal_gy * p_s->cal_gy) + (p_s->cal_gz * p_s->cal_gz))) * (180.0F / 3.14159265F);
                    p_s->has_cal       = true;
                }
                else
                {
                    p_s->cal_count = 0U;
                    p_s->cal_sum_x = 0.0F;
                    p_s->cal_sum_y = 0.0F;
                    p_s->cal_sum_z = 0.0F;
                }
            }
            continue;
        }

        float dot = (p_s->lpf_gx * p_s->cal_gx) + (p_s->lpf_gy * p_s->cal_gy) + (p_s->lpf_gz * p_s->cal_gz);
        if (dot > 1.0F)
        {
            dot = 1.0F;
        }
        else if (dot < -1.0F)
        {
            dot = -1.0F;
        }
        float tilt_deg = acosf(dot) * (180.0F / 3.14159265F);
        p_s->last_tilt_deg  = tilt_deg;
        p_s->last_pitch_deg = cur_pitch_deg - p_s->cal_pitch_deg;
        p_s->last_roll_deg  = cur_roll_deg - p_s->cal_roll_deg;

        if (tilt_deg > max_tilt_deg)
        {
            max_tilt_deg = tilt_deg;
        }
        any_ready = true;
    }

    if (!any_ready)
    {
        return;
    }

    g_max_tilt_deg = max_tilt_deg;

    if (!g_slouch_latched)
    {
        if (max_tilt_deg >= SLOUCH_ANGLE_ON_DEG)
        {
            g_slouch_latched = true;
            g_upright_ms     = 0U;
        }
    }
    else
    {
        if (max_tilt_deg < SLOUCH_ANGLE_OFF_DEG)
        {
            g_upright_ms += dt_ms;
            if (g_upright_ms >= SLOUCH_CLEAR_MS)
            {
                g_slouch_latched = false;
                g_slouch_ms      = 0U;
                g_upright_ms     = 0U;
                if (g_haptic_active)
                {
                    haptic_set_output(false);
                }
                return;
            }
        }
        else
        {
            g_upright_ms = 0U;
        }
    }

    if (g_slouch_latched)
    {
        if (g_slouch_ms < SLOUCH_HOLD_MS)
        {
            g_slouch_ms += dt_ms;
        }
        if ((g_slouch_ms >= SLOUCH_HOLD_MS) && !g_haptic_active)
        {
            haptic_set_output(true);
        }
    }
    else
    {
        g_slouch_ms = 0U;
        if (g_haptic_active)
        {
            haptic_set_output(false);
        }
    }
}

/*******************************************************************************************************************//**
 *  @brief       Apply single-character host command received via RTT or DA14531 BLE UART
 **********************************************************************************************************************/
static void host_apply_cmd_byte(uint8_t ch)
{
    if ((uint8_t)'C' == ch)
    {
        g_host_override = false;
        slouch_reset_calibration();
    }
    else if ((uint8_t)'1' == ch)
    {
        g_host_override  = true;
        g_host_haptic_on = true;
    }
    else if ((uint8_t)'0' == ch)
    {
        g_host_override  = true;
        g_host_haptic_on = false;
    }
    else if ((uint8_t)'A' == ch)
    {
        g_host_override = false;
        g_slouch_ms     = 0U;
        haptic_set_output(false);
    }
}

/*******************************************************************************************************************//**
 *  @brief       Poll SEGGER RTT down-channel 0 for optional host commands ('C'=cal, '1'=alert, '0'=stop, 'A'=auto)
 **********************************************************************************************************************/
static void rtt_poll_host_commands(void)
{
    uint8_t  rx_buf[8];
    unsigned num_read = SEGGER_RTT_Read(0U, rx_buf, sizeof(rx_buf));

    for (unsigned i = 0U; i < num_read; i++)
    {
        host_apply_cmd_byte(rx_buf[i]);
    }
}

/*******************************************************************************************************************//**
 *  @brief       Configure R_SCI0 as 8N1 async Hardware UART on PMOD2 (P411=TXD0, P410=RXD0) at given baud rate
 **********************************************************************************************************************/
static void ble_uart_set_baud(uint32_t baud)
{
    uint32_t pclka_hz = SystemCoreClock / 2U;
    if (0U == pclka_hz)
    {
        pclka_hz = 100000000U;
    }

    uint32_t div_val = (32U * baud);
    uint32_t brr_calc = (div_val > 0U) ? ((pclka_hz + (div_val / 2U)) / div_val) : 54U;
    if (brr_calc > 0U)
    {
        brr_calc--;
    }
    if (brr_calc > 255U)
    {
        brr_calc = 255U;
    }

    R_BSP_MODULE_START(FSP_IP_SCI, 0U);
    R_SCI0->SCR   = 0U;
    R_SCI0->SIMR1 = 0U;
    R_SCI0->SIMR2 = 0U;
    R_SCI0->SIMR3 = 0U;
    R_SCI0->SPMR  = 0U;
    R_SCI0->SMR   = 0U;
    R_SCI0->SCMR  = (uint8_t)R_SCI0_SCMR_CHR1_Msk;
    R_SCI0->SEMR  = (uint8_t)(R_SCI0_SEMR_NFEN_Msk | R_SCI0_SEMR_RXDESEL_Msk);
    R_SCI0->BRR   = (uint8_t)brr_calc;
    R_SCI0->SSR   = 0U;

    dwt_delay_us(200U);
    R_SCI0->SCR = (uint8_t)(R_SCI0_SCR_TE_Msk | R_SCI0_SCR_RE_Msk);
}

/*******************************************************************************************************************//**
 *  @brief       Transmit a null-terminated string over SCI0 Hardware UART to DA14531
 **********************************************************************************************************************/
static void ble_uart_write_str(const char * p_str)
{
    while ('\0' != *p_str)
    {
        uint32_t guard = 20000U;
        while ((0U == R_SCI0->SSR_b.TDRE) && (guard > 0U))
        {
            guard--;
        }
        R_SCI0->TDR = (uint8_t)(*p_str);
        p_str++;
    }
}

/*******************************************************************************************************************//**
 *  @brief       Handle one received line from DA14531 UART (CodeLess AT events or Mobile App commands)
 **********************************************************************************************************************/
static void ble_handle_rx_line(const char * p_line)
{
    if (NULL != strstr(p_line, "AT+BINREQ"))
    {
        ble_uart_write_str("AT+BINREQACK\r");
        g_ble_binary_mode = true;
        g_ble_connected   = true;
    }
    else if (NULL != strstr(p_line, "DISCONNECTED"))
    {
        g_ble_connected   = false;
        g_ble_binary_mode = false;
    }
    else if (NULL != strstr(p_line, "CONNECTED"))
    {
        g_ble_connected = true;
    }
    else if ((0 == strcmp(p_line, "C")) || (NULL != strstr(p_line, "CMD:C")))
    {
        host_apply_cmd_byte((uint8_t)'C');
    }
    else if ((0 == strcmp(p_line, "1")) || (NULL != strstr(p_line, "CMD:1")))
    {
        host_apply_cmd_byte((uint8_t)'1');
    }
    else if ((0 == strcmp(p_line, "0")) || (NULL != strstr(p_line, "CMD:0")))
    {
        host_apply_cmd_byte((uint8_t)'0');
    }
    else if ((0 == strcmp(p_line, "A")) || (NULL != strstr(p_line, "CMD:A")))
    {
        host_apply_cmd_byte((uint8_t)'A');
    }
    else if (NULL != strstr(p_line, "OK"))
    {
        g_ble_codeless = true;
    }
}

/*******************************************************************************************************************//**
 *  @brief       Non-blocking poll of SCI0 RX register; clears framing/overrun flags and dispatches complete lines
 **********************************************************************************************************************/
static void ble_uart_poll_rx(void)
{
    uint8_t ssr = R_SCI0->SSR;
    if (0U != (ssr & (uint8_t)(R_SCI0_SSR_ORER_Msk | R_SCI0_SSR_FER_Msk | R_SCI0_SSR_PER_Msk)))
    {
        R_SCI0->SSR = (uint8_t)(ssr & (uint8_t)(~(R_SCI0_SSR_ORER_Msk | R_SCI0_SSR_FER_Msk | R_SCI0_SSR_PER_Msk)));
    }

    while (0U != R_SCI0->SSR_b.RDRF)
    {
        uint8_t ch = R_SCI0->RDR;
        if (('\r' == (char)ch) || ('\n' == (char)ch))
        {
            if (g_ble_rx_len > 0U)
            {
                g_ble_rx_buf[g_ble_rx_len] = '\0';
                ble_handle_rx_line(g_ble_rx_buf);
                g_ble_rx_len = 0U;
            }
        }
        else if ((ch >= 0x20U) && (ch < 0x7FU))
        {
            if (g_ble_rx_len < (uint8_t)(sizeof(g_ble_rx_buf) - 1U))
            {
                g_ble_rx_buf[g_ble_rx_len++] = (char)ch;
            }
            if ((1U == g_ble_rx_len) && (('C' == (char)ch) || ('1' == (char)ch) || ('0' == (char)ch) || ('A' == (char)ch)))
            {
                /* Execute immediate 1-byte commands even if client sends without newline */
                host_apply_cmd_byte(ch);
            }
        }
    }
}

/*******************************************************************************************************************//**
 *  @brief       Initialize PMOD2 pins + SCI0 Hardware UART and configure DA14531 device name as moto123
 **********************************************************************************************************************/
static void ble_da14531_init(void)
{
    (void)R_IOPORT_PinCfg(&g_ioport_ctrl, BLE_UART_RST_PIN,
                          (uint32_t)(IOPORT_CFG_PORT_DIRECTION_INPUT | IOPORT_CFG_PULLUP_ENABLE));
    (void)R_IOPORT_PinCfg(&g_ioport_ctrl, BLE_UART_CTS_PIN, (uint32_t)IOPORT_CFG_PORT_DIRECTION_INPUT);
    (void)R_IOPORT_PinCfg(&g_ioport_ctrl, BLE_UART_RTS_PIN,
                          (uint32_t)(IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW));
    (void)R_IOPORT_PinCfg(&g_ioport_ctrl, BLE_UART_TX_PIN, BLE_UART_TX_PIN_CFG);
    (void)R_IOPORT_PinCfg(&g_ioport_ctrl, BLE_UART_RX_PIN, BLE_UART_RX_PIN_CFG);

    R_BSP_SoftwareDelay(350U, BSP_DELAY_UNITS_MILLISECONDS);

    /* Probe CodeLess AT firmware at 57600 baud first */
    g_ble_codeless = false;
    ble_uart_set_baud(57600U);
    ble_uart_write_str("AT\r");
    for (uint8_t w = 0U; w < 40U; w++)
    {
        ble_uart_poll_rx();
        if (g_ble_codeless)
        {
            break;
        }
        R_BSP_SoftwareDelay(5U, BSP_DELAY_UNITS_MILLISECONDS);
    }

    if (!g_ble_codeless)
    {
        /* Fallback probe at 115200 baud (DSPS / custom BLE UART firmware) */
        ble_uart_set_baud(115200U);
        ble_uart_write_str("AT\r");
        for (uint8_t w = 0U; w < 30U; w++)
        {
            ble_uart_poll_rx();
            if (g_ble_codeless)
            {
                break;
            }
            R_BSP_SoftwareDelay(5U, BSP_DELAY_UNITS_MILLISECONDS);
        }
    }

    if (g_ble_codeless)
    {
        ble_uart_write_str("AT+ADVSTOP\r");
        R_BSP_SoftwareDelay(120U, BSP_DELAY_UNITS_MILLISECONDS);
        ble_uart_poll_rx();

        ble_uart_write_str("AT+GAPDEVNAME=" BLE_DEVICE_NAME "\r");
        R_BSP_SoftwareDelay(120U, BSP_DELAY_UNITS_MILLISECONDS);
        ble_uart_poll_rx();

        ble_uart_write_str("AT+ADVSTART\r");
        R_BSP_SoftwareDelay(120U, BSP_DELAY_UNITS_MILLISECONDS);
        ble_uart_poll_rx();

        APP_PRINT("[BLE] DA14531 CodeLess ready on PMOD2, advertising as '%s'\r\n", BLE_DEVICE_NAME);
    }
    else
    {
        APP_PRINT("[BLE] DA14531 transparent UART ready on PMOD2 @ 115200 bps (device '%s')\r\n", BLE_DEVICE_NAME);
    }
    APP_PRINT_WAIT;
}

/*******************************************************************************************************************//**
 *  @brief       Format and transmit compact 10 Hz spine telemetry packet to mobile phone via DA14531 BLE UART
 **********************************************************************************************************************/
static void ble_send_spine_telemetry(uint32_t t_ms)
{
    uint32_t mask = 0U;
    for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
    {
        if (g_sensors[idx].online && g_sensors[idx].has_data)
        {
            mask |= (1UL << idx);
        }
    }

    if (0U == mask)
    {
        return;
    }

    int32_t p[MPU_SENSOR_COUNT];
    int32_t r[MPU_SENSOR_COUNT];
    for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
    {
        float pf = g_slouch_sensors[idx].last_pitch_deg * 10.0F;
        float rf = g_slouch_sensors[idx].last_roll_deg * 10.0F;
        p[idx] = (pf >= 0.0F) ? (int32_t)(pf + 0.5F) : (int32_t)(pf - 0.5F);
        r[idx] = (rf >= 0.0F) ? (int32_t)(rf + 0.5F) : (int32_t)(rf - 0.5F);
    }

    int32_t max_t  = (int32_t)((g_max_tilt_deg * 10.0F) + 0.5F);
    uint32_t sl_t  = g_slouch_ms / 100U;
    unsigned alert = g_haptic_active ? 1U : 0U;

    char frame[128];
    (void)snprintf(frame, sizeof(frame),
                   "$SP,%lu,%lu,%ld.%ld,%ld.%ld,%ld.%ld,%ld.%ld,%ld.%ld,%ld.%ld,%ld.%ld,%lu.%lu,%u\r\n",
                   (unsigned long)t_ms, (unsigned long)mask,
                   (long)(p[0] / 10), (long)labs((long)(p[0] % 10)),
                   (long)(r[0] / 10), (long)labs((long)(r[0] % 10)),
                   (long)(p[1] / 10), (long)labs((long)(p[1] % 10)),
                   (long)(r[1] / 10), (long)labs((long)(r[1] % 10)),
                   (long)(p[2] / 10), (long)labs((long)(p[2] % 10)),
                   (long)(r[2] / 10), (long)labs((long)(r[2] % 10)),
                   (long)(max_t / 10), (long)(max_t % 10),
                   (unsigned long)(sl_t / 10U), (unsigned long)(sl_t % 10U),
                   alert);

    if (g_ble_codeless && !g_ble_binary_mode)
    {
        if (g_ble_connected)
        {
            char cmd[150];
            (void)snprintf(cmd, sizeof(cmd), "ATr+PRINT=%s", frame);
            ble_uart_write_str(cmd);
        }
    }
    else
    {
        ble_uart_write_str(frame);
    }
}

/*******************************************************************************************************************//**
 *  @brief       De-initialize hardware peripherals
 **********************************************************************************************************************/
static void sensor_deinit(void)
{
    fsp_err_t           err    = FSP_SUCCESS;
    i2c_master_status_t status = {.open = false};

    haptic_set_output(false);

    if (g_external_irq_ctrl.open)
    {
        err = R_ICU_ExternalIrqClose(&g_external_irq_ctrl);
        if (FSP_SUCCESS != err)
        {
            APP_ERR_PRINT("R_ICU_ExternalIrqClose API failed\r\n");
        }
    }

    if ((FSP_SUCCESS == g_sci9_i2c_master.p_api->statusGet(g_sci9_i2c_master.p_ctrl, &status)) && status.open)
    {
        err = g_sci9_i2c_master.p_api->close(g_sci9_i2c_master.p_ctrl);
        if (FSP_SUCCESS != err)
        {
            APP_ERR_PRINT("SCI9 I2C Close API failed\r\n");
        }
    }
}

/*******************************************************************************************************************//**
 *  @brief       Initialize peripherals and run triple independent MPU-6050 acquisition loop
 **********************************************************************************************************************/
void sci_i2c_entry(void)
{
    fsp_err_t          err          = FSP_SUCCESS;
    fsp_pack_version_t version      = {RESET_VALUE};
    uint32_t           t_ms         = RESET_VALUE;
    uint32_t           prev_t_ms    = RESET_VALUE;
    uint64_t           accum_cycles = 0ULL;
    uint32_t           last_cyccnt  = 0U;
    uint16_t           retry_ticks  = RESET_VALUE;

    R_FSP_VersionGet(&version);

    APP_PRINT(BANNER_INFO, EP_VERSION, version.version_id_b.major, version.version_id_b.minor,
              version.version_id_b.patch);
    APP_PRINT_WAIT;
    APP_PRINT(EP_INFO);
    APP_PRINT_WAIT;

    err = sensor_init_hardware();
    handle_error(err, "sensor_init_hardware failed\r\n");

    dwt_timer_init();
    slouch_reset_calibration();
    ble_da14531_init();

    R_BSP_SoftwareDelay(SENSOR_POWERUP_DELAY_MS, BSP_DELAY_UNITS_MILLISECONDS);

    /* Probe and initialize all three sensors independently */
    for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
    {
        (void)sensor_configure_mpu(idx, true);
    }

    last_cyccnt = DWT->CYCCNT;
    APP_PRINT("SPINE_STREAM_START,50Hz,16384.0,131.0,SERVO_SG90_D10_P301,BLE_MOTO123\r\n");

    uint8_t ble_div = 0U;

    while (true)
    {
        uint64_t loop_start_us = dwt_elapsed_us(&accum_cycles, &last_cyccnt);
        uint32_t loop_start_ms = (uint32_t)(loop_start_us / 1000ULL);
        uint32_t dt_ms         = (loop_start_ms >= prev_t_ms) ? (loop_start_ms - prev_t_ms) : STREAM_LOOP_DELAY_MS;
        prev_t_ms              = loop_start_ms;
        t_ms                   = loop_start_ms;

        /* Emit crisp 50 Hz SG90 servo PWM pulse (0.6 ms idle / 2.4 ms sweep) before I2C transactions */
        servo_emit_pwm_pulse(g_haptic_active);

        rtt_poll_host_commands();
        ble_uart_poll_rx();

        /* Poll all online sensors back-to-back at 50 Hz */
        for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
        {
            if (g_sensors[idx].online)
            {
                bool updated = false;
                (void)sensor_poll_and_read(idx, &updated);
                FSP_PARAMETER_NOT_USED(updated);
            }
        }

        slouch_process_step(t_ms, dt_ms);
        sensor_print_spine_frame(t_ms);

        ble_div++;
        if (ble_div >= BLE_STREAM_DIVIDER)
        {
            ble_div = 0U;
            ble_send_spine_telemetry(t_ms);
        }

        /* Periodically retry any offline sensor every 0.5 s without blocking online sensors */
        retry_ticks++;
        if (retry_ticks >= OFFLINE_RETRY_TICKS)
        {
            static uint8_t s_diag_div = 0U;
            bool           verbose_retry = false;

            retry_ticks = 0U;
            s_diag_div++;
            if (s_diag_div >= 10U)
            {
                s_diag_div    = 0U;
                verbose_retry = true;
            }
            for (uint8_t idx = 0U; idx < MPU_SENSOR_COUNT; idx++)
            {
                if (!g_sensors[idx].online)
                {
                    (void)sensor_configure_mpu(idx, verbose_retry);
                }
            }
        }

        g_sensor_ready_flag = false;

        /* Pace remaining portion of 20000 us period while polling DA14531 UART RX */
        while ((dwt_elapsed_us(&accum_cycles, &last_cyccnt) - loop_start_us) < (uint64_t)SERVO_PERIOD_US)
        {
            ble_uart_poll_rx();
            dwt_delay_us(50U);
        }
    }
}

/*******************************************************************************************************************//**
 *  @brief       Handle fatal errors by logging, de-initializing hardware, and trapping
 *  @param[in]   err        error code
 *  @param[in]   err_str    error message
 **********************************************************************************************************************/
static void handle_error(fsp_err_t err, const char * err_str)
{
    if (FSP_SUCCESS != err)
    {
        APP_PRINT("%s", err_str);
        APP_PRINT_WAIT;
        sensor_deinit();
        APP_PRINT("\r\nReturned Error Code: 0x%x\r\n", err);
        APP_PRINT_WAIT;
        APP_ERR_TRAP(err);
    }
}

/*******************************************************************************************************************//**
 * @} (end addtogroup r_sci_i2c_ep)
 **********************************************************************************************************************/
