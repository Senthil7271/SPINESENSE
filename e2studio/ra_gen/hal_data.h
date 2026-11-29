/* generated HAL header file - do not edit */
#ifndef HAL_DATA_H_
#define HAL_DATA_H_
#include <stdint.h>
#include "bsp_api.h"
#include "common_data.h"
#include "r_dtc.h"
#include "r_transfer_api.h"
#include "r_sci_i2c.h"
#include "r_i2c_master_api.h"
FSP_HEADER
/* Transfer on DTC Instance. */
extern const transfer_instance_t g_rx9_transfer;

/** Access the DTC instance using these structures when calling API functions directly (::p_api is not used). */
extern dtc_instance_ctrl_t g_rx9_transfer_ctrl;
extern const transfer_cfg_t g_rx9_transfer_cfg;
/* Transfer on DTC Instance. */
extern const transfer_instance_t g_tx9_transfer;

/** Access the DTC instance using these structures when calling API functions directly (::p_api is not used). */
extern dtc_instance_ctrl_t g_tx9_transfer_ctrl;
extern const transfer_cfg_t g_tx9_transfer_cfg;
extern const i2c_master_cfg_t g_sci9_i2c_master_cfg;
/* I2C on SCI Instance. */
extern const i2c_master_instance_t g_sci9_i2c_master;
#ifndef sci_i2c9_master_callback
void sci_i2c9_master_callback(i2c_master_callback_args_t * p_args);
#endif

extern const sci_i2c_extended_cfg_t g_sci9_i2c_master_cfg_extend;
extern sci_i2c_instance_ctrl_t g_sci9_i2c_master_ctrl;
/* Transfer on DTC Instance. */
extern const transfer_instance_t g_rx_transfer;

/** Access the DTC instance using these structures when calling API functions directly (::p_api is not used). */
extern dtc_instance_ctrl_t g_rx_transfer_ctrl;
extern const transfer_cfg_t g_rx_transfer_cfg;
/* Transfer on DTC Instance. */
extern const transfer_instance_t g_tx_transfer;

/** Access the DTC instance using these structures when calling API functions directly (::p_api is not used). */
extern dtc_instance_ctrl_t g_tx_transfer_ctrl;
extern const transfer_cfg_t g_tx_transfer_cfg;
extern const i2c_master_cfg_t g_sci_i2c_master_cfg;
/* I2C on SCI Instance. */
extern const i2c_master_instance_t g_sci_i2c_master;
#ifndef sci_i2c_master_callback
void sci_i2c_master_callback(i2c_master_callback_args_t * p_args);
#endif

extern const sci_i2c_extended_cfg_t g_sci_i2c_master_cfg_extend;
extern sci_i2c_instance_ctrl_t g_sci_i2c_master_ctrl;
void hal_entry(void);
void g_hal_init(void);
FSP_FOOTER
#endif /* HAL_DATA_H_ */
