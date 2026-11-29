/* generated HAL source file - do not edit */
#include "hal_data.h"
dtc_instance_ctrl_t g_rx9_transfer_ctrl;

#if (BSP_CFG_DCACHE_ENABLED) && (1 == 1)
const transfer_info_t g_rx9_transfer_user_config_info =
{
    .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_INCREMENTED,
    .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_DESTINATION,
    .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
    .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
    .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_FIXED,
    .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
    .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
    .p_dest                                  = (void *) NULL,
    .p_src                                   = (void const *) NULL,
    .num_blocks                              = (uint16_t) 0,
    .length                                  = (uint16_t) 0,
};
#endif

#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
    transfer_info_t g_rx9_transfer_info_fsp_nocache[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#else
    #if (1 == 1)
    transfer_info_t g_rx9_transfer_info DTC_TRANSFER_INFO_ALIGNMENT =
    {
        .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_INCREMENTED,
        .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_DESTINATION,
        .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
        .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
        .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_FIXED,
        .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
        .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
        .p_dest                                  = (void *) NULL,
        .p_src                                   = (void const *) NULL,
        .num_blocks                              = (uint16_t) 0,
        .length                                  = (uint16_t) 0,
    };
    #elif (1 > 1)
    /* User is responsible to initialize the array. */
    transfer_info_t g_rx9_transfer_info[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#endif

const dtc_extended_cfg_t g_rx9_transfer_cfg_extend =
{
    .activation_source   = VECTOR_NUMBER_SCI9_RXI,

#if BSP_CFG_DCACHE_ENABLED
    #if (1 == 1)
        .p_user_config_info =  &g_rx9_transfer_user_config_info,
    #else
        .p_user_config_info = NULL,
    #endif
#else
    /* p_user_config_info not present. */
#endif
};

const transfer_cfg_t g_rx9_transfer_cfg =
{
#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
        .p_info              = g_rx9_transfer_info_fsp_nocache,
    #else
        .p_info = NULL,
    #endif
#else
    #if (1 == 1)
        .p_info              = &g_rx9_transfer_info,
    #elif (1 > 1)
        .p_info              = g_rx9_transfer_info,
    #else
        .p_info = NULL,
    #endif
#endif
    .p_extend            = &g_rx9_transfer_cfg_extend,
};

/* Instance structure to use this module. */
const transfer_instance_t g_rx9_transfer =
{
    .p_ctrl        = &g_rx9_transfer_ctrl,
    .p_cfg         = &g_rx9_transfer_cfg,
    .p_api         = &g_transfer_on_dtc
};
dtc_instance_ctrl_t g_tx9_transfer_ctrl;

#if (BSP_CFG_DCACHE_ENABLED) && (1 == 1)
const transfer_info_t g_tx9_transfer_user_config_info =
{
    .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_FIXED,
    .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_SOURCE,
    .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
    .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
    .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_INCREMENTED,
    .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
    .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
    .p_dest                                  = (void *) NULL,
    .p_src                                   = (void const *) NULL,
    .num_blocks                              = (uint16_t) 0,
    .length                                  = (uint16_t) 0,
};
#endif

#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
    transfer_info_t g_tx9_transfer_info_fsp_nocache[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#else
    #if (1 == 1)
    transfer_info_t g_tx9_transfer_info DTC_TRANSFER_INFO_ALIGNMENT =
    {
        .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_FIXED,
        .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_SOURCE,
        .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
        .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
        .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_INCREMENTED,
        .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
        .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
        .p_dest                                  = (void *) NULL,
        .p_src                                   = (void const *) NULL,
        .num_blocks                              = (uint16_t) 0,
        .length                                  = (uint16_t) 0,
    };
    #elif (1 > 1)
    /* User is responsible to initialize the array. */
    transfer_info_t g_tx9_transfer_info[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#endif

const dtc_extended_cfg_t g_tx9_transfer_cfg_extend =
{
    .activation_source   = VECTOR_NUMBER_SCI9_TXI,

#if BSP_CFG_DCACHE_ENABLED
    #if (1 == 1)
        .p_user_config_info =  &g_tx9_transfer_user_config_info,
    #else
        .p_user_config_info = NULL,
    #endif
#else
    /* p_user_config_info not present. */
#endif
};

const transfer_cfg_t g_tx9_transfer_cfg =
{
#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
        .p_info              = g_tx9_transfer_info_fsp_nocache,
    #else
        .p_info = NULL,
    #endif
#else
    #if (1 == 1)
        .p_info              = &g_tx9_transfer_info,
    #elif (1 > 1)
        .p_info              = g_tx9_transfer_info,
    #else
        .p_info = NULL,
    #endif
#endif
    .p_extend            = &g_tx9_transfer_cfg_extend,
};

/* Instance structure to use this module. */
const transfer_instance_t g_tx9_transfer =
{
    .p_ctrl        = &g_tx9_transfer_ctrl,
    .p_cfg         = &g_tx9_transfer_cfg,
    .p_api         = &g_transfer_on_dtc
};
#include "r_sci_i2c_cfg.h"
sci_i2c_instance_ctrl_t g_sci9_i2c_master_ctrl;
const sci_i2c_extended_cfg_t g_sci9_i2c_master_cfg_extend =
{
    /* Actual calculated bitrate: 99981. Actual SDA delay: 300 ns. */ .clock_settings.clk_divisor_value = 0, .clock_settings.brr_value = 20, .clock_settings.mddr_value = 172, .clock_settings.bitrate_modulation = true, .clock_settings.cycles_value = 30,
    .clock_settings.snfr_value         = (1),
};

const i2c_master_cfg_t g_sci9_i2c_master_cfg =
{
    .channel             = 9,
    .rate                = I2C_MASTER_RATE_STANDARD,
    .slave               = 0x68,
    .addr_mode           = I2C_MASTER_ADDR_MODE_7BIT,
#define RA_NOT_DEFINED (1)
#if (RA_NOT_DEFINED == g_tx9_transfer)
    .p_transfer_tx       = NULL,
#else
    .p_transfer_tx       = &g_tx9_transfer,
#endif
#if (RA_NOT_DEFINED == g_rx9_transfer)
    .p_transfer_rx       = NULL,
#else
    .p_transfer_rx       = &g_rx9_transfer,
#endif
#undef RA_NOT_DEFINED
    .p_callback          = sci_i2c9_master_callback,
    .p_context           = NULL,
#if defined(VECTOR_NUMBER_SCI9_RXI) && SCI_I2C_CFG_DTC_ENABLE
    .rxi_irq             = VECTOR_NUMBER_SCI9_RXI,
#else
    .rxi_irq             = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_SCI9_TXI)
    .txi_irq             = VECTOR_NUMBER_SCI9_TXI,
#else
    .txi_irq             = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_SCI9_TEI)
    .tei_irq             = VECTOR_NUMBER_SCI9_TEI,
#else
    .tei_irq             = FSP_INVALID_VECTOR,
#endif
    .ipl                 = (12),    /* (12) is unused */
    .p_extend            = &g_sci9_i2c_master_cfg_extend,
};
/* Instance structure to use this module. */
const i2c_master_instance_t g_sci9_i2c_master =
{
    .p_ctrl        = &g_sci9_i2c_master_ctrl,
    .p_cfg         = &g_sci9_i2c_master_cfg,
    .p_api         = &g_i2c_master_on_sci
};
dtc_instance_ctrl_t g_rx_transfer_ctrl;

#if (BSP_CFG_DCACHE_ENABLED) && (1 == 1)
const transfer_info_t g_rx_transfer_user_config_info =
{
    .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_INCREMENTED,
    .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_DESTINATION,
    .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
    .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
    .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_FIXED,
    .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
    .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
    .p_dest                                  = (void *) NULL,
    .p_src                                   = (void const *) NULL,
    .num_blocks                              = (uint16_t) 0,
    .length                                  = (uint16_t) 0,
};
#endif

#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
    transfer_info_t g_rx_transfer_info_fsp_nocache[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#else
    #if (1 == 1)
    transfer_info_t g_rx_transfer_info DTC_TRANSFER_INFO_ALIGNMENT =
    {
        .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_INCREMENTED,
        .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_DESTINATION,
        .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
        .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
        .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_FIXED,
        .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
        .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
        .p_dest                                  = (void *) NULL,
        .p_src                                   = (void const *) NULL,
        .num_blocks                              = (uint16_t) 0,
        .length                                  = (uint16_t) 0,
    };
    #elif (1 > 1)
    /* User is responsible to initialize the array. */
    transfer_info_t g_rx_transfer_info[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#endif

const dtc_extended_cfg_t g_rx_transfer_cfg_extend =
{
    .activation_source   = VECTOR_NUMBER_SCI0_RXI,

#if BSP_CFG_DCACHE_ENABLED
    #if (1 == 1)
        .p_user_config_info =  &g_rx_transfer_user_config_info,
    #else
        .p_user_config_info = NULL,
    #endif
#else
    /* p_user_config_info not present. */
#endif
};

const transfer_cfg_t g_rx_transfer_cfg =
{
#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
        .p_info              = g_rx_transfer_info_fsp_nocache,
    #else
        .p_info = NULL,
    #endif
#else
    #if (1 == 1)
        .p_info              = &g_rx_transfer_info,
    #elif (1 > 1)
        .p_info              = g_rx_transfer_info,
    #else
        .p_info = NULL,
    #endif
#endif
    .p_extend            = &g_rx_transfer_cfg_extend,
};

/* Instance structure to use this module. */
const transfer_instance_t g_rx_transfer =
{
    .p_ctrl        = &g_rx_transfer_ctrl,
    .p_cfg         = &g_rx_transfer_cfg,
    .p_api         = &g_transfer_on_dtc
};
dtc_instance_ctrl_t g_tx_transfer_ctrl;

#if (BSP_CFG_DCACHE_ENABLED) && (1 == 1)
const transfer_info_t g_tx_transfer_user_config_info =
{
    .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_FIXED,
    .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_SOURCE,
    .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
    .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
    .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_INCREMENTED,
    .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
    .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
    .p_dest                                  = (void *) NULL,
    .p_src                                   = (void const *) NULL,
    .num_blocks                              = (uint16_t) 0,
    .length                                  = (uint16_t) 0,
};
#endif

#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
    transfer_info_t g_tx_transfer_info_fsp_nocache[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#else
    #if (1 == 1)
    transfer_info_t g_tx_transfer_info DTC_TRANSFER_INFO_ALIGNMENT =
    {
        .transfer_settings_word_b.dest_addr_mode = TRANSFER_ADDR_MODE_FIXED,
        .transfer_settings_word_b.repeat_area    = TRANSFER_REPEAT_AREA_SOURCE,
        .transfer_settings_word_b.irq            = TRANSFER_IRQ_END,
        .transfer_settings_word_b.chain_mode     = TRANSFER_CHAIN_MODE_DISABLED,
        .transfer_settings_word_b.src_addr_mode  = TRANSFER_ADDR_MODE_INCREMENTED,
        .transfer_settings_word_b.size           = TRANSFER_SIZE_1_BYTE,
        .transfer_settings_word_b.mode           = TRANSFER_MODE_NORMAL,
        .p_dest                                  = (void *) NULL,
        .p_src                                   = (void const *) NULL,
        .num_blocks                              = (uint16_t) 0,
        .length                                  = (uint16_t) 0,
    };
    #elif (1 > 1)
    /* User is responsible to initialize the array. */
    transfer_info_t g_tx_transfer_info[1] DTC_TRANSFER_INFO_ALIGNMENT;
    #else
    /* User must call api::reconfigure before enable DTC transfer. */
    #endif
#endif

const dtc_extended_cfg_t g_tx_transfer_cfg_extend =
{
    .activation_source   = VECTOR_NUMBER_SCI0_TXI,

#if BSP_CFG_DCACHE_ENABLED
    #if (1 == 1)
        .p_user_config_info =  &g_tx_transfer_user_config_info,
    #else
        .p_user_config_info = NULL,
    #endif
#else
    /* p_user_config_info not present. */
#endif
};

const transfer_cfg_t g_tx_transfer_cfg =
{
#if BSP_CFG_DCACHE_ENABLED
    #if (1 > 0)
        .p_info              = g_tx_transfer_info_fsp_nocache,
    #else
        .p_info = NULL,
    #endif
#else
    #if (1 == 1)
        .p_info              = &g_tx_transfer_info,
    #elif (1 > 1)
        .p_info              = g_tx_transfer_info,
    #else
        .p_info = NULL,
    #endif
#endif
    .p_extend            = &g_tx_transfer_cfg_extend,
};

/* Instance structure to use this module. */
const transfer_instance_t g_tx_transfer =
{
    .p_ctrl        = &g_tx_transfer_ctrl,
    .p_cfg         = &g_tx_transfer_cfg,
    .p_api         = &g_transfer_on_dtc
};
#include "r_sci_i2c_cfg.h"
sci_i2c_instance_ctrl_t g_sci_i2c_master_ctrl;
const sci_i2c_extended_cfg_t g_sci_i2c_master_cfg_extend =
{
    /* Actual calculated bitrate: 99981. Actual SDA delay: 300 ns. */ .clock_settings.clk_divisor_value = 0, .clock_settings.brr_value = 20, .clock_settings.mddr_value = 172, .clock_settings.bitrate_modulation = true, .clock_settings.cycles_value = 30,
    .clock_settings.snfr_value         = (1),
};

const i2c_master_cfg_t g_sci_i2c_master_cfg =
{
    .channel             = 0,
    .rate                = I2C_MASTER_RATE_STANDARD,
    .slave               = 0x68,
    .addr_mode           = I2C_MASTER_ADDR_MODE_7BIT,
#define RA_NOT_DEFINED (1)
#if (RA_NOT_DEFINED == g_tx_transfer)
    .p_transfer_tx       = NULL,
#else
    .p_transfer_tx       = &g_tx_transfer,
#endif
#if (RA_NOT_DEFINED == g_rx_transfer)
    .p_transfer_rx       = NULL,
#else
    .p_transfer_rx       = &g_rx_transfer,
#endif
#undef RA_NOT_DEFINED
    .p_callback          = sci_i2c_master_callback,
    .p_context           = NULL,
#if defined(VECTOR_NUMBER_SCI0_RXI) && SCI_I2C_CFG_DTC_ENABLE
    .rxi_irq             = VECTOR_NUMBER_SCI0_RXI,
#else
    .rxi_irq             = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_SCI0_TXI)
    .txi_irq             = VECTOR_NUMBER_SCI0_TXI,
#else
    .txi_irq             = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_SCI0_TEI)
    .tei_irq             = VECTOR_NUMBER_SCI0_TEI,
#else
    .tei_irq             = FSP_INVALID_VECTOR,
#endif
    .ipl                 = (12),    /* (12) is unused */
    .p_extend            = &g_sci_i2c_master_cfg_extend,
};
/* Instance structure to use this module. */
const i2c_master_instance_t g_sci_i2c_master =
{
    .p_ctrl        = &g_sci_i2c_master_ctrl,
    .p_cfg         = &g_sci_i2c_master_cfg,
    .p_api         = &g_i2c_master_on_sci
};
void g_hal_init(void) {
g_common_init();
}
