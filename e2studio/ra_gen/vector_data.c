/* generated vector source file - do not edit */
        #include "bsp_api.h"
        /* Do not build these data structures if no interrupts are currently allocated because IAR will have build errors. */
        #if VECTOR_DATA_IRQ_COUNT > 0
        BSP_DONT_REMOVE const fsp_vector_t g_vector_table[BSP_ICU_VECTOR_NUM_ENTRIES] BSP_PLACE_IN_SECTION(BSP_SECTION_APPLICATION_VECTORS) =
        {
                        [0] = sci_i2c_txi_isr, /* SCI0 TXI (Transmit data empty) */
            [1] = sci_i2c_tei_isr, /* SCI0 TEI (Transmit end) */
            [2] = sci_i2c_rxi_isr, /* SCI0 RXI (Receive data full) */
            [3] = sci_i2c_txi_isr, /* SCI9 TXI (Transmit data empty) */
            [4] = sci_i2c_tei_isr, /* SCI9 TEI (Transmit end) */
            [5] = sci_i2c_rxi_isr, /* SCI9 RXI (Receive data full) */
            [6] = r_icu_isr, /* ICU IRQ6 (External pin interrupt 6) */
        };
        #if BSP_FEATURE_ICU_HAS_IELSR
        const bsp_interrupt_event_t g_interrupt_event_link_select[BSP_ICU_VECTOR_NUM_ENTRIES] =
        {
            [0] = BSP_PRV_VECT_ENUM(EVENT_SCI0_TXI,GROUP0), /* SCI0 TXI (Transmit data empty) */
            [1] = BSP_PRV_VECT_ENUM(EVENT_SCI0_TEI,GROUP1), /* SCI0 TEI (Transmit end) */
            [2] = BSP_PRV_VECT_ENUM(EVENT_SCI0_RXI,GROUP2), /* SCI0 RXI (Receive data full) */
            [3] = BSP_PRV_VECT_ENUM(EVENT_SCI9_TXI,GROUP3), /* SCI9 TXI (Transmit data empty) */
            [4] = BSP_PRV_VECT_ENUM(EVENT_SCI9_TEI,GROUP4), /* SCI9 TEI (Transmit end) */
            [5] = BSP_PRV_VECT_ENUM(EVENT_SCI9_RXI,GROUP5), /* SCI9 RXI (Receive data full) */
            [6] = BSP_PRV_VECT_ENUM(EVENT_ICU_IRQ6,GROUP6), /* ICU IRQ6 (External pin interrupt 6) */
        };
        #endif
        #endif