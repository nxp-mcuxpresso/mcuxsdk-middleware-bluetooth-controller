/*
 * Copyright 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * @file hadm_attack_detection_nbu.c
 *
 * This file implements AM attack detection feature for HADM
 *
 */

/* === Includes ============================================================ */
#include "EmbeddedTypes.h"
#include "lcl_hadm_measurement.h"
#include "dma_capture.h"
#include "lcl_hadm_attack_detection.h"

#if defined(HADM_ENABLE_ATTACK_DETECTION)
/* === Macros ============================================================== */
#define IQ_SAMPLE_NUM_BUFFER (3U)
#define IQ_SAMPLE_BUFF_SIZE_IN_WORDS (1800U)

/* === Types =============================================================== */
typedef struct
{
    bool     initialized;          /* Attack detection is initialized for the active subevent */
    bool     dma_active;           /* Indicates whether data transfer via DMA ir active or halted (because no buffers are free)  */
    uint8_t  curr_buff_idx;        /* Index of the active buffer that contains IQ samples to be processed by the app core */
    uint8_t  next_buff_idx;        /* Index of the next buffer to be filled by DMA */
    uint32_t dma_tx_count;         /* The amount of words that have been transferred via DMA to the active buffer pointed by curr_buff_idx */
    uint32_t bitmask_attack;       /* Bitmask of enabled attacks */
    uint8_t  phy;                  /* RTT PHY mode (BLE_HADM_rttPhyMode_t) for the active subevent */
    uint8_t  role_idx;             /* Role index: 0 = initiator, 1 = reflector/sniffer */
} hadm_attack_detection_context_t;

typedef enum
{
    IQ_BUFFER_STATUS_FREE = 0U,
    IQ_BUFFER_STATUS_IN_USE = 1U,
} iq_buff_status_t;

/* === Globals ============================================================= */
#pragma default_variable_attributes = @ "am_attack_iq_mem_section"
/* Shared memory structure that stores the status of each IQ sample buffer. Used for inter-core flow control. */
static iq_buff_status_t iq_buff_status[IQ_SAMPLE_NUM_BUFFER];
#pragma default_variable_attributes =

/* Global attack detection context */
static hadm_attack_detection_context_t hadm_attack_detection;

/* Callback used to trigger the attack detection algorithm on the application core */
static lcl_hadm_attack_detection_trigger_cb_t s_attack_detection_trigger_cb = NULL;

void lcl_hadm_attack_detection_register_trigger_cb(lcl_hadm_attack_detection_trigger_cb_t cb)
{
    s_attack_detection_trigger_cb = cb;
}

void lcl_hadm_attack_detection_config_buffer(uint8_t num_buff, uint16_t buff_size, uint32_t buff_start_addr)
{
    if((num_buff > 0U) && (num_buff <= IQ_SAMPLE_NUM_BUFFER) &&
       (buff_size >= IQ_SAMPLE_BUFF_SIZE_IN_WORDS) && 
       (buff_start_addr != 0U))
    {
        hadm_device.attack_detection_num_buff = num_buff;
        hadm_device.attack_detection_buff_size = buff_size;
        hadm_device.attack_detection_buff_address = buff_start_addr;
    }
}

void lcl_hadm_attack_detection_init(void)
{
    /* Attack detection is possible only if the application configured a buffer */
    if((hadm_device.attack_detection_buff_address != 0U) && (hadm_attack_detection.bitmask_attack != 0U))
    {
        /* Configure DMA mask to capture only for packet recepction DT_RX */
        XCVR_MISC->DMA_MASK_CTRL &= ~(XCVR_MISC_DMA_MASK_CTRL_DMA_SIGNAL_VALID_MASK_SEL_MASK);
        XCVR_MISC->DMA_MASK_CTRL |= XCVR_MISC_DMA_MASK_CTRL_DMA_SIGNAL_VALID_MASK_SEL(0x8U) ;
    
        MRCC->MRCC_DATA_STREAM_2P4 = MRCC_MRCC_DATA_STREAM_2P4_RSTB_MASK | MRCC_MRCC_DATA_STREAM_2P4_CC(1U);
    
        XCVR_MISC->DMA_CTRL &= ~(XCVR_MISC_DMA_CTRL_DMA_PAGE_MASK);
    
        /* Configure DMA capture settings but not DMA_PAGE */
        XCVR_MISC->DMA_CTRL =       XCVR_MISC_DMA_CTRL_DMA_EN(1U) |
    #if defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN > 450)
                                    XCVR_MISC_DMA_CTRL_DMA_SIGNAL_VALID_MASK_EN(1U) | /* Enable usage of the dma_signal_valid_mask, as set above */
    #endif /*defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN >= 450)  */
                                    XCVR_MISC_DMA_CTRL_DMA_DEC(DMA_NO_DECIMATE) | /* Capture every sample, not gaps*/
                                    XCVR_MISC_DMA_CTRL_DMA_START_DLY(0U) | /* No additional delay between DMA start trigger & actual transfer start */
                                    XCVR_MISC_DMA_CTRL_DMA_START_TRG(START_DMA_ON_RSM_TRIGGER) | /* The DMA start trigger is managed by the RSM */
                                    XCVR_MISC_DMA_CTRL_DMA_START_EDGE(DMA_START_RISING);
    
        /* Turns on routing DMA/DBG signals */
        // XCVR_RX_DIG->DFT_CTRL &= ~XCVR_RX_DIG_DFT_CTRL_DFT_RX_IQ_OUT_SEL_MASK;
        // XCVR_RX_DIG->DFT_CTRL |= XCVR_RX_DIG_DFT_CTRL_DFT_RX_IQ_OUT_SEL(DMA_OUT_CIC_SEL);

        /* Set DMA page separately after configuration is complete */
        XCVR_MISC->DMA_CTRL |= XCVR_MISC_DMA_CTRL_DMA_PAGE(DMA_PAGE_RXDIGIQ);

        hadm_attack_detection.curr_buff_idx = 0U;
        hadm_attack_detection.next_buff_idx = 0U;
        hadm_attack_detection.dma_tx_count = 0U;
        hadm_attack_detection.dma_active = false;
        hadm_attack_detection.initialized = true;
    }
}

void lcl_hadm_attack_detection_deinit(void)
{
    if(hadm_attack_detection.initialized)
    {
        /* Same as macro LCL_HAL_DISABLE_DMA */
        DSB0->CSR |= DSB_CSR_SFTRST_MASK; /* Reset DSB */
        XCVR_MISC->DMA_CTRL = 0U; /* Disable DMA */
        hadm_attack_detection.initialized = false;
    }
}

void lcl_hadm_attack_detection_start_dma(uint8_t buff_idx)
{
    if(hadm_attack_detection.initialized)
    {
        int32_t* start_addr = (int32_t*)hadm_device.attack_detection_buff_address + (buff_idx * hadm_device.attack_detection_buff_size);

        /* Put DSB into reset to ensure clean state */
        DSB->CSR |= DSB_CSR_SFTRST_MASK;
        /* Release DSB from reset */
        DSB->CSR &= ~(DSB_CSR_SFTRST_MASK);
        /* Set the watermark register, WMRK, with the transfer threshold level. */
        DSB->WMC = DSB_WMC_WMRK(1U);

        /* Set the destination address to the iq sample buffer in the core0 memory space */
        DSB->DADDR = DSB_DADDR_DADDR((uint32_t)start_addr);
        DSB->XCR = DSB_XCR_TCNT(hadm_device.attack_detection_buff_size);
        DSB->CSR |= DSB_CSR_DMA_EN_MASK|DSB_CSR_DSB_EN_MASK;

        hadm_attack_detection.dma_active = true;
    }
}

static void lcl_hadm_attack_detection_stop_dma(void)
{
    /* Reset DSB only so it can be restarted again later when possible */
    DSB->CSR |= DSB_CSR_SFTRST_MASK;
    DSB->CSR &= ~(DSB_CSR_SFTRST_MASK);

    hadm_attack_detection.dma_active = false;
}

void lcl_hadm_attack_detection_process_iq_buff(void)
{
    if(hadm_attack_detection.initialized)
    {
        /* Check if IQ samples are captured for the previous steps that completed */
        if(hadm_attack_detection.dma_active)
        {
            hadm_attack_detection.dma_tx_count = ((DSB->XCR & DSB_XCR_CCNT_MASK) >> DSB_XCR_CCNT_SHIFT);
        }
        else
        {
            hadm_attack_detection.dma_tx_count = 0U;
        }

        /* Get the index of the next buffer to use */
        uint8_t next_buff_idx = hadm_attack_detection.curr_buff_idx + 1U;
        if(next_buff_idx == hadm_device.attack_detection_num_buff)
        {
            /* Wrap around to the first buffer when reaching the end */
            next_buff_idx = 0U;
        }
        
        if(iq_buff_status[next_buff_idx] == IQ_BUFFER_STATUS_FREE)
        {
            /* Reuse the next buffer since it is not in use by application */
            hadm_attack_detection.next_buff_idx = next_buff_idx;
            lcl_hadm_attack_detection_start_dma(hadm_attack_detection.next_buff_idx);
        }
        else
        {
            /* Stop DMA transfer, no buffers are avaialable */
            lcl_hadm_attack_detection_stop_dma();
        }
    }
}

void lcl_hadm_attack_detection_update_buff_idx(void)
{
    if(hadm_attack_detection.initialized)
    {
        hadm_attack_detection.curr_buff_idx = hadm_attack_detection.next_buff_idx;
    }
}

bool lcl_hadm_attack_detection_is_possible(void)
{
    /* If the attack detection module is initialized and has captured IQ samples, attack detection is possible */
    return hadm_attack_detection.initialized && (hadm_attack_detection.dma_tx_count > 0U) && (hadm_attack_detection.bitmask_attack != 0U);
}

void lcl_hadm_attack_detection_trigger_algorithm(uint8_t n_steps_for_attack_detection)
{
    uint16_t eventData = 0U;

    /* Mark the buffer as used */
    iq_buff_status[hadm_attack_detection.curr_buff_idx] = IQ_BUFFER_STATUS_IN_USE;

    /* Event data bit layout (16 bits total):
     *  [7:0]   n_steps   (up to 255 steps)
     *  [9:8]   buff_idx  (0-2, fits in 2 bits)
     *  [10]    role_idx  (0 = initiator, 1 = reflector/sniffer)
     *  [12:11] phy       (BLE_HADM_rttPhyMode_t, values 0-2, fits in 2 bits)
     *  [15:13] reserved  */
    eventData = (uint16_t)n_steps_for_attack_detection;
    eventData |= (((uint16_t)hadm_attack_detection.curr_buff_idx & 0x03U) << 8U);
    eventData |= (((uint16_t)hadm_attack_detection.role_idx      & 0x01U) << 10U);
    eventData |= (((uint16_t)hadm_attack_detection.phy           & 0x03U) << 11U);

    /* Trigger attack detection algorithm on application core via registered callback */
    if (s_attack_detection_trigger_cb != NULL)
    {
        s_attack_detection_trigger_cb(eventData); /* 5us */
    }
}

void lcl_hadm_attack_detection_set_dft_params(BLE_HADM_rttPhyMode_t phy, BLE_HADM_role_t role)
{
    /* Store phy and role index so they can be encoded into the MCMGR event data word.
     * The app core performs the actual threshold/average lookup from the same table. */
    if ((uint32_t)phy < (uint32_t)HADM_RTT_PHY_MAX)
    {
        hadm_attack_detection.phy      = (uint8_t)phy;
        hadm_attack_detection.role_idx = (role == HADM_ROLE_INITIATOR) ? 0U : 1U;
    }
}

void lcl_hadm_attack_detection_set_bitmask(uint32_t bm)
{
    hadm_attack_detection.bitmask_attack = bm;
}

bool lcl_hadm_attack_detection_is_enabled(uint32_t attack_bit)
{
    return ((hadm_attack_detection.bitmask_attack & attack_bit) == attack_bit);
}


#endif /* defined(HADM_ENABLE_ATTACK_DETECTION) */
