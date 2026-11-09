/**
 * @file hadm_attack_detection.c
 *
 * This file implements attack detection feature for HADM
 *
 */
/*
 * Copyright 2026 NXP
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */


/* === Includes ============================================================ */
#include "mcmgr.h"
#include "fwk_platform_ble.h"
#include "controller_api.h"
#include "hadm_attack_detection.h"

#if defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0)

#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
#include "fwk_workq.h"
#include "fwk_platform.h"
#endif

/* === Macros ============================================================== */
/* Debug feature to print IQ samples or DFT values over serial uart */
#define DEBUG_AM_ATTACK_PRINT_IQ        0
#define DEBUG_AM_ATTACK_PRINT_DFT       0

/* Macros to extract values from 32bit IQ sample */
#define GET_I_VALUE(x)  ((int16_t)(x & 0x0000FFFF) >> 5)  /* I value: 11 bit signed from LSB */
#define GET_Q_VALUE(x)  ((int32_t)(x & 0xFFFF0000) >> 21) /* Q value: 11 bit signed from MSB */
#define GET_AA_MATCH(x) ((x & 0x00000002) >> 1)           /* AA Match Field: 1 bit from LSB */

/* IQ Sample buffer size definition */
#define IQ_SAMPLE_BUFF_SIZE_IN_WORDS (1800)
#if (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0))
#define IQ_SAMPLE_NUM_BUFFER (30)
#else
#define IQ_SAMPLE_NUM_BUFFER (3)
#endif

/* Values related to IQ sample processing algorithm */
#define IQ_SAMPLE_PROCESS_STRIDE         (20)  /* Step size when searching for AA_Match of 1 in IQ sample buffer */
#define NUM_IQ_SAMPLES_PER_BIT           (4)   /* Num of IQ samles to expect per bit */
#define NUM_BITS_TO_USE_FROM_PAYLOAD     (16)  /* Always use 16bits of the RTT payload for AM attack */
#define NUM_BITS_TO_USE_BEFORE_PAYLOAD   (36)  /* 32bit AA + 4bit trailer */
#define IQ_SAMPLES_TO_USE_FROM_PAYLOAD   (NUM_BITS_TO_USE_FROM_PAYLOAD * NUM_IQ_SAMPLES_PER_BIT)
#define IQ_SAMPLES_TO_USE_BEFORE_PAYLOAD (NUM_BITS_TO_USE_BEFORE_PAYLOAD * NUM_IQ_SAMPLES_PER_BIT)
#define IQ_SAMPLES_TO_USE_TOTAL          (IQ_SAMPLES_TO_USE_BEFORE_PAYLOAD + IQ_SAMPLES_TO_USE_FROM_PAYLOAD)

/* Number of PHY modes and role indices used for the DFT parameter lookup table */
#define DFT_PARAM_PHY_COUNT  (3U) /* HADM_RTT_PHY_1MBPS, HADM_RTT_PHY_2MBPS, HADM_RTT_PHY_2MBPS_2BT */
#define DFT_PARAM_ROLE_COUNT (2U) /* 0 = initiator, 1 = reflector/sniffer */

/* HCI event opcodes for NADM value injection */
#define HCI_PKT_TYPE_EVENT                        (0x04)
#define HCI_LE_META_EVENT_CODE                    (0x3E)
#define HCI_CS_SUBEVENT_RESULT_SUB_EVENT          (0x31)
#define HCI_CS_SUBEVENT_RESULT_CONTINUE_SUB_EVENT (0x32)
#define GET_AM_NADM_REQUEST_BIT(x)   (((x) & 0x80) >> 7) /* Extract AM NADM Request bit from Packet_NADM field */
#define CLR_AM_NADM_REQUEST_BIT(x)   ((x) &= 0x7F)       /* Clear AM NADM Request bit from Packet_NADM field */

/* Fifo size definitions for attack detection request and score storage */
#define ATTACK_DETECTION_REQUEST_FIFO_SIZE (IQ_SAMPLE_NUM_BUFFER + 1)
#define SCORE_FIFO_SIZE (160+5) /* Shall be larger than the maximum number of steps per CS subevent */

/* === Types =============================================================== */

/* DFT parameter lookup table shared between the MCMGR callback and calculate_scores.
 * Indexed by [phy][role_idx]: phy in 0..DFT_PARAM_PHY_COUNT-1, role_idx 0=initiator 1=reflector. */
static const uint16_t s_dft_thresholds[DFT_PARAM_PHY_COUNT][DFT_PARAM_ROLE_COUNT] =
{
    /* HADM_RTT_PHY_1MBPS     */ { 1277U, 1277U },
    /* HADM_RTT_PHY_2MBPS     */ { 3981U, 4589U },
    /* HADM_RTT_PHY_2MBPS_2BT */ { 7471U, 6386U },
};
static const uint16_t s_dft_averages[DFT_PARAM_PHY_COUNT][DFT_PARAM_ROLE_COUNT] =
{
    /* HADM_RTT_PHY_1MBPS     */ { 380U,  159U },
    /* HADM_RTT_PHY_2MBPS     */ { 591U,  164U },
    /* HADM_RTT_PHY_2MBPS_2BT */ { 1981U, 343U },
};

#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
typedef struct
{
    uint8_t  buff_idx;
    uint8_t  n_steps;
    uint16_t dft_threshold;
    uint16_t dft_average;
} attack_detection_request_t;
#endif

typedef enum
{
    IQ_BUFFER_STATUS_FREE = 0U,
    IQ_BUFFER_STATUS_IN_USE = 1U,
} iq_buff_status_t;

typedef enum
{
    NADM_ATTACK_EXTREMELY_UNLIKELY = 0U,
    NADM_ATTACK_VERY_UNLIKELY = 1U,
    NADM_ATTACK_UNLIKELY = 2U,
    NADM_ATTACK_POSSIBLE = 3U,
    NADM_ATTACK_LIKELY = 4U,
    NADM_ATTACK_VERY_LIKELY = 5U,
    NADM_ATTACK_EXTREMELY_LIKELY = 6U,
    NADM_ATTACK_UNKNOWN = 0xFF,
} nadm_t;

/* === Prototypes ========================================================== */
#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
static void attack_detection_work_handler(fwk_work_t *work);
#endif
static void attack_detection_calculate_scores(uint8_t iq_buff_idx, uint8_t n_steps, uint16_t dft_threshold, uint16_t dft_average);
static nadm_t attack_detection_get_final_nadm(nadm_t nadm_phase);
static void attack_detection_mcmgr_callback(mcmgr_core_t coreNum, uint16_t event_data, void *context);

/* === Globals ============================================================= */
int32_t iq_sample_buffer[IQ_SAMPLE_BUFF_SIZE_IN_WORDS * IQ_SAMPLE_NUM_BUFFER];

#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
/* Work queue task for calculating attack detection scores*/
static fwk_work_t attack_detection_work = {.handler = attack_detection_work_handler};
#endif 

#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
/* Fifo to submit attack detection requests to work queue task */
hadm_fifo_metadata_t            attack_detection_request_fifo;
attack_detection_request_t attack_detection_request_fifoElements[ATTACK_DETECTION_REQUEST_FIFO_SIZE];
#endif

/* Fifo to store calculated NADM scores. Values are consumed by HCI work queue task */
hadm_fifo_metadata_t attack_detection_nadm_fifo;
nadm_t          attack_detection_nadm_fifoElements[SCORE_FIFO_SIZE];

/* Shared memory structure that stores the status of each IQ sample buffer. Used for inter-core flow control. */
#if defined(__ICCARM__)
#pragma default_variable_attributes = @ "am_attack_iq_mem_section"
iq_buff_status_t iq_buff_status[IQ_SAMPLE_NUM_BUFFER];
#pragma default_variable_attributes =
#else
iq_buff_status_t iq_buff_status[IQ_SAMPLE_NUM_BUFFER] __attribute__((section("am_attack_iq_mem_section")));
#endif


/* === Public APIs ========================================================== */
#if ((defined(DEBUG_AM_ATTACK_PRINT_DFT) && (DEBUG_AM_ATTACK_PRINT_DFT > 0)) || (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0)))
#include "fsl_debug_console.h"
/* Fifo to store the DFT metric / IQ samples for a CS step. Printed at end of the subevent(s)/procedure for debugging purposes. */
int32_t print_dft_r_idx=0;
int32_t dft_r_idx=0;
int32_t dft_w_idx=0;
typedef struct
{
    uint32_t dft;
    int32_t * start_addr;
    uint32_t sample_amount;
} debug_t;
debug_t dft_fifo[SCORE_FIFO_SIZE];

void printf_am_attack_task()
{
    while(dft_w_idx != print_dft_r_idx)
    {
#if (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0))
        PRINTF("%d\n", dft_fifo[print_dft_r_idx].dft);
        PRINTF("%d\n", dft_fifo[print_dft_r_idx].sample_amount);

        for(uint32_t x=0; x < dft_fifo[print_dft_r_idx].sample_amount; x++)
        {
            uint32_t value = dft_fifo[print_dft_r_idx].start_addr[x];
            int16_t i = GET_I_VALUE(value);
            int16_t q = GET_Q_VALUE(value);
            PRINTF("%d\n", i);
            PRINTF("%d\n", q);
        }
#else
        PRINTF("%d\n", dft_fifo[print_dft_r_idx]);
#endif
        print_dft_r_idx++;
        if(print_dft_r_idx == SCORE_FIFO_SIZE)
        {
            print_dft_r_idx = 0;
        }
    }
}
#endif

void hadm_attack_detection_update_nadm(uint8_t* data, uint16_t len)
{
    uint8_t hci_subevent_code;
    uint8_t num_steps_reported;
    uint8_t offset;

    if((data[0] == HCI_PKT_TYPE_EVENT) && (data[1] == HCI_LE_META_EVENT_CODE))
    {
        hci_subevent_code = data[3];
        num_steps_reported = 0;

        switch(hci_subevent_code)
        {
            case HCI_CS_SUBEVENT_RESULT_SUB_EVENT:
            {
                /* Handle initial attack detection subevent */
                num_steps_reported = data[18];
                offset = 19;
                break;
            }
            case HCI_CS_SUBEVENT_RESULT_CONTINUE_SUB_EVENT:
            {
                /* Handle continue attack detection subevent */
                num_steps_reported = data[11];
                offset  = 12;
                break;
            }
            default:
            {
                /* Non-relevant subevent code */
                break;
            }
        }

        for(int i = 0; i < num_steps_reported; i++)
        {
            nadm_t nadm_phase;
            bool nadm_am_requested;
            uint8_t step_mode = data[offset];
            uint8_t step_data_length = data[offset+2];

            if ((step_mode == 1 || step_mode == 3))
            {
                nadm_phase = (nadm_t)data[offset+4];
                
                if(nadm_phase != 0xFFU)
                {
                    /* Check the 8th bit of the Packet_NADM field to determine if NBU has requested a score */
                    nadm_am_requested = GET_AM_NADM_REQUEST_BIT(nadm_phase);

                    /* Clear the 8th bit*/
                    CLR_AM_NADM_REQUEST_BIT(nadm_phase);

                    if(nadm_am_requested) /* HAL has requested AM attack nadm score for this step */
                    {
                        data[offset+4] = (uint8_t)attack_detection_get_final_nadm(nadm_phase);
                    }
                }
            }
            offset += 3 + step_data_length;
        }
    }
}

uint8_t hadm_attack_detection_init()
{
    /* Initialize fifos */
    FIFO_Init(&attack_detection_nadm_fifo);
#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
    FIFO_Init(&attack_detection_request_fifo);
#endif

    /* Clear the IQ sample buffers */
    memset(&iq_sample_buffer[0], 0, sizeof(iq_sample_buffer));

    /* Initialize all buffers as free */
    for(uint8_t i = 0; i < IQ_SAMPLE_NUM_BUFFER; i++)
    {
        iq_buff_status[i] = IQ_BUFFER_STATUS_FREE;
    }

    /* Configure the AM attack buffer for the controller */
    Controller_SetAttackDetectionBuffer(IQ_SAMPLE_NUM_BUFFER, IQ_SAMPLE_BUFF_SIZE_IN_WORDS, (int32_t)&iq_sample_buffer[0]);

    /* Register AM attack HCI callback */
    PLATFORM_RegisterSwAttackDetectionCallback(hadm_attack_detection_update_nadm);

    /* Register CS MCMGR event */
    mcmgr_status_t retval = kStatus_MCMGR_Error;
    retval = MCMGR_RegisterEvent(kMCMGR_RemoteApplicationEvent1, attack_detection_mcmgr_callback, ((void *)0));
    if (kStatus_MCMGR_Success != retval)
    {
        return 1;
    }

    return 0;
}

/* === Private APIs ========================================================== */
static void attack_detection_calculate_scores(uint8_t iq_buff_idx, uint8_t n_steps, uint16_t dft_threshold, uint16_t dft_average)
{
    int iq_idx; /* index into the iq sample buffer */
    int32_t* iq_buff; /* stores the start address of the iq sample buffer */
    uint16_t dft_step_size = (dft_threshold - dft_average) / 3U;

    iq_idx = 0;
    iq_buff = iq_sample_buffer + (iq_buff_idx * IQ_SAMPLE_BUFF_SIZE_IN_WORDS);
    for(int curr_step = 0; curr_step < n_steps; curr_step++)
    {
        if(!GET_AA_MATCH(iq_buff[iq_idx]))
        {
            /* Step through until a sample with AA_Match==1 is found */
            while(iq_idx < IQ_SAMPLE_BUFF_SIZE_IN_WORDS)
            {
                if(GET_AA_MATCH(iq_buff[iq_idx]))
                {
                    break;
                }
                iq_idx += IQ_SAMPLE_PROCESS_STRIDE;
            }

            /* If the NBU core informed us a step will be there but the app core cannot find it, raise an assert */
            assert(iq_idx < IQ_SAMPLE_BUFF_SIZE_IN_WORDS);

            /* Step backwards until AA_Match==0 is found. This is the beginning of the payload. */
            do
            {
                iq_idx--; /* At most, we need to step back IQ_SAMPLE_PROCESS_STRIDE amount of samples */
            } while(GET_AA_MATCH(iq_buff[iq_idx]) == 1);
        }

        /* Step back 144 samples to include the access address (32bits) and the trailer (4bits) */
        iq_idx = (iq_idx > IQ_SAMPLES_TO_USE_BEFORE_PAYLOAD) ? (iq_idx - IQ_SAMPLES_TO_USE_BEFORE_PAYLOAD) : 0;

        if((iq_idx + IQ_SAMPLES_TO_USE_TOTAL < IQ_SAMPLE_BUFF_SIZE_IN_WORDS)) /* Check that the samples are within the buffer boundary */
        {
#if (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0))
            dft_fifo[dft_w_idx].start_addr = &(iq_buff[iq_idx]);
            dft_fifo[dft_w_idx].sample_amount = IQ_SAMPLES_TO_USE_TOTAL;
#endif
            int32_t f1_real = 0;
            int32_t f1_imag = 0;
            int32_t f2_real = 0;
            int32_t sum = 0;
            uint32_t dft = 0;
            nadm_t nadm_amp;

            for(int i = 0; i < IQ_SAMPLES_TO_USE_TOTAL; i++) /* @todo Loop unrolling can reduce by <10us */
            {
                int32_t magnitude;
                uint32_t value;
                int16_t i_val;
                int16_t q_val;
                value = iq_buff[iq_idx];
                i_val = GET_I_VALUE(value);
                q_val = GET_Q_VALUE(value);

                magnitude = i_val*i_val + q_val*q_val;
                switch (iq_idx & 0x03)
                {
                case 0:
                    f1_real += magnitude;
                    f2_real += magnitude;
                    break;
                case 1:
                    f1_imag -= magnitude;
                    f2_real -= magnitude;
                    break;
                case 2:
                    f1_real -= magnitude;
                    f2_real += magnitude;
                    break;
                case 3:
                    f1_imag += magnitude;
                    f2_real -= magnitude;
                    break;
                default:
                    break;
                }
                sum += magnitude;
                iq_idx++;
            }

            uint64_t numerator = ((uint64_t) f1_real) * ((uint64_t) f1_real) + ((uint64_t) f1_imag) * ((uint64_t) f1_imag) + ((uint64_t) f2_real) * ((uint64_t) f2_real);
            uint64_t denominator = ((uint64_t) sum) * ((uint64_t) sum);

            if(sum < (1U << 20U))
            {
                /* Low gain, safe to perform direct multiplication */
                numerator = numerator << 20U;
            }
            else
            {
                /* High gain, chance of overflow of numerator when applying direct multiplication */
                denominator = denominator >> 20U;
            }
            if(denominator > 0U)
            {
                dft = (uint32_t) (numerator/denominator);
            }
#if (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0))
            dft_fifo[dft_w_idx].dft = dft;
#else

            if(!FIFO_IS_FULL(attack_detection_nadm_fifo))
            {
                if(dft <= (uint32_t)dft_average)
                {
                    nadm_amp = NADM_ATTACK_EXTREMELY_UNLIKELY;
                }
                else
                {
                    nadm_amp = (nadm_t)(MIN(NADM_ATTACK_EXTREMELY_LIKELY, ((dft - (uint32_t)dft_average) / (uint32_t)dft_step_size)));
                }

                FIFO_PUSH(attack_detection_nadm_fifo, nadm_amp);
            }
#endif
        }

        /* If there are iq samples for further steps left in this buffer, step forward until AA_Match==0 is found */
#if (defined(DEBUG_AM_ATTACK_PRINT_IQ) && (DEBUG_AM_ATTACK_PRINT_IQ > 0))
        do
        {
            iq_idx += 1;
            dft_fifo[dft_w_idx].sample_amount += 1;
        } while((iq_idx < IQ_SAMPLE_BUFF_SIZE_IN_WORDS) &&
                (GET_AA_MATCH(iq_buff[iq_idx]) == 1));
        
        dft_w_idx++;
        if(dft_w_idx == SCORE_FIFO_SIZE)
        {
            dft_w_idx = 0;
        }
#else
        if(curr_step !=  (n_steps-1))
        {
            do
            {
                iq_idx += IQ_SAMPLE_PROCESS_STRIDE;
            } while((iq_idx < IQ_SAMPLE_BUFF_SIZE_IN_WORDS) &&
                    (GET_AA_MATCH(iq_buff[iq_idx]) == 1));
        }
#endif
    }

#if (!defined(DEBUG_AM_ATTACK_PRINT_IQ) || (DEBUG_AM_ATTACK_PRINT_IQ == 0))
    /* Clear the iq sample buffer to zero so it can be reused */
    memset(iq_buff, 0, IQ_SAMPLE_BUFF_SIZE_IN_WORDS*4);
#endif
}

static nadm_t attack_detection_get_final_nadm(nadm_t nadm_phase)
{
    static uint32_t score_skipped = 0;
    nadm_t nadm_final;
    nadm_t nadm_amp;

    while((score_skipped > 0) && !FIFO_IS_EMPTY(attack_detection_nadm_fifo))
    {
        FIFO_POP(attack_detection_nadm_fifo, nadm_amp);
        score_skipped--;
    }

    if(FIFO_IS_EMPTY(attack_detection_nadm_fifo))
    {
        nadm_amp = NADM_ATTACK_UNKNOWN;
        score_skipped++;
    }
    else
    {
        FIFO_POP(attack_detection_nadm_fifo, nadm_amp);
    }

    nadm_final = (nadm_phase > nadm_amp) ? nadm_phase : nadm_amp;

    return nadm_final;
}

#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
static void attack_detection_work_handler(fwk_work_t *work)
{
    attack_detection_request_t request;
    
    while(!FIFO_IS_EMPTY(attack_detection_request_fifo))
    {
        FIFO_POP(attack_detection_request_fifo, request);

        attack_detection_calculate_scores(request.buff_idx, request.n_steps, request.dft_threshold, request.dft_average);

        /* Mark the buffers free so NBU can re-use them*/
        PLATFORM_RemoteActiveReq();
        iq_buff_status[request.buff_idx] = IQ_BUFFER_STATUS_FREE;
        PLATFORM_RemoteActiveRel();
    }
}
#endif

static void attack_detection_mcmgr_callback(mcmgr_core_t coreNum, uint16_t event_data, void *context)
{
    /* Decode the 16-bit event word (see lcl_hadm_attack_detection.c for encoding):
     *  [7:0]   n_steps
     *  [9:8]   buff_idx
     *  [10]    role_idx  (0 = initiator, 1 = reflector/sniffer)
     *  [12:11] phy       (BLE_HADM_rttPhyMode_t)
     *  [15:13] reserved */
    uint8_t  n_steps   =  (uint8_t)(event_data & 0x00FFU);
    uint8_t  buff_idx  =  (uint8_t)((event_data >> 8U)  & 0x03U);
    uint8_t  role_idx  =  (uint8_t)((event_data >> 10U) & 0x01U);
    uint8_t  phy       =  (uint8_t)((event_data >> 11U) & 0x03U);
    uint16_t dft_threshold = s_dft_thresholds[phy][role_idx];
    uint16_t dft_average   = s_dft_averages[phy][role_idx];

#if defined(gPlatformHciUseWorkqueueRxProcessing_d) && (gPlatformHciUseWorkqueueRxProcessing_d == 1)
    if(!FIFO_IS_FULL(attack_detection_request_fifo))
    {
        attack_detection_request_t request;
        request.buff_idx       = buff_idx;
        request.n_steps        = n_steps;
        request.dft_threshold  = dft_threshold;
        request.dft_average    = dft_average;
        FIFO_PUSH(attack_detection_request_fifo, request);
    }
    WORKQ_Submit(&attack_detection_work);
#else
    attack_detection_calculate_scores(buff_idx, n_steps, dft_threshold, dft_average);
    iq_buff_status[buff_idx] = IQ_BUFFER_STATUS_FREE;
#endif
}

#endif /* defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0) */
