/**
 * @file lcl_hadm_utils.c
 *
 * This file implements some utility functions for HADM
 */
/*
 * Copyright 2024-2026 NXP
 * SPDX-License-Identifier: BSD-3-Clause
 */

/* === Includes ============================================================ */
#include "fsl_os_abstraction.h"
#include "EmbeddedTypes.h"
#include "tx_api.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_tpm.h"
#include "nxp_xcvr_lcl_ctrl.h"
#include "lcl_hadm_measurement.h"
#include "lcl_hadm_utils.h"
#include "lcl_xcvr_hal.h"
#include "math.h" /* for log() */
#include "fwk_platform_sensors.h"

/* === Types =============================================================== */

/* === Macros ============================================================== */

/* Size of a preallocted HAL result buffer. For now assuming that mode3/n_ap=4 is the largest step report */
#define HADM_HAL_BUFFER_SIZE (HADM_HAL_PKT_RAM_MAX_NB_STEPS_ENGAGED*BLE_HADM_STEP3_REPORT_SIZE(HADM_MAX_NB_ANTENNA_PATHS))

/* === Globals ============================================================= */
//uint32_t nvic_backup;

static BLE_HADM_SubeventConfig_t configBuffer[HADM_MAX_NB_HAL_CONFIG_BUFFERS];
static BLE_HADM_SubeventResultsData_t resultsDataBuffer[HADM_MAX_NB_SIMULT_RESULT_BUFFERS];
static uint8_t gpHadmHalResultBuffer[HADM_MAX_NB_SIMULT_RESULT_BUFFERS*HADM_SNIFFER_DEVICE_NB*HADM_HAL_BUFFER_SIZE];

/* Conversion LUT for 2x2: from permutation index to antenna index */
/* "A1 is assigned to 1:1, A2 is assigned to 1:2, A3 is assigned to 2:1 and A4 is assigned to 2:2" */
static const uint8_t hadm_ant_perm_to_idx[2][HADM_MAX_NB_ANTENNA_PATHS] =
{
  {0U,0U,1U,1U}, // Init
  {0U,1U,0U,1U}  // Refl
};

/*! Antenna permutation index: N_AP=4*/
static const uint8_t hadm_ant_perm_to_ap[24][HADM_MAX_NB_ANTENNA_PATHS] =
{
    {0U, 1U, 2U, 3U}, // AP1, AP2, AP3, AP4
    {1U, 0U, 2U, 3U}, // AP2, AP1, AP3, AP4
    {0U, 2U, 1U, 3U}, // AP1, AP3, AP2, AP4
    {2U, 0U, 1U, 3U}, // AP3, AP1, AP2, AP4
    {2U, 1U, 0U, 3U}, // AP3, AP2, AP1, AP4
    {1U, 2U, 0U, 3U}, // AP2, AP3, AP1, AP4
    {0U, 1U, 3U, 2U}, // AP1, AP2, AP4, AP3
    {1U, 0U, 3U, 2U}, // AP2, AP1, AP4, AP3
    {0U, 3U, 1U, 2U}, // AP1, AP4, AP2, AP3
    {3U, 0U, 1U, 2U}, // AP4, AP1, AP2, AP3
    {3U, 1U, 0U, 2U}, // AP4, AP2, AP1, AP3
    {1U, 3U, 0U, 2U}, // AP2, AP4, AP1, AP3
    {0U, 3U, 2U, 1U}, // AP1, AP4, AP3, AP2
    {3U, 0U, 2U, 1U}, // AP4, AP1, AP3, AP2
    {0U, 2U, 3U, 1U}, // AP1, AP3, AP4, AP2
    {2U, 0U, 3U, 1U}, // AP3, AP1, AP4, AP2
    {2U, 3U, 0U, 1U}, // AP3, AP4, AP1, AP2
    {3U, 2U, 0U, 1U}, // AP4, AP3, AP1, AP2
    {3U, 1U, 2U, 0U}, // AP4, AP2, AP3, AP1
    {1U, 3U, 2U, 0U}, // AP2, AP4, AP3, AP1
    {3U, 2U, 1U, 0U}, // AP4, AP3, AP2, AP1
    {2U, 3U, 1U, 0U}, // AP3, AP4, AP2, AP1
    {2U, 1U, 3U, 0U}, // AP3, AP2, AP4, AP1
    {1U, 2U, 3U, 0U}, // AP2, AP3, AP4, AP1
};

/* Precomputed merged LUT: hadm_ant_seq_2x2[role][perm_idx][ap]
 * = hadm_ant_perm_to_idx[role][hadm_ant_perm_to_ap[perm_idx][ap]]
 * Eliminates double indirection in lcl_hadm_utils_get_antenna_id_sequence()
 * for the 2:2 antenna configuration (HADM_ANT_CFG_IDX_7).
 * Size: 2 x 24 x 4 = 192 bytes (flash, read-only).
 */
static const uint8_t hadm_ant_seq_2x2[2U][24U][HADM_MAX_NB_ANTENNA_PATHS] =
{
    { /* role=INIT */
        {0U, 0U, 1U, 1U}, /* perm= 0: AP1,AP2,AP3,AP4 */
        {0U, 0U, 1U, 1U}, /* perm= 1: AP2,AP1,AP3,AP4 */
        {0U, 1U, 0U, 1U}, /* perm= 2: AP1,AP3,AP2,AP4 */
        {1U, 0U, 0U, 1U}, /* perm= 3: AP3,AP1,AP2,AP4 */
        {1U, 0U, 0U, 1U}, /* perm= 4: AP3,AP2,AP1,AP4 */
        {0U, 1U, 0U, 1U}, /* perm= 5: AP2,AP3,AP1,AP4 */
        {0U, 0U, 1U, 1U}, /* perm= 6: AP1,AP2,AP4,AP3 */
        {0U, 0U, 1U, 1U}, /* perm= 7: AP2,AP1,AP4,AP3 */
        {0U, 1U, 0U, 1U}, /* perm= 8: AP1,AP4,AP2,AP3 */
        {1U, 0U, 0U, 1U}, /* perm= 9: AP4,AP1,AP2,AP3 */
        {1U, 0U, 0U, 1U}, /* perm=10: AP4,AP2,AP1,AP3 */
        {0U, 1U, 0U, 1U}, /* perm=11: AP2,AP4,AP1,AP3 */
        {0U, 1U, 1U, 0U}, /* perm=12: AP1,AP4,AP3,AP2 */
        {1U, 0U, 1U, 0U}, /* perm=13: AP4,AP1,AP3,AP2 */
        {0U, 1U, 1U, 0U}, /* perm=14: AP1,AP3,AP4,AP2 */
        {1U, 0U, 1U, 0U}, /* perm=15: AP3,AP1,AP4,AP2 */
        {1U, 1U, 0U, 0U}, /* perm=16: AP3,AP4,AP1,AP2 */
        {1U, 1U, 0U, 0U}, /* perm=17: AP4,AP3,AP1,AP2 */
        {1U, 0U, 1U, 0U}, /* perm=18: AP4,AP2,AP3,AP1 */
        {0U, 1U, 1U, 0U}, /* perm=19: AP2,AP4,AP3,AP1 */
        {1U, 1U, 0U, 0U}, /* perm=20: AP4,AP3,AP2,AP1 */
        {1U, 1U, 0U, 0U}, /* perm=21: AP3,AP4,AP2,AP1 */
        {1U, 0U, 1U, 0U}, /* perm=22: AP3,AP2,AP4,AP1 */
        {0U, 1U, 1U, 0U}  /* perm=23: AP2,AP3,AP4,AP1 */
    },
    { /* role=REFL */
        {0U, 1U, 0U, 1U}, /* perm= 0: AP1,AP2,AP3,AP4 */
        {1U, 0U, 0U, 1U}, /* perm= 1: AP2,AP1,AP3,AP4 */
        {0U, 0U, 1U, 1U}, /* perm= 2: AP1,AP3,AP2,AP4 */
        {0U, 0U, 1U, 1U}, /* perm= 3: AP3,AP1,AP2,AP4 */
        {0U, 1U, 0U, 1U}, /* perm= 4: AP3,AP2,AP1,AP4 */
        {1U, 0U, 0U, 1U}, /* perm= 5: AP2,AP3,AP1,AP4 */
        {0U, 1U, 1U, 0U}, /* perm= 6: AP1,AP2,AP4,AP3 */
        {1U, 0U, 1U, 0U}, /* perm= 7: AP2,AP1,AP4,AP3 */
        {0U, 1U, 1U, 0U}, /* perm= 8: AP1,AP4,AP2,AP3 */
        {1U, 0U, 1U, 0U}, /* perm= 9: AP4,AP1,AP2,AP3 */
        {1U, 1U, 0U, 0U}, /* perm=10: AP4,AP2,AP1,AP3 */
        {1U, 1U, 0U, 0U}, /* perm=11: AP2,AP4,AP1,AP3 */
        {0U, 1U, 0U, 1U}, /* perm=12: AP1,AP4,AP3,AP2 */
        {1U, 0U, 0U, 1U}, /* perm=13: AP4,AP1,AP3,AP2 */
        {0U, 0U, 1U, 1U}, /* perm=14: AP1,AP3,AP4,AP2 */
        {0U, 0U, 1U, 1U}, /* perm=15: AP3,AP1,AP4,AP2 */
        {0U, 1U, 0U, 1U}, /* perm=16: AP3,AP4,AP1,AP2 */
        {1U, 0U, 0U, 1U}, /* perm=17: AP4,AP3,AP1,AP2 */
        {1U, 1U, 0U, 0U}, /* perm=18: AP4,AP2,AP3,AP1 */
        {1U, 1U, 0U, 0U}, /* perm=19: AP2,AP4,AP3,AP1 */
        {1U, 0U, 1U, 0U}, /* perm=20: AP4,AP3,AP2,AP1 */
        {0U, 1U, 1U, 0U}, /* perm=21: AP3,AP4,AP2,AP1 */
        {0U, 1U, 1U, 0U}, /* perm=22: AP3,AP2,AP4,AP1 */
        {1U, 0U, 1U, 0U}  /* perm=23: AP2,AP3,AP4,AP1 */
    }
};

static const int16_t hadm_rxtx_fine_latency[HADM_RTT_PHY_MAX] =
{
    HADM_RXTX_FINE_LATENCY_1MBPS_HNS,
    HADM_RXTX_FINE_LATENCY_2MBPS_HNS,
    HADM_RXTX_FINE_LATENCY_2MBPS_2BT_HNS,
};

#if !defined(SUPPORT_HW_RX_PHASE_COMPENSATION)
static int32_t pct_sin_phase_offset[HADM_MAX_NB_ANTENNAS][HADM_MAX_CHANNELS];
static int32_t pct_cos_phase_offset[HADM_MAX_NB_ANTENNAS][HADM_MAX_CHANNELS];
#endif
/* === Externals =========================================================== */

/* === Prototypes ========================================================== */

/* === Implementation ====================================================== */

void lcl_hadm_utils_init_buffers(void)
{
    /* Initialise HAL config & results buffer */
    for (uint32_t i=0U; i < HADM_MAX_NB_HAL_CONFIG_BUFFERS; i++)
    {
        configBuffer[i].configBufferUsed = 0;
    }
    for (uint32_t i=0U; i < HADM_MAX_NB_SIMULT_RESULT_BUFFERS; i++)
    {
        resultsDataBuffer[i].resultBufferUsed = 0;
        resultsDataBuffer[i].resultBuffer = &gpHadmHalResultBuffer[(uint32_t)i*HADM_SNIFFER_DEVICE_NB*HADM_HAL_BUFFER_SIZE];
        resultsDataBuffer[i].resultBuffer2 = &gpHadmHalResultBuffer[((uint32_t)i*HADM_SNIFFER_DEVICE_NB+1U)*HADM_HAL_BUFFER_SIZE];
        resultsDataBuffer[i].resultBufferSize = HADM_HAL_BUFFER_SIZE;
    }
}

/* Allocate one HAL config buffer */
BLE_HADM_SubeventConfig_t *lcl_hadm_utils_get_config_buffer(void)
{
    BLE_HADM_SubeventConfig_t *config_p = NULL;
    
    for (uint32_t i=0U; i < HADM_MAX_NB_HAL_CONFIG_BUFFERS; i++)
    {
        if (configBuffer[i].configBufferUsed == 0U)
        {
            config_p = &configBuffer[i];
            config_p->configBufferUsed = 1;
            config_p->stepsNb = 0;
            config_p->role = HADM_ROLE_INVALID;
            break;
        }
    }
    return config_p;
}

/* Free HAL config buffer(s) belonging to connIdx */
void lcl_hadm_utils_free_config_buffer(uint8_t connIdx)
{
    for (uint32_t i=0U; i < HADM_MAX_NB_HAL_CONFIG_BUFFERS; i++)
    {
        if ((configBuffer[i].configBufferUsed == 1U) && (configBuffer[i].connIdx == connIdx))
        {
            configBuffer[i].configBufferUsed = 0;
        }
    }
}

/* Allocate one HAL result buffer */
BLE_HADM_SubeventResultsData_t *lcl_hadm_utils_get_result_buffer(void)
{
    BLE_HADM_SubeventResultsData_t *result_p = NULL;
    
    for (uint32_t i=0U; i < HADM_MAX_NB_SIMULT_RESULT_BUFFERS; i++)
    {
        if (resultsDataBuffer[i].resultBufferUsed == 0U)
        {
            result_p = &resultsDataBuffer[i];
            result_p->resultBufferUsed = 1;
            result_p->debugBuffer = NULL;
            result_p->debugBufferSize = 0;
            result_p->nbStepsCollected = 0;
            result_p->firstStepCollected = 0;

            /* Do some inits */
            result_p->referencePwrLevel = HADM_INVALID_REFERENCE_POWER_LEVEL;
            result_p->referencePwrLevel2 = HADM_INVALID_REFERENCE_POWER_LEVEL;
            result_p->frequencyCompensation = (int16)0xC000;
            result_p->syncDelayUs = 0;
            break;
        }
    }
    return result_p;
}

/* Free HAL config buffer(s) belonging to connIdx */
void lcl_hadm_utils_free_result_buffer(uint8_t connIdx)
{
    for (uint32_t i=0U; i < HADM_MAX_NB_SIMULT_RESULT_BUFFERS; i++)
    {
        if ((resultsDataBuffer[i].resultBufferUsed == 1U) && (resultsDataBuffer[i].connIdx == connIdx))
        {
            resultsDataBuffer[i].resultBufferUsed = 0U;
        }
    }
}

#ifdef HADM_PLL_CAL_INTERPOLATION
uint16_t lcl_hadm_get_hpm_cal_interpolation(uint8_t chan, uint16_t ref_cal)
{ 
    uint32_t temp_cal;
    /* This array contains Fref^3 / freq^3 for all HADM channels 0..78, stored in fixed-point Q7 format */
    /* with Fref = 2442 MHz (channel 40) */
    static const uint8_t hpm_interp_fact[HADM_MAX_CHANNELS] = 
    {
         135, 134, 134, 134, 134, 134, 133, 133, 133, 133, 133, 133, 133, 132, 132, 132, 132, 132, 132, 131, 131, 131, 131, 131, 131, 130, 130, 130, 130, 
         130, 130, 129, 129, 129, 129, 129, 129, 128, 128, 128, 128, 128, 128, 128, 127, 127, 127, 127, 127, 127, 126, 126, 126, 126, 126, 126, 126, 125, 
         125, 125, 125, 125, 125, 124, 124, 124, 124, 124, 124, 124, 123, 123, 123, 123, 123, 123, 123, 122, 122
    };
    temp_cal = (uint32_t)hpm_interp_fact[chan];
    temp_cal = (temp_cal * ref_cal) >> 7U; /* compensate for Q7 format */

    return (uint16_t)temp_cal;
}
#endif

/* Compute RTT latency for a given temperature.
 * Characterization has shown that the delay can be approximated as a polynomial of degree 2.
 * Curve is positioned on Y axis (hence the -1) so that there's no delay at 25 degrees C which is the recommended
 * temperature to perform zero distance calibration.
 * This will also guarantee normal behavior at 25 degrees C if the host does not transmit temperature information (hcibb).
 * For 1MBPS: delay (half ns) = 0.0014x^2 + 0.15x
 * For 2MBPS: delay (half ns) = 0.0016x^2 + 0.1462x
 * Fixed point conversions:
 *      0.0014 => 22.9*2^14
 *      0.0016 => 26.2*2^14
 *      0.15 => 2457.6*2^14
 *      0.1462 => 2395.3*2^14
 * Return: half ns unit
 */
#define HADM_RTT_SCALE_FACTOR      (0x4000)     /* (1<<14) */
#define HADM_RTT_SCALE_FACTOR_HALF (HADM_RTT_SCALE_FACTOR / 2)
#define HADM_RTT_SCALE_FACTOR_4    (0x10)       /* (1<<(5-1)) */
#define HADM_CALC_RTT_TEMP_DELAY_1MBPS(_TEMP) ((((23 * (_TEMP) + 2457) * (_TEMP)) / HADM_RTT_SCALE_FACTOR))
#define HADM_CALC_RTT_TEMP_DELAY_2MBPS(_TEMP) ((((26 * (_TEMP) + 2395) * (_TEMP)) / HADM_RTT_SCALE_FACTOR))

void lcl_hadm_utils_calc_rtt_temperature_delay(int32_t temperature, hadm_device_t *hadm_device_p)
{
    hadm_device_p->rtt_temperature_comp_hns[HADM_RTT_PHY_1MBPS] = HADM_CALC_RTT_TEMP_DELAY_1MBPS(temperature);
    hadm_device_p->rtt_temperature_comp_hns[HADM_RTT_PHY_2MBPS] = HADM_CALC_RTT_TEMP_DELAY_2MBPS(temperature);
    /* It is assumed that 2MBPS BT2.0 modulation has the same delay as 2MBPS BT0.5 */
    hadm_device_p->rtt_temperature_comp_hns[HADM_RTT_PHY_2MBPS_2BT] = hadm_device_p->rtt_temperature_comp_hns[HADM_RTT_PHY_2MBPS];
}

/* Compute device-specific constant contributions to RTT delay */
void lcl_hadm_utils_calc_rtt_static_delay(hadm_device_t *hadm_device_p)
{
    int32_t static_delay_hns;

    /* 1Mbps*/
    /* RCCal delay in hns = -0.774*(rccal-17) ns * 2 (0.774 in fixed point s14 = 12681) */
    static_delay_hns = (((int32_t)hadm_device_p->rtt_static_comp.rttRCcal - HADM_RCCAL_CENTER) * (-12681)) / HADM_RTT_SCALE_FACTOR_HALF;

    /* CBPF attenuation delay in ns = 14.86(a-6.5). Since a is stored *100 => in hns = 2*14.86(a-6.5)/100. (14.86 in fixed point s5 = 475) */
    hadm_device_p->rtt_static_comp_hns[HADM_RTT_PHY_1MBPS] = static_delay_hns +
       ((((int32_t)hadm_device_p->rtt_static_comp.rttCbpfAtt[HADM_RTT_PHY_1MBPS] - HADM_CBPF_ATTEN_CENTER_1MBPS) * 475) / (100*HADM_RTT_SCALE_FACTOR_4));

    /* 2Mbps*/
    /* RCCal delay in hns = -0.339*(rccal-17) ns * 2 (0.339 in fixed point s14 = 5554) */
    static_delay_hns = (((int32_t)hadm_device_p->rtt_static_comp.rttRCcal - HADM_RCCAL_CENTER) * (-5554)) / HADM_RTT_SCALE_FACTOR_HALF;

    /* CBPF attenuation delay in ns = 16.015(a-9). Since a is stored *100 => in hns = 2*16.015(a-9)/100. (16.015 in fixed point s5 = 512) */
    hadm_device_p->rtt_static_comp_hns[HADM_RTT_PHY_2MBPS] = static_delay_hns +
       ((((int32_t)hadm_device_p->rtt_static_comp.rttCbpfAtt[HADM_RTT_PHY_2MBPS] - HADM_CBPF_ATTEN_CENTER_2MBPS) * 512) / (100*HADM_RTT_SCALE_FACTOR_4));

    /* 2Mbps BT2 uses sames compensation as BT0.5 */
    hadm_device_p->rtt_static_comp_hns[HADM_RTT_PHY_2MBPS_2BT] = hadm_device_p->rtt_static_comp_hns[HADM_RTT_PHY_2MBPS];
}

/* Compute latency that has to be removed from ToA-ToD values (resp. substracted from ToD-ToA) :
 *      - nominal offset
 *      - HW contribution (HW TPM triggers vs 1st preamble bit reference)
 * Return: half ns unit
 */
void lcl_hadm_utils_calc_ts_delay(hadm_meas_t *hadm_meas_p, hadm_device_t *hadm_device_p)
{
    const BLE_HADM_SubeventConfig_t *hadm_config_p = hadm_meas_p->config_p;
    uint32_t ts_nominal_delay;
    int32_t ts_hw_delay;
    uint16_t aa_match_dur;

    assert(hadm_config_p->rttPhy < HADM_RTT_PHY_MAX);

    /* When reporting round-trip time to the Host, each device excludes nominal known time offsets from the reported time. This time is equivalent to the time period
     * between the reception and transmission of the center of the CS_SYNC fields, T_SY_CENTER_DELTA */
    if (hadm_meas_p->config_p->rttMode == HADM_STEP_MODE3)
    {
        /* T_SY_CENTER_DELTA = TSY + TRD + 2 x TGD + 2 x (TSW + TPM ) x NAP + (TSW + TPM ) + TIP2 if *no* physical transmission is present in the reflector to initiator transmission extension slot. */
        ts_nominal_delay = (uint32_t)HADM_T_SY(hadm_config_p->rttPhy) + HADM_T_RD + (2U * HADM_T_GD)
                           + 2U * (((uint32_t)hadm_config_p->T_PM_Time + (uint32_t)hadm_config_p->T_SW_Time) * hadm_meas_p->n_ap)
                           + ((uint32_t)hadm_config_p->T_PM_Time + (uint32_t)hadm_config_p->T_SW_Time) + (uint32_t)hadm_config_p->T_IP2_Time;
        
        hadm_meas_p->ts_extra_delay_hns = ((uint32_t)hadm_meas_p->config_p->T_PM_Time + (uint32_t)hadm_meas_p->config_p->T_SW_Time) * 2000U;
    }
    else
    {
        /* T_SY_CENTER_DELTA = TSY + TRD + TIP1 */
        ts_nominal_delay = (uint32_t)HADM_T_SY(hadm_config_p->rttPhy) + (uint32_t)HADM_T_RD + (uint32_t)hadm_config_p->T_IP1_Time;
        hadm_meas_p->ts_extra_delay_hns = 0;
    }
    /* Take payload into account */
    ts_nominal_delay += (((uint32_t)rtt_type_2_payload_size[hadm_config_p->rttTypes] * 32U) >> (uint8_t)HADM_SYNC_PHY_TO_RATE(hadm_config_p->rttPhy));
    
    /* Convert us to half ns */
    ts_nominal_delay *= 2000U;

    /* Coarse HW contribution:
     * TX: elapsed time between tx_dig_en (TPM trigger on TX) and 1st bit over the air
     * RX: elapsed time between last bit of AA and aa_match_to_ll (TPM trigger on RX) + duration of preamble and AA
     */
    aa_match_dur = HADM_1ST_BIT_TO_AA_MATCH_DURATION_US(hadm_config_p->rttPhy);
    ts_hw_delay = (int32_t)HADM_TX_LATENCY_NS + (int32_t)aa_match_dur * (int32_t)1000;
    /* Convert to half ns */
    ts_hw_delay *= 2;

    /* Add per-device static compensation */
    ts_hw_delay += hadm_device_p->rtt_static_comp_hns[hadm_config_p->rttPhy];

    /* Finer HW compensation based on characterization (EVK boards) */
    ts_hw_delay += (int32_t)hadm_rxtx_fine_latency[hadm_config_p->rttPhy]; 

    /* Perform fine tuning correction (only in normal operation, skipped during distance calibration) */
    if (hadm_config_p->distanceCalMode == HADM_DIST_CAL_MODE_DISABLED)
    {
        ts_hw_delay += hadm_device_p->zero_distance_comp.rttFineTuningHns[hadm_config_p->rttPhy];
    }

    /* Latency due to temperature */
    if (hadm_config_p->distanceCalMode == HADM_DIST_CAL_MODE_DISABLED)
    {
        ts_hw_delay += hadm_device_p->rtt_temperature_comp_hns[hadm_config_p->rttPhy];
    }

    if (hadm_config_p->role == HADM_ROLE_REFLECTOR)
    {
        hadm_meas_p->ts_hw_delay_hns = (uint32_t)(-ts_hw_delay);
    }
    else
    {
        hadm_meas_p->ts_hw_delay_hns = (uint32_t)ts_hw_delay;
    }

    hadm_meas_p->ts_nominal_delay_hns = ts_nominal_delay;
    assert(hadm_meas_p->ts_nominal_delay_hns + hadm_meas_p->ts_hw_delay_hns > 0);
}

void lcl_hadm_enable_lcl_interrupts(void)
{
    NVIC_ClearPendingIRQ(RSM_INT_IRQn);
    (void)EnableIRQ(RSM_INT_IRQn);
    NVIC_SetPriority(RSM_INT_IRQn, 1);
}

#ifdef HADM_ENABLE_PER_STEP_HIPRIO_IRQ
/* Set an interrupt at the begining of each step (TX for initiator, RX for reflector) */
void lcl_hadm_enable_interrupts_for_subevent(bool trig_on_tx)
{
    NVIC_ClearPendingIRQ(BRF_INT_IRQn);
    (void)EnableIRQ(BRF_INT_IRQn);
    NVIC_SetPriority(BRF_INT_IRQn, 0);
    XCVR_TSM->CTRL |= XCVR_TSM_CTRL_TSM_IRQ0_EN_MASK;
    if (trig_on_tx)
    {
        XCVR_TSM->TIMING03 &= ~(XCVR_TSM_TIMING03_IRQ0_START_TRIG_TX_HI_MASK | XCVR_TSM_TIMING03_IRQ0_START_TRIG_TX_LO_MASK);
        XCVR_TSM->TIMING03 |= XCVR_TSM_TIMING03_IRQ0_START_TRIG_TX_HI(26) | XCVR_TSM_TIMING03_IRQ0_START_TRIG_TX_LO(27);
    }
    else
    {
        XCVR_TSM->TIMING03 &= ~(XCVR_TSM_TIMING03_IRQ0_START_TRIG_RX_HI_MASK | XCVR_TSM_TIMING03_IRQ0_START_TRIG_RX_LO_MASK);
        XCVR_TSM->TIMING03 |= XCVR_TSM_TIMING03_IRQ0_START_TRIG_RX_HI(26) | XCVR_TSM_TIMING03_IRQ0_START_TRIG_RX_LO(27);
    }
}

void lcl_hadm_restore_interrupts_for_subevent(void)
{
    (void)DisableIRQ(BRF_INT_IRQn);
    XCVR_TSM->CTRL &= ~XCVR_TSM_CTRL_TSM_IRQ0_EN_MASK;
    XCVR_TSM->TIMING03 |= (XCVR_TSM_TIMING03_IRQ0_START_TRIG_TX_HI_MASK | XCVR_TSM_TIMING03_IRQ0_START_TRIG_TX_LO_MASK |
                           XCVR_TSM_TIMING03_IRQ0_START_TRIG_RX_HI_MASK | XCVR_TSM_TIMING03_IRQ0_START_TRIG_RX_LO_MASK);
}
#endif /* HADM_ENABLE_PER_STEP_HIPRIO_IRQ */

#ifdef HADM_CFO_COMP_PER_STEP_VIA_FOM
/* Program FOM register values with a CFO already expressed in XCVR HW units (~0.9536 Hz/LSB).
 * Use when the caller precomputed cfo_hw via LCL_HAL_COMPUTE_FULL_STEP_CFO_HW().
 * Those values do not have to be reset after use since they are not relevant
 * without a FOM trigger (cleared via LCL_HAL_DISABLE_FO_ENTRY).
 * Return 0/1 for success/error correspondingly.
 */
uint8_t lcl_hadm_apply_cfo_hw_per_step(int32_t cfo_hw)
{
    /* Range check:
     * PLL_NUMERATOR_OFFSET is a 19-bit signed field: max magnitude is 2^18-1 = 262143. */
    if ((cfo_hw > 262143) || (cfo_hw < -262143))
    {
        return 1U;
    }
    /* 1 Mbps PHY */
    XCVR_MISC->IPS_FO_DRS0_DATA[HADM_FO_ENTRY] = XCVR_PLL_DIG_PLL_OFFSET_CTRL_PLL_NUMERATOR_OFFSET(cfo_hw);
    /* 2 Mbps PHY */
    XCVR_MISC->IPS_FO_DRS1_DATA[HADM_FO_ENTRY] = XCVR_PLL_DIG_PLL_OFFSET_CTRL_PLL_NUMERATOR_OFFSET(cfo_hw);

    return 0U;
}
#endif /* HADM_CFO_COMP_PER_STEP_VIA_FOM */

#if 0 /* not used anymore */
/* Disable all interrupts for NVIC except RSM IRQ and global interrupt enable */
/* Note that TPM used for ToF does not need need IRQ */
void lcl_hadm_disable_interrupts(void)
{
    OSA_DisableIRQGlobal();
    nvic_backup = NVIC->ICER[0];
    NVIC->ICER[0] = 0xffffffff; // disable all interrupts
}

void lcl_hadm_restore_interrupts(void)
{
    NVIC->ISER[0] = nvic_backup;
    OSA_EnableIRQGlobal();
}

void lcl_hadm_init_tpms(void)
{
    tpm_config_t tpmInfo;
    TPM_GetDefaultConfig(&tpmInfo);
    
    TPM_Init(HADM_TPM, &tpmInfo);
    TPM_SetupOutputCompare(HADM_TPM, HADM_TPM_TIMER_CHANNEL, kTPM_NoOutputSignal, HADM_TPM_MODULO); // software compare
    HADM_TPM->CONTROLS[HADM_TPM_TIMER_CHANNEL].CnV = HADM_TPM_MODULO;
    TPM_SetTimerPeriod(HADM_TPM, HADM_TPM_MODULO);
}

void lcl_hadm_start_tpms(void)
{    
    HADM_TPM->CNT = 0;
    TPM_ClearStatusFlags(HADM_TPM, (1<<HADM_TPM_TIMER_CHANNEL));
    TPM_StartTimer(HADM_TPM, kTPM_SystemClock);
}

void lcl_hadm_stop_tpms(void)
{
    TPM_StopTimer(HADM_TPM);
}

void lcl_hadm_tpm_timer_start(uint16_t delay_us)
{
    TPM_SetupOutputCompare(HADM_TPM, HADM_TPM_TIMER_CHANNEL, kTPM_NoOutputSignal, (delay_us << 5) & HADM_TPM_MODULO); // software compare
    TPM_EnableInterrupts(HADM_TPM, (uint32_t)(1U << HADM_TPM_TIMER_CHANNEL)); // enable interrupt for timer channel
    TPM_ClearStatusFlags(HADM_TPM, 1<<HADM_TPM_TIMER_CHANNEL);
    NVIC_ClearPendingIRQ(TPM2_INT_IRQn);
}

void lcl_hadm_tpm_timer_stop(void)
{
    TPM_DisableInterrupts(HADM_TPM, (uint32_t)(1U << HADM_TPM_TIMER_CHANNEL)); // enable interrupt for timer channel
    /* disable channel, no SDK API to do that... */
    HADM_TPM->CONTROLS[HADM_TPM_TIMER_CHANNEL].CnSC &= ~(TPM_CnSC_MSA_MASK | TPM_CnSC_MSB_MASK | TPM_CnSC_ELSA_MASK | TPM_CnSC_ELSB_MASK);
}
#endif

void lcl_hadm_utils_compute_iq_buff_size(const BLE_HADM_SubeventConfig_t *hadm_config_p, hadm_meas_t *hadm_meas_p, uint32_t sample_rate)
{
    uint32_t nb_samples_per_pm;

    if (hadm_meas_p->iq_avg_win > 0U)
    {
        assert((hadm_meas_p->iq_capture_win * sample_rate) >= (1 << hadm_meas_p->iq_avg_win));
        assert(((hadm_meas_p->iq_capture_win * sample_rate) &  ((1 << hadm_meas_p->iq_avg_win) - 1)) == 0);
        assert((hadm_meas_p->iq_capture_win * sample_rate) >= (1 << hadm_meas_p->iq_avg_win));
        assert(((hadm_meas_p->iq_capture_win * sample_rate) &  ((1 << hadm_meas_p->iq_avg_win) - 1)) == 0);
    }

    nb_samples_per_pm = HADM_NUM_IQ_PER_US((uint32_t)hadm_meas_p->iq_capture_win, HADM_SYNC_PHY_TO_RATE(hadm_config_p->rttPhy), hadm_meas_p->iq_avg_win);
    if (hadm_config_p->role == HADM_ROLE_INITIATOR)
    {
        hadm_meas_p->iq_buff_size_mode0 = (uint16_t)(nb_samples_per_pm * hadm_config_p->mode0Nb);
    }
    else
    {
       hadm_meas_p->iq_buff_size_mode0 = 0;
    }
    hadm_meas_p->iq_buff_size = (uint16_t)(nb_samples_per_pm * ((uint32_t)hadm_meas_p->n_ap + 1U) * (hadm_config_p->stepsNb - hadm_config_p->mode0Nb));
}

/* Compute HADM step duration in us for all modes */
void lcl_hadm_utils_compute_step_duration(const BLE_HADM_SubeventConfig_t *hadm_config_p, uint32_t n_ap, uint16_t *mode_dur)
{
    mode_dur[0U] = (uint16_t)((uint32_t)hadm_config_p->T_FCS_Time + (uint32_t)2U*(uint32_t)HADM_T_SY(hadm_config_p->rttPhy) + (uint32_t)2U*(uint32_t)HADM_T_RD + (uint32_t)hadm_config_p->T_IP1_Time + (uint32_t)HADM_T_FM + (uint32_t)HADM_T_GD); /* T_FCS + 2*T_SY + 2*T_RD + T_IP1 + T_GD + T_FM */
    /* not used */
    mode_dur[1U] = 0;
    mode_dur[2U] = 0;
    mode_dur[3U] = 0;
}

void lcl_hadm_utils_init_ant_config(hadm_meas_t *hadm_meas_p)
{
    /* Effective local role (INITIATOR or REFLECTOR). For a sniffer it is selected by snifferAntSwitchCfgMode. */
    uint8_t role = (uint8_t)hadm_meas_p->antSwitchRole;
    uint8_t configIdx = (uint8_t)hadm_meas_p->config_p->toneAntennaConfigIdx;

    /* Derive num_ant, n_ap and ant_config_type from role and antenna config index.
     * num_ant: number of physical antennas involved in the measurement.
     * n_ap: number of antenna paths (IQ samples collected per step).
     * ant_config_type: cached classification used in the per-step hot path to
     *                  avoid repeated config_p dereferences and bitmask checks.
     *
     * ACI table (from BLE CS spec):
     * ACI  N_AP  Num ant Init  Num ant Refl  Config
     *  0    1        1             1           1:1  (no antenna switching)
     *  1    2        2             1           2:1
     *  2    3        3             1           3:1
     *  3    4        4             1           4:1
     *  4    2        1             2           1:2
     *  5    3        1             3           1:3
     *  6    4        1             4           1:4
     *  7    4        2             2           2:2
     *
     * For ACI 0: special case, single path, no antenna switching.
     * For ACI 7: special case, fixed 2:2 configuration.
     * For ACI 1..3 (Init): N_AP = num_ant = ACI + 1  (N:1 configs)
     * For ACI 4..6 (Init): num_ant = 1, N_AP = ACI - 2  (1:N configs)
     * For ACI 1..3 (Refl): num_ant = 1, N_AP = ACI + 1  (1:N configs)
     * For ACI 4..6 (Refl): N_AP = num_ant = ACI - 2  (N:1 configs) */
    if (configIdx == (uint8_t)HADM_ANT_CFG_IDX_0)
    {
        /* ACI 0: 1:1, single antenna path, no switching */
        hadm_meas_p->num_ant = 1U;
        hadm_meas_p->n_ap = 1U;
        hadm_meas_p->ant_config_type = HADM_ANT_CFG_TYPE_SINGLE;
    }
    else if (configIdx == (uint8_t)HADM_ANT_CFG_IDX_7)
    {
        /* ACI 7: 2:2, fixed 2 antennas each side, 4 antenna paths */
        hadm_meas_p->num_ant = 2U;
        hadm_meas_p->n_ap = 4U;
        hadm_meas_p->ant_config_type = HADM_ANT_CFG_TYPE_2X2;
    }
    else if (configIdx <= (uint8_t)HADM_ANT_CFG_IDX_3)
    {
        /* ACI 1..3: N:1 configs, n_ap = ACI + 1
         * Init has N antennas (N:1), Refl has 1 antenna (1:N) */
        hadm_meas_p->n_ap = configIdx + 1U;
        if (role == (uint8_t)HADM_ROLE_INITIATOR)
        {
            hadm_meas_p->num_ant = configIdx + 1U;
            hadm_meas_p->ant_config_type = HADM_ANT_CFG_TYPE_MULTI;
        }
        else
        {
            hadm_meas_p->num_ant = 1U;
            hadm_meas_p->ant_config_type = HADM_ANT_CFG_TYPE_SINGLE;
        }
    }
    else
    {
        /* ACI 4..6: 1:N configs, n_ap = ACI - 2
         * Init has 1 antenna (1:N), Refl has N antennas (N:1) */
        hadm_meas_p->n_ap = configIdx - 2U;
        if (role == (uint8_t)HADM_ROLE_INITIATOR)
        {
            hadm_meas_p->num_ant = 1U;
            hadm_meas_p->ant_config_type = HADM_ANT_CFG_TYPE_SINGLE;
        }
        else
        {
            hadm_meas_p->num_ant = configIdx - 2U;
            hadm_meas_p->ant_config_type = HADM_ANT_CFG_TYPE_MULTI;
        }
    }

    /* Sniffer fallback to a single antenna (A1 on every antenna path):
     *  - NO_SWITCH requested, or
     *  - this board does not have enough antennas for the requested initiator/reflector pattern.
     * n_ap is left unchanged: the sniffer always reports the same number of antenna paths as the monitored link. */
    if (hadm_meas_p->config_p->role == HADM_ROLE_SNIFFER)
    {
        if ((hadm_device.snifferAntSwitchCfgMode == HADM_SNIFFER_ANTSW_NO_SWITCH) ||
            (hadm_meas_p->num_ant > hadm_meas_p->num_ant_supported))
        {
            hadm_meas_p->num_ant = 1U;
            hadm_meas_p->ant_config_type = HADM_ANT_CFG_TYPE_SINGLE;
        }
    }
}

/* Setup XCVR with antenna path to RF switch GPIO CTRL mapping (LCL LUT indexed by AP).
   Also calculate a mapping value allowing to rapidly convert an antenna index to its corresponding LUT index in LCL_GPIO_CTRL0.
   ant_index_2_LUT_index with 0x7654xxxx is for futur WA on KW43.
            ANT7    ANT6    ANT5    ANT4    ANT3    ANT2    ANT1    ANT0
    bit     31..28  27..24  23..20  19..16  15..12  11..8   7..4    3..0
    index > 7       6       5       4       3       2       1       0       direct map
            7       6       5       4       0       0       2       0       Initiator ACI7
            7       6       5       4       0       0       1       0       Reflector ACI7
*/
void lcl_hadm_utils_configure_antenna_switching(hadm_meas_t *hadm_meas_p, bool ena_antsw_pa_ramping)
{
    xcvrLclStatus_t status;
#if defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN >= 475)
    uint8_t ant_gpio[8];  /* LUT 0..7 */
#else
    uint8_t ant_gpio[HADM_MAX_NB_ANTENNA_PATHS];
#endif
    /*
     * The HW is using antenna path index, not the antenna index to access the GPIO "LUT" table.
     * This is the reason why we have to perform AP=>A(ntenna) mapping as part of this GPIO LUT programming, with the consequence that not all antenna
     * may be represented in this LUT (limiting CS_Sync_antenna switching), and the need to swap GPIO order based on the role in 2x2 case.
     *
     * If 1:N
     *   AP1 => 1:1
     *   AP2 => 1:2
     *   AP3 => 1:3
     *   AP4 => 1:4
     * Initiator LUT is A1,A1,A1,A1
     * Reflector LUT is A1,A2,A3,A4
     *
     * If N:1
     *   AP1 => 1:1
     *   AP2 => 2:1
     *   AP3 => 3:1
     *   AP4 => 4:1
     * Initiator LUT is A1,A2,A3,A4
     * Reflector LUT is A1,A1,A1,A1
     *
     * If 2:2
     *   AP1 => 1:1
     *   AP2 => 1:2
     *   AP3 => 2:1
     *   AP4 => 2:2
     * Initiator LUT is A1,A1,A2,A2
     * Reflector LUT is A1,A2,A1,A2
     *
     */

#if defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN >= 475)
    /* Work-around: always provide hadm_device.ant2gpio[0..3] to LUT 4..7 */
    (void)memcpy(&ant_gpio[4], hadm_device.ant2gpio, 4U);
#endif

    if ((hadm_meas_p->ant_config_type == HADM_ANT_CFG_TYPE_SINGLE) && (hadm_meas_p->n_ap != 1U))
    {
        /* Single antenna config with more than one antenna path requires all LUT to point at A1 */
        uint8_t default_antenna_idx = 0U; /* index of default antenna for 1:1 (A1) */
        ant_gpio[0] = hadm_device.ant2gpio[default_antenna_idx];
        ant_gpio[1] = hadm_device.ant2gpio[default_antenna_idx];
        ant_gpio[2] = hadm_device.ant2gpio[default_antenna_idx];
        ant_gpio[3] = hadm_device.ant2gpio[default_antenna_idx];

        hadm_meas_p->ant_index_2_LUT_index = 0x76540000U;     /* only default antenna is available */
    }
    else
    if (hadm_meas_p->ant_config_type == HADM_ANT_CFG_TYPE_2X2)
    {
        uint8_t role = (uint8_t)hadm_meas_p->antSwitchRole;
        ant_gpio[0] = hadm_device.ant2gpio[hadm_ant_perm_to_idx[role][0]];
        ant_gpio[1] = hadm_device.ant2gpio[hadm_ant_perm_to_idx[role][1]];
        ant_gpio[2] = hadm_device.ant2gpio[hadm_ant_perm_to_idx[role][2]];
        ant_gpio[3] = hadm_device.ant2gpio[hadm_ant_perm_to_idx[role][3]];

        hadm_meas_p->ant_index_2_LUT_index = (role == 0U) ? 0x76540020U : 0x76540010U;  /* only 2 antennas of tone are available */
    }
    else /* direct map btw antenna path and antenna index */
    {
        (void)memcpy(&ant_gpio[0], hadm_device.ant2gpio, 4U);

        hadm_meas_p->ant_index_2_LUT_index = 0x76543210U;   /* all antennas available for direct mapping */
    }

    status = XCVR_LCL_ConfigLclBlock(&hadm_meas_p->rsm_config, (XCVR_RSM_T_CAPTURE_SEL_T)hadm_meas_p->config_p->T_PM_Time, ant_gpio, ena_antsw_pa_ramping);
    assert(status == gXcvrLclStatusSuccess);
    (void)status;
}

uint8_t lcl_hadm_utils_get_CS_SYNC_antenna(hadm_meas_t *hadm_meas_p, uint8_t *lut_id)
{
    uint8_t ant_id; /* to be used for this CS step */
    uint8_t num_ant_supported;
    uint8_t role = (uint8_t)hadm_meas_p->antSwitchRole;

#if 1
    /* Specification expects CS_Sync_Antenna to be set to any available antenna, not only the ones used by Tone antenna config */
    num_ant_supported = hadm_meas_p->num_ant_supported;
#else
    /* Due to RSM/LUT indexing, we limit CS_sync_antenna to the one used by tones (it's also more realistic to use consistent set for feature such as NGD) */
    num_ant_supported = hadm_meas_p->num_ant;
#endif

    if (hadm_meas_p->config_p->rttAntennaID == HADM_RTT_ANT_NO_RECOMMENDATION)
    {
        /* Custom implementation to cross antennas on both devices */
        ant_id = hadm_ant_perm_to_idx[role][hadm_meas_p->rtt_antenna_id];
        /* Compute next */
        hadm_meas_p->rtt_antenna_id = (hadm_meas_p->rtt_antenna_id + 1U) % num_ant_supported;
    }
    else
    {
        ant_id = hadm_meas_p->rtt_antenna_id;
        if (hadm_meas_p->config_p->rttAntennaID == HADM_RTT_ANT_ROUND_ROBIN)
        {
            /* Compute next */
            hadm_meas_p->rtt_antenna_id = (hadm_meas_p->rtt_antenna_id + 1U) % num_ant_supported;
        }
        else if (hadm_meas_p->config_p->rttAntennaID == HADM_RTT_ANT_REPEATED)
        {
            ant_id = (hadm_meas_p->rtt_antenna_id / num_ant_supported) % num_ant_supported;
            hadm_meas_p->rtt_antenna_id++;            /* used as counter, limitted by HADM_N_STEPS_MAX=256 */
            /*  rtt_antenna_id      0   1   2   3   4   5   6   7   8   9   10  11  12  13  14  15 ...
                ant_id              0   0   0   1   1   1   2   2   2   3   3   3   0   0   0   1  ... if num_ant_supported=3
                                    0   0   1   1   0   0   1   1   0   0   1   1   0   0   1   1  ... if num_ant_supported=2 */
        }
        else { /* MISRA */ }
    }

#if defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN >= 475)
    /* Work-around: LUT ID is index to one of LUT 4..7 mirroring hadm_device.ant2gpio[0..3] */
    *lut_id = (uint8_t)(ant_id + 4U);
#else
    /* Specification expects CS_Sync_Antenna to be set to any available antenna, but due to LUT limitation we restrict it to available antennas */
    if (hadm_meas_p->ant_index_2_LUT_index == 0x76540000U)
    {
        ant_id = 0U;                              /* use only default antenna */
    }
    else
    if (hadm_meas_p->ant_index_2_LUT_index == 0x76543210U)  /* all 4 antenna LUTs available */
    {
        /* no change to ant_id */
    }
    else    /* 0x76540020U or 0x76540010U, only 2 antenna LUTs available */
    {
        /* before       0   1   2   3   0   1 ..        0   0   1   1   2   2   3   3   0   0 ..
           after        0   1   0   1   0   1 ..        0   0   1   1   0   0   1   1   0   0 .. */
        ant_id &= 0x0DU;    /* limit index to 2 antennas. See above */
    }
    *lut_id = (uint8_t)((hadm_meas_p->ant_index_2_LUT_index >> (ant_id * 4U)) & 0xFU);
#endif

    return (uint8_t)ant_id;
}

/**
 * Initialize phase offset to default values.
 * Phase rotation happens but no rotation is applied.
 */
void lcl_hadm_init_phase_offset(hadm_device_t *hadm_device_p)
{
    BLE_HADM_PCTPhaseRotation_t defaultPCTRotation;
    defaultPCTRotation.offset_table[0] = HADM_DEFAULT_PCT_ROTATION;
    defaultPCTRotation.offset_table[1] = HADM_DEFAULT_PCT_ROTATION;
    defaultPCTRotation.offset_table[2] = HADM_DEFAULT_PCT_ROTATION;
    defaultPCTRotation.offset_table[3] = HADM_DEFAULT_PCT_ROTATION;
    (void)memset(defaultPCTRotation.offset_filter, 0, sizeof(defaultPCTRotation.offset_filter));
    hadm_device_p->phase_rotation = defaultPCTRotation;
#if !defined(SUPPORT_HW_RX_PHASE_COMPENSATION)
    lcl_hadm_utils_calc_phase_rotation_offset(&defaultPCTRotation);
#endif
}

#if !defined(SUPPORT_HW_RX_PHASE_COMPENSATION)
#define PCT_FIXED_POINT_UNIT  14U
#define PCT_FIXED_POINT_ONE   0x4000U   /* unsigned 1 << PCT_FIXED_POINT_UNIT */

void lcl_hadm_measurement_phase_rotation(uint32_t *iq, uint8_t ch, uint8_t ant_id)
{
    int32_t i_out, q_out;
    uint32_t i = (*iq & 0x000fffU);
    uint32_t q = (*iq & 0xfff000U) >> 12U;

    /* convert i & q from s12.0 format to int32_t. Still do in uint32_t */
    i = i | (((i & 0x800U) != 0U) ? 0xfffff000U : 0U);
    q = q | (((q & 0x800U) != 0U) ? 0xfffff000U : 0U);
    /* phase offset in fixed point 18.14 */
    i_out = (((int32_t)i * pct_cos_phase_offset[ant_id][ch]) - ((int32_t)q * pct_sin_phase_offset[ant_id][ch])) / (int32_t)PCT_FIXED_POINT_ONE;
    q_out = (((int32_t)q * pct_cos_phase_offset[ant_id][ch]) + ((int32_t)i * pct_sin_phase_offset[ant_id][ch])) / (int32_t)PCT_FIXED_POINT_ONE;

    *iq = ((uint32_t)i_out & 0xfffU) | (((uint32_t)q_out & 0xfffU) << 12U);
}

#define PI_4_FIXED_POINT      12868U  /* PI/4    * 2^14 */
#define PI_2_FIXED_POINT      25736U  /* PI/2    * 2^14 */
#define PI_FIXED_POINT        51472U  /* PI      * 2^14 */
#define TWO_PI_FIXED_POINT    102943U /* 2*PI    * 2^14 */

#define FACT_2_FIXED_POINT    8192U   /* 1/2    * 2^14 */
#define FACT_3_FIXED_POINT    2730U   /* 1/6    * 2^14 */
#define FACT_4_FIXED_POINT    682U    /* 1/24   * 2^14 */
#define FACT_5_FIXED_POINT    136U    /* 1/120  * 2^14  */
#define FACT_6_FIXED_POINT    23U     /* 1/720  * 2^14 */

/* Note: input and output should be in fixed point 18.14 format */
static uint32_t lcl_utils_sqrt_fixed_point(uint32_t x)
{
    uint32_t temp, guess;
    uint8_t msb_pos;

    /* x must be positive and not bigger than 1<<14 */
    if ((x == 0U) || (x > PCT_FIXED_POINT_ONE)) { return 0U; }
    /* sqrt(1) = 1 */
    if (x == PCT_FIXED_POINT_ONE) { return PCT_FIXED_POINT_ONE; }

    /* Find the position of the most significant bit */
    temp = x;
    msb_pos = 0U;
    while (temp > 1U)
    {
        temp >>= 1U;
        msb_pos++;
    }

    /* Initial guess based on bit position */
    guess = (uint32_t)1U << (msb_pos >> 1U);
    if ((msb_pos & 1U) != 0U)
    {
        /* Adjust for odd bit positions */
        guess += (guess >> 1U);
    }

    /* Ensure guess is in proper fixed-point range */
    if (guess < (1U << (PCT_FIXED_POINT_UNIT / 2U)))
    {
        /* Minimum reasonable guess */
        guess = (1U << (PCT_FIXED_POINT_UNIT / 2U));
    }

    /* Heron's iterations */
    for (int i = 0; i < 8; i++)
    {
        uint32_t quotient, prev_guess;
        int32_t diff;

        prev_guess = guess;

        /* Calculate x/guess. x is smaller than 1<<14 then left shift by 14 won't overflow uint32_t */
        quotient = (x << PCT_FIXED_POINT_UNIT) / guess;
        guess = (guess + quotient) >> 1U;

        /* Check for convergence */
        diff = (int32_t)(uint32_t)(guess - prev_guess);
        if (diff < 0)
        {
            diff = -diff;
        }
        if (diff < 2) { break; } /* Converged */
    }
    return guess;
}

/* Returned range [0, PI_2_FIXED_POINT] */
static uint32_t lcl_utils_normalize_angle(int32_t angle, int32_t *cos_sign, int32_t *sin_sign)
{
    uint32_t angle_norm;
    *cos_sign = 1;
    *sin_sign = 1;

    /* Normalize angle to [0, 2*PI] */
    while (angle >= (int32_t)TWO_PI_FIXED_POINT) { angle -= (int32_t)TWO_PI_FIXED_POINT; }
    while (angle < 0) { angle += (int32_t)TWO_PI_FIXED_POINT; }

    angle_norm = (uint32_t)angle;
    /* Use symmetry to reduce to [0, PI/2] */
    if (angle_norm > PI_FIXED_POINT) {
        angle_norm = TWO_PI_FIXED_POINT - angle_norm;
        *sin_sign = -1;
    }
    if (angle_norm > PI_2_FIXED_POINT) {
        angle_norm = PI_FIXED_POINT - angle_norm;
        *cos_sign = -1;
    }
    return angle_norm;
}

/* Note: input and output should be in fixed point 18.14 */
static uint32_t lcl_utils_compute_sine_fixed_point(uint32_t angle)
{
    uint32_t x, x2, x3, x5;

    if (angle > PI_4_FIXED_POINT) { return 0U; }

    /* Taylor series: sin(x) = x - x^3/3! + x^5/5! - x^7/7! */
    x = angle;
    x2 = (x * x)   >> PCT_FIXED_POINT_UNIT;
    x3 = (x2 * x)  >> PCT_FIXED_POINT_UNIT;
    x5 = (x3 * x2) >> PCT_FIXED_POINT_UNIT;

    return (x - ((x3 * FACT_3_FIXED_POINT) >> PCT_FIXED_POINT_UNIT) + ((x5 * FACT_5_FIXED_POINT >> PCT_FIXED_POINT_UNIT)));
}

static uint32_t lcl_utils_compute_cosine_fixed_point(uint32_t angle)
{
    uint32_t x, x2, x4, x6;

    assert(angle <= PI_4_FIXED_POINT);
    if (angle > PI_4_FIXED_POINT) { return 0U; }
   
    /* Taylor series: cos(x) = 1 - x^2/2! + x^4/4! -x^6/6! */
    x = angle;
    x2 = (x * x)   >> PCT_FIXED_POINT_UNIT;
    x4 = (x2 * x2) >> PCT_FIXED_POINT_UNIT;
    x6 = (x4 * x2) >> PCT_FIXED_POINT_UNIT;

    return (PCT_FIXED_POINT_ONE - ((x2 * FACT_2_FIXED_POINT) >> PCT_FIXED_POINT_UNIT) + ((x4 * FACT_4_FIXED_POINT) >> PCT_FIXED_POINT_UNIT) - ((x6 * FACT_6_FIXED_POINT) >> PCT_FIXED_POINT_UNIT));
}

void lcl_hadm_utils_calc_phase_rotation_offset(BLE_HADM_PCTPhaseRotation_t *phaseRotation)
{ 
    int32_t angle_fp;
    int32_t cos_sign, sin_sign;
    uint32_t norm_angle_fp, sine;

    for (uint32_t ant_id=0U; ant_id<HADM_MAX_NB_ANTENNAS; ant_id++)
    {
        angle_fp = phaseRotation->offset_table[ant_id];
        {
            for (uint32_t chn=0U; chn<HADM_MAX_CHANNELS; chn++)
            {
                /* Subtract the per-channel external SAW/BAW filter compensation (zero if not configured) */
                norm_angle_fp = lcl_utils_normalize_angle((angle_fp * (int32_t)chn) - (int32_t)phaseRotation->offset_filter[chn], &cos_sign, &sin_sign);
                if (norm_angle_fp < PI_4_FIXED_POINT)
                {
                    sine = lcl_utils_compute_sine_fixed_point(norm_angle_fp);
                }
                else
                {
                    sine = lcl_utils_compute_cosine_fixed_point(PI_2_FIXED_POINT - norm_angle_fp);
                }
                pct_sin_phase_offset[ant_id][chn] = sin_sign * (int32_t)sine;
                pct_cos_phase_offset[ant_id][chn] = cos_sign * (int32_t)lcl_utils_sqrt_fixed_point((((uint32_t)1<<(2U*PCT_FIXED_POINT_UNIT)) - (sine*sine)) >> (uint32_t)PCT_FIXED_POINT_UNIT);
            }
        }
    }
}
#endif /* !defined(SUPPORT_HW_RX_PHASE_COMPENSATION) */

void lcl_hadm_utils_get_antenna_id_sequence(hadm_meas_t *hadm_meas_p, uint8_t step_id, uint8_t *ant_id_seq)
{
    if (hadm_meas_p->ant_config_type == HADM_ANT_CFG_TYPE_SINGLE)
    {
        /* A single antenna configuration requires no permutation, only antenna_id 0 is used */
        (void)memset(ant_id_seq, 0, HADM_MAX_NB_ANTENNAS);
    }
    else
    {
        /* Perform antenna permutation index to antenna index mapping */
        uint8_t perm_idx = (uint8_t)hadm_meas_p->config_p->chModePmAntMap[step_id].ant_perm;

        if (hadm_meas_p->ant_config_type == HADM_ANT_CFG_TYPE_2X2)
        {
            /* 2:2 configuration: use precomputed merged LUT to avoid double indirection.
             * hadm_ant_seq_2x2[role][perm_idx] = hadm_ant_perm_to_idx[role][hadm_ant_perm_to_ap[perm_idx][i]]
             * for all antenna paths, resolved at compile time. */
            uint8_t role = (uint8_t)hadm_meas_p->antSwitchRole;
            (void)memcpy(ant_id_seq, hadm_ant_seq_2x2[role][perm_idx], HADM_MAX_NB_ANTENNAS);
        }
        else
        {
            /* Direct mapping between antenna path and antenna id */
            (void)memcpy(ant_id_seq, hadm_ant_perm_to_ap[perm_idx], HADM_MAX_NB_ANTENNAS);
        }
    }
}
/* EOF */
