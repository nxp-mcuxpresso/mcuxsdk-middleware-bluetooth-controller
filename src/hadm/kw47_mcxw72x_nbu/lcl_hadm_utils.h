/**
 * @file lcl_hadm_utils.h
 *
 * This file implements some utility functions for HADM
 */
/*
 * Copyright 2024 NXP
 * SPDX-License-Identifier: BSD-3-Clause
 */

/* Prevent double inclusion */
#ifndef _LCL_HADM_UTILS_H_
#define _LCL_HADM_UTILS_H_

/* === Includes ============================================================ */
#include "ll_types.h" /* maps LL types to SDK types */
#include "ble_hadm_hal.h"
#include "lcl_hadm_attack_detection.h" /* HADM_ENABLE_ATTACK_DETECTION */

/* === Types =============================================================== */


/* === Macros ============================================================== */
#if defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN == 475)
/* Temporarily disabled for KW43 until GPIO availability is confirmed */
#undef HADM_ENABLE_DEBUG_PINS
#undef HADM_ENABLE_DEBUG_PINS_SINGLE
#else
#if (defined(DEBUG)  || defined(VALIDATIONBUILDOPTIONS))
#define HADM_ENABLE_DEBUG_PINS_SINGLE /* Disable in case of conflicts with PTD2-3 PINs */
#endif
#endif /* defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN == 475) */

/* Initialize sub-features that depend on platform */
#if defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN == 470)
/* -- KW47 HW features */
/* TKT0598229: HW issue on KW47 - use SW (IRQ-based) implementation instead of pktram config step_cfo  */
#define HADM_CFO_COMP_PER_STEP_VIA_FOM
#else
/* -- KW43 HW features */
/* Enable hardware phase compensation */
// #define SUPPORT_HW_RX_PHASE_COMPENSATION
#endif

/* Per-step high-priority TSM IRQ (BRF_INT) is needed for:
 *  - CFO compensation via FOM (initiator/sniffer only)
 *  - per-step IQ capture point switching for AM attack detection (all roles)
 */
#if defined(HADM_CFO_COMP_PER_STEP_VIA_FOM) || defined(HADM_ENABLE_ATTACK_DETECTION)
#define HADM_ENABLE_PER_STEP_HIPRIO_IRQ
#endif

#define HADM_TPM                   TPM2
#define HADM_TPM_IRQ               TPM2_INT_IRQn
#define HADM_TPM_TIMER_CHANNEL     kTPM_Chnl_1
#define HADM_TPM_MODULO            (0xFFFFFFFFU)

/* DEBUG_PIN0: low frequency debug pin
 * DEBUG_PIN1: high frequency debug pin
 */
#if defined(HADM_ENABLE_DEBUG_PINS)
#define DEBUG_PIN0_SET {GPIOD->PSOR = 0x08;} // set PTD3
#define DEBUG_PIN0_CLR {GPIOD->PCOR = 0x08;} // clear PTD3
#define DEBUG_PIN0_TGL {GPIOD->PTOR = 0x08;} // toggle PTD3
#define DEBUG_PIN0_PULSE {DEBUG_PIN0_TGL DEBUG_PIN0_TGL}
#define DEBUG_PIN1_SET {GPIOD->PSOR = 0x04;} // set PTD2
#define DEBUG_PIN1_CLR {GPIOD->PCOR = 0x04;} // clear PTD2
#define DEBUG_PIN1_TGL {GPIOD->PTOR = 0x04;} // toggle PTD2
#define DEBUG_PIN1_PULSE {DEBUG_PIN1_TGL DEBUG_PIN1_TGL}
#define DEBUG_PIN_ALL_TGL {GPIOD->PTOR = 0x0C;} // toggle PTD2 and PTD3
#elif defined(HADM_ENABLE_DEBUG_PINS_SINGLE)
/* Use only PIN0 */
#define DEBUG_PIN0_SET {GPIOD->PSOR = 0x04;} // set PTD2
#define DEBUG_PIN0_CLR {GPIOD->PCOR = 0x04;} // clear PTD2
#define DEBUG_PIN0_TGL {GPIOD->PTOR = 0x04;} // toggle PTD2
#define DEBUG_PIN0_PULSE {DEBUG_PIN0_TGL DEBUG_PIN0_TGL}
#define DEBUG_PIN1_SET
#define DEBUG_PIN1_CLR
#define DEBUG_PIN1_TGL
#define DEBUG_PIN1_PULSE
#define DEBUG_PIN_ALL_TGL DEBUG_PIN0_TGL
#else
#define DEBUG_PIN0_SET
#define DEBUG_PIN0_CLR
#define DEBUG_PIN0_TGL
#define DEBUG_PIN0_PULSE
#define DEBUG_PIN1_SET
#define DEBUG_PIN1_CLR
#define DEBUG_PIN1_TGL
#define DEBUG_PIN1_PULSE
#define DEBUG_PIN_ALL_TGL
#endif

/* "If the reference power level value is not available during a subevent, then this value shall be set to 0x7F." */
#define HADM_INVALID_REFERENCE_POWER_LEVEL   (0x7F)

/* Temperature at which RTT compensation is zero */
#define HADM_TEMPERATURE_CENTER             (25)

/* Center/Default values for CBPF characterisation (used for RTT delay compenstion) */
#define HADM_RCCAL_CENTER                   (17)
#define HADM_CBPF_ATTEN_CENTER_1MBPS        (650) /* 6.5 dB (*100) */
#define HADM_CBPF_ATTEN_CENTER_2MBPS        (900) /* 6.5 dB (*100) */

/* Fine tuning for RTT HW compensation. Measure distance at 0 meters: fine_latency=zero_dist/0.3*2 (hns) */
#define HADM_RXTX_FINE_LATENCY_1MBPS_HNS     (-1923)
#define HADM_RXTX_FINE_LATENCY_2MBPS_HNS     (-3452)
#define HADM_RXTX_FINE_LATENCY_2MBPS_2BT_HNS (-3448)

/* Default PCT rotation to compensate internal delays */
#define HADM_DEFAULT_PCT_ROTATION      (0x96) /* 1.46*2π*2^14/10^3 */

#define HADM_TX_LATENCY_NS             (2000U)  /* tx_on (RSM DT_TX state to 1st bit over the air). Measured */

#define HADM_AA_MATCH_DMA_LATENCY      (3U) /* 3us latency btw AA match trigger and last AA bit. Measured...*/
#define HADM_AA_MATCH_LATENCY_1MBPS_US (7U) /* ~6.5us latency between end of AA over the air and internal aa_match signal */
#define HADM_AA_MATCH_LATENCY_2MBPS_US (4U) /* ~3.5us latency between end of AA over the air and internal aa_match signal */
#define HADM_RX_EN_DMA_LATENCY(phy)    (phy == 0 ? 12U : 8U) /* latency btw RX enable trigger and first preamble bit. Measured...12us @1Mbps, 8us @2Mbps*/

#define HADM_RTT_TRAILER_BITS          (4U)
#define HADM_RTT_AA_LEN                (32U)  /* 32 bits */
#define HADM_RTT_PREAMBLE_LEN_1MBPS    (8U)   /* 8 bits */
#define HADM_RTT_PREAMBLE_LEN_2MBPS    (16U)  /* 16 bits */
#define HADM_RTT_PREAMBLE_DURATION_US  (8U)   /* 8us whatever the phy */

/* Delay between 1st preamble bit arrival time and AA match signal (= preamble duration + AA duration + AA match delay) */
#define HADM_1ST_BIT_TO_AA_MATCH_DURATION_1MBPS_US (HADM_RTT_PREAMBLE_DURATION_US + HADM_RTT_AA_LEN + HADM_AA_MATCH_LATENCY_1MBPS_US)
#define HADM_1ST_BIT_TO_AA_MATCH_DURATION_2MBPS_US (HADM_RTT_PREAMBLE_DURATION_US + (HADM_RTT_AA_LEN>>1) + HADM_AA_MATCH_LATENCY_2MBPS_US)
#define HADM_1ST_BIT_TO_AA_MATCH_DURATION_US(phy)  (((phy) == HADM_RTT_PHY_1MBPS) ? HADM_1ST_BIT_TO_AA_MATCH_DURATION_1MBPS_US:HADM_1ST_BIT_TO_AA_MATCH_DURATION_2MBPS_US)

/*! Translates RSM RTT validity results to HADM AA quality */
#define HADM_SET_RTT_AA_QUALITY(valid) \
    ((valid) ? HADM_AA_QUALITY_SUCCESS : HADM_AA_QUALITY_NOT_FOUND)

/* Convert HAL PHY (0,1,2) to HAL rate (0,1) */
#define HADM_SYNC_PHY_TO_RATE(sync_phy) (((sync_phy) == HADM_RTT_PHY_1MBPS) ? 0U : 1U)

/*! Set packet RSSI */
#define HADM_SET_RTT_RSSI(valid, rssi) \
    ((valid) ? (rssi) : 0x7F);

/* Absolute value for 12-bit signed two's-complement value */
static inline uint32_t hadm_abs12(uint32_t x)
{
    uint32_t m = x & 0xFFFU;
    return ((m & 0x800U) != 0U) ? (0x1000U - m) : m;
}

/*
 * Macro for magnitude computation.
 * Alpha-Max Beta-Min approximation (4% precision error)
 * A˜max(|I|,|Q|)+3/8·min(|I|,|Q|)
 * max(|I|, |Q|) + 3/8 * min(|I|, |Q|) ≤ 2048 + 3/8 * 2048 = 2816
 */
#define HADM_APPROX_MAGNITUDE(_I, _Q, _AMP) \
    do { \
        uint32_t _hadm_max; \
        uint32_t _hadm_min; \
        uint32_t _hadm_tmp; \
        _hadm_max = hadm_abs12((_I)); \
        _hadm_min = hadm_abs12((_Q)); \
        if (_hadm_max < _hadm_min) { \
            _hadm_tmp = _hadm_max; \
            _hadm_max = _hadm_min; \
            _hadm_min = _hadm_tmp; \
        } \
        (_AMP) = _hadm_max + ((3U * _hadm_min) >> 3U); \
        if ((_AMP) > 0x7FFU) { (_AMP) = 0x7FFU; } \
    } while (0 != 0)

/*! Translates RSM RTT CFO result to HADM CFO (2 bytes, unit 0.01 ppm, SQ15.0 format)
    ppm_in, report_p SHOULD NOT be a composite expression ! */
#define HADM_SET_RTT_CFO(valid, ppm_in, report_p) \
    do \
    { \
        if ((valid)) \
        { \
            /* Clip to 15bits signed max : -100 ppm (0x58F0) to +100 ppm (0x2710)*/ \
            if ((ppm_in) > 10000) { (ppm_in) = 10000; } \
            else if ((ppm_in) < -10000) { (ppm_in) = -10000; } \
            else { /* MISRA */ } \
            *(report_p)++ = (uint8_t)((uint32_t)(ppm_in) & 0x000000FFU); \
            *(report_p)++ = (uint8_t)(((uint32_t)(ppm_in) & 0x00007F00U) >> 8U); \
        } \
        else \
        { \
            *(report_p)++ = 0x00U; \
            *(report_p)++ = 0xC0U; \
        } \
    } while (0 != 0)

/* Convert timestamps (32Mhz ticks) to ns = ts * 31.25 */
#define HADM_RTT_TS_TO_NS(ts) (((ts) * 125U) >> 2U)
/* Convert timestamps (32Mhz ticks) to us = ts / 32 */
#define HADM_RTT_TS_TO_US(ts) ((ts) >> 5U)

/*! Translates RTT timestamp difference to HADM time difference (3 bytes, Time diff in half ns, Q16.0 format, 0x8000 if unavailable).
    report_p SHOULD NOT be a composite expression */
#define HADM_SET_RTT_TS_DIFF(valid, ts_diff, report_p) \
    do \
    { \
        if ((valid)) \
        { \
            *(report_p)++ = (uint8_t)((uint32_t)(ts_diff) & 0x000000FFU); \
            *(report_p)++ = (uint8_t)(((uint32_t)(ts_diff) & 0x0000FF00U) >> 8U); \
        } \
        else \
        { \
            *(report_p)++ = 0x00U; \
            *(report_p)++ = 0x80U; \
        } \
    } while (0 != 0)

/*! Translates IQ sample to HADM PCT:
 *    IQ: 2x12bits with sign bit MSB aligned.
 *    Phase Correction Term (22 bits containing 11 least significant bits to indicate I sample and 11 most significant bits to indicate Q sample)
 * Note: HW output is :{rx_dft_iq_out_q[10:0], rx_if_mixer_idx[9:5], rx_dft_iq_out_i[10:0], rx_if_mixer_idx[4:0]}
 * store rx_dft_iq_out_i in LSB and rx_dft_iq_out_q in MSB (packed in 2x12bits)
 * HCI Spec: bits 0 to 11 are the I sample with type sint12 and bits 12 to 23 are the Q sample with type sint12 \
 * HW spec: bits [31:0] = pct_q_1[11:0] / 0000b / pct_i_1[11:0] / 00b / tqi_1[1:0] \
 * => IQ_HCI = I_hw | Q_hw << 12
 *
 * If IPT is enabled:
 * - Q sample shall be set to 0 on the reflector.
 * - I sample should reflect magnitude of PCT and be non-negative (reverse two's complement).
 */
#define HADM_DECODE_HW_RTP_PCT(iq_in, inpr_refl, iq_out) \
    do \
    {\
        if (inpr_refl) \
        {\
            HADM_APPROX_MAGNITUDE((((iq_in) & 0x0000fff0U) >> 4U), (((iq_in) & 0xfff00000U) >> 20U), iq_out); \
        }\
        else \
        {\
            iq_out = (((iq_in) & 0x0000fff0U) >> 4U) | (((iq_in) & 0xfff00000U) >> 8U); \
        }\
    } while (0 != 0)


/*! report_p SHOULD NOT be a composite expression */
#define HADM_ENCODE_HCI_RTP_PCT(iq_hci, report_p) \
    do \
    {\
        *(report_p)++ = (uint8_t)((iq_hci) & 0x000000FFU); \
        *(report_p)++ = (uint8_t)(((iq_hci) & 0x0000FF00U) >> 8U); \
        *(report_p)++ = (uint8_t)(((iq_hci) & 0x00FF0000U) >> 16U); \
    } while (0 != 0)

/*! Encode Tone Quality Indicator. report_p SHOULD NOT be a composite expression */
/*! report_p SHOULD NOT be a composite expression */
#define HADM_SET_RTP_TONE_QUALITY(iq_in, report_p, ext_pres) \
    do \
    { \
        uint8_t qual_metric = (uint8_t)((iq_in) & 0x3U);\
        *(report_p)++ = qual_metric; \
    } while (0 != 0)

#define HADM_SET_RTP_TONE_QUALITY_WITH_EXT_SLOT(iq_in, report_p, ext_pres) \
    do \
    { \
        uint8_t qual_metric = (uint8_t)((iq_in) & 0x3U);\
        if ((ext_pres) != 0U)\
        {   qual_metric |= ((uint8_t)HADM_TQI_TONE_EXT_PRESENT << 4U); }\
        else \
        {   qual_metric |= ((uint8_t)HADM_TQI_TONE_EXT_NOT_PRESENT << 4U); }\
        *(report_p)++ = qual_metric; \
    } while (0 != 0)

/* === Globals ============================================================= */

/* === Externals =========================================================== */

/* === Prototypes ========================================================== */
#ifdef __cplusplus
extern "C" {
#endif

void lcl_hadm_utils_init_buffers(void);
BLE_HADM_SubeventConfig_t *lcl_hadm_utils_get_config_buffer(void);
BLE_HADM_SubeventResultsData_t *lcl_hadm_utils_get_result_buffer(void);
void lcl_hadm_utils_free_config_buffer(uint8 connIdx);
void lcl_hadm_utils_free_result_buffer(uint8 connIdx);
void lcl_hadm_enable_lcl_interrupts(void);
#ifdef HADM_ENABLE_PER_STEP_HIPRIO_IRQ
void lcl_hadm_enable_interrupts_for_subevent(bool trig_on_tx);
void lcl_hadm_restore_interrupts_for_subevent(void);
#endif /* HADM_ENABLE_PER_STEP_HIPRIO_IRQ */
#ifdef HADM_CFO_COMP_PER_STEP_VIA_FOM
uint8_t lcl_hadm_apply_cfo_hw_per_step(int32_t cfo_hw);
#endif /* HADM_CFO_COMP_PER_STEP_VIA_FOM */
void lcl_hadm_utils_compute_iq_buff_size(const BLE_HADM_SubeventConfig_t *hadm_config_p, hadm_meas_t *hadm_meas_p, uint32_t sample_rate);
void lcl_hadm_utils_compute_step_duration(const BLE_HADM_SubeventConfig_t *hadm_config_p, uint32_t n_ap, uint16_t *mode_dur);
void lcl_hadm_utils_calc_rtt_temperature_delay(int32_t temperature, hadm_device_t *hadm_device_p);
void lcl_hadm_utils_calc_rtt_static_delay(hadm_device_t *hadm_device_p);
void lcl_hadm_utils_calc_ts_delay(hadm_meas_t *hadm_meas_p, hadm_device_t *hadm_device_p);
void lcl_hadm_utils_init_ant_config(hadm_meas_t *hadm_meas_p);
void lcl_hadm_utils_configure_antenna_switching(hadm_meas_t *hadm_meas_p, bool ena_antsw_pa_ramping);
uint8_t lcl_hadm_utils_get_CS_SYNC_antenna(hadm_meas_t *hadm_meas_p, uint8_t *lut_id);
uint16_t lcl_hadm_get_hpm_cal_interpolation(uint8_t chan, uint16_t ref_cal);

void lcl_hadm_init_phase_offset(hadm_device_t *hadm_device_p);
#if !defined(SUPPORT_HW_RX_PHASE_COMPENSATION)
void lcl_hadm_utils_calc_phase_rotation_offset(BLE_HADM_PCTPhaseRotation_t *phaseRotation);
void lcl_hadm_measurement_phase_rotation(uint32_t *iq, uint8_t ch, uint8_t ant_id);
#endif
void lcl_hadm_utils_get_antenna_id_sequence(hadm_meas_t *hadm_meas_p, uint8_t step_id, uint8_t *ant_id_seq);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* _LCL_HADM_UTILS_H_ */

/* EOF */
