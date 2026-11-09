/*
 * Copyright 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _LCL_HADM_ATTACK_DETECTION_H_
#define _LCL_HADM_ATTACK_DETECTION_H_

#include "ble_hadm_hal.h"

#if defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0)
#define HADM_ENABLE_ATTACK_DETECTION
#endif

#if defined(HADM_ENABLE_ATTACK_DETECTION)
/* Bit index definitions for BLE_HADM_EnableAttackDetection() bmAttackDetection parameter.
 * Use (1U << <bit>) to obtain the corresponding bitmask. */
typedef enum
{
    HADM_ATTACK_DETECTION_BIT_AM = 0U, /*!< Bit 0: AM (Amplitude-based) attack detection */
    /* Bits 1-31 are reserved for future attack types */
} HadmAttackDetectionBit_e;

/* Callback type used to trigger the attack detection algorithm on the application core */
typedef void (*lcl_hadm_attack_detection_trigger_cb_t)(uint16_t eventData);

/* Attack detection APIs */
void lcl_hadm_attack_detection_register_trigger_cb(lcl_hadm_attack_detection_trigger_cb_t cb);
void lcl_hadm_attack_detection_init(void);
void lcl_hadm_attack_detection_deinit(void);
void lcl_hadm_attack_detection_start_dma(uint8_t buff_idx);
void lcl_hadm_attack_detection_process_iq_buff(void);
void lcl_hadm_attack_detection_update_buff_idx(void);
bool lcl_hadm_attack_detection_is_possible(void);
void lcl_hadm_attack_detection_trigger_algorithm(uint8_t n_steps_for_attack_detection);
void lcl_hadm_attack_detection_config_buffer(uint8_t num_buff, uint16_t buff_size, uint32_t buff_start_addr);
void lcl_hadm_attack_detection_set_bitmask(uint32_t bm);
bool lcl_hadm_attack_detection_is_enabled(uint32_t attack_bit);
void lcl_hadm_attack_detection_set_dft_params(BLE_HADM_rttPhyMode_t phy, BLE_HADM_role_t role);
#endif /* defined(HADM_ENABLE_ATTACK_DETECTION) */

#endif /* _LCL_HADM_ATTACK_DETECTION_H_ */
