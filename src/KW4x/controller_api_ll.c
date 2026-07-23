/*
 * Copyright 2020-2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/*******************************************************************************
 * Incude
 ******************************************************************************/

#include "fsl_common.h"
#include "ll_types.h"
#include "controller_init.h"
#include "controller_api_ll.h"
#include "controller_hal.h"
#include "fwk_platform_dbg.h"
#include "board.h"
#include "fwk_platform_mcu_nbu_common.h"
#if defined(gNbu_Hadm_d) && (gNbu_Hadm_d==1)
#include "lcl_hadm_measurement.h"
#endif
#if defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0)
#include "fwk_platform_lcl.h"
#include "lcl_hadm_attack_detection.h"
#endif

/*******************************************************************************
 * Types & defines
 ******************************************************************************/
#define _PUT32(p, i)                \
    do {                            \
      (p)[0] = (uint8)(i);          \
      (p)[1] = (uint8)((i) >> 8U);  \
      (p)[2] = (uint8)((i) >> 16U); \
      (p)[3] = (uint8)((i) >> 24U); \
    } while(FALSE)

#define _PUT24(p, i)                \
    do {                            \
      (p)[0] = (uint8)(i);          \
      (p)[1] = (uint8)((i) >> 8U);  \
      (p)[2] = (uint8)((i) >> 16U); \
    } while(0U!=0U)

#define _PUT16(p, i)                \
    do {                            \
      (p)[0] = (uint8)(i);          \
      (p)[1] = (uint8)((i) >> 8U);  \
    } while(FALSE)

#define _PUT8(p, i)             \
    do {                            \
      (p)[0] = (uint8)(i);          \
    } while(FALSE)


#define _GET8(p)  (*((uint8_t*)(p)))
#define _GET16(p) (((uint16_t)_GET8 ((p))) | ((uint16_t)_GET8 ((uint8_t*)(p)+1U) << 8U))
#define _GET32(p) (((uint32_t)_GET16((p))) | ((uint32_t)_GET16((uint8_t*)(p)+2U) << 16U))

typedef enum
{
    API_Controller_SetTxPowerLevel,
    API_Controller_SetTxPowerLevelDbm,
    API_Controller_SetMaxTxPower,
    API_Controller_SetRandomSeed,
    API_Controller_ConfigureAdvCodingScheme,
    API_Controller_ConfigureConnCodingScheme,
    API_Controller_ConfigureInvalidPduHandling,
    API_Controller_SetConnNotificationMode,
    API_Controller_SetChannelSelectionAlgo2,
    API_Controller_GetTimestamp,
    API_Controller_GetTimestampEx,
    API_Controller_SetFemConfig,
    API_Controller_GetEncryptionParam,
    API_Controller_SetRTTTrim,
    API_Controller_SetRxMode,
    API_Controller_ConfigureSCA,
    API_Controller_ConfigureIDSSecurityEvent,
    API_Controller_ReadMemory,
    API_Controller_SuspendResume,
    API_Controller_AntennaSwitching,
    API_Controller_SetAttackDetectionBuffer,
    API_Last
} PLATFORM_NbuApiId;

/*******************************************************************************
 * Variables
 ******************************************************************************/

// this table must be aligned with the one defined on the app core side
static const uint8_t api_param_lenth[] =
{
    2U,   /* Controller_SetTxPowerLevel */
    2U,   /* Controller_SetTxPowerLevelDbm */
    2U,   /* Controller_SetMaxTxPower */
    4U,   /* Controller_SetRandomSeed */
    2U,   /* Controller_ConfigureAdvCodingScheme */
    1U,   /* Controller_ConfigureConnCodingScheme */
    1U,   /* Controller_ConfigureInvalidPduHandling */
    4U,   /* Controller_ConfigureConnNotificationMode */
    1U,   /* Controller_SetChannelSelectionAlgo2 */
    1U,   /* Controller_GetTimestamp */
    0U,   /* Controller_GetTimestampEx */
    15U,  /* Controller_SetFemConfig */
    3U,   /* Controller_GetEncryptionParam */
    10U,  /* API_Controller_SetRTTTrim */
    2U,   /* Controller_SetRxMode */
    1U,   /* Controller_ConfigureSCA */
    1U,   /* Controller_ConfigureIDSSecurityEvent */
    8U,   /* Controller_ReadMemory */
    1U,   /* Controller_SuspendResume */
    2U,   /* API_Controller_AntennaSwitching */
    7U,   /* Controller_SetAttackDetectionBuffer */
};

enum { assert_api_param_lenth = 1/(API_Last==sizeof(api_param_lenth)?1:0) };

/*******************************************************************************
 * Functions
 ******************************************************************************/

#if defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0)
/* Trigger the HADM attack detection algorithm on the application core via the platform abstraction. */
static void Controller_TriggerAttackDetection(uint16_t eventData)
{
    PLATFORM_TriggerAttackDetectionEvent(eventData);
}
#endif /* defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0) */

/* return the number of bytes to send to the app core. 0 if error */
uint32_t Controller_HandleNbuApiReq(uint8_t *api_return, uint8_t *data, uint32_t data_len)
{
    PLATFORM_NbuApiId req_id;
    uint32 api_status = gBleSuccess_c;
    uint32 nb_returns = 4U; /* by default 4 containing API status (uint32_t) */

    req_id = (PLATFORM_NbuApiId)((uint16_t)data[0U]+((uint16_t)data[1U]<<8U));
    data_len -= 2U;

    if ( req_id >= API_Last || api_param_lenth[req_id] != data_len )
    {
        /* invalid parameters length */
        api_status = gBleInvalidParameter_c;
        nb_returns = 4U;
    }
    else
    {
        switch(req_id)
        {
            case API_Controller_SetTxPowerLevel:
                api_status = LL_API_SetTxPowerLevel((uint8_t)data[2], (uint8_t)data[3]);
                break;

            case API_Controller_SetTxPowerLevelDbm:
                api_status = LL_API_SetTxPowerLevelDbm((uint8_t)data[2], (uint8_t)data[3]);
                break;

            case API_Controller_SetMaxTxPower:
                api_status = Controller_SetMaxTxPower((int8_t)data[2], (uint8_t)data[3]);
                break;

            case API_Controller_SetRandomSeed:
            {
                uint32 seed = ((uint32)data[5] << 24U) | ((uint32)data[4] << 16U) | ((uint32)data[3] << 8U) | (uint32)data[2];
                api_status = LL_API_SetRandomSeed(seed);
                break;
            }

            case API_Controller_ConfigureAdvCodingScheme:
            {
                api_status = LL_API_ConfigureCodingScheme(data[2], data[3], TRUE);
                break;
            }
            case API_Controller_ConfigureConnCodingScheme:
            {
                api_status = LL_API_ConfigureCodingScheme(data[2], 0, FALSE);
                break;
            }
            case API_Controller_ConfigureInvalidPduHandling:
            {
                api_status = LL_API_ConfigureInvalidPduHandlingType(data[2]);
                break;
            }
            case API_Controller_SetConnNotificationMode:
            {
                api_status = LL_API_SetConnRxPduNotificationMode(data[2]);
                break;
            }
            case API_Controller_SetChannelSelectionAlgo2:
            {
                api_status = LL_API_SetChannelSelectionAlgo2(data[2]);
                break;
            }
            case API_Controller_GetTimestamp:
            {
                uint32_t clock;
                uint16_t qus;

                LL_API_GetBleTiming(&clock, &qus);
                api_status = (uint32_t)(((uint64_t)clock*625U*2U + (uint64_t)qus) / 4U);
                break;
            }
            case API_Controller_GetTimestampEx:
            {
              /* LL_API_GetBleTimingNoNativeClockCheck() not implemented in FPGA lib */
                uint32_t hslot;
                uint16_t qus;
                union {
                    uint64_t u64;
                    uint32_t u32[2];
                } tstmr_val;
                tstmr_val.u64 = 0ULL;

                // workaround for native clock value after wakeup
                LL_API_WaitForClkUpdtFromLowPwr();

                // use atomic section to have LL timing and TSTMR0 at the same time
                OSA_DisableIRQGlobal();
                LL_API_GetBleTimingNoNativeClockCheck(&hslot, &qus);
#if defined(TSTMR_1MHZ_ID)
                tstmr_val.u64 = PLATFORM_TSTMR_ReadTimeStamp(TSTMR_1MHZ_ID);
#else
#warning TSTMR0 is not available, need to get some value elsewhere
#endif
                OSA_EnableIRQGlobal();
                /* If the number of half-slots is odd, converting to slots
                 * causes a loss of a half-slot worth  ie 1250 quarter usecs
                 */
                if ((hslot & 1U) != 0)
                {
                    qus += 1250U;
                    hslot -= 1;
                }
                _PUT32(api_return+4U,  hslot >> 1U);    /* convert to number of slots */
                _PUT32(api_return+8U,  qus >> 2U);      /* convert to usec : number if a 14 bit value */
                _PUT32(api_return+12U, tstmr_val.u32[0]);
                _PUT32(api_return+16U, tstmr_val.u32[1]);
                nb_returns += 16U;
                break;
            }
#if defined(gNbu_Hadm_d) && (gNbu_Hadm_d==1)
            case API_Controller_SetFemConfig:
            {
                api_status = (uint32)lcl_hadm_set_fem_config(&data[2], data_len);
                break;
            }
#endif
            case API_Controller_GetEncryptionParam:
            {
                api_status = LL_API_GetEncryptionParam(_GET16(&data[2]), data[4],
                                                       &api_return[4],   // sk_skd
                                                       &api_return[20],  // iv
                                                       &api_return[28],  // pl counter tx
                                                       &api_return[33]); // pl counter rx
                nb_returns = 4U+16U+8U+5U+5U;
                break;
            }
#if defined(gNbu_Hadm_d) && (gNbu_Hadm_d==1)
            case API_Controller_SetRTTTrim:
            {
                api_status = (uint32)lcl_hadm_set_rtt_trim(&data[2], data_len);
                break;
            }
#endif
            case API_Controller_SetRxMode:
            {
                api_status = LL_API_Controller_SetRxMode(data[2]);
                break;
            }
            case API_Controller_ConfigureSCA:
            {
                api_status = LL_API_SetClockAccuracy(data[2]);
                break;
            }
            case API_Controller_ConfigureIDSSecurityEvent:
            {
                uint32 securityEvents = ((uint32)data[5] << 24U) | ((uint32)data[4] << 16U) | ((uint32)data[3] << 8U) | (uint32)data[2];
                api_status = LL_API_ConfigureIDSSecurityEvent(securityEvents);
                break;
            }
            case API_Controller_ReadMemory:
            {
                uint32_t ptr = _GET32(&data[2]);
                uint32_t size = _GET32(&data[6]);

                // exclude code reading
                const uint32_t code_start = 0x00000000U;
                const uint32_t code_end   = 0x0003FFFFU;
                if( size <= 32U && (ptr < code_start || ptr > code_end ) )
                {
                    if( (ptr&3U)==0U && (size&3U)==0U )
                    {
                        // 4-byte aligned read
                        for (uint32_t index=0U; index<size; index+=4U)
                        {
                            *((uint32_t*)(api_return+4U+index)) = *((uint32_t*)(ptr+index));
                        }
                    }
                    else
                    {
                        memcpy(api_return+4U, (void*)ptr, size);
                    }
                    nb_returns += size;
                    api_status = gBleSuccess_c;
                }
                else
                {
                    api_status = gBleInvalidParameter_c;
                }
                break;
            }
#if (defined(FWK_KW43_MCXW70_NBU_FAMILIES) && (FWK_KW43_MCXW70_NBU_FAMILIES > 0))
            case API_Controller_SuspendResume:
            {
                api_status = LL_API_SchedSuspendResume(data[2]);
                break;
            }
#endif

            case API_Controller_AntennaSwitching:
            {
#if defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN >= 470)
                // supported from KW47
                Controller_AntennaSwitchingConfigure(data[2], data[3]);
#else
                // not supported for KW45
                api_status = gBleUnavailable_c;
#endif // defined(NXP_RADIO_GEN) && (NXP_RADIO_GEN >= 470)
                break;
            }
#if defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0)
            case API_Controller_SetAttackDetectionBuffer:
            {
                lcl_hadm_attack_detection_config_buffer(data[2], _GET16(&data[3]), _GET32(&data[5]));
                lcl_hadm_attack_detection_register_trigger_cb(Controller_TriggerAttackDetection);
                break;
            }
#endif /* defined(gHadmAttackDetectionEnable_d) && (gHadmAttackDetectionEnable_d > 0) */
            default:
                /* invalid api id */
                nb_returns = 0U;
                break;
        }
    }
    assert(nb_returns != 0U);
    if(nb_returns != 0U)
    {
        // update API status
        _PUT32(&api_return[0], api_status);
    }
    return nb_returns;
}

bool Controller_EnableSecurityFeature()
{
  uint32 status = LL_API_EnableSecurityFeature();
  return ((status == 0U) ? true: false);
}

int Controller_DebugEventNotification(ll_dbgEventType_t event_type)
{
    if (event_type == ll_errorEvent)
    {
        PLATFORM_NbuRaiseFault();
    }
    else
    {
        (void)PLATFORM_Nbu2HostWarningIndication();
    }
    return 0;
}

uint32 Controller_GetSystemCoreClockSel(void)
{
    return BOARD_GetSystemCoreClockSel();
}

uint32 Controller_GetSystemCoreClockFreq(void)
{
    return BOARD_GetSystemCoreClockFreq();
}

void Controller_FeedHostWatchdog(void)
{
    // Feed the NBU software watchdog through the framework platform layer.
    PLATFORM_FeedHostWatchdog();
}

