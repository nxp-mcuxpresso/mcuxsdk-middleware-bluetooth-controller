/*
 * Copyright 2020-2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/*${header:start}*/
#include "board.h"
#include "fwk_platform.h"

#if defined(FRO192M0)
uint32_t BOARD_GetSystemCoreClockSel(void)
{
    return (FRO192M0->FROCCSR & FRO192M_FROCCSR_POSTDIV_SEL_MASK) >> FRO192M_FROCCSR_POSTDIV_SEL_SHIFT;
}
#endif

void BOARD_SystemCoreClockUpdate(void)
{
    SystemCoreClock = PLATFORM_GetNbuFreq();
}

uint32_t BOARD_GetSystemCoreClockFreq(void)
{
    BOARD_SystemCoreClockUpdate();
    return SystemCoreClock;
}

/*${function:end}*/
