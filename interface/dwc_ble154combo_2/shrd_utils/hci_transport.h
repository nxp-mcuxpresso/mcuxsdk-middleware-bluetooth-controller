/*$Id: //dwh/bluetooth/DWC_ble154combo/firmware/branches/P10164613/2.00a-lca05_PatchV1/firmware/shrd_utils/inc/hci_transport.h#1 $*/
/**
 ********************************************************************************
 * @file    hci_transport.h
 * @brief   This component for interfacing the hci with bus interface .
 ******************************************************************************
 *
 *(C) COPYRIGHT 2026 SYNOPSYS, Inc. This Synopsys "product" and all associated documentation 
 *are proprietary to Synopsys, Inc. and may only be used pursuant to the terms and 
 *conditions of a written license agreement with Synopsys, Inc. All other use, 
 *reproduction, modification, or distribution of the Synopsys "product" or the associated 
 *documentation is strictly prohibited.
 *
 *
 * THE ENTIRE NOTICE ABOVE MUST BE REPRODUCED ON ALL AUTHORIZED COPIES.
 *
 * <h2><center>&copy; (C) (C) COPYRIGHT 2026 SYNOPSYS, INC.</center></h2>
 * <h2><center>&copy; 	ALL RIGHTS RESERVED</center></h2>
 *
 * \n\n<b>References</b>\n
 * -Documents folder .
 *
 * <b>Edit History For File</b>\n
 *  This section contains comments describing changes made to this file.\n
 *  Notice that changes are listed in reverse chronological order.\n
 * <table border>
 * <tr>
 *   <td><b> when </b></td>
 *   <td><b> who </b></td>
 *   <td><b> what, where, why </b></td>
 * </tr>
 * <tr>
 *   <td>  Create the file</td>
 * </tr>
 * </table>\n
 */

#ifndef SRC_HCI_TRANSPORT_H_
#define SRC_HCI_TRANSPORT_H_

#include <stdint.h>
#include "common_types.h"

void hci_transport_init(void);
void hci_transport_reset(void);
uint8_t hci_transport_send_pckt(ble_buff_hdr_t *ptr_evnt_hdr);
void hci_transport_controller_ready(void);

/* Begin NXP specific */
/*
 * hci_transport_deinit() and hci_transport_initialized() are NXP additions
 * used for the dynamic HCI transport mode selection in the automatic tests.
 * They are implemented in shrd_utils/src/hci_transport.c (see the NXP specific
 * block at the end of that file), but the declarations were lost when the
 * 2.01a drop replaced this header. ble_controller_internal.c calls
 * hci_transport_initialized() from its CommandProcessedCbk().
 */
void hci_transport_deinit(void);
int hci_transport_initialized(void);
/* End NXP specific */

#endif /* SRC_HCI_TRANSPORT_H_ */
/**
 * @}
 */
/******************* (C) (C) COPYRIGHT 2026 SYNOPSYS, INC. *****END OF FILE****/

