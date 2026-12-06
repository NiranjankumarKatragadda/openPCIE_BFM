// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_msg.h: the Messages an endpoint must act on, for the RC model's
// Messages() stage. Included by the endpoint program, VUserMain1.cpp, here, in
// openPCIE and in openCologne-PCIE (the same file in all): EpMsgIn() from its
// input callback, EpMsg() from its idle loop.
//
//   - PME_Turn_Off: PME_TO_Ack, routed Gather (5.3.3.2.1). Sent from the idle
//     loop, not from the callback.
//   - Set_Slot_Power_Limit: its Slot Power Limit Value and Scale (payload
//     [7:0], [9:8]) into Captured Slot Power Limit Value and Scale of Device
//     Capabilities, [25:18] and [27:26] (2.2.8.5, 7.8.3).
// Unlock and the Ignored Messages need nothing: pcieVHost drops them without
// an Unsupported Request (pcievhost-speed.patch).
//==========================================================================

#ifndef EP_MSG_H
#define EP_MSG_H

static bool ep_pme_ack_due = false;

// From the input callback: true when the packet was one of these Messages
static bool EpMsgIn(pcieModelClass *pcie, const pPkt_t pkt)
{
#ifdef SIM_SWITCHED                             // the switch model keeps the config space: the model's own is off
    (void)pcie; (void)pkt;
    return false;
#else
    int type = GET_TLP_TYPE(pkt->data);
    if ((type & 0x30) != 0x30)                  // Msg or MsgD (Fmt/Type 0x3x, 0x7x)
    {
        return false;
    }
    int code = pkt->data[TLP_TYPE_BYTE_OFFSET + 7] & 0xff;
    if (code == MSG_PME_OFF)
    {
        ep_pme_ack_due = true;
        return true;
    }
    if (code == MSG_SET_PWR_LIMIT && pkt->ByteCount >= 4)
    {
        const PktData_t *d     = GET_TLP_PAYLOAD_PTR(pkt->data);
        uint32_t         value = d[0];
        uint32_t         scale = d[1] & 3;
        for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
        {
            uint32_t cap = pcie->readConfigSpace(ptr);
            if ((cap & 0xff) == 0x10)
            {
                uint32_t dc = pcie->readConfigSpace(ptr + 4);
                pcie->writeConfigSpace(ptr + 4, (dc & ~0x0ffc0000u) | (value << 18) | (scale << 26));
                break;
            }
            ptr = (cap >> 8) & 0xfc;
        }
        return true;
    }
    return false;
#endif
}

// From the idle loop: the PME_TO_Ack that is due
static void EpMsg(pcieModelClass *pcie, const int node)
{
    if (ep_pme_ack_due && GetTxIdle(node))     // not into an unAcked TLP's replay or a retraining
    {
        ep_pme_ack_due = false;
        pcie->message(MSG_PME_TO_ACK, NULL, 0, 0, GetCompleterId(node) & 0xfff8, 0, true);   // queued: sent by LinkIdle()
    }
}

#endif

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Dec 6, 2026
// -----------------------------------------------------------------------------
