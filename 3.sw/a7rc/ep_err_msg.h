// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_err_msg.h: the endpoint's error Messages, for the RC model's checker
// (TL.ERR-MSG). Included by the endpoint program, VUserMain1.cpp, here, in
// openPCIE and in openCologne-PCIE (the same file in all), and called from
// its idle loop.
//
// One Message per error the model logged in Device Status (GetErrEvents(),
// pcievhost-speed.patch), by Figure 6-2 without AER (PCIe 2.1, 6.2.5):
// ERR_COR on Correctable Error Reporting Enable; ERR_NONFATAL for a UR on (UR
// Reporting Enable, or SERR# Enable with Role-Based Error Reporting: the
// implementation note in 6.2.5) and (Non-Fatal Error Reporting Enable or
// SERR# Enable), for another Non-Fatal on the latter; ERR_FATAL on Fatal
// Error Reporting Enable or SERR# Enable. ERR_NONFATAL and ERR_FATAL with
// SERR# Enable also set Signaled System Error (7.5.1.2). An error whose
// Message was off when its turn came is not sent later. Upstream sent none.
//==========================================================================

#ifndef EP_ERR_MSG_H
#define EP_ERR_MSG_H

#ifndef EP_ERR_USER
#define EP_ERR_USER
static uint32_t ep_err_user[ERR_EV_NUM];       // errors the user code logs (ep_dma.h): their Messages too
#endif

static void EpErrMsg(pcieModelClass *pcie, const int node)
{
#ifdef SIM_SWITCHED                             // the switch model keeps the config space: the model's own is off
    (void)pcie; (void)node;
    return;
#endif
    static int      dc = -1;                    // Device Control/Status: the PCIe Capability + 8
    static uint32_t done[ERR_EV_NUM];
    static const int code[ERR_EV_NUM] = {MSG_ERR_COR, MSG_ERR_NONFATAL, MSG_ERR_NONFATAL, MSG_ERR_FATAL};

    if (dc < 0)
    {
        dc = 0;
        for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
        {
            uint32_t cap = pcie->readConfigSpace(ptr);
            if ((cap & 0xff) == 0x10)
            {
                dc = ptr + 8;
                break;
            }
            ptr = (cap >> 8) & 0xfc;
        }
    }
    if (dc == 0 || !GetTxIdle(node))            // not into an unAcked TLP's replay or a retraining
    {
        return;
    }

    uint32_t ctl  = pcie->readConfigSpace(dc);
    bool     rber = (pcie->readConfigSpace(dc - 4) >> 15) & 1;      // Device Capabilities
    bool     serr = (pcie->readConfigSpace(0x04) >> 8) & 1;
    bool     on[ERR_EV_NUM] = {
        (ctl & 1) != 0,                                         // Correctable
        ((ctl & 8) || (serr && rber)) && ((ctl & 2) || serr),   // UR: SERR# stands in only with RBER
        (ctl & 2) || serr,                                      // Non-Fatal
        (ctl & 4) || serr                                       // Fatal
    };
    uint32_t rid  = GetCompleterId(node) & 0xfff8;

    // At most one of each kind per call, so a burst of errors does not fill
    // the RC's posted credits at once; the rest follow on the next calls
    for (int k = 0; k < ERR_EV_NUM; k++)
    {
        if (done[k] != GetErrEvents(k, node) + ep_err_user[k])
        {
            done[k]++;
            if (on[k])
            {
                pcie->message(code[k], NULL, 0, 0, rid, 0, true);   // queued: sent by LinkIdle()
                if (k != ERR_EV_COR && serr)
                {
                    pcie->writeConfigSpace(0x04, pcie->readConfigSpace(0x04) | 0x40000000);
                }
            }
        }
    }
}

#endif

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Nov 29, 2026
// -----------------------------------------------------------------------------
