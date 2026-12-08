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
// And the endpoint's power states and resets, from the idle loop:
//   - after the PME_TO_Ack, L2/L3 Ready: PM_Enter_L23 until PM_Request_Ack,
//     then electrical idle (5.3.2.3; ltssm.c's LinkEnterL2()).
//   - out of D0 (D3hot): L1, PM_Enter_L1 once its TLPs are Acked (5.3.2.1;
//     LinkEnterL1()); LinkIdle() leaves it for the RC's TLP.
//   - the Function reset, its configuration space as before the RC's first
//     access: on LinkUp lost (2.9.1, 6.6.1; SetLinkDownMonitor()) and on D3hot
//     to D0 with No_Soft_Reset 0 (5.3.1.4).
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

#ifndef SIM_SWITCHED
// The Function's reset (6.6.1, 2.9.1): its configuration space as before the
// RC's first access (EpMsg()'s first call), back on LinkUp lost (Hot Reset,
// Disabled, Loopback, L2/L3 Ready, a Detect: SetLinkDownMonitor()) and on D3hot
// to D0 with No_Soft_Reset 0 (5.3.1.4)
#define EP_CFG_DWS            1024
#define EP_LTSSM_L0           7                 // GetLtssmState() (ltssm.c)
static uint32_t        ep_cfg_reset[EP_CFG_DWS];
static bool            ep_cfg_saved = false;
static pcieModelClass *ep_cfg_pcie  = NULL;
static uint32_t        ep_pm_reg    = 0;        // PMCSR's offset, 0: no PM Capability
static uint32_t        ep_ps        = 0;        // PowerState last seen
static bool            ep_l23_due   = false;    // PME_TO_Ack queued: L2/L3 Ready next (5.3.2.3)
static bool            ep_low       = false;    // in L1 or L2 at the last look
static uint64_t        ep_l1_after  = 0;        // no L1 request before (GetLinkTimeNs())

static void EpCfgRestore(const char *why)
{
    VPrint("===> EP: %s: the Function reset, its configuration space to its defaults\n", why);
    for (int i = 0; i < EP_CFG_DWS; i++)
    {
        ep_cfg_pcie->writeConfigSpace(4 * i, ep_cfg_reset[i]);
    }
    // Command 0 (7.5.1.1), whatever the model was built with (upstream's example: 6)
    ep_cfg_pcie->writeConfigSpace(0x04, ep_cfg_reset[1] & 0xffff0000u);
    ep_ps          = 0;
    ep_l23_due     = false;
    ep_pme_ack_due = false;
}

static void EpLinkDown(const int node, void *usrptr)
{
    (void)node; (void)usrptr;
    EpCfgRestore("LinkUp lost (DL_Down, 2.9.1, 6.6.1)");
}

// A PM handshake from this side (5.3.2.1 steps 3-5, 9; 5.3.2.3): new TLPs held,
// 'type' DLLPs one after another until the RC's PM_Request_Ack (EP_PM_TRY_NS
// at most); true then, the TLPs still held until L0 again (LinkIdle())
#define EP_PM_TRY_NS          50000
#define EP_L1_AGAIN_NS        20000             // after leaving L1, the RC's TLP first
static bool EpPmRequest(const int type, const int node)
{
    uint32_t acks = GetPmRx(DL_PM_REQ_ACK, node);
    uint64_t t0   = GetLinkTimeNs(node);
    SetTlpHold(true, node);
    while (GetPmRx(DL_PM_REQ_ACK, node) == acks && GetLinkTimeNs(node) - t0 < EP_PM_TRY_NS)
    {
        SendPM(type, false, node);
    }
    if (GetPmRx(DL_PM_REQ_ACK, node) == acks)
    {
        VPrint("===> EP: no PM_Request_Ack for its PM_Enter_%s\n", type == DL_PM_ENTER_L1 ? "L1" : "L23");
        SetTlpHold(false, node);
        return false;
    }
    return true;
}
#endif

// From the idle loop: the PME_TO_Ack that is due; then L2/L3 Ready (5.3.2.3).
// In D3hot, L1 (5.3.2.1); D3hot to D0 with No_Soft_Reset 0, the Function reset
static void EpMsg(pcieModelClass *pcie, const int node)
{
#ifndef SIM_SWITCHED
    if (!ep_cfg_saved)
    {
        ep_cfg_pcie = pcie;
        for (int i = 0; i < EP_CFG_DWS; i++)
        {
            ep_cfg_reset[i] = pcie->readConfigSpace(4 * i);
        }
        ep_cfg_saved = true;
        for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
        {
            uint32_t cap = pcie->readConfigSpace(ptr);
            if ((cap & 0xff) == 0x01)
            {
                ep_pm_reg = ptr + 4;
                break;
            }
            ptr = (cap >> 8) & 0xfc;
        }
        SetLinkDownMonitor(EpLinkDown, NULL, node);
    }
#endif
    if (ep_pme_ack_due && GetTxIdle(node))     // not into an unAcked TLP's replay or a retraining
    {
        ep_pme_ack_due = false;
        pcie->message(MSG_PME_TO_ACK, NULL, 0, 0, GetCompleterId(node) & 0xfff8, 0, true);   // queued: sent by LinkIdle()
#ifndef SIM_SWITCHED
        ep_l23_due = true;
#endif
    }
#ifndef SIM_SWITCHED
    if (GetLtssmState(node) != EP_LTSSM_L0)
    {
        ep_low = true;
        return;
    }
    if (ep_low)
    {
        ep_low      = false;
        ep_l1_after = GetLinkTimeNs(node) + EP_L1_AGAIN_NS;
    }
    bool tx_idle = GetTxIdle(node) && !GetTxTlpQueued(node);

    // L2/L3 Ready: once the PME_TO_Ack went and was Acked
    if (ep_l23_due && tx_idle)
    {
        ep_l23_due = false;
        VPrint("===> EP: PME_TO_Ack Acked: PM_Enter_L23 (5.3.2.3)\n");
        if (EpPmRequest(DL_PM_ENTER_L23, node))
        {
            LinkEnterL2(node);
        }
        return;
    }

    // D3hot to D0: with No_Soft_Reset 0, the Function reset (5.3.1.4)
    uint32_t pmcsr = ep_pm_reg ? pcie->readConfigSpace(ep_pm_reg) : 0;
    uint32_t ps    = pmcsr & 3;
    if (ep_ps == 3 && ps == 0 && !(pmcsr & 8))
    {
        EpCfgRestore("D3hot to D0, No_Soft_Reset 0 (5.3.1.4)");
        return;
    }
    if (ps != ep_ps && ps)
    {
        ep_l1_after = 0;                        // newly out of D0: at once
    }
    ep_ps = ps;

    // L1: out of D0, all its TLPs Acked, none waiting (5.3.2.1)
    if (ps && tx_idle && GetLinkTimeNs(node) >= ep_l1_after)
    {
        VPrint("===> EP: in D%u: PM_Enter_L1 (5.3.2.1)\n", ps);
        if (EpPmRequest(DL_PM_ENTER_L1, node))
        {
            LinkEnterL1(node);
        }
        ep_l1_after = GetLinkTimeNs(node) + EP_L1_AGAIN_NS;
    }
#endif
}

#endif

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Dec 6, 2026
// -----------------------------------------------------------------------------
