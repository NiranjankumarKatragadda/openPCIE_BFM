// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_msi.h: the endpoint's MSI, for the RC model's tester (Msi() in
// VUserMain2.cpp). Included by the endpoint program, VUserMain1.cpp, here and
// in openCologne-PCIE (the same file in both); an endpoint with firmware does
// the same in its own code (openCologne-PCIE 3.sw/EP/main.c).
//
// The doorbell: EP_MSI_SLOTS DWs from BAR0 offset EP_MSI_DOORBELL, one per
// ring, so rings back to back stay apart. When the RC writes a whole DW there
// (Length 1, First DW BE 1111; a partial write rings nothing, our choice), and
// MSI Enable and Bus Master Enable are set (6.1.4, 7.5.1.1), the endpoint
// writes that DW to the RC's memory at EP_MSI_MARKER, then sends one MSI.
// The RC checks that each marker came before its MSI (2.4.1: posted
// requests in order). With MSI Enable off, it does neither.
//==========================================================================

#ifndef EP_MSI_H
#define EP_MSI_H

#define EP_MSI_DOORBELL  0x0f80u         // BAR0 offset: the last 32 DWs of its first 4 KB
#define EP_MSI_SLOTS     32
#define EP_MSI_MARKER    0x00200000u     // the RC's memory
#define EP_MSI_ADDR      0xfee00000u     // Message Address, as an x86 host programs it
#define EP_MSI_DATA      0x4d51u         // Message Data

#ifndef EP_MSI_CONSTANTS_ONLY                  // the tester takes the numbers only

static bool     ep_msi_bar_seen = false;
static uint32_t ep_msi_bar0     = 0;
static uint32_t ep_msi_last[EP_MSI_SLOTS];
static bool     ep_msi_part[EP_MSI_SLOTS];  // written in part since: rings nothing

// A TLP the endpoint received (its packet monitor, SetPktMonitor(): the
// memory writes do not reach the input callback): a write to a doorbell slot
// that is not one whole DW
static void EpMsiIn(const pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (pkt->seq == DLLP_SEQ_ID || !ep_msi_bar_seen || (type != TL_MWR32 && type != TL_MWR64))
    {
        return;
    }
    uint64_t a = GET_TLP_ADDRESS(pkt->data);
    if (a >= ep_msi_bar0 + EP_MSI_DOORBELL && a < ep_msi_bar0 + EP_MSI_DOORBELL + 4 * EP_MSI_SLOTS &&
        (GET_TLP_LENGTH(pkt->data) != 1 || (pkt->data[TLP_BE_OFFSET] & 0xf) != 0xf))
    {
        ep_msi_part[(a - ep_msi_bar0 - EP_MSI_DOORBELL) / 4] = true;
    }
}

static void EpMsiMon(const pPkt_t pkt, const int rx, const int edb, void *usrptr)
{
    if (rx && !edb)
    {
        EpMsiIn(pkt);
    }
}

// MSI Enable and Bus Master Enable, now (each send may have waited for credits)
static bool EpMsiOn(pcieModelClass *pcie, const uint32_t ptr)
{
    return (pcie->readConfigSpace(ptr) & 0x00010000) && (pcie->readConfigSpace(0x04) & 4);
}

// The doorbell, each slot rung since the last call, in slot order (call from
// the idle loop: this model sees the RC's writes only in its memory)
static void EpMsi(pcieModelClass *pcie, const int node)
{
    uint32_t bar0 = pcie->readConfigSpace(0x10) & ~0xfu;
    if (!ep_msi_bar_seen || bar0 != ep_msi_bar0)   // BAR0 (re)assigned: the doorbell starts over
    {
        ep_msi_bar_seen = true;
        ep_msi_bar0     = bar0;
        for (int s = 0; s < EP_MSI_SLOTS; s++)
        {
            pcie->writeRamWord(bar0 + EP_MSI_DOORBELL + 4 * s, 0);   // the memory exists before it is read
            ep_msi_last[s] = 0;
            ep_msi_part[s] = false;
        }
        return;
    }

    // The MSI Capability (ID 05h)
    uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40 && (pcie->readConfigSpace(ptr) & 0xff) != 0x05; n++)
    {
        ptr = (pcie->readConfigSpace(ptr) >> 8) & 0xfc;
    }
    uint32_t ctl  = (ptr >= 0x40) ? pcie->readConfigSpace(ptr) : 0;
    bool     on   = (ctl & 0xff) == 0x05 && (ctl & 0x00010000) && (pcie->readConfigSpace(0x04) & 4);
    bool     b64  = (ctl >> 23) & 1;
    uint64_t addr = on ? pcie->readConfigSpace(ptr + 4) | (b64 ? (uint64_t)pcie->readConfigSpace(ptr + 8) << 32 : 0) : 0;
    uint32_t data = on ? pcie->readConfigSpace(ptr + (b64 ? 12 : 8)) & 0xffff : 0;
    uint32_t rid  = GetCompleterId(node) & 0xfff8;

    for (int s = 0; s < EP_MSI_SLOTS; s++)
    {
        uint32_t slot = bar0 + EP_MSI_DOORBELL + 4 * s;
        uint32_t ring = pcie->readRamWord(slot);
        if (ring == ep_msi_last[s])
        {
            continue;
        }
        ep_msi_last[s] = ring;
        if (ep_msi_part[s])
        {
            ep_msi_part[s] = false;             // a partial write: no ring
            continue;
        }
        if (!on)
        {
            continue;                           // MSI or Bus Master Enable off
        }

        // The marker: the slot's bytes as written
        PktData_t mark[4];
        for (int i = 0; i < 4; i++)
        {
            mark[i] = (PktData_t)pcie->readRamByte(slot + i);
        }
        // Each write only while both are still on: the one before may have
        // waited for credits while the RC cleared one (no MSI, no request then)
        if (!EpMsiOn(pcie, ptr))
        {
            continue;
        }
        pcie->memWrite(EP_MSI_MARKER, mark, 4, 0, rid, SEND);

        // The MSI: one DW, Message Data in bits 15:0 (6.1.4)
        PktData_t msg[4] = {(PktData_t)(data & 0xff), (PktData_t)(data >> 8), 0, 0};
        if (EpMsiOn(pcie, ptr))
        {
            pcie->memWrite(addr, msg, 4, 0, rid, SEND);
        }
    }
}

#endif
#endif
