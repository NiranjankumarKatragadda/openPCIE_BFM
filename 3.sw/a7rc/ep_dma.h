// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_dma.h: the endpoint's own requests, for the RC model's tester (Dma() in
// VUserMain2.cpp). Included by the endpoint program, VUserMain1.cpp, here and
// in openCologne-PCIE (the same file in both).
//
// When the RC writes EP_DMA_KICK to Interrupt Line, and Bus Master Enable is
// set (7.5.1.1): EP_DMA_N writes of EP_DMA_BYTES to the RC's memory, then a
// read of each, the data compared. A mismatch, or a read not completed,
// stops the run. The RC holds its UpdateFCs meanwhile (HoldFc()), so the
// writes wait for credits (2.6.1).
//
// When it writes EP_CPL_KICK (CplRx() in VUserMain2.cpp): EP_CPL_N reads of
// EP_CPL_BYTES, read k at EP_CPL_BASE + k * 4 KB with tag k, which the RC
// answers in CplDs of 64 bytes, with UR, with CA, poisoned, or not at all.
// The endpoint as Requester (2.3.2, 7.5.1.2): UR sets Received Master Abort,
// CA Received Target Abort; a poisoned CplD Detected Parity Error, and Master
// Data Parity Error with Parity Error Response; a poisoned or an Unexpected
// Completion are Non-Fatal, logged without Role-Based Error Reporting only
// (Advisory with it, 6.2.3.2.4). A Completion Timeout (EP_CPL_TO_NS, 2.8) is
// Non-Fatal always: the endpoint does not send the request again
// (6.2.3.2.4.4); none while Completion Timeout Disable is set (Device Control
// 2). The data of a read that completed good is written back to EP_CPL_ECHO +
// k * 4 KB; a failed one's never.
//
// When it writes EP_CTO_KICK (CplTimeout() in VUserMain2.cpp): one read of
// EP_CPL_BYTES at EP_CTO_BASE, tag EP_CTO_TAG, which the RC never answers:
// its Completion Timeout alone.
//
// When it writes EP_PASS_KICK (CplPass() in VUserMain2.cpp): EP_PASS_N writes
// of EP_PASS_BYTES to EP_PASS_BASE, EP_PASS_GAP symbol times apart, each
// counted in its BAR0 at EP_PASS_COUNT once queued. A read of the count is
// answered behind the writes queued before it (2.4.1, D2a: a Completion
// must not pass a posted request), so the blocks it counts are in the RC's
// memory when its Completion arrives.
//
// When it writes EP_MRRS_KICK (Mrrs() in VUserMain2.cpp), again each time:
// EP_MRRS_BYTES read from EP_MRRS_BASE in reads of its Max_Read_Request_Size
// (Device Control, 7.8.4), then written back to EP_MRRS_ECHO in writes of its
// Max_Payload_Size.
//==========================================================================

#ifndef EP_DMA_H
#define EP_DMA_H

#define EP_DMA_KICK   0xd5
#define EP_DMA_BASE   0x00100000u
#define EP_DMA_N      48
#define EP_DMA_BYTES  64

#define EP_CPL_KICK   0xc5
#define EP_CPL_BASE   0x00200000u
#define EP_CPL_ECHO   0x00300000u
#define EP_CPL_N      5                         // good in 64-byte CplDs, UR, CA, poisoned, none
#define EP_CPL_BYTES  128
#define EP_CPL_TO_NS  100000                    // its Completion Timeout: 100 us (50 us to 50 ms, 2.8)

#define EP_CTO_KICK   0xc7
#define EP_CTO_BASE   0x00400000u
#define EP_CTO_TAG    5

#define EP_PASS_KICK  0xd7
#define EP_PASS_BASE  0x00500000u
#define EP_PASS_N     32
#define EP_PASS_BYTES 64
#define EP_PASS_COUNT 0x0f70u                   // BAR0 offset: the blocks written so far, big-endian
#define EP_PASS_GAP   100

#define EP_MRRS_KICK  0xd9
#define EP_MRRS_BASE  0x00600000u
#define EP_MRRS_ECHO  0x00700000u
#define EP_MRRS_BYTES 1024
#define EP_MRRS_TAG0  8                         // tags 8 to 15

#ifndef EP_DMA_CONSTANTS_ONLY                  // the tester takes the numbers only

#ifndef EP_ERR_USER
#define EP_ERR_USER
static uint32_t ep_err_user[ERR_EV_NUM];       // errors the user code logs, for EpErrMsg() (ep_err_msg.h)
#endif

static PktData_t ep_dma_buf[EP_DMA_N][EP_DMA_BYTES];
static int       ep_dma_blk[32], ep_dma_left[32];   // per tag: the block, bytes still to come
static int       ep_dma_errors = 0, ep_dma_lost = 0;
static bool      ep_dma_done   = false;

// The reads of EP_CPL_KICK: each one outstanding, the bytes still to come, its
// start, its data, and a good one to write back; the Status bits and the
// Non-Fatal errors to log
static bool      ep_cpl_on = false;
static bool      ep_cpl_out[EP_CPL_N], ep_cpl_echo[EP_CPL_N];
static int       ep_cpl_left[EP_CPL_N];
static uint64_t  ep_cpl_t0[EP_CPL_N];
static PktData_t ep_cpl_buf[EP_CPL_N][EP_CPL_BYTES];
static uint32_t  ep_cpl_status = 0;
static bool      ep_cpl_mdpe   = false;
static unsigned  ep_cpl_nf     = 0;
static unsigned  ep_cpl_to     = 0;             // Completion Timeouts: Non-Fatal, with or without RBER

// The read of EP_CTO_KICK, outstanding since
static bool      ep_cto_on  = false, ep_cto_out = false;
static uint64_t  ep_cto_t0  = 0;

// EP_PASS_KICK: done once; EP_MRRS_KICK: ready for the next kick (the RC wrote
// another value since), the reads under way: each one's offset, the bytes
// still to come, the data
static bool      ep_pass_done  = false;
static bool      ep_mrrs_armed = true, ep_mrrs_on = false;
static uint32_t  ep_mrrs_off[8], ep_mrrs_len[8];
static int       ep_mrrs_left  = 0;
static PktData_t ep_mrrs_buf[EP_MRRS_BYTES];

// The PCI Express Capability's Device Control (+ 8)
static uint32_t EpDevCtl(pcieModelClass *pcie)
{
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == 0x10)
        {
            return pcie->readConfigSpace(ptr + 8) & 0xffff;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0x2000;
}

// A Completion to an EP_MRRS_KICK read: its data in place, true when taken
static bool EpMrrsIn(const pPkt_t pkt)
{
    int tag = GET_CPL_TAG(pkt->data) & 0xff;
    if (!ep_mrrs_on || tag < EP_MRRS_TAG0 || tag >= EP_MRRS_TAG0 + 8)
    {
        return false;
    }
    if ((GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) != TL_CPLD || GET_CPL_STATUS(pkt->data) != CPL_SUCCESS)
    {
        return true;                            // a failed read: its bytes never come
    }
    uint32_t off = ep_mrrs_off[tag - EP_MRRS_TAG0] + ep_mrrs_len[tag - EP_MRRS_TAG0] - GET_CPL_BYTECOUNT(pkt->data);
    for (int i = 0; i < pkt->ByteCount && off + i < EP_MRRS_BYTES; i++)
    {
        ep_mrrs_buf[off + i] = GET_TLP_PAYLOAD_PTR(pkt->data)[i];
    }
    ep_mrrs_left -= pkt->ByteCount;
    return true;
}

// Completion Timeout Disable (Device Control 2 bit 4, the PCIe Capability + 28h)
static bool EpCtoDisabled(pcieModelClass *pcie)
{
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == 0x10)
        {
            return (pcie->readConfigSpace(ptr + 0x28) >> 4) & 1;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return false;
}

static bool EpCplIn(const pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (type != TL_CPL && type != TL_CPLD)
    {
        return false;
    }
    int tag = GET_CPL_TAG(pkt->data) & 0xff;
    if (tag >= EP_CPL_N || !ep_cpl_out[tag])
    {
        ep_cpl_nf++;                            // an Unexpected Completion (2.3.2): dropped
        return true;
    }
    int st = GET_CPL_STATUS(pkt->data);
    if (st == CPL_UNSUPPORTED)
    {
        ep_cpl_status |= 0x20000000u;           // Received Master Abort
    }
    else if (st == CPL_ABORT)
    {
        ep_cpl_status |= 0x10000000u;           // Received Target Abort
    }
    else if (type == TL_CPLD && (pkt->data[TLP_TYPE_BYTE_OFFSET + 2] & 0x40))
    {
        ep_cpl_status |= 0x80000000u;           // Detected Parity Error; the data not used
        ep_cpl_mdpe    = true;
        ep_cpl_nf++;
    }
    else if (type == TL_CPLD)
    {
        int off = EP_CPL_BYTES - (int)GET_CPL_BYTECOUNT(pkt->data);
        for (int i = 0; i < pkt->ByteCount && off >= 0 && off + i < EP_CPL_BYTES; i++)
        {
            ep_cpl_buf[tag][off + i] = GET_TLP_PAYLOAD_PTR(pkt->data)[i];
        }
        ep_cpl_left[tag] -= pkt->ByteCount;
        if (ep_cpl_left[tag] > 0)
        {
            return true;                        // more CplDs to come
        }
        ep_cpl_echo[tag] = true;
    }
    ep_cpl_out[tag] = false;
    return true;
}

// From the idle loop (EpDma()): the reads on the kick; then timeouts, the
// write-backs, the Status bits and Device Status
static void EpCplPoll(pcieModelClass *pcie, const int node)
{
    uint32_t rid = GetCompleterId(node) & 0xfff8;
    bool     cto = !EpCtoDisabled(pcie);       // the Completion Timeout runs
    if (!ep_cto_on && (pcie->readConfigSpace(0x3c) & 0xff) == EP_CTO_KICK && (pcie->readConfigSpace(0x04) & 4))
    {
        ep_cto_on  = true;                      // EP_CTO_KICK: one read, never answered
        ep_cto_out = true;
        ep_cto_t0  = GetLinkTimeNs(node);
        pcie->memRead(EP_CTO_BASE, EP_CPL_BYTES, EP_CTO_TAG, rid, SEND);
    }
    if (ep_cto_out && cto && GetLinkTimeNs(node) - ep_cto_t0 > EP_CPL_TO_NS)
    {
        ep_cto_out = false;                     // Completion Timeout (2.8)
        ep_cpl_to++;
    }
    if (!ep_cpl_on)
    {
        if ((pcie->readConfigSpace(0x3c) & 0xff) == EP_CPL_KICK && (pcie->readConfigSpace(0x04) & 4))
        {
            ep_cpl_on = true;
            for (int t = 0; t < EP_CPL_N; t++)
            {
                ep_cpl_out[t]  = true;
                ep_cpl_left[t] = EP_CPL_BYTES;
                ep_cpl_t0[t]   = GetLinkTimeNs(node);
                pcie->memRead(EP_CPL_BASE + t * 0x1000u, EP_CPL_BYTES, t, rid, SEND);
            }
            return;
        }
    }
    for (int t = 0; ep_cpl_on && t < EP_CPL_N; t++)
    {
        if (ep_cpl_out[t] && cto && GetLinkTimeNs(node) - ep_cpl_t0[t] > EP_CPL_TO_NS)
        {
            ep_cpl_out[t] = false;              // Completion Timeout (2.8)
            ep_cpl_to++;
        }
        if (ep_cpl_echo[t])
        {
            ep_cpl_echo[t] = false;
            pcie->memWrite(EP_CPL_ECHO + t * 0x1000u, ep_cpl_buf[t], EP_CPL_BYTES, 0, rid, SEND);
        }
    }
    if (ep_cpl_status)
    {
        uint32_t cmd = pcie->readConfigSpace(0x04);
        pcie->writeConfigSpace(0x04, cmd | ep_cpl_status | ((ep_cpl_mdpe && (cmd & 0x40)) ? 0x01000000u : 0));
        ep_cpl_status = 0;
        ep_cpl_mdpe   = false;
    }
    if (ep_cpl_nf || ep_cpl_to)
    {
        for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
        {
            uint32_t cap = pcie->readConfigSpace(ptr);
            if ((cap & 0xff) == 0x10)
            {
                // no Role-Based Error Reporting: all Non-Fatal; with it, the
                // Completion Timeouts only (not sent again, 6.2.3.2.4.4)
                unsigned nf = ep_cpl_to + (((pcie->readConfigSpace(ptr + 4) >> 15) & 1) ? 0 : ep_cpl_nf);
                if (nf)
                {
                    pcie->writeConfigSpace(ptr + 8, pcie->readConfigSpace(ptr + 8) | 0x00020000);
                    ep_err_user[ERR_EV_NF] += nf;
                }
                break;
            }
            ptr = (cap >> 8) & 0xfc;
        }
        ep_cpl_nf = ep_cpl_to = 0;
    }
}

// A Completion to a DMA read: compared, true when taken (from VUserInput_1)
static bool EpDmaCpl(const pPkt_t pkt)
{
    if (pkt->seq != DLLP_SEQ_ID && EpMrrsIn(pkt))
    {
        return true;
    }
    if (pkt->seq != DLLP_SEQ_ID && ep_cpl_on)
    {
        return EpCplIn(pkt);
    }
    if (pkt->seq == DLLP_SEQ_ID || (GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) != TL_CPLD)
    {
        return false;
    }
    int tag = GET_CPL_TAG(pkt->data) & 0x1f;
    if (ep_dma_left[tag] <= 0)
    {
        return false;
    }
    int off = EP_DMA_BYTES - (int)GET_CPL_BYTECOUNT(pkt->data);
    if (off < 0)                        // a Byte Count above the block
    {
        ep_dma_errors++;
        return true;
    }
    for (int i = 0; i < pkt->ByteCount && off + i < EP_DMA_BYTES; i++)
    {
        if ((GET_TLP_PAYLOAD_PTR(pkt->data)[i] & 0xff) != ep_dma_buf[ep_dma_blk[tag]][off + i])
        {
            ep_dma_errors++;
        }
    }
    ep_dma_left[tag] -= pkt->ByteCount;
    return true;
}

// Waits 'ticks' symbol times, following the link (the program's own idle)
typedef void (*ep_idle_t)(const int ticks, const int node);

// EP_PASS_KICK: the writes, each counted once queued (call from the idle loop)
static void EpPass(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    if (ep_pass_done || (pcie->readConfigSpace(0x3c) & 0xff) != EP_PASS_KICK || !(pcie->readConfigSpace(0x04) & 4))
    {
        return;
    }
    ep_pass_done = true;
    uint32_t  rid  = GetCompleterId(node) & 0xfff8;
    uint32_t  bar0 = pcie->readConfigSpace(0x10) & ~0xfu;
    PktData_t buf[EP_PASS_BYTES];
    for (unsigned b = 0; b < EP_PASS_N; b++)
    {
        for (unsigned i = 0; i < EP_PASS_BYTES; i++)
        {
            buf[i] = (PktData_t)((b * 29 + i * 13 + 7) & 0xff);
        }
        pcie->memWrite(EP_PASS_BASE + b * EP_PASS_BYTES, buf, EP_PASS_BYTES, 0, rid, SEND);
        pcie->writeRamWord(bar0 + EP_PASS_COUNT, b + 1);   // counted once queued: a Completion goes behind it
        idle(EP_PASS_GAP, node);
    }
}

// EP_MRRS_KICK: the reads, each at most Max_Read_Request_Size, then the data
// written back in writes of Max_Payload_Size (call from the idle loop)
static void EpMrrs(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    bool kick = (pcie->readConfigSpace(0x3c) & 0xff) == EP_MRRS_KICK && (pcie->readConfigSpace(0x04) & 4);
    if (!kick)
    {
        ep_mrrs_armed = true;
        return;
    }
    if (!ep_mrrs_armed)
    {
        return;
    }
    ep_mrrs_armed = false;
    uint32_t dc   = EpDevCtl(pcie);
    uint32_t mrrs = 128u << (((dc >> 12) & 7) > 5 ? 5 : ((dc >> 12) & 7));
    uint32_t mps  = 128u << (((dc >> 5) & 7) > 5 ? 5 : ((dc >> 5) & 7));
    uint32_t rid  = GetCompleterId(node) & 0xfff8;
    ep_mrrs_on    = true;
    ep_mrrs_left  = EP_MRRS_BYTES;
    for (uint32_t off = 0, k = 0; off < EP_MRRS_BYTES; off += mrrs, k++)
    {
        uint32_t len = (EP_MRRS_BYTES - off < mrrs) ? EP_MRRS_BYTES - off : mrrs;
        int      tag = EP_MRRS_TAG0 + (k & 7);
        for (int n = 0; k >= 8 && n < 20000 && ep_mrrs_left > (int)(EP_MRRS_BYTES - (k - 8) * mrrs - mrrs); n++)
        {
            idle(10, node);                     // its tag again once the read 8 before it is in
        }
        ep_mrrs_off[k & 7] = off;
        ep_mrrs_len[k & 7] = len;
        pcie->memRead(EP_MRRS_BASE + off, len, tag, rid, SEND);
    }
    for (int n = 0; ep_mrrs_left > 0 && n < 20000; n++)
    {
        idle(10, node);
    }
    ep_mrrs_on = false;
    for (uint32_t off = 0; ep_mrrs_left <= 0 && off < EP_MRRS_BYTES; off += mps)
    {
        uint32_t len = (EP_MRRS_BYTES - off < mps) ? EP_MRRS_BYTES - off : mps;
        pcie->memWrite(EP_MRRS_ECHO + off, ep_mrrs_buf + off, len, 0, rid, SEND);
    }
}

// The DMA, once asked (call from the idle loop)
static void EpDma(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    EpCplPoll(pcie, node);
    EpPass(pcie, node, idle);
    EpMrrs(pcie, node, idle);
    if (ep_dma_done || (pcie->readConfigSpace(0x3c) & 0xff) != EP_DMA_KICK || !(pcie->readConfigSpace(0x04) & 4))
    {
        return;
    }
    ep_dma_done = true;

    uint32_t rid = GetCompleterId(node) & 0xfff8;
    for (int b = 0; b < EP_DMA_N; b++)
    {
        for (int i = 0; i < EP_DMA_BYTES; i++)
        {
            ep_dma_buf[b][i] = (PktData_t)((b * 37 + i * 11 + 5) & 0xff);
        }
        pcie->memWrite(EP_DMA_BASE + b * EP_DMA_BYTES, ep_dma_buf[b], EP_DMA_BYTES, 0, rid, SEND);
    }
    for (int b = 0; b < EP_DMA_N; b++)
    {
        int tag = b & 0x1f;
        for (int n = 0; ep_dma_left[tag] > 0 && n < 20000; n++)
        {
            idle(10, node);
        }
        ep_dma_lost += ep_dma_left[tag] > 0;   // its tag needed again: that read is lost
        ep_dma_blk[tag]  = b;
        ep_dma_left[tag] = EP_DMA_BYTES;
        pcie->memRead(EP_DMA_BASE + b * EP_DMA_BYTES, EP_DMA_BYTES, tag, rid, SEND);
    }
    int left = 0;
    for (int n = 0; n < 20000; n++)
    {
        left = 0;
        for (int t = 0; t < 32; t++)
        {
            left += ep_dma_left[t] > 0;
        }
        if (!left)
        {
            break;
        }
        idle(10, node);
    }
    VPrint("===> EP DMA: %d writes, %d reads of %d bytes: %d byte(s) wrong, %d read(s) not completed\n", EP_DMA_N,
           EP_DMA_N, EP_DMA_BYTES, ep_dma_errors, left + ep_dma_lost);
    if (ep_dma_errors || left || ep_dma_lost)
    {
        VPrint("**** ERROR: EP DMA failed\n");
        VWrite(PVH_FATAL, 0, 0, node);
    }
}

#endif
#endif
