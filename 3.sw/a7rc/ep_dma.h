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
// Completion and a Completion Timeout (EP_CPL_TO_NS, 2.8) are Non-Fatal,
// logged without Role-Based Error Reporting only (Advisory with it,
// 6.2.3.2.4). The data of a read that completed good is written back to
// EP_CPL_ECHO + k * 4 KB; a failed one's never.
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
    if (!ep_cpl_on)
    {
        if ((pcie->readConfigSpace(0x3c) & 0xff) != EP_CPL_KICK || !(pcie->readConfigSpace(0x04) & 4))
        {
            return;
        }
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
    for (int t = 0; t < EP_CPL_N; t++)
    {
        if (ep_cpl_out[t] && GetLinkTimeNs(node) - ep_cpl_t0[t] > EP_CPL_TO_NS)
        {
            ep_cpl_out[t] = false;              // Completion Timeout (2.8)
            ep_cpl_nf++;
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
    if (ep_cpl_nf)
    {
        for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
        {
            uint32_t cap = pcie->readConfigSpace(ptr);
            if ((cap & 0xff) == 0x10)
            {
                if (!((pcie->readConfigSpace(ptr + 4) >> 15) & 1))   // no Role-Based Error Reporting: Non-Fatal
                {
                    pcie->writeConfigSpace(ptr + 8, pcie->readConfigSpace(ptr + 8) | 0x00020000);
                    ep_err_user[ERR_EV_NF] += ep_cpl_nf;
                }
                break;
            }
            ptr = (cap >> 8) & 0xfc;
        }
        ep_cpl_nf = 0;
    }
}

// A Completion to a DMA read: compared, true when taken (from VUserInput_1)
static bool EpDmaCpl(const pPkt_t pkt)
{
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

// The DMA, once asked (call from the idle loop)
static void EpDma(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    EpCplPoll(pcie, node);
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
