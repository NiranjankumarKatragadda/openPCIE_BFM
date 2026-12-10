// SPDX-FileCopyrightText: 2025-2026 Chili.CHIPS
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// Copyright (c) 2025-2026 Chili.CHIPS
//--------------------------------------------------------------------------
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
// notice, this list of conditions and the following disclaimer in the
// documentation and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
// contributors may be used to endorse or promote products derived
// from this software without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
// LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//              https://opensource.org/license/bsd-3-clause
//--------------------------------------------------------------------------
// Description:
//   The Artix-7 RC model (make RC=model, tb_rc.sv): pcieVHost on node 2 as
//   the root complex, set up the way the Artix-7 PCIE_2_1 root port behaves
//   on the link (5.sim/README.md, "Profile: Artix-7 RC against pcieVHost").
//   It trains the link, brings up flow control, then runs our RC firmware
//   (3.sw/RC-direct): the same requests, paced as the firmware sends them
//   through the hard macro. It checks every Completion: tag, Requester ID,
//   status, byte count, and the values read back. With A7RC=1 one request
//   is outstanding at a time, as with the firmware; the tester also sends
//   them back to back. make PROFILE=lite (A7RC_PROFILE) leaves out the
//   stimulus a Linux host never sends (FullOnly()).
//==========================================================================

#include <stdio.h>
#include <random>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <unistd.h>

#include "VProcClass.h"
#include "pcieModelClass.h"

extern "C"
{
#include "ltssm.h"
}

#include "a7rc_check.h"
#define EP_DMA_CONSTANTS_ONLY
#include "ep_dma.h"
#define EP_MSI_CONSTANTS_ONLY
#include "ep_msi.h"


// ---- Artix-7 RC profile -------------------------------------------------
// Polling.Active TS1: 1025 with real timers; 17 with SIM_FAST_TRAIN, which our
// hard macro runs use
#define A7RC_POLL_ACTIVE_TS1  17
#define A7RC_N_FTS            255
// Scrambling, as the lab RC: on the serial line, and at the PIPE against an
// endpoint that scrambles there (A7RC_PIPE_SCRAMBLE: openCologne-PCIE's EP
// RTL). Our hard macro and the pcieVHost endpoint scramble at the PIPE only on
// hardware (SIM_PIPE_CODING): against them the RC sets Disable Scrambling
#if defined(SIM_SERIAL) || defined(A7RC_PIPE_SCRAMBLE)
#define A7RC_TS_CTL           0x00
#else
#define A7RC_TS_CTL           0x08
#endif
#define A7RC_SKP_INTERVAL     1474  // symbols
#define A7RC_ACK_TICKS        92    // Ack 98 symbol times after the TLP's END: with the link, the hard macro's 222 ns at Gen2 (make HM_PROBE=1)
#define A7RC_ACK_TICKS_X4     64    // x4: under Table 3-6's 73 symbol times (Gen1; Gen2 124) with the Ack's own; the hard macro's not measured
static int a7rc_ack_ticks = A7RC_ACK_TICKS;   // by the link's width (VUserMain2())
static bool a7rc_x4       = false;            // a x4 link (VUserMain2())
// Rates the RC advertises: 1 or 2 (make SIM_RC_GEN)
#ifndef RC_GEN
#define RC_GEN 2
#endif

// The tester may reverse its lanes (make SIM_LANE_REV=rc or both)
#ifndef LANE_REV_RC
#define LANE_REV_RC 0
#endif

// The tester: TS counts and idle times up to so many more than the least (SetLtssmVary())
#define A7RC_VARY             8

#define START_MAX_US          100   // the start-up offset, at most (seeds other than 1)
#define A7RC_CFG_IDLE_TICKS   17    // L0 (InitLinkGen() returns) to the Configuration.Idle SKP
#define A7RC_INITFC_TICKS     88    // then to the first InitFC: 657 ns after the last training TS
#define A7RC_P_HDR_CR         32
#define A7RC_P_DATA_CR        437
#define A7RC_NP_HDR_CR        12
#define A7RC_NP_DATA_CR       24    // Cpl: infinite, the model's default

// Mode: 0 (default), the tester: the lab RC's sequence, then stimulus it
// never sends but the spec allows (Stress()); 1 (make A7RC=1), literal:
// only what the lab RC sends
#ifndef A7RC_LITERAL
#define A7RC_LITERAL          0
#endif

// ---- the RC firmware (3.sw/RC-direct/main.c, 3.sw/common/pcie.c) ---------
#define FW_REQUESTER_ID       0x10ee
#define FW_EP                 (1 << 24)     // Configuration address: bus 1, device 0, function 0
#define FW_WINDOW_BASE        0x80000000    // the window the BARs are placed in
#define FW_WINDOW_SIZE        0x80000000
// -DA7RC_BAR64_HI: a 64-bit BAR other than BAR0 placed in the window 4 GB up,
// Address[63:32] 1: requests to it in 4-DW headers (not the lab firmware's way)
#ifdef A7RC_BAR64_HI
#define FW_BAR64_HI           1u
#else
#define FW_BAR64_HI           0u
#endif
#define FW_TEST_DATA         0x00000006    // the self-test: written to BAR0, read back
#define FW_NUM_BARS           6
#define FW_CRS_RETRIES        100

#define CFG_ID                0x00
#define CFG_COMMAND           0x04
#define CFG_BAR0              0x10
#define CMD_MEM_BUS_MASTER    0x00000006

// Results, as the firmware writes them to PCIE_RESULT
#define RESULT_PASS           0x0000face
#define RESULT_FAIL           0x0000dead
#define RESULT_NO_DEVICE      0xbad00000
#define RESULT_CFG_FAILED     0xbad00002
#define RESULT_BAR0_FAILED    0xbad00003

#define CPL_TIMEOUT           8             // not a PCIE status: no Completion

// Firmware time, measured with the hard macro and eduBOS5: ns from the END of
// the endpoint's last TLP to the STP of the next request, at Gen2. At Gen1 the
// hard macro adds FW_GEN1_NS to each
// The first request, from L0 (the last training TS): the SOC leaves reset at
// DL_Active (core_rst_n follows trn_link_up), boots, then waits STARTUP_US.
// The firmware of our runs is built with SIM=1: STARTUP_US 75. On hardware it
// is 100000 (100 ms, 6.6.1), timed with rdcycle
#define FW_FIRST_NS           80958
#define FW_FIRST_GEN1_NS      74      // more at Gen1
#define FW_GEN1_NS            996
#define FW_CMD_OFF_NS         12172   // ID read, then Command = 0
#define FW_BAR_FIRST_NS       10084   // Command = 0, then BAR0 all ones
#define FW_SIZE_RD_NS         8996    // a BAR all ones, then its read back
#define FW_HI_RD_NS           9060    // the same, upper half of a 64-bit BAR
#define FW_PLACE_NS           14452   // read back, then the BAR's base
#define FW_HI_ONES_NS         12892   // read back, then the upper half all ones
#define FW_PARK_NS            12716   // upper half read back, then the lower half parked at 0
#define FW_PARK_HI_NS         9812    // then the upper half, parked above 4 GB
#define FW_NEXT_PLACED_NS     10724   // a BAR placed, then the next one all ones
#define FW_NEXT_BAR0_NS       256     // more, after BAR0
#define FW_NEXT_PARKED_NS     10484   // a 64-bit BAR parked, then the next one all ones
#define FW_NEXT_EMPTY_NS      12556   // a BAR not implemented, then the next one all ones
#define FW_CMD_ON_NS          12732   // the last BAR, then Command = Memory + Bus Master
#define FW_MWR_NS             6292    // then the self-test write
#define FW_MRD_NS             3984    // its read, from the write's STP: no Completion between
// Not measured: our endpoint takes none of these paths. They take the time of
// the nearest one above: an I/O BAR, a 64-bit BAR placed, a BAR that does not
// fit
#define FW_CRS_NS             373876  // CRS, then the request again (make SIM_FAULT=crs): CRS_WAIT_US, 374 in the SIM=1 build

// The model's own latency, taken off the firmware times: from a Completion's
// END on the wire to VUserInput_2(), plus from a request call to its STP;
// and from the last training TS on the wire to InitLinkGen()'s return, plus
// that call-to-STP time
#define FW_MODEL_RX_TX_NS     ((GetLinkSpeed(rc_node) == 1) ? 24 : 8)
#define FW_MODEL_L0_NS        194

// ---- the endpoint: what the checks expect ---------------------------------
// Another project's endpoint brings its own, -DA7RC_EP_EXPECT='"file.h"', with
// EP_VENDOR_ID, EP_DEVICE_ID and ep_bar_size[FW_NUM_BARS]. The default is ours,
// usercode/VUserMain1.cpp
#ifdef A7RC_EP_EXPECT
#include A7RC_EP_EXPECT
#else
#define EP_VENDOR_ID          0x14fc
#define EP_DEVICE_ID          0x0002

// BAR sizing reads: BAR0 4 KB, BAR1 1 KB, 32-bit; BAR2/3 64-bit 8 GB, prefetchable;
// BAR4, BAR5 not implemented
static const uint32_t ep_bar_size[FW_NUM_BARS] = {0xfffff000, 0xfffffc00, 0x0000000c, 0xfffffffe, 0x00000000, 0x00000000};
#endif

// The tester's largest request, in DWs. An endpoint whose registers take less
// than a whole packet says so in its file (EP_MAX_DW 1: registers of one DW)
#ifndef EP_MAX_DW
#define EP_MAX_DW             1024
#endif

// The tester's memory requests stay in the first EP_SCRATCH_BYTES of each
// BAR. Ours is memory throughout; another project's endpoint sets its own,
// else only what Stress() writes
#ifndef EP_SCRATCH_BYTES
#ifdef A7RC_EP_EXPECT
#define EP_SCRATCH_BYTES      32
#else
#define EP_SCRATCH_BYTES      4096
#endif
#endif

// The firmware's Completion wait (CPL_TIMEOUT_US 2180 in the SIM=1 build):
// from the request's STP to its 0xBAD00002 (make SIM_FAULT=nocpl)
#define FW_CPL_TIMEOUT_NS     2178670

static int          rc_node   = 2;     // set by VUserMain2()
static int          tx_tag    = 0;     // the firmware's request count: tag = its low 5 bits
static bool         gen1_seen = false; // the link ran at Gen1 while the firmware ran

// The last Completion: count, tag, Requester ID, status, byte count and data,
// and the link time it came in
static int      cpl_count  = 0;
static int      cpl_tag    = 0;
static int      cpl_rid    = 0;
static int      cpl_status = 0;
static int      cpl_bytes  = 0;
static uint8_t  cpl_data[4096];
static int      cpl_mark   = 0;            // cpl_count before the request WaitForCpl() waits for
static unsigned pme_acks   = 0;            // PME_TO_Ack Messages from the endpoint (Messages())

// The tag of the next request that waits in WaitForCpl(). Taken before the
// request is sent: its Completion may come in while the RC is still sending
// it, behind the RC's own TLPs (memRead() returns once the TLP is out)
static int NewTag(void)
{
    cpl_mark = cpl_count;
    return tx_tag++ & 0x1f;
}
static uint64_t cpl_ns     = 0;
static uint64_t l0_ns      = 0;     // the link time training ended

// The read data of each Completion by its tag, and the tags seen: for
// requests sent back to back (Stress())
static uint32_t cpl_tag_data[32];
static uint32_t cpl_tag_seen = 0;

static int      errors     = 0;

// The BARs the firmware placed in the window: base and size (0: not placed)
static uint64_t bar_base[FW_NUM_BARS];
static uint32_t bar_size[FW_NUM_BARS];
static uint32_t bar_wr[FW_NUM_BARS];         // each BAR DW as the firmware left it, placed or parked
static bool     bar_wr_set[FW_NUM_BARS];

static void CfgWr32(pcieModelClass *pcie, const int reg, const uint32_t val, const int wait_ns, const char *what);

// The firmware's last write of a BAR DW, for Reenumerate()
static void BarWr(pcieModelClass *pcie, const int i, const uint32_t val, const int wait_ns, const char *what)
{
    CfgWr32(pcie, CFG_BAR0 + 4 * i, val, wait_ns, what);
    bar_wr[i]     = val;
    bar_wr_set[i] = true;
}

// Random stimulus: one seed for all of it, make SEED=N (A7RC_SEED)
static std::mt19937 rng;

static uint32_t Rand(const uint32_t n)
{
    return rng() % n;
}

// Profiles (make PROFILE=lite|full, A7RC_PROFILE; README, Profiles: lite and
// full): true, with a line, where the stimulus 'what' is full only and the
// profile is lite: the caller leaves it out
static inline bool FullOnly(const char *what)
{
    if (!ChkLite())
    {
        return false;
    }
    VPrint("===> RC model: %s not tried: full profile only (PROFILE=lite)\n", what);
    return true;
}

// Stimulus coverage: how often each kind ran, printed at the end
enum
{
    S_FW, S_CFG_RD, S_CFG_WR, S_B2B_WR, S_B2B_RD, S_FILL, S_MIX_WR, S_MIX_RD, S_MULTI_DW, S_PARTIAL_BE, S_AT_4KB,
    S_GAP_NONE, S_GAP_RANDOM, S_BURST, S_OUT_MAX, S_UR_NP, S_UR_P, S_VDM1, S_ERR_CLR, S_ECRC, S_POISON, S_TC_ATTR, S_NAK, S_ACK_HOLD, S_ACK_SLOW, S_BURST_WR, S_BURST_ROUND, S_BAD_LCRC, S_DUP, S_BAD_DLLP,
    S_DROP, S_NULLIFY, S_SEQ_SKIP, S_BAD_ECRC, S_ACK_UNSENT, S_NAK_ACKS, S_REPLAY_NUM, S_BAD_DISP, S_BAD_CODE, S_EP_REQ, S_FC_HOLD,
    S_SPEED, S_RETRAIN, S_RETRAIN_SPEED, S_ERR_EN, S_MALFORMED, S_OVERFLOW, S_SOAK_RD, S_SOAK_WR, S_STREAM_WR, S_STREAM_RD, S_STREAM_HOLD, S_IDLE_TO,
    S_MSI, S_LITEPCIE, S_LINK_CNT, S_LOCK_TO, S_NO_SKP, S_MSG_PME, S_MSG_SSPL, S_MSG_IGNORED,
    S_UR_MSE, S_UR_D3, S_UR_ATOMIC, S_SKP_LEN, S_TS_SHORT, S_BAD_FRAME, S_MAL_KIND, S_MAL_OPT, S_CPL_RX,
    S_RETRAIN_BURST, S_RETRAIN_DMA,
    S_DISABLE, S_HOT_RESET, S_LOOPBACK, S_COMPLIANCE, S_REENUM, S_D3_L1, S_L1_EXIT, S_L23, S_TX_L0S, S_DEV_NUM,
    S_RSVD_TLP, S_RSVD_ACK, S_MSG_TC,
    S_ZERO_LEN, S_BE_NC, S_CPL_TO, S_MSI_64,
    S_CPL_PASS, S_MRRS, S_PERST, S_NOISE,
    S_DLLP_RSVD, S_MSI_BE, S_MSI_OFF, S_MPS_OVER, S_CPL_UNEXP, S_CSR_RD, S_LP_STOP, S_LP_SHORT, S_REQ_D3,
    S_NUM
};

static const char *stim_name[S_NUM] =
{
    "lab RC firmware requests", "config sweep reads", "config sweep writes", "back-to-back writes",
    "back-to-back reads", "mix: fill writes", "mix: writes", "mix: reads", "mix: more than 1 DW", "mix: partial Byte Enables",
    "mix: ending at a 4 KB boundary", "mix: no gap before", "mix: a random gap before", "mix: bursts (4-12, mostly reads)",
    "mix: most requests outstanding", "unsupported: non-posted (UR)",
    "unsupported: posted (dropped)", "vendor message type 1 (dropped)", "error status cleared (RW1C)", "ECRC (TD 1) requests",
    "poisoned writes", "reads with TC 1-7, RO/NS", "Naks of good TLPs", "Acks held past the replay timer", "Acks late within the limit", "posted burst: writes", "posted burst: rounds read back",
    "TLPs with a bad LCRC", "duplicate TLPs", "DLLPs with a bad CRC", "the endpoint's TLPs lost",
    "nullified TLPs", "sequence numbers skipped", "TLPs with a bad ECRC", "Acks for a TLP never sent", "Naks that acknowledge", "Acks held through a REPLAY_NUM rollover", "TLPs with a disparity error (serial)", "TLPs whose END is a code error (serial)",
    "the endpoint's requests (DMA)",
    "UpdateFCs held (credit starvation)", "speed changes, reads outstanding",
    "Recovery at a random point", "... with a speed change", "error Messages enabled (Device Control)",
    "writes over Max_Payload_Size (Malformed)", "posted writes lost to an overflow",
    "soak: reads", "soak: writes", "stream: writes", "stream: reads", "stream: reads, the Acks held", "Recovery.Idle without Idle data (IDLE_TO=1)",
    "MSI doorbells (MSI)", "LitePCIe DMA buffers, each way", "link counters compared", "Recovery.RcvrLock disturbed for 24 ms (LOCK_TO=1)", "SKP Ordered Sets stopped (NO_SKP=1)",
    "PME_Turn_Off (PME_TO_Ack)", "Set_Slot_Power_Limit (captured)", "Unlock, Ignored Messages (dropped)",
    "Memory Space Enable 0: requests (UR)", "D3hot: memory requests (UR)", "AtomicOps unsupported (UR)",
    "SKP Ordered Sets of 1, 2, 4, 5 SKP", "Recoveries with TS cut short", "TLPs with a framing error",
    "Malformed TLPs (must be dropped)", "Malformed by an optional check", "the endpoint's reads: odd Completions",
    "Recovery, bursts in flight", "Recovery, the LitePCIe DMA running",
    "Link Disable (Disabled, Detect)", "Hot Reset", "Loopback, the RC as master", "Polling.Compliance (COMPLIANCE=1)",
    "enumerated again after a reset", "D3hot: L1 entered (PM_Enter_L1)", "L1 left for a TLP (Recovery)",
    "L2/L3 Ready (PM_Enter_L23)", "the RC's Tx_L0s", "Type 0 Cfg to Device Numbers 7, 5",
    "requests with reserved bits set", "Acks with reserved bits set", "PM/Error Messages on TC 1-7 (Malformed)",
    "zero-length reads and writes", "non-contiguous Byte Enables", "the endpoint's requests never completed",
    "MSIs to a 64-bit Message Address",
    "reads behind the endpoint's writes (D2a)", "the endpoint's reads, MRRS 128 or 256", "PERST# (Fundamental Reset)",
    "line noise, each way (NOISE=US)",
    "DLLPs of a reserved Type or VC1", "doorbells with partial Byte Enables", "MSI/Bus Master Enable off, an MSI waiting",
    "Max_Payload_Size over Supported", "Unexpected Completions, nothing read", "LitePCIe register reads, > 1 DW or partial",
    "LitePCIe Writer stopped mid-transfer", "LitePCIe descriptors of 4 bytes", "D3hot, the DMA running",
};

static unsigned stim[S_NUM];

// The firmware's halt(): thrown with the result marker
struct Halt
{
    uint32_t marker;
};

// make CASE=<name>: the testcases ran, the rest left out
struct Done
{
};

// The endpoint answers no more: the tester ends, and the run with a verdict,
// not at the test bench's time limit. At the third request in a row of stages
// without its Completion, or at once where many wait and none moves
struct Silent
{
    const char *where;
};

#define CPL_LOST_MAX          3

static bool tester_on = false;          // the lab firmware has its own timeouts
static int  cpl_lost  = 0;

static void CplLost(const char *where, const bool all = false)
{
    if (tester_on && (all || ++cpl_lost >= CPL_LOST_MAX))
    {
        throw Silent{where};
    }
}

static uint32_t ReqMax(const uint32_t bytes)
{
    return (bytes > 4 * EP_MAX_DW) ? 4 * EP_MAX_DW : bytes;
}

// openPCIE: the reset level, read in a delta cycle (no clock). Upstream waited
// for an interrupt on the release edge, registered after the setup: an
// earlier release was lost, and the model waited for ever (issue 57)
static bool InReset(VProc *vp)
{
    unsigned rst;

    vp->read(RESET_STATE, &rst, 1);
    return rst & 1;
}

//-------------------------------------------------------------
// VUserInput_2()
//
// Keeps the fields of each Completion for WaitForCpl()
//-------------------------------------------------------------

extern "C" void CalcLcrc(PktData_t *pkt);

// CplRx(): the RC's memory off (CONFIG_DISABLE_MEM), the endpoint's reads of
// EP_CPL_BASE come here, and the RC answers read k: 0 in CplDs of 64 bytes (a
// Root Port's RCB, 2.3.1.1), 1 UR, 2 CA, 3 a poisoned CplD, 4 none. Its
// write-backs to EP_CPL_ECHO are compared
static bool            cplrx_on    = false;
static pcieModelClass *cplrx_pcie  = NULL;
static int             cplrx_reads = 0;
static int             cplrx_tag0  = -1;
static uint32_t        cplrx_rid0  = 0;
static unsigned        cplrx_echo[EP_CPL_N];
static bool            cplrx_bad[EP_CPL_N];

static PktData_t CplRxByte(const int k, const int i)
{
    return (PktData_t)((k * 29 + i * 7 + 3) & 0xff);
}

static void CplRxIn(const pPkt_t pkt)
{
    int      type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    uint64_t addr = GET_TLP_ADDRESS(pkt->data);
    bool     rd   = type == TL_MRD32 || type == TL_MRD64;
    int      k    = (int)((addr - (rd ? EP_CPL_BASE : EP_CPL_ECHO)) >> 12);
    if ((!rd && type != TL_MWR32 && type != TL_MWR64) || k < 0 || k >= EP_CPL_N)
    {
        VPrint("**** ERROR: RC model: the endpoint's TLP of type 0x%02x at 0x%llx while its reads are answered\n", type,
               (unsigned long long)addr);
        errors++;
        return;
    }
    if (!rd)
    {
        cplrx_echo[k]++;
        for (int i = 0; i < pkt->ByteCount; i++)
        {
            cplrx_bad[k] |= pkt->ByteCount != EP_CPL_BYTES || (GET_TLP_PAYLOAD_PTR(pkt->data)[i] & 0xff) != CplRxByte(k, i);
        }
        return;
    }
    PktData_t d[EP_CPL_BYTES];
    for (int i = 0; i < EP_CPL_BYTES; i++)
    {
        d[i] = CplRxByte(k, i);
    }
    int      tag = GET_TLP_TAG(pkt->data);
    uint32_t rid = GET_TLP_RID(pkt->data);
    int      dw  = EP_CPL_BYTES / 4;
    cplrx_reads++;
    switch (k)
    {
    case 0:                                     // good, in two CplDs
        cplrx_tag0 = tag;
        cplrx_rid0 = rid;
        cplrx_pcie->partCompletionDelay(addr, d, CPL_SUCCESS, 0xf, 0xf, dw, dw / 2, tag, FW_REQUESTER_ID, rid, false, false, true);
        cplrx_pcie->partCompletionDelay(addr + 64, &d[64], CPL_SUCCESS, 0xf, 0xf, dw / 2, dw / 2, tag, FW_REQUESTER_ID, rid, false,
                                        false, true);
        break;
    case 1:
    case 2:
        cplrx_pcie->partCompletionDelay(0, NULL, (k == 1) ? CPL_UNSUPPORTED : CPL_ABORT, 0, 0, 0, 0, tag, FW_REQUESTER_ID, rid,
                                        false, false, true);
        break;
    case 3:
    {
        PktData_t *p = cplrx_pcie->partCompletionDelay(addr, d, CPL_SUCCESS, 0xf, 0xf, dw, dw, tag, FW_REQUESTER_ID, rid, false,
                                                       false, true);
        p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x40;    // poisoned
        CalcLcrc(p);
        break;
    }
    default:
        ChkCplLost(tag);                        // never answered: its Completion Timeout
        break;
    }
}

// CtoWindow(): the RC's memory off, the endpoint's requests come here, and
// none is answered (its Completion Timeout, TL.CPL-TO); its posted writes
// counted, not stored
static bool     cto_drop    = false;
static unsigned cto_dropped = 0, cto_posted = 0;

static void CtoIn(const pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (type == TL_MWR32 || type == TL_MWR64)
    {
        cto_posted++;
        return;
    }
    cto_dropped++;
    ChkCplLost(GET_TLP_TAG(pkt->data));
}

static void VUserInput_2(pPkt_t pkt, int status, void* usrptr)
{
    // a packet the Data Link Layer dropped (a bad LCRC, a length its framing
    // does not match: line noise, Noise()), nullified: not the endpoint's TLP
    if (status & (PKT_STATUS_BAD_LCRC | PKT_STATUS_NULLIFIED))
    {
        DISCARD_PACKET(pkt);
        return;
    }
    if (pkt->seq != DLLP_SEQ_ID && (cplrx_on || cto_drop) && ((GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) & 0x1e) != 0x0a &&
        ((GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) & 0x38) != 0x30)
    {
        if (cto_drop)
        {
            CtoIn(pkt);                         // a request of the endpoint's (CtoWindow())
        }
        else
        {
            CplRxIn(pkt);                       // a request of the endpoint's (CplRx())
        }
        DISCARD_PACKET(pkt);
        return;
    }
    if (pkt->seq != DLLP_SEQ_ID)
    {
        int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;

        if (type == TL_CPL || type == TL_CPLD || type == TL_CPLLK || type == TL_CPLDLK)   // CplLk: an MRdLk's UR
        {
            cpl_tag    = GET_CPL_TAG(pkt->data);
            cpl_rid    = (pkt->data[CPL_RID_OFFSET] << 8) | pkt->data[CPL_RID_OFFSET + 1];
            cpl_status = GET_CPL_STATUS(pkt->data);
            cpl_bytes  = pkt->ByteCount;
            cpl_ns     = GetLinkTimeNs(rc_node);

            for (int idx = 0; idx < pkt->ByteCount && idx < (int)sizeof(cpl_data); idx++)
            {
                cpl_data[idx] = GET_TLP_PAYLOAD_PTR(pkt->data)[idx];
            }
            cpl_tag_data[cpl_tag & 0x1f] = (cpl_bytes >= 4) ? (((uint32_t)cpl_data[0] << 24) | (cpl_data[1] << 16) |
                                                         (cpl_data[2] << 8) | cpl_data[3]) : 0;
            cpl_tag_seen |= 1u << (cpl_tag & 0x1f);
            cpl_count++;
        }
        else if ((type & 0x38) == 0x30 &&
                 (pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_ERR_COR || pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_ERR_NONFATAL ||
                  pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_ERR_FATAL))
        {
            // the endpoint's error Messages, which the checker judges (TL.ERR-MSG)
        }
        else if ((type & 0x38) == 0x30 && pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_PME_TO_ACK)
        {
            // Messages(): routed Gather (5.3.3.2.1, Table 2-21), no data
            if (type != (TL_MSG | MSG_ROUTE_GATHER))
            {
                VPrint("**** ERROR: RC model: PME_TO_Ack with Fmt/Type 0x%02x, 0x%02x expected\n", type,
                       TL_MSG | MSG_ROUTE_GATHER);
                errors++;
            }
            pme_acks++;
        }
        else
        {
            VPrint("**** ERROR: RC model: unexpected TLP of type 0x%02x from the endpoint\n", type);
            errors++;
        }
    }

    DISCARD_PACKET(pkt);
}

//-------------------------------------------------------------
// FwWait()
//
// The firmware's time: waits until 'wait_ns' after link time 'from',
// less the model's own latency 'model_ns'
//-------------------------------------------------------------

static void FwWait(const uint64_t from, const int wait_ns, const int model_ns)
{
    while (GetLinkTimeNs(rc_node) + model_ns < from + wait_ns)
    {
        LinkIdle(1, rc_node);    // follows the endpoint into Recovery
        gen1_seen |= (GetLinkSpeed(rc_node) == 1);
    }
}

//-------------------------------------------------------------
// WaitForCpl()
//
// Waits for the Completion of the request with 'tag', and checks it:
// one Completion, its tag and Requester ID, and on success 'bytes' of data
// (0 for a write). Returns its status, or CPL_TIMEOUT.
//-------------------------------------------------------------

static int WaitForCpl(const int tag, const int bytes, const char *what)
{
    int      start   = cpl_mark;
    uint64_t sent_ns = GetLinkTimeNs(rc_node);

    while (cpl_count == start)
    {
        if (GetLinkTimeNs(rc_node) >= sent_ns + FW_CPL_TIMEOUT_NS)
        {
            VPrint("**** ERROR: RC model: no Completion for %s (tag %d)\n", what, tag);
            errors++;
            CplLost("a single request");
            return CPL_TIMEOUT;
        }
        LinkIdle(1, rc_node);
        gen1_seen |= (GetLinkSpeed(rc_node) == 1);
    }

    if (cpl_count != start + 1 || cpl_tag != tag || cpl_rid != FW_REQUESTER_ID ||
        (cpl_status == CPL_SUCCESS && cpl_bytes != bytes))
    {
        VPrint("**** ERROR: RC model: %s: %d Completion(s), tag %d (expected %d), Requester ID 0x%04x, status %d, %d bytes (expected %d)\n",
               what, cpl_count - start, cpl_tag, tag, cpl_rid, cpl_status, cpl_bytes, bytes);
        errors++;
    }

    return cpl_status;
}

//-------------------------------------------------------------
// Request()
//
// pcie_request(): one non-posted request, 'wait_ns' of firmware time
// after the endpoint's last TLP, and its Completion. Re-issued, with a
// new tag, while the endpoint answers CRS. Configuration data travels
// little-endian (the firmware's bswap32()), memory data big-endian.
// Returns the Completion Status; the data read in *rdata.
//-------------------------------------------------------------

static void LogRcTlp(const char *type, uint32_t addr, int len_dw, const PktData_t *data, int nbytes)
{
    static int enabled = -1;
    if (enabled < 0)
    {
        const char *env = getenv("RC_TLP_LOG");
        enabled = (env && env[0] == '1') ? 1 : 0;
    }
    if (!enabled)
    {
        return;
    }
    char hex[128] = "";
    int pos = 0;
    for (int i = 0; i < nbytes && pos < (int)sizeof(hex) - 3; i++)
    {
        pos += snprintf(hex + pos, sizeof(hex) - pos, "%02x", data[i]);
    }
    VPrint("RC_TLP type=%s addr=0x%08x len=%d data=%s\n", type, addr, len_dw, hex);
}

static int Request(pcieModelClass *pcie, const int type, const uint32_t addr, const uint32_t wdata,
                   uint32_t *rdata, int wait_ns, const char *what)
{
    const bool cfg    = (type == TL_CFGRD0 || type == TL_CFGWR0);
    const int  bytes  = (type == TL_CFGWR0) ? 0 : 4;
    int        status = CPL_TIMEOUT;

    for (int retry = 0; retry <= FW_CRS_RETRIES; retry++)
    {
        FwWait(cpl_ns, wait_ns + ((GetLinkSpeed(rc_node) == 1) ? FW_GEN1_NS : 0), FW_MODEL_RX_TX_NS);

        int tag = NewTag();

        switch (type)
        {
        case TL_CFGRD0:
            LogRcTlp("CfgRd0", addr, 1, NULL, 0);
            pcie->cfgRead(addr, 4, tag, FW_REQUESTER_ID, SEND);
            break;
        case TL_CFGWR0:
        {
            PktData_t buf[4] = {(PktData_t)(wdata & 0xff), (PktData_t)((wdata >> 8) & 0xff),
                                (PktData_t)((wdata >> 16) & 0xff), (PktData_t)(wdata >> 24)};
            LogRcTlp("CfgWr0", addr, 1, buf, 4);
            pcie->cfgWrite(addr, buf, 4, tag, FW_REQUESTER_ID, SEND);
            break;
        }
        default:
            LogRcTlp("MRd32", addr, 1, NULL, 0);
            pcie->memRead(addr, 4, tag, FW_REQUESTER_ID, SEND);
            break;
        }

        status = WaitForCpl(tag, bytes, what);

        if (status != CPL_CRS)
        {
            break;
        }
        wait_ns = FW_CRS_NS;
    }

    if (status == CPL_SUCCESS && rdata)
    {
        *rdata = cfg ? (cpl_data[0] | (cpl_data[1] << 8) | (cpl_data[2] << 16) | ((uint32_t)cpl_data[3] << 24))
                     : (((uint32_t)cpl_data[0] << 24) | (cpl_data[1] << 16) | (cpl_data[2] << 8) | cpl_data[3]);
    }

    return status;
}

//-------------------------------------------------------------
// CfgWr32() / CfgRd32()
//
// The firmware's checked Configuration write and read: any status
// other than success halts it with RESULT_CFG_FAILED
//-------------------------------------------------------------

static void CfgWr32(pcieModelClass *pcie, const int reg, const uint32_t val, const int wait_ns, const char *what)
{
    if (Request(pcie, TL_CFGWR0, FW_EP | reg, val, NULL, wait_ns, what) != CPL_SUCCESS)
    {
        throw Halt{RESULT_CFG_FAILED};
    }
}

static uint32_t CfgRd32(pcieModelClass *pcie, const int reg, const int wait_ns, const char *what)
{
    uint32_t val = 0;

    if (Request(pcie, TL_CFGRD0, FW_EP | reg, 0, &val, wait_ns, what) != CPL_SUCCESS)
    {
        throw Halt{RESULT_CFG_FAILED};
    }

    return val;
}

static void Check(const char *what, const uint32_t got, const uint32_t expected)
{
    if (got != expected)
    {
        VPrint("**** ERROR: RC model: %s = 0x%08x, expected 0x%08x\n", what, got, expected);
        errors++;
    }
    else
    {
        VPrint("===> RC model: %s = 0x%08x\n", what, got);
    }
}

//-------------------------------------------------------------
// AssignBars()
//
// assign_bars(): sizes the six BARs and packs them into the window,
// in order; parks one that does not fit. Memory decoding is off
// meanwhile. Returns BAR0's address, 0 when BAR0 could not be placed.
// Also checks each sizing read against this endpoint (ep_bar_size).
//-------------------------------------------------------------

static uint32_t AssignBars(pcieModelClass *pcie)
{
    uint32_t next = 0;                         // first free offset in the window
    uint32_t bar0 = 0;
    int      wait = FW_BAR_FIRST_NS;           // firmware time to the next BAR, by the path through this one
    char     what[32];

    CfgWr32(pcie, CFG_COMMAND, 0, FW_CMD_OFF_NS, "Command off");

    for (int i = 0; i < FW_NUM_BARS; i++)
    {
        int reg = CFG_BAR0 + 4 * i;

        snprintf(what, sizeof(what), "BAR%d size", i);
        CfgWr32(pcie, reg, 0xffffffff, wait, what);
        uint32_t lo = CfgRd32(pcie, reg, FW_SIZE_RD_NS, what);
        Check(what, lo, ep_bar_size[i]);

        if (lo == 0)                           // not implemented
        {
            wait = FW_NEXT_EMPTY_NS;
            continue;
        }
        if (lo & 1)                            // I/O: left unassigned
        {
            BarWr(pcie, i, 0, FW_PLACE_NS, what);
            wait = FW_NEXT_PLACED_NS;
            continue;
        }

        bool     is64 = (((lo >> 1) & 3) == 2) && (i < FW_NUM_BARS - 1);
        uint32_t hi   = 0xffffffff;            // upper half of the size mask

        if (is64)
        {
            snprintf(what, sizeof(what), "BAR%d size", i + 1);
            CfgWr32(pcie, reg + 4, 0xffffffff, FW_HI_ONES_NS, what);
            hi = CfgRd32(pcie, reg + 4, FW_HI_RD_NS, what);
            Check(what, hi, ep_bar_size[i + 1]);
        }

        uint32_t size = ~(lo & 0xfffffff0) + 1; // 0 when 4 GB or more
        uint32_t base = 0;
        bool     fits = false;

        if (hi == 0xffffffff && size != 0 && size <= FW_WINDOW_SIZE)
        {
            base = (next + size - 1) & ~(size - 1);
            fits = (base <= FW_WINDOW_SIZE - size);
        }

        snprintf(what, sizeof(what), "BAR%d address", i);
        if (fits)
        {
            uint32_t up = (is64 && i > 0) ? FW_BAR64_HI : 0;   // Address[63:32]
            BarWr(pcie, i, FW_WINDOW_BASE + base, is64 ? FW_PARK_NS : FW_PLACE_NS, what);
            if (is64)
            {
                BarWr(pcie, i + 1, up, FW_PARK_HI_NS, what);
            }
            next = base + size;
            bar_base[i] = ((uint64_t)up << 32) + FW_WINDOW_BASE + base;
            bar_size[i] = size;
            if (i == 0)
            {
                bar0 = FW_WINDOW_BASE + base;
            }
            wait = is64 ? FW_NEXT_PARKED_NS : FW_NEXT_PLACED_NS + ((i == 0) ? FW_NEXT_BAR0_NS : 0);
        }
        else if (is64)
        {
            // Base = size (aligned to itself), but never below 4 GB
            BarWr(pcie, i, 0, FW_PARK_NS, what);
            BarWr(pcie, i + 1, (hi == 0xffffffff) ? 1 : ~hi + 1, FW_PARK_HI_NS, what);
            wait = FW_NEXT_PARKED_NS;
        }
        else
        {
            BarWr(pcie, i, 0, FW_PLACE_NS, what);
            wait = FW_NEXT_PLACED_NS;
        }

        if (is64)
        {
            i++;                               // upper half done
        }
    }

    return bar0;
}

//-------------------------------------------------------------
// Firmware()
//
// main() of 3.sw/RC-direct: finds the endpoint, places its BARs,
// enables it, then writes FW_TEST_DATA to BAR0 and reads it back.
// Returns the result marker.
//-------------------------------------------------------------

static uint32_t Firmware(pcieModelClass *pcie)
{
    uint32_t id;

    FwWait(l0_ns, FW_FIRST_NS + ((GetLinkSpeed(rc_node) == 1) ? FW_FIRST_GEN1_NS : 0), FW_MODEL_L0_NS);
    if (Request(pcie, TL_CFGRD0, FW_EP | CFG_ID, 0, &id, 0, "Vendor/Device ID") != CPL_SUCCESS || id == 0xffffffff)
    {
        return RESULT_NO_DEVICE;
    }
    Check("Vendor/Device ID", id, (EP_DEVICE_ID << 16) | EP_VENDOR_ID);

    uint32_t test_addr = AssignBars(pcie);
    if (test_addr == 0)
    {
        return RESULT_BAR0_FAILED;
    }
    Check("BAR0 address", test_addr, FW_WINDOW_BASE);

    CfgWr32(pcie, CFG_COMMAND, CMD_MEM_BUS_MASTER, FW_CMD_ON_NS, "Command");

    // The self-test: a posted write, then its read
    PktData_t buf[4] = {0, 0, 0, FW_TEST_DATA};    // big-endian
    uint32_t  readback;

    FwWait(cpl_ns, FW_MWR_NS + ((GetLinkSpeed(rc_node) == 1) ? FW_GEN1_NS : 0), FW_MODEL_RX_TX_NS);
    uint64_t mwr_ns = GetLinkTimeNs(rc_node);
    LogRcTlp("MWr32", test_addr, 1, buf, 4);
    pcie->memWrite(test_addr, buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);

    FwWait(mwr_ns, FW_MRD_NS, 0);
    if (Request(pcie, TL_MRD32, test_addr, 0, &readback, 0, "BAR0 self-test") == CPL_SUCCESS &&
        readback == FW_TEST_DATA)
    {
        return RESULT_PASS;
    }

    return RESULT_FAIL;
}

#if !A7RC_LITERAL
//-------------------------------------------------------------
// CfgSweep()
//
// The tester (not A7RC=1): after the firmware, every DW of 00h-FFh, the
// extended capability chain from 100h, writes to read-only registers and to
// the RW1C status bits, each read back, and a read of function 1 if the
// endpoint is single-function. Any status is taken: the checker
// (a7rc_check.cpp, its CFG. rules) judges the answers.
//-------------------------------------------------------------

#define CFG_SWEEP_DWS         64              // 00h-FFh: the header and the capabilities

static uint32_t CfgSweepRd(pcieModelClass *pcie, const int reg)
{
    uint32_t val = 0;
    stim[S_CFG_RD]++;
    Request(pcie, TL_CFGRD0, FW_EP | reg, 0, &val, 0, "config sweep read");
    return val;
}

static void CfgSweepWr(pcieModelClass *pcie, const int reg, const uint32_t val)
{
    stim[S_CFG_WR]++;
    Request(pcie, TL_CFGWR0, FW_EP | reg, val, NULL, 0, "config sweep write");
    CfgSweepRd(pcie, reg);
}

static void CfgSweep(pcieModelClass *pcie)
{
    uint32_t hdr[CFG_SWEEP_DWS];

    for (int i = 0; i < CFG_SWEEP_DWS; i++)
    {
        hdr[i] = CfgSweepRd(pcie, 4 * i);
    }

    // The extended capability chain, at most 16 entries
    uint32_t off = 0x100;
    for (int n = 0; n < 16 && off; n++)
    {
        uint32_t next = CfgSweepRd(pcie, off) >> 20;
        off           = (next >= 0x100 && !(next & 3)) ? next : 0;
    }

    // Read-only: the IDs, Class Code, Subsystem IDs, Capabilities Pointer;
    // in 00Ch only Latency Timer and Header Type (BIST could start a test)
    static const int ro_regs[] = {0x00, 0x08, 0x2c, 0x34};
    for (int reg : ro_regs)
    {
        CfgSweepWr(pcie, reg, 0xffffffff);
    }
    CfgSweepWr(pcie, 0x0c, (hdr[3] & 0xff0000ff) | 0x00ffff00);

    // RW1C: Status, and the PCIe Capability's Device Status; the control
    // halves written back as read
    CfgSweepWr(pcie, CFG_COMMAND, 0xffff0000 | (hdr[1] & 0xffff));
    uint32_t ptr = hdr[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        if ((hdr[ptr / 4] & 0xff) == 0x10)
        {
            CfgSweepWr(pcie, ptr + 8, 0xffff0000 | (hdr[ptr / 4 + 2] & 0xffff));
            // read-only: PCIe Capabilities, Device and Link Capabilities (CFG.RO)
            CfgSweepWr(pcie, ptr, 0xffffffff);
            CfgSweepWr(pcie, ptr + 4, 0xffffffff);
            CfgSweepWr(pcie, ptr + 12, 0xffffffff);
            break;
        }
        ptr = (hdr[ptr / 4] >> 8) & 0xfc;
    }

    // The MSI Capability: its read-only bits written as ones, MSI Enable and
    // Multiple Message Enable as read; Message Address all ones (bits 1:0
    // read 0), then as read (CFG.RO)
    ptr = hdr[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        if ((hdr[ptr / 4] & 0xff) == 0x05)
        {
            CfgSweepWr(pcie, ptr, hdr[ptr / 4] | 0x018effff);
            CfgSweepWr(pcie, ptr + 4, 0xffffffff);
            CfgSweepWr(pcie, ptr + 4, hdr[ptr / 4 + 1]);
            break;
        }
        ptr = (hdr[ptr / 4] >> 8) & 0xfc;
    }

    // Function 1 of a single-function device (full: Linux reads no function
    // but 0 of a single-function device, pci_scan_slot())
    if (!(hdr[3] & 0x00800000) && !FullOnly("a read of function 1"))
    {
        ChkExpectUr(tx_tag & 0x1f);              // a function the device lacks: UR (CFG.FN, TL.UR)
        Request(pcie, TL_CFGRD0, FW_EP | (1 << 16), 0, NULL, 0, "function 1");
    }
}

//-------------------------------------------------------------
// Stress()
//
// The tester (not A7RC=1): after the firmware,
// B2B_COUNT memory writes to BAR0, then B2B_COUNT reads of them, each TLP
// sent right after the one before, then the data checked. Legal: the
// framing rules set no gap between packets, only flow control limits the
// sender (the model waits for credits). The lab RC's firmware leaves
// microseconds between its requests, so it never sends these.
//-------------------------------------------------------------

#define B2B_COUNT             8               // as many as our EP's P and NP header credits
#define B2B_DATA(_i)          (0xb2b00000 | (_i))

static void Stress(pcieModelClass *pcie, const uint32_t bar0)
{
    int  tags[B2B_COUNT];
    char what[32];

    for (int i = 0; i < B2B_COUNT; i++)
    {
        uint32_t  d      = B2B_DATA(i);
        PktData_t buf[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff),
                            (PktData_t)((d >> 8) & 0xff), (PktData_t)(d & 0xff)};    // big-endian
        pcie->memWrite(bar0 + 4 * i, buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);
        stim[S_B2B_WR]++;
    }

    bool lost    = false;
    cpl_tag_seen = 0;
    uint32_t want = 0;
    for (int i = 0; i < B2B_COUNT; i++)
    {
        tags[i] = tx_tag++ & 0x1f;
        want   |= 1u << tags[i];
        pcie->memRead(bar0 + 4 * i, 4, tags[i], FW_REQUESTER_ID, SEND);
        stim[S_B2B_RD]++;
    }

    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while ((cpl_tag_seen & want) != want && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }

    for (int i = 0; i < B2B_COUNT; i++)
    {
        snprintf(what, sizeof(what), "back-to-back read %d", i);
        if (!(cpl_tag_seen & (1u << tags[i])))
        {
            VPrint("**** ERROR: RC model: no Completion for %s (tag %d)\n", what, tags[i]);
            errors++;
            lost = true;
        }
        else
        {
            Check(what, cpl_tag_data[tags[i]], B2B_DATA(i));
        }
    }
    if (lost)
    {
        CplLost("reads back to back");
    }
}

//-------------------------------------------------------------
// Unsupported()
//
// The tester (not A7RC=1): requests the endpoint must not support (2.3.1),
// each legal on the link: IO read and write (no I/O BAR), MRdLk (a PCI
// Express Endpoint supports no locks, 6.5), a memory read and write outside
// the BARs, a Type 1 Configuration Read, Vendor-Defined Messages Type 0 (UR)
// and Type 1 (dropped silently, 2.2.8.6). Then Device Status: UR Detected must
// be set (7.8.5); a write of 0 keeps it, a write of 1 clears it (RW1C, 7.4).
// Then an ordinary read: the endpoint keeps working. The checker judges
// (TL.UR, CFG.ERR-STATUS, CFG.RW1C, TL.CPL-MATCH: no Completion for posted).
//-------------------------------------------------------------

#ifndef BIT7MASK
#define BIT7MASK              0x80      // TLP_HAS_DIGEST(); pcie_utils.h is C only
#endif
extern "C" void CalcLcrc(PktData_t *pkt);
extern "C" void CalcEcrc(PktData_t *pkt);

#define UR_IO_ADDR            0x00001000

static int UrTag(void)
{
    int tag = NewTag();
    ChkExpectUr(tag);
    stim[S_UR_NP]++;
    return tag;
}

static void UrWait(const int tag, const char *what)
{
    int status = WaitForCpl(tag, 0, what);
    VPrint("===> RC model: %s: Completion status %d (%s)\n", what, status, status == CPL_UNSUPPORTED ? "UR" : "not UR");
}

// Device Status (PCIe Capability + 8): read it, the checker judges (CFG.ERR-
// STATUS); then clear its RW1C bits: a 0 written first must keep them
static void DevStatusCheck(pcieModelClass *pcie, const int reg)
{
    uint32_t ds = CfgSweepRd(pcie, reg);
    if (ds >> 16)
    {
        CfgSweepWr(pcie, reg, ds & 0x0000ffff);                 // RW1C: a 0 keeps them
        CfgSweepWr(pcie, reg, (ds & 0x0000ffff) | 0x000f0000);  // a 1 clears them
        stim[S_ERR_CLR]++;
    }
}

// The PCIe Capability's Device Control/Status DW (Capability + 8), 0 if none
static int DevCtlDw(pcieModelClass *pcie)
{
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x10)
        {
            return ptr + 8;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

// Max_Payload_Size, as a host sets it: the largest both sides take, 256 bytes at
// most here. make MPS=N (A7RC_MPS, 128 or 256) asks for less; by default the odd
// seeds ask for 256, the even ones keep Device Control's default, 128
#define MPS_MAX               256

static uint32_t a7rc_mps      = 128;          // in use, both ways
static uint32_t a7rc_mps_want = 128;

// The longest replay timer limit, Gen2 x1 (Table 3-5), in symbol times: for waits
static uint32_t RplSym(void)
{
    return (a7rc_mps > 128) ? REPLAY_TIMER_256_GEN2 : REPLAY_TIMER_GEN2;
}

static void SetMps(pcieModelClass *pcie)
{
    int dc = DevCtlDw(pcie);
    if (!dc || a7rc_mps_want == 128)
    {
        return;
    }
    uint32_t sup = 128u << (CfgSweepRd(pcie, dc - 4) & 7);        // Device Capabilities
    uint32_t mps = (sup < a7rc_mps_want) ? sup : a7rc_mps_want;
    if (mps != 128)
    {
        // Device Status comes with it: read once no replay is under way, with
        // late Acks (make ACK=N), so that the checker can judge it
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        uint32_t v = CfgSweepRd(pcie, dc);
        CfgSweepWr(pcie, dc, (v & 0x0000ff1f) | (1 << 5));        // Device Status written 0: kept
        a7rc_mps = mps;
        ChkMps(mps);
        SetMaxPayload(mps, rc_node);
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        Check("Max_Payload_Size 256 set", (CfgSweepRd(pcie, dc) >> 5) & 7, 1);
    }
    VPrint("===> RC model: Max_Payload_Size %u bytes, the endpoint supports %u (make MPS=N)\n", a7rc_mps, sup);
}

// Device Control: Correctable, Non-Fatal, Fatal and UR Reporting Enable on,
// the rest kept; Device Status written 0 (RW1C: kept). The endpoint sends
// its error Messages from now on (TL.ERR-MSG). Returns its Max_Payload_Size
// (bytes), read here: a later read of the DW would judge Device Status
static uint32_t ErrReporting(pcieModelClass *pcie)
{
    int      dc  = DevCtlDw(pcie);
    uint32_t mps = 128;
    if (dc)
    {
        uint32_t v = CfgSweepRd(pcie, dc);
        mps        = 128u << ((v >> 5) & 7);
        CfgSweepWr(pcie, dc, (v & 0x0000fff0) | 0x0000000f);
        stim[S_ERR_EN]++;
    }
    return mps;
}

// An address past every BAR placed, on a 1 MB boundary: an Unsupported Request
static uint32_t UrMemAddr(void)
{
    uint32_t top = FW_WINDOW_BASE;
    for (int i = 0; i < FW_NUM_BARS; i++)
    {
        if (bar_size[i] && (uint32_t)bar_base[i] + bar_size[i] > top)    // also past a BAR above 4 GB's lower half
        {
            top = (uint32_t)bar_base[i] + bar_size[i];
        }
    }
    return (top + 0xfffff) & ~0xfffffu;
}

static void Unsupported(pcieModelClass *pcie)
{
    PktData_t d4[4] = {0x12, 0x34, 0x56, 0x78};
    int       tag;

    const uint32_t ur_mem = UrMemAddr();

    // Device Status: found, then cleared, so each group below is judged alone
    int ds = 0;
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x10)
        {
            ds = ptr + 8;
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    if (ds)
    {
        DevStatusCheck(pcie, ds);
        CfgSweepRd(pcie, ds);
    }

    // Lite: only a read and a write outside the BARs, which a Root Port's
    // window (1 MB granular) lets through. Full: also IO, MRdLk, Type 1
    // Configuration and Vendor-Defined Messages, which Linux never sends to an
    // endpoint without an IO BAR
    const bool full = !FullOnly("IO, MRdLk, Type 1 Configuration and Vendor-Defined Message requests");

    // Non-posted: each gets UR
    if (full)
    {
        tag = UrTag(); pcie->ioRead(UR_IO_ADDR, 4, tag, FW_REQUESTER_ID, SEND);            UrWait(tag, "IO read");
        tag = UrTag(); pcie->ioWrite(UR_IO_ADDR, d4, 4, tag, FW_REQUESTER_ID, SEND);       UrWait(tag, "IO write");
        tag = UrTag(); pcie->memRead(FW_WINDOW_BASE, 4, tag, FW_REQUESTER_ID, SEND, false, true);
        UrWait(tag, "MRdLk");
    }
    tag = UrTag(); pcie->memRead(ur_mem, 4, tag, FW_REQUESTER_ID, SEND);               UrWait(tag, "memory read outside the BARs");

    // Type 1: built as a Type 0 read, queued, its type changed, the CRCs again
    if (full)
    {
        tag = UrTag();
        PktData_t *p = pcie->cfgRead(FW_EP | 0x00, 4, tag, FW_REQUESTER_ID, true);
        p[TLP_TYPE_BYTE_OFFSET] = (p[TLP_TYPE_BYTE_OFFSET] & 0xe0) | 0x05;
        if (TLP_HAS_DIGEST(p))
        {
            CalcEcrc(p);
        }
        CalcLcrc(p);
        pcie->sendPacket();
        UrWait(tag, "Type 1 Configuration Read");
    }
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }

    // Posted, one at a time: no Completion; UR Detected but for a Type 1 VDM
    pcie->memWrite(ur_mem, d4, 4, 0, FW_REQUESTER_ID, SEND);
    ChkUrPosted();
    stim[S_UR_P]++;
    LinkIdle(200, rc_node);
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }
    if (full)
    {
        pcie->message(MSG_VENDOR_0, NULL, 0, 0, FW_REQUESTER_ID, 0);
        ChkUrPosted();
        stim[S_UR_P]++;
        LinkIdle(200, rc_node);
        if (ds)
        {
            DevStatusCheck(pcie, ds);
        }
        pcie->message(MSG_VENDOR_1, NULL, 0, 0, FW_REQUESTER_ID, 0);
        stim[S_VDM1]++;
        LinkIdle(200, rc_node);
        if (ds)
        {
            DevStatusCheck(pcie, ds);                           // clear: the checker expects 0
        }
    }

    // Still working
    uint32_t v;
    Request(pcie, TL_MRD32, FW_WINDOW_BASE, 0, &v, 0, "a read after the Unsupported Requests");
}

//-------------------------------------------------------------
// Messages()
//
// The tester (not A7RC=1): the Messages from the RC an endpoint must act on or
// drop, none of them an Unsupported Request (CFG.ERR-STATUS). The checker
// judges the rest:
//   - Set_Slot_Power_Limit, twice with other values, each time Device
//     Capabilities read back (CFG.SLOT-PWR).
//   - Unlock (2.2.8.4: an endpoint takes no lock) and the Ignored Messages
//     Attention_Indicator_On and Attention_Button_Pressed (2.2.8.7): dropped.
//   - PME_Turn_Off: its PME_TO_Ack waited for up to MSG_PME_ACK_NS
//     (TL.PME-ACK), and the endpoint still answers. An endpoint without
//     PME_TO_Ack sets A7RC_NO_PM_MSG.
//-------------------------------------------------------------

#define MSG_PME_ACK_NS        1000000       // the shortest wait the Root Port may give it
#define MSG_ATTN_IND_ON       0x41          // Ignored Messages (2.2.8.7), routed Local
#define MSG_ATTN_BUTTON       0x48
#define PM_ENTER_WAIT_NS      100000        // the wait for an endpoint's PM_Enter_L1 or PM_Enter_L23
#define CHK_LTSSM_L1_ST       9             // GetLtssmState() (ltssm.c): L1, L2
#define CHK_LTSSM_L2_ST       10

static void Reenumerate(pcieModelClass *pcie, const char *why);

// Waits up to PM_ENTER_WAIT_NS for the endpoint's PM_Enter_L1 (L1) or
// PM_Enter_L23 (L2): ltssm.c's PmRespond() answers it, as a Root Port, and the
// link goes to that state. True once there; else the checker is told
static bool PmEnterWait(const int l23)
{
    const int      want = l23 ? CHK_LTSSM_L2_ST : CHK_LTSSM_L1_ST;
    const uint32_t n0   = GetPmRx(l23 ? DL_PM_ENTER_L23 : DL_PM_ENTER_L1, rc_node);
    const uint64_t t0   = GetLinkTimeNs(rc_node);
    while (GetLtssmState(rc_node) != want && GetLinkTimeNs(rc_node) < t0 + PM_ENTER_WAIT_NS)
    {
        LinkIdle(10, rc_node);
    }
    if (GetLtssmState(rc_node) == want)
    {
        VPrint("===> RC model: the link in %s, %.1f us after the endpoint's first PM_Enter_%s\n", l23 ? "L2/L3 Ready" : "L1",
               (GetLinkTimeNs(rc_node) - t0) / 1000.0, l23 ? "L23" : "L1");
        return true;
    }
    if (GetPmRx(l23 ? DL_PM_ENTER_L23 : DL_PM_ENTER_L1, rc_node) == n0)
    {
        ChkPmMissing(l23);
    }
    VPrint("===> RC model: no %s within %d us\n", l23 ? "L2/L3 Ready" : "L1", PM_ENTER_WAIT_NS / 1000);
    return false;
}

static void Messages(pcieModelClass *pcie)
{
    const int ds = DevCtlDw(pcie);
    if (ds == 0)
    {
        return;
    }
    DevStatusCheck(pcie, ds);

    // Set_Slot_Power_Limit: value [7:0], scale [9:8] of the data
    static const PktData_t sspl[2][4] = {{0x5a, 0x02, 0x00, 0x00}, {0xa5, 0x01, 0x00, 0x00}};
    for (int i = 0; i < 2; i++)
    {
        pcie->message(MSG_SET_PWR_LIMIT, sspl[i], 4, 0, FW_REQUESTER_ID, 0);
        stim[S_MSG_SSPL]++;
        CfgSweepRd(pcie, ds - 4);               // Device Capabilities: the checker judges (CFG.SLOT-PWR)
    }

    // Lite: Set_Slot_Power_Limit only, which a Root Port with a slot sends at
    // every DL_Up, whatever the OS (the captured value is full: CFG.SLOT-PWR).
    // Full: Unlock and the Ignored Messages (Linux sends neither), PME_Turn_Off
    // and L2/L3 Ready (system suspend, PM_Enter_L23)
    if (FullOnly("Unlock, the Ignored Messages, PME_Turn_Off and L2/L3 Ready"))
    {
        LinkIdle(200, rc_node);
        uint32_t v;
        Request(pcie, TL_MRD32, FW_WINDOW_BASE, 0, &v, 0, "a read after the Messages");
        DevStatusCheck(pcie, ds);
        return;
    }

    // Unlock, and the Ignored Messages: built as an Unlock, queued, then the
    // code and routing changed, the LCRC again
    pcie->message(MSG_UNLOCK, NULL, 0, 0, FW_REQUESTER_ID, 0);
    stim[S_MSG_IGNORED]++;
    static const int ignored[2] = {MSG_ATTN_IND_ON, MSG_ATTN_BUTTON};
    for (int i = 0; i < 2; i++)
    {
        PktData_t *p = pcie->message(MSG_UNLOCK, NULL, 0, 0, FW_REQUESTER_ID, 0, true);
        p[TLP_TYPE_BYTE_OFFSET]     = TL_MSG | MSG_ROUTE_LOCAL;
        p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)ignored[i];
        CalcLcrc(p);
        pcie->sendPacket();
        stim[S_MSG_IGNORED]++;
    }
    LinkIdle(200, rc_node);
    DevStatusCheck(pcie, ds);                   // the checker expects no error

#ifndef A7RC_NO_PM_MSG
    // PME_Turn_Off: PME_TO_Ack
    const unsigned acks = pme_acks;
    const uint64_t t0   = GetLinkTimeNs(rc_node);
    pcie->message(MSG_PME_OFF, NULL, 0, 0, FW_REQUESTER_ID, 0);
    stim[S_MSG_PME]++;
    while (pme_acks == acks && GetLinkTimeNs(rc_node) < t0 + MSG_PME_ACK_NS)
    {
        LinkIdle(10, rc_node);
    }
    if (pme_acks != acks)                       // the checker judges it (TL.PME-ACK)
    {
        VPrint("===> RC model: PME_TO_Ack after %.1f us\n", (GetLinkTimeNs(rc_node) - t0) / 1000.0);

        // L2/L3 Ready next (5.3.2.3): PM_Enter_L23, the RC's PM_Request_Ack,
        // electrical idle (PM.L23, PM.L1-SEQ). Then, as the platform would after
        // removing power and giving it back, the RC leaves electrical idle:
        // Detect, LinkUp 0 (2.9.1), the Function reset, enumerated again
        if (PmEnterWait(1))
        {
            stim[S_L23]++;
            LinkIdle(1000, rc_node);            // in L2/L3 Ready a while
            RetrainLink(rc_node);
            LinkIdle(1, rc_node);               // Detect, training, flow control
            Reenumerate(pcie, "power back after L2/L3 Ready");
        }
    }
#endif

    // Still working
    uint32_t v;
    Request(pcie, TL_MRD32, FW_WINDOW_BASE, 0, &v, 0, "a read after the Messages");
    DevStatusCheck(pcie, ds);
}

//-------------------------------------------------------------
// Odd()
//
// The tester (not A7RC=1): legal TLPs our firmware never sends. A write and a
// read with ECRC (TD 1, 2.7.1): the endpoint takes them, and answers without
// ECRC (no AER: generation off). A poisoned write (2.7.2): its data may or may
// not land; Status Detected Parity Error and, in Device Status, its severity
// are set (checked and cleared, RW1C, before the next). A poisoned
// Configuration Write gets UR, logged as its UR, and changes nothing. Reads
// with Traffic Class 1-7 (all map
// to VC0 without a VC Capability) and Relaxed Ordering / No Snoop: the
// Completion carries the request's TC and Attr (2.2.9). The checker judges
// (TL.ORDER, TL.ECRC, CFG.ERR-STATUS, TL.CPL-TC-ATTR).
//-------------------------------------------------------------

static void Odd(pcieModelClass *pcie)
{
    // full: a Linux host's MMIO is TC0, no ECRC (AER only), no RO/NS, never
    // poisoned, and it never poisons a Configuration Write
    if (FullOnly("Odd() (ECRC, poisoned requests, TC 1-7, RO/NS)"))
    {
        return;
    }
    const uint32_t a = bar_base[0] + 0x10;      // inside every scratch span
    PktData_t      w[8], pw[4] = {0xde, 0xad, 0xbe, 0xef};
    int            tag;

    // Status, and Device Status (PCIe Capability + 8): read, the checker
    // judges (CFG.ERR-STATUS), then cleared (RW1C)
    int ds = 0;
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x10)
        {
            ds = ptr + 8;
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    auto errs = [&]()
    {
        uint32_t st = CfgSweepRd(pcie, CFG_COMMAND);
        if (st >> 16)
        {
            CfgSweepWr(pcie, CFG_COMMAND, (st & 0x0000ffff) | 0xf9000000);   // RW1C: clear, read back (CFG.RW1C)
            stim[S_ERR_CLR]++;
        }
        if (ds)
        {
            DevStatusCheck(pcie, ds);
        }
    };

    for (int i = 0; i < 8; i++)
    {
        w[i] = Rand(256);
    }

    // ECRC
    pcie->memWriteDigest(a, w, ReqMax(8), 0, FW_REQUESTER_ID, true, SEND);
    tag = NewTag();
    pcie->memReadDigest(a, ReqMax(8), tag, FW_REQUESTER_ID, true, SEND);
    WaitForCpl(tag, ReqMax(8), "a read with ECRC");
    stim[S_ECRC] += 2;

    // Poisoned: built as a write, queued, its EP bit set, the LCRC again
    PktData_t *p = pcie->memWrite(a, pw, 4, 0, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x40;
    CalcLcrc(p);
    pcie->sendPacket();
    stim[S_POISON]++;
    tag = NewTag();
    pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
    WaitForCpl(tag, 4, "a read after a poisoned write");
    errs();                                     // the poisoned write alone

    // A poisoned Configuration Write: discarded, UR (2.7.2.2). Interrupt Line
    // (RW) must keep its value
    uint32_t il = CfgSweepRd(pcie, 0x3c);
    PktData_t cw[4] = {(PktData_t)(~il & 0xff), (PktData_t)((il >> 8) & 0xff), (PktData_t)((il >> 16) & 0xff),
                       (PktData_t)(il >> 24)};
    tag = UrTag();
    p   = pcie->cfgWrite(FW_EP | 0x3c, cw, 4, tag, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x40;
    CalcLcrc(p);
    pcie->sendPacket();
    stim[S_POISON]++;
    UrWait(tag, "poisoned Configuration Write");
    if (CfgSweepRd(pcie, 0x3c) != il)
    {
        VPrint("**** ERROR: RC model: a poisoned Configuration Write changed Interrupt Line\n");
        errors++;
    }

    errs();                                     // the poisoned Configuration Write alone

    // Traffic Class and attributes, set in the queued request's header
    for (int tc = 1; tc < 8; tc++)
    {
        tag = NewTag();
        p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | (tc << 4);
        p[TLP_TYPE_BYTE_OFFSET + 2] = (p[TLP_TYPE_BYTE_OFFSET + 2] & 0xcf) | (Rand(4) << 4);
        CalcLcrc(p);
        pcie->sendPacket();
        WaitForCpl(tag, 4, "a read with TC and attributes");
        stim[S_TC_ATTR]++;
    }
}


//-------------------------------------------------------------
// Faults()
//
// The tester (not A7RC=1): Data Link faults from the RC, one at a time, each
// around reads of the scratch span, whose Completions must arrive once
// (3.5.2.1, 3.5.3.1). The RC Naks a good Completion: the endpoint sends it
// again, and those after it, in order. The RC holds its Acks past the
// endpoint's replay timer: the endpoint replays, on time. A TLP with a bad
// LCRC: the endpoint Naks it, the RC replays. A duplicate TLP: Acked,
// dropped. A DLLP with a bad CRC: ignored. A Completion Naked with its own
// sequence number: Acked, not sent again. The checker judges (DL.REPLAY,
// DL.REPLAY-ORDER, DL.BAD-TLP, DL.DUPLICATE, TL.CPL-MATCH, TL.CPL-ALL).
//-------------------------------------------------------------

// A line per fault, with the time: where to look in the waveform
static void FaultMark(const char *what)
{
    VPrint("===> Fault at %.3f us: %s\n", GetLinkTimeNs(rc_node) / 1000.0, what);
}

// Waits on the tags, not a Completion count: a Completion may come in while
// the next read is still being sent (the checker judges each: TL.CPL-MATCH)
static void FaultReads(pcieModelClass *pcie, const int n, const char *what)
{
    bool     lost = false;
    int      tags[4];
    uint32_t want = 0;
    cpl_tag_seen  = 0;
    for (int i = 0; i < n; i++)
    {
        tags[i] = tx_tag++ & 0x1f;
        want   |= 1u << tags[i];
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while ((cpl_tag_seen & want) != want && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
        gen1_seen |= (GetLinkSpeed(rc_node) == 1);
    }
    for (int i = 0; i < n; i++)
    {
        if (!(cpl_tag_seen & (1u << tags[i])))
        {
            VPrint("**** ERROR: RC model: no Completion for %s (tag %d)\n", what, tags[i]);
            errors++;
            lost = true;
        }
    }
    if (lost)
    {
        CplLost(what);
    }
}

//-------------------------------------------------------------
// SlowAcks()
//
// The tester (not A7RC=1): the RC Acks late but within the Ack latency limit
// (3/4 of Table 3-7's value), while SLOW_ACK_READS reads keep the endpoint's
// Completions on the wire for longer than its replay timer. Every Ack
// advances, so each must restart that timer (3.5.2.1): a replay is a
// violation (DL.REPLAY)
//-------------------------------------------------------------

#define SLOW_ACK_READS        24

static int FreeTag(void);

static void SlowAcks(pcieModelClass *pcie)
{
    bool     x4    = a7rc_x4;
    bool     gen2  = GetLinkSpeed(rc_node) == 2;
    int      table = x4 ? (gen2 ? 124 : 73) : (gen2 ? 288 : 237);   // Ack latency, symbol times, MPS 128 (Table 3-7)
    FaultMark("the RC Acks late, within the limit, with Completions outstanding");
    pcie->configurePcie(CONFIG_ENABLE_ACK, 3 * table / 4);

    uint32_t span = (bar_size[0] < EP_SCRATCH_BYTES) ? bar_size[0] : EP_SCRATCH_BYTES;   // filled by Mix()
    int      len  = ReqMax((span < 128) ? span : 128);                                  // a Completion each, MPS
    int      tags[SLOW_ACK_READS];
    uint32_t want = 0;
    bool     lost = false;
    cpl_tag_seen  = 0;
    for (int i = 0; i < SLOW_ACK_READS; i++)
    {
        tags[i] = FreeTag();
        want   |= 1u << tags[i];
        pcie->memRead(bar_base[0], len, tags[i], FW_REQUESTER_ID, SEND);
    }
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while ((cpl_tag_seen & want) != want && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }
    for (int i = 0; i < SLOW_ACK_READS; i++)
    {
        if (!(cpl_tag_seen & (1u << tags[i])))
        {
            VPrint("**** ERROR: RC model: no Completion for a read with slow Acks (tag %d)\n", tags[i]);
            errors++;
            lost = true;
        }
    }
    if (lost)
    {
        CplLost("reads with slow Acks");
    }
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    LinkIdle(a7rc_ack_ticks + 100, rc_node);
    stim[S_ACK_SLOW]++;
}

//-------------------------------------------------------------
// Burst()
//
// The tester (not A7RC=1): burst_count posted 1-DW writes back to back over
// each BAR's scratch span, as a hardware posted-write burst (make BURST=N,
// A7RC_BURST; default BURST_COUNT). Only the endpoint's posted credits pace
// them: its UpdateFCs must keep up (2.6.1). make BURST_ROUNDS=R: R rounds,
// each but the last followed by a read (A7RC_BURST_ROUNDS; default 1), a
// flood as on a hardware test. Then the span is read back; the checker
// compares each read with the last write (TL.ORDER). The throughput probe
// takes the first round
//-------------------------------------------------------------

#define BURST_COUNT           64

static int burst_count  = BURST_COUNT;
static int burst_rounds = 1;

// One read of the span after the burst, waited for
static void BurstRead(pcieModelClass *pcie, const uint64_t addr, const int len)
{
    int tag      = FreeTag();
    cpl_tag_seen = 0;
    pcie->memRead(addr, len, tag, FW_REQUESTER_ID, SEND);
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while (!(cpl_tag_seen & (1u << tag)) && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }
    if (!(cpl_tag_seen & (1u << tag)))
    {
        VPrint("**** ERROR: RC model: no Completion for a read after the posted burst (tag %d)\n", tag);
        errors++;
        CplLost("a read after the posted burst");
    }
}

static void Burst(pcieModelClass *pcie)
{
    if (burst_count <= 0)
    {
        return;
    }
    const uint32_t rd = ReqMax(16);
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;
        span          = (span < 128) ? span : 128;
        if (span < 16)
        {
            continue;
        }
        char what[64];
        snprintf(what, sizeof what, "the RC sends a burst of posted writes to BAR%d", b);
        FaultMark(what);
        ChkBurst(b);                                // the probe: its throughput, until the writes are out
        for (int round = 0, n = 0; round < burst_rounds; round++)
        {
            for (int i = 0; i < burst_count; i++, n++)
            {
                uint32_t  d      = (uint32_t)n * 0x9e3779b9u + b;
                PktData_t buf[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff), (PktData_t)((d >> 8) & 0xff),
                                    (PktData_t)(d & 0xff)};
                pcie->memWrite(bar_base[b] + (4 * n) % span, buf, 4, 0, FW_REQUESTER_ID, SEND);
                stim[S_BURST_WR]++;
            }
            if (round + 1 < burst_rounds)
            {
                BurstRead(pcie, bar_base[b] + (4 * (n - 1)) % span / rd * rd, rd);   // the round's last write, checked
                ChkBurst(-1);
                stim[S_BURST_ROUND]++;
            }
        }
        for (uint32_t off = 0; off < span; off += rd)
        {
            BurstRead(pcie, bar_base[b] + off, rd);     // the first follows the last write onto the wire
            ChkBurst(-1);
        }
    }
}

static void Faults(pcieModelClass *pcie)
{
    // Error Messages from here on: each fault's error has its own (TL.ERR-MSG);
    // first a posted UR, its ERR_NONFATAL
    const uint32_t mps = ErrReporting(pcie);
    const int      dc  = DevCtlDw(pcie);
    {
        PktData_t d4[4] = {0x12, 0x34, 0x56, 0x78};
        pcie->memWrite(UrMemAddr(), d4, 4, 0, FW_REQUESTER_ID, SEND);
        ChkUrPosted();
        stim[S_UR_P]++;
        LinkIdle(200, rc_node);
        if (dc)
        {
            DevStatusCheck(pcie, dc);           // judged and cleared, alone
        }
    }

    // Nak: the first of four Completions; the others follow it again
    FaultMark("the RC Naks the next Completion");
    InjectFault(FAULT_RX_NAK_NEXT, rc_node);
    FaultReads(pcie, 4, "a read around a Nak");
    stim[S_NAK]++;

    // Acks held past the replay timer (Gen2 864 symbols, 1401 at MPS 256): replays
    FaultMark("the RC holds its Acks");
    pcie->configurePcie(CONFIG_ENABLE_ACK, 3 * RplSym());
    FaultReads(pcie, 2, "a read with the Acks held");
    LinkIdle(3 * RplSym(), rc_node);   // the Completions are in: hold their Acks on
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_ACK_HOLD]++;

    // A bad LCRC on the next request (the replay is good)
    FaultMark("the RC sends a TLP with a bad LCRC");
    ChkFault(FAULT_TX_BAD_LCRC);
    InjectFault(FAULT_TX_BAD_LCRC, rc_node);
    FaultReads(pcie, 1, "a read sent with a bad LCRC");
    stim[S_BAD_LCRC]++;

    // A request sent again after its Ack: a duplicate, to Ack and drop
    InjectFault(FAULT_TX_DUP, rc_node);
    FaultReads(pcie, 1, "a read later sent again");
    LinkIdle(2 * RplSym(), rc_node);
    FaultMark("the RC sends a TLP again after its Ack");
    ChkFault(FAULT_TX_DUP);
    SendDuplicate(rc_node);
    LinkIdle(2 * RplSym(), rc_node);
    stim[S_DUP]++;

    // A bad CRC on the next DLLP (an Ack or an UpdateFC)
    FaultMark("the RC sends a DLLP with a bad CRC");
    ChkFault(FAULT_TX_BAD_DLLP);
    InjectFault(FAULT_TX_BAD_DLLP, rc_node);
    FaultReads(pcie, 2, "a read around a bad DLLP");
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_BAD_DLLP]++;

    // The endpoint's next TLP lost, as if its STP or END were hit: no Ack, no
    // Nak; the endpoint replays on its timer
    FaultMark("the RC drops the endpoint's next TLP");
    InjectFault(FAULT_RX_DROP_NEXT, rc_node);
    FaultReads(pcie, 1, "a read whose Completion is lost once");
    stim[S_DROP]++;

    // A nullified TLP (the LCRC inverted, EDB), then the TLP: the endpoint
    // drops the first, with no Nak (3.5.2.1)
    FaultMark("the RC sends a nullified TLP, then the TLP");
    InjectFault(FAULT_TX_NULLIFY, rc_node);
    FaultReads(pcie, 1, "a read sent nullified first");
    stim[S_NULLIFY]++;

    // A sequence number one ahead (the LCRC good): the endpoint Naks it with
    // the last good one, the RC replays (3.5.3.1)
    FaultMark("the RC sends a TLP one sequence number ahead");
    ChkFault(FAULT_TX_SEQ_SKIP);
    InjectFault(FAULT_TX_SEQ_SKIP, rc_node);
    FaultReads(pcie, 1, "a read sent one sequence number ahead");
    stim[S_SEQ_SKIP]++;

    // A read with a bad ECRC (the LCRC good): without AER, ECRC checking
    // cannot be enabled, so the endpoint answers it as usual (2.7.1). Full:
    // Linux turns ECRC on only with AER (pcie_set_ecrc_checking())
    if (!FullOnly("a read with a bad ECRC"))
    {
        FaultMark("the RC sends a read with a bad ECRC");
        int        tag = NewTag();
        PktData_t *p   = pcie->memReadDigest(bar_base[0] + 0x10, 4, tag, FW_REQUESTER_ID, true, true);
        int        at  = 3 + ((p[TLP_TYPE_BYTE_OFFSET] & 0x20) ? 16 : 12);   // after the header: no data
        p[at] ^= 0xff;
        CalcLcrc(p);
        pcie->sendPacket();
        WaitForCpl(tag, 4, "a read with a bad ECRC");
        stim[S_BAD_ECRC]++;
    }

    // An Ack for a TLP the endpoint never sent: a Data Link Protocol Error,
    // discarded, logged Fatal (3.5.2.1, 6.2.7); the link goes on
    FaultMark("the RC Acks a TLP the endpoint never sent");
    ChkFault(CHK_FAULT_ACK_UNSENT);
    SendAck((ChkEpNextSeq() + 100) & 0xfff, rc_node);
    FaultReads(pcie, 2, "a read after an Ack for a TLP never sent");
    stim[S_ACK_UNSENT]++;

    // The endpoint's next TLP answered with a Nak of its own sequence
    // number, in place of its Ack: that acknowledges it and leaves nothing
    // to send again (3.5.2.1): the retry buffer is empty, so no replay at
    // all (DL.REPLAY, DL.REPLAY-ORDER). First an idle gap, so that the
    // endpoint's late TLPs (its ERR_FATAL Message after the Ack above) are
    // out and Acked, and the TLP Naked is the read's Completion
    LinkIdle(4 * RplSym(), rc_node);
    FaultMark("the RC Naks the endpoint's next TLP with its own number");
    InjectFault(FAULT_RX_NAK_SAME, rc_node);
    FaultReads(pcie, 1, "a read whose Completion is Naked with its own number");
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_NAK_ACKS]++;

    // Acks held through four replay timeouts: REPLAY_NUM rolls over, and the
    // endpoint retrains the link before its 4th replay (3.5.2.1,
    // DL.REPLAY-NUM); 10 timers, for a timer up to twice the table's
    FaultMark("the RC holds its Acks through four replays");
    pcie->configurePcie(CONFIG_ENABLE_ACK, 10 * RplSym());
    FaultReads(pcie, 1, "a read with the Acks held through a retraining");
    LinkIdle(10 * RplSym(), rc_node);
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_REPLAY_NUM]++;

#ifdef SIM_SERIAL
    // A header symbol of the next request from the wrong disparity column,
    // the byte right (so the LCRC is good): a Receiver Error, and the
    // endpoint drops the TLP and Naks it (4.2.1.3, 3.5.3.1; DL.BAD-TLP). A
    // header with no symbol that can take it (1 in 28) passes the fault on.
    // Serial only: at the PIPE, RxStatus would carry it
    FaultMark("the RC sends a TLP with a disparity error");
    ChkFault(FAULT_TX_BAD_DISP);
    InjectFault(FAULT_TX_BAD_DISP, rc_node);
    for (int n = 0; n < 8 && (GetFaults(rc_node) & FAULT_TX_BAD_DISP); n++)
    {
        FaultReads(pcie, 1, "a read sent with a disparity error");
    }
    stim[S_BAD_DISP]++;

    // The END of the next request as a code in no column: a Receiver Error
    // that takes the END too, so the endpoint must end that TLP without it,
    // drop it and Nak (4.2.1.3, 3.5.3.1; DL.BAD-TLP), and take the next one
    FaultMark("the RC sends a TLP whose END is a code error");
    ChkFault(FAULT_TX_BAD_CODE);
    InjectFault(FAULT_TX_BAD_CODE, rc_node);
    FaultReads(pcie, 2, "a read after a TLP whose END is a code error");
    stim[S_BAD_CODE]++;
#endif

    // A write one DW over the endpoint's Max_Payload_Size (Device Control):
    // a Malformed TLP, discarded, Fatal (2.2.2, 6.2.7), its credits returned.
    // Only if the endpoint's posted data credits can take it at all
    unsigned hdr, data;
    if (dc && mps < 4096 && ChkEpPostCredits(&hdr, &data) && (data == 0 || data * 16 >= mps + 4))
    {
        FaultMark("the RC sends a write over Max_Payload_Size (Malformed)");
        PktData_t big[MAX_PAYLOAD_BYTES];
        for (uint32_t i = 0; i < mps + 4; i++)
        {
            big[i] = Rand(256);
        }
        ChkFault(CHK_FAULT_MALFORMED);
        pcie->memWrite(bar_base[0], big, mps + 4, 0, FW_REQUESTER_ID, SEND);
        FaultReads(pcie, 1, "a read after a Malformed TLP");
        stim[S_MALFORMED]++;
    }

    // The endpoint's Correctable and Fatal errors: Device Status
    // (CFG.ERR-STATUS)
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }
}

#ifdef EP_LINK_COUNTERS
// What the checker had seen when Noise() cleared the endpoint's link counters
static ChkLinkCnt lc_base = {0, 0, 0, 0};

// Clears the endpoint's link counters (the Vendor-Specific Capability) after
// the line noise; LinkCounters() then counts from here
static void LinkCountersClear(pcieModelClass *pcie)
{
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xffff00ff) == 0x01100009)
        {
            for (int i = 0; i < 12; i += 4)
            {
                CfgSweepWr(pcie, ptr + 4 + i, 0);
            }
            lc_base = ChkLinkCounts();
            return;
        }
        ptr = (cap >> 8) & 0xfc;
    }
}
#endif

#ifdef EP_LINK_COUNTERS
//-------------------------------------------------------------
// LinkCounters()
//
// The tester (not A7RC=1), an endpoint with openCologne-PCIE's link counters
// (its a7rc_ep.h): a Vendor-Specific Capability (ID 09h), 16 bytes, revision
// 1: twelve 8-bit counters that stop at 255, each cleared by a write of its
// byte. They must agree with the faults the RC injected and with what the
// checker saw, then read 0 once cleared
//-------------------------------------------------------------

static void LinkCounters(pcieModelClass *pcie)
{
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, cap = 0;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x09)
        {
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    Check("link counters: the Vendor-Specific Capability", cap & 0xffff00ff, 0x01100009);
    if ((cap & 0xffff00ff) != 0x01100009)
    {
        return;
    }
    LinkIdle(4 * RplSym(), rc_node);            // the last Acks, and a replay due

    uint32_t c[12];
    ChkLinkCnt base = lc_base;                  // what the line noise made: Noise() cleared them after it
    for (int i = 0; i < 12; i += 4)
    {
        uint32_t v = CfgSweepRd(pcie, ptr + 4 + i);
        for (int b = 0; b < 4; b++)
        {
            c[i + b] = (v >> (8 * b)) & 0xff;
        }
    }

    // What must be there: exact, or at least that many; since Noise() cleared
    // them (lc_base: what the checker had seen by then)
    ChkLinkCnt s = ChkLinkCounts();
    s.recoveries  -= base.recoveries;
    s.ep_naks     -= base.ep_naks;
    s.rc_naks     -= base.rc_naks;
    s.ep_timeouts -= base.ep_timeouts;
    const struct { const char *name; unsigned want; bool exact; } k[12] =
    {
        {"L0 exits",               s.recoveries,                     true},
        {"link downs",             0,                                true},
        {"code errors",            stim[S_BAD_CODE],                 true},
        {"disparity errors",       stim[S_BAD_DISP],                 stim[S_BAD_DISP] == 0},    // more may follow the first
        {"Bad TLPs",               stim[S_BAD_LCRC] + stim[S_SEQ_SKIP], true},
        {"Bad DLLPs",              stim[S_BAD_DLLP],                 true},
        {"Naks sent",              s.ep_naks,                        true},
        {"duplicate TLPs",         stim[S_DUP],                      false},                    // the RC's own replays too
        {"Naks received",          s.rc_naks,                        true},
        {"replay timeouts",        s.ep_timeouts,                    false},                    // one the Ack overtook too
        {"REPLAY_NUM rollovers",   stim[S_REPLAY_NUM],               false},
        {"RX buffer errors",       0,                                true},
    };
    VPrint("===> Link counters of the endpoint, and what the RC saw:");
    for (int i = 0; i < 12; i++)
    {
        VPrint("%s %s %u (%s%u)", i ? "," : "", k[i].name, c[i], k[i].exact ? "" : ">= ", k[i].want);
    }
    VPrint("\n");
    for (int i = 0; i < 12; i++)
    {
        unsigned want = (k[i].want > 255) ? 255 : k[i].want;
        if (k[i].exact ? c[i] != want : c[i] < want)
        {
            VPrint("**** ERROR: RC model: link counter \"%s\" = %u, expected %s%u\n", k[i].name, c[i],
                   k[i].exact ? "" : "at least ", want);
            errors++;
        }
    }

    for (int i = 0; i < 12; i += 4)
    {
        CfgSweepWr(pcie, ptr + 4 + i, 0);       // reads it back too
        Check("link counters cleared", CfgSweepRd(pcie, ptr + 4 + i), 0);
    }
    stim[S_LINK_CNT]++;
}
#endif

//-------------------------------------------------------------
// UrState()
//
// The tester (not A7RC=1): requests the endpoint must not carry out in its
// state (2.3.1), each judged by TL.UR-STATE, with Device Status after each
// group (CFG.ERR-STATUS) and the data read back:
//   - Memory Space Enable 0 (7.5.1.1): a read gets UR, a write is dropped.
//   - D3hot (5.3.1.4.1): the same; Configuration Requests are completed. Only
//     with No_Soft_Reset set: else D3hot to D0 resets the function. The RC
//     waits none of the 10 ms PCI PM gives software.
//   - AtomicOps (FetchAdd, Swap, CAS, 6.15) to an endpoint whose Device
//     Capabilities 2 has no AtomicOp Completer Supported bit (7.8.15): UR.
//-------------------------------------------------------------

static void UrState(pcieModelClass *pcie)
{
    // full: Linux sends no memory request with Memory Space Enable 0 or in
    // D3hot (its driver suspended first), nor an AtomicOp to an endpoint
    if (FullOnly("UrState() (Memory Space Enable 0, D3hot, AtomicOps)"))
    {
        return;
    }
    const int      ds = DevCtlDw(pcie);
    const uint32_t a  = bar_base[0] + 0x20;
    if (!ds || bar_size[0] < 0x40)
    {
        return;
    }
    DevStatusCheck(pcie, ds);
    PktData_t keep[4] = {0x11, 0x22, 0x33, 0x44}, drop[4] = {0xee, 0xdd, 0xcc, 0xbb};
    pcie->memWrite(a, keep, 4, 0, FW_REQUESTER_ID, SEND);
    uint32_t v;
    int      tag;

    // Memory Space Enable 0, Bus Master Enable kept
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    FaultMark("Memory Space Enable 0: a read and a write, both UR");
    CfgSweepWr(pcie, CFG_COMMAND, cmd & ~2u);
    tag = NewTag();
    ChkExpectUrState(tag);
    pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
    UrWait(tag, "a read with Memory Space Enable 0");
    ChkFault(CHK_FAULT_UR_DROP);
    pcie->memWrite(a, drop, 4, 0, FW_REQUESTER_ID, SEND);
    stim[S_UR_MSE] += 2;
    LinkIdle(200, rc_node);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
    Request(pcie, TL_MRD32, a, 0, &v, 0, "a read after the write with Memory Space Enable 0");
    DevStatusCheck(pcie, ds);

    // D3hot: the PM Capability's PowerState 11b
    uint32_t pm = 0;
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x01)
        {
            pm = ptr;
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    uint32_t pmcsr = pm ? CfgSweepRd(pcie, pm + 4) : 0;
    if (pm && (pmcsr & 8))
    {
        FaultMark("D3hot: a read and a write UR, a Configuration Read completed");
        CfgSweepWr(pcie, pm + 4, (pmcsr & 0x0000fffc & ~0x8000u) | 3);      // PME_Status (RW1C) written 0
        tag = NewTag();
        ChkExpectUrState(tag);
        pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
        UrWait(tag, "a read in D3hot");
        ChkFault(CHK_FAULT_UR_DROP);
        pcie->memWrite(a, drop, 4, 0, FW_REQUESTER_ID, SEND);
        stim[S_UR_D3] += 2;
        LinkIdle(200, rc_node);
        if (Request(pcie, TL_CFGRD0, FW_EP | 0x00, 0, &v, 0, "a Configuration Read in D3hot") != CPL_SUCCESS)
        {
            VPrint("**** ERROR: RC model: a Configuration Read in D3hot not completed successfully\n");
            errors++;
        }
        CfgSweepWr(pcie, pm + 4, pmcsr & 0x0000fffc & ~0x8000u);              // back to D0
        Request(pcie, TL_MRD32, a, 0, &v, 0, "a read after the write in D3hot");
        DevStatusCheck(pcie, ds);
    }
    else
    {
        VPrint("===> RC model: D3hot not tried: %s\n", pm ? "No_Soft_Reset 0 (D0 would reset the function)" : "no PM Capability");
    }

    // AtomicOps, if Device Capabilities 2 has no AtomicOp Completer Supported
    // (bits 9:7); the operands distinct from the data there
    uint32_t dc2 = CfgSweepRd(pcie, ds - 8 + 0x24);
    if (!(dc2 & 0x380))
    {
        static const struct { int type, dws; const char *what; } op[3] =
            {{0x0c, 1, "FetchAdd"}, {0x0d, 1, "Swap"}, {0x0e, 2, "CAS"}};
        PktData_t opnd[8] = {0x5a, 0x5a, 0x5a, 0x5a, 0x11, 0x22, 0x33, 0x44};
        FaultMark("AtomicOps to an endpoint without AtomicOp Completer support: UR");
        for (int i = 0; i < 3; i++)
        {
            tag = NewTag();
            ChkExpectUrState(tag);
            PktData_t *p = pcie->memWrite(a, opnd, 4 * op[i].dws, 0, FW_REQUESTER_ID, true);
            p[TLP_TYPE_BYTE_OFFSET] = (p[TLP_TYPE_BYTE_OFFSET] & 0xe0) | op[i].type;   // Fmt 010 kept
            p[TLP_TYPE_BYTE_OFFSET + 6] = tag;
            CalcLcrc(p);
            // non-posted (2.6.1): its credits, counted as an MWr's, move to NP;
            // else the model sends that many NP requests past the endpoint's
            // credits later on, a Receiver Overflow there (RetrainBurst()).
            // No NP request is outstanding here: the NP credits are free
            TxCreditsMove(p, FC_POST, FC_NONPOST, rc_node);
            pcie->sendPacket();
            char what[48];
            snprintf(what, sizeof what, "a 32-bit %s", op[i].what);
            UrWait(tag, what);
            stim[S_UR_ATOMIC]++;
        }
        Request(pcie, TL_MRD32, a, 0, &v, 0, "a read after the AtomicOps");
        DevStatusCheck(pcie, ds);
    }
    else
    {
        VPrint("===> RC model: AtomicOps not tried: the endpoint completes them (Device Capabilities 2 0x%08x)\n", dc2);
    }
}

//-------------------------------------------------------------
// RxFaults()
//
// The tester (not A7RC=1), after the link counters: what an endpoint's
// receiver must take or reject, each around reads that must complete:
//   - SKP Ordered Sets of COM and 1, 2, 4 and 5 SKP symbols, a few SKP
//     intervals each: taken, with no Nak and no Recovery (4.2.7.2, PL.SKP-RX).
//   - A Recovery in which the RC cuts every 8th TS short, 3 times: the
//     endpoint counts whole ones only (4.2.4.1, 4.2.6.4.1; PL.TS-SHORT).
//   - A TLP whose END goes as PAD: a framing error, a Receiver Error, so the
//     TLP is dropped and Naked (4.2.2, 3.5.3.1; PL.FRAMING-RX), and
//     Correctable (CFG.ERR-STATUS, TL.ERR-MSG).
//-------------------------------------------------------------

static void RxFaults(pcieModelClass *pcie)
{
    static const int lens[4] = {1, 2, 4, 5};
    for (int i = 0; i < 4; i++)
    {
        char what[64];
        snprintf(what, sizeof what, "the RC sends SKP Ordered Sets of %d SKP", lens[i]);
        FaultMark(what);
        SetSkpLen(lens[i], rc_node);
        ChkSkpLen(lens[i]);
        for (int r = 0; r < 3; r++)
        {
            FaultReads(pcie, 2, "a read with SKP Ordered Sets of another length");
            LinkIdle(A7RC_SKP_INTERVAL, rc_node);
        }
        SetSkpLen(0, rc_node);
        LinkIdle(a7rc_ack_ticks + 200, rc_node);
        ChkSkpLen(0);
        stim[S_SKP_LEN]++;
    }

    FaultMark("a Recovery: the RC cuts every 8th TS short, 3 times");
    ChkTsShort(true);
    SetTsShort(8, 3, rc_node);
    RetrainLink(rc_node);
    LinkIdle(1, rc_node);                       // the Recovery
    SetTsShort(0, 0, rc_node);
    ChkTsShort(false);
    stim[S_TS_SHORT]++;
    FaultReads(pcie, 2, "a read after a Recovery with TS cut short");

    FaultMark("the RC sends a TLP whose END is PAD (a framing error)");
    ChkFault(FAULT_TX_BAD_FRAME);
    InjectFault(FAULT_TX_BAD_FRAME, rc_node);
    FaultReads(pcie, 1, "a read sent with a framing error");   // one: a TLP after it would draw a Nak anyway
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_BAD_FRAME]++;
    int dc = DevCtlDw(pcie);
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }
}

//-------------------------------------------------------------
// Malformed()
//
// The tester (not A7RC=1), late: the credits are not judged after some of
// these. Malformed TLPs the endpoint must drop, each followed by a read of
// the data there (TL.MALFORMED, 2.3), with error Messages on (Faults()):
// an MWr whose Length is one DW more than its payload, one whose Length is
// one DW less (2.2.2), an MRd with TD 1 and no digest (2.2.3), an MWr and an
// MRd of undefined Fmt/Type (2.3). Then a Configuration Read with Traffic
// Class 1, Malformed by an optional check (2.2.7, 6.2.3.4): completed, or
// dropped. Device Status: Fatal (CFG.ERR-STATUS)
//-------------------------------------------------------------

static void MalSend(pcieModelClass *pcie, PktData_t *p, const char *what)
{
    CalcLcrc(p);
    FaultMark(what);
    ChkFault(CHK_FAULT_MALFORMED);
    pcie->sendPacket();
    stim[S_MAL_KIND]++;
    LinkIdle(4 * RplSym(), rc_node);
}

static void Malformed(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc || bar_size[0] < 0x80)
    {
        return;
    }
    const uint32_t a = bar_base[0] + 0x40;
    PktData_t keep[16], bad[16];
    for (int i = 0; i < 16; i++)
    {
        keep[i] = (PktData_t)(0x30 + i);
        bad[i]  = (PktData_t)(0xc0 + i);
    }
    pcie->memWrite(a, keep, 16, 0, FW_REQUESTER_ID, SEND);
    uint32_t   v;
    int        tag;
    PktData_t *p;
    auto readback = [&]()
    {
        int t = NewTag();
        pcie->memRead(a, 16, t, FW_REQUESTER_ID, SEND);
        WaitForCpl(t, 16, "a read after a Malformed TLP");
    };

    p = pcie->memWrite(a, bad, 8, 0, FW_REQUESTER_ID, true);   // 2 DW sent, Length 3
    p[TLP_TYPE_BYTE_OFFSET + 3] = 3;
    MalSend(pcie, p, "an MWr whose Length is one DW more than its payload (Malformed)");
    readback();
    p = pcie->memWrite(a + 8, bad + 8, 8, 0, FW_REQUESTER_ID, true);   // 2 DW sent, Length 1; its own bytes
    p[TLP_TYPE_BYTE_OFFSET + 3] = 1;
    MalSend(pcie, p, "an MWr whose Length is one DW less than its payload (Malformed)");
    readback();
    tag = NewTag();
    p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);      // TD 1, no digest
    p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x80;
    MalSend(pcie, p, "an MRd with TD 1 and no digest (Malformed)");
    p = pcie->memWrite(a + 8, bad, 4, 0, FW_REQUESTER_ID, true);  // Fmt 010 Type 00011: undefined
    p[TLP_TYPE_BYTE_OFFSET] = 0x43;
    MalSend(pcie, p, "an MWr of undefined Fmt/Type 43h (Malformed)");
    readback();
    tag = NewTag();
    p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);      // Fmt 000 Type 11011: undefined
    p[TLP_TYPE_BYTE_OFFSET] = 0x1b;
    MalSend(pcie, p, "an MRd of undefined Fmt/Type 1Bh (Malformed)");

    // Full from here: PME_Turn_Off and error Messages are full, and Linux sends
    // Configuration Requests on TC0 only
    if (!FullOnly("PM and Error Messages on TC 1-7, a Configuration Read on TC 1"))
    {
        // PM and Error Messages on a TC other than 0 (2.2.8.2, 2.2.8.3: receivers
        // must check): Malformed; a PME_Turn_Off so is not acted on (no PME_TO_Ack)
        p = pcie->message(MSG_PME_OFF, NULL, 0, 0, FW_REQUESTER_ID, 0, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | 0x10;
        MalSend(pcie, p, "a PME_Turn_Off on TC 1 (Malformed: PM Messages use TC0 only)");
        p = pcie->message(MSG_ERR_NONFATAL, NULL, 0, 0, FW_REQUESTER_ID, 0, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | 0x30;
        MalSend(pcie, p, "an ERR_NONFATAL on TC 3 (Malformed: Error Messages use TC0 only)");
        stim[S_MSG_TC] += 2;

        // Optional: a Configuration Read with Traffic Class 1
        FaultMark("a Configuration Read with TC 1 (Malformed by an optional check)");
        tag = NewTag();
        cpl_tag_seen = 0;
        p   = pcie->cfgRead(FW_EP | 0x00, 4, tag, FW_REQUESTER_ID, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | 0x10;
        CalcLcrc(p);
        pcie->sendPacket();
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (!(cpl_tag_seen & (1u << (tag & 0x1f))) && GetLinkTimeNs(rc_node) < t0 + 50000)
        {
            LinkIdle(10, rc_node);
        }
        VPrint("===> RC model: a Configuration Read with TC 1: %s\n", (cpl_tag_seen & (1u << (tag & 0x1f))) ? "completed" : "dropped");
        if (!(cpl_tag_seen & (1u << (tag & 0x1f))))
        {
            ChkMalformedDropped(tag);
        }
        stim[S_MAL_OPT]++;
    }

    Request(pcie, TL_CFGRD0, FW_EP | 0x00, 0, &v, 0, "a read after the Malformed TLPs");
    DevStatusCheck(pcie, dc);

    // The credits: each UpdateFC at most 45 us apart (2.6.1.2), so by then all
    // are back as the endpoint counts them; judged again from there
    uint64_t t1 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t1 + 50000)
    {
        LinkIdle(100, rc_node);
    }
    ChkFcResync();
}

//-------------------------------------------------------------
// CplRx()
//
// The tester (not A7RC=1), an endpoint with ep_dma.h's program (one that
// reads nothing within 20 us of the kick is left out): its reads
// answered by the RC itself (CplRxIn()): in CplDs of 64 bytes, UR, CA, a
// poisoned CplD, none; then read 0's tag answered once more, an Unexpected
// Completion. Parity Error Response on. The endpoint writes the data of each
// read that completed good back; then Status and Device Status (TL.CPL-RX,
// CFG.ERR-STATUS)
//-------------------------------------------------------------

static void CplRx(pcieModelClass *pcie)
{
    const int      ds  = DevCtlDw(pcie);
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x46 | 0xf9000000);   // Parity Error Response, Bus Master; Status cleared
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }
    FaultMark("the RC answers the endpoint's reads: CplDs of 64 bytes, UR, CA, poisoned, none");
    cplrx_pcie = pcie;
    cplrx_on   = true;
    pcie->configurePcie(CONFIG_DISABLE_MEM);
    uint32_t il = CfgSweepRd(pcie, 0x3c);
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_CPL_KICK);
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while ((cplrx_reads < EP_CPL_N || !cplrx_echo[0]) && GetLinkTimeNs(rc_node) < t0 + 100000 &&
           (cplrx_reads || GetLinkTimeNs(rc_node) < t0 + 20000))
    {
        LinkIdle(10, rc_node);
    }
    if (!cplrx_reads)
    {
        pcie->configurePcie(CONFIG_ENABLE_MEM);
        cplrx_on = false;
        VPrint("===> RC model: the endpoint read nothing on EP_CPL_KICK: its Completions not tried\n");
        CfgSweepWr(pcie, CFG_COMMAND, cmd | 0xf9000000);
        CfgSweepWr(pcie, 0x3c, il);
        return;
    }
    if (cplrx_tag0 >= 0)                        // an Unexpected Completion: read 0's tag, after its Completion
    {
        PktData_t d[4] = {0x55, 0xaa, 0x55, 0xaa};
        ChkFault(CHK_FAULT_CPL_UNEXP);
        pcie->partCompletionDelay(EP_CPL_BASE, d, CPL_SUCCESS, 0xf, 0x0, 1, 1, cplrx_tag0, FW_REQUESTER_ID, cplrx_rid0, false, false,
                                  false);
    }
    while (GetLinkTimeNs(rc_node) < t0 + 200000)   // past the endpoint model's Completion Timeout
    {
        LinkIdle(100, rc_node);
    }
    pcie->configurePcie(CONFIG_ENABLE_MEM);
    cplrx_on = false;
    VPrint("===> RC model: the endpoint's reads: %d of %d seen, write-backs %u %u %u %u %u\n", cplrx_reads, EP_CPL_N,
           cplrx_echo[0], cplrx_echo[1], cplrx_echo[2], cplrx_echo[3], cplrx_echo[4]);
    for (int k = 0; k < EP_CPL_N; k++)
    {
        if (k == 0 || cplrx_echo[k])
        {
            ChkCplEcho(k, !cplrx_bad[k], cplrx_echo[k]);
        }
    }
    CfgSweepRd(pcie, CFG_COMMAND);              // Status: the checker judges (TL.CPL-RX)
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0xf9000000);
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }
    CfgSweepWr(pcie, 0x3c, il);
    stim[S_CPL_RX]++;
}

//-------------------------------------------------------------
// CtoWindow()
//
// The endpoint's Completion Timeout (2.8, TL.CPL-TO): Device Status read and
// cleared, Non-Fatal Error Reporting Enable on (an ERR_NONFATAL times it),
// the RC's memory off; 'kick' starts the endpoint's reads, which the RC
// never answers (CtoIn()). Device Status read every 5 us up to 60 us after
// the first one dropped (an early timeout shows), then every 100 us, until
// the timeout's first sign, at most 50 ms and the report's slack. Returns
// the requests dropped; 0: none within 20 us of the kick
//-------------------------------------------------------------

#define CTO_WAIT_NS           50400000ull   // 50 ms (2.8), and the report's slack

template <typename K>
static unsigned CtoWindow(pcieModelClass *pcie, const K &kick, const char *what)
{
    const int ds = DevCtlDw(pcie);
    if (!ds)
    {
        return 0;
    }
    DevStatusCheck(pcie, ds);
    const uint32_t dc = CfgSweepRd(pcie, ds) & 0xffff;
    CfgSweepWr(pcie, ds, dc | 0x2);             // Non-Fatal Error Reporting Enable
    FaultMark(what);
    cto_dropped = cto_posted = 0;
    ChkCtoArm(true);
    pcie->configurePcie(CONFIG_DISABLE_MEM);
    cto_drop = true;
    kick();
    uint64_t t_kick = GetLinkTimeNs(rc_node), t0 = 0, next = 0;
    bool     seen   = false;
    for (;;)
    {
        LinkIdle(10, rc_node);
        uint64_t now = GetLinkTimeNs(rc_node);
        seen         = ChkCtoSeen(&t0);
        if (seen || (!t0 && now > t_kick + 20000) || (t0 && now > t0 + CTO_WAIT_NS))
        {
            break;
        }
        if (t0 && now >= next)
        {
            CfgSweepRd(pcie, ds);               // Device Status: the checker looks for Non-Fatal Error Detected
            next = now + ((now < t0 + 60000) ? 5000 : 100000);
        }
    }
    cto_drop = false;
    pcie->configurePcie(CONFIG_ENABLE_MEM);
    ChkCtoArm(false);
    VPrint("===> RC model: %s: %u request(s) never completed, %u posted write(s) not stored; its timeout %s\n", what,
           cto_dropped, cto_posted, seen ? "seen" : t0 ? "not seen" : "not tried: no request");
    DevStatusCheck(pcie, ds);
    CfgSweepWr(pcie, ds, dc);
    stim[S_CPL_TO] += cto_dropped;
    return cto_dropped;
}

//-------------------------------------------------------------
// CplTimeout()
//
// The tester (not A7RC=1), an endpoint with ep_dma.h's program (one that
// reads nothing within 20 us of the kick is left out): its read on
// EP_CTO_KICK, which the RC never answers; its Completion Timeout alone, no
// other error with it (CtoWindow(), TL.CPL-TO). Then a read of BAR0: the
// endpoint still answers
//-------------------------------------------------------------

static void CplTimeout(pcieModelClass *pcie)
{
    const uint32_t il  = CfgSweepRd(pcie, 0x3c);
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
    unsigned n = CtoWindow(pcie, [&]() { CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_CTO_KICK); },
                           "the RC never answers the endpoint's read (EP_CTO_KICK): its Completion Timeout");
    CfgSweepWr(pcie, 0x3c, il);
    if (n && bar_size[0])
    {
        uint32_t v;
        Request(pcie, TL_MRD32, (uint32_t)bar_base[0], 0, &v, 0, "a read after the endpoint's Completion Timeout");
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
}

//-------------------------------------------------------------
// CplPass()
//
// The tester (not A7RC=1), an endpoint with ep_dma.h's program (one that
// writes nothing within 20 us of the kick is left out; LitePCIe's DMA:
// LitePcie()): on EP_PASS_KICK it writes EP_PASS_N blocks to the RC's memory
// and counts each in BAR0 + EP_PASS_COUNT once its write is queued. The RC
// holds its UpdateFCs for 10 us, so the writes wait for credits, and reads the
// count all along: a read Completion must not pass the posted writes before it
// (2.4.1, Table 2-34 D2a), so every block a Completion counts is in the RC's
// memory when it arrives (TL.CPL-PASS), as a driver's flush read relies on
//-------------------------------------------------------------

static PktData_t PassByte(const unsigned b, const unsigned i)
{
    return (PktData_t)((b * 29 + i * 13 + 7) & 0xff);
}

// The blocks 0 to n-1 in the RC's memory
static bool PassIn(pcieModelClass *pcie, const unsigned n)
{
    for (unsigned b = 0; b < n && b < EP_PASS_N; b++)
    {
        for (unsigned i = 0; i < EP_PASS_BYTES; i++)
        {
            if ((pcie->readRamByte(EP_PASS_BASE + b * EP_PASS_BYTES + i) & 0xff) != PassByte(b, i))
            {
                return false;
            }
        }
    }
    return true;
}

static void CplPass(pcieModelClass *pcie)
{
    if (EP_SCRATCH_BYTES < EP_PASS_COUNT + 4 || !bar_size[0])
    {
        return;
    }
    for (unsigned b = 0; b < EP_PASS_N; b++)
    {
        for (unsigned i = 0; i < EP_PASS_BYTES; i++)
        {
            pcie->writeRamByte(EP_PASS_BASE + b * EP_PASS_BYTES + i, ~PassByte(b, i) & 0xff);
        }
    }
    const uint32_t il   = CfgSweepRd(pcie, 0x3c);
    const uint32_t cmd  = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    const uint32_t cnt  = (uint32_t)bar_base[0] + EP_PASS_COUNT;
    const int      tick = (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
    ChkVolatile(cnt, 4);                        // the endpoint's own count, not memory (TL.ORDER)
    PktData_t zero[4] = {0, 0, 0, 0};
    pcie->memWrite(cnt, zero, 4, 0, FW_REQUESTER_ID, SEND);
    unsigned reqs0, left;
    ChkEpDma(&reqs0, &left);
    FaultMark("the endpoint writes blocks, the RC reads their count all along: no Completion before its writes");
    HoldFc(10000 / tick, rc_node);
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_PASS_KICK);
    unsigned c = 0, reads = 0, bad = 0;
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (c < EP_PASS_N && GetLinkTimeNs(rc_node) < t0 + 300000)
    {
        int tag = NewTag();
        pcie->memRead(cnt, 4, tag, FW_REQUESTER_ID, SEND);
        if (WaitForCpl(tag, 4, "the count of the endpoint's writes") != CPL_SUCCESS)
        {
            break;
        }
        c = ((unsigned)cpl_data[0] << 24) | ((unsigned)cpl_data[1] << 16) | ((unsigned)cpl_data[2] << 8) | cpl_data[3];
        bool ok = c <= EP_PASS_N && PassIn(pcie, c);
        reads++;
        if (!ok && bad++ < 4)
        {
            VPrint("===> RC model: a read Completion counts %u block(s) written, not all in memory\n", c);
        }
        char what[128];
        snprintf(what, sizeof what, "a read's Completion counts %u block(s) of the endpoint's writes, before they are all in memory", c);
        if (c)                                  // 0: nothing to judge yet
        {
            ChkCplPass(ok, what);
        }
        unsigned reqs;
        ChkEpDma(&reqs, &left);
        if (reqs == reqs0 && GetLinkTimeNs(rc_node) > t0 + 20000)
        {
            break;                              // it writes nothing on the kick
        }
        LinkIdle(Rand(40), rc_node);
    }
    CfgSweepWr(pcie, 0x3c, il);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
    if (!reads || (c == 0 && GetLinkTimeNs(rc_node) > t0 + 20000))
    {
        VPrint("===> RC model: the endpoint wrote nothing on EP_PASS_KICK: its read ordering not tried\n");
        return;
    }
    VPrint("===> RC model: %u reads of the count behind the endpoint's writes, %u blocks, %u too early\n", reads, c, bad);
    if (c != EP_PASS_N)
    {
        VPrint("**** ERROR: RC model: the endpoint's count stopped at %u of %u blocks\n", c, EP_PASS_N);
        errors++;
    }
    stim[S_CPL_PASS] += reads;
}

//-------------------------------------------------------------
// Mrrs()
//
// The tester (not A7RC=1): Device Control (7.8.4) written as a driver does.
// Enable Relaxed Ordering and Enable No Snoop written 1 and read back
// (CFG.DEV-CTL: their default is 1, or hardwired 0). Then Max_Read_Request_
// Size 128 and 256 bytes, each with the endpoint's reads: ep_dma.h's program
// (EP_MRRS_KICK: EP_MRRS_BYTES read from the RC's memory, written back;
// one that reads nothing within 20 us is left out; LitePCIe's DMA: its
// Reader, LitePcie()). Every MRd at most the size set (TL.LENGTH); the data
// written back. Then Device Control as before (MRRS 512 bytes)
//-------------------------------------------------------------

#define MRRS_WAIT_NS          200000

static PktData_t MrrsByte(const unsigned f, const unsigned i)
{
    return (PktData_t)((f * 101 + i * 7 + 3) & 0xff);
}

static void Mrrs(pcieModelClass *pcie)
{
    const int ds = DevCtlDw(pcie);
    if (!ds)
    {
        return;
    }
    const uint32_t dc = CfgSweepRd(pcie, ds) & 0xffff;
    CfgSweepWr(pcie, ds, dc | 0x0810);          // Enable Relaxed Ordering, Enable No Snoop
    CfgSweepRd(pcie, ds);                       // CFG.DEV-CTL: 1, or 0 if it read 0 at reset
    CfgSweepWr(pcie, ds, dc);
#ifndef EP_LITEPCIE_CSR
    const uint32_t il  = CfgSweepRd(pcie, 0x3c);
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);
    for (unsigned f = 0; f < 2; f++)
    {
        unsigned mrrs = 128u << f;
        for (unsigned i = 0; i < EP_MRRS_BYTES; i++)
        {
            pcie->writeRamByte(EP_MRRS_BASE + i, MrrsByte(f, i));
            pcie->writeRamByte(EP_MRRS_ECHO + i, ~MrrsByte(f, i) & 0xff);
        }
        CfgSweepWr(pcie, ds, (dc & ~0x7000u) | (f << 12));
        char what[96];
        snprintf(what, sizeof what, "Max_Read_Request_Size %u bytes: the endpoint reads %u bytes", mrrs, EP_MRRS_BYTES);
        FaultMark(what);
        unsigned reqs0, reqs, left;
        ChkEpDma(&reqs0, &left);
        CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_MRRS_KICK);
        uint64_t t0   = GetLinkTimeNs(rc_node);
        bool     back = false;
        while (!back && GetLinkTimeNs(rc_node) < t0 + MRRS_WAIT_NS)
        {
            LinkIdle(100, rc_node);
            ChkEpDma(&reqs, &left);
            if (reqs == reqs0 && GetLinkTimeNs(rc_node) > t0 + 20000)
            {
                break;
            }
            back = true;
            for (unsigned i = 0; back && i < EP_MRRS_BYTES; i++)
            {
                back = (pcie->readRamByte(EP_MRRS_ECHO + i) & 0xff) == MrrsByte(f, i);
            }
        }
        CfgSweepWr(pcie, 0x3c, il);
        if (reqs == reqs0)
        {
            VPrint("===> RC model: the endpoint read nothing on EP_MRRS_KICK: Max_Read_Request_Size not tried\n");
            break;
        }
        if (!back)
        {
            VPrint("**** ERROR: RC model: %s: the data not written back within %u us\n", what, MRRS_WAIT_NS / 1000);
            errors++;
        }
        stim[S_MRRS]++;
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
#endif
    CfgSweepWr(pcie, ds, dc);                   // Max_Read_Request_Size as before: 512 bytes
}

//-------------------------------------------------------------
// ByteEnables()
//
// The tester (not A7RC=1): the endpoint as Completer of Byte Enables a CPU's
// loads and stores never make (2.2.5), 16 bytes into each BAR (in EP_SCRATCH
// _BYTES): a zero-length write (1 DW, Byte Enables 0000b) changes nothing; a
// zero-length read (a flush) gets one DW, Byte Count 1 (2.3.1.1); 1-DW
// writes with Byte Enables 0101b, 1010b, 1001b; 2-DW writes in one QW with
// First/Last 0110b/0110b and 0101b/1010b; reads with 1010b and 0110b/0110b,
// their enabled bytes checked; then the 16 bytes read back, each as the
// enabled bytes left it (TL.BE-RX; the checker's TL.CPL-FIELDS and TL.ORDER
// judge every Completion too)
//-------------------------------------------------------------

#define BE_OFF                0x10          // QW aligned, the bytes BE_OFF to BE_OFF + 15

static void ByteEnables(pcieModelClass *pcie)
{
    if (EP_SCRATCH_BYTES < BE_OFF + 16)
    {
        return;
    }
    char msg[160];
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        if (bar_size[b] < BE_OFF + 16)
        {
            continue;
        }
        const uint64_t a = bar_base[b] + BE_OFF;
        uint8_t        exp[16];
        PktData_t      buf[16];
        // One write of 1 DW (or of 2 in one QW) with these Byte Enables
        auto wr = [&](const uint32_t off, const unsigned dws, const uint32_t fbe, const uint32_t lbe, const uint8_t seed)
        {
            for (unsigned i = 0; i < 4 * dws; i++)
            {
                buf[i]    = (PktData_t)((seed + 37 * i) & 0xff);
                uint32_t be = (i < 4) ? fbe : lbe;
                if ((be >> (i & 3)) & 1)
                {
                    exp[off + i] = buf[i];
                }
            }
            PktData_t *p = pcie->memWrite(a + off, buf, 4 * dws, 0, FW_REQUESTER_ID, true);
            p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)((lbe << 4) | fbe);
            CalcLcrc(p);
            pcie->sendPacket();
        };
        // ... and a read: its enabled bytes as expected (a zero-length one: its DW only)
        auto rd = [&](const uint32_t off, const unsigned dws, const uint32_t fbe, const uint32_t lbe, const char *what)
        {
            int        tag = NewTag();
            PktData_t *p   = pcie->memRead(a + off, 4 * dws, tag, FW_REQUESTER_ID, true);
            p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)((lbe << 4) | fbe);
            CalcLcrc(p);
            pcie->sendPacket();
            int  st  = WaitForCpl(tag, 4 * dws, what);
            int  bad = -1;
            for (unsigned i = 0; st == CPL_SUCCESS && bad < 0 && i < 4 * dws; i++)
            {
                uint32_t be = (i < 4) ? fbe : lbe;
                bad = (((be >> (i & 3)) & 1) && cpl_data[i] != exp[off + i]) ? (int)i : -1;
            }
            snprintf(msg, sizeof(msg), "BAR%d + 0x%x: %s: status %d, %d bytes; byte %d 0x%02x, 0x%02x expected", b, BE_OFF + off,
                     what, st, cpl_bytes, bad, bad >= 0 ? cpl_data[bad] : 0, bad >= 0 ? exp[off + bad] : 0);
            ChkBeRx(st == CPL_SUCCESS && cpl_bytes == (int)(4 * dws) && bad < 0, msg);
        };

        // the bytes known first
        for (int i = 0; i < 16; i++)
        {
            exp[i] = buf[i] = (PktData_t)(0x5a + 16 * b + i);
        }
        for (unsigned off = 0; off < 16; off += 4 * ((EP_MAX_DW < 4) ? 1 : 4))
        {
            pcie->memWrite(a + off, &buf[off], (EP_MAX_DW < 4) ? 4 : 16, 0, FW_REQUESTER_ID, SEND);
        }
        FaultMark("zero-length and non-contiguous Byte Enables (2.2.5)");
        wr(0, 1, 0x0, 0x0, 0xf0);               // zero-length: nothing written
        rd(4, 1, 0x0, 0x0, "a zero-length read");
        stim[S_ZERO_LEN] += 2;
        wr(0, 1, 0x5, 0x0, 0x11);
        wr(4, 1, 0xa, 0x0, 0x22);
        wr(8, 1, 0x9, 0x0, 0x33);
        rd(4, 1, 0xa, 0x0, "a 1-DW read, Byte Enables 1010b");
        stim[S_BE_NC] += 4;
        if (EP_MAX_DW >= 2)
        {
            wr(0, 2, 0x6, 0x6, 0x44);
            wr(8, 2, 0x5, 0xa, 0x55);
            rd(0, 2, 0x6, 0x6, "a 2-DW read in one QW, Byte Enables 0110b/0110b");
            stim[S_BE_NC] += 3;
        }
        // all 16 back: as the enabled bytes left them
        for (unsigned off = 0; off < 16; off += 4)
        {
            rd(off, 1, 0xf, 0x0, "a DW read back");
        }
    }
}

//-------------------------------------------------------------
// Overflow()
//
// The tester's last stage (not A7RC=1): posted writes past the endpoint's
// posted header credits, back to back, the RC's credit check off; then each
// read back. One lost is a Receiver Overflow (2.6.1.2), Fatal: Device
// Status and ERR_FATAL (CFG.ERR-STATUS, TL.ERR-MSG); the check is optional,
// so A7RC_NO_OVERFLOW_CHECK for an endpoint without it. An endpoint that
// drains fast enough loses none, and owes nothing. The credits are not
// judged after it (FC.RETURN): the spec leaves them undefined past an
// overflow. Not with infinite posted header credits
//-------------------------------------------------------------

static void Overflow(pcieModelClass *pcie)
{
    // full: an optional check (2.6.1.2); a Root Port keeps to the credits
    if (FullOnly("Overflow() (posted writes past the credits)"))
    {
        return;
    }
    unsigned hdr, data;
    if (!ChkEpPostCredits(&hdr, &data) || hdr == 0 || bar_size[0] < 4)
    {
        return;
    }
    const uint32_t span = (bar_size[0] < 4096) ? bar_size[0] : 4096;
    const uint32_t n    = (2 * hdr + 16 < span / 4) ? 2 * hdr + 16 : span / 4;   // each DW written once
    FaultMark("the RC sends posted writes past the endpoint's credits");
    ChkFault(CHK_FAULT_OVERFLOW);
    SetTxFcIgnore(true, rc_node);               // the RC's credit check off, its own flow control on
    for (uint32_t i = 0; i < n; i++)
    {
        uint32_t  v      = 0x0f1f0000 | i;
        PktData_t buf[4] = {(PktData_t)(v >> 24), (PktData_t)((v >> 16) & 0xff), (PktData_t)((v >> 8) & 0xff),
                            (PktData_t)(v & 0xff)};
        pcie->memWrite(bar_base[0] + 4 * i, buf, 4, 0, FW_REQUESTER_ID, SEND);
    }
    SetTxFcIgnore(false, rc_node);
    LinkIdle(4 * RplSym(), rc_node);
    unsigned lost = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        int tag = NewTag();
        pcie->memRead(bar_base[0] + 4 * i, 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 4, "a read after the overflow");
        lost += cpl_tag_data[tag] != (0x0f1f0000 | i);
    }
    VPrint("===> RC model: %u of %u writes past the credits lost (Receiver Overflow)\n", lost, n);
#ifndef A7RC_NO_OVERFLOW_CHECK                   // an endpoint without the optional check (2.6.1.2) owes nothing
    ChkOverflow(lost);
#else
    ChkOverflow(0);
#endif
    int dc = DevCtlDw(pcie);
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }
    stim[S_OVERFLOW] += lost;
}

//-------------------------------------------------------------
// Dma()
//
// The tester (not A7RC=1): the endpoint's own requests. The RC writes
// EP_DMA_KICK to Interrupt Line, and the endpoint program (ep_dma.h) writes a
// block to the RC's memory and reads it back. The RC holds its UpdateFCs for
// 10 us (under the 30 us limit, 2.6.1.2): the endpoint runs out of posted
// credits and must wait. The checker judges (TL.REQ-*, FC.EP-CREDITS).
//-------------------------------------------------------------

static void Dma(pcieModelClass *pcie)
{
    uint32_t il   = CfgSweepRd(pcie, 0x3c);
    int      tick = (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
    FaultMark("the RC holds its UpdateFCs; the endpoint's DMA");
    HoldFc(10000 / tick, rc_node);
    stim[S_FC_HOLD]++;
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_DMA_KICK);

    unsigned reqs = 0, left = 1;
    uint64_t t0   = GetLinkTimeNs(rc_node);
    while ((reqs < 2 * EP_DMA_N || left) && GetLinkTimeNs(rc_node) < t0 + 300000)
    {
        LinkIdle(100, rc_node);
        ChkEpDma(&reqs, &left);
    }
    stim[S_EP_REQ] += reqs;
    if (reqs < 2 * EP_DMA_N || left)
    {
        VPrint("**** ERROR: RC model: the endpoint's DMA: %u request(s) seen, %u not completed\n", reqs, left);
        errors++;
    }
}

//-------------------------------------------------------------
// Msi()
//
// The tester (not A7RC=1): the endpoint's MSI (6.1.4). The RC programs the
// MSI Capability (Message Address and Data, MSI Enable) and rings the
// doorbell (ep_msi.h): the endpoint writes a marker to the RC's memory, then
// sends its MSI. First one ring, the RC waiting for its MSI. Then the RC
// rings MSI_BURST times back to back and holds its UpdateFCs for 20 us: two
// posted TLPs each, more than the RC's posted header credits
// (A7RC_P_HDR_CR), so markers wait in the endpoint for credits, and each MSI
// must stay behind its marker (2.4.1). Then MSI Enable off and the doorbell
// once more: no MSI may follow. The checker judges (TL.MSI, CFG.MSI-CAP,
// TL.REQ-BME); an endpoint without the doorbell builds with -DA7RC_NO_MSI.
//-------------------------------------------------------------

#define MSI_BURST             20
#define MSI_ADDR64            0xffffffffcull   // a Message Address above 4 GB (TL.MSI-64)
#define MSI_WAIT_NS           300000
#define MSI_MARK(_i)          (0x4d530000u | (_i))

// Rings doorbell slot 'slot' with 'mark', the marker the endpoint writes back
static void MsiRing(pcieModelClass *pcie, const uint32_t bar0, const unsigned slot, const uint32_t mark)
{
    PktData_t buf[4] = {(PktData_t)(mark >> 24), (PktData_t)((mark >> 16) & 0xff), (PktData_t)((mark >> 8) & 0xff),
                        (PktData_t)(mark & 0xff)};    // big-endian
    pcie->memWrite(bar0 + EP_MSI_DOORBELL + 4 * (slot % EP_MSI_SLOTS), buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);
    stim[S_MSI]++;
}

static void Msi(pcieModelClass *pcie)
{
    // The MSI Capability
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, ctl = 0;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        ctl = CfgSweepRd(pcie, ptr);
        if ((ctl & 0xff) == 0x05)
        {
            break;
        }
        ptr = (ctl >> 8) & 0xfc;
    }
    if (ptr < 0x40 || (ctl & 0xff) != 0x05)
    {
        VPrint("**** ERROR: RC model: no MSI Capability (build with -DA7RC_NO_MSI for an endpoint without MSI)\n");
        errors++;
        return;
    }
    bool     b64  = (ctl >> 23) & 1;
    uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    uint32_t cmd  = CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepWr(pcie, CFG_COMMAND, (cmd & 0xffff) | 0x6);   // Memory Space and Bus Master Enable
    CfgSweepWr(pcie, ptr + 4, EP_MSI_ADDR);
    if (b64)
    {
        CfgSweepWr(pcie, ptr + 8, 0);
    }
    CfgSweepWr(pcie, ptr + (b64 ? 12 : 8), EP_MSI_DATA);
    CfgSweepWr(pcie, ptr, (ctl & ~0x00700000u) | 0x00010000);   // MSI Enable, one vector

    ChkMsiExpect(EP_MSI_MARKER);
    int  tick = (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
    bool ok   = true;
    for (unsigned round = 0; round < 2; round++)
    {
        unsigned n    = round ? MSI_BURST : 1;
        unsigned seen = ChkMsiSeen();
        for (unsigned i = 0; i < n; i++)
        {
            MsiRing(pcie, bar0, i, MSI_MARK(round * 0x100 + i));
        }
        // The hold after the rings: the RC's own writes are out before it
        // starves the endpoint, so the two never wait on each other
        if (round)
        {
            FaultMark("the RC holds its UpdateFCs; MSI doorbells back to back");
            HoldFc(20000 / tick, rc_node);
            stim[S_FC_HOLD]++;
        }
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (ChkMsiSeen() < seen + n && GetLinkTimeNs(rc_node) < t0 + MSI_WAIT_NS)
        {
            LinkIdle(100, rc_node);
        }
        LinkIdle(1000, rc_node);                   // an MSI too many would come now
        if (ChkMsiSeen() != seen + n)
        {
            VPrint("**** ERROR: RC model: %u doorbell(s), %u MSI(s) within %u us\n", n, ChkMsiSeen() - seen,
                   MSI_WAIT_NS / 1000);
            errors++;
            ok = false;
            break;
        }
    }

    // A Message Address above 4 GB (6.1.4, TL.MSI-64): one ring, its MSI to the
    // whole address in a 4 DW header; then FEE00000h again (not after an MSI
    // already missing)
    if (b64 && ok)
    {
        CfgSweepWr(pcie, ptr + 4, (uint32_t)MSI_ADDR64);
        CfgSweepWr(pcie, ptr + 8, (uint32_t)(MSI_ADDR64 >> 32));
        unsigned seen = ChkMsiSeen();
        MsiRing(pcie, bar0, 0, MSI_MARK(0x300));
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (ChkMsiSeen() == seen && GetLinkTimeNs(rc_node) < t0 + MSI_WAIT_NS)
        {
            LinkIdle(100, rc_node);
        }
        ChkMsi64(ChkMsiSeen() != seen, MSI_ADDR64);
        CfgSweepWr(pcie, ptr + 4, EP_MSI_ADDR);
        CfgSweepWr(pcie, ptr + 8, 0);
        stim[S_MSI_64]++;
    }

    // MSI Enable off: the doorbell sends nothing (TL.MSI: no write to the
    // Message Address with MSI Enable 0)
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
    unsigned seen = ChkMsiSeen();
    MsiRing(pcie, bar0, 0, MSI_MARK(0x200));
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t0 + 20000)
    {
        LinkIdle(100, rc_node);
    }
    if (ChkMsiSeen() != seen)
    {
        VPrint("**** ERROR: RC model: an MSI after MSI Enable was cleared\n");
        errors++;
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd & 0xffff);
}

//-------------------------------------------------------------
// RetrainNow() / RetrainGen2()
//
// One Recovery the RC directs (4.2.6.5), whatever is in flight: to Gen
// 'gen', or without a speed change (0); counted in stim[kind]. Then back to
// Gen2, when both sides advertised it before ('g2', BothGen2())
//-------------------------------------------------------------

static bool BothGen2(pcieModelClass *pcie)
{
    return (GetLtssmRates(rc_node) & pcie->getTS(0).datarate & TS_DATA_RATE_GEN2) == TS_DATA_RATE_GEN2;
}

static void RetrainNow(const int gen, const int kind)
{
    if (gen)
    {
        ChangeLinkSpeed(gen, rc_node);
    }
    else
    {
        RetrainLink(rc_node);
    }
    LinkIdle(1, rc_node);                       // the Recovery
    stim[kind]++;
    if (gen && GetLinkSpeed(rc_node) != gen)
    {
        VPrint("**** ERROR: RC model: the link at Gen%d after the change to Gen%d\n", GetLinkSpeed(rc_node), gen);
        errors++;
    }
}

static void RetrainGen2(const bool g2)
{
    if (g2 && GetLinkSpeed(rc_node) != 2)
    {
        ChangeLinkSpeed(2, rc_node);
        LinkIdle(1, rc_node);
        if (GetLinkSpeed(rc_node) != 2)
        {
            VPrint("**** ERROR: RC model: the link at Gen%d after the change back to Gen2\n", GetLinkSpeed(rc_node));
            errors++;
        }
    }
}

#ifdef EP_LITEPCIE_CSR
//-------------------------------------------------------------
// LitePcie()
//
// The tester (not A7RC=1), for an endpoint with LitePCIe's DMA
// (EP_LITEPCIE_CSR in its usercode, litepcie_host.h): what LitePCIe's Linux
// driver and litepcie_util dma_test do, on the RC's memory.
//   - Probe: ctrl reset, the identifier, scratch; the PHY registers against
//     the Command register, MSI Enable and Device Control.
//   - Prog mode, Writer IRQs only: lp_bufs buffers through Reader, loopback
//     and Writer, an IRQ every lp_per_irq. At its n-th MSI the first
//     n * lp_per_irq RX buffers must be in memory (2.4.1: the MSI after the
//     data); after each loop status read, every buffer it counts (a
//     Completion does not pass the posted writes before it).
//   - Loop mode, both IRQs, as dma_test: the driver's start, its interrupt
//     handler (vector, loop status, clear), LP_LOOPS passes, its stop. Each
//     RX buffer checked at its Writer IRQ; each TX slot refilled with new
//     data once the Reader's loop status counts it read.
//   - Loop mode again, the RC retraining the link RETRAIN_DMA_COUNT times at
//     random moments (LpLoop()): the endpoint's MemWr and MRd and the RC's
//     CplDs in flight.
//   - The data: one 32-bit counter through all buffers, wrapping in Loop mode.
//   - Where the buffers lie: A7RC_LP_BASE, the Reader's from it, the Writer's
//     16 MB on (default 0x01000000). At or above 4 GB, as on a host with RAM
//     there, for an endpoint with 64-bit DMA addresses (LitePCIe's
//     DMA_ADDR_WIDTH 64): each descriptor's address [63:32] goes with its
//     table_we write, as the driver writes it, and the MSI goes to an address
//     above 4 GB too (LP_MSI_ADDR64).
//-------------------------------------------------------------

#include "litepcie_host.h"

#define LP_RING_BYTES         65536         // a table's buffers, at least (dma_test: 2 MB)
#define LP_BUFS_MAX           256           // descriptors a table, at most (dma_test: 256)
#define LP_LOOPS              3             // Loop mode passes, each way
#define LP_BASE               0x01000000ull // the RC's memory: the Reader's buffers (A7RC_LP_BASE)
#define LP_RX_OFFSET          0x01000000ull // ... the Writer's, from there
#define LP_MSI_ADDR64         0xffffffffcull  // the MSI's Message Address with buffers above 4 GB
#define LP_POISON             0xdeadbeefu
#define LP_WAIT_NS            1000000

static uint32_t lp_csr   = 0;               // BAR0 + EP_LITEPCIE_CSR
static unsigned lp_bytes = 512;             // a buffer, A7RC_LP_BYTES (dma_test: 8192)
static unsigned lp_bufs    = 8;             // descriptors a table (dma_test: 256)
static unsigned lp_per_irq = 2;             // an IRQ every lp_per_irq buffers, 4 a table (dma_test: 32, 8 a table)
static uint64_t lp_tx_base = LP_BASE;       // the Reader's buffers, A7RC_LP_BASE
static uint64_t lp_rx_base = LP_BASE + LP_RX_OFFSET;   // the Writer's

static uint32_t LpRd(pcieModelClass *pcie, const uint32_t off)
{
    uint32_t v = 0;
    Request(pcie, TL_MRD32, lp_csr + off, 0, &v, 0, "LitePCIe register read");
    return __builtin_bswap32(v);            // readl(): little-endian
}

static void LpWr(pcieModelClass *pcie, const uint32_t off, const uint32_t v)
{
    PktData_t buf[4] = {(PktData_t)(v & 0xff), (PktData_t)((v >> 8) & 0xff), (PktData_t)((v >> 16) & 0xff),
                        (PktData_t)(v >> 24)};                       // writel(): little-endian
    pcie->memWrite(lp_csr + off, buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);
}

// The data: one 32-bit counter through every buffer of the stage, Prog mode's
// buffers 0 to lp_bufs - 1, then Loop mode's. It starts so that it wraps in the
// middle of Loop mode. A wrong word tells where it came from
static uint32_t lp_seq0 = 0;

static uint32_t LpPattern(const unsigned n, const unsigned w)    // buffer n, word w
{
    return lp_seq0 + n * (lp_bytes / 4) + w;
}

// Buffer n into its TX slot
static void LpPut(pcieModelClass *pcie, const unsigned n)
{
    for (unsigned w = 0; w < lp_bytes / 4; w++)
    {
        pcie->writeRamWord(lp_tx_base + n % lp_bufs * lp_bytes + 4 * w, LpPattern(n, w), 1);
    }
}

// Buffers first.. into the TX slots, the RX slots poisoned
static void LpFill(pcieModelClass *pcie, const unsigned first)
{
    for (unsigned b = 0; b < lp_bufs; b++)
    {
        LpPut(pcie, first + b);
        for (unsigned w = 0; w < lp_bytes / 4; w++)
        {
            pcie->writeRamWord(lp_rx_base + b * lp_bytes + 4 * w, LP_POISON, 1);
        }
    }
}

// Buffers first.., in a row, in the RX slots
static unsigned LpRxDone(pcieModelClass *pcie, const unsigned first)
{
    unsigned b = 0;
    for (; b < lp_bufs; b++)
    {
        for (unsigned w = 0; w < lp_bytes / 4; w++)
        {
            if (pcie->readRamWord(lp_rx_base + b * lp_bytes + 4 * w, 1) != LpPattern(first + b, w))
            {
                return b;
            }
        }
    }
    return b;
}

// Buffer n in its RX slot, every word; the first wrong ones printed with the
// buffer and word their value belongs to. False: one or more wrong
static bool LpCheck(pcieModelClass *pcie, const unsigned n)
{
    const unsigned words = lp_bytes / 4;
    unsigned       bad   = 0;
    for (unsigned w = 0; w < words; w++)
    {
        uint32_t got = pcie->readRamWord(lp_rx_base + n % lp_bufs * lp_bytes + 4 * w, 1);
        if (got != LpPattern(n, w) && bad++ < 4)
        {
            uint32_t at = got - lp_seq0;
            if (got == LP_POISON)
            {
                VPrint("**** ERROR: RC model: LitePCIe buffer %u word %u: never written\n", n, w);
            }
            else if (at < (lp_bufs + LP_LOOPS * lp_bufs) * words)
            {
                VPrint("**** ERROR: RC model: LitePCIe buffer %u word %u: 0x%08x, buffer %u word %u's\n", n, w, got,
                       at / words, at % words);
            }
            else
            {
                VPrint("**** ERROR: RC model: LitePCIe buffer %u word %u: 0x%08x, 0x%08x expected\n", n, w, got,
                       LpPattern(n, w));
            }
        }
    }
    if (bad)
    {
        VPrint("**** ERROR: RC model: LitePCIe buffer %u: %u of %u words wrong\n", n, bad, words);
        errors++;
    }
    return bad == 0;
}

// The driver's start of one engine (4.2 of the port spec): disable, table
// reset, Prog mode, the descriptors, then Loop mode if 'loop', enable
static void LpStart(pcieModelClass *pcie, const uint32_t eng, const uint64_t base, const bool loop, const bool irqs,
                    const unsigned bufs = 0)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_ENABLE, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, 0);
    for (unsigned i = 0; i < (bufs ? bufs : lp_bufs); i++)
    {
        bool     irq = irqs && (i % lp_per_irq) == lp_per_irq - 1;
        uint64_t a   = base + (uint64_t)i * lp_bytes;
        LpWr(pcie, b + LP_DMA_TABLE_VALUE_HI, LP_DMA_LAST_DISABLE | (irq ? 0 : LP_DMA_IRQ_DISABLE) | lp_bytes);
        LpWr(pcie, b + LP_DMA_TABLE_VALUE_LO, (uint32_t)a);
        LpWr(pcie, b + LP_DMA_TABLE_WE, (uint32_t)(a >> 32));   // the push; address [63:32], as the driver
    }
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, loop ? 1 : 0);
    LpWr(pcie, b + LP_DMA_ENABLE, 1);
}

// The driver's stop (4.4)
static void LpStop(pcieModelClass *pcie, const uint32_t eng)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
    LinkIdle(1000, rc_node);
    LpWr(pcie, b + LP_DMA_ENABLE, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
}

// Buffers done, from a loop status. Loop mode: (count * table + index) + 1,
// as the driver counts (the first one retired gives 0, 0). Prog mode: the
// index counts every one retired
static unsigned LpCount(const uint32_t ls)
{
    return (ls >> 16) * lp_bufs + (ls & 0xffff) + 1;
}

static unsigned LpProgCount(const uint32_t ls)
{
    return (ls >> 16) * 0x10000u + (ls & 0xffff);
}

#define RETRAIN_DMA_COUNT     6             // Recoveries in the second Loop mode pass

static unsigned LpLoop(pcieModelClass *pcie, const uint64_t lp_wait, const int retrains);

// A7RC_CPL_TO=1 (make CPL_TO=1; off by default: up to 50 ms of link time):
// the Reader in Prog mode, one buffer, its reads never answered: the
// endpoint's Completion Timeout (2.8; CtoWindow(), TL.CPL-TO); the driver's
// stop. Then one buffer through Reader, loopback and Writer, the RC
// answering, its data checked: the DMA did not hang
static void LpCplTimeout(pcieModelClass *pcie, const uint64_t lp_wait)
{
    const char *env = getenv("A7RC_CPL_TO");
    if (!env || !atoi(env))
    {
        return;
    }
    unsigned n = CtoWindow(pcie, [&]() { LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false, 1); },
                           "the RC never answers the LitePCIe Reader's reads: its Completion Timeout");
    LpStop(pcie, LP_DMA_READER);
    if (!n)
    {
        VPrint("**** ERROR: RC model: LitePCIe: the Reader sent no read\n");
        errors++;
        return;
    }
    LpFill(pcie, 0);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, false, 1);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false, 1);
    unsigned w   = 0;
    uint64_t t0  = GetLinkTimeNs(rc_node);
    while (w < 1 && GetLinkTimeNs(rc_node) < t0 + lp_wait)
    {
        LinkIdle(100, rc_node);
        w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
    }
    Check("LitePCIe after the Completion Timeout: a buffer through Reader and Writer", w, 1);
    LpCheck(pcie, 0);
    VPrint("===> LitePCIe: after the Completion Timeout, %u buffer of %u bytes through Reader and Writer\n", w, lp_bytes);
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
}

static void LitePcie(pcieModelClass *pcie)
{
    lp_csr = (bar_base[0] ? bar_base[0] : FW_WINDOW_BASE) + EP_LITEPCIE_CSR;
    const char *bytes_env = getenv("A7RC_LP_BYTES");
    if (bytes_env && *bytes_env)
    {
        lp_bytes = (unsigned)strtoul(bytes_env, NULL, 10);
        if (lp_bytes < 8 || lp_bytes > 65536 || lp_bytes % 8)
        {
            VPrint("**** ERROR: RC model: A7RC_LP_BYTES %s: 8 to 65536, a multiple of 8; 512 taken\n", bytes_env);
            errors++;
            lp_bytes = 512;
        }
    }
    // The table: LP_RING_BYTES at least, 8 to LP_BUFS_MAX buffers. In Loop mode
    // LitePCIe's Reader runs on by itself; the driver refills a TX buffer
    // after the Reader's loop status counts it read and keeps half its 256
    // buffers ahead (litepcie_dma.c, "Writing too late" in main.c). The RC's
    // interrupt handler takes some 30 us: a table of 8 small buffers is read
    // again before it is refilled (4 KB in 512-byte buffers, about 30 us)
    lp_bufs    = LP_RING_BYTES / lp_bytes;
    lp_bufs    = (lp_bufs < 8) ? 8 : (lp_bufs > LP_BUFS_MAX) ? LP_BUFS_MAX : lp_bufs;
    lp_per_irq = lp_bufs / 4;
    const char *base_env = getenv("A7RC_LP_BASE");
    if (base_env && *base_env)
    {
        lp_tx_base = (uint64_t)strtoull(base_env, NULL, 0);
        if (lp_tx_base % 4096 || lp_tx_base == 0 || lp_tx_base + LP_RX_OFFSET + lp_bufs * 65536ull < lp_tx_base)
        {
            VPrint("**** ERROR: RC model: A7RC_LP_BASE %s: page aligned, not 0, not at the top; 0x%llx taken\n", base_env,
                   (unsigned long long)LP_BASE);
            errors++;
            lp_tx_base = LP_BASE;
        }
        lp_rx_base = lp_tx_base + LP_RX_OFFSET;
    }
    const bool hi = (lp_tx_base + (uint64_t)lp_bufs * lp_bytes - 1) >> 32;   // buffers at or above 4 GB
    VPrint("===> LitePCIe: buffers at 0x%llx (Reader) and 0x%llx (Writer)\n", (unsigned long long)lp_tx_base,
           (unsigned long long)lp_rx_base);
    const uint64_t lp_wait = LP_WAIT_NS + (uint64_t)LP_LOOPS * lp_bufs * lp_bytes * 20;   // at least 50 MB/s
    lp_seq0 = 0u - (lp_bufs + LP_LOOPS * lp_bufs / 2) * (lp_bytes / 4);
    uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepWr(pcie, CFG_COMMAND, (cmd & 0xffff) | 0x6);   // Memory Space and Bus Master Enable

    // ---- Probe ----
    LpWr(pcie, LP_CTRL_RESET, 1);
    LinkIdle(1000, rc_node);
    char id[257];
    unsigned n = 0;
    for (; n < 256; n++)
    {
        id[n] = (char)(LpRd(pcie, LP_IDENTIFIER + 4 * n) & 0xff);
        if (id[n] == 0)
        {
            break;
        }
    }
    id[n] = 0;
    VPrint("===> LitePCIe: identifier \"%s\"\n", id);
    if (n == 0 || n == 256)
    {
        VPrint("**** ERROR: RC model: LitePCIe identifier: %s\n", n ? "no NUL in 256 bytes" : "empty");
        errors++;
    }
    Check("LitePCIe scratch", LpRd(pcie, LP_CTRL_SCRATCH), LP_SCRATCH_RESET);
    LpWr(pcie, LP_CTRL_SCRATCH, 0x5a5aa5a5u);
    Check("LitePCIe scratch written", LpRd(pcie, LP_CTRL_SCRATCH), 0x5a5aa5a5u);

    // MSI, as Msi() programs it; no markers here
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, ctl = 0;
    for (int k = 0; k < 48 && ptr >= 0x40; k++)
    {
        ctl = CfgSweepRd(pcie, ptr);
        if ((ctl & 0xff) == 0x05)
        {
            break;
        }
        ptr = (ctl >> 8) & 0xfc;
    }
    if (ptr < 0x40 || (ctl & 0xff) != 0x05)
    {
        VPrint("**** ERROR: RC model: LitePCIe: no MSI Capability\n");
        errors++;
        return;
    }
    // with buffers above 4 GB, the MSI above it too (a 64-bit Message Address)
    bool     b64      = (ctl >> 23) & 1;
    uint64_t msi_addr = (hi && b64) ? LP_MSI_ADDR64 : EP_MSI_ADDR;
    CfgSweepWr(pcie, ptr + 4, (uint32_t)msi_addr);
    if (b64)
    {
        CfgSweepWr(pcie, ptr + 8, (uint32_t)(msi_addr >> 32));
    }
    CfgSweepWr(pcie, ptr + (b64 ? 12 : 8), EP_MSI_DATA);
    CfgSweepWr(pcie, ptr, (ctl & ~0x00700000u) | 0x00010000);
    if (hi)
    {
        VPrint("===> LitePCIe: MSI to 0x%llx\n", (unsigned long long)msi_addr);
    }
    ChkMsiExpect(0);

    // The PHY registers: link up, MSI and Bus Master Enable, MRRS and MPS at
    // most what Device Control allows
    uint32_t pc = CfgSweepRd(pcie, 0x34) & 0xfc, pcd = 0;
    for (int k = 0; k < 48 && pc >= 0x40; k++)
    {
        pcd = CfgSweepRd(pcie, pc);
        if ((pcd & 0xff) == 0x10)
        {
            break;
        }
        pc = (pcd >> 8) & 0xfc;
    }
    uint32_t dc   = (pc >= 0x40) ? CfgSweepRd(pcie, pc + 8) : 0;
    uint32_t mps  = LpRd(pcie, LP_PHY_MAX_PAYLOAD), mrrs = LpRd(pcie, LP_PHY_MAX_REQUEST);
    Check("LitePCIe link status [0]", LpRd(pcie, LP_PHY_LINK_STATUS) & 1, 1);
    Check("LitePCIe MSI enable", LpRd(pcie, LP_PHY_MSI_ENABLE) & 1, 1);
    Check("LitePCIe bus master enable", LpRd(pcie, LP_PHY_BUS_MASTER) & 1, 1);
    if (mps < 128 || (mps & (mps - 1)) || mps > (128u << ((dc >> 5) & 7)) ||
        mrrs < 128 || (mrrs & (mrrs - 1)) || mrrs > (128u << ((dc >> 12) & 7)))
    {
        VPrint("**** ERROR: RC model: LitePCIe MPS %u, MRRS %u bytes; Device Control 0x%04x\n", mps, mrrs, dc & 0xffff);
        errors++;
    }
    VPrint("===> LitePCIe: MPS %u, MRRS %u bytes\n", mps, mrrs);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 1);

    // ---- Prog mode: the MSI after its data; the loop status behind it ----
    // The RC holds its UpdateFCs for 10 us, so the Writer's MemWr wait for
    // credits; the RC reads the Writer's loop status all along: its Completion
    // must not pass the MemWr before it (2.4.1, D2a), so the buffers it counts
    // are in memory as it arrives (TL.CPL-PASS)
    LpFill(pcie, 0);
    LpWr(pcie, LP_MSI_ENABLE, 1u << LP_WRITER_IRQ);
    HoldFc(10000 / ((GetLinkSpeed(rc_node) == 2) ? 2 : 4), rc_node);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, true);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false);
    unsigned msis = 0, seen = ChkMsiSeen(), done = 0, w_cnt = 0, pass_rd = 0, pass_cnt = 0;
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (w_cnt < lp_bufs && GetLinkTimeNs(rc_node) < t0 + lp_wait)
    {
        LinkIdle(10, rc_node);
        if (pass_cnt < lp_bufs)
        {
            pass_cnt = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
            unsigned in = LpRxDone(pcie, 0);
            char     what[128];
            snprintf(what, sizeof what, "the LitePCIe Writer's loop status counts %u buffer(s), %u in memory at its Completion",
                     pass_cnt, in);
            if (pass_cnt)                       // 0: nothing to judge yet
            {
                ChkCplPass(in >= ((pass_cnt < lp_bufs) ? pass_cnt : lp_bufs), what);
                pass_rd++;
            }
        }
        if (ChkMsiSeen() == seen + msis)
        {
            continue;
        }
        msis = ChkMsiSeen() - seen;
        done = LpRxDone(pcie, 0);
        unsigned need = msis * lp_per_irq;
        if (done < ((need < lp_bufs) ? need : lp_bufs))
        {
            VPrint("**** ERROR: RC model: LitePCIe: MSI %u with %u RX buffer(s) in memory, %u expected\n", msis, done,
                   need);
            errors++;
        }
        uint32_t v = LpRd(pcie, LP_MSI_VECTOR);
        if (v & (1u << LP_WRITER_IRQ))
        {
            w_cnt = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
            done  = LpRxDone(pcie, 0);
            if (done < w_cnt)
            {
                VPrint("**** ERROR: RC model: LitePCIe: loop status says %u buffer(s), %u in memory\n", w_cnt, done);
                errors++;
            }
        }
        LpWr(pcie, LP_MSI_CLEAR, v);
    }
    Check("LitePCIe Prog mode: RX buffers", LpRxDone(pcie, 0), lp_bufs);
    for (unsigned b = LpRxDone(pcie, 0); b < lp_bufs; b++)
    {
        LpCheck(pcie, b);                   // what came instead
    }
    Check("LitePCIe Prog mode: Reader loop status", LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LOOP_STATUS)),
          lp_bufs);
    if (msis == 0 || msis > lp_bufs / lp_per_irq)
    {
        VPrint("**** ERROR: RC model: LitePCIe Prog mode: %u MSI(s), 1 to %u expected\n", msis, lp_bufs / lp_per_irq);
        errors++;
    }
    VPrint("===> LitePCIe: Prog mode, %u buffers of %u bytes, %u MSI(s); %u loop status reads behind the Writer\n", lp_bufs,
           lp_bytes, msis, pass_rd);
    stim[S_CPL_PASS] += pass_rd;
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
    stim[S_LITEPCIE] += lp_bufs;

    // ---- Loop mode, as dma_test; then again, with Recoveries ----
    stim[S_LITEPCIE] += LpLoop(pcie, lp_wait, 0);
    lp_seq0 += 0x40000000u;                 // other data than the pass before
    stim[S_LITEPCIE] += LpLoop(pcie, lp_wait, RETRAIN_DMA_COUNT);
    LpCplTimeout(pcie, lp_wait);            // make CPL_TO=1

    // ---- Max_Read_Request_Size 128 and 256 bytes (7.8.4): the PHY's register
    // follows Device Control, the Reader's MRd keep to it (TL.LENGTH); a table
    // through Reader, loopback and Writer, checked ----
    for (unsigned f = 0; pc >= 0x40 && f < 2; f++)
    {
        uint32_t m = 128u << f;
        CfgSweepWr(pcie, pc + 8, (dc & 0x8fffu) | (f << 12));
        Check("LitePCIe max_request_size after Device Control's MRRS", LpRd(pcie, LP_PHY_MAX_REQUEST), m);
        char what[96];
        snprintf(what, sizeof what, "Max_Read_Request_Size %u bytes: the LitePCIe Reader in Prog mode, %u buffers", m, lp_bufs);
        FaultMark(what);
        LpFill(pcie, 0);
        LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, false);
        LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false);
        unsigned w  = 0;
        uint64_t t1 = GetLinkTimeNs(rc_node);
        while (w < lp_bufs && GetLinkTimeNs(rc_node) < t1 + lp_wait)
        {
            LinkIdle(100, rc_node);
            w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
        }
        Check(m == 128 ? "LitePCIe with MRRS 128: RX buffers" : "LitePCIe with MRRS 256: RX buffers", LpRxDone(pcie, 0), lp_bufs);
        LpStop(pcie, LP_DMA_WRITER);
        LpStop(pcie, LP_DMA_READER);
        stim[S_MRRS]++;
    }
    if (pc >= 0x40)
    {
        CfgSweepWr(pcie, pc + 8, dc & 0xffffu);    // Max_Read_Request_Size back to 512 bytes
    }

    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);    // MSI Enable off
    CfgSweepWr(pcie, CFG_COMMAND, cmd & 0xffff);
}

// Loop mode, both engines, as dma_test. Each buffer back is checked at its
// Writer IRQ (the MSI after its data). A TX slot gets the buffer lp_bufs on,
// what the Reader reads next pass, once a Reader IRQ's loop status counts it
// read, as the driver refills it (LitePCIe's Reader retires a descriptor when
// its last Completion is in); a slot the Reader read again before that is an
// error of the host (the driver's "Writing too late"). With 'retrains', as many Recoveries
// (4.2.6.5), to a random rate or none, at random moments spread over the
// pass, while the Writer sends MemWr, the Reader MRd and the RC its CplDs: the
// data (LpCheck()) and the counts must come through, the checker judges the
// link (DL.SEQ, DL.NAK, DL.REPLAY, TL.CPL-ALL). Returns the buffers written
static unsigned LpLoop(pcieModelClass *pcie, const uint64_t lp_wait, const int retrains)
{
    LpFill(pcie, lp_bufs);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, true);
    LpWr(pcie, LP_MSI_ENABLE, LpRd(pcie, LP_MSI_ENABLE) | (1u << LP_WRITER_IRQ));
    LpStart(pcie, LP_DMA_READER, lp_tx_base, true, true);
    LpWr(pcie, LP_MSI_ENABLE, LpRd(pcie, LP_MSI_ENABLE) | (1u << LP_READER_IRQ));
    unsigned r_hw = 0, w_hw = 0, r_msi = 0, w_msi = 0, w_chk = 0, w_bad = 0, r_put = 0;
    uint64_t r_end = 0, w_end = 0;
    unsigned msis = 0;
    unsigned seen = ChkMsiSeen();
    uint64_t t0   = GetLinkTimeNs(rc_node);
    // the Recoveries: the next one up to an even share of the pass on, at 100 MB/s
    const bool     g2   = retrains && BothGen2(pcie);
    const uint32_t gap  = (uint32_t)((uint64_t)LP_LOOPS * lp_bufs * lp_bytes * 10 / (retrains ? retrains : 1));
    int            done = 0;
    uint64_t       next = retrains ? t0 + 1000 + Rand(gap) : 0;
    while ((r_hw < LP_LOOPS * lp_bufs || w_hw < LP_LOOPS * lp_bufs) && GetLinkTimeNs(rc_node) < t0 + lp_wait)
    {
        LinkIdle(10, rc_node);
        if (done < retrains && GetLinkTimeNs(rc_node) >= next)
        {
            int  gen = (g2 && Rand(3)) ? 1 + Rand(2) : 0;
            char what[96];
            snprintf(what, sizeof what, "Recovery%s, the LitePCIe DMA running (Reader %u, Writer %u buffers)",
                     gen == 1 ? " to Gen1" : gen == 2 ? " to Gen2" : "", r_hw, w_hw);
            FaultMark(what);
            RetrainNow(gen, S_RETRAIN_DMA);
            done++;
            next = GetLinkTimeNs(rc_node) + 1000 + Rand(gap);
        }
        if (ChkMsiSeen() == seen + msis)
        {
            continue;
        }
        msis = ChkMsiSeen() - seen;
        uint32_t v = LpRd(pcie, LP_MSI_VECTOR) & LpRd(pcie, LP_MSI_ENABLE);    // the interrupt handler
        if (v & (1u << LP_READER_IRQ))
        {
            unsigned c = LpCount(LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LOOP_STATUS));
            if (c < r_hw)
            {
                VPrint("**** ERROR: RC model: LitePCIe Reader count back from %u to %u\n", r_hw, c);
                errors++;
            }
            r_hw = c;
            r_msi++;
            for (; r_put < r_hw && r_put + lp_bufs < LP_LOOPS * lp_bufs; r_put++)
            {
                if (r_hw > r_put + lp_bufs)
                {
                    VPrint("**** ERROR: RC model: LitePCIe: TX slot %u refilled after the Reader read it again (%u buffers)\n",
                           r_put % lp_bufs, r_hw);
                    errors++;
                }
                LpPut(pcie, 2 * lp_bufs + r_put);
            }
            if (r_hw >= LP_LOOPS * lp_bufs && !r_end)
            {
                r_end = GetLinkTimeNs(rc_node);
            }
        }
        if (v & (1u << LP_WRITER_IRQ))
        {
            unsigned c = LpCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
            if (c < w_hw)
            {
                VPrint("**** ERROR: RC model: LitePCIe Writer count back from %u to %u\n", w_hw, c);
                errors++;
            }
            w_hw = c;
            w_msi++;
            for (; w_chk < w_hw && w_chk < LP_LOOPS * lp_bufs; w_chk++)
            {
                w_bad += !LpCheck(pcie, lp_bufs + w_chk);
            }
            if (w_hw >= LP_LOOPS * lp_bufs && !w_end)
            {
                w_end = GetLinkTimeNs(rc_node);
            }
        }
        LpWr(pcie, LP_MSI_CLEAR, v);
    }
    if (r_hw < LP_LOOPS * lp_bufs || w_hw < LP_LOOPS * lp_bufs || r_msi == 0 || w_msi == 0)
    {
        VPrint("===> LitePCIe: Reader enable 0x%x status 0x%08x level %u, Writer enable 0x%x status 0x%08x level %u, "
               "MSI enable 0x%x vector 0x%x, %u RX buffers checked\n",
               LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_ENABLE), LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LOOP_STATUS),
               LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LEVEL), LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_ENABLE),
               LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS), LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LEVEL),
               LpRd(pcie, LP_MSI_ENABLE), LpRd(pcie, LP_MSI_VECTOR), w_chk);
        VPrint("**** ERROR: RC model: LitePCIe Loop mode: Reader %u, Writer %u buffers (%u expected), %u/%u IRQs\n",
               r_hw, w_hw, LP_LOOPS * lp_bufs, r_msi, w_msi);
        errors++;
    }
    LpWr(pcie, LP_MSI_ENABLE, 0);
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
    LinkIdle(5000, rc_node);
    if (retrains)
    {
        RetrainGen2(g2);
        Check("LitePCIe Loop mode, Recoveries: RX buffers checked", w_chk, LP_LOOPS * lp_bufs);
        Check("LitePCIe Loop mode, Recoveries: RX buffers wrong", w_bad, 0);
        VPrint("===> LitePCIe: Loop mode with %d Recoveries, Reader %u, Writer %u buffers, %u MSI(s) (Reader %u, Writer %u)\n",
               done, r_hw, w_hw, msis, r_msi, w_msi);
        if (done == 0)
        {
            VPrint("**** ERROR: RC model: LitePCIe Loop mode over before its first Recovery\n");
            errors++;
        }
        return w_hw;
    }
    Check("LitePCIe Loop mode: RX buffers checked", w_chk, LP_LOOPS * lp_bufs);
    Check("LitePCIe Loop mode: RX buffers wrong", w_bad, 0);
    VPrint("===> LitePCIe: Loop mode, Reader %u, Writer %u buffers, %u MSI(s) (Reader %u, Writer %u)\n", r_hw, w_hw,
           msis, r_msi, w_msi);
    // Both engines at once, as dma_test: from their start to the MSI of the
    // last buffer, data only. The Writer gets what the Reader read
    if (r_end > t0 && w_end > t0)
    {
        const double lp_data = (double)LP_LOOPS * lp_bufs * lp_bytes * 1000.0;
        VPrint("===> LitePCIe: Loop mode, %u buffers of %u bytes: Reader %.1f MB/s, Writer %.1f MB/s\n", LP_LOOPS * lp_bufs,
               lp_bytes, lp_data / (double)(r_end - t0), lp_data / (double)(w_end - t0));
    }
    return w_hw;
}
#endif

// A tag no request has outstanding; with all 32 in use, the link runs on
// until a Completion frees one
static int FreeTag(void)
{
    int tag = tx_tag++ & 0x1f;
    for (int n = 1; ChkTagLive(tag); n++)
    {
        if (n % 32 == 0)
        {
            LinkIdle(1, rc_node);
        }
        tag = tx_tag++ & 0x1f;
    }
    return tag;
}

// Wait for the reads on 'tags' (100 us at most): their Completions may come
// before, in or after a Recovery
static void WaitTags(const int *tags, const int n, const char *what)
{
    auto     live = [&]() { int k = 0; for (int i = 0; i < n; i++) { k += ChkTagLive(tags[i]); } return k; };
    uint64_t t0   = GetLinkTimeNs(rc_node);
    while (live() && GetLinkTimeNs(rc_node) < t0 + 100000)
    {
        LinkIdle(1, rc_node);
    }
    if (live())
    {
        VPrint("**** ERROR: RC model: %d read(s) across %s not completed\n", live(), what);
        errors++;
    }
}

//-------------------------------------------------------------
// Speed()
//
// Link speed changes the RC directs with 4 reads outstanding: to Gen1 and back
// (4.2.6.4: Recovery, speed_change). The endpoint stops its TLPs and DLLPs at
// its first TS1 and sends the Completions after (PL.L0-ONLY), echoes
// speed_change (PL.SPEED) and keeps its Link and Lane Numbers (PL.TS-FIELDS);
// the reads complete (TL.CPL-ALL). Only on a Gen2 link.
//-------------------------------------------------------------

static void Speed(pcieModelClass *pcie)
{
    int top = GetLinkSpeed(rc_node);
    for (int gen : {1, 2})
    {
        if (top != 2)
        {
            break;
        }
        int tags[4];
        FaultMark(gen == 1 ? "the RC changes the link to Gen1, reads outstanding" : "the RC changes the link back to Gen2, reads outstanding");
        for (int i = 0; i < 4; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
        }
        ChangeLinkSpeed(gen, rc_node);
        LinkIdle(1, rc_node);                   // the Recovery
        stim[S_SPEED]++;
        WaitTags(tags, 4, "the speed change");
        if (GetLinkSpeed(rc_node) != gen)
        {
            VPrint("**** ERROR: RC model: the link at Gen%d after the change to Gen%d\n", GetLinkSpeed(rc_node), gen);
            errors++;
        }
    }
}

//-------------------------------------------------------------
// Retrain()
//
// Recovery at random points, RETRAIN_COUNT times (4.2.6.5: directed): a few
// reads and writes, a random gap, then a Recovery without a speed change or,
// when both sides advertise Gen2, mostly with one, to a random rate. The
// endpoint's Completions and Acks may be on the wire, queued or not yet due;
// the reads complete (TL.CPL-ALL), and the PL. rules judge the Recovery.
// 4-byte requests to BAR0 only: RetrainBurst() and LitePcie() retrain with
// large TLPs in flight.
//-------------------------------------------------------------

#define RETRAIN_COUNT          8
#define RETRAIN_GAP_MAX_TICKS  400     // up to 0.8 us at Gen2: past the Completions

static void Retrain(pcieModelClass *pcie)
{
    bool g2 = BothGen2(pcie);
    for (int r = 0; r < RETRAIN_COUNT; r++)
    {
        int  gen = (g2 && Rand(3)) ? 1 + Rand(2) : 0;   // 0: no speed change
        int  n   = 1 + Rand(4), tags[4];
        char what[96];
        snprintf(what, sizeof what, "Recovery%s, %d read(s) outstanding",
                 gen == 1 ? " to Gen1" : gen == 2 ? " to Gen2" : "", n);
        FaultMark(what);
        for (int i = 0; i < n; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
            if (Rand(2))
            {
                PktData_t buf[4] = {(PktData_t)Rand(256), (PktData_t)Rand(256), (PktData_t)Rand(256), (PktData_t)Rand(256)};
                pcie->memWrite(bar_base[0] + 0x10, buf, 4, 0, FW_REQUESTER_ID, SEND);
            }
        }
        LinkIdle(Rand(RETRAIN_GAP_MAX_TICKS), rc_node);
        RetrainNow(gen, gen ? S_RETRAIN_SPEED : S_RETRAIN);
        WaitTags(tags, n, what);
    }
    RetrainGen2(g2);
}

//-------------------------------------------------------------
// IdleTimeout()
//
// make IDLE_TO=1 (A7RC_IDLE_TO, read at run time; off by default: 2-4 ms of
// link time): a Recovery in which the RC sends TS2s in Recovery.Idle, no Idle
// data. The endpoint's Recovery.Idle times out after 2 ms, the first time
// to Recovery.RcvrLock, not Detect (4.2.6.4.4, PL.IDLE-TO); the link
// retrains from there and the reads complete (TL.CPL-ALL).
//-------------------------------------------------------------

static void IdleTimeout(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_IDLE_TO");
    if (!env || strtol(env, NULL, 10) == 0)
    {
        return;
    }
    // First the error Messages owed (TL.ERR-MSG): 2 ms of Recovery would hold them past their limit
    uint64_t from_ns = GetLinkTimeNs(rc_node);
    while (ChkErrMsgPending() && GetLinkTimeNs(rc_node) < from_ns + 145000)
    {
        LinkIdle(1, rc_node);
    }
    int tags[2];
    FaultMark("the RC withholds Idle data in Recovery.Idle, 2 read(s) outstanding");
    for (int i = 0; i < 2; i++)
    {
        tags[i] = FreeTag();
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    SetLtssmIdleWithhold(rc_node);
    RetrainLink(rc_node);
    LinkIdle(1, rc_node);                       // the Recovery, to its Idle timeout and back
    ChkIdleTimeout(GetLtssmIdleToNs(rc_node));
    stim[S_IDLE_TO]++;
    WaitTags(tags, 2, "the Recovery.Idle timeout");
}

//-------------------------------------------------------------
// LockTimeout()
//
// make LOCK_TO=1 (A7RC_LOCK_TO, read at run time; off by default: 24 ms of
// link time): a disturbed link, a Recovery in which the RC's TS1s reach the
// endpoint, but never eight in a row. Its Recovery.RcvrLock times out after
// 24 ms, to Configuration, as it got good ones, not to Detect (4.2.6.4.1).
// LinkUp holds (Table 4-7): the reads outstanding complete, the BARs are still
// placed, and nothing is initialised again
//-------------------------------------------------------------

#define LOCK_TO_MIN_NS  23900000        // 24 ms, the endpoint's RcvrLock maybe a little before ours
#define LOCK_TO_MAX_NS  25300000        // ... plus 5%

static void LockTimeout(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_LOCK_TO");
    if (!env || strtol(env, NULL, 10) == 0)
    {
        return;
    }
    // First the error Messages owed (TL.ERR-MSG): a long Recovery would hold them past their limit
    uint64_t from_ns = GetLinkTimeNs(rc_node);
    while (ChkErrMsgPending() && GetLinkTimeNs(rc_node) < from_ns + 145000)
    {
        LinkIdle(1, rc_node);
    }
    int tags[2];
    FaultMark("the RC's TS1s broken in Recovery.RcvrLock, 2 read(s) outstanding");
    for (int i = 0; i < 2; i++)
    {
        tags[i] = FreeTag();
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    SetLtssmLockBreak(rc_node);
    RetrainLink(rc_node);
    LinkIdle(1, rc_node);                       // the Recovery, Configuration and back
    uint64_t ns = GetLtssmLockToNs(rc_node);
    VPrint("===> RC model: the endpoint's Recovery.RcvrLock timed out to Configuration after %.3f ms\n", ns / 1e6);
    if (ns < LOCK_TO_MIN_NS || ns > LOCK_TO_MAX_NS)
    {
        VPrint("**** ERROR: RC model: the endpoint's TS1s with PAD after %.3f ms, 24 expected (4.2.6.4.1)\n", ns / 1e6);
        errors++;
    }
    stim[S_LOCK_TO]++;
    WaitTags(tags, 2, "the Recovery.RcvrLock timeout");
}

//-------------------------------------------------------------
// NoSkp()
//
// make NO_SKP=1 (A7RC_NO_SKP, read at run time; off by default: an endpoint
// need not do it): the RC sends no SKP Ordered Set in L0, as if its signal had
// gone bad. After 128 us the endpoint may infer Electrical Idle (Table 4-6) and
// go to Recovery by itself (4.2.6.5); here it must. The link then works again
//-------------------------------------------------------------

#define NO_SKP_MIN_NS   121000          // 128 us, less the time since the last one
#define NO_SKP_MAX_NS   145000
#define NO_SKP_GIVE_UP  300000

static void NoSkp(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_NO_SKP");
    if (!env || strtol(env, NULL, 10) == 0 || FullOnly("no SKP from the RC"))   // full: optional (4.2.6.5); a Root Port sends SKP
    {
        return;
    }
    FaultMark("the RC sends no SKP Ordered Set");
    pcie->configurePcie(CONFIG_DISABLE_SKIPS, 0);
    uint64_t from_ns = GetLinkTimeNs(rc_node);
    uint64_t rec_ns  = GetLinkRecoveryNs(rc_node);
    while (GetLinkRecoveryNs(rc_node) == rec_ns && GetLinkTimeNs(rc_node) < from_ns + NO_SKP_GIVE_UP)
    {
        LinkIdle(1, rc_node);
    }
    uint64_t took = GetLinkTimeNs(rc_node) - from_ns - (GetLinkRecoveryNs(rc_node) - rec_ns);
    pcie->configurePcie(CONFIG_ENABLE_SKIPS, A7RC_SKP_INTERVAL);
    if (GetLinkRecoveryNs(rc_node) == rec_ns)
    {
        VPrint("**** ERROR: RC model: no SKP Ordered Set for %.0f us, and the endpoint stays in L0\n", took / 1e3);
        errors++;
    }
    else
    {
        VPrint("===> RC model: the endpoint went to Recovery %.1f us after the RC's last SKP Ordered Sets\n", took / 1e3);
        if (took < NO_SKP_MIN_NS || took > NO_SKP_MAX_NS)
        {
            VPrint("**** ERROR: RC model: 128 us expected (4.2.6.5, Table 4-6)\n");
            errors++;
        }
    }
    stim[S_NO_SKP]++;
    int tags[2];
    for (int i = 0; i < 2; i++)
    {
        tags[i] = FreeTag();
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    WaitTags(tags, 2, "the Recovery without SKP Ordered Sets");
}

//-------------------------------------------------------------
// Noise()
//
// make NOISE=US (A7RC_NOISE, read at run time; off by default): noise on the
// line, random symbols in place of the line's for US microseconds (SetLineNoise(),
// pcie.c: on the serial line any 10-bit code), at a random moment with reads
// outstanding. Towards the endpoint, the RC's reads sent in it: it loses
// symbol lock and must recover (4.2.4.6); the reads it never got the RC
// replays until REPLAY_NUM rolls over and the RC retrains, which the
// endpoint must follow into Recovery (3.5.2.1, 4.2.6.5). Towards the RC,
// reads outstanding and more sent in it: the endpoint's Completions are lost,
// it replays them, and retrains on its own rollover. The link back
// in L0 within 1 ms of the noise's end, LinkUp held, every read completed
// with its data (PL.NOISE; TL.ORDER the data); the link rules (PL., DL., FC.)
// not judged from the noise on until the link is quiet again (ChkNoise()).
// 20 us is past four replay timers at Gen1: make NOISE=20
//-------------------------------------------------------------

#define NOISE_READS           4             // 2 before the noise, 2 in it
#define NOISE_WAIT_NS         2000000

static void Noise(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_NOISE");
    const int   us  = (env && *env) ? (int)strtol(env, NULL, 10) : 0;
    if (us <= 0 || !bar_size[0])
    {
        return;
    }
    for (int dir = 0; dir < 2; dir++)
    {
        // First the error Messages owed (TL.ERR-MSG): a long Recovery would hold them past their limit
        uint64_t from_ns = GetLinkTimeNs(rc_node);
        while (ChkErrMsgPending() && GetLinkTimeNs(rc_node) < from_ns + 145000)
        {
            LinkIdle(1, rc_node);
        }
        char what[128];
        snprintf(what, sizeof what, "line noise towards the %s for %d us, %d reads outstanding or sent in it", dir ? "RC" : "endpoint", us,
                 NOISE_READS);
        int      tags[NOISE_READS];
        uint32_t d = 0x4e510000u | (dir << 8);
        for (int i = 0; i < NOISE_READS; i++)
        {
            PktData_t w[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff), (PktData_t)((d >> 8) & 0xff), (PktData_t)i};
            pcie->memWrite(bar_base[0] + 0x10 + 4 * (i & 3), w, 4, 0, FW_REQUESTER_ID, SEND);
        }
        // towards the RC: reads outstanding as it starts, at a random moment
        // (their Completions on the wire, queued or not yet due); towards the
        // endpoint: all in it, so that the RC replays them, not the endpoint
        const int before = dir ? NOISE_READS / 2 : 0;
        LinkIdle(dir ? 0 : 4 * RplSym() + a7rc_ack_ticks, rc_node);
        for (int i = 0; i < before; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10 + 4 * (i & 3), 4, tags[i], FW_REQUESTER_ID, SEND);
        }
        LinkIdle(Rand(400) + 1, rc_node);
        FaultMark(what);
        uint32_t downs = GetLinkDowns(rc_node);
        int      sym   = us * ((GetLinkSpeed(rc_node) == 2) ? 500 : 250);
        uint64_t end   = GetLinkTimeNs(rc_node) + (uint64_t)us * 1000;
        ChkNoise(true, end);
        SetLineNoise(dir ? 0 : sym, dir ? sym : 0, (uint32_t)Rand(0x7fffffff) + 1, rc_node);
        LinkIdle(Rand(sym / 4) + 1, rc_node);
        for (int i = before; i < NOISE_READS; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10 + 4 * (i & 3), 4, tags[i], FW_REQUESTER_ID, SEND);
            LinkIdle(Rand(100) + 1, rc_node);
        }
        while (GetLineNoise(rc_node) > 0 && GetLinkTimeNs(rc_node) < end + NOISE_WAIT_NS)
        {
            LinkIdle(1, rc_node);
        }
        // every read completed, the link back in L0
        auto     live = [&]() { int k = 0; for (int i = 0; i < NOISE_READS; i++) { k += ChkTagLive(tags[i]); } return k; };
        uint64_t t1   = GetLinkTimeNs(rc_node);
        while (live() && GetLinkTimeNs(rc_node) < t1 + NOISE_WAIT_NS)
        {
            LinkIdle(1, rc_node);
        }
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // replays and Acks done: the link quiet
        int  left = live();
        bool up   = GetLinkDowns(rc_node) == downs;
        ChkNoise(false, 0);
        char res[160];
        snprintf(res, sizeof res, "after %s: %d read(s) not completed in %.1f ms, LinkUp %s", what, left,
                 NOISE_WAIT_NS / 1e6, up ? "held" : "lost");
        ChkNoiseResult(!left && up, res);
#ifdef EP_LINK_COUNTERS
        // what the noise made in the endpoint's link counters is not the RC's
        // faults: cleared, and LinkCounters() counts from here
        LinkCountersClear(pcie);
#endif
        VPrint("===> RC model: %s: the link back in L0 %.1f us after it, LinkUp %s, %d read(s) not completed\n", what,
               (GetLtssmL0Ns(rc_node) > end) ? (GetLtssmL0Ns(rc_node) - end) / 1000.0 : 0.0, up ? "held" : "lost", left);
        if (left)
        {
            CplLost(what, true);
        }
        stim[S_NOISE]++;
    }
    uint32_t v;
    Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read after the line noise");
}

//-------------------------------------------------------------
// Mix()
//
// The tester (not A7RC=1): the BARs filled, then mix_count memory writes and reads at random to the
// placed BARs (their first EP_SCRATCH_BYTES): 1 byte to Max_Payload_Size
// (writes) or Max_Read_Request_Size (reads), any byte address, so partial
// Byte Enables, some ending at a 4 KB boundary, none crossing it (2.2.7).
// Paced at random: back to back, after a gap, or in bursts; random free tags, up to
// MIX_MAX_OUT reads outstanding (2.2.6.3). The checker judges the answers:
// TL.ORDER the data, TL.CPL-FIELDS the splits.
//-------------------------------------------------------------

#define MIX_COUNT             64              // the default; make MIX=N (A7RC_MIX), read at run time
#define MIX_MAX_OUT          32              // tags 0-31: Extended Tag Field off
#define MIX_GAP_MAX_TICKS     500             // up to 2 us at Gen1
#define MIX_MRRS_BYTES        512

static int mix_count = MIX_COUNT;

static void Mix(pcieModelClass *pcie)
{
    int bars[FW_NUM_BARS], nbars = 0;
    for (int i = 0; i < FW_NUM_BARS; i++)
    {
        if (bar_size[i])
        {
            bars[nbars++] = i;
        }
    }
    if (!nbars)
    {
        return;
    }

    // First fill each span with random data, Max_Payload_Size at a time: every
    // read then has data to check, and our endpoint model reads no memory it
    // never wrote (its sparse memory stops the run on that)
    for (int k = 0; k < nbars; k++)
    {
        int      b    = bars[k];
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;
        for (uint32_t off = 0; off < span; off += ReqMax(a7rc_mps))
        {
            PktData_t buf[MPS_MAX];
            uint32_t  len = (span - off < ReqMax(a7rc_mps)) ? span - off : ReqMax(a7rc_mps);
            for (uint32_t i = 0; i < len; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(bar_base[b] + off, buf, len, 0, FW_REQUESTER_ID, SEND);
            stim[S_FILL]++;
        }
    }

    // A read's tag is busy from the call until its last Completion: also while
    // the request waits in the queue (Recovery), before the checker sees it
    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };

    int burst = 0;                            // requests left in a burst: mostly reads, no gaps
    for (int n = 0; n < mix_count; n++)
    {
        if (!burst && !Rand(8))
        {
            burst = 4 + Rand(9);
            stim[S_BURST]++;
        }
        int      b    = bars[Rand(nbars)];
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;
        bool     wr   = burst ? !Rand(4) : Rand(2);
        uint32_t max  = ReqMax(wr ? a7rc_mps : MIX_MRRS_BYTES);
        max           = (max < span) ? max : span;
        uint32_t len  = 1 + Rand(max);
        uint32_t off  = (!(span & 0xfff) && !Rand(4)) ? span - len : Rand(span - len + 1);
        uint64_t addr = bar_base[b] + off;
        if ((addr & 3) + len > max)
        {
            len = max - (addr & 3);             // the Length counts DWs from addr's DW: within MPS/MRRS (2.2.2, 7.8.4)
        }
        if ((addr & 0xfff) + len > 0x1000)
        {
            len = 0x1000 - (addr & 0xfff);      // never across 4 KB (2.2.7); spans inside size-aligned BARs: a guard
        }

        stim[wr ? S_MIX_WR : S_MIX_RD]++;
        stim[S_MULTI_DW]   += ((addr & 3) + len + 3) / 4 > 1;
        stim[S_PARTIAL_BE] += (addr & 3) || ((addr + len) & 3);
        stim[S_AT_4KB]     += !((addr + len) & 0xfff);

        if (burst)
        {
            burst--;
            stim[S_GAP_NONE]++;
        }
        else if (Rand(2))
        {
            stim[S_GAP_NONE]++;
        }
        else
        {
            LinkIdle(1 + Rand(MIX_GAP_MAX_TICKS), rc_node);
            stim[S_GAP_RANDOM]++;
        }

        // A free tag; wait for one while MIX_MAX_OUT are outstanding
        uint64_t wait_ns = GetLinkTimeNs(rc_node);
        while (nbusy() >= MIX_MAX_OUT && GetLinkTimeNs(rc_node) < wait_ns + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        if (nbusy() >= MIX_MAX_OUT)
        {
            VPrint("**** ERROR: RC model: %d requests still outstanding, no tag free; the mix stops\n", nbusy());
            errors++;
            CplLost("the mix", true);
        }
        int tag = Rand(MIX_MAX_OUT);
        for (int k = 0; k < MIX_MAX_OUT && busy(tag); k++)
        {
            tag = (tag + 1) % MIX_MAX_OUT;      // the next free one
        }

        if (wr)
        {
            PktData_t buf[MPS_MAX];
            for (uint32_t i = 0; i < len; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(addr, buf, len, tag, FW_REQUESTER_ID, SEND);
        }
        else
        {
            issued[tag]++;
            pcie->memRead(addr, len, tag, FW_REQUESTER_ID, SEND);
        }
        stim[S_OUT_MAX] = (ChkOutstanding() > (int)stim[S_OUT_MAX]) ? ChkOutstanding() : stim[S_OUT_MAX];
    }

    // every read completed, also those still queued for credits at the loop's end
    // (the wait starts again with each Completion: an endpoint that serves them
    // in firmware needs milliseconds for all 32)
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    int      left    = nbusy();
    while (nbusy() && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
        if (nbusy() != left)
        {
            left    = nbusy();
            sent_ns = GetLinkTimeNs(rc_node);
        }
    }
    if (nbusy())
    {
        VPrint("**** ERROR: RC model: the mix ends with %d read(s) never completed\n", nbusy());
        errors++;
        CplLost("the mix", true);       // their tags stay busy: every stage after would wait for them
    }
}

//-------------------------------------------------------------
// Soak()
//
// The tester, make SOAK=N (A7RC_SOAK, read at run time; default 0, off):
// N 1-DW reads of BAR0's scratch span (Mix() filled it) at the highest rate,
// as a hardware read stress: back to back, all MIX_MAX_OUT tags busy, and a
// 1-DW posted write after every SOAK_WR_EVERY reads, so the data changes
// (TL.ORDER checks every read). A read not completed within
// FW_CPL_TIMEOUT_NS stops it: the endpoint went silent. Prints its progress
// and the rate it reached.
//-------------------------------------------------------------

#define SOAK_WR_EVERY 16
#define SOAK_REPORT   10000                   // a progress line every SOAK_REPORT reads

static int soak_count = 0;

static void Soak(pcieModelClass *pcie)
{
    uint32_t span = (bar_size[0] < EP_SCRATCH_BYTES) ? bar_size[0] : EP_SCRATCH_BYTES;
    if (!soak_count || span < 4)
    {
        return;
    }

    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy  = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };

    uint64_t t0_ns = GetLinkTimeNs(rc_node);
    int      tag   = 0;
    for (int n = 0; n < soak_count; n++)
    {
        uint32_t addr = bar_base[0] + 4 * Rand(span / 4);
        if (n && !(n % SOAK_WR_EVERY))
        {
            PktData_t buf[4];
            for (int i = 0; i < 4; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(addr, buf, 4, 0, FW_REQUESTER_ID, SEND);
            stim[S_SOAK_WR]++;
        }

        // the next free tag; wait for one while all are outstanding
        uint64_t wait_ns = GetLinkTimeNs(rc_node);
        while (nbusy() >= MIX_MAX_OUT && GetLinkTimeNs(rc_node) < wait_ns + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        if (nbusy() >= MIX_MAX_OUT)
        {
            VPrint("**** ERROR: RC model: soak: the endpoint went silent after %d reads, %d outstanding\n", n, nbusy());
            errors++;
            return;
        }
        for (int k = 0; k < MIX_MAX_OUT && busy(tag); k++)
        {
            tag = (tag + 1) % MIX_MAX_OUT;
        }
        issued[tag]++;
        pcie->memRead(addr, 4, tag, FW_REQUESTER_ID, SEND);
        stim[S_SOAK_RD]++;
        tag = (tag + 1) % MIX_MAX_OUT;

        if (!((n + 1) % SOAK_REPORT))
        {
            double us = (GetLinkTimeNs(rc_node) - t0_ns) / 1000.0;
            VPrint("---> RC model: soak: %d of %d reads, %.3f reads/us\n", n + 1, soak_count, (n + 1) / us);
        }
    }

    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while (nbusy() && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }
    if (nbusy())
    {
        VPrint("**** ERROR: RC model: soak: %d read(s) never completed\n", nbusy());
        errors++;
        return;
    }
    double us = (GetLinkTimeNs(rc_node) - t0_ns) / 1000.0;
    VPrint("===> RC model: soak: %d reads in %.1f us, %.3f reads/us (%.0f MRd/ms)\n",
           soak_count, us, soak_count / us, 1000.0 * soak_count / us);
}

//-------------------------------------------------------------
// Stream()
//
// The tester: a long transfer each way on every BAR that answers fast enough,
// as a DMA or a hardware burst would: writes of Max_Payload_Size back to back
// for stream_us of link time (make STREAM=US, A7RC_STREAM; default STREAM_US, 0
// skips it), then reads of STREAM_RD_BYTES, STREAM_RD_OUT outstanding, for as
// long. The reads get the written data (TL.ORDER), and the endpoint's Acks,
// UpdateFCs and replay buffer work at the line's rate.
//
// An endpoint may also ask, with EP_STREAM_HOLD, for so many reads (32 at most)
// with the RC's Acks held past its replay timer: it replays all it has sent, from
// its buffer, with no gap between the TLPs, for longer than the SKP interval. One
// that fits its SKP Ordered Sets only into gaps starves them (PL.SKP). Not for
// every endpoint: one that keeps more TLPs than it can send within its replay
// timer replays again before it is through
//
// First, on every BAR, what a CPU does: STREAM_CPU_N writes of 4 bytes, then of
// 8 and of 64 (write-combined), back to back, timed until a read behind them is back (less one read's own
// time), and as many reads, one at a time (the ===> CPU line). Then
// one read: a BAR served by firmware, slower than STREAM_SLOW_NS, is left out of
// the stream. An endpoint may state the MB/s it must reach on its fastest BAR, in its
// A7RC_EP_EXPECT file: EP_STREAM_MIN_WR, EP_STREAM_MIN_RD (Gen1 x1)
//-------------------------------------------------------------

#define STREAM_US             60
#define STREAM_RD_BYTES       512
#define STREAM_RD_OUT         8
#define STREAM_SLOW_NS        20000
#define STREAM_MAX_BYTES      65536           // each way, at most
#define STREAM_CPU_N          32             // CPU accesses timed, each size and way

static int stream_us = STREAM_US;

// The host behind the RC, for Stream()'s CPU lines (make RC_HOST=name, A7RC_HOST;
// each setting on its own: A7RC_HOST_RD_NS, A7RC_HOST_RD_INFLIGHT,
// A7RC_HOST_WR_NS; README.md, Host profiles). rd_ns: what the host adds to a
// CPU read's round trip, spent before the read leaves the RC (the CPU, its
// interconnect and the root port); the Completion reaches the CPU at once.
// rd_inflight: the CPU's reads in flight when it reads an array of 4- or
// 8-byte words (a further ===> CPU line when above 1); 64-byte reads stay
// one at a time. wr_ns: the least time from one CPU posted write to the next.
// The first entry, an ideal host, is the default: every line as before
struct HostProfile
{
    const char *name;
    int         rd_ns;
    int         rd_inflight;
    int         wr_ns;
};
static const HostProfile host_profiles[] = {
    {"none",    0,   1, 0},      // an ideal host
    {"rpi_cm5", 950, 5, 204},    // a Cortex-A76 host (Raspberry Pi CM5), Gen1 x1: fitted to its board
};
static HostProfile host = host_profiles[0];

// Waits until link time 'ns'
static void WaitUntilNs(const uint64_t ns)
{
    while (GetLinkTimeNs(rc_node) < ns)
    {
        LinkIdle(1, rc_node);
    }
}

static void Stream(pcieModelClass *pcie)
{
    if (stream_us <= 0)
    {
        return;
    }
    FaultMark("the RC streams writes, then reads, back to back");

    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy  = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };
    // waits until fewer than 'out' reads are outstanding; false: the endpoint went silent
    auto room  = [&](const int out) {
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (nbusy() >= out && GetLinkTimeNs(rc_node) < t0 + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        return nbusy() < out;
    };
    auto read  = [&](const uint64_t addr, const int len) {
        int tag = 0;
        while (busy(tag))
        {
            tag++;
        }
        issued[tag]++;
        pcie->memRead(addr, len, tag, FW_REQUESTER_ID, SEND);
    };

    double best_wr = 0, best_rd = 0;
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;   // filled by Mix()
        if (span < STREAM_RD_BYTES || ReqMax(STREAM_RD_BYTES) < STREAM_RD_BYTES)
        {
            continue;
        }
        bool ok = room(1);

        // As a CPU: 4 and 8 bytes a TLP (loads and stores), 64 (stores
        // write-combined, a cache line); writes back to back until a read
        // behind them completes, reads one at a time. Every BAR, slow ones too
        static const int cpu_len[] = {4, 8, 64};
        uint64_t         rd4       = 0;           // a 4-byte read's own time
        for (int len : cpu_len)
        {
            if (!ok || ReqMax(len) < (uint32_t)len)
            {
                continue;
            }
            uint64_t c0 = GetLinkTimeNs(rc_node);
            uint64_t w0 = c0;                       // the last write's issue
            for (int i = 0; i < STREAM_CPU_N; i++)
            {
                PktData_t buf[64];
                for (int k = 0; k < len; k++)
                {
                    buf[k] = Rand(256);
                }
                if (i)
                {
                    WaitUntilNs(w0 + host.wr_ns);
                }
                w0 = GetLinkTimeNs(rc_node);
                pcie->memWrite(bar_base[b] + i * len % span, buf, len, 0, FW_REQUESTER_ID, SEND);
            }
            read(bar_base[b], 4);                   // completes behind the writes (a probe: no host time)
            ok = room(1);
            uint64_t c1r = GetLinkTimeNs(rc_node);
            for (int i = 0; ok && i < STREAM_CPU_N; i++)
            {
                WaitUntilNs(GetLinkTimeNs(rc_node) + host.rd_ns);
                read(bar_base[b] + i * len % span, len);
                ok = room(1);
            }
            uint64_t c2 = GetLinkTimeNs(rc_node);
            if (!ok)
            {
                VPrint("**** ERROR: RC model: CPU reads on BAR%d: the endpoint went silent\n", b);
                errors++;
                CplLost("the CPU reads", true);
            }
            // the writes: until the 4-byte read behind them is back, less its own time
            uint64_t rd = (c2 - c1r) / STREAM_CPU_N;
            rd4         = (len == 4) ? ((rd > (uint64_t)host.rd_ns) ? rd - host.rd_ns : 0) : rd4;
            uint64_t wr = c1r - c0;
            wr          = (wr > 2 * rd4) ? wr - rd4 : wr;
            VPrint("===> CPU: BAR%d, %d-byte TLPs: writes %.2f MB/s, reads one at a time %.2f MB/s\n", b, len,
                   STREAM_CPU_N * len * 1000.0 / wr, STREAM_CPU_N * len * 1000.0 / (c2 - c1r));

            // An array read: host.rd_inflight reads in the CPU's hands, each
            // leaving the RC host.rd_ns after the CPU issued it
            if (ok && host.rd_inflight > 1 && len <= 8)
            {
                uint64_t due[STREAM_CPU_N];
                int      cpu  = 0;                  // reads the CPU issued
                int      sent = 0;                  // reads on the link
                uint64_t c3   = GetLinkTimeNs(rc_node);
                uint64_t last = c3;                 // the last progress
                while (ok && (sent < STREAM_CPU_N || nbusy()))
                {
                    uint64_t now = GetLinkTimeNs(rc_node);
                    if (cpu < STREAM_CPU_N && cpu - sent + nbusy() < host.rd_inflight)
                    {
                        due[cpu++] = now + host.rd_ns;
                    }
                    else if (sent < cpu && now >= due[sent])
                    {
                        read(bar_base[b] + sent * len % span, len);
                        sent++;
                        last = now;
                    }
                    else
                    {
                        LinkIdle(1, rc_node);
                        ok = GetLinkTimeNs(rc_node) < last + FW_CPL_TIMEOUT_NS;
                    }
                }
                uint64_t c4 = GetLinkTimeNs(rc_node);
                if (!ok)
                {
                    VPrint("**** ERROR: RC model: CPU reads in flight on BAR%d: the endpoint went silent\n", b);
                    errors++;
                    CplLost("the CPU reads in flight", true);
                }
                VPrint("===> CPU: BAR%d, %d-byte TLPs: reads, %d in flight %.2f MB/s\n", b, len, host.rd_inflight,
                       STREAM_CPU_N * len * 1000.0 / (c4 - c3));
            }
        }

        uint64_t t0 = GetLinkTimeNs(rc_node);
        read(bar_base[b], STREAM_RD_BYTES);
        ok = ok && room(1);
        uint64_t one = GetLinkTimeNs(rc_node) - t0;
        if (ok && one > STREAM_SLOW_NS)
        {
            VPrint("===> Stream: BAR%d takes %.1f us for a read of %d bytes: left out\n", b, one / 1000.0, STREAM_RD_BYTES);
            continue;
        }

        uint32_t wr = 0, rd = 0;
        t0 = GetLinkTimeNs(rc_node);
        while (ok && wr < STREAM_MAX_BYTES && GetLinkTimeNs(rc_node) < t0 + 1000 * stream_us)
        {
            PktData_t buf[MPS_MAX];
            for (uint32_t i = 0; i < a7rc_mps; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(bar_base[b] + wr % span, buf, a7rc_mps, 0, FW_REQUESTER_ID, SEND);
            wr += a7rc_mps;
            stim[S_STREAM_WR]++;
        }
        if (ok)
        {
            read(bar_base[b], 4);               // completes behind the writes
            ok = room(1);
        }
        double wr_mbs = wr * 1000.0 / (GetLinkTimeNs(rc_node) - t0);

        t0 = GetLinkTimeNs(rc_node);
        while (ok && rd < STREAM_MAX_BYTES && GetLinkTimeNs(rc_node) < t0 + 1000 * stream_us)
        {
            ok = room(STREAM_RD_OUT);
            if (ok)
            {
                read(bar_base[b] + rd % (span / STREAM_RD_BYTES * STREAM_RD_BYTES), STREAM_RD_BYTES);
                rd += STREAM_RD_BYTES;
                stim[S_STREAM_RD]++;
            }
        }
        ok = ok && room(1);
        double rd_mbs = rd * 1000.0 / (GetLinkTimeNs(rc_node) - t0);
        if (!ok)
        {
            VPrint("**** ERROR: RC model: stream on BAR%d: the endpoint went silent, %d read(s) outstanding\n", b, nbusy());
            errors++;
            CplLost("the stream", true);
        }
        VPrint("===> Stream: BAR%d, %u bytes written at %.1f MB/s, %u read at %.1f MB/s, Max_Payload_Size %u\n", b, wr, wr_mbs, rd,
               rd_mbs, a7rc_mps);
        best_wr = (wr_mbs > best_wr) ? wr_mbs : best_wr;
        best_rd = (rd_mbs > best_rd) ? rd_mbs : best_rd;

#ifdef EP_STREAM_HOLD
        FaultMark("the RC holds its Acks, with a stream of Completions outstanding");
        // long enough for a replay, too short for the 4th: by the width's own timer
        uint32_t hold = 3 * (!a7rc_x4 ? RplSym() : (a7rc_mps > 128) ? REPLAY_TIMER_256_GEN2_X4 : REPLAY_TIMER_GEN2_X4);
        pcie->configurePcie(CONFIG_ENABLE_ACK, hold);
        for (int i = 0; i < EP_STREAM_HOLD; i++)
        {
            read(bar_base[b] + i * STREAM_RD_BYTES % (span / STREAM_RD_BYTES * STREAM_RD_BYTES), STREAM_RD_BYTES);
            stim[S_STREAM_HOLD]++;
        }
        ok = room(1);
        LinkIdle(hold, rc_node);                // the Completions are in: hold their Acks on
        pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        if (!ok)
        {
            VPrint("**** ERROR: RC model: stream on BAR%d, the Acks held: %d read(s) never completed\n", b, nbusy());
            errors++;
            return;
        }
#endif
    }
#if defined(EP_STREAM_MIN_WR) && defined(EP_STREAM_MIN_RD)
    if (stream_us >= STREAM_US && (best_wr < EP_STREAM_MIN_WR || best_rd < EP_STREAM_MIN_RD))
    {
        VPrint("**** ERROR: RC model: stream: %.1f MB/s written, %.1f read on the fastest BAR; the endpoint's own minimum is %d and %d\n",
               best_wr, best_rd, EP_STREAM_MIN_WR, EP_STREAM_MIN_RD);
        errors++;
    }
#endif
}

//-------------------------------------------------------------
// RetrainBurst()
//
// Recovery with large TLPs in flight, RETRAIN_BURST_COUNT times (4.2.6.5:
// directed), on the highest BAR that answers a STREAM_RD_BYTES read within
// STREAM_SLOW_NS (openCologne-PCIE: BAR2, Burst PIO). Each round, the RC
// sends RETRAIN_BURST_TLPS requests in random order, reads of
// STREAM_RD_BYTES (the endpoint's CplDs of Max_Payload_Size) and writes of
// Max_Payload_Size, and retrains the link after a random one of them and a
// random gap, to a random rate or none: CplDs and writes on the wire or
// queued. Then the span is read back. The checker judges: TL.ORDER the
// data, TL.CPL-ALL and TL.CPL-MATCH each read completed once, DL.SEQ, DL.NAK
// and DL.REPLAY the link. Without such a BAR: skipped.
//-------------------------------------------------------------

#define RETRAIN_BURST_COUNT      6
#define RETRAIN_BURST_TLPS       12
#define RETRAIN_BURST_GAP_TICKS  600     // up to 1.2 us at Gen2: into the CplDs

static void RetrainBurst(pcieModelClass *pcie)
{
    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy  = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };
    auto room  = [&](const int out) {
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (nbusy() >= out && GetLinkTimeNs(rc_node) < t0 + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        if (nbusy() >= out)
        {
            VPrint("**** ERROR: RC model: Recovery with bursts in flight: %d read(s) never completed\n", nbusy());
            errors++;
            CplLost("the bursts across Recovery", true);
        }
    };
    auto read  = [&](const uint64_t addr) {
        int tag = 0;
        while (busy(tag))
        {
            tag++;
        }
        issued[tag]++;
        pcie->memRead(addr, STREAM_RD_BYTES, tag, FW_REQUESTER_ID, SEND);
    };

    // The BAR: the highest with room for the reads that answers fast
    const uint32_t mps  = ReqMax(a7rc_mps);
    int            bar  = -1;
    uint32_t       span = 0;
    for (int b = FW_NUM_BARS - 1; b >= 0 && bar < 0; b--)
    {
        span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;   // filled by Mix()
        if (span < STREAM_RD_BYTES || ReqMax(STREAM_RD_BYTES) < STREAM_RD_BYTES || mps < a7rc_mps)
        {
            continue;
        }
        uint64_t t0 = GetLinkTimeNs(rc_node);
        read(bar_base[b]);
        room(1);
        bar = (GetLinkTimeNs(rc_node) - t0 <= STREAM_SLOW_NS) ? b : -1;
    }
    if (bar < 0)
    {
        VPrint("===> Retrain: no BAR answers a %d-byte read within %d us: no Recovery with bursts in flight\n",
               STREAM_RD_BYTES, STREAM_SLOW_NS / 1000);
        return;
    }

    const bool g2 = BothGen2(pcie);
    for (int r = 0; r < RETRAIN_BURST_COUNT; r++)
    {
        int  gen = (g2 && Rand(3)) ? 1 + Rand(2) : 0;
        int  at  = 1 + Rand(RETRAIN_BURST_TLPS);         // the Recovery after so many requests
        int  rds = 0;
        for (int i = 0; i < RETRAIN_BURST_TLPS; i++)
        {
            if (Rand(3))                                 // reads twice as often: the endpoint's CplDs
            {
                read(bar_base[bar] + Rand(span / STREAM_RD_BYTES) * STREAM_RD_BYTES);
                rds++;
            }
            else
            {
                PktData_t buf[MPS_MAX];
                for (uint32_t k = 0; k < mps; k++)
                {
                    buf[k] = Rand(256);
                }
                pcie->memWrite(bar_base[bar] + Rand(span / mps) * mps, buf, mps, 0, FW_REQUESTER_ID, SEND);
            }
            if (i + 1 == at)
            {
                char what[112];
                LinkIdle(Rand(RETRAIN_BURST_GAP_TICKS), rc_node);
                snprintf(what, sizeof what, "Recovery%s, bursts to BAR%d in flight (%d read(s), %d write(s) sent)",
                         gen == 1 ? " to Gen1" : gen == 2 ? " to Gen2" : "", bar, rds, at - rds);
                FaultMark(what);
                RetrainNow(gen, S_RETRAIN_BURST);
            }
        }
        room(1);
    }
    RetrainGen2(g2);

    // Every write in place: the span read back (TL.ORDER)
    for (uint32_t off = 0; off + STREAM_RD_BYTES <= span; off += STREAM_RD_BYTES)
    {
        room(STREAM_RD_OUT);
        read(bar_base[bar] + off);
    }
    room(1);
}
#endif

#if !A7RC_LITERAL
//-------------------------------------------------------------
// Reenumerate()
//
// The tester, after a Function reset (LinkUp lost: Hot Reset, Disabled,
// Loopback, L2/L3 Ready, 2.9.1; or D3hot to D0 with No_Soft_Reset 0, 5.3.1.4):
// the link back at Gen2 if both sides have it, the ID read (CRS retried, as
// after any reset), the registers a reset sets to defaults read first
// (CFG.RESET: Command, Device Control, MSI, PMCSR), the BARs placed where they
// were, Command on, Max_Payload_Size as before; then a write and a read at BAR0
//-------------------------------------------------------------

#define REENUM_DATA           0x5e7e0000u

static int Cap(pcieModelClass *pcie, const uint32_t id)
{
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == id)
        {
            return ptr;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

static void Reenumerate(pcieModelClass *pcie, const char *why)
{
    static unsigned n = 0;
    VPrint("===> RC model: %s: the endpoint enumerated again\n", why);
    RetrainGen2(BothGen2(pcie));
    a7rc_mps = 128;                             // Device Control back to its default
    SetMaxPayload(128, rc_node);

    uint32_t v;
    if (Request(pcie, TL_CFGRD0, FW_EP | CFG_ID, 0, &v, 0, "Vendor/Device ID, enumerated again") != CPL_SUCCESS)
    {
        VPrint("**** ERROR: RC model: no Vendor/Device ID after the reset\n");
        errors++;
        return;
    }
    CfgSweepRd(pcie, CFG_COMMAND);
    for (uint32_t id : {0x10u, 0x05u, 0x01u})   // Device Control, MSI Message Control, PMCSR
    {
        int c = Cap(pcie, id);
        if (c)
        {
            CfgSweepRd(pcie, c + ((id == 0x10) ? 8 : (id == 0x01) ? 4 : 0));
        }
    }
    for (int i = 0; i < FW_NUM_BARS; i++)       // placed or parked, as the firmware left them
    {
        if (bar_wr_set[i])
        {
            Request(pcie, TL_CFGWR0, FW_EP | (CFG_BAR0 + 4 * i), bar_wr[i], NULL, 0, "BAR placed again");
        }
    }
    Request(pcie, TL_CFGWR0, FW_EP | CFG_COMMAND, CMD_MEM_BUS_MASTER, NULL, 0, "Command, enumerated again");
    SetMps(pcie);
    stim[S_REENUM]++;

    // traffic: a write and its read at BAR0
    uint32_t  d      = REENUM_DATA | (n++ & 0xffff);
    PktData_t buf[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff), (PktData_t)((d >> 8) & 0xff), (PktData_t)(d & 0xff)};
    pcie->memWrite(bar_base[0] + 0x10, buf, 4, 0, FW_REQUESTER_ID, SEND);
    if (Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read at BAR0, enumerated again") == CPL_SUCCESS)
    {
        Check("BAR0 data, enumerated again", v, d);
    }
}

//-------------------------------------------------------------
// RxRules()
//
// The tester: what an endpoint's receiver must take as it is:
//   - Type 0 Configuration Requests to Device Numbers 7 and 5 (7.3.1:
//     answered whatever the number); the write's numbers captured (2.2.6.2),
//     so a Completion after it carries device 5 (TL.CPL-ID); back to device 0
//     (CFG.DEV-NUM).
//   - A write and a read with reserved header bits set (2.3: Receivers ignore
//     them): the read returns the write's data (TL.RSVD-RX).
//   - An Ack with reserved bits set (3.4.1): taken, so what it Acks is not
//     sent again past the replay timer (DL.RSVD-RX).
//-------------------------------------------------------------

static void RxRules(pcieModelClass *pcie)
{
    uint32_t v;
    int      tag;
    if (bar_size[0] < 0x20)
    {
        return;
    }
    // full: below a Root Port Linux scans Device 0 only (pci_scan_slot(), only_one_child())
    if (!FullOnly("Type 0 Configuration Requests to Device Numbers 7 and 5"))
    {
        FaultMark("Type 0 Configuration Requests to Device Numbers 7 and 5: answered, the write's number captured");
        tag = NewTag();
        pcie->cfgRead(FW_EP | (7 << 19), 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 4, "a Configuration Read to device 7");
        uint32_t il = CfgSweepRd(pcie, 0x3c);
        PktData_t ilb[4] = {(PktData_t)(il & 0xff), (PktData_t)((il >> 8) & 0xff), (PktData_t)((il >> 16) & 0xff), (PktData_t)(il >> 24)};
        tag = NewTag();
        pcie->cfgWrite(FW_EP | (5 << 19) | 0x3c, ilb, 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 0, "a Configuration Write to device 5");
        tag = NewTag();
        pcie->cfgRead(FW_EP | (5 << 19), 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 4, "a Configuration Read to device 5");
        Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read, device 5 captured");
        Request(pcie, TL_CFGWR0, FW_EP | 0x3c, il, NULL, 0, "Interrupt Line, device 0 again");
        stim[S_DEV_NUM] += 3;
    }

    FaultMark("a write and a read with reserved header bits set (DW0 byte 1 bits 7, 3, 1): handled as without them");
    const uint32_t a  = bar_base[0] + 0x18;
    PktData_t      w4[4] = {0x2b, 0x3c, 0x4d, 0x5e};
    PktData_t     *p  = pcie->memWrite(a, w4, 4, 0, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 1] |= 0x8a;
    CalcLcrc(p);
    pcie->sendPacket();
    tag = NewTag();
    p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 1] |= 0x8a;
    CalcLcrc(p);
    pcie->sendPacket();
    int  st = WaitForCpl(tag, 4, "a read with reserved bits set");
    bool ok = st == CPL_SUCCESS && cpl_data[0] == 0x2b && cpl_data[1] == 0x3c && cpl_data[2] == 0x4d && cpl_data[3] == 0x5e;
    ChkRsvdRx(ok, ok ? "" : "a write and a read with reserved bits set: the read did not return the write's data with SC");
    stim[S_RSVD_TLP] += 2;

    FaultMark("an Ack with reserved bits set: taken, what it Acks not sent again");
    ChkFault(FAULT_TX_ACK_RSVD);
    InjectFault(FAULT_TX_ACK_RSVD, rc_node);
    FaultReads(pcie, 1, "a read whose Completion the RC Acks with reserved bits set");
    LinkIdle(4 * RplSym(), rc_node);            // past the endpoint's replay timer
    ChkAckRsvd();
    stim[S_RSVD_ACK]++;
}

//-------------------------------------------------------------
// RxL0s()
//
// The tester: the RC's transmitter in L0s, 3 times, reads before and after
// (4.2.6.6.2: EIOS, electrical idle, N_FTS FTS, an SKP Ordered Set). The
// endpoint's receiver must take it (Rx_L0s, 4.2.6.6.1), also with L0s
// disabled in its own Link Control (5.4.1.1.1): no Recovery, no Nak
// (PL.RX-L0S)
//-------------------------------------------------------------

static void RxL0s(pcieModelClass *pcie)
{
    // full: Linux enables L0s only where both ends advertise it (pcie_aspm)
    if (FullOnly("Rx_L0s"))
    {
        return;
    }
    // optional (project decision: no L0s in a minimal endpoint): only for an
    // endpoint whose Link Capabilities advertise L0s support (ASPM Support bit 0)
    int pc = Cap(pcie, 0x10);
    if (!pc || !((CfgSweepRd(pcie, pc + 12) >> 10) & 1))
    {
        VPrint("===> RC model: Rx_L0s not tried: the endpoint advertises no L0s support (ASPM Support)\n");
        return;
    }
    FaultMark("the RC's transmitter in and out of L0s, 3 times (EIOS, idle, FTS, SKP)");
    ChkRxL0s(true);
    for (int r = 0; r < 3; r++)
    {
        FaultReads(pcie, 2, "a read before the RC's L0s");
        LinkIdle(a7rc_ack_ticks + 100, rc_node);    // the Acks out first
        LinkTxL0s(200 + Rand(400), rc_node);
        stim[S_TX_L0S]++;
    }
    FaultReads(pcie, 2, "a read after the RC's L0s");
    LinkIdle(1000, rc_node);
    ChkRxL0s(false);
}

//-------------------------------------------------------------
// PmL1()
//
// The tester: the endpoint to D3hot (PMCSR PowerState 11b). It must initiate
// L1 (5.3.2.1: PM_Enter_L1 once its TLPs are Acked), ltssm.c's PmRespond()
// answers with PM_Request_Ack, and both sides go electrically idle (PM.L1-ENTRY,
// PM.L1-SEQ). A while in L1; then the Configuration Write back to D0, which
// takes the link out of L1 through Recovery first (5.3.2.2, PL.L1-EXIT). With
// No_Soft_Reset 0 the Function is reset by it (5.3.1.4): enumerated again
// (CFG.RESET); with 1, Command and BAR0 kept. Lite: the same stimulus, as
// Linux's pci_set_power_state() on suspend and unbind; its L1 rules (PM.L1-ENTRY,
// PM.L1-SEQ, PL.L1-EXIT) are full only, not judged
//-------------------------------------------------------------

static void PmL1(pcieModelClass *pcie)
{
    int pm = Cap(pcie, 0x01);
    if (!pm)
    {
        return;
    }
    uint32_t pmcsr = CfgSweepRd(pcie, pm + 4);
    bool     nsr   = (pmcsr & 8) != 0;
    FaultMark(nsr ? "D3hot: the endpoint must enter L1; back to D0 through Recovery (No_Soft_Reset 1: kept)"
                  : "D3hot: the endpoint must enter L1; back to D0 through Recovery (No_Soft_Reset 0: reset)");
    Request(pcie, TL_CFGWR0, FW_EP | (pm + 4), (pmcsr & 0x0000fffc & ~0x8000u) | 3, NULL, 0, "PowerState D3hot");
    if (PmEnterWait(0))
    {
        stim[S_D3_L1]++;
        LinkIdle(500, rc_node);                 // in L1 a while
        stim[S_L1_EXIT]++;
    }
    Request(pcie, TL_CFGWR0, FW_EP | (pm + 4), pmcsr & 0x0000fffc & ~0x8000u, NULL, 0, "PowerState D0, out of L1");
    LinkIdle(1000, rc_node);                    // the recovery time after D3hot (5.3.1.4: 10 ms; here 2-4 us)
    if (!nsr)
    {
        ChkFnReset();
        Reenumerate(pcie, "D3hot to D0, No_Soft_Reset 0");
        return;
    }
    ChkFnKeep();
    CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepRd(pcie, CFG_BAR0);
    uint32_t v;
    Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read after D3hot and L1");
}

//-------------------------------------------------------------
// LinkReset()
//
// The tester: the RC directs Link Disable (4.2.6.9) or Hot Reset (4.2.6.11),
// from Recovery.Idle, with two reads' Completions in the endpoint's retry
// buffer (the RC's Acks held). LinkUp goes 0: DL_Down (2.9.1, 3.2.1), the
// endpoint's retry buffer, its pending requests and flow control gone; its
// Function reset (6.6.1). The link trains again from Detect, flow control
// starts again, and the RC enumerates it again (PL.DISABLED, PL.HOT-RESET,
// DL.DOWN, CFG.RESET, FC.INIT-ORDER). Hot Reset takes 2 ms of the endpoint's,
// at least: make HOT_RESET=0 (A7RC_HOT_RESET) leaves it out
//-------------------------------------------------------------

#define CHK_ST_DISABLED       4             // GetLtssmState() (ltssm.c), ChkDirected()

// A stage of 2 ms or more of link time, on only where its environment variable
// is set nonzero (this repo's Makefile sets them; another project's run, with
// its own time limit, leaves them out unless asked): a line says so
static bool StageOn(const char *var, const char *what, const char *how)
{
    const char *env = getenv(var);
    if (env && *env && strtol(env, NULL, 10) != 0)
    {
        return true;
    }
    VPrint("===> RC model: %s not tried (2 ms or more of link time): make %s (%s=1)\n", what, how, var);
    return false;
}
#define CHK_ST_HOTRESET       5

static void LinkReset(pcieModelClass *pcie, const bool hot)
{
    if (hot && !StageOn("A7RC_HOT_RESET", "Hot Reset", "HOT_RESET=1"))
    {
        return;
    }
    // Link Disable is full: Linux sets it only in pciehp, on a hot-plug slot
    if (!hot && FullOnly("Link Disable"))
    {
        return;
    }
    const char *dis = getenv("A7RC_DISABLE");    // Link Disable: on unless set 0 (an endpoint that never trains again after it)
    if (!hot && dis && *dis && strtol(dis, NULL, 10) == 0)
    {
        VPrint("===> RC model: Link Disable not tried (A7RC_DISABLE=0)\n");
        return;
    }
    FaultMark(hot ? "the RC directs Hot Reset, Completions waiting in the endpoint's retry buffer"
                  : "the RC directs Link Disable, Completions waiting in the endpoint's retry buffer");
    if (hot)
    {
        if (GetLinkSpeed(rc_node) == 2)     // at 2.5 GT/s: the 2 ms are 2 ms on both sides
        {
            RetrainNow(1, S_SPEED);
        }
    }
    pcie->configurePcie(CONFIG_ENABLE_ACK, 4 * RplSym());
    for (int i = 0; i < 2; i++)
    {
        pcie->memRead(bar_base[0] + 0x10, 4, FreeTag(), FW_REQUESTER_ID, SEND);
    }
    LinkIdle(300, rc_node);                     // the Completions in, not Acked
    ChkDirected(hot ? CHK_ST_HOTRESET : CHK_ST_DISABLED);
    uint32_t downs = GetLinkDowns(rc_node);
    if (hot)
    {
        HotResetLink(rc_node);
    }
    else
    {
        DisableLink(rc_node);
    }
    LinkIdle(1, rc_node);                       // Recovery, the state, Detect, training, flow control
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    stim[hot ? S_HOT_RESET : S_DISABLE]++;
    if (GetLinkDowns(rc_node) == downs)
    {
        VPrint("**** ERROR: RC model: LinkUp never went 0 in the %s\n", hot ? "Hot Reset" : "Link Disable");
        errors++;
    }
    Reenumerate(pcie, hot ? "Hot Reset" : "Link Disable");
}

//-------------------------------------------------------------
// LoopbackStage()
//
// The tester: the RC as loopback master (4.2.6.10), from Recovery.Idle: TS1
// with Loopback, then numbered TS1s in Loopback.Active, which the endpoint, the
// slave, must echo; then EIOS and 2 ms of electrical idle, both, to Detect;
// LinkUp 0 (PL.LOOPBACK, DL.DOWN, CFG.RESET). Enumerated again
//-------------------------------------------------------------

static void LoopbackStage(pcieModelClass *pcie)
{
    if (FullOnly("Loopback") || !StageOn("A7RC_LOOPBACK", "Loopback", "LOOPBACK=1"))
    {
        return;
    }
#ifdef SIM_SERIAL
    // the endpoint model's echo (SetLoopback()) sends the symbols it decoded, encoded
    // again: not the received 10-bit codes 4.2.6.10.2 asks for, so not on the serial line
    VPrint("===> RC model: Loopback not tried: the endpoint model echoes at the PIPE only\n");
    return;
#endif
    FaultMark("the RC as loopback master: the endpoint must echo it");
    if (GetLinkSpeed(rc_node) == 2)         // at 2.5 GT/s: its 2 ms of idle are 2 ms on both sides
    {
        RetrainNow(1, S_SPEED);
    }
    ChkLoopback(true, A7RC_N_FTS);
    LoopbackLink(rc_node);
    LinkIdle(1, rc_node);                       // Recovery, Loopback, Detect, training, flow control
    ChkLoopback(false, GetLtssmLoopbackTs(rc_node));
    stim[S_LOOPBACK]++;
    Reenumerate(pcie, "Loopback");
}

//-------------------------------------------------------------
// Compliance()
//
// make COMPLIANCE=1 (A7RC_COMPLIANCE, read at run time; off by default: 60 ms
// of link time): Hot Reset, then the RC electrically idle 60 ms in Detect. The
// endpoint's Detect and Polling.Active (24 ms, 4.2.6.2.1) find no exit from
// electrical idle: Polling.Compliance, the compliance pattern (4.2.6.2.2,
// 4.2.8), until the RC leaves electrical idle; then Polling.Active again and
// on to L0 (PL.COMPLIANCE). Enumerated again
//-------------------------------------------------------------

#define COMPLIANCE_HOLD_US    60000

static void Compliance(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_COMPLIANCE");
    if (!env || strtol(env, NULL, 10) == 0 || FullOnly("Polling.Compliance"))
    {
        return;
    }
    FaultMark("Hot Reset, then the RC electrically idle 60 ms: the endpoint's Polling.Compliance");
    ChkDirected(CHK_ST_HOTRESET);
    ChkCompliance(true);
    SetLtssmDetectHold(COMPLIANCE_HOLD_US, rc_node);
    HotResetLink(rc_node);
    LinkIdle(1, rc_node);
    ChkCompliance(false);
    stim[S_COMPLIANCE]++;
    Reenumerate(pcie, "Polling.Compliance");
}

//-------------------------------------------------------------
// Perst()
//
// The tester: a second Fundamental Reset in the run (4.2.4.7.1, 6.6.1), as a
// host's slot power or reset control gives it: after traffic, the RC asserts
// PERST# for PERST_US (PerstLink(); the CEM's T_PERST is 100 us at least),
// its own LinkUp 0, electrically idle; then releases it and trains from
// Detect. The endpoint sends nothing meanwhile, then its first ordered set is
// a TS1 of Polling at 2.5 GT/s (PL.PERST); its Data Link Layer and Function
// start over (DL.DOWN, FC.INIT-ORDER, CFG.RESET, CFG.DEV-CTL); enumerated
// again, a write and a read. Off with A7RC_PERST=0 (make PERST=0); another
// project's run has it only with A7RC_PERST=1
//-------------------------------------------------------------

#define PERST_US              100

static void Perst(pcieModelClass *pcie)
{
    if (!StageOn("A7RC_PERST", "PERST# (a Fundamental Reset)", "PERST=1"))
    {
        return;
    }
    uint32_t v;
    Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read before PERST#");
    FaultMark("the RC asserts PERST#: a Fundamental Reset of the endpoint, trained and enumerated again");
    uint32_t downs = GetLinkDowns(rc_node);
    ChkPerst();
    PerstLink(PERST_US, rc_node);
    LinkIdle(1, rc_node);                       // Detect, training, flow control
    stim[S_PERST]++;
    if (GetLinkDowns(rc_node) == downs)
    {
        VPrint("**** ERROR: RC model: LinkUp never went 0 with PERST#\n");
        errors++;
    }
    Reenumerate(pcie, "PERST#");
}

//-------------------------------------------------------------
// DllpRsvd()
//
// The tester: DLLPs the endpoint must discard without further action (3.5.2.2,
// Table 3-1): a Type of 01h and 11h (reserved: an Ack and a Nak with a VC
// bit set; as an Ack or Nak they would name a TLP the endpoint never sent, a
// Data Link Protocol Error), 31h (reserved), and UpdateFC-P, -NP and -Cpl of
// VC1 with 0 credits (as VC0's they would stop the endpoint's requests and
// Completions). Then a write, reads, its read back: the link works on;
// Device Status: no error logged (DL.RSVD-RX, CFG.ERR-STATUS)
//-------------------------------------------------------------

static void DllpRsvd(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc || bar_size[0] < 0x40)
    {
        return;
    }
    DevStatusCheck(pcie, dc);                   // judged, cleared: what follows starts from 0
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    FaultMark("DLLPs of a reserved Type (01h, 11h, 31h) and UpdateFCs of VC1: discarded");
    ChkFault(CHK_FAULT_DLLP_RSVD);
    const int far = (ChkEpNextSeq() + 1000) & 0xfff;   // as an Ack or Nak: 1000 TLPs ahead, never sent
    // the Type byte whole (sendFC() takes VC0 only): an FC DLLP's layout,
    // DataFC where an Ack or Nak has its sequence number
    pcie->sendFC(DL_ACK | 1, 0, 0, far);        // 01h: Ack, VC bit set
    pcie->sendFC(DL_NAK | 1, 0, 0, far);        // 11h: Nak, VC bit set
    pcie->sendFC(0x31, 0, 0, 0);                // 31h: Vendor Specific, VC bit set
    pcie->sendFC(DL_UPDATEFC_P | 1, 0, 0, 0);   // VC1
    pcie->sendFC(DL_UPDATEFC_NP | 1, 0, 0, 0);
    pcie->sendFC(DL_UPDATEFC_CPL | 1, 0, 0, 0);
    stim[S_DLLP_RSVD] += 6;
    LinkIdle(100, rc_node);

    const uint32_t a     = bar_base[0] + 0x20;
    PktData_t      w4[4] = {0x6c, 0x7d, 0x8e, 0x9f};
    pcie->memWrite(a, w4, 4, 0, FW_REQUESTER_ID, SEND);
    int  errs0 = errors;
    FaultReads(pcie, 2, "a read after DLLPs of a reserved Type");
    int  tag = NewTag();
    pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
    int  st  = WaitForCpl(tag, 4, "the write after DLLPs of a reserved Type, read back");
    bool rd  = st == CPL_SUCCESS && cpl_data[0] == 0x6c && cpl_data[1] == 0x7d && cpl_data[2] == 0x8e && cpl_data[3] == 0x9f;
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // past the endpoint's replay timer
    uint32_t ds = CfgSweepRd(pcie, dc);         // CFG.ERR-STATUS judges it too
    bool     ok = rd && errors == errs0 && !(ds & 0x00060000);
    char     what[160];
    snprintf(what, sizeof what, "DLLPs of a reserved Type and of VC1: read back %s, Device Status 0x%04x (Non-Fatal or Fatal set: taken)",
             rd ? "good" : "wrong or missing", ds >> 16);
    ChkDllpRsvdRx(ok, what);
    DevStatusCheck(pcie, dc);
}

#ifndef A7RC_NO_MSI
//-------------------------------------------------------------
// MsiOn()
//
// The MSI Capability programmed as Msi() does (Message Address and Data, one
// vector), MSI Enable and Bus Master Enable on, the markers expected. Returns
// its offset, 0 without one; *ctl its first DW as read, *cmd the Command
//-------------------------------------------------------------

static uint32_t MsiOn(pcieModelClass *pcie, uint32_t *ctl, uint32_t *cmd)
{
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc;
    *ctl         = 0;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        *ctl = CfgSweepRd(pcie, ptr);
        if ((*ctl & 0xff) == 0x05)
        {
            break;
        }
        ptr = (*ctl >> 8) & 0xfc;
    }
    if (ptr < 0x40 || (*ctl & 0xff) != 0x05)
    {
        VPrint("**** ERROR: RC model: no MSI Capability (build with -DA7RC_NO_MSI for an endpoint without MSI)\n");
        errors++;
        return 0;
    }
    bool b64 = (*ctl >> 23) & 1;
    *cmd     = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, *cmd | 0x6);   // Memory Space and Bus Master Enable
    CfgSweepWr(pcie, ptr + 4, EP_MSI_ADDR);
    if (b64)
    {
        CfgSweepWr(pcie, ptr + 8, 0);
    }
    CfgSweepWr(pcie, ptr + (b64 ? 12 : 8), EP_MSI_DATA);
    CfgSweepWr(pcie, ptr, (*ctl & ~0x00700000u) | 0x00010000);
    ChkMsiExpect(EP_MSI_MARKER);
    return ptr;
}

// MSIs within 'ns' after 'seen': waits for 'want' of them (0: the whole time)
static unsigned MsiWait(const unsigned seen, const unsigned want, const uint64_t ns)
{
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while ((!want || ChkMsiSeen() < seen + want) && GetLinkTimeNs(rc_node) < t0 + ns)
    {
        LinkIdle(100, rc_node);
    }
    return ChkMsiSeen() - seen;
}

//-------------------------------------------------------------
// MsiBe()
//
// The tester: the doorbell (ep_msi.h) takes a whole DW only: writes to it
// with First DW BE 0011 and 1000 ring nothing, no marker, no MSI; a whole DW
// after them one MSI (our choice, ep_msi.h; a partial write's other bytes
// are not the RC's)
//-------------------------------------------------------------

static void MsiBe(pcieModelClass *pcie)
{
    uint32_t ctl, cmd, ptr = MsiOn(pcie, &ctl, &cmd);
    if (!ptr)
    {
        return;
    }
    const uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    FaultMark("the MSI doorbell written with First DW BE 0011 and 1000: no MSI");
    unsigned  seen = ChkMsiSeen();
    PktData_t b[4] = {0x4d, 0x53, 0x42, 0x45};
    pcie->memWrite(bar0 + EP_MSI_DOORBELL + 4 * 5, b, 2, 0, FW_REQUESTER_ID, SEND);       // First DW BE 0011
    pcie->memWrite(bar0 + EP_MSI_DOORBELL + 4 * 6 + 3, b, 1, 0, FW_REQUESTER_ID, SEND);   // First DW BE 1000
    stim[S_MSI_BE] += 2;
    unsigned got = MsiWait(seen, 0, 20000);
    if (got)
    {
        VPrint("**** ERROR: RC model: %u MSI(s) after doorbell writes with First DW BE 0011 and 1000 (ep_msi.h: a whole DW rings)\n",
               got);
        errors++;
    }
    seen = ChkMsiSeen();
    MsiRing(pcie, bar0, 7, MSI_MARK(0x400));
    got = MsiWait(seen, 1, MSI_WAIT_NS);
    LinkIdle(1000, rc_node);
    if (ChkMsiSeen() - seen != 1)
    {
        VPrint("**** ERROR: RC model: a whole-DW doorbell after the partial ones: %u MSI(s), 1 expected\n", ChkMsiSeen() - seen);
        errors++;
    }
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
}

//-------------------------------------------------------------
// MsiOff()
//
// The tester: MSI Enable, then Bus Master Enable, cleared while an MSI waits
// in the endpoint. The RC holds its UpdateFCs and rings the doorbell once more
// than the endpoint's posted credits take (a marker and an MSI each), so the
// last MSI waits for a credit; the Configuration Write that clears the bit
// follows at once. From that write's Completion on no MSI may come (6.1.4,
// 7.5.1.1: TL.MSI, TL.REQ-BME); the requests behind are answered (a BAR0
// read, a Configuration Read, the doorbell again: the endpoint dropped the
// MSI, it is not held for ever); set again, the doorbell works
//-------------------------------------------------------------

static void MsiOff(pcieModelClass *pcie)
{
    const uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    const int      tick = (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
    for (int round = 0; round < 2; round++)
    {
        uint32_t ctl, cmd, ptr = MsiOn(pcie, &ctl, &cmd);
        if (!ptr)
        {
            return;
        }
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // the credits back
        unsigned left  = ChkRcPostLeft();
        unsigned rings = (left > 2 * EP_MSI_SLOTS) ? EP_MSI_SLOTS : left / 2 + 1;
        FaultMark(round ? "Bus Master Enable cleared while an MSI waits for credits" : "MSI Enable cleared while an MSI waits for credits");
        HoldFc(20000 / tick, rc_node);
        stim[S_FC_HOLD]++;
        for (unsigned i = 0; i < rings; i++)
        {
            MsiRing(pcie, bar0, i, MSI_MARK(0x500 + 0x100 * round + i));
        }
        if (round)
        {
            CfgSweepWr(pcie, CFG_COMMAND, (cmd & ~0x4u) | 0x2);   // Bus Master Enable 0
        }
        else
        {
            CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);  // MSI Enable 0
        }
        stim[S_MSI_OFF]++;
        unsigned seen = ChkMsiSeen();               // from the Completion on: none
        uint32_t v;
        int      errs0 = errors;
        Request(pcie, TL_MRD32, bar0 + 0x10, 0, &v, 0, "a BAR0 read after the bit was cleared");
        CfgSweepRd(pcie, CFG_COMMAND);
        MsiRing(pcie, bar0, rings, MSI_MARK(0x5f0 + round));
        Request(pcie, TL_MRD32, bar0 + 0x10, 0, &v, 0, "a BAR0 read after a doorbell with the bit cleared");
        if (errors != errs0)
        {
            VPrint("**** ERROR: RC model: the endpoint held its MSI with %s Enable cleared: requests behind it not answered\n",
                   round ? "Bus Master" : "MSI");
        }
        unsigned got = MsiWait(seen, 0, 20000);
        VPrint("===> RC model: %u ring(s), %u posted header credits left; %u MSI(s) after the %s Enable write completed\n", rings, left,
               got, round ? "Bus Master" : "MSI");
        if (got)
        {
            VPrint("**** ERROR: RC model: %u MSI(s) after %s Enable was cleared\n", got, round ? "Bus Master" : "MSI");
            errors++;
        }
        // set again: the doorbell works (none owed for the dropped ones)
        ptr = MsiOn(pcie, &ctl, &cmd);
        seen = ChkMsiSeen();
        MsiRing(pcie, bar0, rings + 1, MSI_MARK(0x5f8 + round));
        if (MsiWait(seen, 1, MSI_WAIT_NS) < 1)
        {
            VPrint("**** ERROR: RC model: no MSI for a doorbell after %s Enable was set again\n", round ? "Bus Master" : "MSI");
            errors++;
        }
        LinkIdle(1000, rc_node);
        CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
        CfgSweepWr(pcie, CFG_COMMAND, cmd);
    }
}
#endif

//-------------------------------------------------------------
// MpsOver()
//
// The tester, full: Device Control Max_Payload_Size written one step above
// Max_Payload_Size Supported (software must not, 7.8.4). A read of that size:
// the endpoint's Completions at most what it supports (TL.MPS-SUPPORTED); a
// write one DW over Supported, within what was written: Malformed, dropped,
// Fatal (TL.MALFORMED, CFG.ERR-STATUS; our choice). Then Device Control as
// before
//-------------------------------------------------------------

static void MpsOver(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc || bar_size[0] < 0x1000 || FullOnly("Max_Payload_Size written above Max_Payload_Size Supported"))
    {
        return;
    }
    uint32_t cap = CfgSweepRd(pcie, dc - 4) & 7;
    uint32_t big = 128u << (cap + 1);
    unsigned hdr, data;
    uint32_t over = (128u << cap) + 4;
    if (cap >= 2 || !ChkEpPostCredits(&hdr, &data) || (data && data * 16 < over))
    {
        VPrint("===> RC model: Max_Payload_Size over Supported not tried: Supported %u bytes, posted data credits %u\n", 128u << cap,
               data);
        return;
    }
    FaultMark("Device Control Max_Payload_Size above Max_Payload_Size Supported");
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    uint32_t v = CfgSweepRd(pcie, dc);
    CfgSweepWr(pcie, dc, (v & 0x0000ff1f) | ((cap + 1) << 5));   // Device Status written 0: kept
    stim[S_MPS_OVER]++;

    // a read of 'big' bytes: the endpoint's Completions of what it supports
    int tag = FreeTag();
    pcie->memRead(bar_base[0], big, tag, FW_REQUESTER_ID, SEND);
    WaitTags(&tag, 1, "a read of Max_Payload_Size as written");

    // a write one DW over what it supports: Malformed
    PktData_t buf[MAX_PAYLOAD_BYTES];
    for (uint32_t i = 0; i < over; i++)
    {
        buf[i] = Rand(256);
    }
    FaultMark("a write one DW over Max_Payload_Size Supported, within Device Control's (Malformed)");
    ChkFault(CHK_FAULT_MALFORMED);
    pcie->memWrite(bar_base[0], buf, over, 0, FW_REQUESTER_ID, SEND);
    FaultReads(pcie, 1, "a read after a write over Max_Payload_Size Supported");
    tag = FreeTag();
    pcie->memRead(bar_base[0], 64, tag, FW_REQUESTER_ID, SEND);   // its data never read back (TL.MALFORMED)
    WaitTags(&tag, 1, "a read of the Malformed write's first bytes");
    CfgSweepWr(pcie, dc, v & 0x0000ffff);
    DevStatusCheck(pcie, dc);
}

//-------------------------------------------------------------
// CplUnexp()
//
// The tester: a CplD to the endpoint for a request it never sent (no read of
// its outstanding): an Unexpected Completion, dropped, no answer, Non-Fatal or
// Advisory (2.3.2, 6.2.3.2.4: TL.CPL-RX, TL.CPL-MATCH: a Completion back
// would match no request of the RC's, CFG.ERR-STATUS). Then a read: the
// endpoint works on
//-------------------------------------------------------------

static void CplUnexp(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc)
    {
        return;
    }
    DevStatusCheck(pcie, dc);
    FaultMark("an Unexpected Completion: a CplD for a request the endpoint never sent");
    PktData_t d[4] = {0x55, 0xaa, 0x55, 0xaa};
    ChkFault(CHK_FAULT_CPL_UNEXP);
    pcie->partCompletionDelay(EP_CPL_BASE, d, CPL_SUCCESS, 0xf, 0x0, 1, 1, 0x1d, FW_REQUESTER_ID, (uint32_t)(FW_EP >> 16), false,
                              false, false);
    stim[S_CPL_UNEXP]++;
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    FaultReads(pcie, 2, "a read after an Unexpected Completion");
    DevStatusCheck(pcie, dc);
}

#ifdef EP_LITEPCIE_CSR
// The LitePCIe registers, Memory Space and Bus Master Enable, the loopback on
static void LpOn(pcieModelClass *pcie)
{
    lp_csr       = (bar_base[0] ? bar_base[0] : FW_WINDOW_BASE) + EP_LITEPCIE_CSR;
    uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepWr(pcie, CFG_COMMAND, (cmd & 0xffff) | 0x6);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 1);
}

// One descriptor pushed in Prog mode: 'bytes' at 'a', no IRQ
static void LpPush(pcieModelClass *pcie, const uint32_t eng, const uint64_t a, const uint32_t bytes)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_TABLE_VALUE_HI, LP_DMA_LAST_DISABLE | LP_DMA_IRQ_DISABLE | bytes);
    LpWr(pcie, b + LP_DMA_TABLE_VALUE_LO, (uint32_t)a);
    LpWr(pcie, b + LP_DMA_TABLE_WE, (uint32_t)(a >> 32));
}

// Prog mode, the descriptors pushed: disable, table reset, then 'push'
template <typename P>
static void LpProg(pcieModelClass *pcie, const uint32_t eng, const P &push)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_ENABLE, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, 0);
    push();
    LpWr(pcie, b + LP_DMA_ENABLE, 1);
}

// One buffer through Reader, loopback and Writer: its data checked
static void LpOne(pcieModelClass *pcie, const char *what)
{
    LpFill(pcie, 0);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, false, 1);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false, 1);
    unsigned w  = 0;
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (w < 1 && GetLinkTimeNs(rc_node) < t0 + LP_WAIT_NS)
    {
        LinkIdle(100, rc_node);
        w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
    }
    Check(what, w, 1);
    LpCheck(pcie, 0);
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
}

//-------------------------------------------------------------
// CsrRd()
//
// The tester, an endpoint with LitePCIe's DMA: reads of its registers longer
// than one DW (64, 40 and 128 DWs of the identifier) and with partial Byte
// Enables (1 and 2 bytes, 6 across two DWs). The checker judges each
// Completion: payload at most Max_Payload_Size, split only at the RCB (128
// bytes), Byte Count and Lower Address by 2.2.9 and Table 2-21, all bytes
// returned (TL.LENGTH, TL.CPL-FIELDS, TL.CPL-ALL)
//-------------------------------------------------------------

static void CsrRd(pcieModelClass *pcie)
{
    LpOn(pcie);
    static const struct
    {
        uint32_t off, bytes;
    } rd[] = {{LP_IDENTIFIER, 256}, {LP_IDENTIFIER + 0x74, 160}, {LP_IDENTIFIER + 4, 512}, {LP_CTRL_SCRATCH + 1, 1},
              {LP_CTRL_SCRATCH, 2}, {LP_CTRL_SCRATCH + 2, 1}, {LP_IDENTIFIER + 1, 6}, {LP_IDENTIFIER + 3, 1}};
    FaultMark("LitePCIe register reads of 64, 40 and 128 DWs and with partial Byte Enables");
    for (const auto &r : rd)
    {
        int tag = FreeTag();
        pcie->memRead(lp_csr + r.off, r.bytes, tag, FW_REQUESTER_ID, SEND);
        WaitTags(&tag, 1, "a LitePCIe register read");
        stim[S_CSR_RD]++;
    }
}

//-------------------------------------------------------------
// LpStopRun()
//
// The tester, LitePCIe's DMA: LP_STOP_N times, Reader and Writer in Loop
// mode through the loopback, and the Writer's enable written 0 at a random
// moment, its MemWr in flight (the driver stops it
// so). A MemWr it began must end: the register read after it is answered
// (TL.CPL-ALL; else every Completion waits behind it for ever); then the
// driver's stop. At the end one buffer through, its data checked
//-------------------------------------------------------------

#define LP_STOP_N             16

static void LpStopRun(pcieModelClass *pcie)
{
    LpOn(pcie);
    LpFill(pcie, 0);
    FaultMark("LitePCIe: the Writer disabled at random moments, its MemWr in flight");
    for (int i = 0; i < LP_STOP_N; i++)
    {
        LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, false);
        LpStart(pcie, LP_DMA_READER, lp_tx_base, true, false);
        LinkIdle(Rand(2500), rc_node);
        LpWr(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_ENABLE, 0);   // the Reader still running
        stim[S_LP_STOP]++;
        LpRd(pcie, LP_CTRL_SCRATCH);            // answered: TX does not hang
        LpWr(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_ENABLE, 0);
        LpRd(pcie, LP_CTRL_SCRATCH);
        LpStop(pcie, LP_DMA_READER);
        LpStop(pcie, LP_DMA_WRITER);
    }
    LinkIdle(2000, rc_node);
    LpOne(pcie, "LitePCIe after the Writer was stopped mid-transfer: a buffer through Reader and Writer");
}

//-------------------------------------------------------------
// LpShort()
//
// The tester, LitePCIe's DMA: descriptors of 4 bytes, under the 8 bytes
// LitePCIe moves (its driver never writes one), for the Writer, then for the
// Reader, each before an ordinary one. The endpoint must send no Malformed
// TLP for them (a Length 0 is 1024 DW, 2.2.2: TL.LENGTH, TL.MALFORMED-like)
// and go on: the ordinary buffer goes through, its data checked
//-------------------------------------------------------------

static void LpShort(pcieModelClass *pcie)
{
    LpOn(pcie);
    for (int eng = 0; eng < 2; eng++)          // 0: a short Writer descriptor, 1: a short Reader one
    {
        FaultMark(eng ? "LitePCIe: a Reader descriptor of 4 bytes, then an ordinary one" :
                        "LitePCIe: a Writer descriptor of 4 bytes, then an ordinary one");
        LpFill(pcie, 0);
        const uint64_t rx = lp_rx_base + (eng ? 0 : lp_bytes);   // where the buffer lands
        LpProg(pcie, LP_DMA_WRITER, [&]() {
            if (!eng)
            {
                LpPush(pcie, LP_DMA_WRITER, lp_rx_base, 4);
            }
            LpPush(pcie, LP_DMA_WRITER, rx, lp_bytes);
        });
        LpProg(pcie, LP_DMA_READER, [&]() {
            if (eng)
            {
                LpPush(pcie, LP_DMA_READER, lp_tx_base + lp_bytes, 4);
            }
            LpPush(pcie, LP_DMA_READER, lp_tx_base, lp_bytes);
        });
        stim[S_LP_SHORT]++;
        unsigned w  = 0;
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (w < 1 && GetLinkTimeNs(rc_node) < t0 + LP_WAIT_NS / 4)
        {
            LinkIdle(100, rc_node);
            w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
        }
        unsigned bad = 0;
        for (unsigned i = 0; i < lp_bytes / 4; i++)
        {
            bad += pcie->readRamWord(rx + 4 * i, 1) != LpPattern(0, i);
        }
        if (w < 1 || bad)
        {
            VPrint("**** ERROR: RC model: LitePCIe after a %s descriptor of 4 bytes: the ordinary buffer %s, %u of %u words wrong\n",
                   eng ? "Reader" : "Writer", w ? "done" : "never done", bad, lp_bytes / 4);
            errors++;
        }
        LpStop(pcie, LP_DMA_WRITER);
        LpStop(pcie, LP_DMA_READER);
    }
}

//-------------------------------------------------------------
// ReqD3()
//
// The tester, full, LitePCIe's DMA: Reader and Writer in Loop mode, then the
// endpoint to D3hot, Bus Master Enable still set. From 2 us after the PMCSR
// write's Completion, 30 us without a request of the endpoint's (TL.REQ-D3,
// our choice). Then back to D0, as PmL1()
//-------------------------------------------------------------

static void ReqD3(pcieModelClass *pcie)
{
    int pm = Cap(pcie, 0x01);
    if (!pm || FullOnly("no request in D3hot, Bus Master Enable set"))
    {
        return;
    }
    LpOn(pcie);
    LpFill(pcie, 0);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, false);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, true, false);
    LinkIdle(2000, rc_node);
    uint32_t pmcsr = CfgSweepRd(pcie, pm + 4);
    bool     nsr   = (pmcsr & 8) != 0;
    FaultMark("D3hot with the DMA running and Bus Master Enable set: no request");
    Request(pcie, TL_CFGWR0, FW_EP | (pm + 4), (pmcsr & 0x0000fffc & ~0x8000u) | 3, NULL, 0, "PowerState D3hot, the DMA running");
    stim[S_REQ_D3]++;
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t0 + 2000)
    {
        LinkIdle(10, rc_node);
    }
    unsigned r0, r1, left;
    ChkEpDma(&r0, &left);
    while (GetLinkTimeNs(rc_node) < t0 + 32000)
    {
        LinkIdle(100, rc_node);
    }
    ChkEpDma(&r1, &left);
    char what[128];
    snprintf(what, sizeof what, "%u request(s) of the endpoint's in 30 us of D3hot, Bus Master Enable set", r1 - r0);
    ChkReqD3(r1 == r0, what);
    Request(pcie, TL_CFGWR0, FW_EP | (pm + 4), pmcsr & 0x0000fffc & ~0x8000u, NULL, 0, "PowerState D0 after the DMA in D3hot");
    LinkIdle(1000, rc_node);
    if (!nsr)
    {
        ChkFnReset();
        Reenumerate(pcie, "D3hot to D0 after the DMA, No_Soft_Reset 0");
        return;
    }
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
}
#endif

//-------------------------------------------------------------
// Cases()
//
// make CASE=<name>[,<name>...] (A7RC_CASE): after the firmware, the
// configuration sweep and Max_Payload_Size, only these stages; the checker
// judges as always. Names: the stage, in the order of the full run
//-------------------------------------------------------------

typedef void (*CaseFn)(pcieModelClass *);
static void HotReset(pcieModelClass *pcie) { LinkReset(pcie, true); }
static void LinkDisable(pcieModelClass *pcie) { LinkReset(pcie, false); }
static void StressStage(pcieModelClass *pcie) { Stress(pcie, FW_WINDOW_BASE); }
static void CreditsRun(pcieModelClass *pcie)       // the posted and non-posted credits run out (Burst, Stream)
{
    Burst(pcie);
    Stream(pcie);
}

static const struct
{
    const char *name;
    CaseFn      fn;
} cases[] = {
    {"stress", StressStage}, {"mix", Mix}, {"soak", Soak}, {"slow-acks", SlowAcks}, {"burst", Burst}, {"stream", Stream},
    {"credits", CreditsRun}, {"be", ByteEnables}, {"noise", Noise}, {"ur", Unsupported}, {"messages", Messages},
    {"ur-state", UrState}, {"odd", Odd}, {"faults", Faults},
#ifndef A7RC_NO_DMA
    {"dma", Dma},
#endif
    {"cpl-rx", CplRx}, {"cpl-unexp", CplUnexp}, {"cpl-to", CplTimeout},
#ifndef EP_LITEPCIE_CSR
    {"cpl-pass", CplPass},
#endif
    {"mrrs", Mrrs},
#ifndef A7RC_NO_MSI
    {"msi", Msi}, {"msi-be", MsiBe}, {"msi-off", MsiOff},
#endif
#ifdef EP_LITEPCIE_CSR
    {"litepcie", LitePcie}, {"csr-rd", CsrRd}, {"lp-stop", LpStopRun}, {"lp-short", LpShort}, {"d3-dma", ReqD3},
#endif
    {"idle-to", IdleTimeout}, {"lock-to", LockTimeout}, {"no-skp", NoSkp}, {"speed", Speed}, {"retrain", Retrain},
    {"retrain-burst", RetrainBurst},
#ifdef EP_LINK_COUNTERS
    {"link-counters", LinkCounters},
#endif
    {"rx-faults", RxFaults}, {"rx-rules", RxRules}, {"dllp-rsvd", DllpRsvd}, {"rx-l0s", RxL0s}, {"pm-l1", PmL1},
    {"disable", LinkDisable}, {"hot-reset", HotReset}, {"loopback", LoopbackStage}, {"compliance", Compliance},
    {"perst", Perst}, {"mps-over", MpsOver}, {"malformed", Malformed}, {"overflow", Overflow},
};

static void Cases(pcieModelClass *pcie, const char *list)
{
    std::string s(list);
    for (size_t at = 0; at <= s.size();)
    {
        size_t      end  = s.find(',', at);
        std::string name = s.substr(at, (end == std::string::npos ? s.size() : end) - at);
        at               = (end == std::string::npos) ? s.size() + 1 : end + 1;
        bool        hit  = false;
        for (const auto &c : cases)
        {
            if (name == c.name)
            {
                VPrint("===> RC model: CASE %s\n", c.name);
                c.fn(pcie);
                hit = true;
            }
        }
        if (!hit)
        {
            VPrint("**** ERROR: RC model: CASE \"%s\": no such testcase in this build (3.sw/a7rc/README.md, Testcases)\n", name.c_str());
            errors++;
        }
    }
}
#endif

//-------------------------------------------------------------
// VUserMain2()
//-------------------------------------------------------------

extern "C" void VUserMain2(int node)
{
    rc_node = node;

    VProc*          vp2  = new VProc(node);
    pcieModelClass* pcie = new pcieModelClass(node);

    pcie->initialisePcie(VUserInput_2, NULL);
    ChkInit(node);    // every TLP and DLLP checked against the spec (a7rc_check.cpp)
    VPrint("===> RC model: %s\n", A7RC_LITERAL ? "literal (A7RC=1): only what the lab RC sends"
                                               : "tester: the lab RC's sequence, then stimulus beyond it");

    const char *seed_env = getenv("A7RC_SEED");
    uint32_t    seed     = seed_env ? strtoul(seed_env, NULL, 10) : 1;
    rng.seed(seed);
    VPrint("===> RC model: seed %u (make SEED=N)\n", seed);

#if !A7RC_LITERAL
    // Mix()'s length: sustained load, as on hardware (make MIX=N; default
    // MIX_COUNT). Printed only when changed, so default runs log as before
    const char *mix_env = getenv("A7RC_MIX");
    mix_count           = mix_env ? (int)strtol(mix_env, NULL, 10) : MIX_COUNT;
    if (mix_count < 0)
    {
        mix_count = 0;
    }
    if (mix_count != MIX_COUNT)
    {
        VPrint("===> RC model: %d mix requests (make MIX=N)\n", mix_count);
    }
    const char *soak_env = getenv("A7RC_SOAK");
    soak_count           = soak_env ? (int)strtol(soak_env, NULL, 10) : 0;
    if (soak_count < 0)
    {
        soak_count = 0;
    }
    if (soak_count)
    {
        VPrint("===> RC model: soak of %d reads (make SOAK=N)\n", soak_count);
    }

    const char *stream_env = getenv("A7RC_STREAM");
    stream_us              = (stream_env && *stream_env) ? (int)strtol(stream_env, NULL, 10) : STREAM_US;

    // The host behind the RC (Stream()'s CPU lines): a profile, then each
    // setting on its own. Printed only when not the ideal host
    const char *host_env = getenv("A7RC_HOST");
    if (host_env && *host_env)
    {
        bool found = false;
        for (const HostProfile &p : host_profiles)
        {
            if (!strcmp(host_env, p.name))
            {
                host  = p;
                found = true;
            }
        }
        if (!found)
        {
            VPrint("**** ERROR: RC model: A7RC_HOST=%s (make RC_HOST): no such host profile\n", host_env);
            errors++;
        }
    }
    auto host_int = [](const char *var, int &val, const int min) {
        const char *env = getenv(var);
        if (env && *env)
        {
            val = (int)strtol(env, NULL, 10);
            val = (val < min) ? min : val;
        }
    };
    host_int("A7RC_HOST_RD_NS", host.rd_ns, 0);
    host_int("A7RC_HOST_RD_INFLIGHT", host.rd_inflight, 1);
    host_int("A7RC_HOST_WR_NS", host.wr_ns, 0);
    host.rd_inflight = (host.rd_inflight > MIX_MAX_OUT) ? MIX_MAX_OUT : host.rd_inflight;
    if (host.rd_ns || host.rd_inflight > 1 || host.wr_ns)
    {
        VPrint("===> RC model: host %s: CPU reads +%d ns, %d in flight; CPU writes at least %d ns apart\n",
               (host_env && *host_env) ? host_env : "none", host.rd_ns, host.rd_inflight, host.wr_ns);
    }

    const char *mps_env = getenv("A7RC_MPS");
    a7rc_mps_want       = (mps_env && *mps_env) ? strtoul(mps_env, NULL, 10) : (seed & 1) ? 256 : 128;
    if (a7rc_mps_want != 128 && a7rc_mps_want != 256)
    {
        VPrint("**** ERROR: RC model: make MPS=%u: 128 or 256\n", a7rc_mps_want);
        errors++;
        a7rc_mps_want = 128;
    }

    // Burst()'s length (make BURST=N; 0 skips it)
    const char *burst_env = getenv("A7RC_BURST");
    burst_count           = burst_env ? (int)strtol(burst_env, NULL, 10) : BURST_COUNT;
    if (burst_count != BURST_COUNT)
    {
        VPrint("===> RC model: %d posted writes in the burst (make BURST=N)\n", burst_count);
    }
    const char *rounds_env = getenv("A7RC_BURST_ROUNDS");
    burst_rounds           = rounds_env ? (int)strtol(rounds_env, NULL, 10) : 1;
    burst_rounds           = (burst_rounds < 1) ? 1 : burst_rounds;
    if (burst_rounds != 1)
    {
        VPrint("===> RC model: %d rounds of the burst (make BURST_ROUNDS=R)\n", burst_rounds);
    }
#endif

    // Electrically idle until Detect is done, as the Artix-7 RC; a PIPE link,
    // as the endpoint (VUserMain1.cpp), or the serial line (make IFACE=serial)
    vp2->write(LINK_STATE, 0xffff);
#ifndef SIM_SERIAL
    pcie->configurePcie(CONFIG_DISABLE_8B10B);
#ifndef A7RC_PIPE_SCRAMBLE
    pcie->configurePcie(CONFIG_DISABLE_SCRAMBLING);
#endif
#endif

    // The Artix-7 RC profile
    SetLinkProfile(LTSSM_PROFILE_ARTIX7_RC, node);
    pcie->configurePcie(CONFIG_LTSSM_POLL_ACTIVE_TX_COUNT, A7RC_POLL_ACTIVE_TS1);
    pcie->configurePcie(CONFIG_LTSSM_N_FTS,                A7RC_N_FTS);
    pcie->configurePcie(CONFIG_LTSSM_TS_CTL,               A7RC_TS_CTL);
    pcie->configurePcie(CONFIG_ENABLE_SKIPS,               A7RC_SKP_INTERVAL);
    pcie->configurePcie(CONFIG_ENABLE_ACK,                 A7RC_ACK_TICKS);
    pcie->configurePcie(CONFIG_POST_HDR_CR,                A7RC_P_HDR_CR);
    pcie->configurePcie(CONFIG_POST_DATA_CR,               A7RC_P_DATA_CR);
    pcie->configurePcie(CONFIG_NONPOST_HDR_CR,             A7RC_NP_HDR_CR);
    pcie->configurePcie(CONFIG_NONPOST_DATA_CR,            A7RC_NP_DATA_CR);

    pcie->pcieSeed(node);
#if !A7RC_LITERAL && !defined(HM_PROBE)
    // The tester: TS counts and idle times varied within the spec, from the seed
    pcie->pcieSeed(seed * 2654435761u + node);
    SetLtssmVary(A7RC_VARY, node);
#endif

    // Lane reversal: the Artix-7 RC does not reverse its lanes; a reversed x4
    // link forms only with an endpoint that does (make SIM_LANE_REVERSE=1). The
    // tester may (make SIM_LANE_REV=rc or both)
    SetLaneReversal(LANE_REV_RC && !A7RC_LITERAL, node);

    unsigned lanes;
    vp2->read(LANESADDR, &lanes);   // the wrapper's Lanes: make LANES (openPCIE: SIM_LANES)
    if (lanes == 4)
    {
        a7rc_x4        = true;
        a7rc_ack_ticks = A7RC_ACK_TICKS_X4;
        pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    }

    // The RC's Ack delay, in symbol times (make ACK=N, A7RC_ACK_TICKS): a
    // slower host than the Artix-7 RC, up to past the Ack latency limit; the
    // endpoint must cope, by its replay timer where Acks come too late
    const char *ack_env = getenv("A7RC_ACK_TICKS");
    if (ack_env && strtol(ack_env, NULL, 10) > 0)
    {
        a7rc_ack_ticks = (int)strtol(ack_env, NULL, 10);
        pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
        VPrint("===> RC model: Acks %d symbol times after a TLP (make ACK=N)\n", a7rc_ack_ticks);
    }

    do
    {
        pcie->sendOs(IDL);
    }
    while (InReset(vp2));

    // Start-up offset: the RC stays electrically idle a while before it
    // trains, so the endpoint waits in Detect, as when a host rescans a card
    // already up. By seed (make SEED=N): 0 to START_MAX_US, none for seed 1,
    // from a hash of the seed, so the stimulus after it is the seed's as
    // before; make START_US=N (A7RC_START_US) sets it
    {
        const char *start_env = getenv("A7RC_START_US");
        uint32_t    start_us  = (seed == 1) ? 0 : ((seed * 2654435761u) >> 16) % (START_MAX_US + 1);
        if (start_env && *start_env)
        {
            start_us = strtoul(start_env, NULL, 10);
        }
        if (start_us)
        {
            VPrint("===> RC model: electrically idle %u us before it trains (make SEED=N, START_US=N)\n", start_us);
            pcie->sendIdle(start_us * 250);     // symbol times at 2.5 GT/s
        }
    }

    // Train the link, x1 or x4 at Gen1, advertising the rates up to make
    // SIM_RC_GEN (RC_GEN), then bring up flow control a little later, as the
    // Artix-7 RC does
    InitLinkGen(lanes, (RC_GEN == 2) ? TS_DATA_RATE_GEN2 : TS_DATA_RATE_GEN1, node);
    l0_ns = GetLinkTimeNs(node);
    LinkIdle(A7RC_CFG_IDLE_TICKS, node);
    pcie->sendOs(SKP);    // in Configuration.Idle, 280 ns after the last TS2 starts, as the Artix-7 RC
    LinkIdle(A7RC_INITFC_TICKS, node);
#if !A7RC_LITERAL
    // The tester's InitFC1/InitFC2 credits (3.3.1, 2.6.1), by seed or make
    // INITFC=N (A7RC_INITFC): 0 the lab RC's (seed 1 and every seed but those
    // below), 1 infinite Posted and Non-Posted credits (0, as a Root Port may),
    // 2 the least a Root Port may give: 1 header each, 256 bytes of posted data
    // (its Max_Payload_Size), 1 non-posted data credit. The endpoint must take
    // them, and keep to them (FC.EP-CREDITS)
    {
        const char *fc_env = getenv("A7RC_INITFC");
        int         fcv    = (fc_env && *fc_env) ? atoi(fc_env) : (seed % 4 == 2) ? 2 : (seed % 4 == 3) ? 1 : 0;
        if (fcv == 1 || fcv == 2)
        {
            pcie->configurePcie(CONFIG_POST_HDR_CR,     fcv == 1 ? 0 : 1);
            pcie->configurePcie(CONFIG_POST_DATA_CR,    fcv == 1 ? 0 : 16);
            pcie->configurePcie(CONFIG_NONPOST_HDR_CR,  fcv == 1 ? 0 : 1);
            pcie->configurePcie(CONFIG_NONPOST_DATA_CR, fcv == 1 ? 0 : 1);
            VPrint("===> RC model: InitFC credits %s (make SEED=N, INITFC=N)\n",
                   fcv == 1 ? "infinite, Posted and Non-Posted" : "the least: 1 header each, 16 posted and 1 non-posted data");
        }
    }
#endif
    pcie->initFc();

#if RC_GEN == 2
    // Then, when the endpoint advertised Gen2 too, change the link to Gen2
    // (Recovery with the speed change bit) right after InitFC2, as the
    // Artix-7 RC does: 1.95 us after L0. A Gen1 endpoint stays at Gen1
    if ((pcie->getTS(0).datarate & TS_DATA_RATE_GEN2) == TS_DATA_RATE_GEN2)
    {
        ChangeLinkSpeed(2, node);
        LinkIdle(1, node);
        Check("link speed", GetLinkSpeed(node), 2);
    }
#endif

    // ---- The firmware ----
    uint32_t result;

    try
    {
        result = Firmware(pcie);
    }
    catch (const Halt &h)
    {
        result = h.marker;
    }
    stim[S_FW] = tx_tag;

#if !A7RC_LITERAL
    if (result == RESULT_PASS)
    {
        tester_on = true;
        const char *one = getenv("A7RC_CASE");   // make CASE=<name>: that testcase only
        try
        {
            CfgSweep(pcie);
            SetMps(pcie);                    // make MPS=N
            if (one && *one)
            {
                Cases(pcie, one);
                throw Done();
            }
            Stress(pcie, FW_WINDOW_BASE);    // BAR0, as Firmware() checked
            Mix(pcie);
            Soak(pcie);                      // make SOAK=N; off by default
            SlowAcks(pcie);
            Burst(pcie);
            Stream(pcie);
            ByteEnables(pcie);               // zero-length and non-contiguous Byte Enables
#ifndef HM_PROBE                         // make HM_PROBE=1 RC=model: the endpoint puts the faults
            Noise(pcie);                     // make NOISE=US; off by default; before the faults, the error Messages off
            Unsupported(pcie);
            Messages(pcie);
            UrState(pcie);
            Odd(pcie);
            Faults(pcie);
            MpsOver(pcie);                   // Max_Payload_Size above Supported (full)
#ifndef A7RC_NO_DMA                      // another project's endpoint without DMA
            Dma(pcie);
#endif
            CplRx(pcie);                     // only with an endpoint that reads on EP_CPL_KICK (ep_dma.h)
            CplUnexp(pcie);                  // an Unexpected Completion, the endpoint having read nothing
            CplTimeout(pcie);                // ... and on EP_CTO_KICK
#ifndef EP_LITEPCIE_CSR                  // LitePCIe's DMA: in LitePcie()
            CplPass(pcie);                   // ... and writes on EP_PASS_KICK: reads behind its writes (D2a)
#endif
            Mrrs(pcie);                      // Max_Read_Request_Size 128, 256; Device Control written
#ifndef A7RC_NO_MSI                      // another project's endpoint without the MSI doorbell
            Msi(pcie);
#ifndef HM_PROBE                         // the model endpoint's packet monitor is the probe's
            MsiBe(pcie);                     // doorbells with partial Byte Enables
            MsiOff(pcie);                    // MSI and Bus Master Enable cleared, an MSI waiting
#endif
#endif
#ifdef EP_LITEPCIE_CSR                   // an endpoint with LitePCIe's DMA (usercode)
            LitePcie(pcie);
            CsrRd(pcie);                     // its registers read > 1 DW and with partial Byte Enables
            LpShort(pcie);                   // descriptors of 4 bytes
            LpStopRun(pcie);                 // the Writer stopped mid-transfer
#endif
            IdleTimeout(pcie);               // make IDLE_TO=1; off by default
            LockTimeout(pcie);               // make LOCK_TO=1; off by default
            NoSkp(pcie);                     // make NO_SKP=1; off by default
            Speed(pcie);
            Retrain(pcie);
            RetrainBurst(pcie);              // with large TLPs in flight; LitePcie() retrains with the DMA running
#ifdef EP_LINK_COUNTERS                  // an endpoint with our link counters (a7rc_ep.h)
            LinkCounters(pcie);
#endif
            RxFaults(pcie);                  // after the link counters: Receiver Errors of their own
            RxRules(pcie);                   // Device Numbers, reserved bits
            DllpRsvd(pcie);                  // DLLPs of a reserved Type or VC1
            RxL0s(pcie);                     // the RC's Tx_L0s
#ifdef EP_LITEPCIE_CSR
            ReqD3(pcie);                     // D3hot with the DMA running: no request (full)
#endif
            PmL1(pcie);                      // D3hot, L1, D0
            LinkReset(pcie, false);          // Link Disable: LinkUp 0, enumerated again
            LinkReset(pcie, true);           // Hot Reset (make HOT_RESET=0 leaves it out)
            LoopbackStage(pcie);             // the RC as loopback master
            Compliance(pcie);                // make COMPLIANCE=1; off by default
            Perst(pcie);                     // PERST# (make PERST=0 leaves it out)
            Malformed(pcie);                 // late: the credits are not judged after some
            Overflow(pcie);                // last: the credits are not defined after it
#endif
        }
        catch (const Done &)
        {
        }
        catch (const Silent &e)
        {
            VPrint("**** ERROR: RC model: the endpoint answers no more (%s): the tester ends here\n", e.where);
            errors++;
        }
        tester_on = false;
    }
#endif

#ifdef SPEED_TEST
    // make SIM_SPEED_TEST=1: the endpoint took the link to Gen1 and back while
    // the firmware ran (VUserMain1.cpp); a Gen1 RC (SIM_RC_GEN=1) kept it at Gen1
    Check("link speed after the speed test", (gen1_seen << 4) | GetLinkSpeed(node), (RC_GEN == 2) ? 0x12 : 0x11);
#endif

    // Every credit back (FC.RETURN): an UpdateFC at least every 30 us, +50% (2.6.1.2)
    uint64_t end_ns = GetLinkTimeNs(node);
    while (!ChkCreditsReturned() && GetLinkTimeNs(node) < end_ns + 45000)
    {
        LinkIdle(1, node);
    }

    while (ChkErrMsgPending() && GetLinkTimeNs(node) < end_ns + 145000)   // the error Messages owed
    {
        LinkIdle(1, node);
    }

    LinkIdle(a7rc_ack_ticks + 100, node);    // sends the last Ack, takes the endpoint's

    // ---- Result ----
    VPrint("\n===> Stimulus: kind                              count\n");
    for (int k = 0; k < S_NUM; k++)
    {
        VPrint("===>   %-34s %6u\n", stim_name[k], stim[k]);
    }
#ifdef HM_PROBE
    int tester_errors = errors;
#endif
    errors += ChkReport();
#ifdef HM_PROBE
    // make HM_PROBE=1 RC=model: the endpoint's own 4 faults are the checker's only
    // hits, one each (DL.NAK, DL.LCRC, DL.REPLAY for its duplicate, DL.DLLP-CRC)
    bool probe_ok = tester_errors == 0 && errors == 4 && ChkFails("DL.NAK") == 1 && ChkFails("DL.LCRC") == 1 &&
                    ChkFails("DL.REPLAY") == 1 && ChkFails("DL.DLLP-CRC") == 1;
    VPrint("===> HM PROBE: %d checker hits, %s\n", errors,
           probe_ok ? "the endpoint's 4 faults, as expected" : "expected the endpoint's 4 faults only");
    errors = probe_ok ? 0 : errors;
#endif
    VPrint("===> RC model: firmware result 0x%08x\n", result);
    if (errors || result != RESULT_PASS)
    {
        VPrint("\n===> RC MODEL RESULT: FAIL, %d errors\n\n", errors);
    }
    else
    {
        VPrint("\n===> RC MODEL RESULT: PASS\n\n");
    }
    // the report out before the run ends: XSIM may drop what is still buffered
    // (WRAP=x1 lost its last 100 lines, the result among them). Its kernel,
    // xsimk, writes into a pipe, and A7RC=1 lost the report's end there in 2
    // of 3 regressions: printed after the $finish line, then cut. Half a
    // second of wall time for the pipe to drain before $finish
    fflush(stdout);
    usleep(500000);

    // PVH_FATAL ends the run through tb.Fatal's $fatal, so make exits non-zero
    vp2->write((errors || result != RESULT_PASS) ? PVH_FATAL : PVH_FINISH, 0, 0);
}
