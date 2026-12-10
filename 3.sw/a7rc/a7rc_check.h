// SPDX-FileCopyrightText: 2026 Chili.CHIPS
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// Copyright (c) 2026 Chili.CHIPS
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
//   The Artix-7 RC model's checker: every TLP and DLLP on the link, both
//   ways (pcieVHost's packet monitor, SetPktMonitor()), checked against
//   rules of the PCIe Base Specification. Each rule has an ID, a section
//   (PCIe Base 2.1), a profile (lite or full) and counts of checks and
//   violations; ChkReport() prints the table at the end of the run.
//==========================================================================

#ifndef A7RC_CHECK_H
#define A7RC_CHECK_H

// Starts checking the link of the model at 'node'; call after initialisePcie()
void ChkInit(const int node);

// The profile (A7RC_PROFILE, read by ChkInit()): true for lite, what a Linux
// host uses; the full-only rules are not judged then, and the tester skips
// the full-only stages
bool ChkLite(void);

// Max_Payload_Size from now on, 128 or 256 bytes: the RC has set it in the endpoint's Device Control
void ChkMps(const int bytes);

// Prints the rule table; returns the number of violations
int  ChkReport(void);

// For the stimulus: a request with 'tag' still waits for its Completion
bool ChkTagLive(const int tag);
unsigned ChkTagGen(const int tag);   // non-posted requests sent with 'tag' so far

// The next request with 'tag' is an Unsupported Request (TL.UR); a posted one
// was sent (the endpoint must still set UR Detected, CFG.ERR-STATUS)
void ChkExpectUr(const int tag);
void ChkUrPosted(void);
void ChkFault(const int fault);                     // the RC injects FAULT_TX_BAD_LCRC, _DUP, _SEQ_SKIP, _BAD_DISP, _BAD_CODE (pcie.h) or CHK_FAULT_ACK_UNSENT next
int  ChkEpNextSeq(void);                            // the endpoint's next new sequence number, as the RC saw it
void ChkBurst(const int bar);                       // the RC's posted burst to this BAR: measure its throughput (the probe); -1: its writes are out
void ChkIdleTimeout(const uint64_t ns);             // Recovery.Idle without Idle data: the endpoint's TS1s so long after it began (0: none)
#define CHK_FAULT_ACK_UNSENT 0x10000                // the RC Acks a TLP the endpoint never sent (no pcie.h bit)
#define CHK_FAULT_MALFORMED  0x20000                // the RC's next TLP is Malformed: dropped, no Completion, Fatal (TL.MALFORMED)
#define CHK_FAULT_OVERFLOW   0x40000                // the RC's next posted writes ignore the credits (until ChkOverflow())
#define CHK_FAULT_UR_DROP    0x80000                // the RC's next MWr goes with the memory space off: a UR, dropped (TL.UR-STATE)
#define CHK_FAULT_CPL_UNEXP  0x100000               // the RC's next Completion to the endpoint is an Unexpected Completion (TL.CPL-RX)
#define CHK_FAULT_CPL_LOST   0x200000               // an endpoint read the RC never completes: its Completion Timeout may come any time
#define CHK_FAULT_DLLP_RSVD  0x400000               // the RC's DLLPs of a reserved Type or VC1-7, until ChkDllpRsvdRx(): discarded by the endpoint (DL.RSVD-RX)
void ChkOverflow(const unsigned lost);              // ... and that many of them were lost: a Receiver Overflow
void ChkExpectUrState(const int tag);               // the next request with 'tag' is a UR for the memory space off or an AtomicOp (TL.UR-STATE)
void ChkMalformedDropped(const int tag);            // the request with 'tag', Malformed by an optional check (6.2.3.4), got no Completion: dropped
void ChkSkpLen(const int n);                        // the RC sends SKP Ordered Sets of n SKP symbols from now (PL.SKP-RX); 0: the window ends, judged
void ChkTsShort(const bool on);                     // the RC cuts TS short (SetTsShort()): the endpoint's next Recovery judged (PL.TS-SHORT)
void ChkFcResync(void);                             // after the Malformed TLPs, the endpoint's credits all back: judged again from now
void ChkCplEcho(const int k, const bool ok, const unsigned n);   // the endpoint wrote back the data of its read k, as sent or not, n times (TL.CPL-RX)
bool ChkEpPostCredits(unsigned *hdr, unsigned *data);   // the endpoint's InitFC1-P (0: infinite), once seen
unsigned ChkRcPostLeft(void);                       // posted header credits the RC has left for the endpoint now (255: infinite)
void ChkMsiExpect(const uint32_t addr);             // from now, the endpoint writes a marker to 'addr' before each MSI (TL.MSI); 0: no markers
unsigned ChkMsiSeen(void);                          // MSIs seen: writes to the programmed Message Address
bool ChkErrMsgPending(void);                        // an error Message still owed (TL.ERR-MSG)
void ChkEpDma(unsigned *reqs, unsigned *np_left);   // the endpoint's requests seen, and those not yet completed
int  ChkOutstanding(void);                          // requests still waiting for a Completion
unsigned ChkFails(const char *id);   // a rule's violations so far, by its ID
// What the checker saw on the link so far, for an endpoint's own counters
typedef struct
{
    unsigned rc_naks;                           // the RC's Naks
    unsigned ep_naks;                           // the endpoint's
    unsigned ep_timeouts;                       // its replays with no Nak that asked for them
    unsigned recoveries;                        // L0 entered again
} ChkLinkCnt;
ChkLinkCnt ChkLinkCounts(void);
bool ChkCreditsReturned(void);   // the endpoint has returned every credit the RC's TLPs used

// Link down, resets, power states (LinkUp lost: ltssm.c tells the checker itself)
void ChkFnReset(void);                              // the Function reset (D3hot to D0, No_Soft_Reset 0): the next reads show defaults (CFG.RESET)
void ChkFnKeep(void);                               // D3hot to D0, No_Soft_Reset 1: Command and BAR0 as before (CFG.RESET)
void ChkDirected(const int state);                  // the RC directs Hot Reset (5) or Disabled (4) next (PL.HOT-RESET, PL.DISABLED)
void ChkPmMissing(const int l23);                   // no PM_Enter_L1 (0) / PM_Enter_L23 (1) came within 100 us (PM.L1-ENTRY, PM.L23)
void ChkRxL0s(const bool on);                       // the RC goes in and out of L0s from now; false: judged (PL.RX-L0S)
void ChkLoopback(const bool on, const unsigned n);  // on: the RC as loopback master, its Loopback.Entry TS1s with N_FTS n; off: n TS1 sent in Loopback.Active (PL.LOOPBACK)
void ChkCompliance(const bool on);                  // the RC electrically idle from its next LinkUp 0; false: judged (PL.COMPLIANCE)
void ChkRsvdRx(const bool ok, const char *what);    // requests with reserved bits set handled as without (TL.RSVD-RX)
void ChkAckRsvd(void);                              // the RC's Ack with reserved bits set (FAULT_TX_ACK_RSVD): no replay of what it Acked by now (DL.RSVD-RX)
void ChkDllpRsvdRx(const bool ok, const char *what);   // after CHK_FAULT_DLLP_RSVD: no error logged, the link works on, or not (DL.RSVD-RX)
void ChkReqD3(const bool ok, const char *what);     // no request of the endpoint's in D3hot, or one (TL.REQ-D3)
void ChkBeRx(const bool ok, const char *what);      // zero-length and non-contiguous Byte Enables honoured, or not (TL.BE-RX)
void ChkMsi64(const bool got, const uint64_t addr); // an MSI to 'addr', above 4 GB, came after its doorbell, or not (TL.MSI-64)

// The endpoint's Completion Timeout (TL.CPL-TO): ChkCtoArm(true) opens a window
// in which the RC answers none of its non-posted requests, each reported with
// ChkCplLost(); ChkCtoArm(false) closes it and judges. ChkCtoSeen(): the
// timeout's first sign seen; *t0 the first dropped request's time (0: none yet)
void ChkCplLost(const int tag);                     // the RC never completes the endpoint's request with 'tag'
void ChkCtoArm(const bool on);
bool ChkCtoSeen(uint64_t *t0);

void ChkCplPass(const bool ok, const char *what);   // what a read reported written was in memory at its Completion, or not (TL.CPL-PASS)
void ChkPerst(void);
void ChkVolatile(const uint64_t addr, const uint32_t n);   // the endpoint's own register there, not memory: no TL.ORDER                                // the RC asserts PERST# now (PerstLink()): the endpoint judged until its first TS1 (PL.PERST)

// Line noise (PL.NOISE): ChkNoise(true, end) from the noise on, which ends at
// link time 'end' (the link due back in L0 1 ms later); the link rules are
// not judged until ChkNoise(false), once the link is quiet again.
// ChkNoiseResult(): the stage's own verdict (reads completed, LinkUp held)
void ChkNoise(const bool on, const uint64_t end_ns);
void ChkNoiseResult(const bool ok, const char *what);

#endif
