# openPCIE_BFM: requirements coverage

Every Endpoint requirement of the PCI Express Base Specification 2.1 (chapters 2 to 7) against what the [Artix-7 RC model](README.md) checks today (100 rules: 06c1eac's 74, and link down, Hot Reset, Disabled, Loopback, Polling.Compliance, L1, L2/L3 Ready, the receive rules after it, Rx_L0s for an endpoint with L0s; the Completion Timeout, zero-length and non-contiguous Byte Enables, the endpoint's tags, 64-bit MSI, prefetchable BARs; a read Completion behind the endpoint's writes, Device Control at reset, a second PERST#, line noise; UR Detected after every UR, no request in D3hot, Max_Payload_Size above Supported). One row per requirement, or per group of tightly related ones. Section numbers are 2.1's.

- **Binds:** EP Tx (what the endpoint sends), EP Rx (how it handles what it receives), EP Cfg (its configuration registers).
- **Status:** covered; partly (what is missing is said); not covered; n/a (an optional feature the endpoints under test lack, named).
- **Profile:** lite, what a Linux host uses with an endpoint driver; full, the rest ([Profiles: lite and full](README.md#profiles-lite-and-full)). A mixed row names which part is which.
- **How:** the rule (`TL.UR`, ...) and the tester stage or fault. *Active*: the RC stimulates it. *Passive*: the checker judges whatever the endpoint does, so it needs the endpoint to do it.
- The endpoints under test: the pcieVHost endpoint here, openPCIE's, openCologne-PCIE's EP RTL and model. All single-Function, x1 or x4, Gen1 or Gen2, VC0 only, no AER, ARI, ATS, TPH, LTR, Multicast, FLR, IO BAR, MSI-X.

## Summary

| Status | Rows | lite | full | mixed |
|---|---|---|---|---|
| covered | 152 | 119 | 31 | 2 |
| partly | 35 | 27 | 8 | 0 |
| not covered | 25 | 19 | 5 | 1 |
| n/a | 32 | 1 | 30 | 1 |
| all | 244 | 166 | 74 | 4 |

The [ranked gap list](#ranked-gaps) is at the end.

## 2. Transaction Layer

| § | Requirement | Binds | Status | Profile | How |
|---|---|---|---|---|---|
| 2.2 | Reserved TLP header fields sent as 0 | EP Tx | partly | lite | passive: `TL.RSVD` (DW0), `TL.CPL-FIELDS`; reserved bits in later header DWs (Message bytes, Completion byte 6) not checked |
| 2.2 | Reserved fields of received TLPs ignored | EP Rx | covered | lite | active: `RxRules()` (an MWr and an MRd with DW0 byte 1 bits 7, 3, 1 set: the write lands, the read completes with it), `TL.RSVD-RX` |
| 2.2.1 | Only defined Fmt/Type; no TLP Prefix | EP Tx | covered | lite | passive: `TL.FMT-TYPE` |
| 2.2.1, 2.3 | Undefined Fmt/Type received: Malformed | EP Rx | covered | lite | active: `TL.MALFORMED`, `Malformed()` |
| 2.2.2 | Payload not over Max_Payload_Size | EP Tx | covered | lite | passive: `TL.LENGTH`, at MPS 128 and 256 (by seed) |
| 2.2.2 | Payload over Max_Payload_Size received: Malformed (must check) | EP Rx | covered | lite | active: `TL.MALFORMED`, `Faults()`, `Malformed()` |
| 2.2.2 | Length field equals the payload; receiver must check | EP Tx, EP Rx | covered | lite | passive `TL.LENGTH`; active `Malformed()` (one DW more, one less) |
| 2.2.3 | TD without a digest, or a digest without TD: Malformed | EP Rx | covered | lite | active: `Malformed()` (MRd with TD 1, no digest) |
| 2.2.4.1 | 32-bit address format below 4 GB, 64-bit above | EP Tx | covered | lite | passive: `TL.REQ-ADDR` |
| 2.2.4.1 | Full 64-bit address decode for a 64-bit BAR (4 DW headers) | EP Rx | covered | lite | `A7RC_BAR64_HI` places a 64-bit BAR other than BAR0 above 4 GB; requests to it have 4-DW headers (oCP `cpu-rtl-bar-hi`) |
| 2.2.5 | First/Last DW Byte Enables legal for the Length | EP Tx | covered | lite | passive: `TL.REQ-BE` |
| 2.2.5 | Completer writes only enabled bytes | EP Rx | covered | lite | active: `Mix()` (any byte address, 1 byte to MPS), `TL.ORDER` |
| 2.2.5 | Non-contiguous Byte Enables (1 DW, QW-aligned 2 DW) honoured | EP Rx | covered | lite | active: `ByteEnables()` on each BAR (writes of 0101b, 1010b, 1001b; 0110b/0110b and 0101b/1010b in one QW; reads of 1010b and 0110b/0110b), `TL.BE-RX`, `TL.CPL-FIELDS`, `TL.ORDER` |
| 2.2.5, 2.3.1.1 | Zero-length read (1 DW, BE 0000b): one DW Completion, no side effect (flush; every Completer) | EP Rx | covered | lite | active: `ByteEnables()` on each BAR: a CplD of one DW, Byte Count 1 (`TL.CPL-FIELDS`), the bytes unchanged (`TL.BE-RX`) |
| 2.2.5 | Zero-length write: no effect | EP Rx | covered | lite | active: `ByteEnables()` on each BAR, read back; `TL.BE-RX`, `TL.ORDER` |
| 2.2.6.2 | Tag unique among the endpoint's outstanding requests | EP Tx | covered | lite | passive: `TL.REQ-TAG` (outstanding until the RC's last Completion; one the RC never completes, 50 us); stimulated by `Dma()`, `CplRx()`, `LitePcie()` |
| 2.2.6.2 | Tags 0-31 only, unless Extended Tag Field Enable | EP Tx | covered | lite | passive: `TL.REQ-TAG` (Device Control bit 8 as written or read) |
| 2.2.6.2 | Requester ID: captured bus and device, function 0 (no Phantom Functions) | EP Tx | covered | lite | passive: `TL.REQ-ID` |
| 2.2.6.2, 2.2.9 | Bus/device captured from every Type 0 Configuration Write | EP Rx | covered | lite | active: `RxRules()` (a Type 0 Configuration Write to device 5, a read and a memory read after it, then device 0 again); `TL.CPL-ID`, `TL.REQ-ID`, `CFG.DEV-NUM` |
| 2.2.6.3-2.2.6.5 | Relaxed Ordering / No Snoop only when enabled in Device Control; 0 on MSI, Messages, Configuration and I/O | EP Tx | not covered | lite | Attr bits not checked |
| 2.2.6.4 | IDO only when enabled | EP Tx | covered | lite | passive: `TL.RSVD` |
| 2.2.6.6, 2.5 | Without a VC Capability: requests on TC0 only | EP Tx | not covered | lite | TC of the endpoint's requests not checked |
| 2.2.6.6, 2.5 | Requests on TC1-7 accepted, completed with the same TC | EP Rx | covered | full | active: `Odd()`, `TL.CPL-TC-ATTR` |
| 2.2.7 | No request crosses 4 KB | EP Tx | covered | lite | passive: `TL.REQ-4KB` |
| 2.2.7 | AT 00b | EP Tx | covered | lite | passive: `TL.RSVD` |
| 2.2.7 | I/O and Configuration Requests: TC0, Attr 0, Length 1 (optional Malformed check) | EP Rx | covered | full | active: `Malformed()` (CfgRd with TC 1: completed or dropped) |
| 2.2.7, 6.15.2 | AtomicOp to a Completer without support: UR | EP Rx | covered | full | active: `UrState()`, `TL.UR-STATE` |
| 2.2.7.1 | TH 0 (no TPH) | EP Tx | covered | lite | passive: `TL.RSVD` |
| 2.2.8 | Message routing as defined for its code | EP Tx | partly | lite | passive: `TL.FMT-TYPE` (routing values); code against routing only for PME_TO_Ack |
| 2.2.8.1 | INTx: Msg without data, TC0, Assert/Deassert in pairs, Deassert when Interrupt Disable is set | EP Tx | not covered | full | no endpoint under test uses INTx; an INTx Message is judged by `TL.FMT-TYPE` only |
| 2.2.8.2, 2.2.8.3 | PM and Error Messages received with TC other than 0: Malformed (must check) | EP Rx | covered | full | active: `Malformed()` (PME_Turn_Off on TC 1, ERR_NONFATAL on TC 3); `TL.MALFORMED` (a PME_TO_Ack for it shows it taken), `CFG.ERR-STATUS`, `TL.ERR-MSG` |
| 2.2.8.2, 5.3.3.3 | PM Messages sent on TC0 without data | EP Tx | partly | full | passive: `TL.PME-ACK` (routing); TC not checked |
| 2.2.8.2, 5.3.2 | PME_Turn_Off answered with PME_TO_Ack | EP Rx | covered | full | active: `Messages()`, `TL.PME-ACK` |
| 2.2.8.3 | ERR_COR/NONFATAL/FATAL: Msg, TC0, to the Root Complex | EP Tx | partly | full | passive: `TL.FMT-TYPE`, `TL.REQ-ID`, `TL.ERR-MSG`; TC not checked |
| 2.2.8.4, 6.5.7 | Unlock received by a PCI Express Endpoint: ignored | EP Rx | covered | full | active: `Messages()` |
| 2.2.8.5 | Set_Slot_Power_Limit captured in Device Capabilities | EP Rx | covered | full | active: `Messages()`, `CFG.SLOT-PWR` |
| 2.2.8.6 | Vendor_Defined Type 0: UR; Type 1: dropped silently | EP Rx | covered | full | active: `Unsupported()`, `TL.UR`, `CFG.ERR-STATUS` |
| 2.2.8.7 | Ignored Messages ignored | EP Rx | covered | full | active: `Messages()` (Attention_Indicator_On, Attention_Button_Pressed) |
| 2.2.8.8 | LTR Message | EP Tx | n/a | full | no LTR |
| 2.2.9 | Completion: Completer ID, status, BCM 0, Byte Count, Lower Address, TC/Attr, Requester ID and Tag | EP Tx | covered | lite | passive: `TL.CPL-ID`, `TL.CPL-STATUS`, `TL.CPL-FIELDS`, `TL.CPL-TC-ATTR`, `TL.CPL-MATCH` |
| 2.2.9 | Completer ID 0 before the first Configuration Write | EP Tx | partly | lite | `TL.CPL-ID` passes anything before the capture |
| 2.2.10 | TLP Prefixes (sent or received) | EP Tx, EP Rx | n/a | full | no End-End TLP Prefix support; a sent Prefix fails `TL.FMT-TYPE` |
| 2.3 | Malformed TLP dropped and reported (Fatal) | EP Rx | covered | lite | active: `Malformed()`, `TL.MALFORMED`, `CFG.ERR-STATUS`, `TL.ERR-MSG` |
| 2.3.1 | Unsupported request: UR Completion (non-posted), dropped and logged (posted) | EP Rx | covered | lite | active: `Unsupported()` (I/O, MRdLk, outside the BARs, Type 1 Cfg), `TL.UR` |
| 2.3.1, 7.5.1.1 | Memory requests with Memory Space Enable 0: UR | EP Rx | covered | full | active: `UrState()`, `TL.UR-STATE` |
| 2.3.1 | CRS only after reset, never after a Successful Completion | EP Tx | covered | lite | passive: `TL.CRS`; stimulated only by openPCIE's `SIM_FAULT=crs` |
| 2.3.1 | Completer Abort for a permanent device error | EP Tx | n/a | lite | the endpoints have no such error |
| 2.3.1 | A Posted Request never held more than 10 µs (credits returned in time) | EP Rx | partly | lite | stimulated by `Burst()`, `Stream()`, `Overflow()`; the 10 µs is not measured |
| 2.3.1.1 | I/O and Configuration reads: exactly one Completion | EP Tx | covered | lite | passive: `TL.CPL-MATCH`, `TL.CPL-ALL` |
| 2.3.1.1 | Read Completions split only at RCB, in address order; Byte Count and Lower Address, also for UR/CA | EP Tx | covered | lite | active: `Stream()`, `RetrainBurst()` (512-byte reads); `TL.CPL-FIELDS`, `TL.ORDER` |
| 2.3.2 | Requester: Completion matched by tag; UR/CA ends the request; Unexpected Completion discarded | EP Rx | covered | lite | active: `CplRx()`, `TL.CPL-RX`; `CplUnexp()` (a CplD with nothing read: no answer, `TL.CPL-MATCH`) |
| 2.4.1 | Posted must not pass posted (MSI behind its data) | EP Tx | covered | lite | active: `Msi()` markers, `LitePcie()` IRQs, `TL.MSI` |
| 2.4.1 | Read Completion must not pass the endpoint's earlier posted write (D2a) | EP Tx | covered | lite | active: `CplPass()` (ep_dma.h's writes, each counted in BAR0; the RC's UpdateFCs held 10 µs, the count read all along), `LitePcie()` Prog mode (the Writer's loop status read all along, the UpdateFCs held); `TL.CPL-PASS`: what a Completion counts is in memory as it arrives |
| 2.4.1 | Posted requests must be able to pass blocked non-posted ones (A3, A4: no deadlock) | EP Rx | partly | lite | `Dma()` holds the RC's UpdateFCs, but sends no requests meanwhile |
| 2.4.1 | Read returns data of earlier writes (Producer/Consumer) | EP Rx | covered | lite | active: `Mix()`, `Burst()`, `Stream()`, `TL.ORDER` |
| 2.4.1 | Completions of one request stay in order (D5b) | EP Tx | covered | lite | passive: `TL.CPL-FIELDS`, `TL.ORDER` |
| 2.5, 2.5.3 | TC0/VC0 supported | EP Rx, EP Tx | covered | lite | every run |
| 2.5.1-2.5.3, 6.3 | More than VC0, TC/VC mapping, VC arbitration | all | n/a | full | VC0 only |
| 2.6.1, 3.3 | Flow control initialised by hardware on VC0 | EP Tx | covered | lite | passive: `FC.INIT-ORDER`, `FC.INIT-SAME` |
| 2.6.1 | Initial credits at least the minimum; infinite Completion credits for an Endpoint | EP Tx | covered | lite | passive: `FC.INIT-MIN`, `FC.CPL-INF` |
| 2.6.1 | UpdateFC of an infinite type carries 0 | EP Tx | covered | lite | passive: `FC.INFINITE` |
| 2.6.1 | At most 127 header / 2047 data credits ahead | EP Tx | covered | lite | passive: `FC.RANGE` |
| 2.6.1 | No TLP before FC_INIT2 is left | EP Tx | covered | lite | passive: `FC.TLP-EARLY` |
| 2.6.1 | Flow Control Protocol Error check | EP Rx | n/a | full | optional; the RC never violates its credits but in `Overflow()` |
| 2.6.1.1 | Transmitter gated by the RC's credits, modulo counters | EP Tx | covered | lite | active: InitFC variants (least, infinite), `HoldFc()` in `Dma()`, `Msi()`; `FC.EP-CREDITS` |
| 2.6.1.2 | Credit limits never move back; InitFC2 = InitFC1 | EP Tx | covered | lite | passive: `FC.FORWARD`, `FC.INIT-SAME` |
| 2.6.1.2 | UpdateFC at least every 30 µs (+50%) | EP Tx | covered | lite | passive: `FC.UPDATE-PERIOD` |
| 2.6.1.2 | UpdateFC as soon as credits free up when fewer than Max_Payload_Size (data) or none (header) are left | EP Tx | partly | lite | `FC.RETURN` at the end of the run only; the delay is not judged |
| 2.6.1.2 | Receiver Overflow check (optional): Fatal | EP Rx | covered | full | active: `Overflow()`; `A7RC_NO_OVERFLOW_CHECK` for one without |
| 2.6.1.2 | Flow control update timeout (200 µs, retrain) | EP Rx | n/a | full | optional |
| 2.7.1 | No ECRC generated without AER enabling it | EP Tx | covered | full | passive: `TL.ECRC` |
| 2.7.1 | A request with ECRC (good or bad) processed as usual without AER | EP Rx | covered | full | active: `Odd()`, `Faults()` |
| 2.7.2.2 | EP bit only on TLPs with data | EP Tx | covered | lite | passive: `TL.POISON` |
| 2.7.2.2 | Poisoned Configuration Write: dropped, UR | EP Rx | covered | full | active: `Odd()` (Interrupt Line unchanged), `TL.UR` |
| 2.7.2.2 | Poisoned write to a control register: UR (dropped); reported | EP Rx | covered | full | active: `Odd()`, `CFG.ERR-STATUS` |
| 2.7.2.2 | Poisoned AtomicOp: UR, target unchanged | EP Rx | n/a | full | no AtomicOp Completer |
| 2.8 | Requester implements Completion Timeout (50 µs to 50 ms by default); reported | EP Tx | covered | lite | active: `CplTimeout()` (ep_dma.h), `LitePcie()` with `CPL_TO=1` (the Reader's reads): the RC answers none; `TL.CPL-TO`: its first sign (Device Status Non-Fatal, polled; ERR_NONFATAL; the request sent again) 50 µs to 50 ms after the request, Non-Fatal; then the endpoint works on |
| 2.9.1 | DL_Down (an Upstream Port): handled as a reset, registers to defaults, TLPs being processed discarded | EP Rx | covered | lite | active: `LinkReset()` (Link Disable, Hot Reset), `Messages()` (L2/L3 Ready, then power back), `LoopbackStage()`; `DL.DOWN`, `CFG.RESET` |
| 2.9.2 | DL_Up: received TLPs accepted | EP Rx | covered | lite | every run |

## 3. Data Link Layer

| § | Requirement | Binds | Status | Profile | How |
|---|---|---|---|---|---|
| 3.2.1 | DL_Inactive, DL_Init, DL_Active from Physical LinkUp | EP Tx | covered | lite | passive: `FC.INIT-ORDER`, `FC.TLP-EARLY` |
| 3.2.1 | LinkUp lost: back to DL_Inactive, retry buffer and sequence numbers reset | EP Rx | covered | lite | active: `LinkReset()`, with Completions in the endpoint's retry buffer (the RC's Acks held); `DL.DOWN` (its first TLP sequence number 0, nothing from before), `FC.INIT-ORDER`, `FC.TLP-EARLY` |
| 3.3.1 | InitFC1 then InitFC2, P, NP, Cpl in order | EP Tx | covered | lite | passive: `FC.INIT-ORDER` |
| 3.3.1 | InitFC sets repeated at least every 34 µs until done | EP Tx | partly | lite | order checked, the period not |
| 3.3.1 | FC_INIT1 left on all three InitFC1 or InitFC2 types; FC_INIT2 left on InitFC2, UpdateFC or a TLP | EP Rx | partly | lite | active: InitFC variants; FC_INIT2 ended by a TLP or UpdateFC alone is never sent |
| 3.4.1 | DLLP: defined type, CRC, reserved fields 0 | EP Tx | covered | lite | passive: `DL.DLLP-TYPE`, `DL.DLLP-CRC`, `DL.DLLP-RSVD` |
| 3.4.1 | Reserved DLLP fields ignored on receipt | EP Rx | partly | lite | active: `RxRules()` (an Ack with reserved bits set: what it Acks not sent again), `DL.RSVD-RX`; a Nak or UpdateFC with reserved bits never sent |
| 3.4.1, 3.5.2.2 | Bad DLLP CRC: dropped, Correctable | EP Rx | covered | lite | active: `Faults()`, `CFG.ERR-STATUS` |
| 3.5.2.1 | Sequence numbers from 0, one up per TLP, mod 4096 | EP Tx | covered | lite | passive: `DL.SEQ` (the wrap with `make SOAK=N` only) |
| 3.5.2.1 | Stop taking TLPs at 2048 unacknowledged | EP Tx | not covered | lite | never reached |
| 3.5.2.1 | LCRC; nullified TLP with EDB and inverted LCRC | EP Tx | covered | lite | passive: `DL.LCRC` |
| 3.5.2.1 | REPLAY_TIMER: start, restart on forward progress only, hold in Recovery; limit Tables 3-4 to 3-6 | EP Tx | covered | lite | active: `SlowAcks()`, `Faults()` (Acks held); `DL.REPLAY` |
| 3.5.2.1 | Replay from the oldest unacknowledged TLP, in order, before new TLPs; a started TLP completed | EP Tx | covered | lite | active: `Faults()` (Nak); `DL.REPLAY-ORDER`, `PL.FRAMING` |
| 3.5.2.1 | REPLAY_NUM rollover: retrain, then replay; Correctable | EP Tx | covered | lite | active: `Faults()`; `DL.REPLAY-NUM`, `CFG.ERR-STATUS` |
| 3.5.2.1 | DLLP priority: Ack/Nak and FC in time under TLP load | EP Tx | covered | lite | passive: `DL.ACK-LAT`, `FC.UPDATE-PERIOD` |
| 3.5.2.2 | Ack/Nak: purge acknowledged TLPs; Nak replays | EP Rx | covered | lite | active: `Faults()`; `DL.REPLAY` |
| 3.5.2.2 | Ack/Nak naming an unsent TLP: Data Link Protocol Error (Fatal) | EP Rx | covered | lite | active: `Faults()`; `CFG.ERR-STATUS`, `TL.ERR-MSG` |
| 3.5.2.2, Table 3-1 | A DLLP of a reserved Type, or of a VC not supported (VC1-7): discarded without further action | EP Rx | covered | lite | active: `DllpRsvd()` (01h, 11h, 31h, UpdateFC-P/NP/Cpl of VC1); `DL.RSVD-RX`, `CFG.ERR-STATUS` |
| 3.5.3.1 | Bad LCRC or Receiver Error: dropped, Nak with the last good sequence number, Bad TLP | EP Rx | covered | lite | active: `Faults()`, serial disparity/code errors; `DL.BAD-TLP` |
| 3.5.3.1 | Nullified TLP: dropped, no Nak | EP Rx | covered | lite | active: `Faults()` |
| 3.5.3.1 | Sequence number ahead: Nak; duplicate: Ack, dropped | EP Rx | covered | lite | active: `Faults()`; `DL.NAK`, `DL.DUPLICATE` |
| 3.5.3.1 | Ack within the Ack latency limit (Table 3-7) | EP Tx | covered | lite | passive: `DL.ACK-LAT`; `make ACK=N` |
| 3.5.3.1 | No Nak for a good TLP | EP Tx | covered | lite | passive: `DL.NAK` |

## 4.2 Physical Layer, logical sub-block

| § | Requirement | Binds | Status | Profile | How |
|---|---|---|---|---|---|
| 4.2.1 | 8b/10b encoding and running disparity | EP Tx | partly | lite | on the serial line only, implicit (pcieVHost decodes); no rule counts the endpoint's code errors |
| 4.2.1.2, 4.2.4.6 | Disparity or code error received: Receiver Error | EP Rx | covered | lite | active, serial: `Faults()`; `DL.BAD-TLP` |
| 4.2.2 | Framing: STP/SDP/END/EDB, no K symbol in a packet, DLLP 8 symbols, Logical Idle 00h | EP Tx | covered | lite | passive: `PL.FRAMING` (x1) |
| 4.2.2 | Framing at x2 and wider (STP lanes, PAD after END) | EP Tx | not covered | lite | the checker sees lane 0 (planned item 5) |
| 4.2.2 | Framing errors received: Receiver Error; Logical Idle ignored | EP Rx | partly | lite | active: `RxFaults()`, `PL.FRAMING-RX` (END sent as PAD); other framing errors not sent |
| 4.2.3 | Scrambling, Disable Scrambling honoured | EP Tx, EP Rx | covered | lite | implicit: serial line and `A7RC_PIPE_SCRAMBLE` (scrambled), PIPE runs (disabled) |
| 4.2.4.1 | TS1/TS2: Link/Lane numbers, Data Rate, Training Control, reserved bits | EP Tx | covered | lite | passive: `PL.TS-FIELDS` |
| 4.2.4.1 | TS identifiers (D10.2 / D5.2) and Selectable De-emphasis | EP Tx | not covered | lite | symbols 6-15 and symbol 4 bit 6 not checked |
| 4.2.4.1 | 5.0 GT/s implies 2.5 GT/s; all rates advertised in Polling and Configuration | EP Tx | covered | lite | passive: `PL.TS-FIELDS` |
| 4.2.4.1, 4.2.6.9-4.2.6.11 | Hot Reset, Disable Link, Loopback bits received: acted on | EP Rx | covered | lite: Hot Reset; full: Disable, Loopback | active: `LinkReset()`, `LoopbackStage()` (from Recovery.Idle); `PL.HOT-RESET`, `PL.DISABLED`, `PL.LOOPBACK` |
| 4.2.4.2 | EIOS before electrical idle: 1 at 2.5, 2 at 5.0 GT/s; idle at least the minimum | EP Tx | covered | lite | passive: `PL.EIOS` (Recovery), `PM.L1-SEQ` (L1, L2/L3 Ready: after the RC's PM_Request_Ack), `PL.DISABLED` (Disabled) |
| 4.2.4.2 | EIEOS after every 32 TS1/TS2 at 5.0 GT/s | EP Tx | not covered | lite | planned item 6 |
| 4.2.4.3 | Electrical idle inferred (no SKP/FC in 128 µs in L0) | EP Rx | partly | full | active: `NoSkp()` (Recovery accepted, not required) |
| 4.2.4.4 | Lane polarity inversion on every receiver lane | EP Rx | covered | lite | active: openPCIE `SIM_POLARITY=1` (all lanes together) |
| 4.2.4.5 | N_FTS advertised; FTS sent on L0s exit | EP Tx | n/a | full | beyond a minimal endpoint (project decision: no L0s/ASPM, the resources kept for the application) |
| 4.2.4.6 | Errors outside L0 do not move the LTSSM | EP Rx | partly | lite | active: `RxFaults()` (TS cut short, `PL.TS-SHORT`); no symbol errors in training |
| 4.2.4.6, 3.5.2.1 | Link errors in L0 (lost symbol lock): recovered through Recovery, LinkUp held; the partner's REPLAY_NUM rollover followed | EP Rx | covered | lite | active: `Noise()` (`make NOISE=US`: random symbols towards the endpoint, then the RC, reads outstanding); `PL.NOISE` |
| 4.2.4.7.1, 6.6.1 | Fundamental Reset: Detect, 2.5 GT/s, registers to defaults | EP Rx | covered | lite | active: `Perst()` (PERST# 100 µs after traffic, the RC's `PerstN`; `make PERST=0` leaves it out); `PL.PERST` (silent in it, then a TS1 of Polling at 2.5 GT/s first), `DL.DOWN`, `CFG.RESET`, `CFG.DEV-CTL`; enumerated again |
| 4.2.4.8 | Training starts at 2.5 GT/s; data rate negotiated | EP Tx | covered | lite | passive: `PL.SPEED`, `PL.TS-FIELDS` |
| 4.2.4.9 | Width negotiation; xN Port also forms a x1 Link | EP Rx | partly | lite | openPCIE x4, lane reversal; a lane missing (train down) planned item 5 |
| 4.2.4.10 | Lane-to-lane de-skew in Configuration, Recovery, L0s | EP Rx | not covered | lite | no skew injected (planned item 5) |
| 4.2.6.1 | Detect: Quiet 12 ms or idle exit, receiver detection, then Polling | EP Tx | partly | lite | active: start offset (the endpoint waits in Detect); the 12 ms not timed |
| 4.2.6.2.1 | Polling.Active: at least 1024 TS1, 8 consecutive TS received to leave | EP Tx | covered | lite | passive: `PL.TS-COUNT`, `PL.OS-ONLY` |
| 4.2.6.2.1, 4.2.6.2.2 | No TS received: Polling.Compliance, compliance pattern | EP Tx | covered | full | active: `Compliance()` (`make COMPLIANCE=1`: the RC electrically idle 60 ms after a Hot Reset), `PL.COMPLIANCE` |
| 4.2.6.2.3 | Polling.Configuration: 16 TS2 after one received, 8 received to leave | EP Tx | covered | lite | passive: `PL.TS-COUNT` |
| 4.2.6.3 | Configuration (Upstream Lanes): Link/Lane numbers echoed, 16 TS2 in Complete, Idle data, 8 Idle to L0 | EP Tx | covered | lite | passive: `PL.TS-COUNT`, `PL.TS-FIELDS`, `PL.OS-ONLY`, `PL.L0-ONLY` |
| 4.2.6.3 | Configuration timeouts (24 ms, 2 ms) to Detect | EP Tx | not covered | lite | never stimulated |
| 4.2.6.4.1 | Recovery.RcvrLock: 8 consecutive whole TS to leave; 24 ms timeout to Configuration | EP Rx | covered | lite | active: `RxFaults()` (`PL.TS-SHORT`), `LockTimeout()` |
| 4.2.6.4.1 | Good TLPs received before the first TS in Recovery accepted | EP Rx | partly | lite | `Retrain()`, `RetrainBurst()`; with the endpoint first into Recovery only in `NoSkp()` and REPLAY_NUM rollover |
| 4.2.6.4.1 | Extended Synch set: 1024 TS1 in RcvrLock | EP Tx | not covered | full | Extended Synch never set |
| 4.2.6.4.2, 4.2.6.4.3 | Speed change: speed_change bit, Recovery.Speed, EIOS, idle, rate | EP Tx | covered | lite | active: `Speed()`, `Retrain()`; `PL.SPEED`, `PL.EIOS` |
| 4.2.6.4.2 | Failed speed change: back to 2.5 GT/s | EP Tx | not covered | lite | planned item 6 |
| 4.2.6.4.3 | Recovery.RcvrCfg: 16 TS2 after one received; 48 ms timeout to Detect | EP Tx | partly | lite | passive: `PL.TS-COUNT`; the timeout not stimulated |
| 4.2.6.4.4 | Recovery.Idle: Idle data, 16 after one received; 2 ms timeout to RcvrLock | EP Tx | covered | lite | active: `IdleTimeout()`; `PL.IDLE-TO`, `PL.TS-COUNT` |
| 4.2.6.5 | L0: Recovery on TS1 received; the TLP in progress finished | EP Rx | covered | lite | active: `Retrain()`, `RetrainBurst()`, `LitePcie()` loop; `PL.L0-ONLY`, `PL.FRAMING`, `DL.SEQ` |
| 4.2.6.5 | L0: EIOS received leads to Rx L0s, L1 or L2 | EP Rx | covered | full | active: `PmL1()`, `Messages()` (L1, L2/L3 Ready after the endpoint's own request); `PM.L1-SEQ`; Rx_L0s: n/a, beyond a minimal endpoint (project decision) |
| 4.2.6.6.1, 5.4.1.1.1 | Rx_L0s: the receiver takes the RC's L0s and FTS, even with L0s disabled | EP Rx | n/a | full | beyond a minimal endpoint (project decision: no L0s/ASPM, the resources kept for the application); `RxL0s()` and `PL.RX-L0S` run only for an endpoint that advertises L0s |
| 4.2.6.6.2 | Tx_L0s when enabled: EIOS, idle, N_FTS FTS and SKP on exit | EP Tx | n/a | full | beyond a minimal endpoint (project decision: no L0s/ASPM, the resources kept for the application) |
| 4.2.6.7 | L1: entry, idle, exit through Recovery | EP Tx, EP Rx | covered | full | active: `PmL1()`, `UrState()` (D3hot), the exit for the RC's Configuration Write; `PM.L1-SEQ`, `PL.L1-EXIT` |
| 4.2.6.8 | L2 (aux power) | EP Tx | n/a | full | no aux power |
| 4.2.6.9 | Disabled: EIOS, idle, back to Detect | EP Rx | covered | full | active: `LinkReset()`; `PL.DISABLED` (16 to 32 TS1, EIOS, idle until the RC leaves Disabled) |
| 4.2.6.10 | Loopback slave: echoes symbols, SKP adjust, exit on EIOS | EP Rx | partly | full | active: `LoopbackStage()`, `PL.LOOPBACK` (the RC's numbered TS1s back in order, idle after its EIOS, Detect); Loopback.Active data other than TS1, SKP adjustment and the slave's 2 ms not judged |
| 4.2.6.11 | Hot Reset: TS with Hot Reset, Detect after 2 ms | EP Rx | covered | lite | active: `LinkReset()` (with Completions in the endpoint's retry buffer); `PL.HOT-RESET`, `DL.DOWN`, `CFG.RESET` |
| 4.2.7.1 | SKP every 1180-1538 symbol times, not inside a packet, also in training | EP Tx | covered | lite | passive: `PL.SKP` |
| 4.2.7.1 | SKP on all lanes at once (x2 and wider) | EP Tx | not covered | lite | lane 0 only (planned item 5) |
| 4.2.7.2 | Receive SKP of 1 to 5 SKP symbols; elastic buffer | EP Rx | covered | lite | active: `RxFaults()`; `PL.SKP-RX` |
| 4.2.7.2 | Clock tolerance (±300 ppm each side) | EP Rx | partly | lite | `A7RC_PPM` (openCologne-PCIE common-clock case); no SRIS-like offset at x1 here |
| 4.2.8, 4.2.9 | Compliance and Modified Compliance Pattern | EP Tx | partly | full | `PL.COMPLIANCE`: the compliance pattern (`make COMPLIANCE=1`); the modified one (Enter Compliance) not |

## 5. Power Management

| § | Requirement | Binds | Status | Profile | How |
|---|---|---|---|---|---|
| 5.2, 5.4.1.1 | L0s support required (2.1; optional only after the ASPM Optionality ECN) | EP Tx, EP Rx | n/a | full | beyond a minimal endpoint (project decision: no L0s/ASPM, the resources kept for the application); the ASPM Support field is printed, not judged |
| 5.2, 5.3.2.1 | L1 for PCI-PM (D3hot to L1) required | EP Tx | covered | full | active: `PmL1()`; `PM.L1-ENTRY`, `PM.L1-SEQ` |
| 5.2, 5.3.2.3 | L2/L3 Ready: PM_Enter_L23 after PME_TO_Ack, then electrical idle | EP Tx | covered | full | active: `Messages()`; `PM.L23`, `PM.L1-SEQ`; then power back: `DL.DOWN`, `CFG.RESET` |
| 5.3.1 | D0 and D3hot supported | EP Cfg | covered | lite | active: `UrState()`, `PmL1()`: D3hot and back, with No_Soft_Reset 1 and (the endpoint model here, even seeds) 0 |
| 5.3.1.2, 5.3.1.3 | D1/D2 not supported: a write of them ignored (PCI-PM) | EP Cfg | not covered | full | never written |
| 5.3.1.4.1 | D3hot: Configuration and PME_Turn_Off only, the rest UR | EP Rx | covered | full | active: `UrState()`, `TL.UR-STATE` |
| 5.3.1.4.1 | D1/D2/D3hot: no requests initiated (but PME) | EP Tx | partly | full | active: `ReqD3()`, `TL.REQ-D3`: D3hot with the DMA running, an endpoint with LitePCIe's DMA only (5.3.1.4.1 does not say it of D3hot: our choice); D1 and D2 unsupported by the endpoints under test |
| 5.3.1.4 | D3hot to D0 with No_Soft_Reset 0: internal reset (D0uninitialized) | EP Cfg | covered | lite | active: `PmL1()`; `CFG.RESET` (defaults with No_Soft_Reset 0, Command and BAR0 kept with 1) |
| 5.3.2 | PME_Turn_Off answered in D0 to D3hot | EP Rx | partly | full | `Messages()` in D0 only |
| 5.3.3 | PME: PM_PME only with PME_En; PME_Status sticky RW1C; TC0; resend after 100 ms | EP Tx, EP Cfg | n/a | full | no endpoint under test sets PME_Support (planned item 2 if one does) |
| 5.4.1 | ASPM: support and exit latencies reported; L0s entry within 7 µs idle when enabled | EP Tx, EP Cfg | n/a | full | beyond a minimal endpoint (project decision: no L0s/ASPM, the resources kept for the application) |
| 5.4.1.1.1 | L0s disabled: Tx never enters L0s | EP Tx | covered | lite | passive: `PL.EIOS` (EIOS only in Recovery) |
| 5.4.1.2 | ASPM L1 | EP Tx | n/a | full | optional; not advertised |
| 5.5 | Aux power | EP Cfg | n/a | full | none |
| 5.6 | PM DLLPs: format, reserved 0 | EP Tx | covered | full | passive: `DL.DLLP-TYPE`, `DL.DLLP-RSVD`, on the endpoint's PM_Enter_L1 and PM_Enter_L23 (`PmL1()`, `Messages()`) |

## 6. System architecture (the Endpoint's part)

| § | Requirement | Binds | Status | Profile | How |
|---|---|---|---|---|---|
| 6.1.2, 6.1.3 | INTx emulation: pairs, Interrupt Disable, Interrupt Status | EP Tx, EP Cfg | n/a | full | no endpoint under test uses INTx (Interrupt Pin not checked either) |
| 6.1.4 | A Function that interrupts implements MSI or MSI-X | EP Cfg | covered | lite | passive: `TL.MSI-64` (an Interrupt Pin, an INTx Message or an MSI: an MSI or MSI-X Capability in the chain) |
| 6.1.4 | MSI only with MSI Enable; one DW to the Message Address; Data in 15:0; behind its data | EP Tx | covered | lite | active: `Msi()`, `LitePcie()`, `MsiOff()` (MSI or Bus Master Enable cleared with an MSI waiting: none after, the requests behind it answered); `TL.MSI`, `TL.REQ-BME` |
| 6.1.4 | A PCI Express Endpoint with MSI supports the 64-bit Message Address | EP Cfg | covered | lite | `TL.MSI-64` (64 bit Address Capable; a Legacy Endpoint exempt) |
| 6.1.4 | MSI to a 64-bit Message Address (4 DW header) | EP Tx | covered | lite | active: `Msi()` (one doorbell with the Message Address at 0xF_FFFF_FFFC), `LitePcie()` with its buffers above 4 GB; `TL.MSI-64` (the whole address, 4 DW header, its MSI came), `TL.MSI` |
| 6.1.4 | Multiple Message Enable honoured | EP Tx | partly | lite | `TL.MSI` allows the low bits; the RC never sets more than one message |
| 6.1.4 | MSI-X | EP Tx | n/a | full | none |
| 6.2.2-6.2.7 | Bad TLP, Bad DLLP, Replay Timeout, REPLAY_NUM Rollover: Correctable | EP Rx | covered | lite | active: `Faults()`; `CFG.ERR-STATUS`, `TL.ERR-MSG` |
| 6.2.7 | Receiver Error: Correctable | EP Rx | partly | lite | serial faults Naked (`DL.BAD-TLP`); Correctable not required separately |
| 6.2.7 | Data Link Protocol Error, Malformed TLP, Receiver Overflow: Fatal | EP Rx | covered | lite (Receiver Overflow: full) | active: `Faults()`, `Malformed()`, `Overflow()`; `CFG.ERR-STATUS`, `TL.ERR-MSG` |
| 6.2.7 | Poisoned TLP Received: Non-Fatal or Advisory; Detected Parity Error | EP Rx | covered | full | active: `Odd()`; `CFG.ERR-STATUS` |
| 6.2.7, 6.2.3.2.4 | UR: Non-Fatal (posted), Advisory with Role-Based Error Reporting (non-posted) | EP Rx | covered | lite | active: `Unsupported()`, `Faults()`; `CFG.ERR-STATUS`, `TL.ERR-MSG` |
| 6.2.7 | Completion Timeout: Non-Fatal | EP Tx | covered | lite | active: `CplTimeout()`, `LitePcie()` with `CPL_TO=1`; `TL.CPL-TO` (Advisory only for a request sent again, with RBER) |
| 6.2.7, 6.2.3.2.4.5 | Unexpected Completion: Advisory | EP Rx | partly | lite | `CplRx()`, `CplUnexp()`; the data must not be used (`TL.CPL-RX`); the error not required |
| 6.2.7 | ECRC Check Failed | EP Rx | n/a | full | AER only |
| 6.2.7 | Surprise Down, ACS Violation, MC Blocked, AtomicOp Egress Blocked | EP Rx | n/a | full | Downstream Ports or optional features |
| 6.2.7 | Flow Control Protocol Error (optional) | EP Rx | n/a | full | optional |
| 6.2.5, 6.2.6 | Error Messages gated by Device Control enables and SERR# Enable; UR also by UR Reporting Enable | EP Tx | covered | full | active: `Faults()` (enables on); `TL.ERR-MSG` |
| 6.2.5, 7.5.1.2 | Signaled System Error set when ERR_FATAL/NONFATAL sent with SERR# Enable | EP Cfg | not covered | full | Status bit 14 not judged |
| 6.2.5, 7.5.1.2 | Received Master/Target Abort, Master Data Parity Error (with Parity Error Response) | EP Cfg | covered | lite | active: `CplRx()`; `TL.CPL-RX` |
| 6.2.9 | Internal errors | EP Tx | n/a | full | optional, AER |
| 6.5.7 | A PCI Express Endpoint: MRdLk UR, no locked requests | EP Rx, EP Tx | covered | full | active: `Unsupported()`; `TL.UR`, `TL.FMT-TYPE` |
| 6.5.6 | Legacy Endpoint lock support | EP Rx | n/a | full | no Legacy Endpoint |
| 6.6.1 | Detect within 20 ms of Fundamental Reset; configuration ready by 100 ms (CRS before) | EP Tx | partly | lite | `TL.CRS`; `PL.PERST`: the first TS1 within 20 ms of the PERST# `Perst()` releases; the 100 ms not timed |
| 6.6.1 | Hot Reset / DL_Down: Function reset to defaults | EP Cfg | covered | lite | active: `LinkReset()`, `Messages()`, `LoopbackStage()`, `PmL1()`; `CFG.RESET` (Command, Device Control, MSI Enable, PowerState) |
| 6.6.2 | Function Level Reset | EP Cfg | n/a | lite if advertised | FLR Capable 0 in the endpoints under test (not checked) |
| 6.7 | Hot-Plug | EP Cfg | n/a | full | Downstream Port registers; Attention Messages covered in 2.2.8.7 |
| 6.8, 6.16 | Power Budgeting, DPA | EP Cfg | n/a | full | none |
| 6.9 | Slot Power Limit captured; not exceeded | EP Rx | covered | full | active: `Messages()`; `CFG.SLOT-PWR` |
| 6.11 | Autonomous speed changes only with Hardware Autonomous Speed Disable clear | EP Tx | partly | lite | `PL.SPEED` (openPCIE `SIM_SPEED_TEST`); the disable bit never set |
| 6.12-6.14, 6.17, 6.18 | ACS, ARI, Multicast, TPH, LTR | all | n/a | full | none |
| 6.15 | AtomicOp Completer without support: UR | EP Rx | covered | full | active: `UrState()` |

## 7. Configuration registers

| § | Requirement | Binds | Status | Profile | How |
|---|---|---|---|---|---|
| 7.2.2 | Extended configuration space 100h-FFFh readable; 0 if no capability | EP Cfg | covered | lite | active: `CfgSweep()`; `CFG.EXT-CAPS` |
| 7.3.1 | Type 0 Configuration Requests answered whatever the Device Number | EP Rx | covered | full | active: `RxRules()` (devices 7 and 5), `CFG.DEV-NUM` |
| 7.3.1, 7.3.3 | Unimplemented Function: UR; Type 1: UR | EP Rx | covered | full | active: `CfgSweep()`, `Unsupported()`; `CFG.FN`, `TL.UR` |
| 7.4 | RO bits keep their value; RW1C clear on 1, keep on 0 | EP Cfg | covered | lite | active: `CfgSweep()`, `Unsupported()`; `CFG.RO`, `CFG.RW1C` |
| 7.4 | RsvdP/RsvdZ read 0 | EP Cfg | partly | lite | `CFG.HEADER`, `CFG.MSI-CAP` for some fields; not across the PCIe and PM Capabilities |
| 7.4 | Sticky bits kept through reset with aux power | EP Cfg | n/a | full | no aux power |
| 7.5.1 | Vendor ID valid; IDs, Class Code, Revision read-only | EP Cfg | covered | lite | `CFG.ID`, `CFG.RO` |
| 7.5.1.1 | Command: Memory Space Enable, Bus Master Enable acted on | EP Rx, EP Tx | covered | lite | active: `UrState()`, firmware; `TL.UR-STATE`, `TL.REQ-BME` |
| 7.5.1.1 | Command: I/O Space Enable | EP Rx | n/a | full | no I/O BAR |
| 7.5.1.1 | Command: Special Cycle, MWI, VGA Snoop, IDSEL, Fast Back-to-Back hardwired 0 | EP Cfg | not covered | lite | Command written with read value only |
| 7.5.1.1 | Interrupt Disable (required if INTx is used) | EP Cfg | n/a | full | no INTx |
| 7.5.1.2 | Status: Capabilities List 1; 66 MHz, Fast Back-to-Back, DEVSEL 0 | EP Cfg | covered | lite | `CFG.HEADER` |
| 7.5.1.2, 7.5.1.7 | Status error bits RW1C | EP Cfg | covered | lite | `CFG.RW1C`, `CFG.ERR-STATUS` |
| 7.5.1.3 | Cache Line Size: read-write, no effect | EP Cfg | not covered | lite | not written |
| 7.5.1.4 | Latency Timer hardwired 0 | EP Cfg | covered | lite | `CFG.HEADER` |
| 7.5.1.5 | Interrupt Line read-write | EP Cfg | covered | lite | active: `Odd()`, `Dma()` (written, read back) |
| 7.5.1.6 | Interrupt Pin read-only, 0 without INTx | EP Cfg | not covered | full | not judged |
| 7.5.1 | Header Type 0, single-Function | EP Cfg | covered | lite | `CFG.HEADER` |
| 7.5.2.1 | BAR: type defined, size mask contiguous | EP Cfg | covered | lite | active: firmware sizing; `CFG.BAR` |
| 7.5.2.1 | A prefetchable memory BAR is 64-bit (PCI Express Endpoint) | EP Cfg | covered | lite | `CFG.BAR-PF`, every memory BAR at its sizing read |
| 7.5.2 | Subsystem IDs, CardBus CIS, Expansion ROM BAR | EP Cfg | partly | lite | `CFG.RO` (Subsystem IDs); ROM BAR not sized |
| 7.5.2.2 | Min_Gnt/Max_Lat hardwired 0 | EP Cfg | not covered | lite | not judged |
| 7.6, 5.3.3.4 | PM Capability present in every Function | EP Cfg | covered | lite | `CFG.CAP-LIST` |
| 7.6 | PMC: version, PME Clock 0, D1/D2/PME_Support read-only; PMCSR: PowerState, No_Soft_Reset, Data | EP Cfg | partly | lite | PowerState used by `UrState()`; PMC not in the RO sweep, fields not judged |
| 7.7 | MSI Capability: Multiple Message Capable, Enable 0 after reset, reserved 0, Address bits 1:0 0 | EP Cfg | covered | lite | `CFG.MSI-CAP`, `CFG.RO` |
| 7.8.1, 7.8.2 | PCIe Capability: version 2, Endpoint type, no slot | EP Cfg | covered | lite | `CFG.PCIE-CAP` |
| 7.8.3 | Device Capabilities: MPS Supported defined, Role-Based Error Reporting 1, read-only | EP Cfg | covered | lite | `CFG.PCIE-CAP`, `CFG.RO` |
| 7.8.3 | Device Capabilities: Extended Tag, Phantom Functions, L0s/L1 Acceptable Latency, FLR Capable consistent with behaviour | EP Cfg | not covered | lite | not judged |
| 7.8.4 | Device Control: Max_Payload_Size honoured both ways | EP Rx, EP Tx | covered | lite | active: `MPS=128/256`; `TL.LENGTH`, `TL.MALFORMED`; written above Max_Payload_Size Supported (full, our choice): `MpsOver()`, `TL.MPS-SUPPORTED` |
| 7.8.4 | Device Control: Max_Read_Request_Size honoured | EP Tx | covered | lite | active: `Mrrs()` (MRRS 128 and 256, ep_dma.h's reads), `LitePcie()` (the Reader at MRRS 128 and 256, the PHY's register); `TL.LENGTH` (as the RC set it) |
| 7.8.4 | Device Control defaults (MPS 128, MRRS 512, RO and No Snoop 1, enables 0) | EP Cfg | covered | lite | `CFG.DEV-CTL`: at its first read and after every reset; Relaxed Ordering and No Snoop written 1 (`Mrrs()`): read 0 at reset, they must stay 0 (hardwired) |
| 7.8.5 | Device Status: error bits RW1C; UR Detected on every UR, whatever the reporting enables | EP Cfg | covered | lite | `CFG.ERR-STATUS`, `CFG.RW1C`, `CFG.UR-DETECTED` (also an Advisory UR, with RBER) |
| 7.8.5 | Transactions Pending | EP Cfg | not covered | lite | not read during DMA |
| 7.8.6 | Link Capabilities: speed and width defined | EP Cfg | covered | lite | `CFG.LINK` |
| 7.8.6 | ASPM Support not 00b (reserved in 2.1); L0s/L1 exit latency; Surprise Down, DLL Active and Bandwidth Notification capable 0 for an Upstream Port | EP Cfg | partly | full | ASPM Support and the exit latencies: n/a, beyond a minimal endpoint (project decision); the Upstream Port bits not judged |
| 7.8.7 | Link Control: Retrain Link, Link Disable reserved; ASPM Control, Common Clock, Extended Synch, Clock PM, Autonomous Width Disable read-write | EP Cfg | not covered | lite | not written |
| 7.8.8 | Link Status: current speed and width | EP Cfg | covered | lite | `CFG.LINK` (its first read) |
| 7.8.8 | Link Status: Link Training, LBMS, LABS 0; DLL Link Active 0 unless capable; Slot Clock Configuration | EP Cfg | not covered | lite | not judged |
| 7.8.9-7.8.14 | Slot and Root registers | EP Cfg | n/a | full | Downstream Ports and Root Ports |
| 7.8.15 | Device Capabilities 2: Completion Timeout Disable Supported for an Endpoint that issues requests; ranges; ARI Forwarding 0 | EP Cfg | partly | lite | `TL.CPL-TO`: Completion Timeout Disable Supported for one that sent a non-posted request; the ranges and ARI Forwarding not judged |
| 7.8.15 | Device Capabilities 2: AtomicOp Completer bits match behaviour | EP Cfg | covered | full | `UrState()`, `TL.UR-STATE` |
| 7.8.16 | Device Control 2: Completion Timeout Value and Disable acted on | EP Tx | partly | lite | `TL.CPL-TO`: both 0 at the first read, the default range timed; never written |
| 7.8.17, 7.8.18 | Device Status 2, Link Capabilities 2: read 0 | EP Cfg | not covered | lite | not judged |
| 7.8.19 | Link Control 2: Target Link Speed, Enter Compliance, Hardware Autonomous Speed Disable, Transmit Margin | EP Cfg | not covered | lite (Target Link Speed); full (Enter Compliance) | planned item 4 (Enter Compliance) |
| 7.8.20 | Link Status 2: Current De-emphasis Level | EP Cfg | not covered | lite | planned item 6 |
| 7.9 | Extended capability chain ends, no loop | EP Cfg | covered | lite | `CFG.EXT-CAPS` |
| 7.10-7.26 | AER, VC, Device Serial Number, other extended capabilities | EP Cfg | n/a | full | not implemented |

## Ranked gaps

The not-covered and partly-covered "must" requirements, most likely to find a real endpoint bug first, then cheapest. Cost: S (a checker line or a few reads), M (a new tester stage), L (new link-level stimulus in `ltssm.c` or the benches). Plan: the matching planned item (1 Hot Reset and Link Disable, 2 D3hot to L1, 3 requests and Messages to refuse or ignore, 4 Loopback and Polling.Compliance, 5 x4 faults, 6 Gen2), or new.

Closed since the list was first made: Hot Reset and link down, L2/L3 Ready, D3hot to L1, Link Disable, D3hot to D0 with No_Soft_Reset 0, PM/Error Messages on TC 1-7, Device Numbers (its old 1-4, 9, 10, 14, 15); then the Completion Timeout, zero-length and non-contiguous Byte Enables, the endpoint's tags, 64-bit MSI, prefetchable BARs (1, 3, 5, 10, 15, and 16 with 1); then the read Completion behind the endpoint's writes, a second PERST#, Device Control at reset and a smaller Max_Read_Request_Size (2, 8, 21), and line noise (a new row, 4.2.4.6). Narrowed: Loopback, Polling.Compliance, ASPM Support, reserved bits (16, 17, 22, 24, now 11-14).

| # | § | Gap | Profile | Bug odds | Cost | Plan |
|---|---|---|---|---|---|---|
| 1 | 2.8, 6.2.7, 7.8.16 | Completion Timeout required (not before 50 µs, by 50 ms, Non-Fatal), Device Control 2 values | lite | medium | S | done: `TL.CPL-TO`, `CplTimeout()`, `CPL_TO=1` |
| 2 | 2.4.1 | Endpoint's read Completion must not pass its own earlier posted write (DMA writes, then an RC read) | lite | medium | M | done: `TL.CPL-PASS`, `CplPass()`, `LitePcie()` |
| 3 | 2.2.5, 2.3.1.1 | Zero-length read (flush) and non-contiguous Byte Enables to each BAR | lite | medium | S | done: `TL.BE-RX`, `ByteEnables()` |
| 4 | 2.2.4.1 | 64-bit BAR placed above 4 GB: 4 DW requests decoded | lite | medium | S | done: `A7RC_BAR64_HI` |
| 5 | 2.2.6.2 | Endpoint tags unique while outstanding; 5-bit without Extended Tag | lite | medium | S | done: `TL.REQ-TAG` |
| 6 | 4.2.4.10, 4.2.4.9, 4.2.2, 4.2.7.1 | x4: skew, a missing lane, framing and SKP on every lane | lite | medium | L | 5 |
| 7 | 4.2.6.4.2, 4.2.4.2 | Failed speed change fallback; EIEOS every 32 TS at 5.0 GT/s | lite | medium | M | 6 |
| 8 | 4.2.4.7.1, 6.6.1 | A second Fundamental Reset (PERST#) in a run | lite | medium | M | done: `PL.PERST`, `Perst()` |
| 9 | 2.2.6.3-2.2.6.6 | Endpoint requests: TC0, RO/No Snoop only when enabled, Attr 0 on MSI and Messages | lite | low | S | new |
| 10 | 6.1.4, 7.7 | MSI present when the Function interrupts; 64-bit Message Address supported and used | lite | low | S | done: `TL.MSI-64` |
| 11 | 4.2.6.10 | Loopback: Active data other than TS1, SKP adjustment, the slave's 2 ms of idle | full | low | S | 4 |
| 12 | 4.2.9, 7.8.19 | Modified Compliance Pattern (Enter Compliance) | full | low | M | 4 |
| 13 | 7.8.6, 7.8.8 | Upstream Port capability and status bits 0 | lite | low | S | new |
| 14 | 3.4.1, 2.2 | Reserved bits in a Nak, an UpdateFC, and other TLP header fields (Message bytes, Completions) ignored | lite | low | S | 3 |
| 15 | 7.5.2.1 | Prefetchable BAR is 64-bit | lite | low | S | done: `CFG.BAR-PF` |
| 16 | 7.8.15 | Completion Timeout Disable Supported for an Endpoint that issues requests | lite | low | S | done: `TL.CPL-TO` |
| 17 | 2.3.1 | Posted request accepted within 10 µs (credit return delay measured) | lite | low | S | new |
| 18 | 4.2.6.4.1, 7.8.7 | Extended Synch: 1024 TS1 in Recovery.RcvrLock | full | low | S | new |
| 19 | 7.5.1.1, 7.5.1.3, 7.5.1.6, 7.5.2.2 | Command hardwired bits, Cache Line Size RW, Interrupt Pin, Min_Gnt/Max_Lat | lite | low | S | new |
| 20 | 7.6, 5.3.1.2 | PMC read-only and fields; D1/D2 writes ignored when unsupported | lite | low | S | 2 |
| 21 | 7.8.4 | Device Control defaults at power-up; a smaller Max_Read_Request_Size honoured | lite | low | S | done: `CFG.DEV-CTL`, `TL.LENGTH`, `Mrrs()` |
| 22 | 6.2.5 | Signaled System Error with SERR# Enable | full | low | S | new |
| 23 | 4.2.6.3, 4.2.6.4.3 | Configuration and Recovery.RcvrCfg timeouts to Detect | lite | low | M | 1 |

--------------------
#### End of Document
