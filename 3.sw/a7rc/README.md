# openPCIE_BFM: the Artix-7 RC model

The Artix-7 RC model: pcieVHost set up as the AMD `PCIE_2_1` root port, with the drivers in [`3.sw/a7rc/VUserMain2.cpp`](VUserMain2.cpp) and the checker in [`3.sw/a7rc/a7rc_check.cpp`](a7rc_check.cpp). It trains the link as the hard macro does, runs the RC firmware's requests and judges every TLP and DLLP against 100 rules, in two [profiles](#profiles-lite-and-full): lite (83 rules, what a Linux host uses) and full (all 100).

**Coverage:** every Endpoint requirement of PCIe 2.1, chapters 2 to 7, against these rules and stages, with a ranked gap list: [COVERAGE.md](COVERAGE.md). Of 243 rows, 151 covered, 34 partly, 26 not covered, 32 n/a.

## The Artix-7 RC model

### Calibrated against the hard macro

Speaking the same PCIE is not behaving the same: as the RC, pcieVHost runs its own LTSSM, timers and credits. To test our EP against the RC it meets in the lab, the model gets an Artix-7 RC profile, the way the [rv32 ISS](https://github.com/chili-chips/openCologne-PCIE/blob/main/5.sim/README.md#the-cpu-node-three-ways-to-run-the-socs-software) has timing models for PicoRV32 and eduBOS5:

1. **Measure.** On openPCIE, the `PCIE_2_1` RC drives the pcieVHost EP. Its PIPE, taps and LTSSM state show what the RC puts on the wire: training sequence counts and fields per LTSSM state, timeouts, speed change, InitFC credits, ACK and UpdateFC timing. Cases: direct, Gen1 x1 and Gen2 x1.
2. **Profile.** One table: behaviour, Artix-7 value, pcieVHost value.
3. **Model.** RC-only changes to pcieVHost (`ltssm.c` and the user code), picked by a profile switch. `ltssm.c` has one Configuration path for both roles, so an unguarded change moves the RC too.
4. **Check.** The same pcieVHost EP, against the profiled RC here and against the hard macro on openPCIE, must log the same link training and DLLP sequence.
5. **Use.** The profiled RC is the host of every openCologne-PCIE run, with full-length training ([below](https://github.com/chili-chips/openCologne-PCIE/blob/main/5.sim/README.md#the-host-openpcies-artix-7-rc-model)).

Limits: the hard macro's simulation model is not silicon (analog effects, CDR lock time), and a profile covers only what the openPCIE runs exercise.

The measurements behind it: [openPCIE, Our TB jig as a foundation for an accurate RC model](https://github.com/chili-chips/openPCIE/blob/main/5.sim/README.md#our-tb-jig-as-a-foundation-for-an-accurate-rc-model).

## Drive and check

The model drives the endpoint and judges what comes back, which no open-source project does yet ([the gap](https://github.com/chili-chips/openPCIE/blob/main/5.sim/README.md#open-source-pcie-validation-stacks)). The drivers are in [`VUserMain2.cpp`](VUserMain2.cpp). The checkers, in [`a7rc_check.cpp`](a7rc_check.cpp), see every TLP and DLLP on the link through our packet monitor in pcieVHost (`SetPktMonitor()`).

- **Two modes.** The default is the tester: the lab RC's sequence, then what its firmware never sends but the spec allows. `A7RC=1` is literal: only what the lab RC sends, with its timing. Up to the firmware's result both match the hard macro, as below. The checkers run in both. `make A7RC=1 WAVES=1 run` writes `work/waves/<SIM>.n.x1g2.none.a7rc.fst`.
- **Rules.** Each has an ID, prefixed by layer, and a section of the PCIe Base Specification 2.1. At the end the model prints checks and violations per rule; any violation fails the run. A FAIL, or no result by `RUN_US`, ends the sim with `$fatal`, so `make run` exits non-zero.
- **An error-free line.** Nothing corrupts symbols in simulation, so a Nak or a replay is the endpoint's fault, not noise. `make NOISE=US` is the exception: `Noise()` puts random symbols on the line, and the link rules are not judged from then until the link is quiet again.
- **Self-check.** The model checks its own TLPs too: framing, Length within MPS and MRRS, no 4 KB crossing. A violation there is a model error, and fails the run as well.
- **Seeds.** One seed drives the tester's random stimulus: `make run SEED=N` (default 1, no rebuild), `make regress SEEDS=N` for seeds 1 to N. With the [coroutine VProc](../../1.upstream/README.md#what-we-added) a seed takes under a second under Verilator. The model prints how often each kind of stimulus ran, so a seed that hits nothing shows; `make regress` ends with the rules no seed checked.
- **Mutants.** In openPCIE, `make mutants` breaks the endpoint one way at a time (no SKP, a reserved Training Control bit, one EIOS at 5.0 GT/s, a short electrical idle, Recovery.Speed at 2.5 GT/s without a faster common rate) and checks that each fails the rule it breaks: the checker's own regression.
- **Profiles.** `make PROFILE=lite` judges only what a Linux host uses; `full`, the default, all of it ([below](#profiles-lite-and-full)). Every table here has a Profile column.
- **Stuck Recovery.** A Recovery that runs 50 µs prints `---> Recovery for 50 us, still in RcvrLock ...` with the substate and rate, long before the run's time limit (expected after a failed speed change, or with openPCIE's `SIM_FAULT=linkdown`).

**Drivers**

| Driver | Mode | Profile | What it sends | Status |
|---|---|---|---|---|
| Lab RC sequence | both | lite | link training with the Artix-7 TS counts and timing, FC init, then the RC firmware: ID read, BAR sizing and placement, Command, a write and a read at BAR0, with its think times. `-DA7RC_BAR64_HI`: a 64-bit BAR other than BAR0 goes 4 GB up (Address[63:32] 1), so the tester's requests to it have 4-DW headers | done |
| `CfgSweep()` | tester | lite (function 1: full) | every DW of 00h-FFh and the extended capability chain; all ones to read-only registers (in the MSI Capability its read-only bits and Message Address), ones to the RW1C status bits, each read back; a read of function 1 | done |
| `Stress()` | tester | lite | 8 writes and 8 reads to BAR0 back to back (the spec sets no gap; only flow control limits the sender), the data checked | done |
| `Mix()`: request mix | tester | lite | each BAR filled, then 64 writes and reads at random (`make MIX=N`, read at run time: sustained load, as a hardware BAR test; `MIX=1000` adds about 0.37 ms): 1 byte to MPS (writes) or MRRS (reads), any byte address, so partial Byte Enables; some end at a 4 KB boundary, none crosses one. `TL.ORDER` checks the data | done |
| `Mix()`: pacing | tester | lite | back to back, a random gap, or a burst of 4-12; random free tags, up to 32 reads outstanding | done |
| `Soak()` | tester | lite | `make SOAK=N` (off by default): N 1-DW reads of BAR0 at the highest rate, all 32 tags busy, a posted write after every 16 reads so the data changes; every read checked (`TL.ORDER`); a read not completed in the firmware timeout stops it (the endpoint went silent). Prints the rate: 16 reads a microsecond against the pcieVHost endpoint (upstream issue 84 showed past 4096 TLPs) | done |
| `IdleTimeout()` | tester | lite | `make IDLE_TO=1` (off by default: 2-4 ms of link time, `RUN_US` 6000): a Recovery whose Recovery.Idle sends TS2s, no Idle data, with 2 reads outstanding; the endpoint must time out to Recovery.RcvrLock (`PL.IDLE-TO`), the link retrains and the reads complete | done |
| `LockTimeout()` | tester | lite | `make LOCK_TO=1` (off by default: 24 ms of link time, 2.5 GT/s): a disturbed link, a Recovery whose TS1s reach the endpoint but never eight in a row, with 2 reads outstanding; its Recovery.RcvrLock must time out to Configuration, not Detect (4.2.6.4.1), LinkUp held, and the reads complete | done |
| `NoSkp()` | tester | full | `make NO_SKP=1` (off by default: an endpoint need not do it): the RC sends no SKP Ordered Set in L0; after 128 us the endpoint must go to Recovery by itself, as it may (4.2.6.5, Table 4-6), and the link works again | done |
| Clock offset | checker | lite | `A7RC_CLOCKING=common` with `A7RC_PPM=N` (set by the bench that puts the endpoint's REFCLK N ppm off the RC's): the endpoint has a common REFCLK only, no clock tolerance compensation (4.2.7), so its receive buffer slips; a Nak with no fault of the RC's behind it is then expected, counted, not a DL.NAK violation. Unset (the default): every such Nak is one | done |
| `SlowAcks()` | tester | lite | the RC Acks late but within the limit (3/4 of Table 3-7), with 24 reads outstanding: Completions stay on the wire longer than the endpoint's replay timer while every Ack advances; each must restart that timer, so any replay is a violation (`DL.REPLAY`). A pcieVHost endpoint whose Ack does not restart the timer fails `DL.REPLAY` | done |
| `Burst()` | tester | lite | `BURST` posted 1-DW writes back to back (`make BURST=N`, default 64, 0 skips it; as a hardware write burst), paced only by the endpoint's posted credits, then the span read back (`TL.ORDER`); on every BAR, each with its own throughput probe line | done |
| `Burst()`: rounds | tester | lite | `make BURST_ROUNDS=R`: R rounds of the burst, each but the last followed by a checked read; a flood as on a hardware test (16 writes × 8 rounds, 64 × 32) | done |
| `Stream()` | tester | lite | long transfers: writes of Max_Payload_Size back to back, then 512-byte reads, 8 outstanding, 60 µs each way (`make STREAM=US`, 0 skips it) on every BAR that answers a read within 20 µs; before that, on every BAR, a CPU's 32 writes and 32 reads (one at a time) of 4, 8 and 64 bytes (write-combined), the MB/s printed (`===> CPU`), as an ideal host or a real one ([host profiles](#host-profiles-the-cpu-behind-the-rc)); the data checked (`TL.ORDER`), both rates printed. An endpoint may ask for more in its `A7RC_EP_EXPECT` file: `EP_STREAM_MIN_WR`, `EP_STREAM_MIN_RD`, the MB/s it must reach; `EP_STREAM_HOLD`, so many reads with the RC's Acks held past the replay timer: it replays its whole buffer with no gap, for longer than the SKP interval (`PL.SKP`) | done |
| Recovery in a stream | tester | lite | `RetrainBurst()` and `LitePcie()`'s second Loop mode retrain with large TLPs in flight, against an endpoint that finishes the TLP under way. One that cuts it fails `PL.FRAMING` (no END) and `DL.SEQ` (the gap): openCologne-PCIE's EP did, before its MAC finished the TLP (4.2.6.5). planned: take a cut TLP, if 4.2.6.5 allows it, as a framing error, then the gap and the first good copy after the Nak | partly done |
| Ack delay | tester and literal | lite | `make ACK=N`: the RC Acks N symbol times after a TLP (default the profile's, 92 at x1, 64 at x4), a slower host; past the Ack latency limit (`ACK=1000`) the endpoint must replay | done; issue 70 open on the pcieVHost endpoint |
| Max_Payload_Size | tester | lite | the RC sets 256 bytes, if the endpoint supports it, for odd seeds, and keeps the default, 128, for even ones; `make MPS=128` or `256` sets it. `Mix()`, the checker's payload limit, the Ack latency and the replay timer's window (Tables 3-4 to 3-7) follow it | done |
| Start-up offset | tester and literal | lite | the RC stays electrically idle 0 to 100 µs after reset, by seed (none for seed 1), before it trains: the endpoint waits in Detect, as when a host rescans a card already up. `make START_US=N` sets it | done |
| `Unsupported()` | tester | lite: outside the BARs; full: IO, MRdLk, Type 1, Vendor-Defined Messages | IO read and write, MRdLk, a read and a write outside the BARs, a Type 1 Configuration Read, Vendor-Defined Messages Type 0 (UR) and Type 1 (dropped silently); Device Status cleared first, then checked after each group: set after a UR, kept by a 0, cleared by a 1, still clear after the Type 1 message; then an ordinary read | done |
| `Messages()` | tester | lite: Set_Slot_Power_Limit; full: the rest | the Messages an endpoint must act on or drop, none a UR: Set_Slot_Power_Limit twice, Device Capabilities read back each time (`CFG.SLOT-PWR`); Unlock and the Ignored Messages Attention_Indicator_On and Attention_Button_Pressed, dropped; PME_Turn_Off, its PME_TO_Ack (`TL.PME-ACK`; an endpoint without one sets `A7RC_NO_PM_MSG`); then an ordinary read. The endpoint model answers with [`ep_msg.h`](ep_msg.h) | done |
| `Odd()` | tester | full | a write and a read with ECRC (TD 1); a poisoned write, then its read; a poisoned Configuration Write (UR, Interrupt Line unchanged); the error status; reads with Traffic Class 1-7 and Relaxed Ordering / No Snoop | done |
| `Faults()` | tester | lite (the bad ECRC: full) | the endpoint's error Messages enabled first (Device Control: Correctable, Non-Fatal, Fatal and UR Reporting Enable), then a posted UR (its ERR_NONFATAL); Data Link faults from the RC, each around reads whose Completions must arrive once: a Nak of a good Completion, Acks held past the endpoint's replay timer, a TLP with a bad LCRC, a TLP sent again after its Ack (a duplicate), a DLLP with a bad CRC, the endpoint's next TLP lost (no Ack, no Nak: it replays on its timer), a nullified TLP (dropped, no Nak), a sequence number one ahead (Naked), a read with a bad ECRC (answered as usual: no AER), an Ack for a TLP never sent (a Data Link Protocol Error, Fatal), a TLP Naked with its own sequence number (that acknowledges it: no replay), Acks held through four replays (REPLAY_NUM rolls over: the endpoint retrains, then replays), on the serial line a TLP with a disparity error and one whose END is a code error (Receiver Errors: Naked) (`InjectFault()`, `SendDuplicate()`, `SendAck()`, our pcieVHost hooks; the stored copy stays good, so the replay is); a write one DW over the endpoint's Max_Payload_Size (a Malformed TLP: dropped, Fatal; only if its posted data credits can take it); then Device Status, Correctable and Fatal Error Detected | done |
| `Speed()` | tester | lite | link speed changes the RC directs (`ChangeLinkSpeed()`), with 4 reads outstanding: to Gen1 and back to Gen2; the Completions may come before, in or after the Recovery (Gen2 links only) | done |
| `Retrain()` | tester | lite | Recovery at 8 random points (`RetrainLink()`, or `ChangeLinkSpeed()` to a random rate when both sides advertise Gen2): 1 to 4 reads and some writes of 4 bytes to BAR0, then a random gap of up to 400 symbol clocks, so the endpoint's Completions and Acks are on the wire, queued or not yet due | done |
| `RetrainBurst()` | tester | lite | Recovery with large TLPs in flight, 6 rounds, on the highest BAR that answers a 512-byte read within 20 µs (openCologne-PCIE: BAR2, Burst PIO; none: skipped): 12 requests in random order, 512-byte reads (the endpoint's CplDs of Max_Payload_Size) and writes of Max_Payload_Size, the Recovery after a random one of them and a gap of up to 600 symbol clocks, to a random rate or none; then the span read back. Judged by `TL.ORDER`, `TL.CPL-ALL`, `TL.CPL-MATCH`, `DL.SEQ`, `DL.NAK`, `DL.REPLAY`. Mutant `tl-wr-recovery` (a write taken in the 2 µs before a Recovery lost) passes `Retrain()` and fails here | done |
| `LinkCounters()` | tester | lite | for an endpoint with openCologne-PCIE's link counters, where its `A7RC_EP_EXPECT` file defines `EP_LINK_COUNTERS`: twelve 8-bit counters in a Vendor-Specific Capability (retrains, 8b/10b errors, Bad TLPs and DLLPs, Naks, replays). Read before `Overflow()`, compared with the faults the RC injected and what the checker saw (`ChkLinkCounts()`), then cleared | done |
| `Overflow()` | tester | full | the last stage: twice the endpoint's posted header credits and 16 more posted 1-DW writes, back to back, the RC's credit check off (`SetTxFcIgnore()`; its own flow control stays on); then each read back. One lost is a Receiver Overflow: Fatal Error Detected and ERR_FATAL are owed. The check is optional (2.6.1.2): `A7RC_NO_OVERFLOW_CHECK` for an endpoint without it. An endpoint that drains fast enough loses none and owes nothing. Not with infinite posted header credits | done |
| `CplPass()` | tester | lite | a read Completion behind the endpoint's own writes (2.4.1, D2a): ep_dma.h's program, kicked with `EP_PASS_KICK`, writes 32 blocks to the RC's memory and counts each in BAR0 once queued; the RC holds its UpdateFCs for 10 µs, so the writes wait for credits, and reads the count all along: every block a Completion counts must be in memory as it arrives (`TL.CPL-PASS`), as a driver's flush read relies on. An endpoint that writes nothing in 20 µs is left out; LitePCIe's DMA: in `LitePcie()` | done |
| `Mrrs()` | tester | lite | Device Control as a driver writes it: Enable Relaxed Ordering and Enable No Snoop written 1, read back (`CFG.DEV-CTL`); then Max_Read_Request_Size 128 and 256 bytes, each with the endpoint's reads (ep_dma.h's program, `EP_MRRS_KICK`: 1 KB read, written back, compared): every MRd at most the size set (`TL.LENGTH`); then 512 again. LitePCIe's DMA: in `LitePcie()` | done |
| `Noise()` | tester | lite | `make NOISE=US` (off by default; 20 is past four replay timers at Gen1): random symbols in place of the line's for US µs (`SetLineNoise()`: any 10-bit code on the serial line), towards the endpoint with the RC's reads sent in it (they are replayed until the RC's REPLAY_NUM rolls over and it retrains: the endpoint must follow), then towards the RC with reads outstanding (the endpoint's Completions and Acks lost: it replays, and retrains on its own rollover). The link back in L0 within 1 ms, LinkUp held, every read completed (`PL.NOISE`, `TL.ORDER`); the link rules not judged until the link is quiet; an endpoint's link counters cleared after it. Before the faults, with the error Messages off. Mutant `pl-noise` (an endpoint that never goes to Recovery) fails it | done |
| `Perst()` | tester | lite | a second Fundamental Reset (4.2.4.7.1, 6.6.1): after a read, PERST# for 100 µs (`PerstLink()`, the RC's `PerstN` output to the test bench), electrically idle, LinkUp 0; released, the link trains from Detect: the endpoint silent while it is asserted, then a TS1 of Polling at 2.5 GT/s first (`PL.PERST`); its Data Link Layer and Function from their defaults (`DL.DOWN`, `FC.INIT-ORDER`, `CFG.RESET`, `CFG.DEV-CTL`); `Reenumerate()`. On by default here (`make PERST=0` leaves it out); another project's run: `A7RC_PERST=1` | done |
| `Dma()` | tester | lite | the endpoint's own requests: the RC writes a trigger to Interrupt Line, and the endpoint program ([`ep_dma.h`](ep_dma.h)) writes 48 blocks of 64 bytes to the RC's memory and reads them back, the data compared; the RC holds its UpdateFCs for 10 µs (`HoldFc()`), so the endpoint runs out of posted credits and must wait | done |
| An endpoint that takes small requests only | tester | lite | `EP_MAX_DW` in its `A7RC_EP_EXPECT` file: the largest request in DWs, for registers that take one. `Mix()`, `SlowAcks()`, `Burst()` and `Odd()` keep to it, `Stream()` needs 128 | done |
| An endpoint that stops answering | tester | lite | at the third request without its Completion, or when a whole stage's reads never complete, the tester ends and the run fails with its report, not at the test bench's time limit | done |
| `Msi()` | tester | lite | the endpoint's MSI: the RC programs the MSI Capability (Message Address FEE00000h, Data, MSI Enable) and rings a doorbell in BAR0 ([`ep_msi.h`](ep_msi.h)): the endpoint writes a marker to the RC's memory, then sends its MSI. One ring, then 20 back to back, after which the RC holds its UpdateFCs for 20 µs (more posted TLPs than the RC's 32 header credits): each MSI must stay behind its marker (`TL.MSI`). Then, with 64 bit Address Capable, one ring with the Message Address at 0xF_FFFF_FFFC: its MSI to the whole address, in a 4 DW header (`TL.MSI-64`). Then MSI Enable off and one more ring: no MSI. `-DA7RC_NO_MSI` skips it for an endpoint without the doorbell | done |
| `MsiBe()` | tester | lite | the doorbell written with First DW BE 0011 and 1000: no marker, no MSI ([`ep_msi.h`](ep_msi.h): a whole DW rings, our choice); then a whole DW: one MSI | done |
| `MsiOff()` | tester | lite | MSI Enable, then Bus Master Enable, cleared while an MSI waits in the endpoint: the RC holds its UpdateFCs and rings once more than the endpoint's posted header credits take, then clears the bit. From that write's Completion on no MSI (`TL.MSI`, `TL.REQ-BME`), and a BAR0 read, a Configuration Read and the doorbell behind it answered (an endpoint that holds the MSI for ever holds them too); set again, the doorbell works | done |
| `LitePcie()` | tester | lite | for an endpoint with [LitePCIe](https://github.com/enjoy-digital/litepcie)'s DMA, where its usercode gives `EP_LITEPCIE_CSR`, the registers' offset in BAR0 ([`litepcie_host.h`](litepcie_host.h)): what LitePCIe's Linux driver and `litepcie_util dma_test` do, on the RC's memory. Probe: ctrl reset, identifier, scratch, the PHY registers against Command, MSI Enable and Device Control. Prog mode, Writer IRQs only: a table of buffers of 512 bytes (`A7RC_LP_BYTES`; `dma_test` takes 8192), 64 KB at least (128 of 512 bytes, 8 of 8 KB; 256 at most), an IRQ every quarter table, through Reader, loopback and Writer, the Reader's buffers at `A7RC_LP_BASE` (default 0x01000000), the Writer's 16 MB on; at or above 4 GB for an endpoint with 64-bit DMA addresses (LitePCIe's `DMA_ADDR_WIDTH` 64): each descriptor's address [63:32] goes with its `table_we` write, as the driver writes it, and the MSI goes to 0xF_FFFF_FFFC, above 4 GB too; at its n-th MSI the RX buffers of n IRQs must be in memory (2.4.1), and every buffer a loop status read counts. Loop mode, both IRQs: the driver's start, interrupt handler and stop; 3 passes each way, the MB/s of each engine printed. Loop mode again, with 6 Recoveries at random moments (seeded, to a random rate or none) while the Writer sends MemWr, the Reader MRd and the RC its CplDs: every buffer and the counts must come through. In Prog mode the RC holds its UpdateFCs for 10 µs and reads the Writer's loop status all along: the buffers a Completion counts are in memory as it arrives (`TL.CPL-PASS`, 2.4.1 D2a). At the end, Max_Read_Request_Size 128 and 256 bytes: the PHY's `max_request_size` follows Device Control, a table goes through Reader, loopback and Writer, every MRd at most the size set (`TL.LENGTH`). The data: one 32-bit counter through all buffers, wrapping in Loop mode; each RX buffer checked at its Writer IRQ, word by word; each TX slot refilled for the next pass once the Reader's loop status counts it read, as the driver does (LitePCIe's Reader runs on by itself in Loop mode: a slot it reads again first is an error of the host, the driver's "Writing too late"); a wrong word printed with the buffer and word its value belongs to. `A7RC_CPL_TO=1` (another project's `make CPL_TO=1`; off by default: up to 50 ms): the Reader's reads of one buffer never answered, its Completion Timeout (`CplTimeout()`'s window, `TL.CPL-TO`); then one buffer through Reader, loopback and Writer, checked: the DMA did not hang | done |
| `CsrRd()` | tester | lite | LitePCIe's registers read 64, 40 and 128 DWs at a time and with partial Byte Enables (1, 2 bytes, 6 across two DWs): each Completion at most Max_Payload_Size, split only at the RCB, Byte Count and Lower Address by 2.2.9 and Table 2-21, every byte returned (`TL.LENGTH`, `TL.CPL-FIELDS`, `TL.CPL-ALL`) | done |
| `LpShort()` | tester | lite | LitePCIe descriptors of 4 bytes (under the 8 bytes it moves; its driver never writes one), for the Writer, then the Reader, each before an ordinary one: no Malformed TLP (a Length 0 is 1024 DW, `TL.LENGTH`), and the ordinary buffer through, checked | done |
| `LpStopRun()` | tester | lite | 64 times: 4 LitePCIe buffers through Reader, loopback and Writer in Prog mode, the Writer's enable written 0 at a random moment, its MemWr in flight: a MemWr it began ends, the register read after it is answered (`TL.CPL-ALL`); the driver's stop. Then one buffer through, checked | done |
| `ReqD3()` | tester | full | LitePCIe Reader and Writer in Loop mode, then D3hot with Bus Master Enable set: from 2 µs after the PMCSR write's Completion, 30 µs without a request of the endpoint's (`TL.REQ-D3`); back to D0 as `PmL1()` | done |
| `UrState()` | tester | full | requests the endpoint must not carry out in its state (`TL.UR-STATE`): a read and a write with Memory Space Enable 0; the same in D3hot, and a Configuration Read there (only with No_Soft_Reset set; no 10 ms wait); FetchAdd, Swap and CAS to an endpoint without AtomicOp Completer support; each group's data read back and Device Status checked | done |
| `CplRx()` | tester | lite | the endpoint's own reads answered by the RC itself (ep_dma.h's program, kicked with `EP_CPL_KICK` in Interrupt Line; an endpoint that reads nothing is left out): CplDs of 64 bytes, UR, CA, a poisoned CplD, none (its Completion Timeout), then an Unexpected Completion; Parity Error Response on; the good read's data written back, Status and Device Status read (`TL.CPL-RX`) | done |
| `CplUnexp()` | tester | lite | a CplD to the endpoint for a request it never sent (it has read nothing): dropped as an Unexpected Completion, nothing sent back (`TL.CPL-MATCH`), Non-Fatal or Advisory (`CFG.ERR-STATUS`); a read after it answered | done |
| `CplTimeout()` | tester | lite | the endpoint's Completion Timeout alone (ep_dma.h's program, kicked with `EP_CTO_KICK`; an endpoint that reads nothing in 20 µs is left out): Device Status cleared, Non-Fatal Error Reporting Enable on, the RC's memory off: its read never answered. Device Status read every 5 µs to 60 µs, then every 100 µs, until the timeout's first sign or 50 ms (`TL.CPL-TO`); then a read of BAR0. `LitePcie()` uses the same window for the Reader | done |
| `ByteEnables()` | tester | lite | 16 bytes into each BAR (in `EP_SCRATCH_BYTES`): a zero-length write (1 DW, Byte Enables 0000b) and read (a flush: one DW, Byte Count 1); 1-DW writes with 0101b, 1010b, 1001b; 2-DW writes in one QW with 0110b/0110b and 0101b/1010b; reads of 1010b and 0110b/0110b; then the 16 bytes read back, as the enabled bytes left them (`TL.BE-RX`, `TL.CPL-FIELDS`, `TL.ORDER`). The 2-DW parts need `EP_MAX_DW` 2 | done |
| `RxFaults()` | tester | lite | after the link counters: SKP Ordered Sets of 1, 2, 4 and 5 SKP symbols around reads (`PL.SKP-RX`); a Recovery with every 8th TS from the RC cut short, 3 times (`PL.TS-SHORT`); a TLP whose END goes as PAD, a framing error (`PL.FRAMING-RX`) | done |
| `MpsOver()` | tester | full | Device Control Max_Payload_Size written one step above Max_Payload_Size Supported (software must not, 7.8.4): a read of that size, the endpoint's Completions at most what it supports (`TL.MPS-SUPPORTED`); a write one DW over Supported (within what was written), Malformed (`TL.MALFORMED`); Device Control as before | done |
| `Malformed()` | tester | lite (PM and Error Messages on TC 1-7, Configuration Read on TC 1: full) | late (credits not judged after): an MWr whose Length is one DW more, one less than its payload, an MRd with TD 1 and no digest, an MWr and an MRd of undefined Fmt/Type, each read back; a PME_Turn_Off on TC 1 and an ERR_NONFATAL on TC 3 (PM and Error Messages use TC0 only, 2.2.8.2, 2.2.8.3: a PME_TO_Ack would show it taken) (`TL.MALFORMED`); a Configuration Read with TC 1, Malformed by an optional check: completed, or dropped as Malformed | done |
| `RxRules()` | tester | lite (Device Numbers: full) | Type 0 Configuration Requests to Device Numbers 7 and 5: answered, the write's number captured, then device 0 again (`CFG.DEV-NUM`, `TL.CPL-ID`); a write and a read with reserved header bits set, DW0 byte 1 bits 7, 3, 1: ignored (`TL.RSVD-RX`); an Ack with reserved bits set: taken, what it Acks not sent again (`DL.RSVD-RX`) | done |
| `DllpRsvd()` | tester | lite | DLLPs of a reserved Type: 01h and 11h (an Ack and a Nak with a VC bit set, naming a TLP 1000 ahead), 31h, and UpdateFC-P, -NP, -Cpl of VC1 with 0 credits: discarded without further action (3.5.2.2); a write, reads and its read back answered, Device Status with no error (`DL.RSVD-RX`, `CFG.ERR-STATUS`) | done |
| `RxL0s()` | tester | full | optional, only for an endpoint that advertises L0s support (a minimal endpoint need not: project decision): the RC's transmitter in and out of L0s 3 times (`LinkTxL0s()`: EIOS, idle, N_FTS FTS, SKP), reads around it: the endpoint's receiver takes Rx_L0s, also with L0s disabled in its Link Control (`PL.RX-L0S`) | done |
| `PmL1()` | tester | lite (its L1 rules: full) | PowerState D3hot: the endpoint must initiate L1, PM_Enter_L1 once its TLPs are Acked; `ltssm.c`'s `PmRespond()` answers as a Root Port, PM_Request_Ack until the endpoint's EIOS; both electrically idle. The Configuration Write back to D0 takes the link out of L1 through Recovery. No_Soft_Reset 0: the Function reset, enumerated again; 1: Command and BAR0 kept (`PM.L1-ENTRY`, `PM.L1-SEQ`, `PL.L1-EXIT`, `CFG.RESET`). The endpoint model here has No_Soft_Reset 0 for even seeds | done |
| `Messages()`: L2/L3 Ready | tester | full | after the PME_TO_Ack: PM_Enter_L23, PM_Request_Ack, electrical idle (`PM.L23`, `PM.L1-SEQ`); then the RC leaves electrical idle, as power coming back: Detect, LinkUp 0, enumerated again | done |
| `LinkReset()` | tester | lite: Hot Reset; full: Link Disable | Link Disable, then Hot Reset, directed from Recovery.Idle, with Completions in the endpoint's retry buffer (the RC's Acks held): LinkUp 0 (DL_Down), the link trains again from Detect, flow control again; `Reenumerate()`: the defaults read first, the BARs as the firmware left them, Command, Max_Payload_Size, a write and a read at BAR0 (`PL.DISABLED`, `PL.HOT-RESET`, `DL.DOWN`, `CFG.RESET`). Hot Reset at 2.5 GT/s, 2 ms: `make HOT_RESET=0` leaves it out, another project's run has it only with `A7RC_HOT_RESET=1`; `A7RC_DISABLE=0` leaves Disable out | done |
| `LoopbackStage()` | tester | full | the RC as loopback master from Recovery.Idle: TS1 with Loopback until two come back, 64 TS1 numbered by N_FTS, EIOS, 2 ms of electrical idle, Detect; enumerated again (`PL.LOOPBACK`). `make LOOPBACK=0` leaves it out; another project's run: `A7RC_LOOPBACK=1` | done |
| `Compliance()` | tester | full | `make COMPLIANCE=1` (off by default: 60 ms): Hot Reset, then the RC electrically idle 60 ms in Detect: the endpoint's Polling.Active times out to Polling.Compliance, the compliance pattern; back to Polling.Active once the RC leaves electrical idle (`PL.COMPLIANCE`) | done |
| InitFC variants | tester | lite | by seed (seed % 4: 2 the least credits, 3 infinite P and NP; else the lab RC's) or `make INITFC=N` (`A7RC_INITFC`): the endpoint must keep to them (`FC.EP-CREDITS`) | done |
| Credit starvation | tester | lite | late UpdateFCs: done (`Dma()` holds the RC's for 10 us); minimum credits: planned | partly |
| Training varied | tester | lite | from the seed (`SetLtssmVary()`): up to 8 more TS1/TS2 and idle symbols in Configuration and Recovery than the least, 0 to 2 more EIOS, up to 128 ns more idle in Recovery.Speed | done |
| Lane polarity | openPCIE: `SIM_POLARITY=1` | lite | both serial lines inverted: each receiver inverts its lane | done |
| Lane reversal | openPCIE: `SIM_LANES=4 SIM_LANE_REVERSE=1` | lite | the x4 lanes wired reversed; the endpoint (`SIM_LANE_REV=ep`), the RC model (`rc`, tester only) or both may reverse; Recovery at random points: `Retrain()`; a Gen1-only RC: `SIM_RC_GEN=1`. Here, `LANES=4` wires the lanes straight; the endpoint may reverse (`LANE_REV_EP=1`) | done |
| `SEED=N` | tester | lite | one reproducible seed for all random stimulus; `make regress SEEDS=N`, each seed with a time limit and retries | done |

**Testcases.** `make run CASE=<name>[,<name>...]` (`A7RC_CASE`, read at run time) runs the firmware, the configuration sweep and Max_Payload_Size, then only these stages; the checker judges as always. Another project passes `A7RC_CASE=<name>` to its own `make run`. The names, in the order of the full run: `stress`, `mix`, `soak`, `slow-acks`, `burst`, `stream`, `credits` (`Burst()` and `Stream()`: the credits run out), `be`, `noise`, `ur`, `messages`, `ur-state`, `odd`, `faults`, `dma`, `cpl-rx`, `cpl-unexp`, `cpl-to`, `cpl-pass`, `mrrs`, `msi`, `msi-be`, `msi-off`, `litepcie`, `csr-rd`, `lp-stop`, `lp-short`, `d3-dma`, `idle-to`, `lock-to`, `no-skp`, `speed`, `retrain`, `retrain-burst`, `link-counters`, `rx-faults`, `rx-rules`, `dllp-rsvd`, `rx-l0s`, `pm-l1`, `disable`, `hot-reset`, `loopback`, `compliance`, `perst`, `mps-over`, `malformed`, `overflow`. A name the build leaves out (`dma` with `-DA7RC_NO_DMA`, the LitePCIe ones without `EP_LITEPCIE_CSR`) fails the run.

**Checkers** (the endpoint's side of the link)

| Rule | PCIe 2.1 | Profile | Checks |
|---|---|---|---|
| `TL.FMT-TYPE` | 2.2.1, 1.3.2.2 | lite | Fmt/Type defined; Message routing an endpoint may use; no I/O request from a PCI Express Endpoint (a Legacy Endpoint may) |
| `TL.RSVD` | 2.2.1 | lite | reserved header bits 0; TH, IDO, AT 0 (not enabled) |
| `TL.LENGTH` | 2.2.2, 2.2.7, 7.8.4 | lite | Length matches the payload; payload <= MPS (128 or 256 B, as the RC set it), read <= MRRS (as the RC set it: 512 B by default, 128 and 256 in `Mrrs()`) |
| `TL.ECRC` | 2.7.1 | full | no ECRC from the endpoint: without AER its generation is off, also on Completions to requests with ECRC |
| `TL.POISON` | 2.7.2.2 | lite | EP 1 only on a TLP with data (poisoning data is legal) |
| `TL.REQ-ID` | 2.2.6.2 | lite | the endpoint's requests carry its captured bus/device |
| `TL.REQ-ADDR` | 2.2.4.1 | lite | address bits 1:0 0; 64-bit format only above 4 GB |
| `TL.REQ-4KB` | 2.2.7 | lite | no request crosses 4 KB |
| `TL.REQ-BE` | 2.2.5 | lite | First/Last DW Byte Enables legal for the Length |
| `TL.REQ-BME` | 7.5.1.1 | lite | the endpoint's memory and I/O requests only with Bus Master Enable set |
| `TL.MSI` | 6.1.4, 2.4.1 | lite | a write to the programmed Message Address is an MSI: only with MSI Enable set; one DW, Byte Enables 1111/0000; Message Data in bits 15:0, 0 above (Multiple Message Enable may change its low bits); a 4 DW header only with a Message Upper Address; in `Msi()` each after the endpoint's write of its marker (`LitePcie()`: no markers) |
| `TL.PME-ACK` | 5.3.3.2.1 | full | after the RC's PME_Turn_Off, one PME_TO_Ack, routed Gather, without data, within 1 ms (the shortest wait a Root Port may give it); none unasked |
| `TL.CPL-MATCH` | 2.3.2 | lite | a Completion for an outstanding request: Requester ID, Tag |
| `TL.CPL-ID` | 2.2.9 | lite | Completer ID: the bus/device captured from the Type 0 CfgWr |
| `TL.CPL-STATUS` | 2.2.9 | lite | status defined; CRS only for Cfg; data only with SC, for reads |
| `TL.CPL-FIELDS` | 2.2.9, 2.3.1.1 | lite | Byte Count, Lower Address, Length, BCM 0; a split ends on the completer's RCB, 128 bytes (the Link Control RCB bit is the Root Port's) |
| `TL.CPL-TC-ATTR` | 2.2.9 | lite | TC and Attr as the request's |
| `TL.CPL-ALL` | 2.3.1 | lite | every non-posted request completed |
| `TL.ORDER` | 2.4.1 | lite | a read returns what the RC wrote before it, or after it (a posted write may pass a read); enabled bytes only |
| `DL.DLLP-CRC` | 3.4.1 | lite | DLLP CRC good |
| `DL.DLLP-TYPE` | 3.4.1 | lite | DLLP type defined, VC0 only |
| `DL.NAK` | 3.5.3.1 | lite | no Nak, but after a TLP the RC sent with a bad LCRC |
| `DL.LCRC` | 3.5.2.1 | lite | LCRC good, or inverted with EDB |
| `DL.SEQ` | 3.5.2.1 | lite | sequence numbers from 0, one up per new TLP |
| `DL.REPLAY` | 3.5.2.1 | lite | a replay only after an RC Nak that asks for one (not one of the newest TLP), or once the replay timer ran out: timed from the oldest unAcked TLP's transmission or the last Ack that advanced, the TLPs after it in the same replay with it; and an unAcked TLP sent again within twice the timer (+100%) |
| `DL.ACK-SEQ` | 3.5.2.2 | lite | an Ack or Nak names a TLP sent, never an older one |
| `DL.ACK-LAT` | 3.5.3.1 | lite | each TLP Acked within the Ack latency limit, in L0 time: the table value (no tolerance, unlike the replay timer), plus a TLP in progress, the Ack itself and the link |
| `DL.DLLP-RSVD` | 3.4.1 | lite | DLLP reserved fields 0 |
| `DL.REPLAY-ORDER` | 3.5.2.1 | lite | a replay starts at the oldest unAcked TLP (after a Nak, the one after its) and goes in order, before any new TLP |
| `DL.BAD-TLP` | 3.5.3.1 | lite | a TLP with a bad LCRC, or with a Receiver Error (an 8b/10b disparity error, 4.2.1.3; serial), is Naked with the last good sequence number, and dropped |
| `DL.DUPLICATE` | 3.5.3.1 | lite | a duplicate TLP (sent again after its Ack) is Acked within the Ack latency limit, not Naked, and dropped (no Completion: `TL.CPL-MATCH`) |
| `DL.REPLAY-NUM` | 3.5.2.1 | lite | REPLAY_NUM rolls over on the 4th replay without an Ack or Nak that advanced: that replay only after the endpoint retrained the link (its TS1) |
| `FC.INIT-ORDER` | 3.3.1 | lite | InitFC1, then InitFC2 (FI1 may end an InitFC1 set early), then UpdateFC once FC_INIT2 can be done; each set P, NP, Cpl in order |
| `FC.INIT-SAME` | 2.6.1.2 | lite | InitFC2 credits equal InitFC1 |
| `FC.INFINITE` | 2.6.1 | lite | an UpdateFC of an infinite type carries 0 |
| `FC.FORWARD` | 2.6.1.2 | lite | a credit limit never moves back |
| `FC.RANGE` | 2.6.1 | lite | at most 127 header and 2047 data credits ahead (not after a Receiver Overflow: the credits are not defined then) |
| `FC.UPDATE-PERIOD` | 2.6.1.2 | lite | an UpdateFC of each finite type at most 30 µs +50% apart |
| `FC.TLP-EARLY` | 3.3.1 | lite | no TLP before the endpoint can have left FC_INIT2: its own InitFC2 sent, or the RC's sent |
| `FC.EP-CREDITS` | 2.6.1.1 | lite | the endpoint's TLPs fit the RC's credits |
| `FC.INIT-MIN` | 2.6.1 | lite | initial data credits: Posted and Completion at least Max_Payload_Size Supported, Non-Posted at least 1, or infinite |
| `FC.CPL-INF` | 2.6.1 | lite | an endpoint advertises infinite Completion credits |
| `FC.RETURN` | 2.6.1.2 | lite | by the end, UpdateFCs returned every credit the RC's TLPs used (an expectation, not a spec rule: the run idles 45 µs first; not after a Receiver Overflow) |
| `CFG.ID` | 7.5.1 | lite | Vendor ID neither FFFFh nor 0000h |
| `CFG.HEADER` | 7.5.1.2 | lite | Header Type 0, Latency Timer 0, Capabilities List 1, Capabilities Pointer >= 40h; reserved bits 0 |
| `CFG.CAP-LIST` | 7.6 | lite | the capability chain ends, no loop; PM and PCIe Capabilities present |
| `CFG.PCIE-CAP` | 7.8.2, 7.8.3 | lite | PCIe Capability version 2 (2.1 hardwires 2h; 1 accepted for a 1.x device at 2.5 GT/s), Endpoint, no slot; MPS Supported defined; Role-Based Error Reporting set, as by every function of PCIe 1.1 on |
| `CFG.MSI-CAP` | 7.7 | lite | MSI Capability, if present: Multiple Message Capable at most 5, MSI Enable and Multiple Message Enable 0 after reset, reserved bits 15:9 0; Message Address bits 1:0 read 0 (all ones written: `CFG.RO`) |
| `CFG.SLOT-PWR` | 7.8.3, 2.2.8.5 | full | Device Capabilities read after a Set_Slot_Power_Limit: Captured Slot Power Limit Value [25:18] and Scale [27:26] are its data's [7:0] and [9:8] (the read cannot pass the posted Message, 2.4.1) |
| `CFG.LINK` | 7.8.6, 7.8.8 | lite | Link Capabilities speed and width defined; Link Status = the trained link |
| `CFG.EXT-CAPS` | 7.9.1 | lite | the extended capability chain from 100h ends (all 0 if none) |
| `CFG.BAR` | 7.5.2.1 | lite | a BAR read after all ones: type defined, size mask contiguous |
| `CFG.RO` | 7.4 | lite | read-only bits keep their value across a write |
| `CFG.RW1C` | 7.4 | lite | RW1C bits that were 1 read 0 after a write of 1, and stay 1 after a write of 0 |
| `CFG.FN` | 7.3.3 | full | a request to a function a single-function device lacks gets UR |
| `PL.FRAMING` | 4.2.2 | lite | no K symbol inside a packet; a DLLP is 8 symbols and ends in END |
| `PL.L0-ONLY` | 4.2.6.4 | lite | no TLP or DLLP from the endpoint's first TS1/TS2 of a training or Recovery until it can be in L0: the RC back in L0, or 16 symbol times and a DLLP after the RC began Configuration.Idle or Recovery.Idle; with Recoveries back to back, also once the RC sent Idle data (its Idle and L0) that long after the endpoint's last TS1/TS2 left it |
| `PL.SPEED` | 4.2.6.4.3 | lite | a speed change up only in a Recovery whose TS2s from the endpoint carried speed_change, to a rate they advertised (down to 2.5 GT/s: also the fallback, 4.2.6.4.2) |
| `PL.TS-FIELDS` | 4.2.4.1 | lite | TS1/TS2: Data Rate bit 1 set, bits 0 and 3-5 0, speed_change not in Polling or Configuration, the same rates there; Training Control 0 but Disable Scrambling (bits 5-7 reserved; Hot Reset, Disable Link and Loopback judged by PL.HOT-RESET, PL.DISABLED, PL.LOOPBACK; no Compliance Receive); after Configuration, the Link and Lane Numbers it set, or PAD once Recovery.RcvrLock may have timed out to Configuration (24 ms) |
| `PL.SKP` | 4.2.7.1 | lite | SKP Ordered Sets: in Polling, Configuration, Recovery (but while the endpoint is electrically idle there) and L0 never more than 1538 + Max_Payload_Size + 28 Symbol Times apart (4.2.7.2), one falling due in Recovery within 1538 + 32 (no packet to wait for); in L0 one per 1180 to 1538 (give or take one per L0 period) |
| `PL.EIOS` | 4.2.4.2 | lite | EIOS from the endpoint, lane 0: only in Recovery, on the way to Recovery.Speed (after TS2s with speed_change, at 2.5 GT/s with 5.0 GT/s on both sides; or, at 5.0 GT/s or back from a changed rate, after RcvrLock timed out with TS1 only, 4.2.6.4.1, or in RcvrCfg, after its TS2, once the RC sent EIOS, 4.2.6.4.3); one at 2.5 GT/s, two in a row at 5.0 GT/s; at least 32 TS2s with speed_change before (counted from its first); then electrically idle until the RC is, and for at least 800 ns after the later EIOS, 6 µs without speed_change (4.2.6.4.2) |
| `PL.IDLE-TO` | 4.2.6.4.4 | lite | Recovery.Idle without Idle data from the RC (`make IDLE_TO=1`): the endpoint times out after 2 ms (-5 us for its earlier start, +5%) to Recovery.RcvrLock, TS1s, not to Detect: the first timeout since L0 (idle_to_rlock_transitioned) |
| `PL.TS-COUNT` | 4.2.6 | lite | the endpoint's own counts, lane 0: at least 1024 TS1 in Polling.Active, before its first TS2 (4.2.6.2.1; 16 if built with `LTSSM_ABBREVIATED`, or N with `-DCHK_POLL_TS1=N`); at least 16 TS2 after one received, before it leaves Polling.Configuration (its first TS1), Configuration.Complete or Recovery.RcvrCfg (on to L0; 4.2.6.2.3, 4.2.6.3.5, 4.2.6.4.3); at least 16 Idle data symbols after one received, before its first TLP or DLLP (4.2.6.3.6, 4.2.6.4.4: the time from its last TS1/TS2, less its SKPs and a DLLP). The checker sees the RC's side: it counts from the RC's first TS2 or Idle data of the phase, so the link's round trip counts too |
| `TL.UR` | 2.3.1 | lite | an unsupported non-posted request gets UR, a supported one never |
| `TL.CRS` | 2.3.1 | lite | CRS only until the first successful Configuration Completion |
| `CFG.ERR-STATUS` | 6.2.5, 6.2.3.2.4, 7.8.5, 7.5.1.2 | lite | Device Status by Figure 6-2 (no AER): a posted request's UR sets UR Detected and Non-Fatal Error Detected; a non-posted one's with Role-Based Error Reporting is Advisory: no severity bit, UR Detected set or clear accepted here (the figure and 7.8.5 differ; `CFG.UR-DETECTED` requires it set); a poisoned posted request: Non-Fatal, or none as Advisory; Bad TLP, Bad DLLP, Replay Timer Timeout: Correctable Error Detected; Data Link Protocol Error, Malformed TLP, Receiver Overflow: Fatal Error Detected; Status Detected Parity Error on every poisoned request |
| `TL.ERR-MSG` | 6.2.5, 7.8.4 | full | error Messages by Figure 6-2 (no AER): ERR_COR only with Correctable Error Reporting Enable, ERR_NONFATAL and ERR_FATAL only with theirs or SERR# Enable; and one within 100 µs of each error the RC caused while it was on (a posted UR also needs UR Reporting Enable or SERR#). Extra ERR_COR are fine: the endpoint sees errors the RC cannot |
| `TL.UR-STATE` | 2.3.1, 7.5.1.1, 5.3.1.4.1, 6.15 | full | memory requests with Memory Space Enable 0 or in D3hot, and AtomicOps to an endpoint without AtomicOp Completer support (Device Capabilities 2, 7.8.15): UR; a posted one dropped, its data never read back; Configuration Requests completed in D3hot |
| `PL.OS-ONLY` | 4.2.6, 4.2.4.1, 4.2.7.1 | lite | in Polling, Configuration and Recovery the endpoint sends ordered sets only, lane 0: none cut short (a TS is 16 symbols; an SKP only at an ordered set boundary), no symbol outside one, but Idle data after its TS2 in Configuration.Idle and Recovery.Idle (4.2.6.3.6, 4.2.6.4.4) and electrical idle after its EIOS |
| `PL.SKP-RX` | 4.2.7.2 | lite | the endpoint takes SKP Ordered Sets of COM and 1 to 5 SKP symbols: no Nak and no Recovery (its TS1) while the RC sends them, and the reads around them complete |
| `TL.MALFORMED` | 2.3, 2.2.2, 2.2.3, 6.2.3.4 | lite | a Malformed TLP (Length or TD not its payload; over Max_Payload_Size; an undefined Fmt/Type; one an optional check drops) is dropped: no Completion, its data never read back; Fatal (`CFG.ERR-STATUS`, `TL.ERR-MSG`) |
| `TL.CPL-RX` | 2.3.2, 7.5.1.2, 2.7.2.2, 2.3.1.1 | lite | the endpoint as Requester: a UR Completion sets Received Master Abort, CA Received Target Abort; a poisoned CplD Detected Parity Error, Master Data Parity Error only with Parity Error Response; a read's data used (written back) only once it completed with SC, in CplDs split on the RCB; never a failed one's, nor an Unexpected Completion's |
| `PL.FRAMING-RX` | 4.2.2, 3.5.3.1 | lite | a TLP from the RC with a framing error (its END sent as PAD) is a Receiver Error: dropped, Naked with the last good sequence number |
| `PL.TS-SHORT` | 4.2.6.4.1, 4.2.4.1 | lite | with the RC's TS cut short (15 symbols), the endpoint leaves Recovery.RcvrLock (its first TS2) only after eight consecutive whole TS1/TS2 from the RC |
| `DL.DOWN` | 2.9.1, 3.2.1 | lite | after LinkUp went 0 (DL_Down): the endpoint's first TLP has sequence number 0 (its retry buffer discarded), nothing from before comes (a Completion for an earlier request, an Ack before the RC's first TLP), flow control from InitFC1 (`FC.INIT-ORDER`) |
| `CFG.RESET` | 6.6.1, 2.9.1, 5.3.1.4 | lite | after a Function reset (LinkUp lost; D3hot to D0 with No_Soft_Reset 0) the first reads show the defaults: Command 10:0, Device Control enables and Max_Payload_Size, MSI Enable 0, PowerState D0; with No_Soft_Reset 1, D3hot to D0 keeps Command and BAR0 |
| `PL.HOT-RESET` | 4.2.6.11 | lite | after the RC's TS1s with Hot Reset: the endpoint's TS1s with Hot Reset and its Link and Lane numbers, and at least 2 ms in Hot Reset after the RC's last (its next TS1/TS2 without the bit) |
| `PL.DISABLED` | 4.2.6.9 | full | after the RC's TS1s with Disable Link: 16 to 32 TS1 with Disable Link, EIOS, electrical idle until the RC leaves Disabled, then training from Detect |
| `PM.L1-ENTRY` | 5.3.2.1 | full | in D3hot (the PMCSR write completed) the endpoint sends PM_Enter_L1 (the tester waits 100 us); none in D0, no PM_Active_State_Request_L1 (ASPM L1 off, 5.4.1.2) |
| `PM.L1-SEQ` | 5.3.2.1, 5.3.2.3 | full | a PM handshake: the first PM_Enter_* only with every endpoint TLP Acked and the PMCSR write completed; then no new TLP; PM_Enter_* at most 32 Symbol Times apart until the RC's PM_Request_Ack; its EIOS only after it; nothing while the RC is in L1 or L2 |
| `PL.L1-EXIT` | 4.2.6.7.2, 5.3.2.2 | full | out of L1 through Recovery: back in L0 with LinkUp held, not through Detect |
| `PM.L23` | 5.3.2.3 | full | after its PME_TO_Ack the endpoint sends PM_Enter_L23 (the tester waits 100 us); never without a PME_TO_Ack |
| `CFG.DEV-NUM` | 7.3.1, 2.2.6.2 | full | a Type 0 Configuration Request to function 0 is completed whatever its Device Number; a write's numbers captured (`TL.CPL-ID`, `TL.REQ-ID`) |
| `TL.RSVD-RX` | 2.3 | lite | a request with reserved header bits set (DW0 byte 1 bits 7, 3, 1) is handled as without them: the write lands, the read completes with its data |
| `DL.RSVD-RX` | 3.4.1, 3.5.2.2 | lite | an Ack with reserved bits set is taken: the TLPs it acknowledges are not sent again; a DLLP of a reserved Type or of VC1-7 (Table 3-1) is discarded without further action: no error logged, no Ack or credit taken from it, the link works on (`DllpRsvd()`) |
| `PL.LOOPBACK` | 4.2.6.10 | full | the endpoint as loopback slave: the RC's Loopback.Active TS1s (N_FTS 1, 2, ...) come back in order, none lost; electrical idle after the RC's EIOS, then Detect |
| `PL.COMPLIANCE` | 4.2.6.2.2, 4.2.8 | full | 24 ms in Polling.Active without the RC out of electrical idle: Polling.Compliance, the compliance pattern; back to Polling.Active when the RC leaves idle (`make COMPLIANCE=1`) |
| `PL.RX-L0S` | 4.2.6.6.1, 5.4.1.1.1 | full | an endpoint that advertises L0s: the RC's Tx_L0s (EIOS, idle, FTS, SKP): no Recovery (the endpoint's TS1) and no Nak, the reads around it complete |
| `TL.CPL-TO` | 2.8, 6.2.7, 7.8.15, 7.8.16 | lite | a request the RC never answers (`CplTimeout()`, `CPL_TO=1`): the first sign of the endpoint's Completion Timeout (Device Status Non-Fatal, ERR_NONFATAL, the request sent again) not before 50 µs after it and by 50 ms (the default range; +0.3 ms for the report); Non-Fatal (Advisory only for a request it sends again, with Role-Based Error Reporting, 6.2.3.2.4.4). Completion Timeout Disable Supported for an endpoint that sent a non-posted request; Device Control 2's Value and Disable 0 at the first read |
| `TL.BE-RX` | 2.2.5, 2.3.1.1 | lite | the endpoint as Completer (`ByteEnables()`): a zero-length read completed with one DW, nothing changed; a zero-length write changes nothing; non-contiguous Byte Enables (1 DW; 2 DW in one QW) write only the enabled bytes, their reads complete |
| `TL.REQ-TAG` | 2.2.6.2 | lite | the endpoint's non-posted requests: a tag none of its outstanding requests has (until the RC's last Completion; one the RC never answers, 50 µs); 0-31 only unless Extended Tag Field Enable is set |
| `TL.MSI-64` | 6.1.4, 7.7 | lite | a Function that interrupts (an Interrupt Pin, an INTx Message, an MSI) has an MSI or MSI-X Capability; a PCI Express Endpoint's MSI Capability is 64 bit Address Capable; with a Message Upper Address set, the MSI goes to the whole address in a 4 DW header, none to its low 32 bits; the one `Msi()` rings comes |
| `CFG.BAR-PF` | 7.5.2.1 | lite | a PCI Express Endpoint's prefetchable memory BAR is 64-bit: every memory BAR's type bits, at its sizing read |
| `TL.CPL-PASS` | 2.4.1 | lite | a read Completion does not pass the endpoint's own earlier posted writes (Table 2-34, D2a): what a register read reports written (`CplPass()`'s count, LitePCIe's loop status) is in the RC's memory as its Completion arrives |
| `CFG.DEV-CTL` | 7.8.4 | lite | Device Control at its first read and after every reset: the error reporting enables, Max_Payload_Size, Phantom Functions Enable, bit 15 0; Max_Read_Request_Size 010b (512 B); Enable Relaxed Ordering and Enable No Snoop 1, or hardwired 0 (a 1 written then reads 0) |
| `PL.PERST` | 4.2.4.7.1, 6.6.1 | lite | a Fundamental Reset in the run (`Perst()`): nothing from the endpoint while PERST# is asserted (after 1 µs: what was on the way); released, its first ordered set or packet a TS1 of Polling (Link and Lane PAD) at 2.5 GT/s (4.2.4.8), within 20 ms (Detect, 6.6.1) |
| `PL.NOISE` | 4.2.4.6, 3.5.2.1 | lite | line noise (`make NOISE=US`) each way, reads outstanding: the link back in L0 within 1 ms of its end, LinkUp held, every read completed; the `PL.`, `DL.` and `FC.` rules not judged from the noise until the link is quiet (a TLP after ones the noise took is dropped, as the RC's receiver drops it, and taken from the replay) |
| `CFG.UR-DETECTED` | 7.8.5, 6.2.6 | lite | Device Status UR Detected set after every Unsupported Request, posted or not, also an Advisory one with Role-Based Error Reporting (required: "regardless of whether error reporting is enabled"); `CFG.ERR-STATUS` takes it set or clear there, as Figure 6-2 ends before it |
| `TL.REQ-D3` | 5.3.1.4.1, 5.3.1.2 | full | no request of the endpoint's own (memory, MSI) in D3hot, Bus Master Enable set or not, from 2 µs after the PMCSR write completed (`ReqD3()`; our choice: 5.3.1.2 and 5.3.1.3 forbid it in D1 and D2 but for PME, 5.3.1.4.1 does not say it of D3hot) |
| `TL.MPS-SUPPORTED` | 7.8.4, 2.2.2 | full | the endpoint's payloads never over Max_Payload_Size Supported, whatever Device Control says; with Device Control above it (`MpsOver()`) a TLP over it is Malformed (`TL.MALFORMED`; our choice: software must not set it so, the spec leaves the rest undefined) |

The `PL.` rules see the ordered sets on lane 0 of an x1 link (the RC model's), and the RC's LTSSM state, not the endpoint's; `PL.SPEED` judges the speed at each return to L0.

**Results.** Against the pcieVHost endpoint here and the EP model in openCologne-PCIE, all 100 rules pass (Loopback at the PIPE only; `TL.REQ-D3` with an endpoint with LitePCIe's DMA only; `PL.NOISE` with `make NOISE=20`) in both modes, at the PIPE, on the serial line and through the speed changes; in openCologne-PCIE under Verilator and Icarus, and over 100 seeds. The first runs found three deviations in the EP model and a bug in pcieVHost's Configuration Requests ([issues 14 to 16](../../1.upstream/README.md#simulation-issues)). The request mix, the unsupported requests, `-O0`/`-O2` builds with UBSan and valgrind, the odd requests (ECRC, poisoned, TC 1-7), the Data Link faults and independent reviews of the code found forty-seven more in pcieVHost: Completions over Max_Payload_Size, Acks and UpdateFCs held behind queued TLPs, accesses refused at a BAR's end or a 4 KB boundary, no RW1C bits, no UR Detected, MRdLk completed by an endpoint, an array one word short, an uninitialised counter in link training, poisoned TLPs taken as good, Completions without the request's TC and attributes, ECRC on by default, no replay timer, no duplicate detection, a Nak with the wrong sequence number, no Data Link Protocol Error, a packet display that rewrote the CRCs it checked, a crash on a packet shorter than its header, SKP Ordered Sets held back by a busy queue or through training, a serial receiver that lost its symbol alignment after electrical idle, no lane polarity inversion, electrical idle hidden at the PIPE, X on the line at start-up, a race one symbol wide between simulators, Configuration that checked lane 0 only at any width, and a Byte Count wrong for non-contiguous Byte Enables ([issues 17 to 69, 97](../../1.upstream/README.md#simulation-issues), 38, 47, 51, 54, 62, 65 and 66 ours). All are fixed or worked around but one limitation we keep. `TL.CRS` is exercised only with openPCIE's `SIM_FAULT=crs`. The faults and the DMA print what they did: here (seed 1) two Naks from the RC, 27 TLPs sent again in 13 replays, 96 endpoint requests with its posted header credits down to 0.

**The checker against broken endpoints.** `make mutants` ([`4.build/mutants.py`](../../4.build/mutants.py)) breaks the endpoint model one way at a time, each in its own copy of the repo, and each run must fail the rule it breaks. Shared by this repo, openPCIE and openCologne-PCIE (`make mutants` in each). The `PL.EIOS` mutants and `pl-skp-recovery` need a Gen2 speed change, `pl-eios-gen1` also openPCIE's `SIM_SPEED_TEST`; elsewhere they print n/a.

| Mutant | The endpoint model | Profile | Must fail |
|---|---|---|---|
| `pl-skp` | sends no SKP Ordered Set | lite | `PL.SKP` |
| `pl-skp-recovery` | sends no SKP Ordered Set in Recovery | lite | `PL.SKP` |
| `pl-skp-train` | sends no SKP Ordered Set in training after a link down (Hot Reset): its EIOS there is taken as electrical idle, its missing SKPs after it are not | lite | `PL.SKP` |
| `pl-ts-fields` | a reserved Training Control bit set | lite | `PL.TS-FIELDS` |
| `pl-eios-count`, `-idle`, `-lock`, `-gen1` | one EIOS at any rate; idle too short; RcvrLock gives up early at Gen2; Recovery.Speed without 5.0 GT/s | lite | `PL.EIOS` |
| `pl-idle-to` | its first Recovery.Idle timeout goes to Detect, not Recovery.RcvrLock (`IDLE_TO=1`) | lite | `PL.IDLE-TO` |
| `pl-ts-count-poll`, `-pcfg`, `-complete`, `-rcvrcfg`, `-cfg-idle`, `-rec-idle` | 1000 TS1 in Polling.Active; 4 TS2 after one received in Polling.Configuration, Configuration.Complete, Recovery.RcvrCfg; L0 after 1 Idle data symbol in Configuration.Idle, Recovery.Idle | lite | `PL.TS-COUNT` |
| `dl-lcrc` | a TLP with a bad LCRC | lite | `DL.LCRC` |
| `dl-dllp-crc` | a DLLP with a bad CRC | lite | `DL.DLLP-CRC` |
| `dl-nak` | Naks a good TLP | lite | `DL.NAK` |
| `dl-ack-lat` | Acks 5000 ticks late | lite | `DL.ACK-LAT` |
| `dl-dup` | sends a TLP again, with no Nak and no timeout | lite | `DL.REPLAY` |
| `fc-update` | no UpdateFC for 50000 ticks | lite | `FC.UPDATE-PERIOD` |
| `tl-err-msg` | sends no error Message | full | `TL.ERR-MSG` |
| `tl-msi` | writes the doorbell's marker after its MSI | lite | `TL.MSI` |
| `tl-msi-en` | sends MSIs with MSI Enable off | lite | `TL.MSI` |
| `tl-ur-state` | completes memory requests with Memory Space Enable 0 or in D3hot | full | `TL.UR-STATE` |
| `tl-malformed` | takes a TLP of an undefined Type or over Max_Payload_Size as good | lite | `TL.MALFORMED` |
| `tl-cpl-rx` | sets no Received Master Abort for a UR Completion | lite | `TL.CPL-RX` |
| `pl-os-only` | sends Idle data between its TS1 in Polling.Active | lite | `PL.OS-ONLY` |
| `pl-skp-rx` | takes SKP Ordered Sets of 3 SKP only: Naks the next TLP | lite | `PL.SKP-RX` |
| `pl-ts-short` | counts a TS cut short | lite | `PL.TS-SHORT` |
| `pl-framing-rx` | drops a TLP with a framing error without a Nak | lite | `PL.FRAMING-RX` |
| `fc-ep-credits` | sends past the RC's credits | lite | `FC.EP-CREDITS` |
| `tl-wr-recovery` | loses a write of more than 1 DW taken in the 2 µs before a Recovery (a TLP cut by the link leaving L0); only `RetrainBurst()` retrains with such writes in flight | lite | `TL.ORDER` |
| `dl-down` | keeps its retry buffer and sequence numbers across a link down | lite | `DL.DOWN` |
| `cfg-reset` | keeps its configuration across a link down | lite | `CFG.RESET` |
| `cfg-d0-reset` | No_Soft_Reset 0, and no Function reset on D3hot to D0 | lite | `CFG.RESET` |
| `pl-hot-reset`, `pl-disabled`, `pl-loopback` | ignores the Hot Reset, Disable Link, Loopback bit (the first and last need `HOT_RESET=1`, `LOOPBACK=1`: this repo's default) | lite: `pl-hot-reset`; full: the other two | `PL.HOT-RESET`, `PL.DISABLED`, `PL.LOOPBACK` |
| `pm-l1-entry` | no L1 in D3hot | full | `PM.L1-ENTRY` |
| `pm-l1-seq` | sends PM_Enter_* with its TLPs not Acked | full | `PM.L1-SEQ` |
| `pm-l23` | no L2/L3 Ready after its PME_TO_Ack | full | `PM.L23` |
| `pl-l1-exit` | leaves L1 through Detect | full | `PL.L1-EXIT` |
| `cfg-dev-num` | a Type 0 Configuration Request to a Device Number but 0: UR | full | `CFG.DEV-NUM` |
| `tl-rsvd-rx` | takes a request with a reserved header bit set for Malformed | lite | `TL.RSVD-RX` |
| `dl-rsvd-rx` | drops an Ack with reserved bits set | lite | `DL.RSVD-RX` |
| `tl-msg-tc` | takes a PM Message on TC 1-7 | full | `TL.MALFORMED` |
| `pl-rx-l0s` | takes an EIOS in L0 for a Recovery | full | `PL.RX-L0S` |
| `pl-compliance` | no compliance pattern in Polling.Compliance (needs `COMPLIANCE=1`) | full | `PL.COMPLIANCE` |
| `tl-cpl-to` | its Completion Timeout after 20 µs | lite | `TL.CPL-TO` |
| `tl-req-tag`, `tl-req-tag-ext` | its fifth read for `CplRx()` on the first one's tag, both outstanding; its read for `CplTimeout()` on tag 37 | lite | `TL.REQ-TAG` |
| `tl-be-rx` | takes a zero-length write as a write of its 4 bytes | lite | `TL.BE-RX` |
| `tl-msi-64` | ignores the Message Upper Address | lite | `TL.MSI-64` |
| `cfg-bar-pf` | BAR0 prefetchable and 32-bit | lite | `CFG.BAR-PF` |
| `tl-cpl-pass` | counts a block of `CplPass()` before its write is queued: a read of the count passes it | lite | `TL.CPL-PASS` |
| `cfg-dev-ctl` | Max_Read_Request_Size 1024 bytes at reset | lite | `CFG.DEV-CTL` |
| `tl-mrrs` | reads 512 bytes at a time, whatever Max_Read_Request_Size says | lite | `TL.LENGTH` |
| `pl-perst` | ignores PERST#: its LTSSM and Data Link Layer go on through it, in L0 after it | lite | `PL.PERST` |
| `pl-noise` | never goes to Recovery: not on the RC's TS1, not on its own REPLAY_NUM rollover (`NOISE=20 GEN=1`) | lite | `PL.NOISE` |

All 61 that apply here fail their rule (2026-12-08; `pl-eios-gen1` n/a). A mutant whose rule fails before the broken model stops the run (a fatal of its own, the time limit) counts as caught.

**The endpoint probe.** Every run ends with `===> Probe:` lines: the endpoint's Data Link timing as the RC sees it, with the link, under the tester's faults. It is openPCIE's `HM_PROBE` turned around: the RC model measures any endpoint. A line shows min to max, the count, and the limit. Ack latency counts the oldest TLP each Ack covers, in L0 all along. Today, x1, seed 1:

| Probe | pcieVHost EP, here (Gen2) | EP model, openCologne-PCIE (Gen1) | our GateMate EP, openCologne-PCIE `A7RC=1` (Gen1) | Limit |
|---|---|---|---|---|
| Ack latency | 84-172 ns Gen1, 40-334 ns Gen2 | 128-716 ns | 720-752 ns | 1688 ns Gen1, 996 ns Gen2, with the link (3.5.3.1) |
| bad LCRC to Nak | 40 ns | 128 ns | no fault (`A7RC=1`) | the Ack latency limit |
| duplicate to Ack | 40 ns | 128 ns | no fault | the Ack latency limit |
| RC Nak to replay | 70 ns | 188 ns | no fault | none: the link and a TLP |
| replay timer, no Nak | 1776-1920 ns (Gen2) | 2940-3228 ns | no fault | 2844 ns Gen1, 1728 ns Gen2, -0%/+100% (3.5.2.1) |
| UpdateFC period | up to 15.0 µs | up to 30.1 µs | up to 31.0 µs | 45 µs: 30 µs +50% (2.6.1.2) |
| read: MRd END to the first CplD END | 62 ns at Gen2, 124 ns at Gen1 (min: a single read) | not measured | not measured | none; max with reads queued |
| posted burst from the RC (1-DW writes) | 83.0 MB/s at Gen2, 41.5 at Gen1 (`BURST=2400`): 100% of the link | not measured | not measured | 83.3 MB/s Gen2, 41.7 Gen1, framing only |

Our EP's tester run, with the faults, ends at the 10 ms limit before the probe prints (openCologne-PCIE [#9](https://github.com/chili-chips/openCologne-PCIE/issues/9)).

**How it runs in openPCIE.** [`tb_rc.sv`](https://github.com/chili-chips/openPCIE/blob/main/5.sim/tb_rc.sv) puts the model in place of the RC_opensource DUT, against the same pcieVHost endpoint (`VUserMain1.cpp`), on a 16-bit x1 PIPE. Resets as in `tb.sv`: PERST# at 1 µs, the endpoint 487 ns later. No RTL, no CPU: the run takes seconds.

- [`VUserMain2.cpp`](VUserMain2.cpp): the model, pcieVHost on node 2. It sets the profile's values, trains the link, starts flow control, then runs our RC firmware ([`3.sw/RC-direct`](https://github.com/chili-chips/openPCIE/blob/main/3.sw/RC-direct)) ported to C++: the ID read, `assign_bars()` (Command off, size each BAR, place it in the window from 0x80000000 or park it), Command on, then the self-test write and read at BAR0. Same Requester ID (0x10EE), bus 1, tags, CRS retry and result markers (`0x0000FACE`: pass).
- Firmware time: each request leaves the hard macro's measured time after the endpoint's last TLP (8.996-14.46 µs, by the firmware's code path), plus about 1 µs at Gen1. The first one 80.958 µs after the model's own L0: the SOC leaves reset at DL_Active, so a late endpoint delays it ([Fault tests](https://github.com/chili-chips/openPCIE/blob/main/5.sim/README.md#fault-tests-the-firmwares-error-paths)). The Completion timeout (2.18 ms) and the CRS retry (374 µs) are the firmware's too. `GetLinkTimeNs()` (`ltssm.c`) counts the time at both rates. It checks every Completion (tag, Requester ID, status, byte count) and the values the firmware reads.
- `SetLinkProfile(LTSSM_PROFILE_ARTIX7_RC)` in `ltssm.c`: the RC's Configuration path. Link and Lane numbers at once, 8 more TS1 in Linkwidth.Accept and Lanenum.Accept, the Autonomous Change bit in Configuration.Complete. The default, `LTSSM_PROFILE_EP`, is the endpoint as before.
- Gen2 (openPCIE's `SIM_GEN=2`, the default; here `GEN=2`, the default at x1): both sides advertise Gen2, and the model starts the change to Gen2 right after InitFC2, as the Artix-7 RC does (1.95 µs after L0). The RC sets the rate: in Recovery.Speed, with both sides idle, the profile writes pcieVHost's `GEN2_CLK` register. Its `Gen2ClkSel` output (now a port of `PIPExN__pcieVHost`) switches the clocks of `tb_rc.sv`.
- openPCIE's `SIM_SPEED_TEST=1`: the endpoint takes the link to Gen1 at the firmware's BAR0 write and back at its BAR1 write. Both changes meet traffic; the model holds its Ack for the BAR0 Completion through Recovery, as the hard macro does (5.520 µs).

Against the hard macro (`tb.x1g1.direct.fst`; the change to Gen2 from `tb.x1g2.direct.fst`), RC transmit as the endpoint sees it:

| Item | Hard macro | RC model |
|---|---|---|
| Before Polling | electrical idle; the first TS1 3.035 µs after PERST# (4.035 µs) | the same: 4.040 µs |
| Disable Scrambling bit in every TS | set: the sim build turns scrambling off (`SIM_PIPE_CODING`) | the same (`CONFIG_LTSSM_TS_CTL`) |
| Configuration TS1, Link = 0: Lane = PAD / Lane = 0 | 15 / 14 | the same |
| Configuration.Complete TS2, Autonomous Change | 24 | the same |
| Configuration.Idle SKP, after the last TS2 starts | 280 ns | 285 ns |
| Last training TS (L0) | 74.099 µs | 74.120 µs |
| N_FTS, credits | 255; P 32/437, NP 12/24 | the same |
| Last training TS to the first InitFC | 657 ns | the same |
| InitFC: DLLP spacing, round, InitFC1 / InitFC2 rounds | 64 ns, 192 ns, 5 / 4 | the same |
| SKP during training | 12, one every 92 TS, the last in Configuration.Idle | the same |
| Ack after the END of an endpoint TLP | 424 ns at Gen1, 212 ns at Gen2 (median); one per TLP | the same |
| Requests: 21, the firmware's order and headers | Gen2: the first 80.958 µs after L0 (155.057 µs); each after the endpoint's last TLP | the same: the first at 155.076 µs, each gap within 8 ns; the last request 0.25 µs later |
| The same at Gen1 | 81.032 µs after L0; each about 1 µs longer, except two: Command = 0 (+812 ns), Command = 6 (+0) | each gap within 40 ns, except those two; the last request 1.6 µs later |
| Change to Gen2 starts, after the last training TS | 2.368 µs, right after InitFC2 | 2.360 µs |
| First UpdateFC, after the end of InitFC; then | 32.77 µs; every 32.77 µs | the same |

The speed changes of openPCIE's `make SIM_SPEED_TEST=1` (`tb.x1g2.direct.speed.fst`, `tb.x1g2.model.speed.fst`), RC transmit, hard macro / RC model:

| Phase | RC starts Gen1→Gen2 | EP starts Gen2→Gen1 | EP starts Gen1→Gen2 |
|---|---|---|---|
| RcvrLock TS1, old rate (with Speed Change) | 13 (12) / 13 (12) | 16 (8) / 16 (8) | 17 (8) / 16 (8) |
| RcvrCfg TS2, old rate | 32 / 32 | 34 / 34 | 34 / 33 |
| Idle, last EIOS to the first TS1 at the new rate | 866 / 856 ns | 1194 / 1200 ns | 858 / 850 ns |
| RcvrLock TS1, new rate | 14 / 17 | 24 / 24 | 15 / 16 |
| RcvrCfg TS2, new rate | 17 / 16 | 17 / 16 | 17 / 16 |
| First TS1 to last TS2 | 4.87 / 4.77 µs | 5.41 / 5.31 µs | 5.18 / 4.99 µs |

EIOS counts compare since the PIPE PHY model keeps the line idle under TxElecIdle ([issue 54](../../1.upstream/README.md#simulation-issues)): 2 at Gen2, 1 at Gen1, on both. A fixed model bug: when the EP's EIOS came first, the model changed the rate before its own EIOS reached the EP, so the EP waited out its 6 µs idle timeout.

## Host profiles: the CPU behind the RC

`Stream()`'s `===> CPU` lines measure what a CPU gets from the endpoint by load and store. By default the RC is an ideal host: a read leaves the moment the last one is back, writes go back to back. A real host adds its own time, so its PIO rates are lower. A host profile puts that time in, so the lines match a board.

`make RC_HOST=<name>` (`A7RC_HOST`, read at run time; another project passes the variable, e.g. openCologne-PCIE's `run-perf.sh RC_HOST=rpi_cm5`). Each setting can also be set on its own, over the profile:

| Setting | Default | What it does | Where the model spends it |
|---|---|---|---|
| `A7RC_HOST_RD_NS` | 0 | ns the host adds to each CPU read's round trip | before the read leaves the RC (the CPU, its interconnect, the root port); the Completion reaches the CPU at once |
| `A7RC_HOST_RD_INFLIGHT` | 1 | CPU reads in flight when it reads an array of 4- or 8-byte words; above 1, a further line: `reads, N in flight` | the CPU issues a read whenever fewer than N are in its hands; each leaves `A7RC_HOST_RD_NS` later. Tags as the other reads: free ones, at most 32. 64-byte reads stay one at a time (a CPU does not overlap them) |
| `A7RC_HOST_WR_NS` | 0 | the least time from one CPU posted write to the next | before each write; a write longer on the link than this (64 bytes) still runs at the line's rate |

The profiles, one table in [`VUserMain2.cpp`](VUserMain2.cpp) (`host_profiles[]`; a new host is one more row):

| `RC_HOST` | Host | `RD_NS` | `RD_INFLIGHT` | `WR_NS` |
|---|---|---|---|---|
| `none` (default) | an ideal host: every line as before | 0 | 1 | 0 |
| `rpi_cm5` | a Cortex-A76 host (Raspberry Pi CM5), Gen1 x1 | 950 | 5 | 204 |

A profile other than `none`, or a setting, prints `===> RC model: host ...` first. The probe read behind the writes (the end of the write timing) gets no host time, so the write rate is the host's issue rate.

**Where `rpi_cm5` comes from.** Measured on a board: a Cortex-A76 host (Raspberry Pi CM5), Gen1 x1, openCologne-PCIE at 31.25 MHz, the same RTL as the simulation (build 0 · 1 · 1, BAR2). Reads one at a time took 2.2, 2.3 and 3.0 µs per 4-, 8- and 64-byte read, about 0.95 µs more than the ideal host's 1.25, 1.38 and 2.05 µs at every size: `RD_NS`. Reading an array, the CPU took 511 ns per 4-byte and 530 ns per 8-byte read (Device memory): about 4.3 of the board's round trips in flight; the model needs 5 to match, as its reads in flight wait on each other a little more. It never overlapped two 64-byte (write-combined) reads. Writes: at most about 4.9 million a second (198-208 ns each) at 4, 8 and 16 bytes: `WR_NS`; 64-byte write-combined writes ran at the line's rate. The fit, openCologne-PCIE `run-perf.sh PLUS_EDUBOS5=0 PLUS_BAR2_BURSTPIO=1 PLUS_DMA=1`, BAR2, MB/s, both Max_Payload_Size:

| CPU access | Board | `none` | `rpi_cm5` | `rpi_cm5` vs board |
|---|---|---|---|---|
| 4-byte reads, one at a time | 1.8 | 3.21 | 1.81 | +1 % |
| 8-byte reads, one at a time | 3.5 | 5.81 | 3.47 | -1 % |
| 64-byte reads, one at a time | 21.2 | 31.26 | 21.50 | +1 % |
| 4-byte reads, in flight | 7.8 | – | 8.10 | +4 % |
| 8-byte reads, in flight | 15.1 | – | 15.47-15.53 | +3 % |
| 4-byte writes | 19.6 | 40.20-41.24 | 19.83-19.89 | +1 % |
| 8-byte writes | 39.2 | 62.02 | 39.47-39.48 | +1 % |
| 64-byte writes (write-combined) | the line's rate | 177.53 | 177.19-177.70 | the same |

## Profiles: lite and full

`make PROFILE=lite|full` (`A7RC_PROFILE`, read at run time). The default is full: in this repo's regression, and in another project's run unless it sets `A7RC_PROFILE`. The consumer chooses.

- **The line:** what a Linux host uses with an endpoint driver. Lite is enumeration and the Type 0 header, BAR sizing and placement, Command and Status, the PCI Express Capability fields Linux reads and writes (MPS, MRRS, Link Status), MSI, D0 and D3hot as `pci_set_power_state()` uses them, all a working link needs (training, Ack/Nak, replay, flow control, SKP, Recovery, speed change), the TLP rules of requests and Completions, the error handling of an endpoint without AER (UR, CA, Malformed, Device Status), and the resets Linux does (Hot Reset from `pci_reset_secondary_bus()`; FLR only if advertised). Full is all the rest.
- **Under lite:** a full-only rule prints `full only, not judged` (`-` as its checks, so `make regress` does not count it unchecked); full-only stimulus prints `not tried: full profile only`; a full-only mutant is n/a. The summary line names the profile.
- **openCologne-PCIE targets lite:** a minimal yet functional endpoint that keeps the FPGA for the application.

Full only, and why:

| Rule or stimulus | Why full |
|---|---|
| `TL.ECRC`; ECRC in `Odd()` and `Faults()` | Linux turns ECRC on only for a device with AER (`pcie_set_ecrc_checking()`) |
| `TL.ERR-MSG` | Linux sets the error reporting enables in Device Control only for a device with an AER Capability (`pci_aer_init()`), so an endpoint without one sends no error Message. Device Status (`CFG.ERR-STATUS`) stays lite |
| `TL.UR-STATE`, `UrState()` | Linux sends no memory request with Memory Space Enable 0 or to a device in D3hot (the driver suspends it first), and no AtomicOp to an endpoint |
| `CFG.FN`, function 1 in `CfgSweep()` | Linux reads functions 1-7 only when Header Type says multi-function (`pci_scan_slot()`) |
| `CFG.DEV-NUM`, Device Numbers in `RxRules()` | below a Root Port Linux scans Device 0 only (`only_one_child()`) |
| IO, MRdLk, Type 1, Vendor-Defined Messages in `Unsupported()` | no IO BAR, so no IO window; Linux takes no locks; Type 1 goes to bridges; no VDMs to an endpoint. The read and write outside the BARs stay lite: a Root Port's window is 1 MB granular |
| `TL.PME-ACK`, `PM.L23`; PME_Turn_Off and L2/L3 Ready in `Messages()`; PM and Error Messages on TC 1-7 in `Malformed()` | PME_Turn_Off comes from the platform on system suspend only; the Root Port goes on after its timeout without the Ack |
| `CFG.SLOT-PWR`; Unlock and the Ignored Messages in `Messages()` | Linux never reads the captured slot power, and sends no Unlock or Attention Messages. Set_Slot_Power_Limit itself stays lite: a Root Port with a slot sends it at every DL_Up |
| `PM.L1-ENTRY`, `PM.L1-SEQ`, `PL.L1-EXIT` | D3hot as Linux uses it needs PMCSR and the way back to D0 (`PmL1()` stays lite); L1 there only saves power (project decision) |
| `PL.DISABLED`, Link Disable in `LinkReset()` | Linux sets Link Disable only in `pciehp`, on a hot-plug slot |
| `PL.LOOPBACK`, `PL.COMPLIANCE` | test modes; no OS path to them |
| `PL.RX-L0S`, `RxL0s()` | Linux enables L0s only where both ends advertise it (`pcie_aspm`) |
| `Odd()` | a Linux host's MMIO is TC0, without Relaxed Ordering or No Snoop, not poisoned; it never poisons a Configuration Write |
| `Overflow()`, `NoSkp()`, the Configuration Read on TC 1 in `Malformed()` | optional checks (2.6.1.2, 4.2.6.5, 6.2.3.4): a Root Port keeps to the credits, sends SKP, and Configuration Requests on TC0 |
| INTx (no rule yet) | MSI only (project decision) |

## On the serial line

In openPCIE, `make run RC=model IFACE=serial` runs the same model on a 1-bit line per lane each way (x1, or x4 with `SIM_LANES=4`), in [`tb_rc_serial.sv`](https://github.com/chili-chips/openPCIE/blob/main/5.sim/tb_rc_serial.sv): both sides are upstream's `PcieVhostSerial` ([`pcieVHost.sv`](../../1.upstream/vip/pcievhost/verilog/pcieVHost/pcieVHost.sv), with `Serialiser.sv` and `clkmux.sv` from its `verilog/lib`). The C model does 8b/10b and scrambling, as on hardware, and the Disable Scrambling bit is clear. Electrical idle is a constant 0 on the line. This is the level the GateMate SerDes BFM takes.

- `Gen2Clk = 1`: the wrappers take the Gen2 clocks (500 MHz, 5 GHz) and halve them at Gen1; `GEN2_CLK` selects. (Upstream's `generate` drove the bit clock twice with `Gen2Clk = 0`: issue 58.)
- Each side switches its own clocks, so the endpoint profile now writes `GEN2_CLK` in Recovery.Speed too. On a PIPE its `Gen2ClkSel` is left open.
- Gen2 and Gen1 PASS; the Gen2 run changes the link to Gen2 on the serial line.
- openPCIE's `USRSIMOPTS="--define DUMP_VCD"` dumps each side's 10-bit symbols and transaction taps (`tb.x1g2.model.serial.fst`); add `--define DUMP_LINE` for the 1-bit line, a few G events a second.

RC transmit, PIPE / serial: the same sequence. The endpoint now sees the RC's electrical idle and starts training at 4.03 µs (1.51 µs on the PIPE), so the counts the RC takes from its partner shift a little:

| Item | PIPE | Serial |
|---|---|---|
| First training TS | 4.040 µs | 4.025 µs |
| Polling.Active TS1 | 17 | 18 |
| Configuration TS1 Lane = PAD / Lane = 0, TS2 | 15 / 14, 24 | the same |
| Last training TS (L0) | 74.120 µs | 74.041 µs |
| First InitFC, Gen2 change, after L0 | 657 ns, 2.360 µs | 634 ns, 2.324 µs |
| DLLPs: InitFC1 / InitFC2 rounds, UpdateFC P / NP, Ack | 5 / 4, 8 / 8, 20 | the same |
| TLPs | 21 | 21 |

The Artix-7's own serial timing (its GTP: latency, electrical idle, receiver detection) is not measured: the model puts its PIPE behaviour on an ideal serialiser.

## Driving another project's EP

openCologne-PCIE runs this model as the only host of its co-simulation, against its GateMate EP RTL (`make run EP=rtl`) and its EP model (`EP=model`), at the PIPE or, with `IFACE=serial`, on the serial line, through Cologne Chip's PIPE logic and the GateMate SerDes BFM ([its 5.sim README](https://github.com/chili-chips/openCologne-PCIE/tree/main/5.sim#the-host-openpcies-artix-7-rc-model)). It takes from [openPCIE_BFM](https://github.com/chili-chips/openPCIE_BFM), as openPCIE does, `VUserMain2.cpp`, `a7rc_check.cpp` and `.h`, `ltssm.c`, `pcievhost-speed.patch` and `vproc-coroutine.patch`; what it expects of that EP, IDs and BAR sizes, comes from there (`-DA7RC_EP_EXPECT`). With `-DA7RC_PIPE_SCRAMBLE` it scrambles at the PIPE too, as the lab RC: openCologne-PCIE sets it for its EP RTL.

- The model starts the change to Gen2 only when the EP advertised Gen2, as the Artix-7 RC does; the GateMate EP is Gen1.
- Its first run found two EP issues: one InitFC set of each kind (legal; the model completes FC init on it, upstream's pcieVHost hangs), and an UpdateFC-NP that lowered the header limit from 32 to 9 after the first Configuration Read (the model stops, PCIe 2.1, 2.6.1). With the second fixed there, the run passes, at the PIPE and on the serial line.
- In the tester mode, the EP Naks every TLP after the first of a back-to-back run: 58 Naks for 16 TLPs. The first Nak crashed pcieVHost ([issue 13](../../1.upstream/README.md#simulation-issues)); with that fixed, the replays deliver all 16, and the data checks.

--------------------
#### End of Document
