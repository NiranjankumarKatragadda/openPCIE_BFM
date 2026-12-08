# LTSSM support code for _pcieVHost_

This source code in this directory is a _partial_ implementation model of the PCIE LTSSM link training state machine. It is incomplete but can power up from electrically idle to the link up L0 state.

It is not part of the _pcievhost_ proper and sits on top of the API provided by the model. It can be used by the user code and, in this repo's self-test is compiled into the `libuser.a` library that `5.sim-regression/Makefile` builds (in `work/<SIM>/<config>/`), along with the user-provided source code.

Our additions (`ltssm-openpcie.patch` against upstream's `ltssm.c.orig`; the API in `ltssm.h`): speed changes and Recovery from L0 (`LinkIdle()`, `ChangeLinkSpeed()`, `RetrainLink()`), the Artix-7 RC profile, the substates' timeouts, and the states upstream only sketched:

- Hot Reset, Disabled, Loopback (4.2.6.9-4.2.6.11): directed from Recovery.Idle (`HotResetLink()`, `DisableLink()`, `LoopbackLink()`) or entered on two TS1s with the bit; a loopback slave echoes its receiver (`SetLoopback()`).
- LinkUp lost (`SetLinkDownMonitor()`, `GetLinkDowns()`): the Data Link Layer reset (`ResetDll()`), flow control again once back in L0.
- L1 and L2/L3 Ready as `LinkIdle()`'s resting states (`LinkEnterL1()`, `LinkEnterL2()`); a Downstream Port answers the partner's PM_Enter_L1/L23 (`PmRespond()`); Tx_L0s (`LinkTxL0s()`); Polling.Compliance after 24 ms in Polling.Active without the partner (`SendCompliance()`).