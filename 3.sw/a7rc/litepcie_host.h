// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// litepcie_host.h: LitePCIe's DMA as its Linux driver (litepcie.ko) and
// litepcie_util dma_test see it, for the RC model's tester (LitePcie() in
// VUserMain2.cpp): the register layout of a LiteX build (csr.h) and the
// in-bank offsets and descriptor bits of the driver (config.h).
//
// An endpoint with a LitePCIe-compatible DMA says where these registers
// start in its BAR0: EP_LITEPCIE_CSR, in its usercode (0 for a LiteX build,
// 0x8000 for openCologne-PCIE). Without it the stage is left out.
//==========================================================================

#ifndef LITEPCIE_HOST_H
#define LITEPCIE_HOST_H

// Banks, from EP_LITEPCIE_CSR (LiteX's 0x800 paging)
#define LP_CTRL_RESET          0x0000u   // write 1: reset (the driver, at probe)
#define LP_CTRL_SCRATCH        0x0004u   // 0x12345678 after reset
#define LP_PHY_LINK_STATUS     0x1000u   // [0] link up
#define LP_PHY_MSI_ENABLE      0x1004u
#define LP_PHY_BUS_MASTER      0x100cu
#define LP_PHY_MAX_REQUEST     0x1010u   // bytes
#define LP_PHY_MAX_PAYLOAD     0x1014u   // bytes
#define LP_MSI_ENABLE          0x1800u   // one bit per IRQ
#define LP_MSI_CLEAR           0x1804u
#define LP_MSI_VECTOR          0x1808u
#define LP_IDENTIFIER          0x3800u   // a string, one byte a word, NUL-terminated
#define LP_DMA0                0x4000u   // DMA channel 0

// In a DMA bank (config.h): the Writer at 0x00, the Reader at 0x20
#define LP_DMA_WRITER          0x00u
#define LP_DMA_READER          0x20u
#define LP_DMA_ENABLE          0x00u
#define LP_DMA_TABLE_VALUE_HI  0x04u     // flags and length
#define LP_DMA_TABLE_VALUE_LO  0x08u     // address [31:0]
#define LP_DMA_TABLE_WE        0x0cu     // address [63:32]; the write pushes the descriptor
#define LP_DMA_LOOP_PROG_N     0x10u     // 0 Prog, 1 Loop
#define LP_DMA_LOOP_STATUS     0x14u     // [31:16] loop count, [15:0] index
#define LP_DMA_LEVEL           0x18u
#define LP_DMA_FLUSH           0x1cu     // write 1: table reset
#define LP_DMA_LOOPBACK        0x40u

#define LP_DMA_IRQ_DISABLE     (1u << 24)
#define LP_DMA_LAST_DISABLE    (1u << 25)

// IRQ numbers (soc.h of a LiteX build: names in order)
#ifndef LP_READER_IRQ
#define LP_READER_IRQ          0
#endif
#ifndef LP_WRITER_IRQ
#define LP_WRITER_IRQ          1
#endif

#define LP_SCRATCH_RESET       0x12345678u

#endif
