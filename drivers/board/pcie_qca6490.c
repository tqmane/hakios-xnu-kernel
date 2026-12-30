// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SM8350 PCIe0 RC + QMP PHY + QCA6490 Wi-Fi Stage 1 bring-up (OnePlus 9 Pro / LE2120).
 *
 * Gated on boot-arg `wifi_pcie=1..9` (default 0 = complete no-op):
 *   1  Map MMIO, resolve RPMh VRM/ARC resources, log initial GDSC/vote/GPIO state
 *   2  Configure GPIOs, enable QCA6490 VRM rails via RPMh, raise WLAN_EN
 *   3  Enable gcc_pcie_0_gdsc, PCIe0 clocks, pulse BCRs, program PARF
 *   4  Run 75-entry QMP PHY init sequence, enable pipe clock, wait for PHY READY
 *   5  Deassert PERST#, program iATU0 + DWC RC, enable LTSSM, wait for LINK UP
 *   6  Poll EP config space (17cb:1103), assign BAR0, read MHI/BHI/SOC_HW_VER/MSI caps
 *   7  Program PARF BDF-to-SID, APPS SMMU (0x1c00/0x1c01), 10 MiB DMA pool, load FW
 *   8  BHI SBL upload -> MHI READY/M0 -> BHIe full FW upload -> EE=AMSS (Mission Mode)
 *   9  Start MHI IPCR channels 20/21, send QRTR v1 HELLO, dump replies/services
 *
 * Optional boot-args:
 *   wifi_pcie_msi=1  Program EP MSI capability to dummy IOVA page after SMMU setup
 *   wifi_fw_v2=1     Force amss20.bin (override SOC_HW_VERSION major check)
 *   wifi_fw_v1=1     Force amss.bin   (override SOC_HW_VERSION major check)
 *
 * Hardware addresses, clocks, resets, supplies, GPIOs, and the 75-entry QMP PHY
 * sequence come from the phone's live FDT and the Lahaina kernel sources
 * (gcc-lahaina.c, pinctrl-lahaina.c, pci-msm.c, mhi_boot.c, cnss2/pci.c).
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/board/input.h>
#include <sys/board/qrtr.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "board.h"
#include "cmd_db.h"
#include "kernel.h"
#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "qrtr_frame.h"
#include "smmu.h"
#include "time.h"

extern uint64_t kvtophys(vm_offset_t va);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern lck_mtx_t hakios_smmu_lock;
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void hakios_qmi_set_transport(const struct hakios_qrtr_ops *ops);
extern int hakios_lx_start(void);
extern void hakios_lx_stop(void);
extern void hakios_lx_net_early(void);
extern uint32_t hakios_wifi_option(const char *name);
extern void hakios_wifi_join_given(void);

/* Dedicated exact 32-bit MMIO accessors for APPS SMMU (Gunyah EL2 hypervisor trap). */
static uint32_t __attribute__((noinline))
smmu_rd(vm_offset_t addr)
{
	uint32_t val;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (val) : "r" (addr) : "memory");
	return val;
}

static void __attribute__((noinline))
smmu_wr(vm_offset_t addr, uint32_t val)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (val), "r" (addr) : "memory");
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
dcache_civac(vm_offset_t va, size_t len)
{
	vm_offset_t p = va & ~(vm_offset_t)63u;
	vm_offset_t end = va + len;

	while (p < end) {
		__asm__ volatile ("dc civac, %0" : : "r" (p) : "memory");
		p += 64u;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static volatile bool quiescing;
static volatile bool stopping;
static volatile bool thread_running;

/* Spin when quiescing (other cores stopped, interrupts off); sleep otherwise. */
static void
pcie_wait_us(uint32_t us)
{
	if (quiescing) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}
#define sleep_us pcie_wait_us
#include "rpmh.h"
#undef sleep_us

static vm_offset_t tlmm;
#define HAKIOS_TLMM tlmm
#include "tlmm.h"

/* ---- SM8350 / LE2120 PCIe0 & QCA6490 constants ---------------------------------------------------- */

#define GCC_BASE                        0x00100000UL
#define GCC_SIZE                        0x00100000UL
#define GCC_APCS_CLOCK_BRANCH_ENA_VOTE  0x52000u
#define GCC_APCS_CLOCK_BRANCH_ENA_VOTE2 0x52008u
#define GCC_APCS_GDSC_VOTE_CTRL         0x52128u
#define GCC_PCIE_0_BCR                  0x6b000u
#define GCC_PCIE_0_GDSCR                0x6b004u
#define GCC_PCIE_0_SLV_Q2A_AXI_CBCR     0x6b010u
#define GCC_PCIE_0_SLV_AXI_CBCR         0x6b014u
#define GCC_PCIE_0_CFG_AHB_CBCR         0x6b024u
#define GCC_PCIE_0_AUX_CBCR             0x6b028u
#define GCC_PCIE_0_PIPE_CBCR            0x6b030u
#define GCC_PCIE_0_PHY_RCHNG_CMD_RCGR   0x6b03cu
#define GCC_PCIE_0_PHY_RCHNG_CFG_RCGR   0x6b040u
#define GCC_PCIE_0_PIPE_CLK_SRC         0x6b054u
#define GCC_PCIE_0_AUX_CMD_RCGR         0x6b058u
#define GCC_PCIE_0_AUX_CFG_RCGR         0x6b05cu
#define GCC_PCIE_0_LINK_DOWN_BCR        0x6c014u
#define GCC_PCIE_0_PHY_BCR              0x6c01cu
#define GCC_PCIE_0_CLKREF_EN            0x8c004u
#define GCC_AGGRE_NOC_PCIE_TBU_CBCR     0x9000cu

#define GDSCR_SW_COLLAPSE               (1u << 0)
#define GDSCR_PWR_ON                    (1u << 31)

#define VOTE0_PCIE_BITS                 ((1u << 11) | (1u << 12) | (1u << 18) | (1u << 19))
#define VOTE2_PCIE_PRE_PIPE             ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5))
#define VOTE2_PCIE_PIPE                 (1u << 4)
#define VOTE2_PCIE_ALL                  (VOTE2_PCIE_PRE_PIPE | VOTE2_PCIE_PIPE)

#define GPIO_WLAN_EN                    64u
#define GPIO_PERST                      94u
#define GPIO_CLKREQ                     95u
#define GPIO_WAKE                       96u

#define PARF_PHYS                       0x01c00000UL
#define PARF_SIZE                       0x00003000UL
#define PARF_SYS_CTRL                   0x0000u
#define PARF_PM_CTRL                    0x0020u
#define PARF_PM_STTS                    0x0024u
#define PARF_PHY_CTRL                   0x0040u
#define PARF_MHI_CLOCK_RESET_CTRL       0x0174u
#define PARF_AXI_MSTR_WR_ADDR_HALT      0x01a8u
#define PARF_LTSSM                      0x01b0u
#define PARF_INT_ALL_MASK               0x022cu
#define PARF_DBI_BASE_ADDR              0x0350u
#define PARF_SLV_ADDR_SPACE_SIZE        0x0358u
#define PARF_DEVICE_TYPE                0x1000u
#define PARF_BDF_TO_SID_TABLE_N         0x2000u
#define PARF_BDF_TO_SID_CFG             0x2c00u
#define PCIE0_SMMU_SID_RC               0x1c00u
#define PCIE0_SMMU_SID_EP               0x1c01u

/* APPS SMMU (SMMUv2, Gunyah-trapped). */
#define APPS_SMMU_PHYS                  0x15000000UL
#define SMMU_SGFSYNR0                   0x050u
#define SMMU_SCTLR_ON                   (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define SMMU_PTE_NC                     (3ull | (0ull << 2) | (1ull << 6) | (2ull << 8) | (1ull << 10) | (1ull << 11))

/* Contiguous IOVA pool inside cnss_pci_iommu_group (0xa0000000..0xafffffff). */
#define WIFI_IOVA_BASE                  0xa0000000ULL
#define WIFI_IOVA_LIMIT                 0xafffffffULL
#define WIFI_CHUNK_BYTES                (512u * 1024u)
#define WIFI_POOL_CHUNKS                20u
#define WIFI_POOL_BYTES                 (WIFI_POOL_CHUNKS * WIFI_CHUNK_BYTES) /* 10 MiB */
#define WIFI_L3_TABLES                  5u                                    /* 5 * 2 MiB = 10 MiB */

#define OFF_SBL_BUF                     0x000000u
#define OFF_MHI_BASE                    0x080000u
#define OFF_CHAN_CTXT                   (OFF_MHI_BASE + 0x0000u)  /* 128 * 44 B = 5632 B (8 KiB) */
#define OFF_ER_CTXT                     (OFF_MHI_BASE + 0x2000u)  /* 3 * 44 B */
#define OFF_CMD_CTXT                    (OFF_MHI_BASE + 0x3000u)  /* 1 * 44 B */
#define OFF_CMD_RING                    (OFF_MHI_BASE + 0x4000u)  /* 128 * 16 B = 2048 B */
#define OFF_ER0_RING                    (OFF_MHI_BASE + 0x5000u)  /* 32 * 16 B = 512 B */
#define OFF_ER1_RING                    (OFF_MHI_BASE + 0x6000u)  /* 256 * 16 B = 4096 B */
#define OFF_ER2_RING                    (OFF_MHI_BASE + 0x7000u)  /* 32 * 16 B = 512 B */
#define OFF_CH20_RING                   (OFF_MHI_BASE + 0x8000u)  /* 32 * 16 B = 512 B (OUTBOUND) */
#define OFF_CH21_RING                   (OFF_MHI_BASE + 0x9000u)  /* 32 * 16 B = 512 B (INBOUND) */
#define OFF_BHI_VEC                     (OFF_MHI_BASE + 0xa000u)  /* 32 * 16 B = 512 B */
#define OFF_DUMMY_MSI                   (OFF_MHI_BASE + 0xb000u)  /* 4 KiB */
#define OFF_CH20_TX_BUF                 (OFF_MHI_BASE + 0x10000u) /* 8 * 16 KiB = 128 KiB */
#define OFF_CH21_RX_BUF                 (OFF_MHI_BASE + 0x30000u) /* 8 * 16 KiB = 128 KiB */
#define OFF_BHIE_SEG_BASE               0x100000u                 /* 16 * 512 KiB = 8 MiB */
#define WIFI_MAX_FW_BYTES               (16u * WIFI_CHUNK_BYTES)
#define WIFI_SBL_MAX_BYTES              WIFI_CHUNK_BYTES
#define WIFI_SEG_BYTES                  WIFI_CHUNK_BYTES
#define WIFI_CHAN_CTXT_COUNT            128u
#define WIFI_CMD_RING_ELS               128u
#define WIFI_ER0_RING_ELS               32u
#define WIFI_ER1_RING_ELS               256u
#define WIFI_ER2_RING_ELS               32u
#define WIFI_IPCR_RING_ELS              32u
#define WIFI_IPCR_BUFS                  8u
#define WIFI_IPCR_BUF_SIZE              16384u

#define SMMU_BLOCK_NC                   (1ull | (0ull << 2) | (1ull << 6) | (2ull << 8) | (1ull << 10) | (1ull << 11))
#define WIFI_RADIO_IOVA_START           0xa1000000ULL
#define WIFI_RADIO_IOVA_END             0xb0000000ULL
#define WIFI_EXTRA_L3_MAX               64u

#define WLFW_SERVICE_ID                 0x45u
#define HAKIOS_QRTR_MAX                 8192u
#define QMI_WLFW_IND_REGISTER_REQ       0x0020u
#define QMI_WLFW_CAP_REQ                0x0024u
#define QMI_WLFW_HOST_CAP_REQ           0x0034u
#define QMI_WLFW_REQUEST_MEM_IND        0x0035u
#define QMI_CTL_RESP                    2u
#define QMI_CTL_IND                     4u

#define PHY_PHYS                        0x01c06000UL
#define PHY_SIZE                        0x00002000UL
#define PHY_STATUS_OFF                  0x0214u
#define PHY_STATUS_BIT                  6u
#define PHY_POWER_DOWN_OFF              0x0240u

#define DM_CORE_PHYS                    0x60000000UL
#define DM_CORE_SIZE                    0x00001000UL
#define DM_CMD_STATUS                   0x0004u
#define DM_BUS_NUM                      0x0018u
#define DM_MEM_BASE_LIMIT               0x0020u
#define DM_PCIE20_CAP                   0x0070u
#define DM_LINKCTRLSTATUS               0x0080u
#define DM_ACK_F_ASPM_CTRL              0x070cu
#define DM_GEN3_GEN2_CTRL               0x080cu
#define DM_AUX_CLK_FREQ                 0x0b40u
#define DM_ELBI_SYS_STTS                0x0f28u
#define ELBI_XMLH_LINK_UP               0x0400u
#define LINKSTA_DLL_ACTIVE              (1u << 29)

#define IATU_PHYS                       0x60001000UL
#define IATU_SIZE                       0x00001000UL
#define IATU_CTRL1(n)                   ((n) * 0x200u + 0x00u)
#define IATU_CTRL2(n)                   ((n) * 0x200u + 0x04u)
#define IATU_LBAR(n)                    ((n) * 0x200u + 0x08u)
#define IATU_UBAR(n)                    ((n) * 0x200u + 0x0cu)
#define IATU_LAR(n)                     ((n) * 0x200u + 0x10u)
#define IATU_LTAR(n)                    ((n) * 0x200u + 0x14u)
#define IATU_UTAR(n)                    ((n) * 0x200u + 0x18u)

#define CONF_PHYS                       0x60100000UL
#define CONF_SIZE                       0x00001000UL

#define BAR0_WIN_PHYS                   0x60400000UL
#define BAR0_WIN_SIZE                   0x00200000UL

/* MHI, BHI, and BHIe register offsets inside BAR0. */
#define MHI_MHIREGLEN                   0x000u
#define MHI_MHIVER                      0x008u
#define MHI_MHICFG                      0x010u
#define MHI_CHDBOFF                     0x018u
#define MHI_ERDBOFF                     0x020u
#define MHI_BHIOFF                      0x028u
#define MHI_BHIEOFF                     0x02cu
#define MHI_MHICTRL                     0x038u
#define MHI_MHISTATUS                   0x048u
#define MHI_CCABAP_LOWER                0x058u
#define MHI_CCABAP_HIGHER               0x05cu
#define MHI_ECABAP_LOWER                0x060u
#define MHI_ECABAP_HIGHER               0x064u
#define MHI_CRCBAP_LOWER                0x068u
#define MHI_CRCBAP_HIGHER               0x06cu
#define MHI_CRDB_LOWER                  0x070u
#define MHI_CRDB_HIGHER                 0x074u
#define MHI_CTRLBASE_LOWER              0x080u
#define MHI_CTRLBASE_HIGHER             0x084u
#define MHI_CTRLLIMIT_LOWER             0x088u
#define MHI_CTRLLIMIT_HIGHER            0x08cu
#define MHI_DATABASE_LOWER              0x098u
#define MHI_DATABASE_HIGHER             0x09cu
#define MHI_DATALIMIT_LOWER             0x0a0u
#define MHI_DATALIMIT_HIGHER            0x0a4u
#define MHI_SOC_HW_VERSION              0x224u

#define MHI_DEV_WAKE_DB                 127u
#define MHI_STATE_M0                    2u
#define MHI_EE_PBL                      0u
#define MHI_EE_SBL                      1u
#define MHI_EE_AMSS                     2u
#define MHI_ER_TYPE_VALID               1u
#define MHI_CH_STATE_DISABLED           0u
#define MHI_CH_STATE_ENABLED            1u
#define MHI_BRSTMODE_DISABLE            2u
#define MHI_CH_TYPE_OUTBOUND            1u
#define MHI_CH_TYPE_INBOUND             2u
#define MHI_CMD_TYPE_START              18u
#define MHI_PKT_TYPE_TRANSFER           2u
#define MHI_PKT_TYPE_STATE_CHANGE_EV    0x20u
#define MHI_PKT_TYPE_CMD_COMPL_EV       0x21u
#define MHI_PKT_TYPE_TX_EV              0x22u
#define MHI_PKT_TYPE_EE_EV              0x40u

#define BHI_VER_MIN                     0x000u
#define BHI_VER_MAJ                     0x004u
#define BHI_IMGADDR_LOW                 0x008u
#define BHI_IMGADDR_HIGH                0x00cu
#define BHI_IMGSIZE                     0x010u
#define BHI_IMGTXDB                     0x018u
#define BHI_INTVEC                      0x020u
#define BHI_EXECENV                     0x028u
#define BHI_STATUS                      0x02cu
#define BHI_ERRCODE                     0x030u
#define BHI_ERRDBG1                     0x034u
#define BHI_ERRDBG2                     0x038u
#define BHI_ERRDBG3                     0x03cu
#define BHI_SERIALNU                    0x040u
#define BHI_STATUS_SUCCESS              2u
#define BHI_STATUS_ERROR                3u

#define BHIE_TXVECADDR_LOW              0x02cu
#define BHIE_TXVECADDR_HIGH             0x030u
#define BHIE_TXVECSIZE                  0x034u
#define BHIE_TXVECDB                    0x03cu
#define BHIE_TXVECSTATUS                0x044u
#define BHIE_TXVEC_XFER_COMPL           2u
#define BHIE_TXVEC_ERROR                3u

/* MHI contexts and descriptors (matching Linux mhi_internal.h, 44 / 16 bytes). */
struct mhi_event_ctxt {
	uint32_t cfg;       /* [7:0] rsvd, [15:8] intmodc, [31:16] intmodt */
	uint32_t ertype;
	uint32_t msivec;
	uint64_t rbase;
	uint64_t rlen;
	uint64_t rp;
	uint64_t wp;
} __attribute__((packed, aligned(4)));

struct mhi_chan_ctxt {
	uint32_t cfg;       /* [7:0] chstate, [9:8] brstmode, [15:10] pollcfg */
	uint32_t chtype;
	uint32_t erindex;
	uint64_t rbase;
	uint64_t rlen;
	uint64_t rp;
	uint64_t wp;
} __attribute__((packed, aligned(4)));

struct mhi_cmd_ctxt {
	uint32_t reserved[3];
	uint64_t rbase;
	uint64_t rlen;
	uint64_t rp;
	uint64_t wp;
} __attribute__((packed, aligned(4)));

struct mhi_tre {
	uint64_t ptr;
	uint32_t dword[2];
};

struct bhi_vec_entry {
	uint64_t dma_addr;
	uint64_t size;
};

_Static_assert(sizeof(struct mhi_event_ctxt) == 44, "mhi_event_ctxt must be 44 bytes");
_Static_assert(sizeof(struct mhi_chan_ctxt) == 44, "mhi_chan_ctxt must be 44 bytes");
_Static_assert(sizeof(struct mhi_cmd_ctxt) == 44, "mhi_cmd_ctxt must be 44 bytes");
_Static_assert(sizeof(struct mhi_tre) == 16, "mhi_tre must be 16 bytes");
_Static_assert(sizeof(struct bhi_vec_entry) == 16, "bhi_vec_entry must be 16 bytes");

/* Verbatim 75-entry QMP PHY init sequence from LE2120 live FDT qcom,phy-sequence. */
static const struct {
	uint16_t off;
	uint8_t val;
} qmp_phy_seq[75] = {
	{ 0x240, 0x03 }, { 0x094, 0x08 }, { 0x154, 0x34 }, { 0x16c, 0x08 }, { 0x058, 0x0f },
	{ 0x0a4, 0x42 }, { 0x110, 0x24 }, { 0x11c, 0x03 }, { 0x118, 0xb4 }, { 0x10c, 0x02 },
	{ 0x1bc, 0x11 }, { 0x0bc, 0x82 }, { 0x0d4, 0x03 }, { 0x0d0, 0x55 }, { 0x0cc, 0x55 },
	{ 0x0b0, 0x1a }, { 0x0ac, 0x0a }, { 0x0c4, 0x68 }, { 0x0e0, 0x02 }, { 0x0dc, 0xaa },
	{ 0x0d8, 0xab }, { 0x0b8, 0x34 }, { 0x0b4, 0x14 }, { 0x158, 0x01 }, { 0x074, 0x06 },
	{ 0x07c, 0x16 }, { 0x084, 0x36 }, { 0x078, 0x06 }, { 0x080, 0x16 }, { 0x088, 0x36 },
	{ 0x1b0, 0x1e }, { 0x1ac, 0xca }, { 0x1b8, 0x18 }, { 0x1b4, 0xa2 }, { 0x050, 0x07 },
	{ 0x010, 0x01 }, { 0x01c, 0x31 }, { 0x020, 0x01 }, { 0x024, 0xde }, { 0x028, 0x07 },
	{ 0x030, 0x4c }, { 0x034, 0x06 }, { 0xee4, 0x20 }, { 0xe84, 0x75 }, { 0xe90, 0x3f },
	{ 0x115c, 0x7f }, { 0x1160, 0xff }, { 0x1164, 0xbf }, { 0x1168, 0x3f }, { 0x116c, 0xd8 },
	{ 0x1170, 0xdc }, { 0x1174, 0xdc }, { 0x1178, 0x5c }, { 0x117c, 0x34 }, { 0x1180, 0xa6 },
	{ 0x1190, 0x34 }, { 0x10d8, 0x07 }, { 0xe3c, 0x1d }, { 0xe40, 0x0c }, { 0x10dc, 0x00 },
	{ 0x104c, 0x08 }, { 0x1050, 0x08 }, { 0x1044, 0xf0 }, { 0x11a4, 0x38 }, { 0x10cc, 0xf0 },
	{ 0x0694, 0x00 }, { 0x0654, 0x00 }, { 0x06a8, 0x0f }, { 0x0048, 0x90 }, { 0x0620, 0xc1 },
	{ 0x0388, 0x77 }, { 0x0398, 0x0b }, { 0x02dc, 0x05 }, { 0x0200, 0x00 }, { 0x0244, 0x03 },
};

/* RPMh VRM rails: first 4 are exclusive, last 4 are shared with Bluetooth. */
static const struct {
	const char *name;
	uint32_t mv;
	bool bt_shared;
} vrm_rails[8] = {
	{ "smpe2",  952u,  false },
	{ "smpb10", 1800u, false },
	{ "ldob5",  880u,  false },
	{ "ldob6",  1200u, false },
	{ "smpb11", 952u,  true  },
	{ "smpc1",  1880u, true  },
	{ "smpb12", 1352u, true  },
	{ "ldoe7",  2800u, true  },
};

/* ---- driver state --------------------------------------------------------------------------------- */

static LCK_GRP_DECLARE(pcie_lock_group, "hakios-pcie-qca6490");
static LCK_MTX_DECLARE(tell_lock, &pcie_lock_group);
static LCK_MTX_DECLARE(state_lock, &pcie_lock_group);

static vm_offset_t gcc_base, db_base, rsc_base, parf_base, phy_base;
static vm_offset_t dm_base, iatu_base, conf_base, bar0_base;
static vm_offset_t smmu_base, smmu_second_base, smmu_ctx_base;

static uint32_t rail_addr[8];
static bool rail_voted[8];
static uint32_t cx_lvl_addr;

static uint32_t saved_gdscr, saved_gdsc_vote, saved_vote0, saved_vote2, saved_clkref;
static uint32_t saved_pipe_src;
static bool gdsc_touched, clocks_touched, phy_touched, pins_touched, parf_touched;
static bool bdf_sid_programmed, smmu_on, mhi_started;
static uint32_t smmu_match_rc, smmu_match_ep, smmu_ctx;
static uint32_t smmu_old_smr_rc, smmu_old_s2cr_rc;
static uint32_t smmu_old_smr_ep, smmu_old_s2cr_ep;
static uint32_t smmu_old_sctlr;
static vm_offset_t smmu_tables;
static vm_offset_t extra_l3_tables[WIFI_EXTRA_L3_MAX];
static uint32_t extra_l3_count;
static uint64_t radio_iova_next = WIFI_RADIO_IOVA_START;
static vm_offset_t pool_chunks[WIFI_POOL_CHUNKS];

static uint32_t mhi_chdboff, mhi_erdboff, mhi_bhioff, mhi_bhieoff;
static uint32_t soc_major_ver;
static uint32_t msi_cap_off, msi_mmc;
static bool msi_is_64;
static const uint8_t *fw_data;
static uint64_t fw_size;
static bool fw_owned;
static uint32_t er_rp_idx[3];
static uint32_t cmd_wp_idx, ch20_wp_idx, ch21_wp_idx;
static uint32_t ch20_tx_posted;
static volatile uint32_t ch20_tx_done;
static volatile bool mhi_amss_up, ipcr_open, ath11k_running;
static volatile bool qrtr_thread_wanted, qrtr_thread_running;
static thread_t qrtr_thread_is;

static LCK_MTX_DECLARE(qrtr_lock, &pcie_lock_group);
static LCK_MTX_DECLARE(qrtr_tx_lock, &pcie_lock_group);
static LCK_MTX_DECLARE(qrtr_calling, &pcie_lock_group);

struct pcie_qrtr_server {
	bool there;
	uint32_t service, instance, node, port;
};
struct hakios_qrtr_port {
	uint32_t number;
	hakios_qrtr_receive_t receive;
	hakios_qrtr_server_t server;
	void *context;
	struct {
		bool asked, fresh;
		uint32_t service, instance;
	} lookups[4];
};
static struct pcie_qrtr_server qrtr_servers[32];
static struct hakios_qrtr_port qrtr_ports[8];
static uint32_t qrtr_next_port = 0x4000u;
static uint32_t qrtr_peer;
static uint32_t qrtr_hellos;
static uint32_t qrtr_tx_logged, qrtr_rx_logged;

static uint32_t bt_active;
static uint32_t target_step;
static uint32_t want_msi, force_fw_v1, force_fw_v2;
static bool started;
static bool torn_down;

static void
tell(const char *format, ...) __printflike(1, 2);

static void
tell(const char *format, ...)
{
	char line[384];
	va_list list;
	int prefix_len, body_len;

	prefix_len = snprintf(line, sizeof(line), "pcie-qca6490: ");
	va_start(list, format);
	body_len = vsnprintf(line + prefix_len, sizeof(line) - (size_t)prefix_len, format, list);
	va_end(list);
	(void)body_len;

	if (!quiescing) {
		lck_mtx_lock(&tell_lock);
	}
	for (const char *c = line; *c != '\0'; c++) {
		loader_log_putc(*c);
	}
	printf("%s", line);
	if (!quiescing) {
		lck_mtx_unlock(&tell_lock);
	}
}

static bool
wait_branch(uint32_t cbcr_off, const char *name, uint32_t timeout_us)
{
	for (uint32_t waited = 0; waited < timeout_us; waited += 50) {
		uint32_t v = rd(gcc_base + cbcr_off);

		if ((v & (1u << 31)) == 0 || (v & (1u << 1)) != 0) {
			return true;
		}
		pcie_wait_us(50);
	}
	tell("branch %s (%#x) did not clear halt: %#x\n", name, cbcr_off, rd(gcc_base + cbcr_off));
	return false;
}

static bool
config_rcg(uint32_t cmd_off, uint32_t cfg_off, uint32_t cfg_val, const char *name)
{
	wr(gcc_base + cfg_off, cfg_val);
	wr(gcc_base + cmd_off, rd(gcc_base + cmd_off) | 1u);
	for (uint32_t waited = 0; waited < 1000; waited += 10) {
		if ((rd(gcc_base + cmd_off) & 1u) == 0) {
			return true;
		}
		pcie_wait_us(10);
	}
	tell("RCG %s (%#x) update timed out: cmd=%#x cfg=%#x\n",
	    name, cmd_off, rd(gcc_base + cmd_off), rd(gcc_base + cfg_off));
	return false;
}

static void
pulse_bcr(uint32_t bcr_off, const char *name)
{
	uint32_t v = rd(gcc_base + bcr_off);

	wr(gcc_base + bcr_off, v | 1u);
	pcie_wait_us(1000);
	wr(gcc_base + bcr_off, v & ~1u);
	pcie_wait_us(1000);
	tell("pulsed BCR %s (%#x) -> %#x\n", name, bcr_off, rd(gcc_base + bcr_off));
}

static bool
rpmh_write_triplet(uint32_t addr, uint32_t mv, uint32_t enable, uint32_t mode)
{
	uint32_t addrs[3] = { addr, addr + 4u, addr + 8u };
	uint32_t vals[3]  = { mv, enable, mode };
	const char *problem;

	if (!quiescing) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc_base, hakios_board()->rpmh.tcs_offset, addrs, vals, 3);
	if (!quiescing) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		tell("RPMh write to %#x failed: %s\n", addr, problem);
		return false;
	}
	return true;
}

static bool
rpmh_disable_rail(uint32_t addr)
{
	uint32_t en_addr = addr + 4u;
	uint32_t zero = 0u;
	const char *problem;

	if (!quiescing) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc_base, hakios_board()->rpmh.tcs_offset, &en_addr, &zero, 1);
	if (!quiescing) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		tell("RPMh disable %#x failed: %s\n", addr, problem);
		return false;
	}
	return true;
}

static void
iatu_program(unsigned region, uint32_t ctrl1, uint32_t lbar, uint32_t ubar,
    uint32_t lar, uint32_t ltar, uint32_t utar)
{
	wr(iatu_base + IATU_CTRL2(region), 0u);
	wr(iatu_base + IATU_CTRL1(region), ctrl1);
	wr(iatu_base + IATU_LBAR(region), lbar);
	wr(iatu_base + IATU_UBAR(region), ubar);
	wr(iatu_base + IATU_LAR(region), lar);
	wr(iatu_base + IATU_LTAR(region), ltar);
	wr(iatu_base + IATU_UTAR(region), utar);
	wr(iatu_base + IATU_CTRL2(region), 0x80000000u);
}

static uint8_t
pcie_crc8_msb(const uint8_t *data, unsigned len)
{
	uint8_t crc = 0;

	for (unsigned i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

static vm_offset_t
pool_va(uint32_t off)
{
	return pool_chunks[off / WIFI_CHUNK_BYTES] + (off % WIFI_CHUNK_BYTES);
}

static void
smmu_check_fault(const char *when)
{
	uint32_t fsr, gf, far_lo, far_hi, fsynr0, gfsynr0, gfsynr1;

	if (!smmu_on || smmu_base == 0 || smmu_ctx_base == 0) {
		return;
	}
	fsr = smmu_rd(smmu_ctx_base + SMMU_CB_FSR);
	gf = smmu_rd(smmu_base + SMMU_SGFSR);
	if ((fsr & SMMU_FSR_ALL) == 0 && gf == 0) {
		tell("smmu (%s): 0 faults (ctx=%u)\n", when, smmu_ctx);
		return;
	}
	far_lo = smmu_rd(smmu_ctx_base + SMMU_CB_FAR);
	far_hi = smmu_rd(smmu_ctx_base + SMMU_CB_FAR + 4u);
	fsynr0 = smmu_rd(smmu_ctx_base + SMMU_CB_FSYNR0);
	gfsynr0 = smmu_rd(smmu_base + SMMU_SGFSYNR0);
	gfsynr1 = smmu_rd(smmu_base + SMMU_SGFSYNR1);
	tell("smmu (%s): FAULT ctx=%u fsr=%#x far=%#llx fsynr0=%#x sgfsr=%#x sgfsynr0=%#x sgfsynr1=%#x\n",
	    when, smmu_ctx, fsr, ((uint64_t)far_hi << 32) | far_lo, fsynr0, gf, gfsynr0, gfsynr1);
	smmu_wr(smmu_ctx_base + SMMU_CB_FSR, SMMU_FSR_ALL);
}

static void
mhi_ring_db(uint32_t db_off, uint64_t wp)
{
	wr(bar0_base + db_off + 4u, (uint32_t)(wp >> 32));
	wr(bar0_base + db_off, (uint32_t)wp);
}

static const uint8_t *
load_root_fw(const char *name, uint64_t *out_size)
{
	char path[128];
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attr;
	uint8_t *data;
	int left = 0, err;

	if (rootvnode == NULLVP) {
		return NULL;
	}
	snprintf(path, sizeof(path), "/fw/%s", name);
	if (vnode_lookup(path, 0, &vnode, context) != 0) {
		return NULL;
	}
	VATTR_INIT(&attr);
	VATTR_WANTED(&attr, va_data_size);
	if (vnode_getattr(vnode, &attr, context) != 0 ||
	    attr.va_data_size == 0 || attr.va_data_size > WIFI_MAX_FW_BYTES) {
		vnode_put(vnode);
		return NULL;
	}
	data = kalloc_data(attr.va_data_size, Z_WAITOK);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	err = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attr.va_data_size, 0,
	    UIO_SYSSPACE, 0, vfs_context_ucred(context), &left, vfs_context_proc(context));
	vnode_put(vnode);
	if (err != 0 || left != 0) {
		tell("root fw %s read error=%d left=%d\n", path, err, left);
		kfree_data(data, attr.va_data_size);
		return NULL;
	}
	*out_size = attr.va_data_size;
	return data;
}

static void
er_ring_info(unsigned er, uint32_t *off_out, uint32_t *els_out)
{
	static const uint32_t offs[3] = { OFF_ER0_RING, OFF_ER1_RING, OFF_ER2_RING };
	static const uint32_t els[3]  = { WIFI_ER0_RING_ELS, WIFI_ER1_RING_ELS, WIFI_ER2_RING_ELS };

	*off_out = offs[er];
	*els_out = els[er];
}

static unsigned
drain_er(unsigned er, bool log_events, uint32_t *seen_cmd_chid, uint32_t *seen_cmd_code,
    uint32_t *seen_tx_chid, uint32_t *seen_tx_len, uint64_t *seen_tx_ptr)
{
	struct mhi_event_ctxt *er_ctxt = (struct mhi_event_ctxt *)pool_va(OFF_ER_CTXT);
	uint32_t ring_off, els, count = 0;
	struct mhi_tre *ring;

	er_ring_info(er, &ring_off, &els);
	ring = (struct mhi_tre *)pool_va(ring_off);

	for (unsigned guard = 0; guard < els; guard++) {
		uint32_t idx = er_rp_idx[er];
		struct mhi_tre *ev = &ring[idx];
		uint32_t type, code, chid, len;
		uint64_t ptr, next_wp;

		dcache_civac((vm_offset_t)ev, sizeof(*ev));
		type = (ev->dword[1] >> 16) & 0xffu;
		if (type == 0u) {
			break;
		}
		ptr = ev->ptr;
		code = (ev->dword[0] >> 24) & 0xffu;
		len = ev->dword[0] & 0xffffu;
		chid = (ev->dword[1] >> 24) & 0xffu;

		if (log_events) {
			tell("ER%u[%u]: type=%#x code=%#x chid=%u len=%u ptr=%#llx d0=%#x d1=%#x\n",
			    er, idx, type, code, chid, len, (unsigned long long)ptr,
			    ev->dword[0], ev->dword[1]);
		}
		if (type == MHI_PKT_TYPE_CMD_COMPL_EV && seen_cmd_code != NULL) {
			*seen_cmd_code = code;
			if (seen_cmd_chid != NULL) {
				*seen_cmd_chid = chid;
			}
		} else if (type == MHI_PKT_TYPE_TX_EV && seen_tx_chid != NULL) {
			*seen_tx_chid = chid;
			if (seen_tx_len != NULL) {
				*seen_tx_len = len;
			}
			if (seen_tx_ptr != NULL) {
				*seen_tx_ptr = ptr;
			}
		}

		ev->ptr = 0;
		ev->dword[0] = 0;
		ev->dword[1] = 0;
		FlushPoC_DcacheRegion((vm_offset_t)ev, sizeof(*ev));

		next_wp = WIFI_IOVA_BASE + ring_off + (uint64_t)idx * sizeof(struct mhi_tre);
		er_rp_idx[er] = (idx + 1u) % els;
		er_ctxt[er].wp = next_wp;
		FlushPoC_DcacheRegion((vm_offset_t)&er_ctxt[er], sizeof(struct mhi_event_ctxt));
		mhi_ring_db(mhi_erdboff + 8u * er, next_wp);
		count++;
		if (type == MHI_PKT_TYPE_TX_EV && seen_tx_chid != NULL) {
			break;
		}
	}
	return count;
}

/* ---- teardown ------------------------------------------------------------------------------------- */

static void
teardown(const char *why)
{
	if (!started || torn_down) {
		return;
	}
	torn_down = true;
	tell("teardown (%s)\n", why);

	if (ath11k_running && !quiescing) {
		hakios_lx_stop();
		ath11k_running = false;
	}
	qrtr_thread_wanted = false;
	if (!quiescing) {
		for (unsigned ms = 0; qrtr_thread_running && ms < 2000u; ms += 10u) {
			sleep_ms(10);
		}
	}
	ipcr_open = false;
	mhi_amss_up = false;

	if (mhi_started && bar0_base != 0) {
		uint32_t ctrl;

		if (mhi_chdboff != 0u) {
			mhi_ring_db(mhi_chdboff + 8u * MHI_DEV_WAKE_DB, 0ULL);
		}
		wr(bar0_base + MHI_MHICTRL, 1u << 1); /* MHI RESET */
		for (unsigned ms = 0; ms < 50; ms++) {
			ctrl = rd(bar0_base + MHI_MHICTRL);
			if ((ctrl & (1u << 1)) == 0 || ctrl == 0xffffffffu) {
				break;
			}
			pcie_wait_us(1000);
		}
		mhi_started = false;
	}
	if (bdf_sid_programmed && parf_base != 0) {
		wr(parf_base + PARF_BDF_TO_SID_CFG, rd(parf_base + PARF_BDF_TO_SID_CFG) | 1u);
		bdf_sid_programmed = false;
	}
	if (smmu_on && smmu_base != 0 && smmu_ctx_base != 0) {
		if (!quiescing) {
			lck_mtx_lock(&hakios_smmu_lock);
		}
		smmu_wr(smmu_base + SMMU_SMR(smmu_match_ep), smmu_old_smr_ep);
		smmu_wr(smmu_base + SMMU_S2CR(smmu_match_ep), smmu_old_s2cr_ep);
		smmu_wr(smmu_base + SMMU_SMR(smmu_match_rc), smmu_old_smr_rc);
		smmu_wr(smmu_base + SMMU_S2CR(smmu_match_rc), smmu_old_s2cr_rc);
		smmu_wr(smmu_ctx_base + SMMU_CB_SCTLR, smmu_old_sctlr);
		smmu_on = false;
		if (!quiescing) {
			lck_mtx_unlock(&hakios_smmu_lock);
		}
		tell("SMMU ctx %u restored\n", smmu_ctx);
	}
	if (fw_owned && fw_data != NULL && !quiescing) {
		void *buf = (void *)(uintptr_t)fw_data;

		kfree_data(buf, fw_size);
		fw_data = NULL;
		fw_size = 0;
		fw_owned = false;
	}

	if (pins_touched && tlmm != 0) {
		gpio_set(GPIO_PERST, false);
		pcie_wait_us(1000);
		gpio_set(GPIO_WLAN_EN, false);
	}
	if (parf_touched && parf_base != 0) {
		wr(parf_base + PARF_LTSSM, rd(parf_base + PARF_LTSSM) & ~(1u << 8));
	}
	if (phy_touched && phy_base != 0) {
		wr(phy_base + PHY_POWER_DOWN_OFF, 0u);
	}
	if (clocks_touched && gcc_base != 0) {
		uint32_t clear0 = VOTE0_PCIE_BITS & ~saved_vote0;
		uint32_t clear2 = VOTE2_PCIE_ALL & ~saved_vote2;

		wr(gcc_base + GCC_PCIE_0_PIPE_CLK_SRC, 2u); /* BI_TCXO */
		if (clear2 != 0) {
			wr(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE2,
			    rd(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE2) & ~clear2);
		}
		if (clear0 != 0) {
			wr(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE,
			    rd(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE) & ~clear0);
		}
		if ((saved_clkref & 1u) == 0) {
			wr(gcc_base + GCC_PCIE_0_CLKREF_EN, rd(gcc_base + GCC_PCIE_0_CLKREF_EN) & ~1u);
		}
	}
	if (gdsc_touched && gcc_base != 0) {
		if ((saved_gdscr & GDSCR_SW_COLLAPSE) != 0) {
			wr(gcc_base + GCC_PCIE_0_GDSCR, rd(gcc_base + GCC_PCIE_0_GDSCR) | GDSCR_SW_COLLAPSE);
		}
		if ((saved_gdsc_vote & 1u) != 0) {
			wr(gcc_base + GCC_APCS_GDSC_VOTE_CTRL, rd(gcc_base + GCC_APCS_GDSC_VOTE_CTRL) | 1u);
		}
	}
	if (!quiescing && rsc_base != 0) {
		for (int i = 7; i >= 0; i--) {
			if (!rail_voted[i]) {
				continue;
			}
			if (vrm_rails[i].bt_shared && bt_active != 0) {
				tell("keeping BT-shared rail %s on (bt=%u)\n", vrm_rails[i].name, bt_active);
				continue;
			}
			if (rpmh_disable_rail(rail_addr[i])) {
				rail_voted[i] = false;
				tell("rail %s off\n", vrm_rails[i].name);
			}
		}
	}
}

/* ---- steps 1..6 ----------------------------------------------------------------------------------- */

static bool
step1_map_and_inspect(void)
{
	const struct hakios_board *b = hakios_board();
	const struct cmd_db_header *hdr;

	if (b->pins.tlmm == 0 || b->rpmh.cmd_db == 0 || b->rpmh.cmd_db_size == 0 || b->rpmh.rsc == 0) {
		tell("step 1: board is missing tlmm/cmd_db/rsc addresses\n");
		return false;
	}
	gcc_base = ml_io_map(GCC_BASE, GCC_SIZE);
	tlmm = ml_io_map(b->pins.tlmm, TLMM_SIZE);
	db_base = ml_io_map_wcomb(b->rpmh.cmd_db, b->rpmh.cmd_db_size);
	rsc_base = ml_io_map(b->rpmh.rsc, 0x10000UL);
	parf_base = ml_io_map(PARF_PHYS, PARF_SIZE);
	phy_base = ml_io_map(PHY_PHYS, PHY_SIZE);
	dm_base = ml_io_map(DM_CORE_PHYS, DM_CORE_SIZE);
	iatu_base = ml_io_map(IATU_PHYS, IATU_SIZE);
	conf_base = ml_io_map(CONF_PHYS, CONF_SIZE);
	bar0_base = ml_io_map(BAR0_WIN_PHYS, BAR0_WIN_SIZE);
	if (!gcc_base || !tlmm || !db_base || !rsc_base || !parf_base ||
	    !phy_base || !dm_base || !iatu_base || !conf_base || !bar0_base) {
		tell("step 1: MMIO mapping failed\n");
		return false;
	}

	hdr = (const struct cmd_db_header *)db_base;
	if (!hakios_cmd_db_valid(hdr)) {
		tell("step 1: invalid cmd-db\n");
		return false;
	}
	for (unsigned i = 0; i < 8; i++) {
		uint32_t addr = hakios_cmd_db_address(hdr, b->rpmh.cmd_db_size, vrm_rails[i].name);

		if (addr == 0 || ((addr >> 16) & 0xfu) != 4u) {
			tell("step 1: RPMh VRM %s not found or wrong kind (addr=%#x)\n", vrm_rails[i].name, addr);
			return false;
		}
		rail_addr[i] = addr;
		tell("step 1: VRM %s -> %#x (%u mV%s)\n",
		    vrm_rails[i].name, addr, vrm_rails[i].mv, vrm_rails[i].bt_shared ? ", bt-shared" : "");
	}
	cx_lvl_addr = hakios_cmd_db_address(hdr, b->rpmh.cmd_db_size, "cx.lvl");
	tell("step 1: ARC cx.lvl -> %#x (kind %u)\n", cx_lvl_addr, (cx_lvl_addr >> 16) & 0xfu);

	saved_gdscr = rd(gcc_base + GCC_PCIE_0_GDSCR);
	saved_gdsc_vote = rd(gcc_base + GCC_APCS_GDSC_VOTE_CTRL);
	saved_vote0 = rd(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE);
	saved_vote2 = rd(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE2);
	saved_clkref = rd(gcc_base + GCC_PCIE_0_CLKREF_EN);
	saved_pipe_src = rd(gcc_base + GCC_PCIE_0_PIPE_CLK_SRC);

	tell("step 1: initial gdscr=%#x gdsc_vote=%#x vote0=%#x vote2=%#x clkref=%#x pipe_src=%#x\n",
	    saved_gdscr, saved_gdsc_vote, saved_vote0, saved_vote2, saved_clkref, saved_pipe_src);
	tell("step 1: initial gpio64(wlan_en)=%#x/%#x gpio94(perst)=%#x/%#x gpio95(clkreq)=%#x/%#x gpio96(wake)=%#x/%#x\n",
	    rd(GPIO_CFG(GPIO_WLAN_EN)), rd(GPIO_IO(GPIO_WLAN_EN)),
	    rd(GPIO_CFG(GPIO_PERST)), rd(GPIO_IO(GPIO_PERST)),
	    rd(GPIO_CFG(GPIO_CLKREQ)), rd(GPIO_IO(GPIO_CLKREQ)),
	    rd(GPIO_CFG(GPIO_WAKE)), rd(GPIO_IO(GPIO_WAKE)));
	tell("step 1: done\n");
	return true;
}

static bool
step2_power_and_gpio(void)
{
	pins_touched = true;
	gpio_output(GPIO_PERST, false, PULL_DOWN, 2);
	gpio_output(GPIO_WLAN_EN, false, PULL_DOWN, 2);
	gpio_configure(GPIO_CLKREQ, 1, PULL_UP, 2, false);
	gpio_configure(GPIO_WAKE, 0, PULL_UP, 2, false);

	for (unsigned i = 0; i < 8; i++) {
		if (!rpmh_write_triplet(rail_addr[i], vrm_rails[i].mv, 1u, 7u)) {
			tell("step 2: failed enabling %s (%u mV)\n", vrm_rails[i].name, vrm_rails[i].mv);
			return false;
		}
		rail_voted[i] = true;
		tell("step 2: rail %s %u mV ON\n", vrm_rails[i].name, vrm_rails[i].mv);
	}
	sleep_ms(10);
	gpio_set(GPIO_WLAN_EN, true);
	sleep_ms(20);
	tell("step 2: WLAN_EN high (io=%#x), PERST# low (io=%#x); done\n",
	    rd(GPIO_IO(GPIO_WLAN_EN)), rd(GPIO_IO(GPIO_PERST)));
	return true;
}

static bool
step3_clocks_and_parf(void)
{
	uint32_t gdscr;
	bool pwr_on = false;

	gdsc_touched = true;
	wr(gcc_base + GCC_PCIE_0_GDSCR, saved_gdscr & ~GDSCR_SW_COLLAPSE);
	for (uint32_t waited = 0; waited < 1000; waited += 50) {
		if ((rd(gcc_base + GCC_PCIE_0_GDSCR) & GDSCR_PWR_ON) != 0) {
			pwr_on = true;
			break;
		}
		pcie_wait_us(50);
	}
	if (!pwr_on) {
		tell("step 3: gdscr=%#x not on after 1ms; clearing APCS gdsc_vote (was %#x)\n",
		    rd(gcc_base + GCC_PCIE_0_GDSCR), rd(gcc_base + GCC_APCS_GDSC_VOTE_CTRL));
		wr(gcc_base + GCC_APCS_GDSC_VOTE_CTRL, saved_gdsc_vote & ~1u);
		for (uint32_t waited = 0; waited < 10000; waited += 100) {
			if ((rd(gcc_base + GCC_PCIE_0_GDSCR) & GDSCR_PWR_ON) != 0) {
				pwr_on = true;
				break;
			}
			pcie_wait_us(100);
		}
	}
	gdscr = rd(gcc_base + GCC_PCIE_0_GDSCR);
	tell("step 3: gdscr=%#x gdsc_vote=%#x (pwr_on=%d)\n",
	    gdscr, rd(gcc_base + GCC_APCS_GDSC_VOTE_CTRL), pwr_on);
	if (!pwr_on) {
		tell("step 3: gcc_pcie_0_gdsc failed to power on\n");
		return false;
	}

	clocks_touched = true;
	wr(gcc_base + GCC_PCIE_0_PIPE_CLK_SRC, 0u); /* pcie_0_pipe_clk */
	if (!config_rcg(GCC_PCIE_0_AUX_CMD_RCGR, GCC_PCIE_0_AUX_CFG_RCGR, 0u, "pcie_0_aux")) {
		return false;
	}
	/* GPLL0 (src 1), div 6 => hid_div = 2*6 - 1 = 11 => 100 MHz */
	if (!config_rcg(GCC_PCIE_0_PHY_RCHNG_CMD_RCGR, GCC_PCIE_0_PHY_RCHNG_CFG_RCGR,
	    (1u << 8) | 11u, "pcie_0_phy_rchng")) {
		return false;
	}

	wr(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE, rd(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE) | VOTE0_PCIE_BITS);
	wr(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE2,
	    (rd(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE2) & ~VOTE2_PCIE_PIPE) | VOTE2_PCIE_PRE_PIPE);
	wr(gcc_base + GCC_PCIE_0_CLKREF_EN, rd(gcc_base + GCC_PCIE_0_CLKREF_EN) | 1u);

	wait_branch(GCC_PCIE_0_SLV_Q2A_AXI_CBCR, "slv_q2a_axi", 5000);
	wait_branch(GCC_PCIE_0_SLV_AXI_CBCR, "slv_axi", 5000);
	wait_branch(GCC_PCIE_0_CFG_AHB_CBCR, "cfg_ahb", 5000);
	wait_branch(GCC_PCIE_0_AUX_CBCR, "aux", 5000);
	wait_branch(GCC_AGGRE_NOC_PCIE_TBU_CBCR, "aggre_noc_pcie_tbu", 5000);

	pulse_bcr(GCC_PCIE_0_BCR, "pcie_0");
	pulse_bcr(GCC_PCIE_0_PHY_BCR, "pcie_0_phy");

	parf_touched = true;
	wr(parf_base + PARF_DEVICE_TYPE, 0x4u);
	wr(parf_base + PARF_PM_CTRL, rd(parf_base + PARF_PM_CTRL) & ~(1u << 5));
	wr(parf_base + PARF_PHY_CTRL, rd(parf_base + PARF_PHY_CTRL) & ~1u);
	wr(parf_base + PARF_DBI_BASE_ADDR, 0u);
	wr(parf_base + PARF_SYS_CTRL, 0x365eu);
	wr(parf_base + PARF_MHI_CLOCK_RESET_CTRL, rd(parf_base + PARF_MHI_CLOCK_RESET_CTRL) | (1u << 4));
	wr(parf_base + PARF_INT_ALL_MASK, 0u);
	wr(parf_base + PARF_SLV_ADDR_SPACE_SIZE, 0x04000000u);
	wr(parf_base + PARF_AXI_MSTR_WR_ADDR_HALT, rd(parf_base + PARF_AXI_MSTR_WR_ADDR_HALT) | (1u << 31));
	{
		uint32_t bdf_cfg = rd(parf_base + PARF_BDF_TO_SID_CFG);

		tell("step 3: PARF BDF_TO_SID_CFG was %#x; setting bypass bit 0\n", bdf_cfg);
		wr(parf_base + PARF_BDF_TO_SID_CFG, bdf_cfg | 1u);
	}
	tell("step 3: PARF dev_type=%#x sys_ctrl=%#x pm_ctrl=%#x phy_ctrl=%#x mhi_clk=%#x slv_sz=%#x; done\n",
	    rd(parf_base + PARF_DEVICE_TYPE), rd(parf_base + PARF_SYS_CTRL),
	    rd(parf_base + PARF_PM_CTRL), rd(parf_base + PARF_PHY_CTRL),
	    rd(parf_base + PARF_MHI_CLOCK_RESET_CTRL), rd(parf_base + PARF_SLV_ADDR_SPACE_SIZE));
	return true;
}

static bool
step4_qmp_phy(void)
{
	bool ready = false;
	uint32_t retries = 0, st = 0;

	phy_touched = true;
	for (unsigned i = 0; i < sizeof(qmp_phy_seq) / sizeof(qmp_phy_seq[0]); i++) {
		wr(phy_base + qmp_phy_seq[i].off, qmp_phy_seq[i].val);
	}
	sleep_ms(1);

	wr(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE2,
	    rd(gcc_base + GCC_APCS_CLOCK_BRANCH_ENA_VOTE2) | VOTE2_PCIE_PIPE);
	wait_branch(GCC_PCIE_0_PIPE_CBCR, "pipe_clk", 5000);

	for (retries = 0; retries < 50; retries++) {
		st = rd(phy_base + PHY_STATUS_OFF);
		if ((st & (1u << PHY_STATUS_BIT)) == 0) {
			ready = true;
			break;
		}
		sleep_ms(1);
	}
	if (!ready) {
		tell("step 4: PHY NOT READY after %u ms (status@0x214=%#x, pipe_cbcr=%#x)\n",
		    retries, st, rd(gcc_base + GCC_PCIE_0_PIPE_CBCR));
		return false;
	}
	tell("step 4: PHY READY after %u ms (status@0x214=%#x, pipe_cbcr=%#x); done\n",
	    retries, st, rd(gcc_base + GCC_PCIE_0_PIPE_CBCR));
	return true;
}

static bool
step5_link_train(void)
{
	uint32_t rc_vid, elbi = 0, lnksta = 0, last_ltssm = 0xffu;
	bool link_up = false;

	sleep_ms(10); /* ep_latency = 10 ms */
	gpio_set(GPIO_PERST, true);
	sleep_ms(20);

	/* iATU region 0: outbound CFG0 to bus 1, dev 0, fn 0. */
	iatu_program(0, 0x04u, (uint32_t)CONF_PHYS, 0u, (uint32_t)(CONF_PHYS + CONF_SIZE - 1u), 0x01000000u, 0u);

	/* Minimal DWC RC configuration. */
	wr(dm_base + DM_AUX_CLK_FREQ, 0x14u);
	wr(dm_base + DM_ACK_F_ASPM_CTRL, rd(dm_base + DM_ACK_F_ASPM_CTRL) | (1u << 15));
	wr(dm_base + DM_GEN3_GEN2_CTRL, (rd(dm_base + DM_GEN3_GEN2_CTRL) & ~0x1f00u) | (1u << 8));
	wr(dm_base + DM_BUS_NUM, 0x00010100u);
	wr(dm_base + DM_MEM_BASE_LIMIT, 0x63f06030u);
	wr(dm_base + DM_CMD_STATUS, rd(dm_base + DM_CMD_STATUS) | 0x06u);
	rc_vid = rd(dm_base + 0x00u);
	tell("step 5: RC VID:DID=%#x bus=%#x mem=%#x cmd=%#x; enabling LTSSM\n",
	    rc_vid, rd(dm_base + DM_BUS_NUM), rd(dm_base + DM_MEM_BASE_LIMIT), rd(dm_base + DM_CMD_STATUS));

	wr(parf_base + PARF_LTSSM, rd(parf_base + PARF_LTSSM) | (1u << 8));

	for (unsigned i = 0; i < 50; i++) {
		uint32_t ltssm;

		sleep_ms(5);
		elbi = rd(dm_base + DM_ELBI_SYS_STTS);
		lnksta = rd(dm_base + DM_LINKCTRLSTATUS);
		ltssm = (elbi >> 12) & 0x3fu;
		if (ltssm != last_ltssm) {
			tell("step 5: t=%ums ltssm=%#x elbi=%#x lnksta=%#x\n", (i + 1) * 5u, ltssm, elbi, lnksta);
			last_ltssm = ltssm;
		}
		if ((elbi & ELBI_XMLH_LINK_UP) != 0 && (lnksta & LINKSTA_DLL_ACTIVE) != 0) {
			link_up = true;
			break;
		}
	}
	if (!link_up) {
		tell("step 5: LINK FAILED: elbi=%#x lnksta=%#x parf_ltssm=%#x parf_pm_stts=%#x\n",
		    elbi, lnksta, rd(parf_base + PARF_LTSSM), rd(parf_base + PARF_PM_STTS));
		return false;
	}
	tell("step 5: LINK UP Gen%u x%u (elbi=%#x lnksta=%#x); done\n",
	    (lnksta >> 16) & 0xfu, (lnksta >> 20) & 0x3fu, elbi, lnksta);
	return true;
}

static bool
step6_ep_and_mhi(void)
{
	uint32_t ep_vid = 0xffffffffu, orig_bar0, orig_bar1 = 0, bar0_mask, bhioff;
	uint64_t bar0_size;
	bool is_64;

	for (unsigned i = 0; i < 20; i++) {
		ep_vid = rd(conf_base + 0x00u);
		if (ep_vid != 0xffffffffu && ep_vid != 0u) {
			break;
		}
		sleep_ms(5);
	}
	if (ep_vid == 0xffffffffu || ep_vid == 0u) {
		tell("step 6: EP config space not accessible (VID:DID=%#x)\n", ep_vid);
		return false;
	}
	tell("step 6: EP VID:DID=%#x CMD/STS=%#x CLASS/REV=%#x SUBSYS=%#x\n",
	    ep_vid, rd(conf_base + 0x04u), rd(conf_base + 0x08u), rd(conf_base + 0x2cu));

	orig_bar0 = rd(conf_base + 0x10u);
	is_64 = ((orig_bar0 & 0x6u) == 0x4u);
	if (is_64) {
		orig_bar1 = rd(conf_base + 0x14u);
	}
	wr(conf_base + 0x10u, 0xffffffffu);
	bar0_mask = rd(conf_base + 0x10u);
	bar0_size = (~(uint64_t)(bar0_mask & ~0xfu) & 0xffffffffull) + 1ull;
	tell("step 6: BAR0 orig=%#x (64bit=%d orig_hi=%#x) mask=%#x size=%#llx\n",
	    orig_bar0, is_64, orig_bar1, bar0_mask, (unsigned long long)bar0_size);

	wr(conf_base + 0x10u, (uint32_t)BAR0_WIN_PHYS);
	if (is_64) {
		wr(conf_base + 0x14u, 0u);
	}
	wr(conf_base + 0x04u, rd(conf_base + 0x04u) | 0x06u);
	tell("step 6: BAR0 assigned=%#x hi=%#x CMD/STS=%#x\n",
	    rd(conf_base + 0x10u), is_64 ? rd(conf_base + 0x14u) : 0u, rd(conf_base + 0x04u));

	/* Try direct outbound MEM (no iATU region 1, matching pci-msm.c) first. */
	uint32_t reglen = rd(bar0_base + MHI_MHIREGLEN);
	if (reglen == 0xffffffffu || reglen == 0u) {
		tell("step 6: direct MHIREGLEN=%#x; enabling iATU1 for %#lx..%#lx\n",
		    reglen, BAR0_WIN_PHYS, BAR0_WIN_PHYS + BAR0_WIN_SIZE - 1u);
		iatu_program(1, 0x00u, (uint32_t)BAR0_WIN_PHYS, 0u,
		    (uint32_t)(BAR0_WIN_PHYS + BAR0_WIN_SIZE - 1u), (uint32_t)BAR0_WIN_PHYS, 0u);
		reglen = rd(bar0_base + MHI_MHIREGLEN);
		tell("step 6: iATU1 MHIREGLEN=%#x\n", reglen);
	} else {
		tell("step 6: direct MHIREGLEN=%#x (no iATU1 needed)\n", reglen);
	}

	mhi_chdboff = rd(bar0_base + MHI_CHDBOFF);
	mhi_erdboff = rd(bar0_base + MHI_ERDBOFF);
	bhioff = rd(bar0_base + MHI_BHIOFF);
	mhi_bhioff = bhioff;
	mhi_bhieoff = rd(bar0_base + MHI_BHIEOFF);
	tell("step 6: MHI MHIREGLEN=%#x MHIVER=%#x MHICFG=%#x CHDBOFF=%#x ERDBOFF=%#x BHIOFF=%#x BHIEOFF=%#x MHICTRL=%#x MHISTATUS=%#x\n",
	    reglen, rd(bar0_base + MHI_MHIVER), rd(bar0_base + MHI_MHICFG),
	    mhi_chdboff, mhi_erdboff, bhioff, mhi_bhieoff,
	    rd(bar0_base + MHI_MHICTRL), rd(bar0_base + MHI_MHISTATUS));

	{
		uint32_t soc = rd(bar0_base + MHI_SOC_HW_VERSION);
		uint32_t fam = (soc >> 28) & 0xfu;
		uint32_t dev = (soc >> 16) & 0xfffu;
		uint32_t maj = (soc >> 8) & 0xfu;
		uint32_t min = soc & 0xffu;

		soc_major_ver = maj;
		tell("step 6: SOC_HW_VERSION=%#x (fam=%#x dev=%#x maj=%u min=%#x -> %s)\n",
		    soc, fam, dev, maj, min, (maj == 2u) ? "amss20.bin" : "amss.bin");
	}

	if (bhioff != 0xffffffffu && bhioff < BAR0_WIN_SIZE && (bhioff & 3u) == 0u) {
		vm_offset_t bhi = bar0_base + bhioff;

		tell("step 6: BHI VER_MIN=%#x VER_MAJ=%#x EXECENV=%#x STATUS=%#x ERRCODE=%#x SERIALNU=%#x\n",
		    rd(bhi + BHI_VER_MIN), rd(bhi + BHI_VER_MAJ),
		    rd(bhi + BHI_EXECENV), rd(bhi + BHI_STATUS),
		    rd(bhi + BHI_ERRCODE), rd(bhi + BHI_SERIALNU));
	} else {
		tell("step 6: BHIOFF=%#x out of range; skipping BHI readout\n", bhioff);
	}

	/* Walk standard PCI capability list (read-only). */
	msi_cap_off = 0;
	msi_is_64 = false;
	msi_mmc = 0;
	{
		uint32_t cap_off = rd(conf_base + 0x34u) & 0xfcu;

		for (unsigned i = 0; i < 16 && cap_off >= 0x40u && cap_off < 0xfcu; i++) {
			uint32_t hdr = rd(conf_base + cap_off);
			uint32_t id = hdr & 0xffu;
			uint32_t next = (hdr >> 8) & 0xfcu;

			tell("step 6: cap[%u] off=%#x id=%#x hdr=%#x\n", i, cap_off, id, hdr);
			if (id == 0x05u) {
				uint32_t msgctl = (hdr >> 16) & 0xffffu;
				uint32_t addr_lo = rd(conf_base + cap_off + 4u);
				uint32_t addr_hi = 0, data;

				msi_cap_off = cap_off;
				msi_is_64 = ((msgctl & (1u << 7)) != 0);
				msi_mmc = (msgctl >> 1) & 0x7u;
				if (msi_is_64) {
					addr_hi = rd(conf_base + cap_off + 8u);
					data = rd(conf_base + cap_off + 12u);
				} else {
					data = rd(conf_base + cap_off + 8u);
				}
				tell("step 6: MSI cap off=%#x msgctl=%#x 64b=%d mmc=%u addr=%#x:%#x data=%#x\n",
				    cap_off, msgctl, msi_is_64, msi_mmc, addr_hi, addr_lo, data);
			}
			cap_off = next;
		}
	}
	tell("step 6: done\n");
	return true;
}

/* ---- steps 7..9 (Stage 2) ------------------------------------------------------------------------- */

static bool
step7_smmu_and_fw(void)
{
	static const struct {
		uint16_t bdf;
		uint8_t pcie_sid;
	} sid_entries[2] = {
		{ 0x0000u, 0x00u }, /* RC -> SMMU SID 0x1c00 */
		{ 0x0100u, 0x01u }, /* EP -> SMMU SID 0x1c01 */
	};
	uint32_t scr0, idr0, idr1, matches, contexts, smmu_page, smmu_pages;
	bool used[256] = { false };
	uint64_t *l1, *l2, ttbr;
	uint32_t sees_rc = (1u << 31) | PCIE0_SMMU_SID_RC;
	uint32_t sees_ep = (1u << 31) | PCIE0_SMMU_SID_EP;
	const char *primary_fw, *fallback_fw, *chosen_fw;

	/* 1. Program PARF BDF-to-SID table (pci-msm.c:4983-5054). */
	wr(parf_base + PARF_BDF_TO_SID_CFG, rd(parf_base + PARF_BDF_TO_SID_CFG) & ~1u);
	for (unsigned i = 0; i < 256; i++) {
		wr(parf_base + PARF_BDF_TO_SID_TABLE_N + i * 4u, 0u);
	}
	for (unsigned i = 0; i < 2; i++) {
		uint8_t bdf_be[2] = {
			(uint8_t)(sid_entries[i].bdf >> 8),
			(uint8_t)(sid_entries[i].bdf & 0xffu),
		};
		uint8_t hash = pcie_crc8_msb(bdf_be, 2);
		uint32_t val = rd(parf_base + PARF_BDF_TO_SID_TABLE_N + hash * 4u);

		while (val != 0u) {
			uint8_t prev = hash++;

			if ((val & 0xffu) == 0u) {
				wr(parf_base + PARF_BDF_TO_SID_TABLE_N + prev * 4u, val | hash);
			}
			val = rd(parf_base + PARF_BDF_TO_SID_TABLE_N + hash * 4u);
		}
		val = ((uint32_t)sid_entries[i].bdf << 16) | ((uint32_t)sid_entries[i].pcie_sid << 8);
		wr(parf_base + PARF_BDF_TO_SID_TABLE_N + hash * 4u, val);
		tell("step 7: BDF %#x -> pcie_sid %#x hash=%#x entry=%#x\n",
		    sid_entries[i].bdf, sid_entries[i].pcie_sid, hash, val);
	}
	bdf_sid_programmed = true;

	/* 2. Allocate 10 MiB DMA pool in 512 KiB chunks. */
	for (unsigned c = 0; c < WIFI_POOL_CHUNKS; c++) {
		if (pool_chunks[c] != 0) {
			bzero((void *)pool_chunks[c], WIFI_CHUNK_BYTES);
			continue;
		}
		if (kmem_alloc(kernel_map, &pool_chunks[c], WIFI_CHUNK_BYTES,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			pool_chunks[c] = 0;
			tell("step 7: DMA pool chunk %u alloc failed\n", c);
			return false;
		}
	}
	tell("step 7: allocated %u x %u KiB DMA pool (%u MiB)\n",
	    WIFI_POOL_CHUNKS, WIFI_CHUNK_BYTES / 1024u, WIFI_POOL_BYTES / (1024u * 1024u));

	/* 3. Program APPS SMMU (0x15000000) under hakios_smmu_lock. */
	smmu_base = ml_io_map(APPS_SMMU_PHYS, 0x2000UL);
	if (smmu_base == 0) {
		tell("step 7: failed to map APPS SMMU\n");
		return false;
	}
	lck_mtx_lock(&hakios_smmu_lock);
	scr0 = smmu_rd(smmu_base + SMMU_SCR0);
	idr0 = smmu_rd(smmu_base + SMMU_IDR0);
	idr1 = smmu_rd(smmu_base + SMMU_IDR1);
	matches = idr0 & 0xffu;
	contexts = idr1 & 0xffu;
	smmu_page = (idr1 >> 31) ? 0x10000u : 0x1000u;
	smmu_pages = 2u << ((idr1 >> 28) & 7u);
	if ((scr0 & (1u << 3)) != 0 || 2u * smmu_pages * smmu_page != 0x100000u) {
		lck_mtx_unlock(&hakios_smmu_lock);
		tell("step 7: unsupported SMMU layout (scr0=%#x idr0=%#x idr1=%#x)\n", scr0, idr0, idr1);
		return false;
	}
	smmu_match_rc = ~0u;
	smmu_match_ep = ~0u;
	for (uint32_t n = 0; n < matches && SMMU_SMR(n) < 0xc00u; n++) {
		uint32_t smr = smmu_rd(smmu_base + SMMU_SMR(n));
		uint32_t s2cr = smmu_rd(smmu_base + SMMU_S2CR(n));

		if (smr >> 31) {
			uint32_t st = smr & 0x7fffu;
			uint32_t mask = (smr >> 16) & 0x7fffu;

			used[s2cr & 0xffu] = true;
			if (((st ^ PCIE0_SMMU_SID_RC) & ~mask) == 0 ||
			    ((st ^ PCIE0_SMMU_SID_EP) & ~mask) == 0) {
				lck_mtx_unlock(&hakios_smmu_lock);
				tell("step 7: SMR %u already covers PCIe0 SID (smr=%#x s2cr=%#x)\n", n, smr, s2cr);
				return false;
			}
		} else if (smmu_match_rc == ~0u) {
			smmu_match_rc = n;
			smmu_old_smr_rc = smr;
			smmu_old_s2cr_rc = s2cr;
		} else if (smmu_match_ep == ~0u) {
			smmu_match_ep = n;
			smmu_old_smr_ep = smr;
			smmu_old_s2cr_ep = s2cr;
		}
	}
	for (smmu_ctx = 0; smmu_ctx < contexts && used[smmu_ctx]; smmu_ctx++) {
	}
	if (smmu_match_rc == ~0u || smmu_match_ep == ~0u || smmu_ctx >= contexts) {
		lck_mtx_unlock(&hakios_smmu_lock);
		tell("step 7: no free SMMU SMR/context (rc=%u ep=%u ctx=%u/%u)\n",
		    smmu_match_rc, smmu_match_ep, smmu_ctx, contexts);
		return false;
	}
	smmu_second_base = ml_io_map(APPS_SMMU_PHYS + smmu_page, 0x1000UL);
	smmu_ctx_base = ml_io_map(APPS_SMMU_PHYS + (smmu_pages + smmu_ctx) * smmu_page, 0x1000UL);
	if (smmu_second_base == 0 || smmu_ctx_base == 0) {
		lck_mtx_unlock(&hakios_smmu_lock);
		tell("step 7: failed to map SMMU second/context page\n");
		return false;
	}
	smmu_old_sctlr = smmu_rd(smmu_ctx_base + SMMU_CB_SCTLR);
	if ((smmu_old_sctlr & 1u) != 0) {
		lck_mtx_unlock(&hakios_smmu_lock);
		tell("step 7: SMMU ctx %u already enabled (sctlr=%#x)\n", smmu_ctx, smmu_old_sctlr);
		return false;
	}

	/* Allocate 7 x 4 KiB page table pages: L1 + L2 + 5 * L3. */
	if (smmu_tables == 0 &&
	    kmem_alloc(kernel_map, &smmu_tables, (2u + WIFI_L3_TABLES) * 4096u,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		lck_mtx_unlock(&hakios_smmu_lock);
		tell("step 7: page table alloc failed\n");
		return false;
	}
	l1 = (uint64_t *)smmu_tables;
	l2 = (uint64_t *)(smmu_tables + 4096u);
	bzero(l1, (2u + WIFI_L3_TABLES) * 4096u);
	l1[WIFI_IOVA_BASE >> 30] = kvtophys((vm_offset_t)l2) | 3ull;
	for (uint32_t t = 0; t < WIFI_L3_TABLES; t++) {
		uint64_t *l3 = (uint64_t *)(smmu_tables + (2u + t) * 4096u);

		l2[((WIFI_IOVA_BASE >> 21) & 0x1ffu) + t] = kvtophys((vm_offset_t)l3) | 3ull;
		for (uint32_t p = 0; p < 512u; p++) {
			uint32_t off = (t * 512u + p) * 4096u;

			l3[p] = kvtophys(pool_va(off)) | SMMU_PTE_NC;
		}
	}
	FlushPoC_DcacheRegion(smmu_tables, (2u + WIFI_L3_TABLES) * 4096u);
	__asm__ volatile ("dsb sy" ::: "memory");

	ttbr = kvtophys(smmu_tables) | ((uint64_t)smmu_ctx << 48);
	smmu_wr(smmu_ctx_base + SMMU_CB_SCTLR, 0u);
	smmu_wr(smmu_second_base + SMMU_CBA2R(smmu_ctx), SMMU_CBA2R_64_BIT);
	smmu_wr(smmu_second_base + SMMU_CBAR(smmu_ctx), SMMU_CBAR_STAGE_1);
	smmu_wr(smmu_ctx_base + SMMU_CB_TCR2, SMMU_TCR2);
	smmu_wr(smmu_ctx_base + SMMU_CB_TCR, SMMU_TCR_39_BITS);
	smmu_wr(smmu_ctx_base + SMMU_CB_TTBR0, (uint32_t)ttbr);
	smmu_wr(smmu_ctx_base + SMMU_CB_TTBR0 + 4u, (uint32_t)(ttbr >> 32));
	smmu_wr(smmu_ctx_base + SMMU_CB_TTBR1, 0u);
	smmu_wr(smmu_ctx_base + SMMU_CB_TTBR1 + 4u, 0u);
	smmu_wr(smmu_ctx_base + SMMU_CB_MAIR0, SMMU_MAIR0);
	smmu_wr(smmu_ctx_base + SMMU_CB_MAIR1, 0u);
	smmu_wr(smmu_ctx_base + SMMU_CB_FSR, SMMU_FSR_ALL);
	smmu_wr(smmu_ctx_base + SMMU_CB_TLBIASID, smmu_ctx);
	smmu_wr(smmu_ctx_base + SMMU_CB_TLBSYNC, 1u);
	for (unsigned ms = 0; (smmu_rd(smmu_ctx_base + SMMU_CB_TLBSTATUS) & 1u) != 0; ms++) {
		if (ms >= 100u) {
			lck_mtx_unlock(&hakios_smmu_lock);
			tell("step 7: SMMU TLBSYNC timed out\n");
			return false;
		}
		sleep_ms(1);
	}
	smmu_wr(smmu_ctx_base + SMMU_CB_SCTLR, SMMU_SCTLR_ON);
	smmu_on = true;
	smmu_wr(smmu_base + SMMU_S2CR(smmu_match_rc), smmu_ctx);
	smmu_wr(smmu_base + SMMU_SMR(smmu_match_rc), sees_rc);
	smmu_wr(smmu_base + SMMU_S2CR(smmu_match_ep), smmu_ctx);
	smmu_wr(smmu_base + SMMU_SMR(smmu_match_ep), sees_ep);
	if (smmu_rd(smmu_base + SMMU_SMR(smmu_match_rc)) != sees_rc ||
	    (smmu_rd(smmu_base + SMMU_S2CR(smmu_match_rc)) & 0x300ffu) != smmu_ctx ||
	    smmu_rd(smmu_base + SMMU_SMR(smmu_match_ep)) != sees_ep ||
	    (smmu_rd(smmu_base + SMMU_S2CR(smmu_match_ep)) & 0x300ffu) != smmu_ctx ||
	    (smmu_rd(smmu_ctx_base + SMMU_CB_SCTLR) & 1u) == 0 ||
	    smmu_rd(smmu_ctx_base + SMMU_CB_TTBR0) != (uint32_t)ttbr) {
		lck_mtx_unlock(&hakios_smmu_lock);
		tell("step 7: SMMU readback mismatch\n");
		return false;
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	tell("step 7: SMMU ctx=%u smr_rc=%u(0x1c00) smr_ep=%u(0x1c01) iova=%#llx..%#llx\n",
	    smmu_ctx, smmu_match_rc, smmu_match_ep,
	    (unsigned long long)WIFI_IOVA_BASE, (unsigned long long)(WIFI_IOVA_BASE + WIFI_POOL_BYTES - 1u));
	smmu_check_fault("step7");

	/* Optional MSI enable (after SMMU is up so dummy MSI target translates cleanly). */
	if (want_msi != 0 && msi_cap_off != 0) {
		uint32_t hdr = rd(conf_base + msi_cap_off);
		uint32_t mme = (msi_mmc >= 2u) ? 2u : msi_mmc;
		uint32_t msgctl = ((hdr >> 16) & ~0x71u) | (mme << 4) | 1u;
		uint32_t msi_iova = (uint32_t)(WIFI_IOVA_BASE + OFF_DUMMY_MSI);

		wr(conf_base + msi_cap_off + 4u, msi_iova);
		if (msi_is_64) {
			wr(conf_base + msi_cap_off + 8u, 0u);
			wr(conf_base + msi_cap_off + 12u, 0u);
		} else {
			wr(conf_base + msi_cap_off + 8u, 0u);
		}
		wr(conf_base + msi_cap_off, (hdr & 0xffffu) | (msgctl << 16));
		tell("step 7: MSI enabled -> iova=%#x msgctl=%#x (mme=%u)\n", msi_iova, msgctl, mme);
	}

	/* 4. Locate QCA6490 firmware (amss20.bin for major==2, else amss.bin). */
	if (force_fw_v2 != 0) {
		primary_fw = "amss20.bin";
		fallback_fw = "amss.bin";
	} else if (force_fw_v1 != 0) {
		primary_fw = "amss.bin";
		fallback_fw = "amss20.bin";
	} else if (soc_major_ver == 2u) {
		primary_fw = "amss20.bin";
		fallback_fw = "amss.bin";
	} else {
		primary_fw = "amss.bin";
		fallback_fw = "amss20.bin";
	}
	chosen_fw = primary_fw;
	fw_owned = false;
	fw_size = 0;
	fw_data = hakios_image_file("fw", primary_fw, &fw_size, NULL);
	if (fw_data == NULL) {
		chosen_fw = fallback_fw;
		fw_data = hakios_image_file("fw", fallback_fw, &fw_size, NULL);
	}
	if (fw_data == NULL) {
		chosen_fw = primary_fw;
		fw_data = load_root_fw(primary_fw, &fw_size);
		if (fw_data == NULL) {
			chosen_fw = fallback_fw;
			fw_data = load_root_fw(fallback_fw, &fw_size);
		}
		if (fw_data != NULL) {
			fw_owned = true;
		}
	}
	if (fw_data == NULL) {
		tell("step 7: firmware (%s / %s) not found in RAM disk or /fw\n", primary_fw, fallback_fw);
		return false;
	}
	if (fw_size < WIFI_SBL_MAX_BYTES || fw_size > WIFI_MAX_FW_BYTES ||
	    fw_data[0] != 0x7fu || fw_data[1] != 'E' || fw_data[2] != 'L' || fw_data[3] != 'F') {
		tell("step 7: %s invalid (size=%llu magic=%02x%02x%02x%02x)\n",
		    chosen_fw, (unsigned long long)fw_size,
		    fw_data[0], fw_data[1], fw_data[2], fw_data[3]);
		return false;
	}
	tell("step 7: loaded %s (%llu bytes, %s) ELF=%02x%02x%02x%02x%02x%02x%02x%02x; done\n",
	    chosen_fw, (unsigned long long)fw_size, fw_owned ? "/fw" : "ramdisk",
	    fw_data[0], fw_data[1], fw_data[2], fw_data[3],
	    fw_data[4], fw_data[5], fw_data[6], fw_data[7]);
	return true;
}

static bool
step8_mhi_boot_amss(void)
{
	vm_offset_t bhi = bar0_base + mhi_bhioff;
	vm_offset_t bhie = bar0_base + mhi_bhieoff;
	uint32_t ee, bhi_st = 0, st_code = 0, mhictrl = 0, mhistat = 0;
	uint32_t tx_vec_st = 0, tx_code = 0, n_segs = 0;
	uint32_t wake_db_off, mhicfg;
	struct mhi_chan_ctxt *ch_ctxt;
	struct mhi_event_ctxt *er_ctxt;
	struct mhi_cmd_ctxt *cmd_ctxt;
	struct bhi_vec_entry *vec;
	static const struct {
		uint32_t ch;
		uint32_t dir;
	} init_chans[] = {
		{ 0u,  MHI_CH_TYPE_OUTBOUND },
		{ 1u,  MHI_CH_TYPE_INBOUND  },
		{ 4u,  MHI_CH_TYPE_OUTBOUND },
		{ 5u,  MHI_CH_TYPE_INBOUND  },
		{ 20u, MHI_CH_TYPE_OUTBOUND },
		{ 21u, MHI_CH_TYPE_INBOUND  },
	};
	static const uint32_t er_els[3] = { WIFI_ER0_RING_ELS, WIFI_ER1_RING_ELS, WIFI_ER2_RING_ELS };
	static const uint32_t er_msi[3] = { 1u, 2u, 0u };
	static const uint32_t er_off[3] = { OFF_ER0_RING, OFF_ER1_RING, OFF_ER2_RING };

	if (mhi_bhioff == 0xffffffffu || mhi_bhioff >= BAR0_WIN_SIZE ||
	    mhi_bhieoff == 0xffffffffu || mhi_bhieoff >= BAR0_WIN_SIZE) {
		tell("step 8: invalid BHIOFF=%#x or BHIEOFF=%#x\n", mhi_bhioff, mhi_bhieoff);
		return false;
	}
	ee = rd(bhi + BHI_EXECENV);
	if (ee != MHI_EE_PBL) {
		tell("step 8: expected EE=0 (PBL), got %#x\n", ee);
		return false;
	}

	/* 1. BHI SBL upload (first 512 KiB). */
	wr(bhi + BHI_INTVEC, 0u);
	memcpy((void *)pool_va(OFF_SBL_BUF), fw_data, WIFI_SBL_MAX_BYTES);
	FlushPoC_DcacheRegion(pool_va(OFF_SBL_BUF), WIFI_SBL_MAX_BYTES);
	__asm__ volatile ("dsb sy" ::: "memory");

	wr(bhi + BHI_STATUS, 0u);
	wr(bhi + BHI_IMGADDR_HIGH, 0u);
	wr(bhi + BHI_IMGADDR_LOW, (uint32_t)(WIFI_IOVA_BASE + OFF_SBL_BUF));
	wr(bhi + BHI_IMGSIZE, WIFI_SBL_MAX_BYTES);
	wr(bhi + BHI_IMGTXDB, 1u);
	tell("step 8: BHI SBL triggered (iova=%#llx size=%#x)\n",
	    (unsigned long long)(WIFI_IOVA_BASE + OFF_SBL_BUF), WIFI_SBL_MAX_BYTES);

	for (unsigned ms = 0; ms < 5000u; ms += 10u) {
		bhi_st = rd(bhi + BHI_STATUS);
		st_code = (bhi_st >> 30) & 3u;
		if (st_code == BHI_STATUS_SUCCESS || st_code == BHI_STATUS_ERROR) {
			break;
		}
		sleep_ms(10);
	}
	tell("step 8: after BHI: STATUS=%#x(code=%u) EE=%#x ERR=%#x DBG1=%#x DBG2=%#x DBG3=%#x\n",
	    bhi_st, st_code, rd(bhi + BHI_EXECENV), rd(bhi + BHI_ERRCODE),
	    rd(bhi + BHI_ERRDBG1), rd(bhi + BHI_ERRDBG2), rd(bhi + BHI_ERRDBG3));
	smmu_check_fault("after-bhi");
	if (st_code != BHI_STATUS_SUCCESS) {
		tell("step 8: BHI SBL load failed\n");
		return false;
	}

	/* 2. Prepare MHI contexts and rings (in chunk 1). */
	ch_ctxt = (struct mhi_chan_ctxt *)pool_va(OFF_CHAN_CTXT);
	er_ctxt = (struct mhi_event_ctxt *)pool_va(OFF_ER_CTXT);
	cmd_ctxt = (struct mhi_cmd_ctxt *)pool_va(OFF_CMD_CTXT);
	bzero((void *)pool_va(OFF_MHI_BASE), WIFI_CHUNK_BYTES);
	er_rp_idx[0] = er_rp_idx[1] = er_rp_idx[2] = 0u;
	cmd_wp_idx = ch20_wp_idx = ch21_wp_idx = 0u;

	for (unsigned i = 0; i < sizeof(init_chans) / sizeof(init_chans[0]); i++) {
		uint32_t ch = init_chans[i].ch;

		ch_ctxt[ch].cfg = MHI_CH_STATE_DISABLED | (MHI_BRSTMODE_DISABLE << 8);
		ch_ctxt[ch].chtype = init_chans[i].dir;
		ch_ctxt[ch].erindex = 1u;
	}
	for (unsigned i = 0; i < 3; i++) {
		uint64_t rbase = WIFI_IOVA_BASE + er_off[i];

		er_ctxt[i].cfg = 0u;
		er_ctxt[i].ertype = MHI_ER_TYPE_VALID;
		er_ctxt[i].msivec = er_msi[i];
		er_ctxt[i].rbase = rbase;
		er_ctxt[i].rlen = (uint64_t)er_els[i] * sizeof(struct mhi_tre);
		er_ctxt[i].rp = rbase;
		er_ctxt[i].wp = rbase;
	}
	cmd_ctxt[0].rbase = WIFI_IOVA_BASE + OFF_CMD_RING;
	cmd_ctxt[0].rlen = (uint64_t)WIFI_CMD_RING_ELS * sizeof(struct mhi_tre);
	cmd_ctxt[0].rp = cmd_ctxt[0].rbase;
	cmd_ctxt[0].wp = cmd_ctxt[0].rbase;
	FlushPoC_DcacheRegion(pool_va(OFF_MHI_BASE), WIFI_CHUNK_BYTES);

	/* 3. Populate BHIe vector table and segments (mhi_boot.c:716-728). */
	vec = (struct bhi_vec_entry *)pool_va(OFF_BHI_VEC);
	{
		uint64_t rem = fw_size;
		uint64_t src_off = 0;

		while (rem > 0) {
			uint32_t chunk = (rem > WIFI_SEG_BYTES) ? WIFI_SEG_BYTES : (uint32_t)rem;
			uint32_t seg_off = OFF_BHIE_SEG_BASE + n_segs * WIFI_SEG_BYTES;

			memcpy((void *)pool_va(seg_off), fw_data + src_off, chunk);
			FlushPoC_DcacheRegion(pool_va(seg_off), chunk);
			vec[n_segs].dma_addr = WIFI_IOVA_BASE + seg_off;
			vec[n_segs].size = chunk;
			src_off += chunk;
			rem -= chunk;
			n_segs++;
		}
		FlushPoC_DcacheRegion((vm_offset_t)vec, n_segs * sizeof(struct bhi_vec_entry));
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	tell("step 8: prepared %u BHIe segments (%llu bytes)\n", n_segs, (unsigned long long)fw_size);

	/* 4. Wait for MHI READY (RESET == 0 && READY == 1). */
	{
		uint32_t last_ee = 0xffu;
		bool ready = false;

		for (unsigned ms = 0; ms < 5000u; ms += 10u) {
			mhictrl = rd(bar0_base + MHI_MHICTRL);
			mhistat = rd(bar0_base + MHI_MHISTATUS);
			ee = rd(bhi + BHI_EXECENV);
			if (ee != last_ee) {
				tell("step 8: wait-ready t=%ums EE=%#x MHICTRL=%#x MHISTATUS=%#x\n",
				    ms, ee, mhictrl, mhistat);
				last_ee = ee;
			}
			if ((mhictrl & (1u << 1)) == 0 && (mhistat & 1u) != 0) {
				ready = true;
				break;
			}
			sleep_ms(10);
		}
		if (!ready) {
			tell("step 8: MHI READY timeout (MHICTRL=%#x MHISTATUS=%#x EE=%#x ERR=%#x)\n",
			    mhictrl, mhistat, rd(bhi + BHI_EXECENV), rd(bhi + BHI_ERRCODE));
			smmu_check_fault("ready-timeout");
			return false;
		}
	}
	tell("step 8: MHI READY (MHICTRL=%#x MHISTATUS=%#x EE=%#x)\n",
	    mhictrl, mhistat, rd(bhi + BHI_EXECENV));

	/* 5. Program MHI MMIO (mhi_init_mmio). */
	mhi_started = true;
	wr(bar0_base + MHI_CCABAP_HIGHER, 0u);
	wr(bar0_base + MHI_CCABAP_LOWER, (uint32_t)(WIFI_IOVA_BASE + OFF_CHAN_CTXT));
	wr(bar0_base + MHI_ECABAP_HIGHER, 0u);
	wr(bar0_base + MHI_ECABAP_LOWER, (uint32_t)(WIFI_IOVA_BASE + OFF_ER_CTXT));
	wr(bar0_base + MHI_CRCBAP_HIGHER, 0u);
	wr(bar0_base + MHI_CRCBAP_LOWER, (uint32_t)(WIFI_IOVA_BASE + OFF_CMD_CTXT));

	mhicfg = rd(bar0_base + MHI_MHICFG);
	mhicfg = (mhicfg & 0x0000ffffu) | (3u << 16); /* NER=3, NHWER=0, preserve NCH/NHWCH */
	wr(bar0_base + MHI_MHICFG, mhicfg);

	wr(bar0_base + MHI_CTRLBASE_HIGHER, 0u);
	wr(bar0_base + MHI_CTRLBASE_LOWER, (uint32_t)WIFI_IOVA_BASE);
	wr(bar0_base + MHI_CTRLLIMIT_HIGHER, 0u);
	wr(bar0_base + MHI_CTRLLIMIT_LOWER, (uint32_t)WIFI_IOVA_LIMIT);
	wr(bar0_base + MHI_DATABASE_HIGHER, 0u);
	wr(bar0_base + MHI_DATABASE_LOWER, (uint32_t)WIFI_IOVA_BASE);
	wr(bar0_base + MHI_DATALIMIT_HIGHER, 0u);
	wr(bar0_base + MHI_DATALIMIT_LOWER, (uint32_t)WIFI_IOVA_LIMIT);

	wake_db_off = mhi_chdboff + 8u * MHI_DEV_WAKE_DB;
	wr(bar0_base + wake_db_off + 4u, 0u);
	wr(bar0_base + wake_db_off, 0u);

	/* Arm SW event rings and ring their doorbells. */
	for (unsigned i = 0; i < 3; i++) {
		uint64_t wp = er_ctxt[i].rbase + er_ctxt[i].rlen - sizeof(struct mhi_tre);

		er_ctxt[i].wp = wp;
		FlushPoC_DcacheRegion((vm_offset_t)&er_ctxt[i], sizeof(struct mhi_event_ctxt));
		mhi_ring_db(mhi_erdboff + 8u * i, wp);
	}
	__asm__ volatile ("dsb sy" ::: "memory");

	/* Transition MHI to M0 and assert DEV_WAKE so the device stays awake in M0. */
	wr(bar0_base + MHI_MHICTRL, (rd(bar0_base + MHI_MHICTRL) & ~0xff02u) | (MHI_STATE_M0 << 8));
	mhi_ring_db(mhi_chdboff + 8u * MHI_DEV_WAKE_DB, 1ULL);

	/* 6. Wait for EE == SBL (1). */
	for (unsigned ms = 0; ms < 5000u; ms += 10u) {
		drain_er(0, true, NULL, NULL, NULL, NULL, NULL);
		ee = rd(bhi + BHI_EXECENV);
		if (ee == MHI_EE_SBL || ee == MHI_EE_AMSS) {
			break;
		}
		sleep_ms(10);
	}
	tell("step 8: sbl-ready: EE=%#x MHISTATUS=%#x MHICTRL=%#x\n",
	    ee, rd(bar0_base + MHI_MHISTATUS), rd(bar0_base + MHI_MHICTRL));
	smmu_check_fault("sbl-ready");
	if (ee != MHI_EE_SBL && ee != MHI_EE_AMSS) {
		tell("step 8: did not reach SBL EE (got %#x)\n", ee);
		return false;
	}

	/* 7. Trigger BHIe full FW transfer. */
	if (ee == MHI_EE_SBL) {
		wr(bhie + BHIE_TXVECADDR_HIGH, 0u);
		wr(bhie + BHIE_TXVECADDR_LOW, (uint32_t)(WIFI_IOVA_BASE + OFF_BHI_VEC));
		wr(bhie + BHIE_TXVECSIZE, n_segs * (uint32_t)sizeof(struct bhi_vec_entry));
		wr(bhie + BHIE_TXVECDB, 1u);
		tell("step 8: BHIe TXVEC triggered (vec=%#llx sz=%u)\n",
		    (unsigned long long)(WIFI_IOVA_BASE + OFF_BHI_VEC),
		    n_segs * (uint32_t)sizeof(struct bhi_vec_entry));

		for (unsigned ms = 0; ms < 10000u; ms += 20u) {
			drain_er(0, true, NULL, NULL, NULL, NULL, NULL);
			tx_vec_st = rd(bhie + BHIE_TXVECSTATUS);
			tx_code = (tx_vec_st >> 30) & 3u;
			if (tx_code == BHIE_TXVEC_XFER_COMPL || tx_code == BHIE_TXVEC_ERROR) {
				break;
			}
			sleep_ms(20);
		}
		tell("step 8: after BHIe: TXVECSTATUS=%#x(code=%u) EE=%#x MHISTATUS=%#x\n",
		    tx_vec_st, tx_code, rd(bhi + BHI_EXECENV), rd(bar0_base + MHI_MHISTATUS));
		smmu_check_fault("after-bhie");
		if (tx_code != BHIE_TXVEC_XFER_COMPL) {
			tell("step 8: BHIe transfer failed\n");
			return false;
		}
	}

	/* 8. Wait for EE == AMSS (2). */
	for (unsigned ms = 0; ms < 10000u; ms += 20u) {
		drain_er(0, true, NULL, NULL, NULL, NULL, NULL);
		ee = rd(bhi + BHI_EXECENV);
		if (ee == MHI_EE_AMSS) {
			break;
		}
		sleep_ms(20);
	}
	{
		vm_offset_t msi_va = pool_va(OFF_DUMMY_MSI);

		dcache_civac(msi_va, 64u);
		tell("step 8: final: EE=%#x MHISTATUS=%#x ERRCODE=%#x dummy_msi[0..3]=%#x/%#x/%#x/%#x\n",
		    ee, rd(bar0_base + MHI_MHISTATUS), rd(bhi + BHI_ERRCODE),
		    *(volatile uint32_t *)(msi_va + 0), *(volatile uint32_t *)(msi_va + 4),
		    *(volatile uint32_t *)(msi_va + 8), *(volatile uint32_t *)(msi_va + 12));
	}
	smmu_check_fault("amss");
	if (ee != MHI_EE_AMSS) {
		tell("step 8: did not reach AMSS (EE=%#x)\n", ee);
		return false;
	}
	mhi_ring_db(mhi_chdboff + 8u * MHI_DEV_WAKE_DB, 1ULL);
	tell("step 8: AMSS MISSION MODE REACHED (DEV_WAKE=1); done\n");
	mhi_amss_up = true;
	sleep_ms(50);
	return true;
}

/* ---- QRTR over MHI IPCR ch20/ch21 ----------------------------------------------------------------- */

static bool
pcie_mhi_ipcr_send(const void *data, uint32_t len)
{
	struct mhi_chan_ctxt *ch_ctxt = (struct mhi_chan_ctxt *)pool_va(OFF_CHAN_CTXT);
	struct mhi_tre *ch20 = (struct mhi_tre *)pool_va(OFF_CH20_RING);
	uint32_t slot, off, done;
	uint8_t *tx_buf;
	struct mhi_tre *tre;

	if (!ipcr_open || len == 0u || len > WIFI_IPCR_BUF_SIZE) {
		return false;
	}
	lck_mtx_lock(&qrtr_tx_lock);
	done = __sync_fetch_and_add(&ch20_tx_done, 0u);
	if ((uint32_t)(ch20_tx_posted - done) >= WIFI_IPCR_BUFS) {
		if (current_thread() == qrtr_thread_is) {
			uint32_t posted = ch20_tx_posted;

			lck_mtx_unlock(&qrtr_tx_lock);
			tell("qrtr: ch20 tx ring full on rx thread (len=%u posted=%u done=%u)\n",
			    len, posted, done);
			return false;
		}
		for (unsigned ms = 0; ms < 500u && !stopping; ms++) {
			lck_mtx_unlock(&qrtr_tx_lock);
			sleep_ms(1);
			lck_mtx_lock(&qrtr_tx_lock);
			if (!ipcr_open || stopping) {
				lck_mtx_unlock(&qrtr_tx_lock);
				return false;
			}
			done = __sync_fetch_and_add(&ch20_tx_done, 0u);
			if ((uint32_t)(ch20_tx_posted - done) < WIFI_IPCR_BUFS) {
				break;
			}
		}
		done = __sync_fetch_and_add(&ch20_tx_done, 0u);
		if ((uint32_t)(ch20_tx_posted - done) >= WIFI_IPCR_BUFS) {
			uint32_t posted = ch20_tx_posted;

			lck_mtx_unlock(&qrtr_tx_lock);
			tell("qrtr: ch20 tx timeout (len=%u posted=%u done=%u)\n",
			    len, posted, done);
			return false;
		}
	}

	slot = ch20_tx_posted % WIFI_IPCR_BUFS;
	off = OFF_CH20_TX_BUF + slot * WIFI_IPCR_BUF_SIZE;
	tx_buf = (uint8_t *)pool_va(off);
	memcpy(tx_buf, data, len);
	FlushPoC_DcacheRegion((vm_offset_t)tx_buf, len);

	tre = &ch20[ch20_wp_idx];
	tre->ptr = WIFI_IOVA_BASE + off;
	tre->dword[0] = len;
	tre->dword[1] = (MHI_PKT_TYPE_TRANSFER << 16) | (1u << 9); /* IEOT */
	FlushPoC_DcacheRegion((vm_offset_t)tre, sizeof(*tre));

	ch20_wp_idx = (ch20_wp_idx + 1u) % WIFI_IPCR_RING_ELS;
	ch_ctxt[20].wp = ch_ctxt[20].rbase + (uint64_t)ch20_wp_idx * sizeof(struct mhi_tre);
	FlushPoC_DcacheRegion((vm_offset_t)&ch_ctxt[20], sizeof(struct mhi_chan_ctxt));
	__asm__ volatile ("dsb sy" ::: "memory");
	ch20_tx_posted++;
	mhi_ring_db(mhi_chdboff + 8u * 20u, ch_ctxt[20].wp);
	lck_mtx_unlock(&qrtr_tx_lock);
	return true;
}

static int
pcie_qrtr_out_packet(uint32_t type, uint32_t from_port, uint32_t to_node, uint32_t to_port,
    const void *data, uint32_t length)
{
	uint32_t padded = (length + 3u) & ~3u;
	uint8_t *packet;
	struct qrtr_header h;
	bool ok;

	if (length == 0u || length > HAKIOS_QRTR_MAX || sizeof(h) + padded > WIFI_IPCR_BUF_SIZE) {
		return EMSGSIZE;
	}
	packet = kalloc_data(sizeof(h) + padded, Z_WAITOK | Z_ZERO);
	if (packet == NULL) {
		return ENOMEM;
	}
	bzero(&h, sizeof(h));
	h.version = 1u;
	h.type = type;
	h.from_node = QRTR_US;
	h.from_port = from_port;
	h.size = length;
	h.to_node = to_node;
	h.to_port = to_port;
	memcpy(packet, &h, sizeof(h));
	memcpy(packet + sizeof(h), data, length);
	ok = pcie_mhi_ipcr_send(packet, (uint32_t)sizeof(h) + padded);
	kfree_data(packet, sizeof(h) + padded);
	return ok ? 0 : EIO;
}

static bool
pcie_qrtr_matches(uint32_t service, uint32_t instance, unsigned idx)
{
	return qrtr_servers[idx].there && qrtr_servers[idx].service == service &&
	    (instance == 0u || qrtr_servers[idx].instance == instance);
}

static void
pcie_qrtr_notify_server(bool arrived, uint32_t service, uint32_t instance, uint32_t node, uint32_t port)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		hakios_qrtr_server_t cb = NULL;
		void *ctx = NULL;

		lck_mtx_lock(&qrtr_lock);
		if (qrtr_ports[p].number != 0u && qrtr_ports[p].server != NULL) {
			for (unsigned l = 0; l < 4; l++) {
				if (qrtr_ports[p].lookups[l].asked &&
				    qrtr_ports[p].lookups[l].service == service &&
				    (qrtr_ports[p].lookups[l].instance == 0u ||
				     qrtr_ports[p].lookups[l].instance == instance)) {
					cb = qrtr_ports[p].server;
					ctx = qrtr_ports[p].context;
					break;
				}
			}
		}
		lck_mtx_unlock(&qrtr_lock);
		if (cb != NULL) {
			lck_mtx_lock(&qrtr_calling);
			cb(ctx, arrived, service, instance & 0xffu, instance >> 8, node, port);
			lck_mtx_unlock(&qrtr_calling);
		}
	}
}

static void
pcie_qrtr_control(const struct qrtr_header *h, const struct qrtr_control *c)
{
	struct qrtr_control hello;
	int found = -1;

	bzero(&hello, sizeof(hello));
	hello.command = QRTR_HELLO;

	switch (c->command) {
	case QRTR_HELLO:
		if (qrtr_hellos++ == 0u) {
			int err = pcie_qrtr_out_packet(QRTR_HELLO, QRTR_CONTROL, h->from_node,
			    QRTR_CONTROL, &hello, sizeof(hello));

			tell("qrtr: HELLO from node %u; reply %s\n", h->from_node, err == 0 ? "SENT" : "FAILED");
		}
		break;
	case QRTR_NEW_SERVER:
		lck_mtx_lock(&qrtr_lock);
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].node == c->words[2] &&
			    qrtr_servers[i].port == c->words[3]) {
				found = (int)i;
				break;
			}
			if (!qrtr_servers[i].there && found < 0) {
				found = (int)i;
			}
		}
		if (found >= 0) {
			qrtr_servers[found].there = true;
			qrtr_servers[found].service = c->words[0];
			qrtr_servers[found].instance = c->words[1];
			qrtr_servers[found].node = c->words[2];
			qrtr_servers[found].port = c->words[3];
		}
		lck_mtx_unlock(&qrtr_lock);
		tell("qrtr: NEW_SERVER svc=%u(%#x) inst=%#x node=%u port=%u\n",
		    c->words[0], c->words[0], c->words[1], c->words[2], c->words[3]);
		pcie_qrtr_notify_server(true, c->words[0], c->words[1], c->words[2], c->words[3]);
		break;
	case QRTR_DEL_SERVER:
		lck_mtx_lock(&qrtr_lock);
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].node == c->words[2] &&
			    qrtr_servers[i].port == c->words[3]) {
				qrtr_servers[i].there = false;
				break;
			}
		}
		lck_mtx_unlock(&qrtr_lock);
		tell("qrtr: DEL_SERVER svc=%u node=%u port=%u\n", c->words[0], c->words[2], c->words[3]);
		pcie_qrtr_notify_server(false, c->words[0], c->words[1], c->words[2], c->words[3]);
		break;
	default:
		tell("qrtr: control cmd=%u from %u:%u w=%#x/%#x/%#x/%#x\n",
		    c->command, h->from_node, h->from_port, c->words[0], c->words[1], c->words[2], c->words[3]);
		break;
	}
}

static void
pcie_qrtr_handle_rx(const uint8_t *data, uint32_t length)
{
	struct qrtr_header h;
	uint32_t at = 0;
	hakios_qrtr_receive_t rx_cb = NULL;
	void *rx_ctx = NULL;

	if (qrtr_frame(data, length, &h, &at) != QRTR_FRAME_OK) {
		uint32_t w0 = 0u, w1 = 0u;

		if (length >= 4u) memcpy(&w0, data, 4u);
		if (length >= 8u) memcpy(&w1, data + 4u, 4u);
		tell("qrtr: bad/short frame len=%u w0=%#x w1=%#x\n", length, w0, w1);
		return;
	}
	if (qrtr_peer == 0u) {
		qrtr_peer = h.from_node;
	}
	if (h.type == QRTR_RESUME_TX) {
		return;
	}
	if (h.confirm) {
		struct qrtr_control resume;

		bzero(&resume, sizeof(resume));
		resume.command = QRTR_RESUME_TX;
		resume.words[0] = h.to_node;
		resume.words[1] = h.to_port;
		pcie_qrtr_out_packet(QRTR_RESUME_TX, h.to_port, h.from_node, h.from_port,
		    &resume, sizeof(resume));
	}
	if (h.to_port == QRTR_CONTROL) {
		struct qrtr_control c;

		bzero(&c, sizeof(c));
		memcpy(&c, data + at, h.size < sizeof(c) ? h.size : sizeof(c));
		pcie_qrtr_control(&h, &c);
		return;
	}
	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		if (qrtr_ports[p].number == h.to_port && h.type == QRTR_DATA) {
			rx_cb = qrtr_ports[p].receive;
			rx_ctx = qrtr_ports[p].context;
			break;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	if (h.type == QRTR_DATA && qrtr_rx_logged < 32u && h.size >= 7u) {
		const uint8_t *q = data + at;
		uint16_t txn, msg_id, msg_len;

		memcpy(&txn, q + 1u, 2u);
		memcpy(&msg_id, q + 3u, 2u);
		memcpy(&msg_len, q + 5u, 2u);
		tell("qrtr: rx #%u %u:%u->port=%u len=%u qmi(type=%u txn=%u msg=%#x mlen=%u) cb=%d\n",
		    ++qrtr_rx_logged, h.from_node, h.from_port, h.to_port, h.size,
		    q[0], txn, msg_id, msg_len, rx_cb != NULL);
	}
	if (rx_cb != NULL) {
		lck_mtx_lock(&qrtr_calling);
		rx_cb(rx_ctx, h.from_node, h.from_port, data + at, h.size);
		lck_mtx_unlock(&qrtr_calling);
	}
}

static void
pcie_qrtr_fresh(void)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		for (unsigned l = 0; l < 4; l++) {
			hakios_qrtr_server_t cb;
			uint32_t svc, inst;
			void *ctx;

			lck_mtx_lock(&qrtr_lock);
			if (qrtr_ports[p].number == 0u || !qrtr_ports[p].lookups[l].fresh) {
				lck_mtx_unlock(&qrtr_lock);
				continue;
			}
			qrtr_ports[p].lookups[l].fresh = false;
			cb = qrtr_ports[p].server;
			svc = qrtr_ports[p].lookups[l].service;
			inst = qrtr_ports[p].lookups[l].instance;
			ctx = qrtr_ports[p].context;
			lck_mtx_unlock(&qrtr_lock);
			if (cb == NULL) {
				continue;
			}
			for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
				if (pcie_qrtr_matches(svc, inst, i)) {
					lck_mtx_lock(&qrtr_calling);
					cb(ctx, true, qrtr_servers[i].service,
					    qrtr_servers[i].instance & 0xffu,
					    qrtr_servers[i].instance >> 8,
					    qrtr_servers[i].node, qrtr_servers[i].port);
					lck_mtx_unlock(&qrtr_calling);
				}
			}
		}
	}
}

static void
pcie_ch21_repost(uint64_t buf_iova)
{
	struct mhi_chan_ctxt *ch_ctxt = (struct mhi_chan_ctxt *)pool_va(OFF_CHAN_CTXT);
	struct mhi_tre *ch21 = (struct mhi_tre *)pool_va(OFF_CH21_RING);
	struct mhi_tre *tre = &ch21[ch21_wp_idx];

	tre->ptr = buf_iova;
	tre->dword[0] = WIFI_IPCR_BUF_SIZE;
	tre->dword[1] = (MHI_PKT_TYPE_TRANSFER << 16) | (1u << 9); /* IEOT */
	FlushPoC_DcacheRegion((vm_offset_t)tre, sizeof(*tre));
	ch21_wp_idx = (ch21_wp_idx + 1u) % WIFI_IPCR_RING_ELS;
	ch_ctxt[21].wp = ch_ctxt[21].rbase + (uint64_t)ch21_wp_idx * sizeof(struct mhi_tre);
	FlushPoC_DcacheRegion((vm_offset_t)&ch_ctxt[21], sizeof(struct mhi_chan_ctxt));
	__asm__ volatile ("dsb sy" ::: "memory");
	mhi_ring_db(mhi_chdboff + 8u * 21u, ch_ctxt[21].wp);
}

static void
pcie_qrtr_thread(__unused void *param, __unused wait_result_t result)
{
	struct mhi_tre *ch21 = (struct mhi_tre *)pool_va(OFF_CH21_RING);
	const uint64_t ring_base = WIFI_IOVA_BASE + OFF_CH21_RING;
	const uint64_t ring_end = ring_base + (uint64_t)WIFI_IPCR_RING_ELS * sizeof(struct mhi_tre);
	const uint64_t rx_base = WIFI_IOVA_BASE + OFF_CH21_RX_BUF;
	const uint64_t rx_end = rx_base + (uint64_t)WIFI_IPCR_BUFS * WIFI_IPCR_BUF_SIZE;

	qrtr_thread_is = current_thread();
	while (qrtr_thread_wanted && !stopping) {
		drain_er(0, true, NULL, NULL, NULL, NULL, NULL);
		for (unsigned burst = 0; burst < 32u; burst++) {
			uint32_t t_ch = 0xffu, t_len = 0u;
			uint64_t t_ptr = 0u;

			if (drain_er(1, false, NULL, NULL, &t_ch, &t_len, &t_ptr) == 0u) {
				break;
			}
			if (t_ch == 20u) {
				__sync_add_and_fetch(&ch20_tx_done, 1u);
			} else if (t_ch == 21u && t_ptr >= ring_base && t_ptr < ring_end) {
				uint32_t idx = (uint32_t)((t_ptr - ring_base) / sizeof(struct mhi_tre));
				uint64_t buf_iova;
				uint32_t max_len;
				uint8_t *rx_va;

				dcache_civac((vm_offset_t)&ch21[idx], sizeof(struct mhi_tre));
				buf_iova = ch21[idx].ptr;
				if (buf_iova >= rx_base && buf_iova < rx_end) {
					max_len = (t_len <= WIFI_IPCR_BUF_SIZE) ? t_len : WIFI_IPCR_BUF_SIZE;
					rx_va = (uint8_t *)pool_va((uint32_t)(buf_iova - WIFI_IOVA_BASE));
					dcache_civac((vm_offset_t)rx_va, max_len);
					pcie_qrtr_handle_rx(rx_va, max_len);
					pcie_ch21_repost(buf_iova);
				} else {
					tell("qrtr: ch21 bad buf_iova=%#llx (tre_idx=%u)\n",
					    (unsigned long long)buf_iova, idx);
				}
			}
		}
		pcie_qrtr_fresh();
		sleep_ms(1);
	}
	qrtr_thread_is = THREAD_NULL;
	qrtr_thread_running = false;
	thread_terminate(current_thread());
}

static struct hakios_qrtr_port *
pcie_qrtr_open(hakios_qrtr_receive_t receive, hakios_qrtr_server_t server, void *context)
{
	struct hakios_qrtr_port *port = NULL;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		if (qrtr_ports[p].number == 0u) {
			port = &qrtr_ports[p];
			bzero(port, sizeof(*port));
			port->number = qrtr_next_port++;
			port->receive = receive;
			port->server = server;
			port->context = context;
			break;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return port;
}

static int
pcie_qrtr_send(struct hakios_qrtr_port *port, uint32_t node, uint32_t to, const void *data, size_t length)
{
	if (port == NULL || port->number == 0u || length > HAKIOS_QRTR_MAX) {
		return EINVAL;
	}
	if (qrtr_tx_logged < 32u && length >= 7u) {
		const uint8_t *q = (const uint8_t *)data;
		uint16_t txn, msg_id, msg_len;

		memcpy(&txn, q + 1u, 2u);
		memcpy(&msg_id, q + 3u, 2u);
		memcpy(&msg_len, q + 5u, 2u);
		tell("qrtr: tx #%u port=%u->%u:%u len=%zu qmi(type=%u txn=%u msg=%#x mlen=%u)\n",
		    ++qrtr_tx_logged, port->number, node, to, length,
		    q[0], txn, msg_id, msg_len);
		if (msg_id == 0x36u && length <= 96u) {
			char hex[256];
			int hp = 0;

			bzero(hex, sizeof(hex));
			for (size_t i = 0; i < length && hp < (int)sizeof(hex) - 4; i++) {
				hp += snprintf(hex + hp, sizeof(hex) - (size_t)hp, "%02x", q[i]);
			}
			tell("qrtr: tx 0x36 raw[%zu]: %s\n", length, hex);
		}
	}
	return pcie_qrtr_out_packet(QRTR_DATA, port->number, node, to, data, (uint32_t)length);
}

static int
pcie_qrtr_lookup(struct hakios_qrtr_port *port, uint32_t service, uint32_t version, uint32_t instance)
{
	int err = ENOSPC;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned l = 0; l < 4 && port != NULL && port->number != 0u; l++) {
		if (!port->lookups[l].asked) {
			port->lookups[l].service = service;
			port->lookups[l].instance = (instance != 0u) ? ((version & 0xffu) | (instance << 8)) : 0u;
			port->lookups[l].asked = true;
			port->lookups[l].fresh = true;
			err = 0;
			break;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return err;
}

static void
pcie_qrtr_close(struct hakios_qrtr_port *port)
{
	uint32_t pnum;
	bool outside = (current_thread() != qrtr_thread_is);

	if (port == NULL || port->number == 0u) {
		return;
	}
	if (outside) {
		lck_mtx_lock(&qrtr_calling);
	}
	lck_mtx_lock(&qrtr_lock);
	pnum = port->number;
	port->number = 0u;
	lck_mtx_unlock(&qrtr_lock);
	if (outside) {
		lck_mtx_unlock(&qrtr_calling);
	}
	if (qrtr_peer != 0u && ipcr_open) {
		struct qrtr_control gone;

		bzero(&gone, sizeof(gone));
		gone.command = QRTR_DEL_CLIENT;
		gone.words[0] = QRTR_US;
		gone.words[1] = pnum;
		pcie_qrtr_out_packet(QRTR_DEL_CLIENT, pnum, qrtr_peer, QRTR_CONTROL, &gone, sizeof(gone));
	}
}

static const struct hakios_qrtr_ops pcie_qrtr_ops = {
	.open = pcie_qrtr_open,
	.send = pcie_qrtr_send,
	.lookup = pcie_qrtr_lookup,
	.close = pcie_qrtr_close,
};

/* ---- Dynamic SMMU mapping & exports for board/wifi.c --------------------------------------------- */

bool
hakios_pcie_qca6490_radio_window(uint64_t *physical, uint64_t *size)
{
	if (!started) {
		return false;
	}
	*physical = BAR0_WIN_PHYS;
	*size = BAR0_WIN_SIZE;
	return true;
}

bool
hakios_pcie_qca6490_is_up(void)
{
	return mhi_amss_up && ipcr_open;
}

bool
hakios_pcie_qca6490_radio_map(uint64_t phys, uint64_t size, unsigned long long *address)
{
	uint64_t span, iova;
	uint64_t *l2;

	if (!smmu_on || smmu_tables == 0 || size == 0u || address == NULL) {
		return false;
	}
	if ((phys & 0xfffu) != 0u) {
		tell("radio_map: unaligned phys=%#llx\n", (unsigned long long)phys);
		return false;
	}
	span = (size + 0x1fffffull) & ~0x1fffffull;
	if (radio_iova_next + span > WIFI_RADIO_IOVA_END) {
		tell("radio_map: out of IOVA space (next=%#llx span=%#llx)\n",
		    (unsigned long long)radio_iova_next, (unsigned long long)span);
		return false;
	}
	iova = radio_iova_next;
	l2 = (uint64_t *)(smmu_tables + 4096u);

	lck_mtx_lock(&hakios_smmu_lock);
	if ((phys & 0x1fffffull) == 0u && (size & 0x1fffffull) == 0u) {
		uint32_t blocks = (uint32_t)(span >> 21);

		for (uint32_t b = 0; b < blocks; b++) {
			uint32_t idx = (uint32_t)(((iova + ((uint64_t)b << 21)) >> 21) & 0x1ffu);

			l2[idx] = (phys + ((uint64_t)b << 21)) | SMMU_BLOCK_NC;
		}
		FlushPoC_DcacheRegion((vm_offset_t)l2, 4096u);
	} else {
		uint32_t n_l3 = (uint32_t)(span >> 21);
		uint64_t mapped_end = (size + 0xfffu) & ~0xfffu;

		if (extra_l3_count + n_l3 > WIFI_EXTRA_L3_MAX) {
			lck_mtx_unlock(&hakios_smmu_lock);
			tell("radio_map: out of extra L3 tables (%u + %u)\n", extra_l3_count, n_l3);
			return false;
		}
		for (uint32_t t = 0; t < n_l3; t++) {
			vm_offset_t l3_va = 0;
			uint64_t *l3;
			uint32_t l2_idx = (uint32_t)(((iova + ((uint64_t)t << 21)) >> 21) & 0x1ffu);

			if (kmem_alloc(kernel_map, &l3_va, 4096u,
			    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				lck_mtx_unlock(&hakios_smmu_lock);
				tell("radio_map: L3 alloc failed\n");
				return false;
			}
			extra_l3_tables[extra_l3_count++] = l3_va;
			l3 = (uint64_t *)l3_va;
			for (uint32_t p = 0; p < 512u; p++) {
				uint64_t off = ((uint64_t)t << 21) + ((uint64_t)p << 12);

				if (off < mapped_end) {
					l3[p] = (phys + off) | SMMU_PTE_NC;
				}
			}
			FlushPoC_DcacheRegion(l3_va, 4096u);
			l2[l2_idx] = kvtophys(l3_va) | 3ull;
		}
		FlushPoC_DcacheRegion((vm_offset_t)l2, 4096u);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	smmu_wr(smmu_ctx_base + SMMU_CB_TLBIASID, smmu_ctx);
	smmu_wr(smmu_ctx_base + SMMU_CB_TLBSYNC, 1u);
	for (unsigned ms = 0; (smmu_rd(smmu_ctx_base + SMMU_CB_TLBSTATUS) & 1u) != 0; ms++) {
		if (ms >= 100u) {
			lck_mtx_unlock(&hakios_smmu_lock);
			tell("radio_map: SMMU TLBSYNC timeout\n");
			return false;
		}
		sleep_ms(1);
	}
	lck_mtx_unlock(&hakios_smmu_lock);

	radio_iova_next += span;
	*address = iova;
	tell("radio_map: phys=%#llx sz=%#llx -> iova=%#llx..%#llx (%s)\n",
	    (unsigned long long)phys, (unsigned long long)size,
	    (unsigned long long)iova, (unsigned long long)(iova + span - 1u),
	    ((phys & 0x1fffffull) == 0u && (size & 0x1fffffull) == 0u) ? "2MiB" : "4KiB");
	return true;
}

/* ---- QMI WLFW raw probe (for Step 9) -------------------------------------------------------------- */

static volatile uint16_t probe_got_msg;
static volatile uint32_t probe_got_len;
static volatile bool probe_got_mem_ind;
static uint8_t probe_rx_buf[2048];
static uint8_t probe_mem_ind_buf[1024];
static uint32_t probe_mem_ind_len;

static void
probe_qmi_rx(__unused void *ctx, __unused uint32_t node, __unused uint32_t port,
    const void *data, size_t len)
{
	const uint8_t *b = (const uint8_t *)data;
	uint8_t flags;
	uint16_t msg_id, msg_len;

	if (len < 7u) {
		return;
	}
	flags = b[0];
	memcpy(&msg_id, b + 3u, 2u);
	memcpy(&msg_len, b + 5u, 2u);
	if (flags == QMI_CTL_IND && msg_id == QMI_WLFW_REQUEST_MEM_IND) {
		uint32_t cp = (len < sizeof(probe_mem_ind_buf)) ? (uint32_t)len : (uint32_t)sizeof(probe_mem_ind_buf);

		memcpy(probe_mem_ind_buf, b, cp);
		probe_mem_ind_len = cp;
		__asm__ volatile ("dmb ish" ::: "memory");
		probe_got_mem_ind = true;
		tell("qmi-probe: got IND msg=%#x len=%u (REQUEST_MEM_IND!)\n", msg_id, msg_len);
	} else if (flags == QMI_CTL_RESP) {
		uint32_t cp = (len < sizeof(probe_rx_buf)) ? (uint32_t)len : (uint32_t)sizeof(probe_rx_buf);

		memcpy(probe_rx_buf, b, cp);
		probe_got_len = cp;
		__asm__ volatile ("dmb ish" ::: "memory");
		probe_got_msg = msg_id;
	} else {
		tell("qmi-probe: rx flags=%u msg=%#x len=%u\n", flags, msg_id, msg_len);
	}
}

static void
probe_dump_tlvs(const char *tag, const uint8_t *buf, uint32_t total_len)
{
	uint32_t pos = 7u;

	while (pos + 3u <= total_len) {
		uint8_t t = buf[pos];
		uint16_t l;

		memcpy(&l, buf + pos + 1u, 2u);
		pos += 3u;
		if (pos + l > total_len) {
			break;
		}
		if (t == 0x02u && l == 4u) {
			uint16_t res, err;

			memcpy(&res, buf + pos, 2u);
			memcpy(&err, buf + pos + 2u, 2u);
			tell("qmi-probe: %s TLV 0x02 result=%u error=%u(%#x)\n", tag, res, err, err);
		} else if (t == 0x11u && l >= 8u && strcmp(tag, "CAP") == 0) {
			uint32_t cid, cfam;

			memcpy(&cid, buf + pos, 4u);
			memcpy(&cfam, buf + pos + 4u, 4u);
			tell("qmi-probe: CAP TLV 0x11 chip_id=%#x chip_family=%#x\n", cid, cfam);
		} else if (t == 0x12u && l >= 4u && strcmp(tag, "CAP") == 0) {
			uint32_t bid;

			memcpy(&bid, buf + pos, 4u);
			tell("qmi-probe: CAP TLV 0x12 board_id=%#x -> bdwlan.e%02x\n", bid, bid & 0xffu);
		} else if (t == 0x13u && l >= 4u && strcmp(tag, "CAP") == 0) {
			uint32_t sid;

			memcpy(&sid, buf + pos, 4u);
			tell("qmi-probe: CAP TLV 0x13 soc_id=%#x\n", sid);
		} else if (t == 0x14u && l >= 4u && strcmp(tag, "CAP") == 0) {
			uint32_t fwv;
			char ts[64];
			uint32_t tslen = (l > 4u) ? (l - 4u) : 0u;

			memcpy(&fwv, buf + pos, 4u);
			if (tslen >= sizeof(ts)) tslen = sizeof(ts) - 1u;
			bzero(ts, sizeof(ts));
			if (tslen > 0u) memcpy(ts, buf + pos + 4u, tslen);
			tell("qmi-probe: CAP TLV 0x14 fw_version=%#x ts='%s'\n", fwv, ts);
		} else if (t == 0x01u && strcmp(tag, "REQ_MEM") == 0 && l >= 1u) {
			uint8_t cnt = buf[pos];
			uint32_t cur = pos + 1u;
			uint64_t tot = 0;

			tell("qmi-probe: REQ_MEM count=%u (tlv_len=%u)\n", cnt, l);
			for (unsigned i = 0; i < cnt && cur + 12u <= pos + l; i++) {
				uint64_t sz;
				uint32_t mtype;

				memcpy(&sz, buf + cur, 8u);
				memcpy(&mtype, buf + cur + 8u, 4u);
				cur += 12u;
				tot += sz;
				tell("qmi-probe:   seg[%u] type=%u size=%llu (%llu KiB)\n",
				    i, mtype, (unsigned long long)sz, (unsigned long long)(sz >> 10));
			}
			tell("qmi-probe:   total=%llu (%llu MiB)\n",
			    (unsigned long long)tot, (unsigned long long)(tot >> 20));
		} else {
			uint32_t show = (l < 16u) ? l : 16u;
			char hex[64];
			int hp = 0;

			bzero(hex, sizeof(hex));
			for (uint32_t i = 0; i < show && hp < (int)sizeof(hex) - 4; i++) {
				hp += snprintf(hex + hp, sizeof(hex) - (size_t)hp, "%02x", buf[pos + i]);
			}
			tell("qmi-probe: %s TLV %#x len=%u data=%s%s\n", tag, t, l, hex, l > 16u ? "..." : "");
		}
		pos += l;
	}
}

static bool
probe_qmi_send_wait(struct hakios_qrtr_port *port, uint32_t node, uint32_t dport,
    uint16_t txn, uint16_t msg_id, const uint8_t *tlvs, uint16_t tlv_len, const char *tag)
{
	uint8_t msg[128];

	if (7u + tlv_len > sizeof(msg)) {
		return false;
	}
	msg[0] = 0u; /* request */
	memcpy(msg + 1u, &txn, 2u);
	memcpy(msg + 3u, &msg_id, 2u);
	memcpy(msg + 5u, &tlv_len, 2u);
	if (tlv_len > 0u && tlvs != NULL) {
		memcpy(msg + 7u, tlvs, tlv_len);
	}
	probe_got_msg = 0u;
	probe_got_len = 0u;
	if (pcie_qrtr_send(port, node, dport, msg, 7u + tlv_len) != 0) {
		tell("qmi-probe: %s send failed\n", tag);
		return false;
	}
	for (unsigned ms = 0; ms < 2000u && !stopping; ms += 10u) {
		if (probe_got_msg == msg_id) {
			probe_dump_tlvs(tag, probe_rx_buf, probe_got_len);
			return true;
		}
		sleep_ms(10);
	}
	tell("qmi-probe: %s timeout waiting for resp msg=%#x\n", tag, msg_id);
	return false;
}

static bool
mhi_start_channel(uint32_t chid, uint32_t dir, uint32_t ring_off, uint32_t els)
{
	struct mhi_chan_ctxt *ch_ctxt = (struct mhi_chan_ctxt *)pool_va(OFF_CHAN_CTXT);
	struct mhi_cmd_ctxt *cmd_ctxt = (struct mhi_cmd_ctxt *)pool_va(OFF_CMD_CTXT);
	struct mhi_tre *cmd_ring = (struct mhi_tre *)pool_va(OFF_CMD_RING);
	uint64_t rbase = WIFI_IOVA_BASE + ring_off;
	uint64_t next_wp;
	struct mhi_tre *tre;
	uint32_t seen_ch = 0xffu, seen_code = 0u;

	ch_ctxt[chid].cfg = MHI_CH_STATE_ENABLED | (MHI_BRSTMODE_DISABLE << 8);
	ch_ctxt[chid].chtype = dir;
	ch_ctxt[chid].erindex = 1u;
	ch_ctxt[chid].rbase = rbase;
	ch_ctxt[chid].rlen = (uint64_t)els * sizeof(struct mhi_tre);
	ch_ctxt[chid].rp = rbase;
	ch_ctxt[chid].wp = rbase;
	FlushPoC_DcacheRegion((vm_offset_t)&ch_ctxt[chid], sizeof(struct mhi_chan_ctxt));

	tre = &cmd_ring[cmd_wp_idx];
	tre->ptr = 0u;
	tre->dword[0] = 0u;
	tre->dword[1] = (chid << 24) | (MHI_CMD_TYPE_START << 16);
	FlushPoC_DcacheRegion((vm_offset_t)tre, sizeof(*tre));

	cmd_wp_idx = (cmd_wp_idx + 1u) % WIFI_CMD_RING_ELS;
	next_wp = cmd_ctxt[0].rbase + (uint64_t)cmd_wp_idx * sizeof(struct mhi_tre);
	cmd_ctxt[0].wp = next_wp;
	FlushPoC_DcacheRegion((vm_offset_t)&cmd_ctxt[0], sizeof(struct mhi_cmd_ctxt));
	__asm__ volatile ("dsb sy" ::: "memory");

	if (mhi_chdboff != 0u) {
		mhi_ring_db(mhi_chdboff + 8u * MHI_DEV_WAKE_DB, 1ULL);
	}
	wr(bar0_base + MHI_CRDB_HIGHER, (uint32_t)(next_wp >> 32));
	wr(bar0_base + MHI_CRDB_LOWER, (uint32_t)next_wp);

	for (unsigned ms = 0; ms < 5000u; ms += 10u) {
		seen_code = 0u;
		drain_er(0, true, &seen_ch, &seen_code, NULL, NULL, NULL);
		if (seen_code != 0u) {
			tell("step 9: START ch%u -> cmd_cc=%#x (ev_ch=%u)\n", chid, seen_code, seen_ch);
			return seen_code == 1u;
		}
		sleep_ms(10);
	}
	tell("step 9: START ch%u timed out waiting for cmd completion\n", chid);
	return false;
}

static bool
step9_start_ipcr_and_probe(bool do_qmi_probe)
{
	struct mhi_tre *ch21 = (struct mhi_tre *)pool_va(OFF_CH21_RING);
	struct mhi_chan_ctxt *ch_ctxt = (struct mhi_chan_ctxt *)pool_va(OFF_CHAN_CTXT);
	struct qrtr_control hello;
	thread_t th;
	uint32_t wlfw_node = 0u, wlfw_port = 0u;
	bool found_wlfw = false;

	bzero(qrtr_servers, sizeof(qrtr_servers));
	bzero(qrtr_ports, sizeof(qrtr_ports));
	qrtr_peer = 0u;
	qrtr_hellos = 0u;
	ch20_tx_posted = 0u;
	ch20_tx_done = 0u;
	qrtr_tx_logged = 0u;
	qrtr_rx_logged = 0u;

	drain_er(0, true, NULL, NULL, NULL, NULL, NULL);
	if (!mhi_start_channel(20u, MHI_CH_TYPE_OUTBOUND, OFF_CH20_RING, WIFI_IPCR_RING_ELS)) {
		return false;
	}
	if (!mhi_start_channel(21u, MHI_CH_TYPE_INBOUND, OFF_CH21_RING, WIFI_IPCR_RING_ELS)) {
		return false;
	}

	/* Queue 8 x 16 KiB RX TREs on CH21 (INBOUND IPCR). */
	for (unsigned k = 0; k < WIFI_IPCR_BUFS; k++) {
		struct mhi_tre *tre = &ch21[ch21_wp_idx];
		uint64_t buf_iova = WIFI_IOVA_BASE + OFF_CH21_RX_BUF + (uint64_t)k * WIFI_IPCR_BUF_SIZE;

		tre->ptr = buf_iova;
		tre->dword[0] = WIFI_IPCR_BUF_SIZE;
		tre->dword[1] = (MHI_PKT_TYPE_TRANSFER << 16) | (1u << 9); /* IEOT */
		FlushPoC_DcacheRegion((vm_offset_t)tre, sizeof(*tre));
		ch21_wp_idx = (ch21_wp_idx + 1u) % WIFI_IPCR_RING_ELS;
	}
	ch_ctxt[21].wp = ch_ctxt[21].rbase + (uint64_t)ch21_wp_idx * sizeof(struct mhi_tre);
	FlushPoC_DcacheRegion((vm_offset_t)&ch_ctxt[21], sizeof(struct mhi_chan_ctxt));
	__asm__ volatile ("dsb sy" ::: "memory");
	mhi_ring_db(mhi_chdboff + 8u * 21u, ch_ctxt[21].wp);

	ipcr_open = true;
	qrtr_thread_wanted = true;
	qrtr_thread_running = true;
	if (kernel_thread_start(pcie_qrtr_thread, NULL, &th) != KERN_SUCCESS) {
		qrtr_thread_wanted = false;
		qrtr_thread_running = false;
		ipcr_open = false;
		tell("step 9: failed to start QRTR thread\n");
		return false;
	}
	thread_set_thread_name(th, "wifi-pcie-qrtr");
	thread_deallocate(th);

	hakios_qmi_set_transport(&pcie_qrtr_ops);

	/* Broadcast QRTR v1 HELLO (type=2, cmd=2). */
	bzero(&hello, sizeof(hello));
	hello.command = QRTR_HELLO;
	if (pcie_qrtr_out_packet(QRTR_HELLO, QRTR_CONTROL, 0u, QRTR_CONTROL, &hello, sizeof(hello)) != 0) {
		tell("step 9: QRTR HELLO send failed\n");
		return false;
	}
	tell("step 9: IPCR ch20/21 up, QRTR thread running, HELLO sent\n");

	/* Wait up to 2 s for WLFW (service 0x45 = 69) to announce itself. */
	for (unsigned ms = 0; ms < 2000u && !stopping; ms += 20u) {
		lck_mtx_lock(&qrtr_lock);
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].service == WLFW_SERVICE_ID) {
				wlfw_node = qrtr_servers[i].node;
				wlfw_port = qrtr_servers[i].port;
				found_wlfw = true;
				break;
			}
		}
		lck_mtx_unlock(&qrtr_lock);
		if (found_wlfw) {
			break;
		}
		sleep_ms(20);
	}
	if (!found_wlfw) {
		tell("step 9: WLFW service %#x not seen in 2s\n", WLFW_SERVICE_ID);
		smmu_check_fault("step9");
		return false;
	}
	tell("step 9: WLFW found at node=%u port=%u\n", wlfw_node, wlfw_port);

	if (do_qmi_probe) {
		struct hakios_qrtr_port *port = pcie_qrtr_open(probe_qmi_rx, NULL, NULL);
		static const uint8_t ind_tlvs[] = {
			0x10u, 0x01u, 0x00u, 0x01u,                         /* fw_ready_enable */
			0x15u, 0x04u, 0x00u, 0x4cu, 0x45u, 0x4eu, 0x4bu,    /* client_id = 0x4b4e454c */
			0x16u, 0x01u, 0x00u, 0x01u,                         /* request_mem_enable */
			0x17u, 0x01u, 0x00u, 0x01u,                         /* fw_mem_ready_enable */
			0x18u, 0x01u, 0x00u, 0x01u,                         /* fw_init_done_enable */
		};
		static const uint8_t hcap_tlvs[] = {
			0x10u, 0x04u, 0x00u, 0x01u, 0x00u, 0x00u, 0x00u, /* num_clients = 1 */
		};

		if (port == NULL) {
			tell("qmi-probe: failed to open QRTR port\n");
			return false;
		}
		probe_got_mem_ind = false;
		probe_mem_ind_len = 0u;
		probe_qmi_send_wait(port, wlfw_node, wlfw_port, 1u, QMI_WLFW_IND_REGISTER_REQ,
		    ind_tlvs, (uint16_t)sizeof(ind_tlvs), "IND_REG");
		probe_qmi_send_wait(port, wlfw_node, wlfw_port, 2u, QMI_WLFW_HOST_CAP_REQ,
		    hcap_tlvs, (uint16_t)sizeof(hcap_tlvs), "HOST_CAP");
		probe_qmi_send_wait(port, wlfw_node, wlfw_port, 3u, QMI_WLFW_CAP_REQ,
		    NULL, 0u, "CAP");
		for (unsigned ms = 0; ms < 2000u && !stopping && !probe_got_mem_ind; ms += 20u) {
			sleep_ms(20);
		}
		if (probe_got_mem_ind) {
			probe_dump_tlvs("REQ_MEM", probe_mem_ind_buf, probe_mem_ind_len);
		} else {
			tell("qmi-probe: no REQUEST_MEM_IND within 2s\n");
		}
		pcie_qrtr_close(port);
	}
	smmu_check_fault("step9");
	tell("step 9: done\n");
	return true;
}

static bool
step10_ath11k(void)
{
	int err;

	tell("step 10: starting ath11k PCIe (hakios_lx_start)\n");
	ath11k_running = true;
	err = hakios_lx_start();
	{
		vm_offset_t bhi = bar0_base + mhi_bhioff;

		tell("step 10: post-lx EE=%#x MHISTATUS=%#x MHICTRL=%#x ERR=%#x DBG1=%#x DBG2=%#x DBG3=%#x pool0_pa=%#llx ch20(posted=%u done=%u)\n",
		    rd(bhi + BHI_EXECENV), rd(bar0_base + MHI_MHISTATUS), rd(bar0_base + MHI_MHICTRL),
		    rd(bhi + BHI_ERRCODE), rd(bhi + BHI_ERRDBG1), rd(bhi + BHI_ERRDBG2), rd(bhi + BHI_ERRDBG3),
		    pool_chunks[0] ? (unsigned long long)kvtophys(pool_chunks[0]) : 0ull,
		    ch20_tx_posted, __sync_fetch_and_add(&ch20_tx_done, 0u));
	}
	smmu_check_fault("step10");
	tell("step 10: hakios_lx_start() returned %d\n", err);
	if (err == 0 && hakios_wifi_option("wifi_station") != 0 && !stopping) {
		hakios_wifi_join_given();
	}
	return err == 0;
}

static void
pcie_thread(__unused void *param, __unused wait_result_t result)
{
	uint32_t max_step = target_step;
	bool ok = true;

	for (unsigned w = 0; w < 150 && !stopping && rootvnode == NULLVP; w++) {
		sleep_ms(200);
	}
	for (unsigned w = 0; w < 30 && !stopping; w++) {
		sleep_ms(100);
	}
	if (!stopping) {
		tell("starting Stage 3 probe up to step %u (bt=%u msi=%u fw_v1=%u fw_v2=%u)\n",
		    max_step, bt_active, want_msi, force_fw_v1, force_fw_v2);
		if (ok && max_step >= 1 && !stopping) ok = step1_map_and_inspect();
		if (ok && max_step >= 2 && !stopping) ok = step2_power_and_gpio();
		if (ok && max_step >= 3 && !stopping) ok = step3_clocks_and_parf();
		if (ok && max_step >= 4 && !stopping) ok = step4_qmp_phy();
		if (ok && max_step >= 5 && !stopping) ok = step5_link_train();
		if (ok && max_step >= 6 && !stopping) ok = step6_ep_and_mhi();
		if (ok && max_step >= 7 && !stopping) ok = step7_smmu_and_fw();
		if (ok && max_step >= 8 && !stopping) ok = step8_mhi_boot_amss();
		if (ok && max_step >= 9 && !stopping) ok = step9_start_ipcr_and_probe(max_step == 9u);
		if (ok && max_step >= 10 && !stopping) ok = step10_ath11k();
		tell("Stage 3 probe finished: %s (target=%u)\n", ok ? "OK" : "FAILED", max_step);
	}

	lck_mtx_lock(&state_lock);
	thread_running = false;
	lck_mtx_unlock(&state_lock);
	thread_terminate(current_thread());
}

/* ---- entry points called from wifi.c -------------------------------------------------------------- */

void
hakios_pcie_qca6490_init(void)
{
	thread_t thread;
	uint32_t val = 0;

	if (!PE_parse_boot_argn("wifi_pcie", &val, sizeof(val)) || val == 0) {
		uint32_t wifi_on = 0;

		if (hakios_board()->wifi.radio_model == 1u &&
		    PE_parse_boot_argn("wifi", &wifi_on, sizeof(wifi_on)) && wifi_on == 1u) {
			val = 10u;
			want_msi = 1u;
		} else {
			return;
		}
	} else {
		want_msi = 0;
	}
	if (val > 10u) {
		val = 10u;
	}
	target_step = val;
	bt_active = 0;
	force_fw_v1 = 0;
	force_fw_v2 = 0;
	PE_parse_boot_argn("bt", &bt_active, sizeof(bt_active));
	PE_parse_boot_argn("wifi_pcie_msi", &want_msi, sizeof(want_msi));
	PE_parse_boot_argn("wifi_fw_v1", &force_fw_v1, sizeof(force_fw_v1));
	PE_parse_boot_argn("wifi_fw_v2", &force_fw_v2, sizeof(force_fw_v2));
	if (target_step >= 10u) {
		hakios_lx_net_early();
	}
	started = true;
	torn_down = false;
	stopping = false;
	quiescing = false;
	thread_running = true;

	if (kernel_thread_start(pcie_thread, NULL, &thread) != KERN_SUCCESS) {
		thread_running = false;
		started = false;
		tell("failed to start probe thread\n");
		return;
	}
	thread_deallocate(thread);
	tell("probe thread scheduled (wifi_pcie=%u)\n", target_step);
}

void
hakios_pcie_qca6490_stop(void)
{
	if (!started) {
		return;
	}
	stopping = true;
	for (unsigned ms = 0; thread_running && ms < 5000; ms += 10) {
		sleep_ms(10);
	}
	lck_mtx_lock(&state_lock);
	teardown("run ending");
	lck_mtx_unlock(&state_lock);
}

void
hakios_pcie_qca6490_quiesce(void)
{
	if (!started) {
		return;
	}
	quiescing = true;
	stopping = true;
	teardown("quiesce");
}
