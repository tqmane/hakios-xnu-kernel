// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SM8350 PCIe0 RC + QMP PHY + QCA6490 Wi-Fi Stage 1 bring-up (OnePlus 9 Pro / LE2120).
 *
 * Gated on boot-arg `wifi_pcie=1..6` (default 0 = complete no-op):
 *   1  Map MMIO, resolve RPMh VRM/ARC resources, log initial GDSC/vote/GPIO state
 *   2  Configure GPIOs, enable QCA6490 VRM rails via RPMh, raise WLAN_EN
 *   3  Enable gcc_pcie_0_gdsc, PCIe0 clocks, pulse BCRs, program PARF
 *   4  Run 75-entry QMP PHY init sequence, enable pipe clock, wait for PHY READY
 *   5  Deassert PERST#, program iATU0 + DWC RC, enable LTSSM, wait for LINK UP
 *   6  Poll EP config space (17cb:1103), assign BAR0, program iATU1, read MHI/BHI
 *
 * Hardware addresses, clocks, resets, supplies, GPIOs, and the 75-entry QMP PHY
 * sequence come from the phone's live FDT and the Lahaina kernel sources
 * (gcc-lahaina.c, pinctrl-lahaina.c, pci-msm.c). No SMMU/DMA/firmware download
 * is performed in Stage 1.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/board/input.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>

#include "board.h"
#include "cmd_db.h"
#include "kernel.h"
#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "time.h"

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
#define PARF_BDF_TO_SID_CFG             0x2c00u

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

/* MHI & BHI register offsets inside BAR0. */
#define MHI_MHIREGLEN                   0x000u
#define MHI_MHIVER                      0x008u
#define MHI_MHICFG                      0x010u
#define MHI_CHDBOFF                     0x018u
#define MHI_ERDBOFF                     0x020u
#define MHI_BHIOFF                      0x028u
#define MHI_MHICTRL                     0x038u
#define MHI_MHISTATUS                   0x048u

#define BHI_VER_MIN                     0x000u
#define BHI_VER_MAJ                     0x004u
#define BHI_EXECENV                     0x028u
#define BHI_STATUS                      0x02cu
#define BHI_ERRCODE                     0x030u
#define BHI_SERIALNU                    0x040u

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

static uint32_t rail_addr[8];
static bool rail_voted[8];
static uint32_t cx_lvl_addr;

static uint32_t saved_gdscr, saved_gdsc_vote, saved_vote0, saved_vote2, saved_clkref;
static uint32_t saved_pipe_src;
static bool gdsc_touched, clocks_touched, phy_touched, pins_touched, parf_touched;
static uint32_t bt_active;
static uint32_t target_step;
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

/* ---- teardown ------------------------------------------------------------------------------------- */

static void
teardown(const char *why)
{
	if (!started || torn_down) {
		return;
	}
	torn_down = true;
	tell("teardown (%s)\n", why);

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

	bhioff = rd(bar0_base + MHI_BHIOFF);
	tell("step 6: MHI MHIREGLEN=%#x MHIVER=%#x MHICFG=%#x CHDBOFF=%#x ERDBOFF=%#x BHIOFF=%#x MHICTRL=%#x MHISTATUS=%#x\n",
	    reglen, rd(bar0_base + MHI_MHIVER), rd(bar0_base + MHI_MHICFG),
	    rd(bar0_base + MHI_CHDBOFF), rd(bar0_base + MHI_ERDBOFF),
	    bhioff, rd(bar0_base + MHI_MHICTRL), rd(bar0_base + MHI_MHISTATUS));

	if (bhioff != 0xffffffffu && bhioff < BAR0_WIN_SIZE && (bhioff & 3u) == 0u) {
		vm_offset_t bhi = bar0_base + bhioff;

		tell("step 6: BHI VER_MIN=%#x VER_MAJ=%#x EXECENV=%#x STATUS=%#x ERRCODE=%#x SERIALNU=%#x\n",
		    rd(bhi + BHI_VER_MIN), rd(bhi + BHI_VER_MAJ),
		    rd(bhi + BHI_EXECENV), rd(bhi + BHI_STATUS),
		    rd(bhi + BHI_ERRCODE), rd(bhi + BHI_SERIALNU));
	} else {
		tell("step 6: BHIOFF=%#x out of range; skipping BHI readout\n", bhioff);
	}
	tell("step 6: done\n");
	return true;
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
		tell("starting Stage 1 probe up to step %u (bt=%u)\n", max_step, bt_active);
		if (ok && max_step >= 1 && !stopping) ok = step1_map_and_inspect();
		if (ok && max_step >= 2 && !stopping) ok = step2_power_and_gpio();
		if (ok && max_step >= 3 && !stopping) ok = step3_clocks_and_parf();
		if (ok && max_step >= 4 && !stopping) ok = step4_qmp_phy();
		if (ok && max_step >= 5 && !stopping) ok = step5_link_train();
		if (ok && max_step >= 6 && !stopping) ok = step6_ep_and_mhi();
		tell("Stage 1 probe finished: %s (target=%u)\n", ok ? "OK" : "FAILED", max_step);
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
		return;
	}
	if (val > 6u) {
		val = 6u;
	}
	target_step = val;
	bt_active = 0;
	PE_parse_boot_argn("bt", &bt_active, sizeof(bt_active));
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
