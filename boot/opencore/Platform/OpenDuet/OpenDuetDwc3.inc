/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Minimal polled DWC3 USB 2.0 High-Speed gadget implementing HAKIOS_USB_DEVICE_GUID
 * for OpenDuet (included by OpenDuet.c; no proprietary XBL/DXE drivers required).
 */

#define DWC3_GCTL          0xc110u
#define DWC3_GUSB2PHYCFG0  0xc200u
#define DWC3_GEVNTADRLO0   0xc400u
#define DWC3_GEVNTADRHI0   0xc404u
#define DWC3_GEVNTSIZ0     0xc408u
#define DWC3_GEVNTCOUNT0   0xc40cu
#define DWC3_DCFG          0xc700u
#define DWC3_DCTL          0xc704u
#define DWC3_DEVTEN        0xc708u
#define DWC3_DSTS          0xc70cu
#define DWC3_DALEPENA      0xc720u
#define DWC3_DEPCMDPAR2(n) (0xc800u + (uint32_t)(n) * 0x10u)
#define DWC3_DEPCMDPAR1(n) (0xc804u + (uint32_t)(n) * 0x10u)
#define DWC3_DEPCMDPAR0(n) (0xc808u + (uint32_t)(n) * 0x10u)
#define DWC3_DEPCMD(n)     (0xc80cu + (uint32_t)(n) * 0x10u)

#define DWC3_DEPCMD_DEPSTARTCFG     0x09u
#define DWC3_DEPCMD_DEPXFERCFG      0x02u
#define DWC3_DEPCMD_DEPCFG          0x01u
#define DWC3_DEPCMD_DEPSTRTXFER     0x06u
#define DWC3_DEPCMD_DEPUPDXFER      0x07u
#define DWC3_DEPCMD_DEPENDXFER      0x08u
#define DWC3_DEPCMD_DEPSETSTALL     0x04u
#define DWC3_DEPCMD_DEPCLEARSTALL   0x05u
#define DWC3_DEPCMD_CMDACT          (1u << 10)
#define DWC3_DEPCMD_CMDIOC          (1u << 8)
#define DWC3_DEPCMD_HIPRI_FORCE     (1u << 11)

#define DWC3_TRB_CTRL_HWO           (1u << 0)
#define DWC3_TRB_CTRL_LST           (1u << 1)
#define DWC3_TRB_CTRL_IOC           (1u << 11)
#define DWC3_TRB_CTRL_NORMAL        (1u << 4)
#define DWC3_TRB_CTRL_CTL_SETUP     (2u << 4)
#define DWC3_TRB_CTRL_CTL_STS2      (3u << 4)
#define DWC3_TRB_CTRL_CTL_STS3      (4u << 4)
#define DWC3_TRB_CTRL_CTL_DATA      (5u << 4)

#define QSCRATCH_HS_PHY_CTRL        0xf8810u
#define DWC3_EVENT_BUF_BYTES        4096u
#define DWC3_EP0_BUF_BYTES          512u
#define DWC3_BULK_MAXPKT            512u

enum {
	DWC3_EVT_NONE = 0,
	DWC3_EVT_STATE = 1,
	DWC3_EVT_XFER = 2,
};
enum {
	DWC3_XFER_OK = 1,
	DWC3_XFER_CANCELLED = 2,
	DWC3_XFER_ERROR = 3,
};
enum {
	DWC3_STATE_CONNECTED = 0,
	DWC3_STATE_DISCONNECTED = 1,
};

typedef union {
	uint32_t device_state;
	struct {
		uint32_t status;
		uint8_t endpoint_index;
		uint64_t bytes_completed;
		void *data_buffer;
	} transfer;
	uint64_t raw[8];
} duet_usb_event_data;

typedef struct {
	const void *device_descriptor;
	const void **descriptors;
	const void *ss_device_descriptor;
	const void **ss_descriptors;
	const void *device_qualifier;
	const void *bos;
	uint8_t string_count;
	const void **strings;
} duet_usb_desc_set;

typedef struct {
	uint64_t revision;
	void *start;
	efi_status (*send)(uint8_t endpoint, uint64_t size, void *buffer);
	efi_status (EFIAPI *handle_event)(uint32_t *event, uint64_t *size, duet_usb_event_data *data);
	efi_status (EFIAPI *allocate_transfer_buffer)(uint64_t size, void **buffer);
	efi_status (EFIAPI *free_transfer_buffer)(void *buffer);
	efi_status (*stop)(void);
	efi_status (*abort_xfer)(uint8_t endpoint);
	efi_status (EFIAPI *set_endpoint_stall_state)(uint8_t endpoint, uint8_t state);
	efi_status (*start_ex)(duet_usb_desc_set *set);
} duet_usb_device_protocol;

typedef struct {
	uint32_t bpl;
	uint32_t bph;
	uint32_t size;
	uint32_t ctrl;
} duet_dwc3_trb;

typedef struct {
	uint32_t events[DWC3_EVENT_BUF_BYTES / 4];
	duet_dwc3_trb trb[4];
	uint8_t setup[64];
	uint8_t ep0_buf[DWC3_EP0_BUF_BYTES];
} __attribute__((aligned(4096))) duet_dwc3_dma;

static const efi_guid hakios_usb_guid = { 0x0ebd8a1f, 0x88b5, 0x4b1e, { 0xa6, 0x59, 0x8d, 0x79, 0xf2, 0x94, 0x2b, 0x31 } };

static uint64_t dwc3_base;
static int dwc3_ready;
static duet_dwc3_dma *dwc3_dma;
static uint32_t dwc3_evt_pos;
static uint32_t dwc3_ep_rsc[4];
static int dwc3_ep_busy[4];
static uint32_t dwc3_bulk_trb_len[2];
static void *dwc3_bulk_buf[2];
static int dwc3_ep0_phase; /* 0=setup, 1=data, 2=status */
static int dwc3_ep0_dir_in;
static int dwc3_pending_connect;
static int dwc3_configured;

static uint8_t dwc3_dev_desc[18];
static uint8_t dwc3_cfg_desc[64];
static uint32_t dwc3_cfg_len;
static uint8_t dwc3_qual_desc[10];
static uint8_t dwc3_bos_desc[64];
static uint32_t dwc3_bos_len;
static uint8_t dwc3_str_desc[8][64];
static uint32_t dwc3_str_count;

static inline uint32_t dwc3_rd(uint32_t off)
{
	return *(volatile uint32_t *)(uintptr_t)(dwc3_base + off);
}

static inline void dwc3_wr(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(uintptr_t)(dwc3_base + off) = val;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static int dwc3_cmd(unsigned ep, uint32_t cmd, uint32_t p0, uint32_t p1, uint32_t p2, uint32_t *out_rsc)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), from = READ_SYSREG(CNTVCT_EL0);
	uint32_t c;

	dwc3_wr(DWC3_DEPCMDPAR2(ep), p2);
	dwc3_wr(DWC3_DEPCMDPAR1(ep), p1);
	dwc3_wr(DWC3_DEPCMDPAR0(ep), p0);
	dwc3_wr(DWC3_DEPCMD(ep), cmd | DWC3_DEPCMD_CMDACT);
	do {
		c = dwc3_rd(DWC3_DEPCMD(ep));
		if (READ_SYSREG(CNTVCT_EL0) - from > freq / 10) {
			return -1;
		}
	} while (c & DWC3_DEPCMD_CMDACT);
	if (out_rsc != NULL) {
		*out_rsc = (c >> 16) & 0x7fu;
	}
	return (int)((c >> 12) & 0xfu);
}

static int dwc3_ep_cfg(unsigned ep, uint32_t type, uint32_t maxpkt, uint32_t fifo, uint32_t epnum, uint32_t action)
{
	uint32_t p0 = (type << 1) | (maxpkt << 3) | (fifo << 17) | (action << 30);
	uint32_t p1 = (1u << 8) | (1u << 10) | (epnum << 25);
	return dwc3_cmd(ep, DWC3_DEPCMD_DEPCFG, p0, p1, 0, NULL);
}

static int dwc3_start_trb(unsigned ep, uint64_t buf_pa, uint32_t len, uint32_t ctrl)
{
	duet_dwc3_trb *t = &dwc3_dma->trb[ep];
	uint64_t trb_pa = (uint64_t)(uintptr_t)t;

	t->bpl = (uint32_t)buf_pa;
	t->bph = (uint32_t)(buf_pa >> 32);
	t->size = len & 0x00ffffffu;
	t->ctrl = ctrl | DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_IOC;
	cache_flush(t, sizeof(*t));
	dwc3_ep_busy[ep] = 1;
	return dwc3_cmd(ep, DWC3_DEPCMD_DEPSTRTXFER, (uint32_t)(trb_pa >> 32), (uint32_t)trb_pa, 0, &dwc3_ep_rsc[ep]);
}

static void dwc3_arm_setup(void)
{
	memset(dwc3_dma->setup, 0, 8);
	cache_flush(dwc3_dma->setup, 64);
	dwc3_ep0_phase = 0;
	dwc3_start_trb(0, (uint64_t)(uintptr_t)dwc3_dma->setup, 8, DWC3_TRB_CTRL_CTL_SETUP);
}

static void dwc3_ep0_stall(void)
{
	dwc3_cmd(0, DWC3_DEPCMD_DEPSETSTALL, 0, 0, 0, NULL);
	dwc3_arm_setup();
}

static void dwc3_enable_bulk(void)
{
	dwc3_cmd(0, DWC3_DEPCMD_DEPSTARTCFG | (2u << 16), 0, 0, 0, NULL);
	dwc3_ep_cfg(2, 2u, DWC3_BULK_MAXPKT, 0u, 2u, 0u);
	dwc3_ep_cfg(3, 2u, DWC3_BULK_MAXPKT, 1u, 3u, 0u);
	dwc3_cmd(2, DWC3_DEPCMD_DEPXFERCFG, 1u, 0, 0, NULL);
	dwc3_cmd(3, DWC3_DEPCMD_DEPXFERCFG, 1u, 0, 0, NULL);
	dwc3_wr(DWC3_DALEPENA, (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3));
	dwc3_configured = 1;
	dwc3_ep_busy[2] = 0;
	dwc3_ep_busy[3] = 0;
}

static void dwc3_handle_setup(void)
{
	const uint8_t *s;
	uint8_t req_type, req;
	uint16_t val, len;

	cache_flush(dwc3_dma->setup, 64);
	s = dwc3_dma->setup;
	req_type = s[0];
	req = s[1];
	val = (uint16_t)s[2] | ((uint16_t)s[3] << 8);
	len = (uint16_t)s[6] | ((uint16_t)s[7] << 8);
	dwc3_ep0_dir_in = (req_type & 0x80u) != 0;

	if ((req_type & 0x60u) != 0) {
		dwc3_ep0_stall();
		return;
	}
	if (req == 0x05u) { /* SET_ADDRESS */
		uint32_t dcfg = dwc3_rd(DWC3_DCFG) & ~(0x7fu << 3);
		dwc3_wr(DWC3_DCFG, dcfg | (((uint32_t)val & 0x7fu) << 3));
		dwc3_ep0_phase = 2;
		dwc3_start_trb(1, 0, 0, DWC3_TRB_CTRL_CTL_STS2);
		return;
	}
	if (req == 0x09u) { /* SET_CONFIGURATION */
		if (val != 0) {
			dwc3_enable_bulk();
			dwc3_pending_connect = 1;
		} else {
			dwc3_wr(DWC3_DALEPENA, 3u);
			dwc3_configured = 0;
		}
		dwc3_ep0_phase = 2;
		dwc3_start_trb(1, 0, 0, DWC3_TRB_CTRL_CTL_STS2);
		return;
	}
	if (req == 0x0bu || req == 0x01u || req == 0x03u) { /* SET_INTERFACE / CLEAR_FEATURE / SET_FEATURE */
		dwc3_ep0_phase = 2;
		dwc3_start_trb(1, 0, 0, DWC3_TRB_CTRL_CTL_STS2);
		return;
	}
	if (req == 0x00u) { /* GET_STATUS */
		uint32_t n = len < 2u ? len : 2u;
		dwc3_dma->ep0_buf[0] = 0;
		dwc3_dma->ep0_buf[1] = 0;
		cache_flush(dwc3_dma->ep0_buf, DWC3_EP0_BUF_BYTES);
		dwc3_ep0_phase = 1;
		dwc3_start_trb(1, (uint64_t)(uintptr_t)dwc3_dma->ep0_buf, n, DWC3_TRB_CTRL_CTL_DATA);
		return;
	}
	if (req == 0x06u) { /* GET_DESCRIPTOR */
		uint8_t dtype = (uint8_t)(val >> 8);
		uint8_t didx = (uint8_t)(val & 0xffu);
		const uint8_t *src = NULL;
		uint32_t slen = 0;

		if (dtype == 1u) {
			src = dwc3_dev_desc;
			slen = sizeof(dwc3_dev_desc);
		} else if (dtype == 2u) {
			src = dwc3_cfg_desc;
			slen = dwc3_cfg_len;
		} else if (dtype == 3u && didx < dwc3_str_count) {
			src = dwc3_str_desc[didx];
			slen = src[0];
		} else if (dtype == 6u) {
			src = dwc3_qual_desc;
			slen = sizeof(dwc3_qual_desc);
		} else if (dtype == 15u && dwc3_bos_len > 0) {
			src = dwc3_bos_desc;
			slen = dwc3_bos_len;
		}
		if (src == NULL || slen == 0 || slen > DWC3_EP0_BUF_BYTES) {
			dwc3_ep0_stall();
			return;
		}
		if (slen > len) {
			slen = len;
		}
		memcpy(dwc3_dma->ep0_buf, src, slen);
		cache_flush(dwc3_dma->ep0_buf, DWC3_EP0_BUF_BYTES);
		dwc3_ep0_phase = 1;
		dwc3_start_trb(1, (uint64_t)(uintptr_t)dwc3_dma->ep0_buf, slen, DWC3_TRB_CTRL_CTL_DATA);
		return;
	}
	if (req == 0x08u) { /* GET_CONFIGURATION */
		dwc3_dma->ep0_buf[0] = dwc3_configured ? 1u : 0u;
		cache_flush(dwc3_dma->ep0_buf, DWC3_EP0_BUF_BYTES);
		dwc3_ep0_phase = 1;
		dwc3_start_trb(1, (uint64_t)(uintptr_t)dwc3_dma->ep0_buf, len ? 1u : 0u, DWC3_TRB_CTRL_CTL_DATA);
		return;
	}
	dwc3_ep0_stall();
}

static efi_status dwc3_start_ex(duet_usb_desc_set *set)
{
	uint64_t dma_pa = 0xffffffffULL;
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), from;

	if (set == NULL || usb_dwc3_count == 0) {
		return EFI_UNSUPPORTED;
	}
	dwc3_base = usb_dwc3[0];
	if (dwc3_dma == NULL) {
		if (bs_allocate_pages(AllocateMaxAddress, EfiLoaderData, sizeof(*dwc3_dma) / PAGE, &dma_pa) != EFI_SUCCESS) {
			return EFI_OUT_OF_RESOURCES;
		}
		dwc3_dma = (duet_dwc3_dma *)(uintptr_t)dma_pa;
	}
	memset(dwc3_dma, 0, sizeof(*dwc3_dma));
	cache_flush(dwc3_dma, sizeof(*dwc3_dma));

	memcpy(dwc3_dev_desc, set->device_descriptor, 18);
	if (set->descriptors != NULL && set->descriptors[0] != NULL) {
		const uint8_t *cfg = set->descriptors[0];
		dwc3_cfg_len = (uint32_t)cfg[2] | ((uint32_t)cfg[3] << 8);
		if (dwc3_cfg_len > sizeof(dwc3_cfg_desc)) {
			dwc3_cfg_len = sizeof(dwc3_cfg_desc);
		}
		memcpy(dwc3_cfg_desc, cfg, dwc3_cfg_len);
	}
	if (set->device_qualifier != NULL) {
		memcpy(dwc3_qual_desc, set->device_qualifier, 10);
	}
	if (set->bos != NULL) {
		const uint8_t *bos = set->bos;
		dwc3_bos_len = (uint32_t)bos[2] | ((uint32_t)bos[3] << 8);
		if (dwc3_bos_len > sizeof(dwc3_bos_desc)) {
			dwc3_bos_len = sizeof(dwc3_bos_desc);
		}
		memcpy(dwc3_bos_desc, bos, dwc3_bos_len);
	}
	dwc3_str_count = set->string_count;
	if (dwc3_str_count > 8u) {
		dwc3_str_count = 8u;
	}
	for (uint32_t i = 0; i < dwc3_str_count; i++) {
		const uint8_t *sd = set->strings[i];
		uint32_t n = sd[0];
		if (n > sizeof(dwc3_str_desc[i])) {
			n = sizeof(dwc3_str_desc[i]);
		}
		memcpy(dwc3_str_desc[i], sd, n);
	}

	dwc3_evt_pos = 0;
	dwc3_configured = 0;
	dwc3_pending_connect = 0;
	memset(dwc3_ep_busy, 0, sizeof(dwc3_ep_busy));
	memset(dwc3_bulk_buf, 0, sizeof(dwc3_bulk_buf));

	dwc3_wr(DWC3_DCTL, dwc3_rd(DWC3_DCTL) & ~((1u << 31) | (15u << 5)));
	from = READ_SYSREG(CNTVCT_EL0);
	while (!(dwc3_rd(DWC3_DSTS) & (1u << 22)) && READ_SYSREG(CNTVCT_EL0) - from < freq / 10) {
		dwc3_wr(DWC3_GEVNTCOUNT0, dwc3_rd(DWC3_GEVNTCOUNT0) & 0xfffcu);
	}
	dwc3_wr(DWC3_DCTL, (dwc3_rd(DWC3_DCTL) & ~(1u << 31)) | (1u << 30));
	from = READ_SYSREG(CNTVCT_EL0);
	while ((dwc3_rd(DWC3_DCTL) & (1u << 30)) && READ_SYSREG(CNTVCT_EL0) - from < freq / 5) {
	}

	dwc3_wr(DWC3_GCTL, (dwc3_rd(DWC3_GCTL) & ~((3u << 12) | (3u << 4) | (1u << 1))) | (2u << 12));
	dwc3_wr(DWC3_GUSB2PHYCFG0, dwc3_rd(DWC3_GUSB2PHYCFG0) & ~((1u << 6) | (1u << 8)));
	if (dwc3_base == 0x0a600000ULL) {
		dwc3_wr(QSCRATCH_HS_PHY_CTRL, dwc3_rd(QSCRATCH_HS_PHY_CTRL) | (1u << 20) | (1u << 28));
	}

	dma_pa = (uint64_t)(uintptr_t)dwc3_dma->events;
	dwc3_wr(DWC3_GEVNTADRLO0, (uint32_t)dma_pa);
	dwc3_wr(DWC3_GEVNTADRHI0, (uint32_t)(dma_pa >> 32));
	dwc3_wr(DWC3_GEVNTSIZ0, DWC3_EVENT_BUF_BYTES | (1u << 31));
	dwc3_wr(DWC3_GEVNTCOUNT0, dwc3_rd(DWC3_GEVNTCOUNT0) & 0xfffcu);

	dwc3_wr(DWC3_DCFG, dwc3_rd(DWC3_DCFG) & ~((127u << 3) | 7u));
	dwc3_wr(DWC3_DEVTEN, 7u);
	dwc3_wr(DWC3_DALEPENA, 0u);

	dwc3_cmd(0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0, NULL);
	dwc3_ep_cfg(0, 0u, 64u, 0u, 0u, 0u);
	dwc3_ep_cfg(1, 0u, 64u, 0u, 1u, 0u);
	dwc3_cmd(0, DWC3_DEPCMD_DEPXFERCFG, 1u, 0, 0, NULL);
	dwc3_cmd(1, DWC3_DEPCMD_DEPXFERCFG, 1u, 0, 0, NULL);
	dwc3_wr(DWC3_DALEPENA, 3u);
	dwc3_arm_setup();
	dwc3_wr(DWC3_DCTL, dwc3_rd(DWC3_DCTL) | (1u << 31));
	dwc3_ready = 1;
	puts_("dwc3: High-Speed gadget started\n");
	return EFI_SUCCESS;
}

static efi_status EFIAPI dwc3_alloc_buf(uint64_t size, void **buffer)
{
	uint64_t pages = (size + PAGE - 1) / PAGE;
	uint64_t addr = 0xffffffffULL;

	if (buffer == NULL || pages == 0) {
		return EFI_INVALID_PARAMETER;
	}
	if (bs_allocate_pages(AllocateMaxAddress, EfiLoaderData, pages, &addr) != EFI_SUCCESS) {
		return EFI_OUT_OF_RESOURCES;
	}
	memset((void *)(uintptr_t)addr, 0, pages * PAGE);
	*buffer = (void *)(uintptr_t)addr;
	return EFI_SUCCESS;
}

static efi_status EFIAPI dwc3_free_buf(void *buffer)
{
	(void)buffer;
	return EFI_SUCCESS;
}

static efi_status dwc3_send(uint8_t endpoint, uint64_t size, void *buffer)
{
	unsigned ep, idx;
	uint32_t trb_len;

	if (!dwc3_ready || !dwc3_configured || buffer == NULL) {
		return EFI_NOT_READY;
	}
	if (endpoint == 0x01u) {
		ep = 2;
		idx = 0;
		trb_len = (uint32_t)((size + DWC3_BULK_MAXPKT - 1) & ~(DWC3_BULK_MAXPKT - 1));
	} else if (endpoint == 0x81u) {
		ep = 3;
		idx = 1;
		trb_len = (uint32_t)size;
	} else {
		return EFI_INVALID_PARAMETER;
	}
	if (dwc3_ep_busy[ep]) {
		return EFI_DEVICE_ERROR;
	}
	dwc3_bulk_buf[idx] = buffer;
	dwc3_bulk_trb_len[idx] = trb_len;
	cache_flush(buffer, trb_len ? trb_len : 64u);
	if (dwc3_start_trb(ep, (uint64_t)(uintptr_t)buffer, trb_len, DWC3_TRB_CTRL_NORMAL) != 0) {
		dwc3_ep_busy[ep] = 0;
		return EFI_DEVICE_ERROR;
	}
	return EFI_SUCCESS;
}

static efi_status dwc3_stop(void)
{
	if (dwc3_ready) {
		dwc3_wr(DWC3_DCTL, dwc3_rd(DWC3_DCTL) & ~(1u << 31));
		dwc3_ready = 0;
	}
	return EFI_SUCCESS;
}

static efi_status dwc3_abort(uint8_t endpoint)
{
	unsigned ep = (endpoint == 0x01u) ? 2u : (endpoint == 0x81u) ? 3u : 0u;
	if (ep != 0 && dwc3_ep_busy[ep]) {
		dwc3_cmd(ep, DWC3_DEPCMD_DEPENDXFER | (dwc3_ep_rsc[ep] << 16) | DWC3_DEPCMD_CMDIOC, 0, 0, 0, NULL);
		dwc3_ep_busy[ep] = 0;
	}
	return EFI_SUCCESS;
}

static efi_status EFIAPI dwc3_stall(uint8_t endpoint, uint8_t state)
{
	unsigned ep = (endpoint == 0x01u) ? 2u : (endpoint == 0x81u) ? 3u : 0u;
	if (ep != 0) {
		dwc3_cmd(ep, state ? DWC3_DEPCMD_DEPSETSTALL : DWC3_DEPCMD_DEPCLEARSTALL, 0, 0, 0, NULL);
	}
	return EFI_SUCCESS;
}

static efi_status EFIAPI dwc3_handle_event(uint32_t *event, uint64_t *size, duet_usb_event_data *data)
{
	uint32_t count, ev;

	if (event == NULL || data == NULL) {
		return EFI_INVALID_PARAMETER;
	}
	*event = DWC3_EVT_NONE;
	if (size != NULL) {
		*size = 0;
	}
	if (!dwc3_ready) {
		return EFI_SUCCESS;
	}
	count = dwc3_rd(DWC3_GEVNTCOUNT0) & 0xfffcu;
	if (count == 0) {
		return EFI_SUCCESS;
	}
	cache_flush(&dwc3_dma->events[dwc3_evt_pos], 64);
	ev = dwc3_dma->events[dwc3_evt_pos];
	dwc3_evt_pos = (dwc3_evt_pos + 1u) % (DWC3_EVENT_BUF_BYTES / 4u);
	dwc3_wr(DWC3_GEVNTCOUNT0, 4u);

	if (ev & 1u) {
		uint32_t dev_ev = (ev >> 8) & 0xfu;
		if (dev_ev == 1u) { /* USBRST */
			dwc3_wr(DWC3_DCFG, dwc3_rd(DWC3_DCFG) & ~(0x7fu << 3));
			dwc3_wr(DWC3_DALEPENA, 3u);
			dwc3_configured = 0;
			dwc3_ep_busy[2] = 0;
			dwc3_ep_busy[3] = 0;
			*event = DWC3_EVT_STATE;
			data->device_state = DWC3_STATE_DISCONNECTED;
			return EFI_SUCCESS;
		}
		if (dev_ev == 2u) { /* CONNECTDONE */
			dwc3_ep_cfg(0, 0u, 64u, 0u, 0u, 2u);
			dwc3_ep_cfg(1, 0u, 64u, 0u, 1u, 2u);
			dwc3_arm_setup();
		} else if (dev_ev == 0u) { /* DISCONN */
			dwc3_configured = 0;
			*event = DWC3_EVT_STATE;
			data->device_state = DWC3_STATE_DISCONNECTED;
			return EFI_SUCCESS;
		}
		return EFI_SUCCESS;
	}

	{
		unsigned physep = (ev >> 1) & 0x1fu;
		unsigned evtype = (ev >> 6) & 0xfu;

		if (evtype == 1u) { /* XferComplete */
			if (physep == 0u || physep == 1u) {
				dwc3_ep_busy[physep] = 0;
				if (dwc3_ep0_phase == 0) {
					dwc3_handle_setup();
				} else if (dwc3_ep0_phase == 1) {
					dwc3_ep0_phase = 2;
					dwc3_start_trb(dwc3_ep0_dir_in ? 0u : 1u, 0, 0, DWC3_TRB_CTRL_CTL_STS3);
				} else {
					int notify = dwc3_pending_connect;
					dwc3_pending_connect = 0;
					dwc3_arm_setup();
					if (notify) {
						*event = DWC3_EVT_STATE;
						data->device_state = DWC3_STATE_CONNECTED;
						return EFI_SUCCESS;
					}
				}
				return EFI_SUCCESS;
			}
			if (physep == 2u || physep == 3u) {
				unsigned idx = physep - 2u;
				uint32_t rem, done;

				dwc3_ep_busy[physep] = 0;
				cache_flush(&dwc3_dma->trb[physep], sizeof(duet_dwc3_trb));
				rem = dwc3_dma->trb[physep].size & 0x00ffffffu;
				done = dwc3_bulk_trb_len[idx] > rem ? dwc3_bulk_trb_len[idx] - rem : 0u;
				if (physep == 2u && dwc3_bulk_buf[idx] != NULL) {
					cache_flush(dwc3_bulk_buf[idx], dwc3_bulk_trb_len[idx] ? dwc3_bulk_trb_len[idx] : 64u);
				}
				*event = DWC3_EVT_XFER;
				data->transfer.status = DWC3_XFER_OK;
				data->transfer.endpoint_index = (physep == 2u) ? 0x01u : 0x81u;
				data->transfer.bytes_completed = done;
				data->transfer.data_buffer = dwc3_bulk_buf[idx];
				if (size != NULL) {
					*size = done;
				}
				return EFI_SUCCESS;
			}
		}
	}
	return EFI_SUCCESS;
}

static duet_usb_device_protocol dwc3_usb_proto = {
	.revision = 0x00010001ULL,
	.start = NULL,
	.send = dwc3_send,
	.handle_event = dwc3_handle_event,
	.allocate_transfer_buffer = dwc3_alloc_buf,
	.free_transfer_buffer = dwc3_free_buf,
	.stop = dwc3_stop,
	.abort_xfer = dwc3_abort,
	.set_endpoint_stall_state = dwc3_stall,
	.start_ex = dwc3_start_ex,
};
