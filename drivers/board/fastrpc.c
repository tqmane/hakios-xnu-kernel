/*
 * FastRPC with the audio DSP's sensors domain: what Android's sscrpcd ("sscrpcd sensorspd") does, so that the sensor
 * hub (board/ssc.c) has its registry and finds its sensors.
 * Boot-arg sensors=1 (with adsp=1): the domain served, and with it the hub's registry and its chips' configuration.
 *
 * The hub runs in a protection domain of its own on the audio DSP ("sensorspd", static: the DSP starts it). What it
 * knows of the phone's sensors -- which chip on which bus, its axes, its calibration -- it reads at start from files
 * of Android's: its registry (/mnt/vendor/persist/sensors/registry/registry/), the chips' configuration (/vendor/etc/
 * sensors/config/*.json, sns_reg_config) and the board's (/sys/devices/soc0/). It reads them through the application
 * processor: the DSP calls back into us over FastRPC, and we answer as a file system. Without that the hub is up
 * (QMI service 400, its resampler) and has no sensor at all -- which is how it was found.
 *
 * FastRPC (Linux: drivers/misc/fastrpc.c; the user side as the open hexagonrpcd has it) on the GLINK channel
 * "fastrpcglink-apps-dsp", which the DSP opens: a call is a 40-byte message {process, thread, context, handle,
 * scalars, the address and size of its arguments}; the context's low bits say the domain (2: sensors); the answer is
 * 16 bytes {context, value}. The arguments lie in memory of ours that the DSP reads and writes through the SMMU
 * (stream 0x1803: dt qcom,msm_fastrpc_compute_cb10 iommus, Linux's compute-cb@3), at an address whose bits 32 up are
 * that stream's low bits: a table of each argument's place and length, then the arguments, 128-aligned.
 *
 * What we say, in order (hexagonrpcd's rpcd.c and listener.c):
 *   handle 1, method 0 (attach): to the sensors domain, with our process number
 *   handle 0 (remotectl), method 0: open "adsp_default_listener" -> a handle; method 0 of it: register
 *   handle 3 (adsp_listener), method 3: init2; then method 4, next2, again and again: it returns the DSP's next call
 *   into us (its handle, scalars and input buffers) and takes the answer to the one before
 * and the DSP's calls into us are to three interfaces of ours, by the handle remotectl gave it for their names:
 *   0 remotectl (open, close), 1 apps_std (fopen_with_env, fread, fseek, fclose, fflush, opendir, readdir,
 *   closedir, stat: files read only), 2 apps_mem (request_map64: memory of ours given to the DSP).
 * The files are in the system image under /fw/sensors/ at Android's paths (firmware/redwood/fw/sensors: taken from
 * the phone, never published), listed in /fw/sensors/manifest.
 *
 * One thread does all of it; one call is outstanding at a time.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stddef.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/board/audio.h>
#include <sys/board/motion.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include "board.h"

extern kern_return_t thread_terminate(thread_t thread);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern lck_mtx_t hakios_smmu_lock;
extern void loader_log_putc(char c);

static LCK_GRP_DECLARE(frpc_lock_group, "hakios-fastrpc");
static LCK_MTX_DECLARE(tell_lock, &frpc_lock_group);

static int tell(const char *format, ...) __printflike(1, 2);

static int
tell(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	lck_mtx_lock(&tell_lock);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	printf("%s", line);
	lck_mtx_unlock(&tell_lock);
	return length;
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- the DSP's view of our memory: stream 0x1803 of the SMMU (board/sound.c's way, for another stream) ---- */

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};
static struct block apps_smmu = { "apps smmu", 0x15000000, 0x2000, 0 };
static struct block apps_smmu_second = { "apps smmu", 0, 0x1000, 0 };
static struct block apps_smmu_context = { "apps smmu, the sensors' context", 0, 0x1000, 0 };

static bool
need(struct block *b)
{
	if (b->base == 0 && b->phys != 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	return b->base != 0;
}

/* Dedicated exact 32-bit MMIO accessors for APPS SMMU (Gunyah EL2 hypervisor trap). */
static uint32_t __attribute__((noinline))
get(struct block *b, uint32_t offset)
{
	uint32_t val;

	if (!need(b)) {
		return 0;
	}
	__asm__ volatile ("ldr %w0, [%1]" : "=r" (val) : "r" (b->base + offset) : "memory");
	return val;
}

static void __attribute__((noinline))
put(struct block *b, uint32_t offset, uint32_t value)
{
	if (!need(b)) {
		return;
	}
	__asm__ volatile ("str %w0, [%1]\n\tdsb sy" : : "r" (value), "r" (b->base + offset) : "memory");
}

#define SMMU_SCR0               0x000
#define SMMU_IDR0               0x020
#define SMMU_IDR1               0x024
#define SMMU_SGFSR              0x048
#define SMMU_SMR(n)             (0x800 + 4 * (n))
#define SMMU_S2CR(n)            (0xc00 + 4 * (n))
#define SMMU_CBAR(n)            (4 * (n))
#define SMMU_CBAR_STAGE_1       (1u << 16 | 3u << 8 | 0xfu << 12)
#define SMMU_CBA2R(n)           (0x800 + 4 * (n))
#define SMMU_CBA2R_64_BIT       1
#define SMMU_CB_SCTLR           0x00
#define SMMU_CB_TCR2            0x10
#define SMMU_CB_TTBR0           0x20
#define SMMU_CB_TTBR1           0x28
#define SMMU_CB_TCR             0x30
#define SMMU_CB_MAIR0           0x38
#define SMMU_CB_MAIR1           0x3c
#define SMMU_CB_FSR             0x58
#define SMMU_CB_FAR             0x60
#define SMMU_CB_FSYNR0          0x68
#define SMMU_CB_TLBIASID        0x610
#define SMMU_CB_TLBSYNC         0x7f0
#define SMMU_CB_TLBSTATUS       0x7f4
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define SMMU_TCR_39_BITS        (25u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23)
#define SMMU_TCR2               (1u | 1u << 4 | 7u << 15)
#define SMMU_MAIR0              0xf404ff44
#define SMMU_FSR_ALL            0xc00001fe
#define PTE                     (3ull | 1ull << 6 | 2ull << 8 | 1ull << 10 | 1ull << 11)       /* as board/sound.c's */

#define FRPC_STREAM             0x1803
#define FRPC_STREAM_BITS        (3ull << 32)    /* the stream's low bits (0x1803 & 0xf), where the DSP takes them from */
#define FRPC_ADDRESSES          0x40000000ull   /* where our memory is in the stream's space */
#define POOL_PAGES              1024            /* 4 MB: the calls' arguments, and what the DSP asks for */
#define CALL_BYTES              (512 * 1024)    /* the first of it: one call's arguments at a time */

static struct {
	bool (*open)(void);
	int (*send)(const void *message, uint32_t length);
} frpc_transport = {
	.open = hakios_adsp_fastrpc_open,
	.send = hakios_adsp_fastrpc_send,
};
static uint32_t frpc_stream = FRPC_STREAM;
static uint64_t frpc_stream_bits = FRPC_STREAM_BITS;
static uint64_t frpc_addresses = FRPC_ADDRESSES;

static struct {
	bool found, on;
	uint32_t page, pages, match, context, old_smr, old_s2cr, old_sctlr;
	vm_offset_t tables;             /* the root, one of the second level, POOL_PAGES / 512 of the third */
} space;
static vm_offset_t pool;                /* POOL_PAGES of ours */
static uint32_t pool_used = CALL_BYTES; /* what apps_mem has given the DSP, behind the calls' part */

static bool
space_find(void)
{
	bool used[256] = { false };
	uint32_t scr0 = get(&apps_smmu, SMMU_SCR0), idr0 = get(&apps_smmu, SMMU_IDR0), idr1 = get(&apps_smmu, SMMU_IDR1);
	uint32_t matches = idr0 & 0xff, contexts = idr1 & 0xff;

	if (scr0 & 1u << 3) {
		tell("fastrpc: this SMMU numbers its streams with 16 bits, which nothing here is written for\n");
		return false;
	}
	space.page = idr1 >> 31 ? 0x10000 : 0x1000;
	space.pages = 2u << (idr1 >> 28 & 7);
	if (2 * space.pages * space.page != 0x100000) {
		tell("fastrpc: the SMMU's layout is not a megabyte: its contexts are not looked for\n");
		return false;
	}
	space.match = ~0u;
	for (uint32_t n = 0; n < matches && SMMU_SMR(n) < 0xc00; n++) {
		uint32_t smr = get(&apps_smmu, SMMU_SMR(n)), s2cr = get(&apps_smmu, SMMU_S2CR(n));
		uint32_t stream = smr & 0x7fff, mask = smr >> 16 & 0x7fff;

		if (smr >> 31) {
			used[s2cr & 0xff] = true;
			if (((stream ^ frpc_stream) & ~mask) == 0) {
				tell("fastrpc: match register %u covers stream %#x already (stream %#x mask %#x, s2cr %#x): it is "
				    "somebody's, and is left alone\n", n, frpc_stream, stream, mask, s2cr);
				return false;
			}
		} else if (space.match == ~0u) {
			space.match = n;
			space.old_smr = smr;
			space.old_s2cr = s2cr;
		}
	}
	for (space.context = 0; space.context < contexts && used[space.context]; space.context++) {
	}
	if (space.match == ~0u || space.context >= contexts) {
		tell("fastrpc: the SMMU has no match register or no context left\n");
		return false;
	}
	apps_smmu_second.phys = apps_smmu.phys + space.page;
	apps_smmu_context.phys = apps_smmu.phys + (space.pages + space.context) * space.page;
	space.old_sctlr = get(&apps_smmu_context, SMMU_CB_SCTLR);
	if (space.old_sctlr & 1) {
		tell("fastrpc: context %u is switched on although no stream goes through it: left alone\n", space.context);
		return false;
	}
	space.found = true;
	return true;
}

static bool
space_on(void)
{
	uint64_t *root, *second, table_root;
	uint32_t thirds = POOL_PAGES / 512, smr = SMMU_SMR(space.match), s2cr = SMMU_S2CR(space.match);

	if (kmem_alloc(kernel_map, &space.tables, (2 + thirds) * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
	    KERN_SUCCESS) {
		space.tables = 0;
		return false;
	}
	root = (uint64_t *)space.tables;
	second = (uint64_t *)(space.tables + 4096);
	root[frpc_addresses >> 30 & 0x1ff] = kvtophys((vm_offset_t)second) | 3;
	for (uint32_t t = 0; t < thirds; t++) {
		uint64_t *third = (uint64_t *)(space.tables + (2 + t) * 4096);

		second[((frpc_addresses >> 21) & 0x1ff) + t] = kvtophys((vm_offset_t)third) | 3;
		for (unsigned page = 0; page < 512; page++) {
			third[page] = kvtophys(pool + 4096 * (512 * t + page)) | PTE;
		}
	}
	for (vm_offset_t line = space.tables; line < space.tables + (2 + thirds) * 4096; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy");
	table_root = kvtophys(space.tables) | (uint64_t)space.context << 48;
	put(&apps_smmu_context, SMMU_CB_SCTLR, 0);
	put(&apps_smmu_second, SMMU_CBA2R(space.context), SMMU_CBA2R_64_BIT);
	put(&apps_smmu_second, SMMU_CBAR(space.context), SMMU_CBAR_STAGE_1);
	put(&apps_smmu_context, SMMU_CB_TCR2, SMMU_TCR2);
	put(&apps_smmu_context, SMMU_CB_TCR, SMMU_TCR_39_BITS);
	put(&apps_smmu_context, SMMU_CB_TTBR0, (uint32_t)table_root);
	put(&apps_smmu_context, SMMU_CB_TTBR0 + 4, (uint32_t)(table_root >> 32));
	put(&apps_smmu_context, SMMU_CB_TTBR1, 0);
	put(&apps_smmu_context, SMMU_CB_TTBR1 + 4, 0);
	put(&apps_smmu_context, SMMU_CB_MAIR0, SMMU_MAIR0);
	put(&apps_smmu_context, SMMU_CB_MAIR1, 0);
	put(&apps_smmu_context, SMMU_CB_FSR, SMMU_FSR_ALL);
	put(&apps_smmu_context, SMMU_CB_TLBIASID, space.context);
	put(&apps_smmu_context, SMMU_CB_TLBSYNC, 1);
	for (unsigned ms = 0; get(&apps_smmu_context, SMMU_CB_TLBSTATUS) & 1; ms++) {
		if (ms == 100) {
			tell("fastrpc: the SMMU does not finish forgetting old translations\n");
			return false;
		}
		sleep_ms(1);
	}
	put(&apps_smmu_context, SMMU_CB_SCTLR, SMMU_SCTLR_ON);
	space.on = true;
	put(&apps_smmu, s2cr, space.context);
	put(&apps_smmu, smr, 1u << 31 | frpc_stream);
	if (get(&apps_smmu, smr) != (1u << 31 | frpc_stream) || (get(&apps_smmu, s2cr) & 0x300ff) != space.context ||
	    !(get(&apps_smmu_context, SMMU_CB_SCTLR) & 1)) {
		tell("fastrpc: THE SMMU DID NOT TAKE WHAT WAS WRITTEN: stream %#x is not going through context %u\n", frpc_stream,
		    space.context);
		return false;
	}
	tell("fastrpc: stream %#x goes through context %u of the SMMU (match register %u): %u KB of ours at %#llx for the DSP\n",
	    frpc_stream, space.context, space.match, POOL_PAGES * 4, frpc_addresses);
	return true;
}

static void
space_faults(const char *when)
{
	uint32_t status, global;

	if (!space.on) {
		return;
	}
	status = get(&apps_smmu_context, SMMU_CB_FSR);
	global = get(&apps_smmu, SMMU_SGFSR);
	if ((status & SMMU_FSR_ALL) != 0 || global != 0) {
		tell("fastrpc: %s: THE SMMU REFUSED THE DSP: context %u fsr %#x, far %#x%08x, fsynr0 %#x; sgfsr %#x\n", when, space.context,
		    status, get(&apps_smmu_context, SMMU_CB_FAR + 4), get(&apps_smmu_context, SMMU_CB_FAR),
		    get(&apps_smmu_context, SMMU_CB_FSYNR0), global);
		put(&apps_smmu_context, SMMU_CB_FSR, status);
	}
}

static void
space_off(void)
{
	if (!space.on) {
		return;
	}
	space_faults("at the end");
	put(&apps_smmu, SMMU_SMR(space.match), space.old_smr);
	put(&apps_smmu, SMMU_S2CR(space.match), space.old_s2cr);
	put(&apps_smmu_context, SMMU_CB_SCTLR, space.old_sctlr);
	space.on = false;
}

/* Where an address of the pool is for the DSP. */
static uint64_t
dsp_address(vm_offset_t at)
{
	return frpc_stream_bits | (frpc_addresses + (at - pool));
}

static void
flush(vm_offset_t from, size_t length)
{
	for (vm_offset_t line = from & ~(vm_offset_t)63; line < from + length; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy");
}

/* ---- calls into the DSP --------------------------------------------------------------------------------- */

#define SCALARS(method, in, out)        ((uint32_t)(method) << 24 | (uint32_t)(in) << 16 | (uint32_t)(out) << 8)
#define SCALARS_METHOD(sc)              ((sc) >> 24 & 0x1f)
#define SCALARS_IN(sc)                  ((sc) >> 16 & 0xff)
#define SCALARS_OUT(sc)                 ((sc) >> 8 & 0xff)
#define SCALARS_HANDLES(sc)             ((sc) & 0xff)

#define HANDLE_REMOTECTL        0
#define HANDLE_PROCESS          1
#define HANDLE_LISTENER         3
#define SENSORS_PD              2
#define OUR_PROCESS             0x5a5a          /* the process number the DSP knows our calls by */
#define MAX_ARGS                8

#define AEE_EFAILED             1
#define AEE_ENOMEMORY           2
#define AEE_EBADPARM            14
#define AEE_EUNSUPPORTED        20

struct frpc_message {
	int32_t process, thread;
	uint64_t context;
	uint32_t handle, scalars;
	uint64_t address, size;
};

struct frpc_arg {
	void *data;
	uint32_t length;
};

static struct {
	volatile bool wanted, runs;
	volatile bool answered;
	volatile uint64_t answer_context;
	volatile int32_t answer;
	uint64_t context;               /* the call outstanding */
	uint32_t sequence;
	uint32_t calls, answers, strays;
} frpc;

/* An answer from the DSP {context, value}. From the DSP link's thread. */
void
hakios_fastrpc_input(const uint8_t *data, uint32_t length)
{
	uint64_t context;
	int32_t value;

	if (length < 12) {
		return;
	}
	memcpy(&context, data, 8);
	memcpy(&value, data + 8, 4);
	if (context == frpc.context && !frpc.answered) {
		frpc.answer = value;
		frpc.answer_context = context;
		frpc.answers++;
		__asm__ volatile ("dmb ish");
		frpc.answered = true;
	} else if (frpc.strays++ < 8) {
		tell("fastrpc: an answer for context %#llx (value %d) while %#llx is outstanding\n", context, value, frpc.context);
	}
}

/*
 * One call: HANDLE's method by SCALARS, with its input buffers then its output buffers in ARGS (counts from SCALARS);
 * KERNEL: a call of the process itself (attach, memory), which the DSP takes as from process 0. The value the DSP
 * answered in *VALUE. 0, or an errno for a call that was not made or not answered.
 */
static int
frpc_call(uint32_t handle, uint32_t scalars, struct frpc_arg *args, bool kernel, int32_t *value)
{
	uint32_t n = SCALARS_IN(scalars) + SCALARS_OUT(scalars);
	size_t meta = (16 + 8 + 16) * (size_t)n + 8 * 16 + 4 * 64 + 4;
	size_t at = (meta + 127) & ~(size_t)127;
	uint8_t *base = (uint8_t *)pool;
	struct frpc_message message;
	int error;

	if (n > MAX_ARGS) {
		return EINVAL;
	}
	bzero(base, at);
	for (uint32_t i = 0; i < n; i++) {
		uint64_t *remote = (uint64_t *)(base + 16 * i);
		uint32_t *list = (uint32_t *)(base + 16 * n + 8 * i);
		uint64_t *page = (uint64_t *)(base + 24 * n + 16 * i);
		uint64_t address;

		list[1] = i;
		if (args[i].length == 0) {
			continue;
		}
		at = (at + 127) & ~(size_t)127;
		if (at + args[i].length > CALL_BYTES) {
			return EMSGSIZE;
		}
		address = dsp_address((vm_offset_t)(base + at));
		remote[0] = address;
		remote[1] = args[i].length;
		list[0] = 1;
		page[0] = address & ~0xfffull;
		page[1] = (((address + args[i].length - 1) & ~0xfffull) - page[0]) + 4096;
		if (i < SCALARS_IN(scalars)) {
			memcpy(base + at, args[i].data, args[i].length);
		} else {
			bzero(base + at, args[i].length);
		}
		at += args[i].length;
	}
	flush(pool, at);
	frpc.sequence = frpc.sequence >= 255 ? 1 : frpc.sequence + 1;
	frpc.context = (uint64_t)frpc.sequence << 4 | SENSORS_PD;
	frpc.answered = false;
	message = (struct frpc_message){
		.process = kernel ? 0 : OUR_PROCESS, .thread = OUR_PROCESS + 1, .context = frpc.context, .handle = handle,
		.scalars = scalars, .address = dsp_address(pool), .size = (at + 4095) & ~(size_t)4095,
	};
	frpc.calls++;
	error = frpc_transport.send(&message, sizeof(message));
	if (error != 0) {
		return error;
	}
	while (!frpc.answered) {
		if (!frpc.wanted || !frpc_transport.open()) {
			return ECANCELED;
		}
		sleep_ms(1);
	}
	flush(pool, at);
	for (uint32_t i = SCALARS_IN(scalars); i < n; i++) {
		uint64_t *remote = (uint64_t *)(base + 16 * i);

		if (args[i].length != 0 && remote[0] != 0) {
			memcpy(args[i].data, base + (remote[0] - dsp_address(pool)), args[i].length);
		}
	}
	*value = frpc.answer;
	return 0;
}

/* ---- the files: /fw/sensors/ at Android's paths ----------------------------------------------------------- */

#define FILES                   16
static char *manifest;                  /* /fw/sensors/manifest: a path a line, relative to /fw/sensors/ */
static uint64_t manifest_size;
static char *reg_config;                /* persisted registry/registry/sns_reg_config (mtime lookup) */
static uint64_t reg_config_size;
static uint32_t stat_mtime_hits;

static struct {
	bool used, dir, is_scratch;
	int scratch_idx, scratch_pos;
	const uint8_t *data;            /* a file's bytes, whole */
	uint64_t size, at;              /* its size and our place in it; a directory's: the place in the manifest */
	char path[160];                 /* a directory's, with its slash */
} files[FILES];

/* The DSP's path as ours: relative to /fw/sensors/, normalized (handling '.' and '..'), rejecting escapes above root. */
static bool
our_path(const char *theirs, char *ours, size_t room)
{
	const char *p = theirs;
	char temp[200];
	const char *segs[24];
	size_t lens[24];
	int depth = 0;

	while (*p == '/') {
		p++;
	}
	if (strncmp(p, "persist/", 8) == 0) {
		snprintf(temp, sizeof(temp), "mnt/vendor/%s", p);
	} else if (strncmp(p, "system/vendor/", 14) == 0) {
		snprintf(temp, sizeof(temp), "%s", p + 7);
	} else {
		snprintf(temp, sizeof(temp), "%s", p);
	}
	for (const char *s = temp; *s != 0;) {
		const char *slash = strchr(s, '/');
		size_t n = slash != NULL ? (size_t)(slash - s) : strlen(s);

		if (n == 0 || (n == 1 && s[0] == '.')) {
			/* skip empty or "." */
		} else if (n == 2 && s[0] == '.' && s[1] == '.') {
			if (depth == 0) {
				return false;
			}
			depth--;
		} else {
			if (depth >= 24) {
				return false;
			}
			segs[depth] = s;
			lens[depth] = n;
			depth++;
		}
		if (slash == NULL) {
			break;
		}
		s = slash + 1;
	}
	size_t pos = 0;

	for (int i = 0; i < depth; i++) {
		if (pos + (pos ? 1u : 0u) + lens[i] + 1 > room) {
			return false;
		}
		if (pos != 0) {
			ours[pos++] = '/';
		}
		memcpy(ours + pos, segs[i], lens[i]);
		pos += lens[i];
	}
	ours[pos] = 0;
	return true;
}

/* Volatile in-memory scratch files for DSP writes (never touches storage). */
#define SCRATCH_FILES           1024
#define SCRATCH_INIT_CAP        512
#define SCRATCH_MAX_SIZE        (64 * 1024)
#define SCRATCH_TOTAL_MAX       (8 * 1024 * 1024)
static uint32_t scratch_total_bytes;
static struct {
	bool used, deleted;
	char path[160];
	uint8_t *data;
	uint32_t size, cap;
} scratch[SCRATCH_FILES];

static void
scratch_free_buf(int i)
{
	if (scratch[i].data != NULL && scratch[i].cap != 0) {
		uint8_t *old = scratch[i].data;
		uint32_t old_cap = scratch[i].cap;

		scratch[i].data = NULL;
		scratch[i].cap = 0;
		if (scratch_total_bytes >= old_cap) {
			scratch_total_bytes -= old_cap;
		} else {
			scratch_total_bytes = 0;
		}
		kfree_data(old, old_cap);
	}
}

static bool
scratch_ensure(int i, uint32_t need_bytes)
{
	uint32_t ncap, delta;
	uint8_t *nbuf;

	if (need_bytes > SCRATCH_MAX_SIZE) {
		return false;
	}
	if (scratch[i].cap >= need_bytes) {
		return true;
	}
	ncap = scratch[i].cap != 0 ? scratch[i].cap : SCRATCH_INIT_CAP;
	while (ncap < need_bytes && ncap < SCRATCH_MAX_SIZE) {
		ncap = (ncap <= SCRATCH_MAX_SIZE / 2) ? ncap * 2 : SCRATCH_MAX_SIZE;
	}
	delta = ncap - scratch[i].cap;
	if (scratch_total_bytes > SCRATCH_TOTAL_MAX || delta > SCRATCH_TOTAL_MAX - scratch_total_bytes) {
		return false;
	}
	nbuf = kalloc_data(ncap, Z_WAITOK | Z_ZERO);
	if (nbuf == NULL) {
		return false;
	}
	if (scratch[i].data != NULL && scratch[i].size != 0) {
		memcpy(nbuf, scratch[i].data, scratch[i].size);
	}
	scratch_free_buf(i);
	scratch[i].data = nbuf;
	scratch[i].cap = ncap;
	scratch_total_bytes += ncap;
	return true;
}

static int
scratch_find(const char *ours)
{
	for (int i = 0; i < SCRATCH_FILES; i++) {
		if (scratch[i].used && !scratch[i].deleted && strcmp(scratch[i].path, ours) == 0) {
			return i;
		}
	}
	return -1;
}

static bool
scratch_is_deleted(const char *ours)
{
	for (int i = 0; i < SCRATCH_FILES; i++) {
		if (scratch[i].used && scratch[i].deleted && strcmp(scratch[i].path, ours) == 0) {
			return true;
		}
	}
	return false;
}

static int
scratch_alloc(const char *ours, bool truncate)
{
	int idx = scratch_find(ours);

	if (idx >= 0) {
		if (truncate) {
			scratch[idx].size = 0;
		}
		return idx;
	}
	for (int i = 0; i < SCRATCH_FILES; i++) {
		if (scratch[i].used && scratch[i].deleted && strcmp(scratch[i].path, ours) == 0) {
			scratch[i].deleted = false;
			scratch[i].size = 0;
			return i;
		}
	}
	for (int i = 0; i < SCRATCH_FILES; i++) {
		if (!scratch[i].used) {
			scratch[i].used = true;
			scratch[i].deleted = false;
			scratch[i].data = NULL;
			scratch[i].size = 0;
			scratch[i].cap = 0;
			strlcpy(scratch[i].path, ours, sizeof(scratch[i].path));
			return i;
		}
	}
	return -1;
}

static bool
in_manifest(const char *ours)
{
	size_t n = strlen(ours);

	if (n == 0 || manifest == NULL) {
		return false;
	}
	for (const char *line = manifest; line < manifest + manifest_size;) {
		const char *end = memchr(line, '\n', (size_t)(manifest + manifest_size - line));
		size_t len = (size_t)((end != NULL ? end : manifest + manifest_size) - line);

		if (len == n && memcmp(line, ours, n) == 0) {
			return true;
		}
		line = end != NULL ? end + 1 : manifest + manifest_size;
	}
	return false;
}

static int
file_slot(void)
{
	for (int i = 0; i < FILES; i++) {
		if (!files[i].used) {
			return i;
		}
	}
	return -1;
}

static const uint8_t *
file_bytes(const char *path, uint64_t *size)
{
	char name[200];

	snprintf(name, sizeof(name), "sensors/%s", path);
	return hakios_adsp_fw_file(name, size);
}

/* Whether a directory of that name (with its slash) has anything in the manifest or active scratch. */
static bool
is_dir(const char *dir)
{
	size_t n = strlen(dir);

	for (const char *line = manifest; line != NULL && line < manifest + manifest_size;) {
		if (strncmp(line, dir, n) == 0) {
			return true;
		}
		line = memchr(line, '\n', (size_t)(manifest + manifest_size - line));
		line = line != NULL ? line + 1 : NULL;
	}
	for (int i = 0; i < SCRATCH_FILES; i++) {
		if (scratch[i].used && !scratch[i].deleted && strncmp(scratch[i].path, dir, n) == 0) {
			return true;
		}
	}
	return false;
}

static void
file_close(uint32_t fd)
{
	if (fd >= FILES || !files[fd].used) {
		return;
	}
	if (!files[fd].is_scratch && files[fd].data != NULL) {
		hakios_adsp_fw_free(files[fd].data, files[fd].size);
	}
	bzero(&files[fd], sizeof(files[fd]));
}

/* ---- the DSP's calls into us -------------------------------------------------------------------------------- */

struct buffers {
	uint32_t n;
	struct {
		const uint8_t *data;
		uint32_t length;
	} b[MAX_ARGS];
};

static uint32_t opens, reads, writes, renames, refusals, missing;

/* Look up a JSON config file's persisted mtime from sns_reg_config without assuming NUL termination. */
static uint64_t
reg_config_mtime(const char *theirs)
{
	char needle[204];
	int nlen;
	size_t n;

	if (reg_config == NULL || reg_config_size == 0 || theirs == NULL || theirs[0] == 0) {
		return 0;
	}
	nlen = snprintf(needle, sizeof(needle), "\"%s\"", theirs);
	if (nlen <= 2 || (size_t)nlen >= sizeof(needle)) {
		return 0;
	}
	n = (size_t)nlen;
	if (reg_config_size < n) {
		return 0;
	}
	for (uint64_t i = 0; i <= reg_config_size - n; i++) {
		if (reg_config[i] != '"' || memcmp(reg_config + i, needle, n) != 0) {
			continue;
		}
		const char *p = reg_config + i + n;
		const char *end = reg_config + reg_config_size;
		const char *close = memchr(p, '}', (size_t)(end - p));
		static const char tag[] = "\"data\":\"";
		const size_t tlen = sizeof(tag) - 1;

		if (close != NULL) {
			end = close;
		}
		while ((size_t)(end - p) >= tlen) {
			if (p[0] == '"' && memcmp(p, tag, tlen) == 0) {
				const char *q = p + tlen;
				uint64_t val = 0;
				unsigned digits = 0;

				while (q < end && *q >= '0' && *q <= '9' && digits < 19) {
					val = val * 10 + (uint64_t)(*q - '0');
					q++;
					digits++;
				}
				if (digits != 0 && q < end && *q == '"') {
					return val;
				}
				break;
			}
			p++;
		}
		return 0;
	}
	return 0;
}

static uint32_t
apps_open_path(const char *theirs, const char *mode, uint8_t **out)
{
	char ours[200];
	bool want_write = (mode[0] == 'w' || mode[0] == 'a' || strchr(mode, '+') != NULL);
	int slot, si;

	if (!our_path(theirs, ours, sizeof(ours)) || (slot = file_slot()) < 0) {
		return AEE_EFAILED;
	}
	if (want_write) {
		bool truncate = (mode[0] == 'w');
		bool existed = !truncate && (scratch_find(ours) >= 0);

		si = scratch_alloc(ours, truncate);
		if (si < 0) {
			refusals++;
			tell("fastrpc: no RAM scratch slot for \"%s\" (\"%s\")\n", theirs, mode);
			return AEE_ENOMEMORY;
		}
		if (!truncate && !existed) {
			uint64_t fsz = 0;
			const uint8_t *fd_bytes = file_bytes(ours, &fsz);

			if (fd_bytes != NULL) {
				uint32_t cp = (uint32_t)MIN(fsz, (uint64_t)SCRATCH_MAX_SIZE);

				if (cp != 0 && !scratch_ensure(si, cp)) {
					hakios_adsp_fw_free(fd_bytes, fsz);
					scratch[si].used = false;
					scratch[si].deleted = false;
					scratch[si].path[0] = 0;
					refusals++;
					tell("fastrpc: no RAM scratch memory for \"%s\" (%u B)\n", theirs, cp);
					return AEE_ENOMEMORY;
				}
				if (cp != 0) {
					memcpy(scratch[si].data, fd_bytes, cp);
				}
				scratch[si].size = cp;
				hakios_adsp_fw_free(fd_bytes, fsz);
			}
		}
		files[slot].used = true;
		files[slot].is_scratch = true;
		files[slot].scratch_idx = si;
		files[slot].scratch_pos = 0;
		files[slot].data = NULL;
		files[slot].size = scratch[si].size;
		files[slot].at = (mode[0] == 'a') ? scratch[si].size : 0;
		{
			uint32_t fd = (uint32_t)slot;
			memcpy(out[0], &fd, 4);
		}
		if (writes < 16) {
			tell("fastrpc: opened \"%s\" (\"%s\") in volatile RAM scratch %d\n", theirs, mode, si);
		}
		return 0;
	}
	if ((si = scratch_find(ours)) >= 0) {
		files[slot].used = true;
		files[slot].is_scratch = true;
		files[slot].scratch_idx = si;
		files[slot].scratch_pos = 0;
		files[slot].data = NULL;
		files[slot].size = scratch[si].size;
		files[slot].at = 0;
		{
			uint32_t fd = (uint32_t)slot;
			memcpy(out[0], &fd, 4);
		}
		return 0;
	}
	if (scratch_is_deleted(ours)) {
		return AEE_EFAILED;
	}
	files[slot].data = file_bytes(ours, &files[slot].size);
	if (files[slot].data == NULL) {
		if (in_manifest(ours)) {
			files[slot].used = true;
			files[slot].data = NULL;
			files[slot].size = 0;
			files[slot].at = 0;
			{
				uint32_t fd = (uint32_t)slot;
				memcpy(out[0], &fd, 4);
			}
			return 0;
		}
		if (missing++ < 24) {
			tell("fastrpc: the DSP opens \"%s\": not here\n", theirs);
		}
		return AEE_EFAILED;
	}
	files[slot].used = true;
	files[slot].at = 0;
	{
		uint32_t fd = (uint32_t)slot;
		memcpy(out[0], &fd, 4);
	}
	return 0;
}

static uint32_t
word(const struct buffers *in, uint32_t at)
{
	uint32_t w = 0;

	if (in->n > 0 && at + 4 <= in->b[0].length) {
		memcpy(&w, in->b[0].data + at, 4);
	}
	return w;
}

/* A string argument (input buffer N), as a C string in TO; false if it is not one. */
static bool
string_arg(const struct buffers *in, uint32_t n, char *to, size_t room)
{
	if (n >= in->n || in->b[n].length == 0 || in->b[n].length > room || in->b[n].data[in->b[n].length - 1] != 0) {
		return false;
	}
	memcpy(to, in->b[n].data, in->b[n].length);
	return true;
}

/* remotectl: open (method 0) a local interface by name, close (1). */
static uint32_t
remotectl(uint32_t method, const struct buffers *in, uint8_t **out, const uint32_t *out_length)
{
	char name[64];
	uint32_t handle = 0;
	int32_t error = 0;

	if (method == 1) {
		if (out_length[0] >= 4) {
			bzero(out[0], 4);
		}
		return 0;
	}
	if (method != 0 || !string_arg(in, 1, name, sizeof(name)) || out_length[0] < 8) {
		return AEE_EBADPARM;
	}
	if (strcmp(name, "apps_std") == 0) {
		handle = 1;
	} else if (strcmp(name, "apps_mem") == 0) {
		handle = 2;
	} else {
		error = -5;
	}
	memcpy(out[0], &handle, 4);
	memcpy(out[0] + 4, &error, 4);
	tell("fastrpc: the DSP opens our \"%s\": %s\n", name, error == 0 ? "given" : "WE HAVE NO SUCH INTERFACE");
	return error == 0 ? 0 : (uint32_t)error;
}

static uint32_t
apps_std(uint32_t method, const struct buffers *in, uint8_t **out, const uint32_t *out_length)
{
	char theirs[200], ours[200], mode[8];
	uint32_t fd;
	int slot;

	switch (method) {
	case 0: {       /* fopen: name, mode -> fd */
		if (!string_arg(in, 1, theirs, sizeof(theirs)) || !string_arg(in, 2, mode, sizeof(mode)) || out_length[0] < 4) {
			return AEE_EBADPARM;
		}
		opens++;
		return apps_open_path(theirs, mode, out);
	}
	case 2:         /* fflush */
	case 23:        /* fsync */
		return 0;
	case 3:         /* fclose */
		file_close(word(in, 0));
		return 0;
	case 4: {       /* fread: {fd, size} -> {read, eof}, the bytes */
		uint32_t size = word(in, 4), n;
		const uint8_t *src_data;

		fd = word(in, 0);
		if (fd >= FILES || !files[fd].used || files[fd].dir || out_length[0] < 8 || out_length[1] < size) {
			return AEE_EBADPARM;
		}
		if (files[fd].is_scratch) {
			int si = files[fd].scratch_idx;

			files[fd].size = scratch[si].size;
			src_data = scratch[si].data;
		} else {
			src_data = files[fd].data;
		}
		n = files[fd].at >= files[fd].size ? 0 : (uint32_t)MIN((uint64_t)size, files[fd].size - files[fd].at);
		if (n != 0 && src_data != NULL) {
			memcpy(out[1], src_data + files[fd].at, n);
		}
		files[fd].at += n;
		memcpy(out[0], &n, 4);
		n = n < size;
		memcpy(out[0] + 4, &n, 4);
		reads++;
		return 0;
	}
	case 5: {       /* fwrite: {fd, len}, bytes -> {written, eof} */
		uint32_t n = 0, eof = 0;

		fd = word(in, 0);
		if (fd >= FILES || !files[fd].used || files[fd].dir || !files[fd].is_scratch || in->n < 2 || out_length[0] < 8) {
			return AEE_EBADPARM;
		}
		int si = files[fd].scratch_idx;

		n = in->b[1].length;
		if (files[fd].at >= SCRATCH_MAX_SIZE) {
			n = 0;
			eof = 1;
		} else {
			uint32_t room = SCRATCH_MAX_SIZE - (uint32_t)files[fd].at;

			if (n > room) {
				n = room;
				eof = 1;
			}
			if (n != 0) {
				uint32_t end_pos = (uint32_t)files[fd].at + n;

				if (!scratch_ensure(si, end_pos)) {
					refusals++;
					tell("fastrpc: no RAM scratch memory to grow \"%s\" to %u B\n", scratch[si].path, end_pos);
					return AEE_ENOMEMORY;
				}
				memcpy(scratch[si].data + files[fd].at, in->b[1].data, n);
				files[fd].at = end_pos;
				if (end_pos > scratch[si].size) {
					scratch[si].size = end_pos;
				}
				files[fd].size = scratch[si].size;
			}
		}
		memcpy(out[0], &n, 4);
		memcpy(out[0] + 4, &eof, 4);
		writes++;
		return 0;
	}
	case 8: {       /* ftell: {fd} -> {pos} */
		uint32_t pos;

		fd = word(in, 0);
		if (fd >= FILES || !files[fd].used || files[fd].dir || out_length[0] < 4) {
			return AEE_EBADPARM;
		}
		pos = (uint32_t)files[fd].at;
		memcpy(out[0], &pos, 4);
		return 0;
	}
	case 9: {       /* fseek: {fd, offset, whence} */
		int32_t offset = (int32_t)word(in, 4);
		uint32_t whence = word(in, 8);
		int64_t to;

		fd = word(in, 0);
		if (fd >= FILES || !files[fd].used || files[fd].dir) {
			return AEE_EBADPARM;
		}
		if (files[fd].is_scratch) {
			files[fd].size = scratch[files[fd].scratch_idx].size;
		}
		to = (whence == 0 ? 0 : whence == 1 ? (int64_t)files[fd].at : (int64_t)files[fd].size) + offset;
		if (to < 0 || whence > 2) {
			return AEE_EBADPARM;
		}
		files[fd].at = (uint64_t)to;
		return 0;
	}
	case 10: {      /* flen: {fd} -> {u64 len} */
		uint64_t len;

		fd = word(in, 0);
		if (fd >= FILES || !files[fd].used || files[fd].dir || out_length[0] < 8) {
			return AEE_EBADPARM;
		}
		if (files[fd].is_scratch) {
			files[fd].size = scratch[files[fd].scratch_idx].size;
		}
		len = files[fd].size;
		memcpy(out[0], &len, 8);
		return 0;
	}
	case 12: {      /* feof: {fd} -> {eof} */
		uint32_t eof;

		fd = word(in, 0);
		if (fd >= FILES || !files[fd].used || files[fd].dir || out_length[0] < 4) {
			return AEE_EBADPARM;
		}
		if (files[fd].is_scratch) {
			files[fd].size = scratch[files[fd].scratch_idx].size;
		}
		eof = files[fd].at >= files[fd].size ? 1 : 0;
		memcpy(out[0], &eof, 4);
		return 0;
	}
	case 19: {      /* fopen_with_env: the variable, the delimiter, the name, the mode -> fd */
		char variable[32];

		if (!string_arg(in, 1, variable, sizeof(variable)) || !string_arg(in, 3, theirs, sizeof(theirs)) ||
		    !string_arg(in, 4, mode, sizeof(mode)) || out_length[0] < 4) {
			return AEE_EBADPARM;
		}
		opens++;
		if (theirs[0] != '/') {
			char joined[200];

			snprintf(joined, sizeof(joined), "%s%s", strcmp(variable, "ADSP_AVS_CFG_PATH") == 0 ? "/vendor/etc/acdbdata/" :
			    "/usr/lib/qcom/adsp/", theirs);
			strlcpy(theirs, joined, sizeof(theirs));
		}
		return apps_open_path(theirs, mode, out);
	}
	case 22: {      /* fileExists: path -> bool */
		uint32_t exists = 0;

		if (!string_arg(in, 1, theirs, sizeof(theirs)) || out_length[0] < 4) {
			return AEE_EBADPARM;
		}
		if (our_path(theirs, ours, sizeof(ours))) {
			if (scratch_find(ours) >= 0) {
				exists = 1;
			} else if (!scratch_is_deleted(ours)) {
				uint64_t sz = 0;
				const uint8_t *d = file_bytes(ours, &sz);

				if (d != NULL) {
					hakios_adsp_fw_free(d, sz);
					exists = 1;
				} else if (in_manifest(ours)) {
					exists = 1;
				}
			}
		}
		memcpy(out[0], &exists, 4);
		return 0;
	}
	case 24: {      /* fremove: path */
		if (!string_arg(in, 1, theirs, sizeof(theirs)) || !our_path(theirs, ours, sizeof(ours))) {
			return AEE_EBADPARM;
		}
		int si = scratch_find(ours);

		if (si >= 0) {
			scratch_free_buf(si);
			scratch[si].size = 0;
			if (in_manifest(ours)) {
				scratch[si].deleted = true;
			} else {
				scratch[si].used = false;
				scratch[si].deleted = false;
				scratch[si].path[0] = 0;
			}
		} else if (in_manifest(ours)) {
			si = scratch_alloc(ours, true);
			if (si >= 0) {
				scratch[si].deleted = true;
			}
		}
		return 0;
	}
	case 29:        /* mkdir (volatile no-op) */
		return 0;
	case 26: {      /* opendir: the name -> a directory (u64) */
		uint64_t dir;

		if (!string_arg(in, 1, theirs, sizeof(theirs)) || out_length[0] < 8 || !our_path(theirs, ours, sizeof(ours) - 1)) {
			return AEE_EBADPARM;
		}
		if (ours[0] != 0 && ours[strlen(ours) - 1] != '/') {
			strlcat(ours, "/", sizeof(ours));
		}
		if (!is_dir(ours) || (slot = file_slot()) < 0) {
			if (missing++ < 24) {
				tell("fastrpc: the DSP opens the directory \"%s\": not here\n", theirs);
			}
			return AEE_EFAILED;
		}
		files[slot].used = true;
		files[slot].dir = true;
		files[slot].at = 0;
		files[slot].scratch_pos = 0;
		strlcpy(files[slot].path, ours, sizeof(files[slot].path));
		dir = (uint64_t)slot;
		memcpy(out[0], &dir, 8);
		tell("fastrpc: the DSP lists \"%s\"\n", theirs);
		return 0;
	}
	case 27: {      /* closedir */
		uint64_t dir = 0;

		if (in->n > 0 && in->b[0].length >= 8) {
			memcpy(&dir, in->b[0].data, 8);
		}
		file_close((uint32_t)dir);
		return 0;
	}
	case 28: {      /* readdir: a directory -> {inode, name[256], eof} */
		uint64_t dir = 0;
		size_t n;
		uint32_t eof = 0;

		if (in->n > 0 && in->b[0].length >= 8) {
			memcpy(&dir, in->b[0].data, 8);
		}
		if (dir >= FILES || !files[dir].used || !files[dir].dir || out_length[0] < 264) {
			return AEE_EBADPARM;
		}
		bzero(out[0], 264);
		n = strlen(files[dir].path);
		/* the next line of the manifest in that directory, itself (a file) or the first part of its path (a directory
		 * under it): each name once (the manifest's lines are sorted, so a directory's files are together), then any
		 * active direct-child scratch files not already in the manifest */
		for (;;) {
			const char *line, *end, *slash;
			char name[256];
			size_t k;

			if (files[dir].at >= manifest_size) {
				bool emitted = false;

				while (files[dir].scratch_pos < SCRATCH_FILES) {
					int si = files[dir].scratch_pos++;
					const char *rest;

					if (!scratch[si].used || scratch[si].deleted ||
					    strncmp(scratch[si].path, files[dir].path, n) != 0) {
						continue;
					}
					rest = scratch[si].path + n;
					if (rest[0] == 0 || strchr(rest, '/') != NULL || in_manifest(scratch[si].path)) {
						continue;
					}
					k = strlen(rest);
					if (k >= sizeof(name)) {
						continue;
					}
					memcpy(out[0] + 4, rest, k + 1);
					emitted = true;
					break;
				}
				if (!emitted) {
					eof = 1;
				}
				break;
			}
			line = manifest + files[dir].at;
			end = memchr(line, '\n', (size_t)(manifest_size - files[dir].at));
			end = end != NULL ? end : manifest + manifest_size;
			files[dir].at = (uint64_t)(end - manifest) + 1;
			if ((size_t)(end - line) <= n || strncmp(line, files[dir].path, n) != 0) {
				continue;
			}
			slash = memchr(line + n, '/', (size_t)(end - line - (ptrdiff_t)n));
			k = (size_t)((slash != NULL ? slash : end) - (line + n));
			if (k == 0 || k >= sizeof(name)) {
				continue;
			}
			memcpy(name, line + n, k);
			name[k] = 0;
			if (slash != NULL) {
				/* (a directory under it: said once, at its first file; its other files are skipped) */
				const char *next = end + 1;

				while (next < manifest + manifest_size && strncmp(next, line, (size_t)(slash - line) + 1) == 0) {
					const char *e = memchr(next, '\n', (size_t)(manifest + manifest_size - next));

					next = e != NULL ? e + 1 : manifest + manifest_size;
				}
				files[dir].at = (uint64_t)(next - manifest);
			} else {
				char full[200];

				if (n + k < sizeof(full)) {
					memcpy(full, files[dir].path, n);
					memcpy(full + n, name, k + 1);
					if (scratch_is_deleted(full)) {
						continue;
					}
				}
			}
			memcpy(out[0] + 4, name, k + 1);
			break;
		}
		memcpy(out[0] + 260, &eof, 4);
		return 0;
	}
	case 31: {      /* stat (an extended method: its number first): the name -> {..., mode at 24, size at 40, ...} */
		uint64_t size = 0;
		const uint8_t *data;
		uint32_t mode_bits;
		int si;

		if (!string_arg(in, 1, theirs, sizeof(theirs)) || out_length[0] < 96) {
			return AEE_EBADPARM;
		}
		if (theirs[0] != '/') {
			char joined[200];

			snprintf(joined, sizeof(joined), "/usr/lib/qcom/adsp/%s", theirs);
			strlcpy(theirs, joined, sizeof(theirs));
		}
		if (!our_path(theirs, ours, sizeof(ours))) {
			return AEE_EFAILED;
		}
		bzero(out[0], 96);
		if ((si = scratch_find(ours)) >= 0) {
			size = scratch[si].size;
			mode_bits = 0100644;
		} else if (!scratch_is_deleted(ours) && (data = file_bytes(ours, &size)) != NULL) {
			hakios_adsp_fw_free(data, size);
			mode_bits = 0100444;
			uint64_t mt = reg_config_mtime(theirs);

			if (mt != 0) {
				stat_mtime_hits++;
				memcpy(out[0] + 64, &mt, 8);
				memcpy(out[0] + 80, &mt, 8);
			}
		} else if (!scratch_is_deleted(ours) && in_manifest(ours)) {
			size = 0;
			mode_bits = 0100444;
			uint64_t mt = reg_config_mtime(theirs);

			if (mt != 0) {
				stat_mtime_hits++;
				memcpy(out[0] + 64, &mt, 8);
				memcpy(out[0] + 80, &mt, 8);
			}
		} else {
			strlcat(ours, "/", sizeof(ours));
			if (!is_dir(ours)) {
				if (missing++ < 24) {
					tell("fastrpc: the DSP asks after \"%s\": not here\n", theirs);
				}
				return AEE_EFAILED;
			}
			mode_bits = 040555;
		}
		memcpy(out[0] + 24, &mode_bits, 4);
		mode_bits = 1;
		memcpy(out[0] + 28, &mode_bits, 4);
		memcpy(out[0] + 40, &size, 8);
		return 0;
	}
	case 32: {      /* ftrunc: {fd, offset} */
		uint32_t offset = word(in, 4);
		int si;

		fd = word(in, 0);
		if (fd >= FILES || !files[fd].used || !files[fd].is_scratch || offset > SCRATCH_MAX_SIZE) {
			return AEE_EBADPARM;
		}
		si = files[fd].scratch_idx;
		if (offset > scratch[si].size) {
			if (!scratch_ensure(si, offset)) {
				refusals++;
				tell("fastrpc: no RAM scratch memory to extend \"%s\" to %u B\n", scratch[si].path, offset);
				return AEE_ENOMEMORY;
			}
			bzero(scratch[si].data + scratch[si].size, offset - scratch[si].size);
		}
		scratch[si].size = offset;
		files[fd].size = offset;
		return 0;
	}
	case 33: {      /* frename: oldname, newname */
		char new_theirs[200], new_ours[200];

		if (!string_arg(in, 1, theirs, sizeof(theirs)) || !string_arg(in, 2, new_theirs, sizeof(new_theirs)) ||
		    !our_path(theirs, ours, sizeof(ours)) || !our_path(new_theirs, new_ours, sizeof(new_ours))) {
			return AEE_EBADPARM;
		}
		int src = scratch_find(ours);

		if (src >= 0) {
			if (strcmp(ours, new_ours) != 0) {
				int dst = scratch_find(new_ours);

				if (dst >= 0 && dst != src) {
					scratch_free_buf(dst);
					scratch[dst].used = false;
					scratch[dst].deleted = false;
					scratch[dst].size = 0;
					scratch[dst].path[0] = 0;
				}
				for (int i = 0; i < SCRATCH_FILES; i++) {
					if (i != src && scratch[i].used && scratch[i].deleted &&
					    strcmp(scratch[i].path, new_ours) == 0) {
						scratch[i].used = false;
						scratch[i].deleted = false;
						scratch[i].size = 0;
						scratch[i].path[0] = 0;
					}
				}
				strlcpy(scratch[src].path, new_ours, sizeof(scratch[src].path));
				if (in_manifest(ours)) {
					int ti = scratch_alloc(ours, true);

					if (ti >= 0) {
						scratch[ti].deleted = true;
					}
				}
			}
			if (renames < 16) {
				tell("fastrpc: renamed \"%s\" -> \"%s\" (%u B)\n", theirs, new_theirs, scratch[src].size);
			}
			renames++;
			return 0;
		}
		return AEE_EFAILED;
	}
	default:
		if (refusals++ < 16) {
			tell("fastrpc: the DSP asks apps_std for method %u: not served\n", method);
		}
		return AEE_EUNSUPPORTED;
	}
}

/* apps_mem: request_map64 (2): {heap, local flags, remote flags, -, vin, length} -> {vapps, vadsp} */
static uint32_t
apps_mem(uint32_t method, const struct buffers *in, uint8_t **out, const uint32_t *out_length)
{
	struct {
		int32_t process;
		uint32_t flags;
		uint64_t vaddr;
		int32_t num;
		int32_t pad;
	} request;
	struct {
		uint64_t address, size;
	} pages;
	uint64_t answer = 0, length = 0, zero = 0;
	uint32_t rflags = word(in, 8);
	struct frpc_arg args[3];
	int32_t value = -1;
	int error;

	if (method != 2 || out_length[0] < 16) {
		if (refusals++ < 16) {
			tell("fastrpc: the DSP asks apps_mem for method %u: not served\n", method);
		}
		return AEE_EUNSUPPORTED;
	}
	if (in->n > 0 && in->b[0].length >= 32) {
		memcpy(&length, in->b[0].data + 24, 8);
	}
	length = (length + 4095) & ~4095ull;
	if (!(rflags & 0x1000) || length == 0 || pool_used + length > POOL_PAGES * 4096ull) {
		tell("fastrpc: the DSP asks for %llu bytes (flags %#x): %s\n", length, rflags, !(rflags & 0x1000) ? "not a request for pages, "
		    "not served" : "more than there is");
		return AEE_ENOMEMORY;
	}
	bzero(&request, sizeof(request));
	request.process = OUR_PROCESS;
	request.flags = 0x1000;
	request.num = sizeof(pages);
	pages.address = dsp_address(pool + pool_used);
	pages.size = length;
	args[0] = (struct frpc_arg){ &request, sizeof(request) };
	args[1] = (struct frpc_arg){ &pages, sizeof(pages) };
	args[2] = (struct frpc_arg){ &answer, sizeof(answer) };
	error = frpc_call(HANDLE_PROCESS, SCALARS(4, 2, 1), args, true, &value);
	if (error != 0 || value != 0) {
		tell("fastrpc: %llu bytes for the DSP: the mapping failed (%d, the DSP's %d)\n", length, error, value);
		return AEE_EFAILED;
	}
	pool_used += (uint32_t)length;
	memcpy(out[0], &zero, 8);
	answer &= 0xffffffffull;
	memcpy(out[0] + 8, &answer, 8);
	tell("fastrpc: %llu KB of ours given to the DSP, at its %#llx\n", length / 1024, answer);
	return 0;
}

/* The DSP's call: its input buffers as next2 packed them {length, to 8, the bytes} each. */
static bool
unpack(const uint8_t *data, uint32_t length, uint32_t count, struct buffers *in)
{
	uint32_t at = 0;

	in->n = 0;
	for (uint32_t i = 0; i < count; i++) {
		uint32_t n;

		if (i >= MAX_ARGS || at + 4 > length) {
			return false;
		}
		memcpy(&n, data + at, 4);
		at += 4;
		if (n != 0) {
			at = (at + 7) & ~7u;
		}
		if (at + n > length) {
			return false;
		}
		in->b[i].data = data + at;
		in->b[i].length = n;
		at += n;
		in->n++;
	}
	return true;
}

/* Our answer's output buffers, packed the same way into TO (ROOM bytes); its length. */
static uint32_t
pack(uint8_t *to, uint32_t room, uint8_t **out, const uint32_t *out_length, uint32_t count)
{
	uint32_t at = 0;

	for (uint32_t i = 0; i < count; i++) {
		if (at + 4 + 8 + out_length[i] > room) {
			return 0;
		}
		memcpy(to + at, &out_length[i], 4);
		at += 4;
		if (out_length[i] != 0) {
			uint32_t aligned = (at + 7) & ~7u;

			bzero(to + at, aligned - at);
			at = aligned;
			memcpy(to + at, out[i], out_length[i]);
			at += out_length[i];
		}
	}
	return at;
}

/*
 * The sizes of the output buffers a method of ours fills, from its input (QAIC's layout: the first is our "primary"
 * words, the others the sequences whose lengths the primary input gives).
 */
static bool
out_sizes(uint32_t handle, uint32_t method, const struct buffers *in, uint32_t count, uint32_t *sizes)
{
	bzero(sizes, sizeof(uint32_t) * MAX_ARGS);
	if (count > MAX_ARGS) {
		return false;
	}
	if (handle == 0 && method == 0 && count == 2) {         /* remotectl open: {handle, error}, the error text */
		sizes[0] = 8;
		sizes[1] = word(in, 4);
	} else if (handle == 0 && method == 1 && count == 2) {  /* close: {error}, the error text */
		sizes[0] = 4;
		sizes[1] = word(in, 4);
	} else if (handle == 1 && method == 4 && count == 2) {  /* fread: {read, eof}, the bytes */
		sizes[0] = 8;
		sizes[1] = word(in, 4);
	} else if (handle == 1 && method == 5 && count == 1) {  /* fwrite: {written, eof} */
		sizes[0] = 8;
	} else if (handle == 1 && (method == 0 || method == 8 || method == 12 || method == 19 || method == 22) && count == 1) {
		sizes[0] = 4;
	} else if (handle == 1 && (method == 10 || method == 26) && count == 1) {
		sizes[0] = 8;
	} else if (handle == 1 && method == 28 && count == 1) {
		sizes[0] = 264;
	} else if (handle == 1 && method == 31 && count == 1) {
		sizes[0] = 96;
	} else if (handle == 2 && method == 2 && count == 1) {
		sizes[0] = 16;
	} else {
		return count == 0;
	}
	return sizes[1] <= 64 * 1024;
}

#define NEXT_IN                 (68 * 1024)     /* the most of the DSP's input buffers one call of its brings */
#define NEXT_OUT                (68 * 1024)     /* the most our answer's output buffers take, packed */

static void
frpc_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint8_t *in_packed = NULL, *out_packed = NULL, *out[MAX_ARGS] = { NULL };
	uint32_t out_length[MAX_ARGS] = { 0 }, packed_length = 0, prev_context = 0, prev_result = 0xffffffffu, calls = 0;
	uint32_t listener = 0, handle_out = 0;
	char error_text[256];
	struct frpc_arg args[MAX_ARGS];
	int32_t value = 0;
	int error;
	unsigned waited;

	for (waited = 0; waited < 15000 && frpc.wanted && !frpc_transport.open(); waited += 10) {
		sleep_ms(10);
	}
	if (!frpc_transport.open()) {
		tell("fastrpc: the DSP's channel \"fastrpcglink-apps-dsp\" is not open: the sensors' domain is not served\n");
		goto out;
	}
	opens = reads = writes = renames = refusals = missing = stat_mtime_hits = 0;
	manifest = (char *)(uintptr_t)hakios_adsp_fw_file("sensors/manifest", &manifest_size);
	if (manifest == NULL) {
		tell("fastrpc: no /fw/sensors/manifest in the image: the sensors' domain has no files to read\n");
	}
	reg_config = (char *)(uintptr_t)hakios_adsp_fw_file(
	    "sensors/mnt/vendor/persist/sensors/registry/registry/sns_reg_config", &reg_config_size);
	tell("fastrpc: sns_reg_config mtime cache: %s (%llu B)\n",
	    reg_config != NULL ? "loaded" : "missing", reg_config_size);
	lck_mtx_lock(&hakios_smmu_lock);
	if (kmem_alloc(kernel_map, &pool, POOL_PAGES * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		pool = 0;
	}
	error = pool != 0 && space_find() && space_on() ? 0 : ENOMEM;
	lck_mtx_unlock(&hakios_smmu_lock);
	if (error != 0) {
		tell("fastrpc: no memory the DSP can see: the sensors' domain is not served\n");
		goto out;
	}
	in_packed = kalloc_data(NEXT_IN, Z_WAITOK | Z_ZERO);
	out_packed = kalloc_data(NEXT_OUT, Z_WAITOK | Z_ZERO);
	for (unsigned i = 0; i < MAX_ARGS; i++) {
		out[i] = kalloc_data(64 * 1024 + 264, Z_WAITOK | Z_ZERO);
	}
	if (in_packed == NULL || out_packed == NULL || out[MAX_ARGS - 1] == NULL) {
		goto out;
	}

	/* attach to the sensors' domain: {our process} */
	{
		int32_t process = OUR_PROCESS;

		args[0] = (struct frpc_arg){ &process, sizeof(process) };
		error = frpc_call(HANDLE_PROCESS, SCALARS(0, 1, 0), args, true, &value);
		tell("fastrpc: attach to the sensors' domain: %s (the DSP says %d)\n", error ? "NOT ANSWERED" : value ? "REFUSED" : "done",
		    value);
		space_faults("after the attach");
		if (error != 0 || value != 0) {
			goto out;
		}
	}
	/* remotectl open "adsp_default_listener": {name's length, error's room}, the name -> {handle, dl error}, the error */
	{
		static const char name[] = "adsp_default_listener";
		uint32_t prim_in[2] = { sizeof(name), sizeof(error_text) }, prim_out[2] = { 0, 0 };

		bzero(error_text, sizeof(error_text));
		args[0] = (struct frpc_arg){ prim_in, sizeof(prim_in) };
		args[1] = (struct frpc_arg){ (void *)(uintptr_t)name, sizeof(name) };
		args[2] = (struct frpc_arg){ prim_out, sizeof(prim_out) };
		args[3] = (struct frpc_arg){ error_text, sizeof(error_text) };
		error = frpc_call(HANDLE_REMOTECTL, SCALARS(0, 2, 2), args, false, &value);
		error_text[sizeof(error_text) - 1] = 0;
		tell("fastrpc: open \"%s\": %s (the DSP says %d, handle %u, error %u \"%s\")\n", name, error ? "NOT ANSWERED" : "answered",
		    value, prim_out[0], prim_out[1], error_text);
		if (error != 0 || value != 0 || prim_out[1] != 0) {
			goto out;
		}
		listener = prim_out[0];
	}
	error = frpc_call(listener, SCALARS(0, 0, 0), args, false, &value);
	tell("fastrpc: our listener registered: %s (the DSP says %d)\n", error ? "NOT ANSWERED" : "answered", value);
	if (error != 0 || value != 0) {
		goto out;
	}
	error = frpc_call(HANDLE_LISTENER, SCALARS(3, 0, 0), args, false, &value);
	tell("fastrpc: the listener's init2: %s (the DSP says %d); now serving the sensors' domain\n", error ? "NOT ANSWERED" : "answered",
	    value);
	if (error != 0 || value != 0) {
		goto out;
	}

	while (frpc.wanted) {
		uint32_t prim_in[4] = { prev_context, prev_result, packed_length, NEXT_IN }, prim_out[4] = { 0, 0, 0, 0 };
		uint32_t sc, method, count_out, sizes[MAX_ARGS];
		struct buffers in;

		args[0] = (struct frpc_arg){ prim_in, sizeof(prim_in) };
		args[1] = (struct frpc_arg){ out_packed, packed_length };
		args[2] = (struct frpc_arg){ prim_out, sizeof(prim_out) };
		args[3] = (struct frpc_arg){ in_packed, NEXT_IN };
		error = frpc_call(HANDLE_LISTENER, SCALARS(4, 2, 2), args, false, &value);
		if (error != 0 || value != 0) {
			tell("fastrpc: next2: %s (the DSP says %d): the sensors' domain is no longer served\n", error ? "NOT ANSWERED" : "refused",
			    value);
			break;
		}
		prev_context = prim_out[0];
		handle_out = prim_out[1];
		sc = prim_out[2];
		method = SCALARS_METHOD(sc);
		count_out = SCALARS_OUT(sc);
		packed_length = 0;
		calls++;
		if (!unpack(in_packed, MIN(prim_out[3], NEXT_IN), SCALARS_IN(sc), &in) || SCALARS_HANDLES(sc) != 0) {
			prev_result = AEE_EBADPARM;
			continue;
		}
		if (method == 31 && in.n > 0 && in.b[0].length >= 4) {
			memcpy(&method, in.b[0].data, 4);
			in.b[0].data += 4;              /* (the method's own words after its number) */
			in.b[0].length -= 4;
		}
		if (!out_sizes(handle_out, method, &in, count_out, sizes)) {
			if (refusals++ < 16) {
				tell("fastrpc: the DSP calls our handle %u method %u (scalars %#x): not served\n", handle_out, method, sc);
			}
			prev_result = AEE_EUNSUPPORTED;
			continue;
		}
		for (uint32_t i = 0; i < count_out; i++) {
			out_length[i] = sizes[i];
			bzero(out[i], sizes[i]);
		}
		prev_result = handle_out == 0 ? remotectl(method, &in, out, out_length) :
		    handle_out == 1 ? apps_std(method, &in, out, out_length) :
		    handle_out == 2 ? apps_mem(method, &in, out, out_length) : AEE_EUNSUPPORTED;
		packed_length = pack(out_packed, NEXT_OUT, out, out_length, count_out);
		if (calls == 1 || calls % 200 == 0) {
			tell("fastrpc: %u calls of the DSP's served: %u files opened, %u reads, %u writes, %u renames, %u KB scratch, "
			    "%u mtime hits, %u not here, %u refused\n", calls, opens, reads, writes, renames,
			    scratch_total_bytes / 1024, stat_mtime_hits, missing, refusals);
		}
	}
out:
	tell("fastrpc: the sensors' domain served for %u calls: %u files opened, %u reads, %u writes, %u renames, %u KB scratch, "
	    "%u mtime hits, %u not here, %u refused\n", calls, opens, reads, writes, renames,
	    scratch_total_bytes / 1024, stat_mtime_hits, missing, refusals);
	if (reg_config != NULL) {
		hakios_adsp_fw_free((const uint8_t *)reg_config, reg_config_size);
		reg_config = NULL;
		reg_config_size = 0;
	}
	for (unsigned i = 0; i < FILES; i++) {
		file_close(i);
	}
	for (int i = 0; i < SCRATCH_FILES; i++) {
		scratch_free_buf(i);
		scratch[i].used = false;
		scratch[i].deleted = false;
		scratch[i].size = 0;
		scratch[i].path[0] = 0;
	}
	for (unsigned i = 0; i < MAX_ARGS; i++) {
		if (out[i] != NULL) {
			kfree_data(out[i], 64 * 1024 + 264);
		}
	}
	if (in_packed != NULL) {
		kfree_data(in_packed, NEXT_IN);
	}
	if (out_packed != NULL) {
		kfree_data(out_packed, NEXT_OUT);
	}
	frpc.runs = false;
	thread_terminate(current_thread());
}

void
hakios_fastrpc_dsp_up_with(const struct hakios_fastrpc_ops *ops)
{
	const struct hakios_board *board = hakios_board();
	uint32_t on = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("sensors", &on, sizeof(on)) || on == 0 || frpc.runs) {
		return;
	}
	if (ops != NULL && ops->open != NULL && ops->send != NULL) {
		frpc_transport.open = ops->open;
		frpc_transport.send = ops->send;
	} else {
		frpc_transport.open = hakios_adsp_fastrpc_open;
		frpc_transport.send = hakios_adsp_fastrpc_send;
	}
	frpc_stream = (ops != NULL && ops->stream != 0) ? ops->stream : FRPC_STREAM;
	frpc_stream_bits = ((uint64_t)(frpc_stream & 0xfu) << 32);
	frpc_addresses = (ops != NULL && ops->iova_base != 0) ? ops->iova_base : FRPC_ADDRESSES;
	if (board != NULL && board->smmu.apps != 0) {
		apps_smmu.phys = board->smmu.apps;
	}
	frpc.wanted = true;
	frpc.runs = true;
	if (kernel_thread_start(frpc_thread, NULL, &thread) != KERN_SUCCESS) {
		frpc.runs = false;
		return;
	}
	thread_deallocate(thread);
}

void
hakios_fastrpc_dsp_up(void)
{
	hakios_fastrpc_dsp_up_with(NULL);
}

void
hakios_fastrpc_dsp_down(void)
{
	frpc.wanted = false;
	for (unsigned ms = 0; ms < 2000 && frpc.runs; ms += 10) {
		sleep_ms(10);
	}
	lck_mtx_lock(&hakios_smmu_lock);
	space_off();
	lck_mtx_unlock(&hakios_smmu_lock);
}
