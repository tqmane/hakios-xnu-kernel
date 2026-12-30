/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Qualcomm's dedicated sensors DSP (SLPI / "ssc@5c00000"), on SoCs where the Snapdragon Sensor Core
 * runs separately from the audio DSP (e.g. SM8350 / lemonadep).
 *
 * Mirrors the PIL + SMEM + SMP2P + IPCC + AOSS QMP + GLINK + QRTR transport of drivers/board/adsp.c
 * for SLPI (PAS 12, SMEM remote PID 3, IPCC client 4, SMP2P items 481/430, crash reason 424).
 * Once linked, it hands its "fastrpcglink-apps-dsp" channel and sdsprpc SMMU stream to
 * board/fastrpc.c and its QRTR router ("IPCRTR") to board/ssc.c.
 *
 * Boot-arg sensors=1 (with board feature "slpi"): brings SLPI up on its own thread beside system
 * boot and leaves it running until shutdown. Diagnostic boot-args: slpi_step=N, slpi_new=K,
 * slpi_pause=MS, slpi_wait=S, slpi_listen=S, slpi_keep=1, slpi_again=1, slpi_return=1.
 *
 * Shared proxy rails (lcx.lvl / lmx.lvl) are reference-counted through hakios_lpass_rails_vote()
 * in drivers/board/adsp.c so ADSP and SLPI can boot concurrently without dropping each other's rails.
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
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/stat.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <sys/board/motion.h>
#include <sys/board/qrtr.h>

#include "board.h"
#include "cache.h"
#include "kernel.h"
#include "scm.h"
#include "time.h"

extern lck_mtx_t hakios_aop_mailbox_lock;
extern lck_mtx_t hakios_smem_alloc_lock;
extern bool hakios_lpass_rails_vote(uint32_t rsc_phys, bool up, bool is_leaving);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void loader_log_putc(char c);
extern void loader_return(void);
extern kern_return_t thread_terminate(thread_t thread);

static LCK_GRP_DECLARE(slpi_lock_group, "hakios-slpi");

#define STEPS                   10

static uint32_t last_step, pause_ms = 2200, listen_seconds = 3;
static uint32_t step;
static uint32_t new_from;
static char last_write[96] = "nothing written";
static bool leaving;

static LCK_MTX_DECLARE(say_lock, &slpi_lock_group);
static bool quiet;

static void
say_line(const char *line, bool aloud)
{
	if (leaving) {
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
		return;
	}
	lck_mtx_lock(&say_lock);
	if (!quiet || aloud) {
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
	}
	printf("%s", line);
	lck_mtx_unlock(&say_lock);
}

static int say(const char *format, ...) __printflike(1, 2);
static int tell(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	say_line(line, false);
	return length;
}

static int
tell(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	say_line(line, true);
	return length;
}
#define printf say

static char *
printable(char *to, size_t to_size, const void *from, size_t size)
{
	const uint8_t *in = from;
	size_t n;

	if (to_size == 0) {
		return to;
	}
	for (n = 0; n < size && n < to_size - 1 && in[n] != 0; n++) {
		to[n] = in[n] >= 0x20 && in[n] <= 0x7e ? (char)in[n] : '?';
	}
	to[n] = 0;
	return to;
}

static bool
option(const char *name)
{
	uint32_t value = 0;

	return PE_parse_boot_argn(name, &value, sizeof(value)) && value != 0;
}

/* ---- register access ---------------------------------------------------------------------------- */

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static void
need(struct block *b)
{
	if (b->base == 0 && b->phys != 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
}

static void
hold(void)
{
	if (step >= new_from && pause_ms && !leaving) {
		sleep_ms(pause_ms);
	}
}

static void
announce(const char *what)
{
	printf("slpi: step %u: %s\n", step, what);
	hold();
}

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	value = rd(b->base + offset);
	printf("slpi: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	return value;
}

static void
put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	need(b);
	printf("slpi: %u: about to write %s %s at %#x: %#x\n", step, b->name, name, b->phys + offset, value);
	snprintf(last_write, sizeof(last_write), "step %u wrote %#x to %s %s at %#x", step, value, b->name, name, b->phys + offset);
	wr(b->base + offset, value);
}

/* ---- shared memory (partition 0 <-> 3) ---------------------------------------------------------- */

#define SMEM_PHYS               ((unsigned long)hakios_board()->ipc.smem)
#define SMEM_SIZE               (hakios_board()->ipc.smem_size)
#define SMEM_US                 0
#define SMEM_SLPI               3               /* dt: qcom,remote-pid of qcom,smp2p-dsps and glink_slpi */

#include "smem.h"

/* dt: qcom,smp2p-dsps qcom,smem = <0x1e1 0x1ae>, qcom,ssc@5c00000 qcom,smem-id = <0x1a8> */
#define ITEM_SMP2P_OURS         430
#define ITEM_SMP2P_THEIRS       481
#define ITEM_CRASH_REASON       424

static const volatile uint8_t *smem;

static bool
smem_peek(uint64_t offset, void *to, uint32_t size)
{
	if (smem == NULL) {
		smem = (const volatile uint8_t *)ml_io_map_unmappable(SMEM_PHYS, SMEM_SIZE, VM_WIMG_WCOMB);
	}
	return hakios_smem_peek(&(struct hakios_smem){ smem, SMEM_SIZE }, offset, to, size);
}

static struct hakios_smem
smem_area(void)
{
	uint8_t first;

	(void)smem_peek(0, &first, sizeof(first));
	return (struct hakios_smem){ smem, SMEM_SIZE };
}

static void
smem_poke(uint32_t offset, uint32_t value)
{
	wr((vm_offset_t)smem + offset, value);
}

static uint32_t
smem_word(uint32_t offset)
{
	return rd((vm_offset_t)smem + offset);
}

static uint32_t
smem_partition(uint16_t one, uint16_t other, uint32_t *cacheline, uint32_t *size)
{
	struct hakios_smem area = smem_area();

	return hakios_smem_partition(&area, one, other, cacheline, size);
}

static unsigned
smem_items(uint32_t partition, uint32_t cacheline, struct smem_item *found, unsigned max)
{
	struct hakios_smem area = smem_area();

	return hakios_smem_items(&area, partition, cacheline, found, max);
}

static uint32_t
smem_item(uint32_t item, uint32_t *size)
{
	struct hakios_smem area = smem_area();

	return hakios_smem_item(&area, SMEM_US, SMEM_SLPI, item, size);
}

static void
show_partition(void)
{
	static struct smem_item found[256];
	struct smem_partition header;
	uint32_t cacheline = 0, size = 0, partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
	unsigned count;
	char line[320];

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		printf("slpi: %u: there is no partition for us and SLPI (0 and 3)\n", step);
		return;
	}
	printf("slpi: %u: the partition for us and SLPI (0 and 3): at %#lx, %#x bytes, of which %#x free\n", step,
	    SMEM_PHYS + partition, size, header.free_cached > header.free_uncached ? header.free_cached - header.free_uncached : 0);
	count = smem_items(partition, cacheline, found, 256);
	line[0] = 0;
	for (unsigned i = 0, at = 0; i < count && at < sizeof(line) - 24; i++) {
		at += (unsigned)snprintf(line + at, sizeof(line) - at, " %u (%u)", found[i].item, found[i].size);
	}
	printf("slpi: %u:   items (bytes):%s\n", step, line);
}

/* ---- SMP2P -------------------------------------------------------------------------------------- */

#include "smp2p.h"

#define DSP_FATAL               (1u << 0)
#define DSP_READY               (1u << 1)
#define DSP_HANDOVER            (1u << 2)
#define DSP_STOP_ACK            (1u << 3)

#define OUR_ENTRY_STOP          "master-kernel"
#define DSP_STOP                (1u << 0)

static bool
dsp_words(struct smp2p *words)
{
	static uint32_t at;
	uint32_t size = 0;

	if (at == 0) {
		at = smem_item(ITEM_SMP2P_THEIRS, &size);
		if (at == 0 || size < sizeof(*words)) {
			at = 0;
			return false;
		}
	}
	return smem_peek(at, words, sizeof(*words)) && words->magic == SMP2P_MAGIC;
}

static uint32_t
dsp_state(const struct smp2p *words)
{
	int entry = smp2p_entry(words, "slave-kernel");

	return entry < 0 ? 0 : words->entry[entry].value;
}

static void
show_words(const char *prefix, const struct smp2p *words)
{
	char line[320];
	int at = 0;

	line[0] = 0;
	for (unsigned i = 0; i < words->valid && i < 16 && at < (int)sizeof(line) - 40; i++) {
		char name[sizeof(words->entry[i].name) + 1];

		at += snprintf(line + at, sizeof(line) - (size_t)at, " %s = %#x;",
		    printable(name, sizeof(name), words->entry[i].name, sizeof(words->entry[i].name)), words->entry[i].value);
	}
	printf("slpi: %u: %s: SMP2P version %u, features %#x, from processor %u to %u, flags %#x, %u of %u entries:%s\n",
	    step, prefix, words->version & 0xff, words->version >> 8, words->local, words->remote, words->flags,
	    words->valid, words->total, line);
}

static void
show_crash_reason(void)
{
	char text[81];
	uint32_t size = 0, at = smem_item(ITEM_CRASH_REASON, &size);

	if (at == 0 || size == 0) {
		printf("slpi: %u: item %u, SLPI's last words: not there\n", step, ITEM_CRASH_REASON);
		return;
	}
	bzero(text, sizeof(text));
	smem_peek(at, text, size < sizeof(text) - 1 ? size : sizeof(text) - 1);
	printable(text, sizeof(text), text, sizeof(text));
	if (text[0] == 0) {
		printf("slpi: %u: item %u, SLPI's last words (%u bytes): none\n", step, ITEM_CRASH_REASON, size);
	} else {
		tell("slpi: %u: SLPI'S LAST WORDS (item %u, %u bytes): \"%s\"\n", step, ITEM_CRASH_REASON, size, text);
	}
}

/* ---- IPCC doorbells and AOSS QMP mailbox -------------------------------------------------------- */

#include "ipc.h"

#define IPCC_DSPS               4u              /* dt: mboxes of qcom,smp2p-dsps and glink_slpi */

static struct block aoss = { "mailbox", 0, 0x400 };
static struct block ipcc = { "ipcc", 0, 0x1000 };
static struct block smem_lock = { "shared memory's lock", 0, 0x1000 };
static uint32_t rsc_phys;

static struct {
	uint32_t glink, smp2p, said;
	uint64_t since;
} doorbell;

static void
doorbells(void)
{
	for (unsigned i = 0; i < 8; i++) {
		uint32_t who = rd(ipcc.base + IPCC_RECEIVED);

		if (who == IPCC_NOBODY || who >> 16 != IPCC_DSPS) {
			return;
		}
		wr(ipcc.base + IPCC_CLEAR, who);
		doorbell.glink += (who & 0xffff) == IPCC_GLINK;
		doorbell.smp2p += (who & 0xffff) == IPCC_SMP2P;
		if (doorbell.said < 24) {
			uint64_t now = now_us() - doorbell.since;

			doorbell.said++;
			printf("slpi: doorbell: +%llu.%03llu ms: signal %u of SLPI; heard and cleared\n",
			    now / 1000, now % 1000, who & 0xffff);
		}
	}
}

static uint32_t our_box;

static bool
mailbox_wait(uint32_t offset, uint32_t value, uint32_t ms)
{
	for (uint32_t i = 0; i < ms * 10; i++) {
		if (rd(aoss.base + offset) == value) {
			return true;
		}
		sleep_us(100);
	}
	return rd(aoss.base + offset) == value;
}

static void
ring_aop(void)
{
	wr(ipcc.base + IPCC_SEND, IPCC_AOP << 16 | 0);
}

static bool
mailbox_open(void)
{
	uint32_t box, size;

	need(&aoss);
	need(&ipcc);
	if (get(&aoss, "magic", QMP_MAGIC) != QMP_MAGIC_VALUE || get(&aoss, "version", QMP_VERSION) != 1) {
		printf("slpi: %u: not a mailbox this knows\n", step);
		return false;
	}
	box = get(&aoss, "our mailbox", QMP_OUR_BOX);
	size = get(&aoss, "our mailbox's size", QMP_OUR_BOX_SIZE);
	if (!qmp_box_usable(box, size, aoss.size)) {
		printf("slpi: %u: our mailbox is not where a message fits\n", step);
		return false;
	}
	if (rd(aoss.base + QMP_OUR_LINK) == QMP_UP && rd(aoss.base + QMP_OUR_LINK_ACK) == QMP_UP &&
	    rd(aoss.base + QMP_OUR_CHANNEL) == QMP_UP && rd(aoss.base + QMP_THEIR_CHANNEL) == QMP_UP &&
	    rd(aoss.base + QMP_OUR_CHANNEL_ACK) == QMP_UP) {
		printf("slpi: %u: the mailbox is open already\n", step);
		our_box = box;
		return true;
	}
	put(&aoss, "their link, seen by us", QMP_THEIR_LINK_ACK, rd(aoss.base + QMP_THEIR_LINK));
	put(&aoss, "our link", QMP_OUR_LINK, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_OUR_LINK_ACK, QMP_UP, 1000)) {
		printf("slpi: %u: AOP did not acknowledge our link\n", step);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_THEIR_CHANNEL, QMP_UP, 1000)) {
		printf("slpi: %u: AOP did not open its channel\n", step);
		put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_DOWN);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	put(&aoss, "their channel, seen by us", QMP_THEIR_CHANNEL_ACK, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_OUR_CHANNEL_ACK, QMP_UP, 1000)) {
		printf("slpi: %u: AOP did not acknowledge our channel\n", step);
		put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_DOWN);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	printf("slpi: %u: the mailbox to AOP is open\n", step);
	our_box = box;
	return true;
}

static bool
mailbox_send(const char *text)
{
	uint32_t words[QMP_MESSAGE / 4] = { 0 };
	bool sent = false;

	if (!leaving) {
		lck_mtx_lock(&hakios_aop_mailbox_lock);
	}
	if (our_box == 0 && (leaving || !mailbox_open())) {
		goto out;
	}
	strlcpy((char *)words, text, sizeof(words));
	printf("slpi: %u: about to tell AOP \"%s\"\n", step, text);
	snprintf(last_write, sizeof(last_write), "step %u sent AOP a message", step);
	if (rd(aoss.base + our_box) != 0) {
		printf("slpi: %u: our mailbox still holds a message of %u bytes: not sent\n", step, rd(aoss.base + our_box));
		goto out;
	}
	for (unsigned i = 0; i < QMP_MESSAGE / 4; i++) {
		wr(aoss.base + our_box + 4 + 4 * i, words[i]);
	}
	wr(aoss.base + our_box, QMP_MESSAGE);
	(void)rd(aoss.base + our_box);
	ring_aop();
	if (!mailbox_wait(our_box, 0, 1000)) {
		printf("slpi: %u: AOP did not take the message within a second; taken back\n", step);
		wr(aoss.base + our_box, 0);
		goto out;
	}
	printf("slpi: %u: AOP has taken it\n", step);
	sent = true;
out:
	if (!leaving) {
		lck_mtx_unlock(&hakios_aop_mailbox_lock);
	}
	return sent;
}

/* ---- step 1: survey SMEM partition 0 <-> 3 ------------------------------------------------------ */

static bool
step_survey(void)
{
	struct smp2p words;
	uint32_t size = 0;

	announce("read our partition with SLPI in shared memory, and its items");
	show_partition();
	if (dsp_words(&words)) {
		show_words("SLPI's item (481) is there: it has run since boot", &words);
	} else {
		printf("slpi: %u: SLPI's SMP2P item (481) is not there: it has not run since boot\n", step);
	}
	printf("slpi: %u: our SMP2P item (430): %s; GLINK descriptor (478): %s, ours (479): %s, theirs (480): %s\n",
	    step, smem_item(ITEM_SMP2P_OURS, &size) ? "there" : "not there",
	    smem_item(478, &size) ? "there" : "NOT THERE",
	    smem_item(479, &size) ? "there" : "NOT THERE",
	    smem_item(480, &size) ? "there" : "not there (SLPI makes it)");
	show_crash_reason();
	need(&ipcc);
	printf("slpi: %u: the doorbells say %#x\n", step, rd(ipcc.base + IPCC_RECEIVED));
	return smem_partition(SMEM_US, SMEM_SLPI, &size, &size) != 0;
}

/* ---- step 2: firmware (slpi.mdt + slpi.bXX) ----------------------------------------------------- */

static uint32_t slpi_memory, slpi_memory_size;
static uint32_t slpi_fastrpc_stream, slpi_fastrpc_iova;
static const char *slpi_firmware = "fw";
#define SLPI_MEMORY             slpi_memory
#define SLPI_MEMORY_SIZE        slpi_memory_size
#define PAS_SLPI                12              /* dt: qcom,ssc@5c00000 qcom,pas-id = <0x0c> */

static bool from_root;

static const uint8_t *
root_file(const char *name, uint64_t *size)
{
	char path[64];
	vfs_context_t context;
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data = NULL;
	int error, got = 0;

	if (rootvnode == NULLVP) {
		return NULL;
	}
	snprintf(path, sizeof(path), "/%s/%s", slpi_firmware, name);
	context = vfs_context_current();
	if ((error = vnode_lookup(path, 0, &vnode, context)) != 0) {
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	VATTR_WANTED(&attributes, va_type);
	if (vnode_getattr(vnode, &attributes, context) != 0 || attributes.va_type != VREG ||
	    attributes.va_data_size == 0 || attributes.va_data_size > 16 * 1024 * 1024) {
		vnode_put(vnode);
		return NULL;
	}
	data = kalloc_data(attributes.va_data_size, Z_WAITOK);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, IO_NODELOCKED,
	    kauth_cred_get(), &got, current_proc());
	vnode_put(vnode);
	if (error != 0 || got != 0) {
		kfree_data(data, attributes.va_data_size);
		return NULL;
	}
	*size = attributes.va_data_size;
	return data;
}

static const uint8_t *
image_file(const char *name, uint64_t *size, bool *owned)
{
	const uint8_t *data;

	*owned = false;
	data = hakios_image_file("fw", name, size, NULL);
	if (data != NULL) {
		return data;
	}
	data = root_file(name, size);
	if (data != NULL) {
		from_root = true;
		*owned = true;
		return data;
	}
	printf("slpi: %u: no fw/%s in the small image nor /%s/%s on the root\n", step, name, slpi_firmware, name);
	return NULL;
}

#include "mdt.h"
#define MAX_SEGMENTS            48

static struct {
	const uint8_t *header;
	uint64_t header_size;
	bool header_owned;
	struct {
		uint32_t at;
		uint32_t file_size, memory_size;
		const uint8_t *file;
		uint64_t owned_size;
	} segment[MAX_SEGMENTS];
	unsigned segments;
	uint32_t size;
} image;

static void
image_forget(void)
{
	if (image.header != NULL && image.header_owned) {
		void *data = (void *)(uintptr_t)image.header;

		kfree_data(data, image.header_size);
	}
	for (unsigned s = 0; s < image.segments; s++) {
		if (image.segment[s].file != NULL && image.segment[s].owned_size != 0) {
			void *data = (void *)(uintptr_t)image.segment[s].file;

			kfree_data(data, image.segment[s].owned_size);
		}
	}
	bzero(&image, sizeof(image));
	from_root = false;
}

static bool
step_firmware(void)
{
	struct elf_segment segment;
	const uint8_t *header;
	uint64_t size = 0, files = 0;
	uint32_t count, hashes = 0, lowest = ~0u, highest = 0;
	bool relocatable = false, header_whole;
	uint32_t raw_lowest = ~0u;

	announce("find SLPI's image and check it against slpi.mdt");
	image_forget();
	header = image_file("slpi.mdt", &size, &image.header_owned);
	if (header == NULL) {
		return false;
	}
	image.header = header;
	image.header_size = size;
	count = mdt_segment_count(header, size, MAX_SEGMENTS, PAGE_SIZE);
	if (count == 0) {
		printf("slpi: %u: slpi.mdt is not a valid MDT header (%llu bytes)\n", step, size);
		goto fail;
	}
	for (uint32_t i = 0; i < count; i++) {
		mdt_segment(header, i, &segment);
		if (mdt_loaded(&segment)) {
			relocatable |= (segment.flags & (1u << 27)) != 0;
			raw_lowest = segment.paddr < raw_lowest ? segment.paddr : raw_lowest;
		}
	}
	for (uint32_t i = 0; i < count; i++) {
		char name[16];

		mdt_segment(header, i, &segment);
		if (!mdt_loaded(&segment)) {
			continue;
		}
		if (relocatable && raw_lowest != ~0u) {
			segment.paddr = segment.paddr - raw_lowest + SLPI_MEMORY;
		}
		if (!mdt_within(&segment, SLPI_MEMORY, SLPI_MEMORY_SIZE)) {
			printf("slpi: %u: segment %u (%#x, %#x bytes) is outside SLPI's memory (%#x+%#x)\n",
			    step, i, segment.paddr, segment.memory_size, SLPI_MEMORY, SLPI_MEMORY_SIZE);
			goto fail;
		}
		for (uint32_t j = 0; j < image.segments; j++) {
			if (!mdt_apart(segment.paddr - SLPI_MEMORY, segment.memory_size,
			    image.segment[j].at, image.segment[j].memory_size)) {
				printf("slpi: %u: segment %u (%#x, %#x bytes) overlaps an earlier one\n",
				    step, i, segment.paddr, segment.memory_size);
				goto fail;
			}
		}
		image.segment[image.segments].at = segment.paddr - SLPI_MEMORY;
		image.segment[image.segments].file_size = segment.file_size;
		image.segment[image.segments].memory_size = segment.memory_size;
		image.segment[image.segments].file = NULL;
		image.segment[image.segments].owned_size = 0;
		if (segment.file_size != 0) {
			uint64_t file_size = 0;
			bool owned = false;

			snprintf(name, sizeof(name), "slpi.b%02u", i);
			image.segment[image.segments].file = image_file(name, &file_size, &owned);
			if (image.segment[image.segments].file == NULL) {
				goto fail;
			}
			image.segment[image.segments].owned_size = owned ? file_size : 0;
			if (file_size != segment.file_size) {
				printf("slpi: %u: fw/%s has %llu bytes, header says %u\n",
				    step, name, file_size, segment.file_size);
				image.segments++;
				goto fail;
			}
			files += file_size;
		}
		lowest = segment.paddr < lowest ? segment.paddr : lowest;
		highest = segment.paddr + segment.memory_size > highest ? segment.paddr + segment.memory_size : highest;
		image.segments++;
	}
	header_whole = mdt_header_whole(header, count, size, &hashes);
	if (!header_whole) {
		/* SM8350 split .mdt keeps p_offset=0x1000 for the hash segment while packing hashes right after phdrs. */
		uint32_t seen = 0;
		struct elf_segment hash_seg = { 0 };

		for (uint32_t i = 0; i < count; i++) {
			mdt_segment(header, i, &segment);
			if (MDT_HASH(segment.flags)) {
				hash_seg = segment;
				seen++;
			}
		}
		if (seen == 1 && hash_seg.file_size != 0 && hash_seg.offset == 0x1000 &&
		    MDT_ELF_HEADER + (uint64_t)MDT_SEGMENT * count + hash_seg.file_size == size) {
			hashes = hash_seg.file_size;
			header_whole = true;
		}
	}
	if (image.segments == 0 || lowest != SLPI_MEMORY || !header_whole) {
		printf("slpi: %u: invalid image: %u segments, lowest %#x, header %llu B, expected %u + %u hashes\n",
		    step, image.segments, lowest, size, 52 + 32 * count, hashes);
		goto fail;
	}
	image.size = ((highest + 0xfff) & ~0xfffu) - SLPI_MEMORY;
	printf("slpi: %u: the image is whole (%s): header %llu B (%u hashes), %u segments, %llu B files, %#x of %#x at %#x\n",
	    step, from_root ? "from root" : "from small image", size, hashes, image.segments, files,
	    image.size, SLPI_MEMORY_SIZE, SLPI_MEMORY);
	return true;
fail:
	image_forget();
	return false;
}

/* ---- step 3: AOP mailbox ------------------------------------------------------------------------ */

static bool
step_mailbox(void)
{
	bool open;

	announce("open the mailbox to AOP, unless it is open");
	lck_mtx_lock(&hakios_aop_mailbox_lock);
	open = mailbox_open();
	lck_mtx_unlock(&hakios_aop_mailbox_lock);
	return open;
}

/* ---- TrustZone PAS and shutdown ----------------------------------------------------------------- */

static LCK_MTX_DECLARE(dsp_lock, &slpi_lock_group);
static bool rails_asked;
static bool dsp_started;
static bool stopped_by_its_word;
static uint32_t our_item;
static bool smp2p_agreed, smp2p_restart_acks, smp2p_restart_acked;
static bool link_wanted, link_runs;

static int32_t
scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third, uint64_t *answer)
{
	int result;

	function |= SCM_64 | SCM_SIP;
	printf("slpi: %u: about to ask TrustZone %s: smc %#llx, args %#llx, %#llx, %#llx\n",
	    step, what, function, first, second, third);
	snprintf(last_write, sizeof(last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", step, function, first, second);
	result = hakios_scm_call(function, arguments, first, second, third, answer);
	if (result == SCM_GAVE_UP) {
		printf("slpi: %u: TrustZone keeps saying interrupted\n", step);
		return -1;
	}
	printf("slpi: %u: TrustZone returns %d, answer %#llx\n", step, result, *answer);
	return result;
}

static uint32_t
our_item_find(void)
{
	uint32_t size = 0, at = smem_item(ITEM_SMP2P_OURS, &size);

	return at != 0 && size >= sizeof(struct smp2p) ? at : 0;
}

static void
dsp_listen(const struct smp2p *theirs)
{
	struct smp2p ours;

	if (our_item == 0 || !smem_peek(our_item, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC) {
		return;
	}
	if (!smp2p_agreed) {
		uint32_t features = (ours.version >> 8) & (theirs->version >> 8);

		if ((theirs->version & 0xff) != (ours.version & 0xff)) {
			return;
		}
		if (features != ours.version >> 8) {
			smem_poke(our_item + SMP2P_AT_VERSION, features << 8 | (ours.version & 0xff));
		}
		smp2p_restart_acks = features & SMP2P_RESTART_ACKS;
		smp2p_agreed = true;
		printf("slpi: %u: SLPI and we agree on SMP2P: version %u, features %#x\n", step, ours.version & 0xff, features);
	}
	if (smp2p_restart_acks && ((theirs->flags & SMP2P_RESTART_DONE) != 0) != smp2p_restart_acked) {
		smp2p_restart_acked = !smp2p_restart_acked;
		printf("slpi: %u: SLPI flags say restarted (%#x): ack bit 1 = %u\n", step, theirs->flags, smp2p_restart_acked);
		smem_poke(our_item + SMP2P_AT_FLAGS,
		    (ours.flags & ~SMP2P_RESTART_ACK) | (smp2p_restart_acked ? SMP2P_RESTART_ACK : 0));
		hakios_barrier();
		wr(ipcc.base + IPCC_SEND, IPCC_DSPS << 16 | IPCC_SMP2P);
	}
}

static bool
dsp_ask_to_stop(uint32_t bound_ms)
{
	struct smp2p ours, theirs;
	uint32_t at = our_item_find(), state, value_at;
	uint64_t asked, now;
	int entry = -1;

	if (at == 0 || !smem_peek(at, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC ||
	    (ours.version & 0xff) != SMP2P_VERSION || (entry = smp2p_entry(&ours, OUR_ENTRY_STOP)) < 0) {
		printf("slpi: %u: no SMP2P item of ours to ask SLPI to stop\n", step);
		return false;
	}
	if (!dsp_words(&theirs) || smp2p_entry(&theirs, "slave-kernel") < 0) {
		printf("slpi: %u: SLPI item has no slave-kernel entry\n", step);
		return false;
	}
	state = dsp_state(&theirs);
	if (state & DSP_STOP_ACK) {
		return true;
	}
	if (!(state & DSP_READY) || (state & DSP_FATAL)) {
		printf("slpi: %u: SLPI slave-kernel is %#x, not ready\n", step, state);
		return false;
	}
	value_at = at + SMP2P_AT_VALUE((uint32_t)entry);
	smem_poke(value_at, ours.entry[entry].value | DSP_STOP);
	hakios_barrier();
	need(&ipcc);
	wr(ipcc.base + IPCC_SEND, IPCC_DSPS << 16 | IPCC_SMP2P);
	asked = now_us();
	while ((now = now_us()) - asked < bound_ms * 1000ull) {
		if (dsp_words(&theirs) && (dsp_state(&theirs) & DSP_STOP_ACK)) {
			smem_poke(value_at, ours.entry[entry].value & ~DSP_STOP);
			hakios_barrier();
			wr(ipcc.base + IPCC_SEND, IPCC_DSPS << 16 | IPCC_SMP2P);
			printf("slpi: %u: SLPI acknowledged stop after %llu ms\n", step, (now - asked) / 1000);
			return true;
		}
		sleep_us(500);
	}
	smem_poke(value_at, ours.entry[entry].value & ~DSP_STOP);
	hakios_barrier();
	printf("slpi: %u: SLPI did not acknowledge stop within %u ms\n", step, bound_ms);
	return false;
}

#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

#include "cmd_db.h"
#include "rpmh.h"

static vm_offset_t slpi_cmd_db, slpi_rsc;
static uint32_t slpi_vdd_at, slpi_vddio_at;

static bool
sensor_rail_on(const char *name, uint32_t mv, uint32_t *asked)
{
	const struct hakios_board *board = hakios_board();
	const struct cmd_db_header *db;
	uint32_t base;
	const char *problem;

	if (board == NULL || board->rpmh.cmd_db == 0 || board->rpmh.cmd_db_size == 0 || board->rpmh.rsc == 0) {
		tell("slpi: sensor rail %s: RPMh or cmd_db missing\n", name);
		return false;
	}
	if (slpi_cmd_db == 0) {
		slpi_cmd_db = ml_io_map_unmappable(board->rpmh.cmd_db, board->rpmh.cmd_db_size, VM_WIMG_WCOMB);
	}
	if (slpi_rsc == 0) {
		slpi_rsc = ml_io_map(board->rpmh.rsc, 0x10000);
	}
	db = (const struct cmd_db_header *)slpi_cmd_db;
	if (!hakios_cmd_db_valid(db) || slpi_rsc == 0) {
		tell("slpi: sensor rail %s: invalid cmd_db or unmapped RSC\n", name);
		return false;
	}
	base = hakios_cmd_db_address(db, board->rpmh.cmd_db_size, name);
	if (base == 0 || ((base >> 16) & 0xf) != 4) {
		tell("slpi: sensor rail %s: no VRM resource (address %#x)\n", name, base);
		return false;
	}
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { mv, 1, VRM_MODE_LDO_HPM };

	problem = hakios_rpmh_send_shared(slpi_rsc, board->rpmh.tcs_offset, address, data, 3, leaving);
	if (problem == NULL) {
		*asked = base;
	}
	tell("slpi: sensor rail %s at %#x: %u mV (%s)\n", name, base, mv, problem != NULL ? problem : "on");
	return problem == NULL;
}

static void
sensor_rail_off(const char *name, uint32_t *asked)
{
	const struct hakios_board *board = hakios_board();
	uint32_t address, off = 0;

	if (*asked == 0 || slpi_rsc == 0 || board == NULL) {
		return;
	}
	address = *asked + VRM_ENABLE;
	*asked = 0;
	(void)hakios_rpmh_send_shared(slpi_rsc, board->rpmh.tcs_offset, &address, &off, 1, leaving);
	tell("slpi: sensor rail %s: off\n", name);
}

static void
sensor_rails_on(void)
{
	const struct hakios_board *board = hakios_board();

	if (board == NULL) {
		return;
	}
	bool has_vdd = (board->slpi.vdd_supply != NULL && board->slpi.vdd_mv != 0);
	bool has_vddio = (board->slpi.vddio_supply != NULL && board->slpi.vddio_mv != 0);

	if (has_vdd && slpi_vdd_at == 0) {
		(void)sensor_rail_on(board->slpi.vdd_supply, board->slpi.vdd_mv, &slpi_vdd_at);
	}
	if (has_vdd && has_vddio) {
		sleep_ms(10);
	}
	if (has_vddio && slpi_vddio_at == 0) {
		(void)sensor_rail_on(board->slpi.vddio_supply, board->slpi.vddio_mv, &slpi_vddio_at);
	}
}

static void
sensor_rails_off(void)
{
	const struct hakios_board *board = hakios_board();

	if (board == NULL) {
		return;
	}
	if (board->slpi.vddio_supply != NULL) {
		sensor_rail_off(board->slpi.vddio_supply, &slpi_vddio_at);
	}
	if (board->slpi.vdd_supply != NULL) {
		sensor_rail_off(board->slpi.vdd_supply, &slpi_vdd_at);
	}
}

static void link_stop(void);

static bool
dsp_shutdown(const char *why)
{
	uint64_t answer = ~0ull;
	int32_t result;

	printf("slpi: %u: %s: asking SLPI to stop, then TrustZone to shut it down\n", step, why);
	if (!leaving) {
		link_stop();
	}
	stopped_by_its_word = dsp_ask_to_stop(leaving ? 1000 : 2000);
	result = scm("to shut SLPI down", SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_SLPI, 0, 0, &answer);
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TrustZone did not shut SLPI down: %d, answer %#llx\n", step, result, answer);
		return false;
	}
	printf("slpi: %u: SLPI is shut down\n", step);
	need(&ipcc);
	wr(ipcc.base + IPCC_DISABLE, IPCC_DSPS << 16 | IPCC_SMP2P);
	wr(ipcc.base + IPCC_DISABLE, IPCC_DSPS << 16 | IPCC_GLINK);
	doorbells();
	dsp_started = false;
	mailbox_send("{class: image, res: load_state, name: slpi, val: off}");
	if (rails_asked) {
		hakios_lpass_rails_vote(rsc_phys, false, leaving);
		rails_asked = false;
	}
	sensor_rails_off();
	return true;
}

/* ---- step 4: TrustZone init_image + mem_setup --------------------------------------------------- */

static bool
step_header(void)
{
	struct smp2p words;
	vm_offset_t page = 0;
	uint64_t answer = ~0ull;
	int32_t result;

	if (image.segments == 0) {
		return false;
	}
	if (dsp_words(&words)) {
		show_words("SLPI left words in SMEM", &words);
		announce("shut down an SLPI that may still be running");
		if (!dsp_shutdown("it may be running")) {
			return false;
		}
		if (!stopped_by_its_word && !option("slpi_again")) {
			printf("slpi: %u: not restarting SLPI after unacknowledged stop (slpi_again=1 to override)\n", step);
			return false;
		}
	}
	announce("hand slpi.mdt to TrustZone (PAS 12)");
	if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	memcpy((void *)page, image.header, image.header_size);
	hakios_cache_flush(page, page + PAGE_SIZE);
	hakios_barrier();
	result = scm("to take SLPI's header", SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_SLPI, kvtophys(page), 0, &answer);
	kmem_free(kernel_map, page, PAGE_SIZE);
	if (result != 0 || answer != 0) {
		tell("slpi: %u: TRUSTZONE REFUSED slpi.mdt: %d, answer %#llx\n", step, result, answer);
		return false;
	}
	announce("tell TrustZone where SLPI's image will be");
	result = scm("where SLPI's image will be", SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_SLPI, SLPI_MEMORY, image.size, &answer);
	if (result != 0 || answer != 0) {
		tell("slpi: %u: TRUSTZONE REFUSED mem_setup(%#x, %#x): %d, answer %#llx\n", step, SLPI_MEMORY, image.size, result, answer);
		return false;
	}
	printf("slpi: %u: TrustZone accepted %#x bytes at %#x\n", step, image.size, SLPI_MEMORY);
	return true;
}

/* ---- step 5: copy segments into SLPI memory ----------------------------------------------------- */

static bool image_written;

static uint64_t
segment_word(unsigned s, uint32_t at)
{
	uint64_t word = 0;

	for (unsigned b = 0; b < 8 && at + b < image.segment[s].file_size; b++) {
		word |= (uint64_t)image.segment[s].file[at + b] << (8 * b);
	}
	return word;
}

static bool
step_image(void)
{
	volatile uint64_t *dsp_memory;
	uint64_t written = 0, cleared = 0, wrong = 0;

	if (image.segments == 0) {
		return false;
	}
	announce("load SLPI's segments into its reserved memory and verify readback");
	dsp_memory = (volatile uint64_t *)ml_io_map_unmappable(SLPI_MEMORY, SLPI_MEMORY_SIZE, VM_WIMG_WCOMB);
	snprintf(last_write, sizeof(last_write), "step %u wrote SLPI image at %#x", step, SLPI_MEMORY);
	for (unsigned s = 0; s < image.segments; s++) {
		if ((image.segment[s].at | image.segment[s].memory_size) & 7) {
			volatile uint8_t *to8 = (volatile uint8_t *)dsp_memory + image.segment[s].at;

			for (uint32_t i = 0; i < image.segment[s].file_size; i++) {
				to8[i] = image.segment[s].file[i];
			}
			for (uint32_t i = image.segment[s].file_size; i < image.segment[s].memory_size; i++) {
				to8[i] = 0;
			}
		} else {
			volatile uint64_t *to = dsp_memory + image.segment[s].at / 8;

			for (uint32_t i = 0; i < image.segment[s].memory_size; i += 8) {
				to[i / 8] = segment_word(s, i);
			}
		}
		written += image.segment[s].file_size;
		cleared += image.segment[s].memory_size - image.segment[s].file_size;
	}
	hakios_barrier();
	for (unsigned s = 0; s < image.segments; s++) {
		if ((image.segment[s].at | image.segment[s].memory_size) & 7) {
			volatile uint8_t *from8 = (volatile uint8_t *)dsp_memory + image.segment[s].at;

			for (uint32_t i = 0; i < image.segment[s].file_size; i++) {
				wrong += from8[i] != image.segment[s].file[i];
			}
			for (uint32_t i = image.segment[s].file_size; i < image.segment[s].memory_size; i++) {
				wrong += from8[i] != 0;
			}
		} else {
			volatile uint64_t *from = dsp_memory + image.segment[s].at / 8;

			for (uint32_t i = 0; i < image.segment[s].memory_size; i += 8) {
				wrong += from[i / 8] != segment_word(s, i);
			}
		}
	}
	if (wrong != 0) {
		tell("slpi: %u: image readback mismatch: %llu entries differ\n", step, wrong);
	}
	tell("slpi: %u: loaded %u segments (%llu B written, %llu B cleared, %llu mismatch)\n",
	    step, image.segments, written, cleared, wrong);
	hakios_barrier();
	ml_io_unmap((vm_offset_t)dsp_memory, SLPI_MEMORY_SIZE);
	image_written = wrong == 0;
	image_forget();
	return image_written;
}

/* ---- step 6: our SMP2P item (430) --------------------------------------------------------------- */

#define LOCK_OWNER              0x000
#define LOCK_US                 1u

static bool
smem_item_make(uint32_t partition, uint32_t item, uint32_t raw_size)
{
	struct smem_partition header;
	struct smem_entry entry;
	const uint32_t item_size = (raw_size + 7u) & ~7u, need_bytes = sizeof(entry) + item_size;
	uint32_t owner = ~0u, at;
	bool made = false;

	lck_mtx_lock(&hakios_smem_alloc_lock);
	need(&smem_lock);
	for (uint32_t ms = 0; ms <= 1000; ms++) {
		wr(smem_lock.base + LOCK_OWNER, LOCK_US);
		owner = rd(smem_lock.base + LOCK_OWNER);
		if (owner == LOCK_US) {
			break;
		}
		sleep_ms(1);
	}
	if (owner != LOCK_US) {
		printf("slpi: %u: SMEM hardware lock held by %u\n", step, owner);
		lck_mtx_unlock(&hakios_smem_alloc_lock);
		return false;
	}
	if (!smem_peek(partition, &header, sizeof(header)) || header.free_uncached > header.free_cached ||
	    header.free_cached > header.size) {
		goto out;
	}
	for (at = sizeof(header); at < header.free_uncached;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY ||
		    entry.size > header.size) {
			break;
		}
		if (entry.item == item) {
			made = true;
			goto out;
		}
		at += sizeof(entry) + entry.padding_header + entry.size;
	}
	if (at != header.free_uncached || at + need_bytes > header.free_cached) {
		printf("slpi: %u: cannot append item %u at +%#x (mark %#x, cached %#x)\n",
		    step, item, at, header.free_uncached, header.free_cached);
		goto out;
	}
	smem_poke(partition + at, SMEM_CANARY | item << 16);
	smem_poke(partition + at + 4, item_size);
	smem_poke(partition + at + 8, item_size - raw_size);
	smem_poke(partition + at + 12, 0);
	hakios_barrier();
	smem_poke(partition + __offsetof(struct smem_partition, free_uncached), at + need_bytes);
	hakios_barrier();
	made = true;
out:
	wr(smem_lock.base + LOCK_OWNER, 0);
	lck_mtx_unlock(&hakios_smem_alloc_lock);
	return made;
}

/* ---- Oplus SMEM_SENSOR (item 130) devinfo for SLPI ---------------------------------------------- */

#define ITEM_OPLUS_SENSOR        130u
#define OPLUS_SENSOR_REG_NUM     10
#define OPLUS_SENSOR_PARAM_NUM   25
#define OPLUS_SENSOR_FEAT_NUM    10
#define OPLUS_SENSOR_SRC_NEW     3
#define OPLUS_SENSOR_SRC_OLD     2
#define OPLUS_SENSOR_NUM         11
#define OPLUS_ALGO_PARAM_NUM     15
#define OPLUS_ALGO_FEAT_NUM      5
#define OPLUS_ALGO_NUM           8
#define OPLUS_DEFAULT_CFG        0xffu

enum {
	OPLUS_SID_ACCEL      = 0,
	OPLUS_SID_GYRO       = 1,
	OPLUS_SID_MAG        = 2,
	OPLUS_SID_LIGHT      = 3,
	OPLUS_SID_PROXIMITY  = 4,
	OPLUS_SID_SAR        = 5,
	OPLUS_SID_CCT        = 6,
	OPLUS_SID_CCT_REAR   = 7,
	OPLUS_SID_BAROMETER  = 8,
	OPLUS_SID_SARS       = 9,
	OPLUS_SID_LIGHT_REAR = 10,
};

enum {
	OPLUS_AID_PICKUP_DETECT = 0,
	OPLUS_AID_LUX_AOD       = 1,
	OPLUS_AID_TP_GESTURE    = 2,
	OPLUS_AID_FP_DISPLAY    = 3,
	OPLUS_AID_FREE_FALL     = 4,
	OPLUS_AID_CAM_PROTECT   = 5,
	OPLUS_AID_MAG_FUSION    = 6,
	OPLUS_AID_MEASUREMENT   = 7,
};

struct oplus_sensor_feature {
	int32_t reg[OPLUS_SENSOR_REG_NUM];
	int32_t parameter[OPLUS_SENSOR_PARAM_NUM];
	int32_t feature[OPLUS_SENSOR_FEAT_NUM];
};

struct oplus_sensor_hw {
	uint8_t sensor_name;
	uint8_t bus_number;
	uint8_t direction;
	uint8_t irq_number;
	struct oplus_sensor_feature feature;
};

struct oplus_sensor_vector {
	int32_t sensor_id;
	struct oplus_sensor_hw hw[OPLUS_SENSOR_SRC_NEW];
};

struct oplus_sensor_vector_old {
	int32_t sensor_id;
	struct oplus_sensor_hw hw[OPLUS_SENSOR_SRC_OLD];
};

struct oplus_sensor_algorithm {
	int32_t sensor_id;
	int32_t parameter[OPLUS_ALGO_PARAM_NUM];
	int32_t feature[OPLUS_ALGO_FEAT_NUM];
};

struct oplus_sensor_info {
	int32_t magic_num;
	struct oplus_sensor_vector s_vector[OPLUS_SENSOR_NUM];
	struct oplus_sensor_algorithm a_vector[OPLUS_ALGO_NUM];
};

struct oplus_sensor_info_old {
	int32_t magic_num;
	struct oplus_sensor_vector_old s_vector[OPLUS_SENSOR_NUM];
	struct oplus_sensor_algorithm a_vector[OPLUS_ALGO_NUM];
};

_Static_assert(sizeof(struct oplus_sensor_info) == 6792, "oplus_sensor_info layout mismatch");
_Static_assert(sizeof(struct oplus_sensor_info_old) == 4768, "oplus_sensor_info_old layout mismatch");

struct smem_legacy_entry {
	uint32_t allocated;
	uint32_t offset;
	uint32_t size;
	uint32_t aux_base;
};

#define SMEM_LEGACY_FREE_OFFSET  0xc4u
#define SMEM_LEGACY_AVAILABLE    0xc8u
#define SMEM_LEGACY_TOC_OFFSET   0xd0u
#define SMEM_LEGACY_ITEM_COUNT   512u

static struct oplus_sensor_hw *
oplus_hw_slot(void *base, bool old_layout, int32_t sid, unsigned idx)
{
	if (old_layout) {
		struct oplus_sensor_info_old *info = base;

		info->s_vector[sid].sensor_id = sid;
		return &info->s_vector[sid].hw[idx];
	} else {
		struct oplus_sensor_info *info = base;

		info->s_vector[sid].sensor_id = sid;
		return &info->s_vector[sid].hw[idx];
	}
}

static struct oplus_sensor_algorithm *
oplus_algo_slot(void *base, bool old_layout, int32_t aid)
{
	struct oplus_sensor_algorithm *algo;

	if (old_layout) {
		algo = &((struct oplus_sensor_info_old *)base)->a_vector[aid];
	} else {
		algo = &((struct oplus_sensor_info *)base)->a_vector[aid];
	}
	algo->sensor_id = aid;
	return algo;
}

static void
oplus_fill_lemonadep_sensors(void *base, bool old_layout)
{
	static const int32_t mag0_param[18] = {
		10000, 0, 0, 0, 0, 0, 0, 0, 10000, 0, 0, 0, 0, 0, 0, 0, 10000, 0,
	};
	static const int32_t mag1_param[18] = {
		0x26af, 0, 0x4a8, 0, 0x2c6, 1, 0x203, 0, 0x2878, 0, 4, 1, 0x10d, 0, 0x5d0, 1, 0x2ca6, 0,
	};
	static const int32_t sar0_param[18] = {
		0x24, 0x47, 0x27, 0x14, 0x28, 0x3d, 0x29, 0x37, 0x2a, 0x1f, 0x40, 0x0b, 0x41, 0x0b, 0x45, 0x23, 0x11, 0x27,
	};
	static const int32_t sars0_param[18] = {
		0x24, 0x47, 0x27, 0x14, 0x28, 0x1f, 0x29, 0x37, 0x2a, 0x3d, 0x40, 0x0b, 0x41, 0x0b, 0x45, 0x23, 0x11, 0x27,
	};
	struct oplus_sensor_hw *hw;
	struct oplus_sensor_algorithm *algo;

	/* gsensor@0 (BMI260) and gsensor@1 (ICM4X6XX) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_ACCEL, 0);
	hw->sensor_name = 0x08;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = 4;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	hw->feature.feature[0] = 0;

	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_ACCEL, 1);
	hw->sensor_name = 0x20;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = 0;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	hw->feature.feature[0] = 0;

	/* msensor@0 (AKM09918) and msensor@1 (MMC5603) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_MAG, 0);
	hw->sensor_name = 0x01;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = 1;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	memcpy(hw->feature.parameter, mag0_param, sizeof(mag0_param));

	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_MAG, 1);
	hw->sensor_name = 0x02;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = 1;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	memcpy(hw->feature.parameter, mag1_param, sizeof(mag1_param));

	/* lsensor@0 (ambient light) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_LIGHT, 0);
	hw->sensor_name = 0x08;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = OPLUS_DEFAULT_CFG;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	hw->feature.feature[0] = 1;
	hw->feature.feature[1] = 0;
	hw->feature.feature[2] = 0;
	hw->feature.feature[3] = 1000;
	hw->feature.feature[4] = 0;
	hw->feature.feature[5] = 10;
	hw->feature.feature[6] = 1057;
	hw->feature.parameter[6] = 1001;

	/* psensor@0 (proximity, bus 5, irq 89) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_PROXIMITY, 0);
	hw->sensor_name = 0x01;
	hw->bus_number = 5;
	hw->direction = OPLUS_DEFAULT_CFG;
	hw->irq_number = 0x59;
	hw->feature.feature[0] = 1;
	hw->feature.feature[1] = 0xa28;
	hw->feature.feature[2] = 0;
	hw->feature.reg[0] = 4;
	hw->feature.reg[1] = 0x01;
	hw->feature.reg[2] = 0x31;
	hw->feature.reg[3] = 0x03;
	hw->feature.reg[4] = 0x60;

	/* ssensor@0 (SAR) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_SAR, 0);
	hw->sensor_name = 0x01;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = OPLUS_DEFAULT_CFG;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	memcpy(hw->feature.parameter, sar0_param, sizeof(sar0_param));

	/* cctrsensor@0 (rear CCT/RGB/flicker) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_CCT_REAR, 0);
	hw->sensor_name = 0x01;
	hw->bus_number = 1;
	hw->direction = OPLUS_DEFAULT_CFG;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	hw->feature.feature[0] = 1;
	hw->feature.feature[1] = 7;
	hw->feature.feature[2] = 0;
	hw->feature.feature[3] = 25;
	hw->feature.feature[4] = 2;
	hw->feature.parameter[0] = 1;

	/* bsensor@0 and bsensor@1 (barometer) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_BAROMETER, 0);
	hw->sensor_name = 0x01;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = OPLUS_DEFAULT_CFG;
	hw->irq_number = OPLUS_DEFAULT_CFG;

	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_BAROMETER, 1);
	hw->sensor_name = 0x02;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = OPLUS_DEFAULT_CFG;
	hw->irq_number = OPLUS_DEFAULT_CFG;

	/* sdsensor@0 (downward SAR) */
	hw = oplus_hw_slot(base, old_layout, OPLUS_SID_SARS, 0);
	hw->sensor_name = 0x01;
	hw->bus_number = OPLUS_DEFAULT_CFG;
	hw->direction = OPLUS_DEFAULT_CFG;
	hw->irq_number = OPLUS_DEFAULT_CFG;
	memcpy(hw->feature.parameter, sars0_param, sizeof(sars0_param));

	/* Virtual algorithms */
	algo = oplus_algo_slot(base, old_layout, OPLUS_AID_PICKUP_DETECT);
	algo->feature[0] = 1;
	algo->parameter[0] = 0;

	algo = oplus_algo_slot(base, old_layout, OPLUS_AID_LUX_AOD);
	algo->parameter[0] = 12;
	algo->parameter[1] = 50;
	algo->parameter[2] = 0;

	algo = oplus_algo_slot(base, old_layout, OPLUS_AID_FP_DISPLAY);
	algo->parameter[0] = 0;

	(void)oplus_algo_slot(base, old_layout, OPLUS_AID_FREE_FALL);
}

static bool
smem_legacy_alloc_item(uint32_t item, uint32_t raw_size, uint32_t *offset_out, uint32_t *size_out, bool *existed_out)
{
	struct smem_legacy_entry entry;
	uint32_t toc_at, owner = ~0u, free_off = 0, avail = 0, aligned;
	bool ok = false;

	if (item >= SMEM_LEGACY_ITEM_COUNT) {
		return false;
	}
	toc_at = SMEM_LEGACY_TOC_OFFSET + item * (uint32_t)sizeof(entry);
	aligned = (raw_size + 7u) & ~7u;

	lck_mtx_lock(&hakios_smem_alloc_lock);
	need(&smem_lock);
	for (uint32_t ms = 0; ms <= 1000; ms++) {
		wr(smem_lock.base + LOCK_OWNER, LOCK_US);
		owner = rd(smem_lock.base + LOCK_OWNER);
		if (owner == LOCK_US) {
			break;
		}
		sleep_ms(1);
	}
	if (owner != LOCK_US) {
		printf("slpi: %u: SMEM hardware lock held by %u\n", step, owner);
		lck_mtx_unlock(&hakios_smem_alloc_lock);
		return false;
	}
	if (!smem_peek(toc_at, &entry, sizeof(entry))) {
		goto out;
	}
	if (entry.allocated != 0) {
		if (entry.offset > SMEM_SIZE || entry.size > SMEM_SIZE - entry.offset) {
			goto out;
		}
		*offset_out = entry.offset;
		*size_out = entry.size;
		*existed_out = true;
		ok = true;
		goto out;
	}
	if (!smem_peek(SMEM_LEGACY_FREE_OFFSET, &free_off, sizeof(free_off)) ||
	    !smem_peek(SMEM_LEGACY_AVAILABLE, &avail, sizeof(avail))) {
		goto out;
	}
	if (aligned > avail || free_off > SMEM_SIZE || aligned > SMEM_SIZE - free_off) {
		goto out;
	}
	smem_poke(toc_at + 4, free_off);
	smem_poke(toc_at + 8, aligned);
	smem_poke(toc_at + 12, 0);
	hakios_barrier();
	smem_poke(toc_at + 0, 1);
	smem_poke(SMEM_LEGACY_FREE_OFFSET, free_off + aligned);
	smem_poke(SMEM_LEGACY_AVAILABLE, avail - aligned);
	hakios_barrier();
	*offset_out = free_off;
	*size_out = aligned;
	*existed_out = false;
	ok = true;
out:
	wr(smem_lock.base + LOCK_OWNER, 0);
	lck_mtx_unlock(&hakios_smem_alloc_lock);
	return ok;
}

static bool
oplus_sensor_devinfo_publish(void)
{
	struct hakios_smem area = smem_area();
	struct smem_item found;
	uint32_t cacheline = 0, part_size = 0, global_part;
	uint32_t at = 0, item_bytes = 0, write_bytes = 0;
	bool existed = false, old_layout = false;
	const char *where = "global";
	uint8_t *buf = NULL;
	uint8_t acc_name = 0, mag_name = 0, als_name = 0, ps_bus = 0;

	global_part = smem_partition(SMEM_GLOBAL, SMEM_GLOBAL, &cacheline, &part_size);
	if (global_part != 0) {
		if (hakios_smem_items_of(&area, global_part, cacheline, &found, 1, ITEM_OPLUS_SENSOR) != 0) {
			existed = true;
			at = found.offset;
			item_bytes = found.size;
		} else {
			if (!smem_item_make(global_part, ITEM_OPLUS_SENSOR, sizeof(struct oplus_sensor_info))) {
				tell("slpi: SMEM_SENSOR (130): failed to allocate in global partition\n");
				return false;
			}
			if (hakios_smem_items_of(&area, global_part, cacheline, &found, 1, ITEM_OPLUS_SENSOR) == 0) {
				tell("slpi: SMEM_SENSOR (130): missing after global partition allocation\n");
				return false;
			}
			at = found.offset;
			item_bytes = found.size;
		}
	} else {
		where = "legacy";
		if (!smem_legacy_alloc_item(ITEM_OPLUS_SENSOR, sizeof(struct oplus_sensor_info),
		    &at, &item_bytes, &existed)) {
			tell("slpi: SMEM_SENSOR (130): failed to locate or allocate in legacy SMEM\n");
			return false;
		}
	}

	if (item_bytes == sizeof(struct oplus_sensor_info)) {
		old_layout = false;
		write_bytes = sizeof(struct oplus_sensor_info);
	} else if (item_bytes == sizeof(struct oplus_sensor_info_old)) {
		old_layout = true;
		write_bytes = sizeof(struct oplus_sensor_info_old);
	} else {
		tell("slpi: SMEM_SENSOR (130): unexpected size %u B at %#lx, skipping\n",
		    item_bytes, SMEM_PHYS + at);
		return false;
	}

	buf = kalloc_data(write_bytes, Z_WAITOK | Z_ZERO);
	if (buf == NULL) {
		tell("slpi: SMEM_SENSOR (130): out of memory allocating %u B\n", write_bytes);
		return false;
	}
	oplus_fill_lemonadep_sensors(buf, old_layout);
	for (uint32_t off = 0; off < write_bytes; off += 4) {
		uint32_t word;

		memcpy(&word, buf + off, sizeof(word));
		smem_poke(at + off, word);
	}
	hakios_barrier();
	kfree_data(buf, write_bytes);

	if (old_layout) {
		smem_peek(at + __offsetof(struct oplus_sensor_info_old, s_vector[OPLUS_SID_ACCEL].hw[1].sensor_name),
		    &acc_name, sizeof(acc_name));
		smem_peek(at + __offsetof(struct oplus_sensor_info_old, s_vector[OPLUS_SID_MAG].hw[1].sensor_name),
		    &mag_name, sizeof(mag_name));
		smem_peek(at + __offsetof(struct oplus_sensor_info_old, s_vector[OPLUS_SID_LIGHT].hw[0].sensor_name),
		    &als_name, sizeof(als_name));
		smem_peek(at + __offsetof(struct oplus_sensor_info_old, s_vector[OPLUS_SID_PROXIMITY].hw[0].bus_number),
		    &ps_bus, sizeof(ps_bus));
	} else {
		smem_peek(at + __offsetof(struct oplus_sensor_info, s_vector[OPLUS_SID_ACCEL].hw[1].sensor_name),
		    &acc_name, sizeof(acc_name));
		smem_peek(at + __offsetof(struct oplus_sensor_info, s_vector[OPLUS_SID_MAG].hw[1].sensor_name),
		    &mag_name, sizeof(mag_name));
		smem_peek(at + __offsetof(struct oplus_sensor_info, s_vector[OPLUS_SID_LIGHT].hw[0].sensor_name),
		    &als_name, sizeof(als_name));
		smem_peek(at + __offsetof(struct oplus_sensor_info, s_vector[OPLUS_SID_PROXIMITY].hw[0].bus_number),
		    &ps_bus, sizeof(ps_bus));
	}
	tell("slpi: SMEM_SENSOR (130): %s %u B (%s) at %#lx (verify acc=%#x mag=%#x als=%#x ps_bus=%u)\n",
	    existed ? "updated" : "allocated", write_bytes, where, SMEM_PHYS + at,
	    acc_name, mag_name, als_name, ps_bus);
	return true;
}

static void glink_reset(void);

static bool
step_our_item(void)
{
	struct smem_partition header;
	struct smp2p ours;
	uint32_t cacheline = 0, size = 0, partition, name[4] = { 0 };

	announce("prepare SMP2P item 430 in partition (0, 3)");
	partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		return false;
	}
	our_item = our_item_find();
	if (our_item == 0) {
		if (!smem_item_make(partition, ITEM_SMP2P_OURS, sizeof(struct smp2p))) {
			return false;
		}
		our_item = our_item_find();
		if (our_item == 0) {
			printf("slpi: %u: item %u missing after creation\n", step, ITEM_SMP2P_OURS);
			return false;
		}
	}
	for (uint32_t at = 0; at < sizeof(ours); at += 4) {
		smem_poke(our_item + at, 0);
	}
	hakios_barrier();
	smem_poke(our_item, SMP2P_MAGIC);
	smem_poke(our_item + SMP2P_AT_PROCESSORS, SMEM_US | SMEM_SLPI << 16);
	strlcpy((char *)name, OUR_ENTRY_STOP, sizeof(name));
	for (uint32_t word = 0; word < 4; word++) {
		smem_poke(our_item + SMP2P_AT_NAME(0) + 4 * word, name[word]);
	}
	smem_poke(our_item + SMP2P_AT_COUNTS, 16 | 1u << 16);
	smem_poke(our_item + SMP2P_AT_VERSION, SMP2P_RESTART_ACKS << 8);
	hakios_barrier();
	smem_poke(our_item + SMP2P_AT_VERSION, SMP2P_RESTART_ACKS << 8 | SMP2P_VERSION);
	hakios_barrier();
	smp2p_agreed = smp2p_restart_acks = smp2p_restart_acked = false;
	need(&ipcc);
	wr(ipcc.base + IPCC_SEND, IPCC_DSPS << 16 | IPCC_SMP2P);
	if (!smem_peek(our_item, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC || smp2p_entry(&ours, OUR_ENTRY_STOP) < 0) {
		return false;
	}
	show_words("our item (430) reads back", &ours);
	if (hakios_board()->slpi.oplus_sensor_devinfo) {
		(void)oplus_sensor_devinfo_publish();
	}
	glink_reset();
	return true;
}

/* ---- step 7: authenticate and release SLPI from reset ------------------------------------------- */

static bool
step_start(void)
{
	struct smp2p words, last;
	uint64_t answer = ~0ull, started, now, ready_at = 0, limit;
	uint32_t state = 0, rang, wait_seconds = 10;
	int32_t result;
	bool have, spoke = false, handed_over = false;

	if (!image_written) {
		return false;
	}
	PE_parse_boot_argn("slpi_wait", &wait_seconds, sizeof(wait_seconds));
	bzero(&last, sizeof(last));
	have = dsp_words(&last);
	announce("enable SLPI doorbells, vote shared LPASS rails, signal AOP slpi on, and call PAS auth_and_reset(12)");
	need(&ipcc);
	for (unsigned i = 0; i < 8 && (rang = rd(ipcc.base + IPCC_RECEIVED)) != IPCC_NOBODY && rang >> 16 == IPCC_DSPS; i++) {
		put(&ipcc, "heard", IPCC_CLEAR, rang);
	}
	put(&ipcc, "listened for", IPCC_ENABLE, IPCC_DSPS << 16 | IPCC_SMP2P);
	put(&ipcc, "listened for", IPCC_ENABLE, IPCC_DSPS << 16 | IPCC_GLINK);
	bzero(&doorbell, sizeof(doorbell));
	lck_mtx_lock(&dsp_lock);
	sensor_rails_on();
	if (!hakios_lpass_rails_vote(rsc_phys, true, false)) {
		sensor_rails_off();
		lck_mtx_unlock(&dsp_lock);
		tell("slpi: %u: failed to vote shared lcx/lmx rails\n", step);
		return false;
	}
	rails_asked = true;
	if (!mailbox_send("{class: image, res: load_state, name: slpi, val: on}")) {
		hakios_lpass_rails_vote(rsc_phys, false, false);
		rails_asked = false;
		sensor_rails_off();
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	result = scm("to authenticate and start SLPI", SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_SLPI, 0, 0, &answer);
	doorbell.since = started = now_us();
	image_written = false;
	if (result != 0 || answer != 0) {
		tell("slpi: %u: TRUSTZONE DID NOT START SLPI: %d, answer %#llx\n", step, result, answer);
		mailbox_send("{class: image, res: load_state, name: slpi, val: off}");
		hakios_lpass_rails_vote(rsc_phys, false, false);
		rails_asked = false;
		sensor_rails_off();
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	dsp_started = true;
	lck_mtx_unlock(&dsp_lock);
	limit = started + wait_seconds * 1000000ull;
	for (;;) {
		now = now_us();
		if (now >= limit || !dsp_started) {
			break;
		}
		doorbells();
		spoke = spoke || doorbell.glink + doorbell.smp2p != 0;
		if (dsp_words(&words) && (!have || memcmp(&words, &last, sizeof(words)) != 0)) {
			char when[64];

			snprintf(when, sizeof(when), "+%llu.%03llu ms: SLPI item %s",
			    (now - started) / 1000, (now - started) % 1000, have ? "changes" : "APPEARS");
			show_words(when, &words);
			last = words;
			have = spoke = true;
			dsp_listen(&words);
			state = dsp_state(&words);
			if ((state & DSP_READY) && ready_at == 0) {
				ready_at = now;
				limit = now + 3000000ull;
				tell("slpi: %u: SLPI says UP (slave-kernel=%#x) %llu ms after start\n",
				    step, state, (now - started) / 1000);
			}
			if ((state & DSP_HANDOVER) && !handed_over) {
				handed_over = true;
				printf("slpi: %u: SLPI proxy-unvote (bit 2) %llu ms after start: dropping our rail vote\n",
				    step, (now - started) / 1000);
				lck_mtx_lock(&dsp_lock);
				if (rails_asked) {
					hakios_lpass_rails_vote(rsc_phys, false, false);
					rails_asked = false;
				}
				lck_mtx_unlock(&dsp_lock);
			}
			if (state & DSP_FATAL) {
				tell("slpi: %u: SLPI FATAL (slave-kernel=%#x)\n", step, state);
				show_crash_reason();
				break;
			}
		}
		sleep_us(200);
	}
	printf("slpi: %u: watch ended after %llu ms; doorbells: GLINK %u, SMP2P %u\n",
	    step, (now_us() - started) / 1000, doorbell.glink, doorbell.smp2p);
	show_partition();
	if (state & DSP_FATAL) {
		return false;
	}
	if (ready_at == 0) {
		tell("slpi: %u: %s\n", step, spoke ? "SLPI runs but never signalled ready" : "not a word from SLPI");
		show_crash_reason();
	}
	return ready_at != 0;
}

/* ---- GLINK (items 478..480 in partition 0 <-> 3) ------------------------------------------------ */

#define ITEM_GLINK_DESCRIPTOR   478
#define ITEM_GLINK_OUR_QUEUE    479
#define ITEM_GLINK_THEIR_QUEUE  480
#include "glink_queue.h"

#define GLINK_INTENT_REUSE      1u

struct glink_packet {
	struct glink_packet *next;
	uint32_t length;
	uint8_t data[];
};

enum { CHANNEL_QRTR, CHANNEL_FASTRPC, CHANNELS };

struct glink_channel {
	const char *name;
	uint32_t ours;
	struct {
		uint32_t size, count;
	} intents[3];
	uint32_t theirs;
	bool asked, acknowledged, open;
	bool request_answered, request_granted;
	struct {
		uint32_t id, size;
		bool there, in_use;
	} their_intents[64];
	struct {
		uint32_t size, fill;
		uint8_t *data;
		bool dropping;
	} our_intents[24];
	uint32_t our_intent_count;
	struct glink_packet *first, *last;
	uint32_t openings;
};

static LCK_MTX_DECLARE(glink_lock, &slpi_lock_group);
static struct {
	uint32_t descriptor, ours, ours_size, theirs, theirs_size;
	bool up, broken, given_up;
	uint32_t features;
	bool agreed;
	struct glink_channel channel[CHANNELS];
	uint32_t said, heard, trace;
	char others[4][33];
} glink = {
	.channel = {
		[CHANNEL_QRTR] = { .name = "IPCRTR", .ours = 1, .intents = { { 0x800, 5 }, { 0x2000, 3 }, { 0x4400, 2 } } },
		[CHANNEL_FASTRPC] = { .name = "fastrpcglink-apps-dsp", .ours = 2, .intents = { { 0x40, 16 }, { 0x200, 2 }, { 0, 0 } } },
	},
};

static struct glink_channel *
glink_theirs(uint32_t theirs)
{
	for (unsigned c = 0; c < CHANNELS; c++) {
		if (glink.channel[c].theirs != 0 && glink.channel[c].theirs == theirs) {
			return &glink.channel[c];
		}
	}
	return NULL;
}

static bool
glink_find(void)
{
	uint32_t size = 0;

	glink.descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &size);
	if (glink.descriptor == 0 || size != 32) {
		return false;
	}
	glink.ours = smem_item(ITEM_GLINK_OUR_QUEUE, &glink.ours_size);
	glink.theirs = smem_item(ITEM_GLINK_THEIR_QUEUE, &glink.theirs_size);
	return glink.ours != 0 && glink.theirs != 0 && glink_queues_usable(glink.ours_size, glink.theirs_size);
}

static void
glink_reset(void)
{
	uint32_t size = 0, descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &size);

	if (descriptor == 0 || size != 32) {
		return;
	}
	if (smem_word(descriptor + GLINK_OUR_HEAD) != 0 || smem_word(descriptor + GLINK_THEIR_TAIL) != 0) {
		smem_poke(descriptor + GLINK_OUR_HEAD, 0);
		smem_poke(descriptor + GLINK_THEIR_TAIL, 0);
		hakios_barrier();
	}
}

static uint32_t
glink_waiting(void)
{
	uint32_t unread = glink_queue_unread(smem_word(glink.descriptor + GLINK_THEIR_HEAD),
	    smem_word(glink.descriptor + GLINK_THEIR_TAIL), glink.theirs_size);

	hakios_barrier();
	return unread;
}

static void
glink_peek(void *to, uint32_t offset, uint32_t count)
{
	glink_queue_peek(smem + glink.theirs, glink.theirs_size, smem_word(glink.descriptor + GLINK_THEIR_TAIL),
	    offset, to, count);
}

static void
glink_advance(uint32_t count)
{
	hakios_barrier();
	smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
	    glink_queue_after(smem_word(glink.descriptor + GLINK_THEIR_TAIL), count, glink.theirs_size));
}

static uint32_t
glink_room(void)
{
	return glink_queue_room(smem_word(glink.descriptor + GLINK_OUR_HEAD), smem_word(glink.descriptor + GLINK_OUR_TAIL),
	    glink.ours_size);
}

static bool
glink_put(const void *first, uint32_t first_length, const void *second, uint32_t second_length)
{
	volatile uint8_t *queue = (volatile uint8_t *)(uintptr_t)smem + glink.ours;
	uint32_t head = smem_word(glink.descriptor + GLINK_OUR_HEAD), length = first_length + second_length;
	uint32_t padded = (length + 7) & ~7u;

	if (!glink.up || glink_room() < padded) {
		return false;
	}
	(void)glink_queue_put(queue, glink.ours_size, head, first, first_length, second, second_length);
	hakios_barrier();
	smem_poke(glink.descriptor + GLINK_OUR_HEAD, glink_queue_after(head, padded, glink.ours_size));
	hakios_barrier();
	wr(ipcc.base + IPCC_SEND, IPCC_DSPS << 16 | IPCC_GLINK);
	glink.said++;
	return true;
}

static const char *
glink_name(unsigned command)
{
	static const char *const names[] = {
		"version", "version-ack", "open", "close", "open-ack", "intent", "done", "intent-request",
		"intent-request-ack", "data", "10", "close-ack", "data-more", "read-notify", "done-reuse", "signals"
	};

	return command < sizeof(names) / sizeof(names[0]) ? names[command] : "?";
}

static void
glink_say(unsigned command, uint32_t param1, uint32_t param2, const void *more, uint32_t more_length)
{
	struct glink_message message = { .command = (uint16_t)command, .param1 = (uint16_t)param1, .param2 = param2 };
	bool sent = glink_put(&message, sizeof(message), more, more_length);

	if (glink.trace > 0 || !sent) {
		glink.trace -= glink.trace > 0;
		printf("slpi: glink: > %s %u %#x%s\n", glink_name(command), param1, param2, sent ? "" : ": NO ROOM");
	}
}

static bool
glink_offer(struct glink_channel *channel, uint32_t size)
{
	uint32_t words[2] = { size, channel->our_intent_count + 1 }, i = channel->our_intent_count;

	if (i >= sizeof(channel->our_intents) / sizeof(channel->our_intents[0]) || size == 0 || size > 0x10000) {
		return false;
	}
	if (channel->our_intents[i].data != NULL && channel->our_intents[i].size != size) {
		kfree_data(channel->our_intents[i].data, channel->our_intents[i].size);
		channel->our_intents[i].data = NULL;
	}
	if (channel->our_intents[i].data == NULL) {
		channel->our_intents[i].data = kalloc_data(size, Z_WAITOK | Z_ZERO);
	}
	if (channel->our_intents[i].data == NULL) {
		return false;
	}
	channel->our_intents[i].size = size;
	channel->our_intents[i].fill = 0;
	channel->our_intent_count++;
	glink_say(GLINK_INTENT, channel->ours, 1, words, sizeof(words));
	return true;
}

static void
glink_pump(void)
{
	struct glink_message message;
	struct glink_channel *channel;
	uint32_t words[4];
	char name[33];

	while (glink.up && !glink.broken) {
		uint32_t waiting = glink_waiting(), length, piece = 0;
		uint64_t whole;

		if (waiting < sizeof(message)) {
			return;
		}
		glink_peek(&message, 0, sizeof(message));
		if (message.command == GLINK_DATA || message.command == GLINK_DATA_MORE) {
			if (waiting < 16) {
				return;
			}
			glink_peek(words, 8, 8);
			piece = words[0];
		}
		whole = glink_message_length(&message, piece);
		length = whole > UINT32_MAX ? UINT32_MAX : (uint32_t)whole;
		if (whole > glink.theirs_size - 8) {
			printf("slpi: glink: invalid message length %u (%s %u %#x)\n",
			    length, glink_name(message.command), message.param1, message.param2);
			glink.broken = true;
			return;
		}
		if (waiting < length) {
			return;
		}
		glink.heard++;
		if (glink.trace > 0 && message.command != GLINK_DATA && message.command != GLINK_DATA_MORE &&
		    message.command != GLINK_INTENT && message.command != GLINK_DONE_REUSE) {
			glink.trace--;
			printf("slpi: glink: < %s %u %#x\n", glink_name(message.command), message.param1, message.param2);
		}
		switch (message.command) {
		case GLINK_VERSION:
			if (message.param1 == GLINK_VERSION_1) {
				glink.features &= message.param2;
			}
			glink_advance(length);
			glink_say(GLINK_VERSION_ACK, GLINK_VERSION_1, glink.features, NULL, 0);
			break;
		case GLINK_VERSION_ACK:
			glink_advance(length);
			if (message.param1 == GLINK_VERSION_1 && message.param2 == glink.features) {
				glink.agreed = true;
			} else if (message.param1 != 0) {
				glink.features &= message.param2;
				glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
			}
			break;
		case GLINK_OPEN:
			bzero(name, sizeof(name));
			glink_peek(name, sizeof(message), message.param2 < sizeof(name) - 1 ? message.param2 : sizeof(name) - 1);
			glink_advance(length);
			channel = NULL;
			for (unsigned c = 0; c < CHANNELS; c++) {
				if (strcmp(name, glink.channel[c].name) == 0) {
					channel = &glink.channel[c];
				}
			}
			if (channel == NULL) {
				printable(name, sizeof(name), name, sizeof(name));
				printf("slpi: glink: SLPI opens \"%s\" (ch %u): unanswered\n", name, message.param1);
				for (unsigned i = 0; i < 4; i++) {
					if (glink.others[i][0] == 0) {
						strlcpy(glink.others[i], name, sizeof(glink.others[i]));
						break;
					}
				}
				break;
			}
			printf("slpi: glink: SLPI opens \"%s\" (theirs %u, ours %u)\n", name, message.param1, channel->ours);
			channel->theirs = message.param1;
			glink_say(GLINK_OPEN_ACK, channel->theirs, 0, NULL, 0);
			if (!channel->asked) {
				uint32_t size = (uint32_t)strlen(channel->name) + 1;

				bzero(name, sizeof(name));
				strlcpy(name, channel->name, sizeof(name));
				glink_say(GLINK_OPEN, channel->ours, size, name, (size + 7) & ~7u);
				channel->asked = true;
			}
			break;
		case GLINK_OPEN_ACK:
			glink_advance(length);
			for (unsigned c = 0; c < CHANNELS; c++) {
				if (message.param1 == glink.channel[c].ours) {
					glink.channel[c].acknowledged = true;
				}
			}
			break;
		case GLINK_INTENT:
			channel = glink_theirs(message.param1);
			for (uint32_t i = 0; channel != NULL && i < message.param2; i++) {
				int place = -1;

				glink_peek(words, 8 + 8 * i, 8);
				for (unsigned n = 0; n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
					if (channel->their_intents[n].there && channel->their_intents[n].id == words[1]) {
						place = (int)n;
						break;
					}
					if (!channel->their_intents[n].there && place < 0) {
						place = (int)n;
					}
				}
				if (place >= 0) {
					channel->their_intents[place].there = true;
					channel->their_intents[place].in_use = false;
					channel->their_intents[place].size = words[0];
					channel->their_intents[place].id = words[1];
				}
			}
			glink_advance(length);
			break;
		case GLINK_DONE:
		case GLINK_DONE_REUSE:
			channel = glink_theirs(message.param1);
			for (unsigned n = 0; channel != NULL && n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
				if (channel->their_intents[n].there && channel->their_intents[n].id == message.param2) {
					channel->their_intents[n].in_use = false;
					channel->their_intents[n].there = message.command == GLINK_DONE_REUSE;
				}
			}
			glink_advance(length);
			break;
		case GLINK_INTENT_REQUEST:
			glink_advance(length);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				bool granted = glink_offer(channel, message.param2);

				glink_say(GLINK_INTENT_REQUEST_ACK, channel->ours, granted, NULL, 0);
			}
			break;
		case GLINK_INTENT_REQUEST_ACK:
			glink_advance(length);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				channel->request_answered = true;
				channel->request_granted = message.param2 != 0;
			}
			break;
		case GLINK_DATA:
		case GLINK_DATA_MORE: {
			uint32_t intent = message.param2 - 1;

			channel = glink_theirs(message.param1);
			if (channel == NULL || intent >= channel->our_intent_count) {
				glink_advance(length);
				break;
			}
			if (channel->our_intents[intent].dropping ||
			    words[0] > channel->our_intents[intent].size - channel->our_intents[intent].fill) {
				channel->our_intents[intent].dropping = words[1] != 0;
				channel->our_intents[intent].fill = 0;
				glink_advance(length);
				if (words[1] == 0) {
					glink_say(GLINK_DONE_REUSE, channel->ours, message.param2, NULL, 0);
				}
				break;
			}
			glink_peek(channel->our_intents[intent].data + channel->our_intents[intent].fill, 16, words[0]);
			channel->our_intents[intent].fill += words[0];
			glink_advance(length);
			if (words[1] == 0) {
				struct glink_packet *packet = kalloc_data(sizeof(*packet) + channel->our_intents[intent].fill, Z_WAITOK);

				if (packet != NULL) {
					packet->next = NULL;
					packet->length = channel->our_intents[intent].fill;
					memcpy(packet->data, channel->our_intents[intent].data, packet->length);
					if (channel->last != NULL) {
						channel->last->next = packet;
					} else {
						channel->first = packet;
					}
					channel->last = packet;
				}
				channel->our_intents[intent].fill = 0;
				glink_say(GLINK_DONE_REUSE, channel->ours, message.param2, NULL, 0);
			}
			break;
		}
		case GLINK_READ_NOTIFY:
			glink_advance(length);
			wr(ipcc.base + IPCC_SEND, IPCC_DSPS << 16 | IPCC_GLINK);
			break;
		case GLINK_CLOSE:
			glink_advance(length);
			glink_say(GLINK_CLOSE_ACK, message.param1, 0, NULL, 0);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				if (channel->asked) {
					glink_say(GLINK_CLOSE, channel->ours, 0, NULL, 0);
				}
				channel->open = false;
				channel->theirs = 0;
				channel->asked = channel->acknowledged = false;
				bzero(channel->their_intents, sizeof(channel->their_intents));
				channel->our_intent_count = 0;
				for (unsigned n = 0; n < sizeof(channel->our_intents) / sizeof(channel->our_intents[0]); n++) {
					channel->our_intents[n].fill = 0;
					channel->our_intents[n].dropping = false;
				}
			}
			break;
		case GLINK_CLOSE_ACK:
		case GLINK_SIGNALS:
			glink_advance(length);
			break;
		default:
			printf("slpi: glink: unknown message (%u, %u, %#x)\n", message.command, message.param1, message.param2);
			glink.broken = true;
			return;
		}
		for (unsigned c = 0; c < CHANNELS; c++) {
			channel = &glink.channel[c];
			if (channel->theirs != 0 && channel->acknowledged && !channel->open) {
				channel->open = true;
				channel->openings++;
				tell("slpi: glink: channel \"%s\" OPEN (ours %u, theirs %u)\n",
				    channel->name, channel->ours, channel->theirs);
				for (unsigned i = 0; i < 3; i++) {
					for (unsigned n = 0; n < channel->intents[i].count; n++) {
						glink_offer(channel, channel->intents[i].size);
					}
				}
			}
		}
	}
}

static int
glink_send(struct glink_channel *channel, const void *data, uint32_t length)
{
	struct {
		struct glink_message message;
		uint32_t size, left;
	} header = { { GLINK_DATA, (uint16_t)channel->ours, 0 }, length, 0 };
	bool asked = false, fits;
	int found = -1;

	lck_mtx_lock(&glink_lock);
	if (glink.up && length + sizeof(header) + 8 > glink.ours_size - GLINK_RESERVE) {
		lck_mtx_unlock(&glink_lock);
		return EMSGSIZE;
	}
	for (unsigned waited = 0;; waited++) {
		glink_pump();
		if (!glink.up || !channel->open || glink.broken || glink.given_up) {
			lck_mtx_unlock(&glink_lock);
			return ENOTCONN;
		}
		found = -1;
		fits = false;
		for (unsigned n = 0; n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
			if (!channel->their_intents[n].there || channel->their_intents[n].size < length) {
				continue;
			}
			fits = true;
			if (!channel->their_intents[n].in_use &&
			    (found < 0 || channel->their_intents[n].size < channel->their_intents[found].size)) {
				found = (int)n;
			}
		}
		if (found >= 0 && glink_room() >= ((length + sizeof(header) + 7) & ~7u)) {
			break;
		}
		if (!fits && !asked) {
			channel->request_answered = false;
			glink_say(GLINK_INTENT_REQUEST, channel->ours, length, NULL, 0);
			asked = true;
		}
		if (waited >= 5000 || (!fits && asked && channel->request_answered && !channel->request_granted)) {
			lck_mtx_unlock(&glink_lock);
			return found < 0 ? ENOBUFS : EAGAIN;
		}
		lck_mtx_unlock(&glink_lock);
		sleep_ms(1);
		lck_mtx_lock(&glink_lock);
	}
	channel->their_intents[found].in_use = true;
	header.message.param2 = channel->their_intents[found].id;
	glink_put(&header, sizeof(header), data, length);
	lck_mtx_unlock(&glink_lock);
	return 0;
}

/* ---- QRTR over SLPI's IPCRTR channel ------------------------------------------------------------ */

#include "qrtr_frame.h"
#define HAKIOS_QRTR_MAX         8192
#define QRTR_FIRST_PORT         0x4000u

struct hakios_qrtr_port {
	uint32_t number;
	hakios_qrtr_receive_t receive;
	hakios_qrtr_server_t server;
	void *context;
	struct {
		uint32_t service, instance;
		bool asked, fresh;
	} lookups[4];
};

static LCK_MTX_DECLARE(qrtr_lock, &slpi_lock_group);
static LCK_MTX_DECLARE(qrtr_calling, &slpi_lock_group);
static struct hakios_qrtr_port qrtr_ports[8];
static struct {
	uint32_t service, instance, node, port;
	bool there;
} qrtr_servers[64];
static uint32_t qrtr_peer, qrtr_in, qrtr_out, qrtr_hellos, qrtr_lookups;
static uint32_t qrtr_hello_answered;
static uint32_t qrtr_next_port = QRTR_FIRST_PORT;
static thread_t link_thread_is;

static int
qrtr_out_packet(uint32_t type, uint32_t from_port, uint32_t to_node, uint32_t to_port, const void *data, uint32_t length)
{
	uint32_t padded = (length + 3) & ~3u;
	struct qrtr_header *packet;
	int error;

	if (length == 0 || length > HAKIOS_QRTR_MAX) {
		return EMSGSIZE;
	}
	packet = kalloc_data(sizeof(*packet) + padded, Z_WAITOK | Z_ZERO);
	if (packet == NULL) {
		return ENOMEM;
	}
	packet->version = 1;
	packet->type = type;
	packet->from_node = QRTR_US;
	packet->from_port = from_port;
	packet->size = length;
	packet->to_node = to_node;
	packet->to_port = to_port;
	memcpy(packet + 1, data, length);
	error = glink_send(&glink.channel[CHANNEL_QRTR], packet, (uint32_t)sizeof(*packet) + padded);
	kfree_data(packet, sizeof(*packet) + padded);
	qrtr_out += error == 0;
	return error;
}

static bool
qrtr_matches(uint32_t service, uint32_t instance, unsigned server)
{
	return qrtr_servers[server].there && qrtr_servers[server].service == service &&
	    (instance == 0 || qrtr_servers[server].instance == instance);
}

static void
qrtr_tell(uint32_t service, uint32_t instance, uint32_t node, uint32_t port, bool arrived)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		for (unsigned l = 0; l < 4; l++) {
			hakios_qrtr_server_t server = NULL;
			void *context;

			lck_mtx_lock(&qrtr_lock);
			if (qrtr_ports[p].number != 0 && qrtr_ports[p].lookups[l].asked && !qrtr_ports[p].lookups[l].fresh &&
			    qrtr_ports[p].lookups[l].service == service &&
			    (qrtr_ports[p].lookups[l].instance == 0 || qrtr_ports[p].lookups[l].instance == instance)) {
				server = qrtr_ports[p].server;
			}
			context = qrtr_ports[p].context;
			lck_mtx_unlock(&qrtr_lock);
			if (server != NULL) {
				server(context, arrived, service, instance & 0xff, instance >> 8, node, port);
			}
		}
	}
}

static void
qrtr_control(const struct qrtr_header *header, const struct qrtr_control *control)
{
	struct qrtr_control hello = { .command = QRTR_HELLO };
	int found = -1, error;
	uint32_t opening;

	switch (control->command) {
	case QRTR_HELLO:
		qrtr_hellos++;
		lck_mtx_lock(&glink_lock);
		opening = glink.channel[CHANNEL_QRTR].openings;
		lck_mtx_unlock(&glink_lock);
		if (opening == qrtr_hello_answered) {
			break;
		}
		qrtr_hello_answered = opening;
		error = qrtr_out_packet(QRTR_HELLO, QRTR_CONTROL, header->from_node, QRTR_CONTROL, &hello, sizeof(hello));
		tell("slpi: qrtr: HELLO from node %u; ours: %s\n", header->from_node, error == 0 ? "SENT" : "NOT SENT");
		break;
	case QRTR_NEW_SERVER:
		lck_mtx_lock(&qrtr_lock);
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].node == control->words[2] &&
			    qrtr_servers[i].port == control->words[3]) {
				found = (int)i;
				break;
			}
			if (!qrtr_servers[i].there && found < 0) {
				found = (int)i;
			}
		}
		if (found >= 0) {
			qrtr_servers[found].there = true;
			qrtr_servers[found].service = control->words[0];
			qrtr_servers[found].instance = control->words[1];
			qrtr_servers[found].node = control->words[2];
			qrtr_servers[found].port = control->words[3];
		}
		lck_mtx_unlock(&qrtr_lock);
		tell("slpi: qrtr: service %u (%#x), ver %u, inst %u, node %u port %u\n",
		    control->words[0], control->words[0], control->words[1] & 0xff, control->words[1] >> 8,
		    control->words[2], control->words[3]);
		qrtr_tell(control->words[0], control->words[1], control->words[2], control->words[3], true);
		break;
	case QRTR_DEL_SERVER:
	case QRTR_BYE:
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			bool gone;

			lck_mtx_lock(&qrtr_lock);
			gone = qrtr_servers[i].there && (control->command == QRTR_BYE ?
			    qrtr_servers[i].node == header->from_node :
			    qrtr_servers[i].node == control->words[2] && qrtr_servers[i].port == control->words[3]);
			qrtr_servers[i].there = qrtr_servers[i].there && !gone;
			lck_mtx_unlock(&qrtr_lock);
			if (gone) {
				qrtr_tell(qrtr_servers[i].service, qrtr_servers[i].instance,
				    qrtr_servers[i].node, qrtr_servers[i].port, false);
			}
		}
		break;
	case QRTR_NEW_LOOKUP:
		if (qrtr_lookups++ < 16) {
			tell("slpi: qrtr: SLPI looks for service %u (%#x), inst %u: none here\n",
			    control->words[0], control->words[0], control->words[1]);
		}
		break;
	default:
		break;
	}
}

static void
qrtr_input(const uint8_t *data, uint32_t length)
{
	struct qrtr_header header;
	hakios_qrtr_receive_t receive = NULL;
	void *context = NULL;
	uint32_t at;

	if (qrtr_frame(data, length, &header, &at) != QRTR_FRAME_OK) {
		return;
	}
	qrtr_in++;
	if (qrtr_peer == 0) {
		qrtr_peer = header.from_node;
	}
	if (header.type == QRTR_RESUME_TX) {
		return;
	}
	if (header.confirm) {
		struct qrtr_control resume = { .command = QRTR_RESUME_TX, .words = { header.to_node, header.to_port } };

		qrtr_out_packet(QRTR_RESUME_TX, header.to_port, header.from_node, header.from_port, &resume, sizeof(resume));
	}
	if (header.to_port == QRTR_CONTROL || header.type == QRTR_HELLO || header.type == QRTR_BYE ||
	    header.type == QRTR_NEW_SERVER || header.type == QRTR_DEL_SERVER || header.type == QRTR_NEW_LOOKUP) {
		struct qrtr_control control = { 0 };

		memcpy(&control, data + at, header.size < sizeof(control) ? header.size : sizeof(control));
		qrtr_control(&header, &control);
		return;
	}
	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		if (qrtr_ports[p].number == header.to_port && header.type == QRTR_DATA) {
			receive = qrtr_ports[p].receive;
			context = qrtr_ports[p].context;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	if (receive != NULL) {
		receive(context, header.from_node, header.from_port, data + at, header.size);
	}
}

static void
qrtr_fresh(void)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		for (unsigned l = 0; l < 4; l++) {
			hakios_qrtr_server_t server;
			uint32_t service, instance;
			void *context;

			lck_mtx_lock(&qrtr_lock);
			if (qrtr_ports[p].number == 0 || !qrtr_ports[p].lookups[l].fresh) {
				lck_mtx_unlock(&qrtr_lock);
				continue;
			}
			qrtr_ports[p].lookups[l].fresh = false;
			server = qrtr_ports[p].server;
			service = qrtr_ports[p].lookups[l].service;
			instance = qrtr_ports[p].lookups[l].instance;
			context = qrtr_ports[p].context;
			lck_mtx_unlock(&qrtr_lock);
			for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]) && server != NULL; i++) {
				if (qrtr_matches(service, instance, i)) {
					server(context, true, qrtr_servers[i].service, qrtr_servers[i].instance & 0xff,
					    qrtr_servers[i].instance >> 8, qrtr_servers[i].node, qrtr_servers[i].port);
				}
			}
		}
	}
}

static struct hakios_qrtr_port *
slpi_qrtr_open(hakios_qrtr_receive_t receive, hakios_qrtr_server_t server, void *context)
{
	struct hakios_qrtr_port *port = NULL;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]) && port == NULL; p++) {
		if (qrtr_ports[p].number == 0) {
			port = &qrtr_ports[p];
			bzero(port, sizeof(*port));
			port->number = qrtr_next_port++;
			port->receive = receive;
			port->server = server;
			port->context = context;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return port;
}

static int
slpi_qrtr_send(struct hakios_qrtr_port *port, uint32_t node, uint32_t to, const void *data, size_t length)
{
	if (port == NULL || port->number == 0 || length > HAKIOS_QRTR_MAX) {
		return EINVAL;
	}
	return qrtr_out_packet(QRTR_DATA, port->number, node, to, data, (uint32_t)length);
}

static int
slpi_qrtr_lookup(struct hakios_qrtr_port *port, uint32_t service, uint32_t version, uint32_t instance)
{
	int error = ENOSPC;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned l = 0; l < 4 && error != 0 && port != NULL && port->number != 0; l++) {
		if (!port->lookups[l].asked) {
			port->lookups[l].service = service;
			port->lookups[l].instance = instance != 0 ? (version & 0xff) | instance << 8 : 0;
			port->lookups[l].asked = true;
			port->lookups[l].fresh = true;
			error = 0;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return error;
}

static void
slpi_qrtr_close(struct hakios_qrtr_port *port)
{
	struct qrtr_control gone = { .command = QRTR_DEL_CLIENT, .words = { QRTR_US, port ? port->number : 0 } };
	bool outside = current_thread() != link_thread_is;

	if (port == NULL || port->number == 0) {
		return;
	}
	if (outside) {
		lck_mtx_lock(&qrtr_calling);
	}
	lck_mtx_lock(&qrtr_lock);
	port->number = 0;
	lck_mtx_unlock(&qrtr_lock);
	if (outside) {
		lck_mtx_unlock(&qrtr_calling);
	}
	if (qrtr_peer != 0 && glink.channel[CHANNEL_QRTR].open) {
		qrtr_out_packet(QRTR_DEL_CLIENT, gone.words[1], qrtr_peer, QRTR_CONTROL, &gone, sizeof(gone));
	}
}

static const struct hakios_qrtr_ops slpi_qrtr_ops = {
	.open = slpi_qrtr_open,
	.send = slpi_qrtr_send,
	.lookup = slpi_qrtr_lookup,
	.close = slpi_qrtr_close,
};

static bool
slpi_fastrpc_open(void)
{
	return glink.up && glink.channel[CHANNEL_FASTRPC].open;
}

static int
slpi_fastrpc_send(const void *message, uint32_t length)
{
	if (!slpi_fastrpc_open()) {
		return ENXIO;
	}
	return glink_send(&glink.channel[CHANNEL_FASTRPC], message, length);
}

/* ---- link thread and steps 8..10 ---------------------------------------------------------------- */

static void
link_thread(__unused void *parameter, __unused wait_result_t result)
{
	struct smp2p words, last;
	struct glink_packet *packet;
	bool gave_up = false;

	link_thread_is = current_thread();
	bzero(&last, sizeof(last));
	dsp_words(&last);
	while (link_wanted) {
		sleep_us(1000);
		doorbells();
		if (dsp_words(&words) && memcmp(&words, &last, sizeof(words)) != 0) {
			last = words;
			dsp_listen(&words);
			if ((dsp_state(&words) & DSP_FATAL) && !gave_up) {
				gave_up = true;
				lck_mtx_lock(&glink_lock);
				glink.given_up = true;
				lck_mtx_unlock(&glink_lock);
				tell("slpi: link: SLPI FATAL (slave-kernel=%#x)\n", dsp_state(&words));
				show_crash_reason();
			}
		}
		for (;;) {
			unsigned from = CHANNELS;

			lck_mtx_lock(&glink_lock);
			glink_pump();
			packet = NULL;
			for (unsigned c = 0; c < CHANNELS && packet == NULL; c++) {
				struct glink_channel *channel = &glink.channel[c];

				if ((packet = channel->first) != NULL) {
					channel->first = packet->next;
					channel->last = channel->first == NULL ? NULL : channel->last;
					from = c;
				}
			}
			lck_mtx_unlock(&glink_lock);
			if (packet == NULL) {
				break;
			}
			if (from == CHANNEL_QRTR) {
				lck_mtx_lock(&qrtr_calling);
				qrtr_input(packet->data, packet->length);
				lck_mtx_unlock(&qrtr_calling);
			} else if (from == CHANNEL_FASTRPC) {
				hakios_fastrpc_input(packet->data, packet->length);
			}
			kfree_data(packet, sizeof(*packet) + packet->length);
		}
		lck_mtx_lock(&qrtr_calling);
		qrtr_fresh();
		lck_mtx_unlock(&qrtr_calling);
	}
	link_runs = false;
	thread_terminate(current_thread());
}

static void
link_stop(void)
{
	struct glink_packet *packet;

	if (link_runs) {
		link_wanted = false;
		for (unsigned ms = 0; ms < 2000 && link_runs; ms++) {
			sleep_ms(1);
		}
		printf("slpi: link: %s; GLINK said %u heard %u, QRTR sent %u recv %u; doorbells: GLINK %u SMP2P %u\n",
		    link_runs ? "THREAD DID NOT END" : "down", glink.said, glink.heard,
		    qrtr_out, qrtr_in, doorbell.glink, doorbell.smp2p);
	}
	lck_mtx_lock(&glink_lock);
	glink.up = false;
	for (unsigned c = 0; c < CHANNELS; c++) {
		struct glink_channel *channel = &glink.channel[c];

		channel->open = false;
		while ((packet = channel->first) != NULL) {
			channel->first = packet->next;
			kfree_data(packet, sizeof(*packet) + packet->length);
		}
		channel->last = NULL;
	}
	lck_mtx_unlock(&glink_lock);
	lck_mtx_lock(&qrtr_lock);
	bzero(qrtr_servers, sizeof(qrtr_servers));
	lck_mtx_unlock(&qrtr_lock);
	qrtr_peer = 0;
}

static bool
step_queues(void)
{
	announce("find SLPI GLINK descriptor and queues");
	if (!glink_find()) {
		tell("slpi: %u: GLINK items missing or invalid (desc=%#x ours=%#x/%u theirs=%#x/%u)\n",
		    step, glink.descriptor, glink.ours, glink.ours_size, glink.theirs, glink.theirs_size);
		return false;
	}
	printf("slpi: %u: queues: ours %u B at %#lx, theirs %u B at %#lx\n",
	    step, glink.ours_size, SMEM_PHYS + glink.ours, glink.theirs_size, SMEM_PHYS + glink.theirs);
	return true;
}

static bool
step_link(void)
{
	thread_t thread;
	uint64_t began;

	if (!dsp_started || glink.descriptor == 0 || link_runs) {
		return false;
	}
	announce("start GLINK with SLPI");
	lck_mtx_lock(&glink_lock);
	glink.features = GLINK_INTENT_REUSE;
	glink.agreed = glink.broken = glink.given_up = false;
	glink.said = glink.heard = 0;
	for (unsigned c = 0; c < CHANNELS; c++) {
		struct glink_channel *channel = &glink.channel[c];

		channel->asked = channel->acknowledged = channel->open = false;
		channel->theirs = channel->our_intent_count = channel->openings = 0;
		bzero(channel->their_intents, sizeof(channel->their_intents));
	}
	bzero(glink.others, sizeof(glink.others));
	glink.trace = 60;
	glink.up = true;
	qrtr_hellos = qrtr_in = qrtr_out = qrtr_lookups = qrtr_hello_answered = 0;
	doorbell.since = began = now_us();
	glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
	lck_mtx_unlock(&glink_lock);
	link_wanted = link_runs = true;
	if (kernel_thread_start(link_thread, NULL, &thread) != KERN_SUCCESS) {
		link_wanted = link_runs = false;
		return false;
	}
	thread_deallocate(thread);
	for (unsigned ms = 0; ms < 5000 && !glink.channel[CHANNEL_QRTR].open && !glink.broken; ms++) {
		sleep_ms(1);
	}
	sleep_ms(50);
	tell("slpi: %u: %llu ms: versions %s, IPCRTR %s, fastrpc %s, others \"%s\" \"%s\" \"%s\" \"%s\"\n",
	    step, (now_us() - began) / 1000, glink.agreed ? "agreed" : "NOT AGREED",
	    glink.channel[CHANNEL_QRTR].open ? "OPEN" : "NOT OPEN",
	    glink.channel[CHANNEL_FASTRPC].open ? "OPEN" : "NOT OPEN",
	    glink.others[0], glink.others[1], glink.others[2], glink.others[3]);
	return glink.channel[CHANNEL_QRTR].open;
}

static bool
step_qrtr(void)
{
	unsigned services = 0;

	if (!glink.channel[CHANNEL_QRTR].open) {
		return false;
	}
	PE_parse_boot_argn("slpi_listen", &listen_seconds, sizeof(listen_seconds));
	announce("listen for SLPI QRTR hello and services");
	for (unsigned ms = 0; ms < listen_seconds * 1000; ms++) {
		sleep_ms(1);
	}
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		services += qrtr_servers[i].there;
	}
	tell("slpi: %u: after %u s: %s, node %u, %u services, rx %u tx %u\n",
	    step, listen_seconds, qrtr_hellos ? "HELLO BOTH WAYS" : "NO HELLO", qrtr_peer, services, qrtr_in, qrtr_out);
	return qrtr_hellos != 0;
}

static bool (*const steps[STEPS])(void) = {
	step_survey, step_firmware, step_mailbox, step_header, step_image,
	step_our_item, step_start, step_queues, step_link, step_qrtr,
};

static bool keep;

static void
steps_over(uint32_t done)
{
	lck_mtx_lock(&dsp_lock);
	if (dsp_started && done == last_step && keep) {
		printf("slpi: SLPI stays on while the system runs\n");
	} else if (dsp_started) {
		dsp_shutdown("the steps are over");
	}
	lck_mtx_unlock(&dsp_lock);
}

static void
run_steps(void)
{
	uint32_t done = 0;

	for (step = 1; step <= last_step; step++) {
		if (!steps[step - 1]()) {
			tell("slpi: step %u: FAILED (%s)\n", step, last_write);
			break;
		}
		printf("slpi: step %u: done\n", step);
		done = step;
	}
	step = done;
	new_from = STEPS + 1;
	steps_over(done);
}

static void
whole_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint64_t began = now_us();
	unsigned services = 0;

	for (unsigned waited = 0; waited < 300 && rootvnode == NULLVP; waited++) {
		sleep_ms(200);
	}
	run_steps();
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		services += qrtr_servers[i].there;
	}
	if (step == STEPS && dsp_started) {
		struct hakios_fastrpc_ops slpi_frpc_ops = {
			.open = slpi_fastrpc_open,
			.send = slpi_fastrpc_send,
			.stream = slpi_fastrpc_stream,
			.iova_base = slpi_fastrpc_iova,
		};

		tell("slpi: THE SENSOR DSP IS UP AND LINKED, %llu ms after the kernel began on it: node %u, %u services; it stays on\n",
		    (now_us() - began) / 1000, qrtr_peer, services);
		hakios_fastrpc_dsp_up_with(&slpi_frpc_ops);
		hakios_ssc_dsp_up(&slpi_qrtr_ops);
	} else {
		tell("slpi: THE SENSOR DSP DID NOT COME UP: step %u failed (%s)\n", step + 1, last_write);
	}
	thread_terminate(current_thread());
}

void
hakios_slpi_stop(void)
{
	hakios_ssc_dsp_down();
	hakios_fastrpc_dsp_down();
	lck_mtx_lock(&dsp_lock);
	if (dsp_started) {
		unsigned services = 0;
		uint32_t node = qrtr_peer;
		bool down;

		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			services += qrtr_servers[i].there;
		}
		down = dsp_shutdown("the run is about to end");
		tell("slpi: the sensor DSP is off: it had been up%s (node %u, %u services), it %s, and TrustZone %s\n",
		    node ? " and linked" : ", NOT LINKED", node, services,
		    stopped_by_its_word ? "stopped when asked" : "DID NOT SAY IT HAD STOPPED",
		    down ? "has shut it down" : "DID NOT SHUT IT DOWN");
	}
	lck_mtx_unlock(&dsp_lock);
}

void
hakios_slpi_quiesce(void)
{
	if (!dsp_started) {
		return;
	}
	leaving = true;
	new_from = ~0u;
	dsp_shutdown("the kernel is on its way back to the loader");
}

void
hakios_slpi_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t on = 0;
	thread_t thread;

	PE_parse_boot_argn("slpi_step", &last_step, sizeof(last_step));
	if (last_step == 0 && (!PE_parse_boot_argn("sensors", &on, sizeof(on)) || on == 0)) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_SLPI) || board == NULL || board->slpi.firmware == NULL ||
	    board->slpi.memory == 0 || board->slpi.memory_size == 0) {
		return;
	}
	if (board->rpmh.cmd_db == 0 || board->rpmh.rsc == 0 || board->ipc.aoss == 0 ||
	    board->ipc.ipcc == 0 || board->ipc.smem == 0 || board->ipc.smem_lock == 0) {
		printf("slpi: disabled: missing rpmh/ipc blocks in SoC file\n");
		return;
	}
	rsc_phys = board->rpmh.rsc;
	aoss.phys = board->ipc.aoss;
	ipcc.phys = board->ipc.ipcc;
	smem_lock.phys = board->ipc.smem_lock;
	slpi_firmware = board->slpi.firmware;
	slpi_memory = board->slpi.memory;
	slpi_memory_size = board->slpi.memory_size;
	slpi_fastrpc_stream = board->slpi.fastrpc_stream;
	slpi_fastrpc_iova = board->slpi.fastrpc_iova;
	if (last_step == 0) {
		last_step = STEPS;
		keep = true;
		quiet = true;
		pause_ms = 0;
		listen_seconds = 1;
		new_from = STEPS + 1;
		if (kernel_thread_start(whole_thread, NULL, &thread) != KERN_SUCCESS) {
			printf("slpi: no thread: SLPI not started\n");
			return;
		}
		thread_deallocate(thread);
		tell("slpi: the sensor DSP is being brought up beside the system's start (sensors=1)\n");
		return;
	}
	if (last_step > STEPS) {
		last_step = STEPS;
	}
	keep = option("slpi_keep");
	new_from = last_step;
	PE_parse_boot_argn("slpi_new", &new_from, sizeof(new_from));
	PE_parse_boot_argn("slpi_pause", &pause_ms, sizeof(pause_ms));
	run_steps();
	if (option("slpi_return")) {
		loader_return();
	}
}
