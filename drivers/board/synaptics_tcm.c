/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Synaptics TCM (e.g. S3908) touch screen over raw I2C on two SoC pins (bit-banged via
 * board/i2c_gpio.h), feeding /dev/hakios-touch (sys/board/input.h).
 *
 * Clean-room implementation matching the Synaptics TCM v1 I2C framing:
 *   - Raw I2C read/write with no register-address prefix.
 *   - Messages begin with marker 0xa5, followed by a status/report code and 16-bit LE length.
 *   - Payloads are retrieved with a follow-up read starting with 0xa5, 0x03 (continued read),
 *     payload bytes, and padding byte 0x5a.
 *   - Boot-time REPORT_IDENTIFY (0x10) or CMD_IDENTIFY (0x02) reports mode 0x01 for app firmware.
 *   - CMD_GET_TOUCH_REPORT_CONFIG (0x25) returns the bitfield descriptor for REPORT_TOUCH (0x11).
 *   - CMD_ENABLE_REPORT (0x05) with payload { 0x11 } enables touch reports.
 *
 * Boot arguments:
 *   touchscreen=1            power, reset, identify, enable touch reports, and poll
 *   touchscreen=-1           read-only look: log pins and attempt identify without changing power/reset
 *   touch_flip=N             bit 0 mirrors X, bit 1 mirrors Y
 *   synaptics_tcm_steps=N    stop after bring-up step N (1..5) and power off
 *   synaptics_tcm_trace=1    log identify/config bytes and the first 40 touch positions
 *
 * No firmware is uploaded: the controller is expected to run its flash-resident application firmware.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

static vm_offset_t tlmm, rsc, cmd_db;

static bool leaving, busy, on_bus;
static bool started;

HAKIOS_DEFINE_SAY(!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST) && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"

#define wait_ms(ms)             hakios_wait_ms((ms), __atomic_load_n(&leaving, __ATOMIC_SEQ_CST))

static void __attribute__((unused))
tcm_wait_us(uint32_t us)
{
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}

#define TCM_CONTACTS            10
#define TCM_COORDINATE_MAX      4095
#define TCM_MAX_PAYLOAD         256
#define TCM_MARKER              0xa5
#define TCM_PADDING             0x5a

#define TCM_CMD_IDENTIFY                0x02
#define TCM_CMD_ENABLE_REPORT           0x05
#define TCM_CMD_GET_TOUCH_REPORT_CONFIG 0x25

#define TCM_STATUS_IDLE                 0x00
#define TCM_STATUS_OK                   0x01
#define TCM_STATUS_BUSY                 0x02
#define TCM_STATUS_CONTINUED_READ       0x03
#define TCM_STATUS_ERROR_MIN            0x0b
#define TCM_STATUS_ERROR_MAX            0x0f
#define TCM_STATUS_INVALID              0xff

#define TCM_REPORT_IDENTIFY             0x10
#define TCM_REPORT_TOUCH                0x11

#define TCM_MODE_APPLICATION            0x01

enum tcm_touch_code {
	TCM_TOUCH_END = 0,
	TCM_TOUCH_FOREACH_ACTIVE_OBJECT = 1,
	TCM_TOUCH_FOREACH_OBJECT = 2,
	TCM_TOUCH_FOREACH_END = 3,
	TCM_TOUCH_PAD_TO_NEXT_BYTE = 4,
	TCM_TOUCH_TIMESTAMP = 5,
	TCM_TOUCH_OBJECT_N_INDEX = 6,
	TCM_TOUCH_OBJECT_N_CLASSIFICATION = 7,
	TCM_TOUCH_OBJECT_N_X_POSITION = 8,
	TCM_TOUCH_OBJECT_N_Y_POSITION = 9,
	TCM_TOUCH_NUM_OF_ACTIVE_OBJECTS = 24,
	TCM_TOUCH_TUNING_GAUSSIAN_WIDTHS = 0x80,
	TCM_TOUCH_TUNING_SMALL_OBJECT_PARAMS = 0x81,
	TCM_TOUCH_TUNING_0D_BUTTONS_VARIANCE = 0x82,
};

#define POLL_MS                 4
#define DOWN_POLL_MS            2
#define IDLE_LOOKS              20
#define DOWN_IDLE_LOOKS         32
#define LIFT_US                 250000
#define TROUBLE_LOOKS           125
#define TROUBLE_RESETS          3
#define TROUBLE_FORGOTTEN_US    (60 * 1000000ull)
#define SUPPLY_SETTLE_MS        15
#define RESET_LOW_MS            10
#define RESET_WAIT_MS           200
#define CMD_TIMEOUT_MS          500
#define CMD_POLL_MS             10
#define IO_MILLIVOLTS           1800

/* ---- pins (TLMM) ------------------------------------------------------------------------------------- */

#define TLMM_PHYS               (hakios_board()->pins.tlmm)
#define HAKIOS_TLMM             tlmm
#include "tlmm.h"

#define WIRED                   (&hakios_board()->touch_i2c)
#define PIN_SDA                 ((unsigned)WIRED->sda)
#define PIN_SCL                 ((unsigned)WIRED->scl)
#define PIN_INT                 ((unsigned)WIRED->interrupt)
#define PIN_RESET               ((unsigned)WIRED->reset)
#define PIN_AVDD                ((unsigned)WIRED->analog_enable)
#define HAS_AVDD                (WIRED->analog_enable >= 0)
#define PIN_IOVDD               ((unsigned)WIRED->io_enable)
#define HAS_IOVDD               (WIRED->io_enable >= 0)
#define ADDRESS                 (WIRED->address)

static void
show_pin(unsigned pin, const char *what)
{
	uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));
	const char *egpio = (cfg & CFG_EGPIO_PRESENT) ?
	    ((cfg & CFG_EGPIO_ENABLE) ? " (egpio tlmm)" : " (egpio island)") : "";

	say("synaptics_tcm: gpio%u (%s): function %u, pull %u, %u mA, %s, reads %u%s\n", pin, what, (cfg >> 2) & 15, cfg & 3,
	    (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) ? (io & 2 ? "drives high" : "drives low") : "input", io & 1,
	    egpio);
}

static void
show_pins(void)
{
	say("synaptics_tcm: step 1: the pins as they were found\n");
	show_pin(PIN_SDA, "I2C data");
	show_pin(PIN_SCL, "I2C clock");
	show_pin(PIN_INT, "interrupt");
	show_pin(PIN_RESET, "reset");
	if (HAS_IOVDD) {
		show_pin(PIN_IOVDD, "1.8 V I/O supply switch");
	}
	if (HAS_AVDD) {
		show_pin(PIN_AVDD, "analog supply switch");
	}
}

/* ---- supplies (RPMh) --------------------------------------------------------------------------------- */

#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)
#define RSC_PHYS                (hakios_board()->rpmh.rsc)
#define RSC_SIZE                0x10000UL
#define sleep_us tcm_wait_us
#include "rpmh.h"
#undef sleep_us

#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

#include "cmd_db.h"

static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;

	if (db == NULL || rsc == 0) {
		say("synaptics_tcm: RPMh or its command database is not mapped\n");
		return 0;
	}
	if (!hakios_cmd_db_valid(db)) {
		say("synaptics_tcm: no command database (magic %02x %02x %02x %02x)\n", db->magic[0], db->magic[1],
		    db->magic[2], db->magic[3]);
		return 0;
	}
	return hakios_cmd_db_address(db, CMD_DB_SIZE, name);
}

static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	bool locking = !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST);
	const char *problem;

	if (locking) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc, hakios_board()->rpmh.tcs_offset, address, data, count);
	if (locking) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		say("synaptics_tcm: RPMh: %s\n", problem);
	}
	return problem == NULL;
}

static uint32_t io_supply_at, analog_supply_at;

static bool
supply_on(const char *name, uint32_t millivolts, uint32_t *asked)
{
	uint32_t base = rpmh_address(name);
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };

	if (base == 0 || (base >> 16 & 0xf) != 4) {
		say("synaptics_tcm: no RPMh regulator %s (address 0x%x)\n", name, base);
		return false;
	}
	say("synaptics_tcm: regulator %s at 0x%x: %u mV\n", name, base, millivolts);
	*asked = base;
	return rpmh_write(address, data, 3);
}

static void
supply_off(const char *name, uint32_t *asked)
{
	uint32_t address = *asked + VRM_ENABLE, off = 0;

	if (*asked == 0) {
		return;
	}
	*asked = 0;
	say("synaptics_tcm: regulator %s: vote withdrawn\n", name);
	(void)rpmh_write(&address, &off, 1);
}

/* ---- raw I2C (bit-banged) ---------------------------------------------------------------------------- */

#include "i2c_gpio.h"

static struct i2c_gpio i2c_bus;
static const char not_at_rest[] = "the I2C bus is not at rest";
static const char not_acknowledged[] = "nobody acknowledged";
static const char *failed = not_acknowledged;
static unsigned refusals_said;

static uint32_t bus_found_cfg[2], bus_found_io[2];
static bool bus_found;

static void
bus_record(void)
{
	if (__atomic_load_n(&bus_found, __ATOMIC_SEQ_CST)) {
		return;
	}
	bus_found_cfg[0] = rd(GPIO_CFG(i2c_bus.sda));
	bus_found_cfg[1] = rd(GPIO_CFG(i2c_bus.scl));
	bus_found_io[0] = rd(GPIO_IO(i2c_bus.sda));
	bus_found_io[1] = rd(GPIO_IO(i2c_bus.scl));
	__atomic_store_n(&bus_found, true, __ATOMIC_SEQ_CST);
}

static void
bus_give_back(void)
{
	for (unsigned i = 0; i < 2; i++) {
		i2c_bus.found_cfg[i] = bus_found_cfg[i];
		i2c_bus.found_io[i] = bus_found_io[i];
	}
	i2c_gpio_give_back(&i2c_bus);
	__atomic_store_n(&on_bus, false, __ATOMIC_SEQ_CST);
}

static bool
bus_take(void)
{
	bus_record();
	__atomic_store_n(&on_bus, true, __ATOMIC_SEQ_CST);
	if (i2c_gpio_take(&i2c_bus)) {
		return true;
	}
	bus_give_back();
	if (refusals_said++ < 4) {
		say("synaptics_tcm: the I2C bus is not at rest (gpio%u reads %u, gpio%u reads %u): not touched\n",
		    PIN_SDA, i2c_gpio_level(PIN_SDA), PIN_SCL, i2c_gpio_level(PIN_SCL));
	}
	failed = not_at_rest;
	return false;
}

static bool
raw_write(const uint8_t *data, unsigned count)
{
	bool ok;

	if (!bus_take()) {
		return false;
	}
	ok = i2c_gpio_raw_write(&i2c_bus, ADDRESS, data, count);
	bus_give_back();
	if (!ok) {
		failed = not_acknowledged;
	}
	return ok;
}

static bool
raw_read(uint8_t *data, unsigned count)
{
	bool ok;

	if (!bus_take()) {
		return false;
	}
	ok = i2c_gpio_raw_read(&i2c_bus, ADDRESS, data, count);
	bus_give_back();
	if (!ok) {
		failed = not_acknowledged;
	}
	return ok;
}

/* ---- TCM framing & commands -------------------------------------------------------------------------- */

static uint8_t cont_buf[TCM_MAX_PAYLOAD + 3];

static bool
tcm_read_message(uint8_t *code, uint8_t *payload, uint32_t max_payload, uint32_t *out_len)
{
	uint8_t hdr[4] = { 0 };
	uint32_t len;

	*code = 0;
	*out_len = 0;
	if (!raw_read(hdr, sizeof(hdr))) {
		return false;
	}
	if (hdr[0] != TCM_MARKER) {
		return false;
	}
	*code = hdr[1];
	len = (uint32_t)hdr[2] | ((uint32_t)hdr[3] << 8);
	if (len == 0 || *code == TCM_STATUS_IDLE || *code == TCM_PADDING) {
		return true;
	}
	if (len > TCM_MAX_PAYLOAD) {
		say("synaptics_tcm: message code 0x%02x payload %u exceeds cap %u\n", *code, len, TCM_MAX_PAYLOAD);
		return false;
	}
	if (!raw_read(cont_buf, len + 3)) {
		return false;
	}
	if (cont_buf[0] != TCM_MARKER || cont_buf[1] != TCM_STATUS_CONTINUED_READ) {
		say("synaptics_tcm: bad continued-read prefix %02x %02x for code 0x%02x len %u\n",
		    cont_buf[0], cont_buf[1], *code, len);
		return false;
	}
	if (payload != NULL && max_payload > 0) {
		uint32_t copy = len < max_payload ? len : max_payload;
		memcpy(payload, cont_buf + 2, copy);
		*out_len = copy;
	}
	return true;
}

static bool
tcm_send_cmd(uint8_t cmd, const uint8_t *arg, uint16_t arg_len, uint8_t *resp, uint32_t max_resp, uint32_t *resp_len)
{
	uint8_t pkt[3 + 16];

	if (arg_len > 16) {
		return false;
	}
	pkt[0] = cmd;
	pkt[1] = (uint8_t)(arg_len & 0xff);
	pkt[2] = (uint8_t)(arg_len >> 8);
	if (arg_len > 0) {
		memcpy(pkt + 3, arg, arg_len);
	}
	if (!raw_write(pkt, (unsigned)(3 + arg_len))) {
		say("synaptics_tcm: cmd 0x%02x write failed: %s\n", cmd, failed);
		return false;
	}
	for (unsigned elapsed = 0; elapsed < CMD_TIMEOUT_MS && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST); elapsed += CMD_POLL_MS) {
		uint8_t code = 0;
		uint32_t len = 0;

		wait_ms(CMD_POLL_MS);
		if (!tcm_read_message(&code, resp, max_resp, &len)) {
			continue;
		}
		if (code == TCM_STATUS_OK) {
			if (resp_len != NULL) {
				*resp_len = len;
			}
			return true;
		}
		if (code >= TCM_STATUS_ERROR_MIN && code <= TCM_STATUS_ERROR_MAX) {
			say("synaptics_tcm: cmd 0x%02x returned error status 0x%02x\n", cmd, code);
			return false;
		}
		if (code == TCM_STATUS_INVALID) {
			say("synaptics_tcm: cmd 0x%02x returned invalid status 0xff\n", cmd);
			return false;
		}
		/* skip STATUS_IDLE, STATUS_BUSY, and asynchronous reports (>= 0x10) */
	}
	say("synaptics_tcm: cmd 0x%02x timed out\n", cmd);
	return false;
}

/* ---- report descriptor parsing ----------------------------------------------------------------------- */

static uint8_t report_cfg[TCM_MAX_PAYLOAD];
static uint32_t report_cfg_len;

static struct { bool down; uint32_t x, y; } contact[TCM_CONTACTS];
static unsigned contacts = TCM_CONTACTS;
static uint32_t flip, trace;
static uint32_t panel_x, panel_y;
static struct { uint32_t looks, reports, bad, reads_failed, positions; } seen;

struct tcm_frame {
	uint32_t active;
	uint32_t x[TCM_CONTACTS];
	uint32_t y[TCM_CONTACTS];
};

static unsigned
fingers_down(void)
{
	unsigned down = 0;

	for (unsigned id = 0; id < TCM_CONTACTS; id++) {
		down += contact[id].down;
	}
	return down;
}

static bool
tcm_get_bits(const uint8_t *buf, uint32_t buf_len, uint32_t bit_off, uint32_t bits, uint32_t *out)
{
	uint32_t val = 0, rem = bits;
	uint32_t byte_off = bit_off / 8, sub = bit_off % 8;

	if (bits == 0 || bits > 32) {
		return false;
	}
	if (bit_off + bits > buf_len * 8) {
		*out = 0;
		return true;
	}
	while (rem > 0) {
		uint32_t avail = 8 - sub;
		uint32_t take = avail < rem ? avail : rem;
		uint32_t mask = (take == 8) ? 0xffu : ((1u << take) - 1u);
		uint32_t chunk = ((uint32_t)buf[byte_off] >> sub) & mask;

		val |= chunk << (bits - rem);
		rem -= take;
		sub = 0;
		byte_off++;
	}
	*out = val;
	return true;
}

static uint32_t
tcm_loop_bits(uint32_t start_idx)
{
	uint32_t bits = 0;

	for (uint32_t i = start_idx; i < report_cfg_len; i++) {
		uint8_t c = report_cfg[i];

		if (c == TCM_TOUCH_END || c == TCM_TOUCH_FOREACH_END) {
			break;
		}
		if (c == TCM_TOUCH_PAD_TO_NEXT_BYTE || c == TCM_TOUCH_FOREACH_ACTIVE_OBJECT ||
		    c == TCM_TOUCH_FOREACH_OBJECT) {
			continue;
		}
		if (i + 1 >= report_cfg_len) {
			break;
		}
		bits += report_cfg[++i];
	}
	return bits;
}

static bool
tcm_parse_touch_report(const uint8_t *payload, uint32_t payload_len, struct tcm_frame *frame)
{
	uint32_t idx = 0, offset = 0, next = 0, end_of_foreach = report_cfg_len, loop_bits = 0;
	uint32_t obj = 0, active_count = 0, seen_objs = 0, iters = 0;
	uint8_t status[TCM_CONTACTS] = { 0 };
	bool active_only = false, has_active_count = false;

	memset(frame, 0, sizeof(*frame));
	if (report_cfg_len == 0) {
		return false;
	}
	while (idx < report_cfg_len && iters++ < 512) {
		uint8_t code = report_cfg[idx++];
		uint32_t bits, data = 0;

		switch (code) {
		case TCM_TOUCH_END:
			goto done;
		case TCM_TOUCH_FOREACH_ACTIVE_OBJECT:
			obj = 0;
			next = idx;
			active_only = true;
			loop_bits = tcm_loop_bits(idx);
			if (loop_bits == 0 || offset + loop_bits > payload_len * 8) {
				while (idx < report_cfg_len) {
					uint8_t c = report_cfg[idx++];

					if (c == TCM_TOUCH_END) {
						goto done;
					}
					if (c == TCM_TOUCH_FOREACH_END) {
						end_of_foreach = idx;
						break;
					}
					if (c != TCM_TOUCH_PAD_TO_NEXT_BYTE && c != TCM_TOUCH_FOREACH_OBJECT &&
					    idx < report_cfg_len) {
						idx++;
					}
				}
			}
			break;
		case TCM_TOUCH_FOREACH_OBJECT:
			obj = 0;
			next = idx;
			active_only = false;
			break;
		case TCM_TOUCH_FOREACH_END:
			end_of_foreach = idx;
			if (active_only) {
				if (has_active_count) {
					seen_objs++;
					if (seen_objs < active_count) {
						idx = next;
					}
				} else if (loop_bits > 0 && offset + loop_bits <= payload_len * 8) {
					idx = next;
				}
			} else {
				obj++;
				if (obj < contacts) {
					idx = next;
				}
			}
			break;
		case TCM_TOUCH_PAD_TO_NEXT_BYTE:
			offset = (offset + 7u) & ~7u;
			break;
		case TCM_TOUCH_OBJECT_N_INDEX:
			if (idx >= report_cfg_len) {
				return false;
			}
			bits = report_cfg[idx++];
			if (!tcm_get_bits(payload, payload_len, offset, bits, &obj)) {
				return false;
			}
			offset += bits;
			break;
		case TCM_TOUCH_OBJECT_N_CLASSIFICATION:
			if (idx >= report_cfg_len) {
				return false;
			}
			bits = report_cfg[idx++];
			if (!tcm_get_bits(payload, payload_len, offset, bits, &data)) {
				return false;
			}
			if (obj < contacts) {
				status[obj] = (uint8_t)data;
			}
			offset += bits;
			break;
		case TCM_TOUCH_OBJECT_N_X_POSITION:
			if (idx >= report_cfg_len) {
				return false;
			}
			bits = report_cfg[idx++];
			if (!tcm_get_bits(payload, payload_len, offset, bits, &data)) {
				return false;
			}
			if (obj < contacts) {
				frame->x[obj] = data;
			}
			offset += bits;
			break;
		case TCM_TOUCH_OBJECT_N_Y_POSITION:
			if (idx >= report_cfg_len) {
				return false;
			}
			bits = report_cfg[idx++];
			if (!tcm_get_bits(payload, payload_len, offset, bits, &data)) {
				return false;
			}
			if (obj < contacts) {
				frame->y[obj] = data;
			}
			offset += bits;
			break;
		case TCM_TOUCH_NUM_OF_ACTIVE_OBJECTS:
			if (idx >= report_cfg_len) {
				return false;
			}
			bits = report_cfg[idx++];
			if (!tcm_get_bits(payload, payload_len, offset, bits, &data)) {
				return false;
			}
			active_count = data > contacts ? contacts : data;
			has_active_count = true;
			offset += bits;
			if (active_count == 0) {
				idx = end_of_foreach;
			}
			break;
		default:
			if (idx >= report_cfg_len) {
				return false;
			}
			bits = report_cfg[idx++];
			offset += bits;
			break;
		}
	}
done:
	for (uint32_t id = 0; id < contacts; id++) {
		if (status[id] == 1 || status[id] == 2) {
			if (frame->x[id] <= panel_x && frame->y[id] <= panel_y) {
				frame->active |= 1u << id;
			}
		}
	}
	return true;
}

static void
report(const struct tcm_frame *frame)
{
	for (uint32_t id = 0; id < contacts; id++) {
		uint32_t x, y;

		if (!(frame->active & (1u << id))) {
			if (contact[id].down) {
				hakios_touch_post(HAKIOS_TOUCH_UP, id, contact[id].x, contact[id].y);
				contact[id].down = false;
			}
			continue;
		}
		x = frame->x[id] * 65535u / panel_x;
		y = frame->y[id] * 65535u / panel_y;
		if (flip & 1) {
			x = 65535u - x;
		}
		if (flip & 2) {
			y = 65535u - y;
		}
		if (!contact[id].down) {
			if (trace && seen.positions < 40) {
				say("synaptics_tcm: finger %u down at %u, %u (of %u x %u)\n",
				    id, frame->x[id], frame->y[id], panel_x, panel_y);
			}
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, x, y);
		} else if (contact[id].x != x || contact[id].y != y) {
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, x, y);
		}
		contact[id].down = true;
		contact[id].x = x;
		contact[id].y = y;
		seen.positions++;
	}
}

static void
release(void)
{
	const struct tcm_frame nobody = { 0 };

	report(&nobody);
}

/* ---- power, reset, and identify ---------------------------------------------------------------------- */

#define KEPT_PINS               4
static unsigned pin_number[KEPT_PINS];
static uint32_t pin_found_cfg[KEPT_PINS], pin_found_io[KEPT_PINS];
static unsigned pins_kept;
static bool powered;

static void
pins_record(void)
{
	pins_kept = 0;
	pin_number[pins_kept++] = PIN_RESET;
	pin_number[pins_kept++] = PIN_INT;
	if (HAS_IOVDD) {
		pin_number[pins_kept++] = PIN_IOVDD;
	}
	if (HAS_AVDD) {
		pin_number[pins_kept++] = PIN_AVDD;
	}
	for (unsigned i = 0; i < pins_kept; i++) {
		pin_found_cfg[i] = rd(GPIO_CFG(pin_number[i]));
		pin_found_io[i] = rd(GPIO_IO(pin_number[i]));
	}
	__atomic_store_n(&powered, true, __ATOMIC_SEQ_CST);
}

static void
power_off(void)
{
	if (!__atomic_load_n(&powered, __ATOMIC_SEQ_CST)) {
		return;
	}
	gpio_output(PIN_RESET, false, PULL_NONE, 2);
	if (WIRED->analog_supply != NULL) {
		supply_off(WIRED->analog_supply, &analog_supply_at);
	}
	if (WIRED->io_supply != NULL) {
		supply_off(WIRED->io_supply, &io_supply_at);
	}
	for (unsigned i = 0; i < pins_kept; i++) {
		if (pin_number[i] != PIN_RESET) {
			wr(GPIO_IO(pin_number[i]), pin_found_io[i] & 2);
		}
		wr(GPIO_CFG(pin_number[i]), pin_found_cfg[i]);
	}
	__atomic_store_n(&powered, false, __ATOMIC_SEQ_CST);
	say("synaptics_tcm: powered off: in reset, supplies withdrawn, pins restored\n");
}

static void
reset_pulse(void)
{
	gpio_set(PIN_RESET, false);
	wait_ms(RESET_LOW_MS);
	gpio_set(PIN_RESET, true);
	wait_ms(RESET_WAIT_MS);
}

static void
log_identify(const uint8_t *id, uint32_t len)
{
	char part[17];
	uint32_t build_id = 0;
	unsigned p = 0;

	memset(part, 0, sizeof(part));
	for (unsigned i = 2; i < 18 && i < len && p < 16; i++) {
		uint8_t c = id[i];
		if (c == 0) {
			break;
		}
		part[p++] = (c >= 0x20 && c < 0x7f) ? (char)c : '.';
	}
	if (len >= 22) {
		build_id = (uint32_t)id[18] | ((uint32_t)id[19] << 8) |
		    ((uint32_t)id[20] << 16) | ((uint32_t)id[21] << 24);
	}
	say("synaptics_tcm: identify len=%u ver=0x%02x mode=0x%02x part=\"%s\" build=%u\n",
	    len, len > 0 ? id[0] : 0, len > 1 ? id[1] : 0, part, build_id);
}

static bool
identify_and_configure(bool configure)
{
	uint8_t id[64] = { 0 };
	uint8_t code = 0;
	uint32_t id_len = 0;
	bool got_id = false;

	if (tcm_read_message(&code, id, sizeof(id), &id_len) && code == TCM_REPORT_IDENTIFY && id_len >= 2) {
		got_id = true;
	}
	if (!got_id && tcm_send_cmd(TCM_CMD_IDENTIFY, NULL, 0, id, sizeof(id), &id_len) && id_len >= 2) {
		got_id = true;
	}
	if (!got_id) {
		say("synaptics_tcm: nobody answered identify at 0x%02x: %s\n", ADDRESS, failed);
		return false;
	}
	log_identify(id, id_len);
	if (id[1] != TCM_MODE_APPLICATION) {
		say("synaptics_tcm: controller is in mode 0x%02x (not application 0x01); no firmware uploaded\n", id[1]);
		return false;
	}
	if (!configure) {
		return true;
	}
	report_cfg_len = 0;
	if (!tcm_send_cmd(TCM_CMD_GET_TOUCH_REPORT_CONFIG, NULL, 0, report_cfg, sizeof(report_cfg), &report_cfg_len) ||
	    report_cfg_len == 0) {
		say("synaptics_tcm: failed to read touch report config\n");
		return false;
	}
	say("synaptics_tcm: touch report config %u bytes (first %u): %02x %02x %02x %02x %02x %02x %02x %02x\n",
	    report_cfg_len, report_cfg_len < 8 ? report_cfg_len : 8u,
	    report_cfg[0], report_cfg_len > 1 ? report_cfg[1] : 0, report_cfg_len > 2 ? report_cfg[2] : 0,
	    report_cfg_len > 3 ? report_cfg[3] : 0, report_cfg_len > 4 ? report_cfg[4] : 0,
	    report_cfg_len > 5 ? report_cfg[5] : 0, report_cfg_len > 6 ? report_cfg[6] : 0,
	    report_cfg_len > 7 ? report_cfg[7] : 0);
	if (trace && report_cfg_len > 8) {
		unsigned n = report_cfg_len < 32 ? report_cfg_len : 32u;
		char hex[128];
		unsigned pos = 0;
		for (unsigned i = 0; i < n && pos + 4 < sizeof(hex); i++) {
			pos += (unsigned)snprintf(hex + pos, sizeof(hex) - pos, "%02x ", report_cfg[i]);
		}
		say("synaptics_tcm: report_cfg: %s\n", hex);
	}
	uint8_t rep = TCM_REPORT_TOUCH;
	if (!tcm_send_cmd(TCM_CMD_ENABLE_REPORT, &rep, 1, NULL, 0, NULL)) {
		say("synaptics_tcm: CMD_ENABLE_REPORT(0x11) failed\n");
		return false;
	}
	return true;
}

static uint32_t steps = 5;
enum bring_up { READY, NO_CHIP, STEPS_MADE };

static enum bring_up
bring_up(void)
{
	show_pins();
	if (steps < 2) {
		return STEPS_MADE;
	}
	say("synaptics_tcm: step 2: hold reset low and enable supplies (io_enable=%d, io=%s, analog=%s, avdd_enable=%d)\n",
	    WIRED->io_enable, WIRED->io_supply != NULL ? WIRED->io_supply : "none",
	    WIRED->analog_supply != NULL ? WIRED->analog_supply : "none", WIRED->analog_enable);
	pins_record();
	gpio_output(PIN_RESET, false, PULL_NONE, 2);
	gpio_configure(PIN_INT, 0, PULL_NONE, 2, false);
	wait_ms(1);
	if (HAS_IOVDD) {
		gpio_output(PIN_IOVDD, true, PULL_NONE, 2);
	}
	if (WIRED->io_supply != NULL && !supply_on(WIRED->io_supply, IO_MILLIVOLTS, &io_supply_at)) {
		return NO_CHIP;
	}
	if (WIRED->analog_supply != NULL && !supply_on(WIRED->analog_supply, WIRED->analog_mv, &analog_supply_at)) {
		return NO_CHIP;
	}
	if (HAS_AVDD) {
		gpio_output(PIN_AVDD, true, PULL_NONE, 2);
	}
	wait_ms(SUPPLY_SETTLE_MS);
	if (steps < 3) {
		return STEPS_MADE;
	}
	say("synaptics_tcm: step 3: release reset after %u ms, wait %u ms\n", RESET_LOW_MS, RESET_WAIT_MS);
	reset_pulse();
	if (trace) {
		show_pin(PIN_SDA, "I2C data after power");
		show_pin(PIN_SCL, "I2C clock after power");
		show_pin(PIN_INT, "interrupt after power");
		show_pin(PIN_RESET, "reset after power");
		if (HAS_IOVDD) {
			show_pin(PIN_IOVDD, "1.8 V I/O supply switch after power");
		}
		if (HAS_AVDD) {
			show_pin(PIN_AVDD, "analog supply switch after power");
		}
	}
	if (steps < 4) {
		return STEPS_MADE;
	}
	say("synaptics_tcm: step 4: raw I2C identify on gpio%u/%u addr 0x%02x (half_bit_us=%u)\n",
	    PIN_SDA, PIN_SCL, ADDRESS, i2c_bus.half_bit_us ? i2c_bus.half_bit_us : 5);
	if (!identify_and_configure(steps >= 5)) {
		if (i2c_bus.half_bit_us > 0 && i2c_bus.half_bit_us < 5) {
			say("synaptics_tcm: retrying identify at 100 kHz (half_bit_us=5)\n");
			i2c_bus.half_bit_us = 5;
			if (!identify_and_configure(steps >= 5)) {
				return NO_CHIP;
			}
		} else {
			return NO_CHIP;
		}
	}
	return steps < 5 ? STEPS_MADE : READY;
}

static void
look(void)
{
	uint32_t reset_cfg = rd(GPIO_CFG(PIN_RESET)), reset_io = rd(GPIO_IO(PIN_RESET));

	say("synaptics_tcm: touchscreen=-1: read-only probe\n");
	show_pins();
	if ((reset_cfg & CFG_OUTPUT) && !(reset_io & 2)) {
		say("synaptics_tcm: chip held in reset as found (gpio%u low)\n", PIN_RESET);
	}
	(void)identify_and_configure(false);
	say("synaptics_tcm: touchscreen=-1: nothing powered, configured, or written\n");
}

/* ---- thread ------------------------------------------------------------------------------------------ */

static bool looking_only;
static struct { unsigned failures, resets; uint64_t last_good_us, last_failure_us; } trouble;

static bool
begin(void)
{
	__atomic_store_n(&busy, true, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
		return false;
	}
	return true;
}

static void
done(void)
{
	__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
}

static void
heard(uint64_t now)
{
	trouble.failures = 0;
	trouble.last_good_us = now;
	if (trouble.resets != 0 && now - trouble.last_failure_us >= TROUBLE_FORGOTTEN_US) {
		trouble.resets = 0;
	}
}

static bool
poll_once(unsigned tick)
{
	uint8_t payload[TCM_MAX_PAYLOAD];
	uint8_t code = 0;
	uint32_t len = 0;
	bool pending = !gpio_get(PIN_INT), down = fingers_down() != 0;
	uint64_t now;

	if (!pending && tick % (down ? DOWN_IDLE_LOOKS : IDLE_LOOKS) != 0) {
		return true;
	}
	for (unsigned drained = 0; drained < 4; drained++) {
		seen.looks++;
		bool got = tcm_read_message(&code, payload, sizeof(payload), &len);
		now = now_us();
		if (!got) {
			seen.bad++;
			seen.reads_failed++;
			trouble.last_failure_us = now;
			if (seen.bad <= 4) {
				say("synaptics_tcm: read failed: %s\n", failed);
			}
			if (down && now - trouble.last_good_us >= LIFT_US) {
				release();
			}
			if (++trouble.failures >= TROUBLE_LOOKS) {
				release();
				say("synaptics_tcm: %u failed looks in a row; resets %u/%u\n",
				    trouble.failures, trouble.resets, TROUBLE_RESETS);
				if (trouble.resets++ >= TROUBLE_RESETS) {
					return false;
				}
				reset_pulse();
				if (!identify_and_configure(true)) {
					return false;
				}
				trouble.failures = 0;
			}
			return true;
		}
		heard(now);
		if (code == TCM_REPORT_TOUCH && len > 0) {
			struct tcm_frame frame;
			if (tcm_parse_touch_report(payload, len, &frame)) {
				seen.reports++;
				report(&frame);
			} else {
				seen.bad++;
				if (seen.bad <= 4) {
					say("synaptics_tcm: unparsed touch report len=%u\n", len);
				}
			}
		} else {
			break;
		}
		if (gpio_get(PIN_INT)) {
			break;
		}
	}
	if (tick % (60 * 1000 / POLL_MS) == 0) {
		say("synaptics_tcm: %u reports in %u looks (%u bad, %u read failures), %u positions; int=%s\n",
		    seen.reports, seen.looks, seen.bad, seen.reads_failed, seen.positions,
		    gpio_get(PIN_INT) ? "high" : "low");
	}
	return true;
}

static void
synaptics_tcm_thread(__unused void *parameter, __unused wait_result_t result)
{
	bool supplied = WIRED->io_supply != NULL || WIRED->analog_supply != NULL;
	enum bring_up made;

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (tlmm == 0) {
		say("synaptics_tcm: TLMM could not be mapped\n");
		thread_terminate(current_thread());
		return;
	}
	if (looking_only) {
		if (begin()) {
			look();
			done();
		}
		thread_terminate(current_thread());
		return;
	}
	if (supplied) {
		rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
		cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	}
	if (!begin()) {
		thread_terminate(current_thread());
		return;
	}
	if (supplied && (rsc == 0 || cmd_db == 0)) {
		say("synaptics_tcm: RPMh or cmd_db could not be mapped\n");
		made = NO_CHIP;
	} else {
		made = bring_up();
	}
	if (made != READY) {
		if (made == STEPS_MADE) {
			say("synaptics_tcm: stopping here (synaptics_tcm_steps=%u)\n", steps);
		} else {
			say("synaptics_tcm: touch screen unavailable\n");
		}
		power_off();
		done();
		thread_terminate(current_thread());
		return;
	}
	done();
	say("synaptics_tcm: step 5: touch screen ready, %u x %u, %u fingers; polling gpio%u every %u ms\n",
	    panel_x, panel_y, contacts, PIN_INT, POLL_MS);
	trouble.last_good_us = now_us();
	for (unsigned tick = 1; begin(); tick++) {
		if (!poll_once(tick)) {
			release();
			say("synaptics_tcm: stopped: the chip does not come back\n");
			power_off();
			done();
			break;
		}
		done();
		wait_ms(fingers_down() ? DOWN_POLL_MS : POLL_MS);
	}
	thread_terminate(current_thread());
}

void
hakios_synaptics_tcm_init(void)
{
	const struct hakios_board *b = hakios_board();
	int32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	looking_only = enabled == -1;
	if (b == NULL || b->pins.tlmm == 0) {
		say("synaptics_tcm: disabled: no pins { } in SoC file\n");
		return;
	}
	if (WIRED->sda == WIRED->scl || WIRED->address == 0 || WIRED->interrupt == WIRED->reset) {
		say("synaptics_tcm: disabled: invalid touch-i2c { }\n");
		return;
	}
	if ((WIRED->io_supply != NULL || WIRED->analog_supply != NULL) && (b->rpmh.cmd_db == 0 || b->rpmh.rsc == 0)) {
		say("synaptics_tcm: disabled: touch-i2c { } names a supply without rpmh { }\n");
		return;
	}
	if (WIRED->analog_supply != NULL && WIRED->analog_mv == 0) {
		say("synaptics_tcm: disabled: analog-supply without analog-millivolts\n");
		return;
	}
	contacts = WIRED->contacts;
	panel_x = WIRED->max_x;
	panel_y = WIRED->max_y;
	if (contacts == 0 || contacts > TCM_CONTACTS || panel_x == 0 || panel_y == 0 ||
	    panel_x > TCM_COORDINATE_MAX || panel_y > TCM_COORDINATE_MAX) {
		say("synaptics_tcm: disabled: invalid contacts %u / coords %u x %u\n", contacts, panel_x, panel_y);
		return;
	}
	i2c_bus.sda = PIN_SDA;
	i2c_bus.scl = PIN_SCL;
	{
		uint32_t i2c_us = 1;
		if (PE_parse_boot_argn("touch_i2c_us", &i2c_us, sizeof(i2c_us)) && i2c_us >= 1 && i2c_us <= 10) {
			i2c_bus.half_bit_us = (uint8_t)i2c_us;
		} else {
			i2c_bus.half_bit_us = 1;
		}
	}
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	PE_parse_boot_argn("synaptics_tcm_trace", &trace, sizeof(trace));
	PE_parse_boot_argn("synaptics_tcm_steps", &steps, sizeof(steps));
	if (steps == 0) {
		say("synaptics_tcm: synaptics_tcm_steps=0: nothing is done\n");
		return;
	}
	__atomic_store_n(&started, true, __ATOMIC_SEQ_CST);
	if (kernel_thread_start(synaptics_tcm_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		__atomic_store_n(&started, false, __ATOMIC_SEQ_CST);
		say("synaptics_tcm: cannot start thread\n");
	}
}

void
hakios_synaptics_tcm_quiesce(void)
{
	unsigned clocks = 0;

	if (!__atomic_load_n(&started, __ATOMIC_SEQ_CST)) {
		return;
	}
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	for (unsigned i = 0; i < 100 && __atomic_load_n(&busy, __ATOMIC_SEQ_CST); i++) {
		spin_us(1000);
	}
	if (tlmm == 0) {
		return;
	}
	if (__atomic_load_n(&on_bus, __ATOMIC_SEQ_CST)) {
		i2c_gpio_stop(&i2c_bus);
		bus_give_back();
		if (!i2c_gpio_level(PIN_SDA) || !i2c_gpio_level(PIN_SCL)) {
			bool came_back = i2c_gpio_unwedge(&i2c_bus, &clocks);
			bus_give_back();
			if (came_back) {
				say("synaptics_tcm: at the run's end: bus recovered after %u clocks\n", clocks);
			} else {
				say("synaptics_tcm: at the run's end: THE I2C BUS IS NOT AT REST (gpio%u=%u gpio%u=%u)\n",
				    PIN_SDA, i2c_gpio_level(PIN_SDA), PIN_SCL, i2c_gpio_level(PIN_SCL));
			}
		} else {
			say("synaptics_tcm: at the run's end: cut-off transfer ended, bus at rest\n");
		}
	}
	if (__atomic_load_n(&powered, __ATOMIC_SEQ_CST)) {
		say("synaptics_tcm: at the run's end: %u reports in %u looks\n", seen.reports, seen.looks);
	}
	power_off();
}
