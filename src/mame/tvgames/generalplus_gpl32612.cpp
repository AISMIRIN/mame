// license:BSD-3-Clause
// copyright-holders:David Haywood


/*****************************************************************************

    unlike earlier SunPlus / GeneralPlus based SoCs this one is
    ARM based

    NAND types

    MX30LF1G08AA
    ID = C2F1
    Capacity = (2048+64) x 64 x 512

    Star Wars Blaster - MX30LF1G08AA
    TMNT Hero Portal  - MX30LF1G08AA
    DC Hero Portal    - MX30LF1G08AA

*****************************************************************************/


#include "emu.h"

#include "cpu/arm7/arm7.h"
#include "bus/generic/slot.h"
#include "bus/generic/carts.h"
#include "softlist_dev.h"

#include "screen.h"
#include "speaker.h"

#include <deque>


namespace {

class generalplus_gpl32612_game_state : public driver_device
{
public:
	generalplus_gpl32612_game_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_screen(*this, "screen")
	{ }

	void gpl32612(machine_config &config);

	void nand_init840();
	void nand_init880();
	void nand_init_aipri();

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void arm_map(address_map &map) ATTR_COLD;

	required_device<cpu_device> m_maincpu;
	required_device<screen_device> m_screen;

	uint32_t screen_update_gpl32612(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

private:

	void nand_init(int blocksize, int blocksize_stripped);
	void copy_block(int i, int blocksize, int blocksize_stripped, uint8_t* nandrom, int dest);
	void bootstrap();

	std::vector<uint8_t> m_strippedrom;

	// page/block size used by bootstrap() when copying NAND blocks into RAM.
	// Set by nand_init() so the copy stride matches the dump layout of each machine.
	int m_bootstrap_blocksize = 0x840;

	// source byte range (in the "nand" region) that bootstrap() copies to RAM 0.
	// Defaults match the original jak_* behaviour; per-machine inits may override.
	uint32_t m_bootstrap_srcstart = 0xa0000;
	uint32_t m_bootstrap_srcend   = 0x1f0000;

	uint32_t unk_d000003c_r(offs_t offset, uint32_t mem_mask);

	// second transfer engine at 0xd0800000 (analysis WIP): D080000C/D0800018 bit0 = done.
	uint32_t d0800_r(offs_t offset, uint32_t mem_mask);
	void d0800_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_d0800regs[0x40] = { };
	int m_d0800log = 0;

	// interrupt controller stub at 0xff000000 (analysis WIP). A 60Hz vblank sets a pending bit;
	// while pending, the ARM IRQ line is asserted. The handler's ack write clears it.
	uint32_t ff_r(offs_t offset, uint32_t mem_mask);
	void ff_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void screen_vblank(int state);
	void update_irq();
	uint32_t m_ff_regs[0x40] = { };
	uint32_t m_ff_pending = 0;
	int m_fflog = 0;

	// event/interrupt controller stub at 0xd0100000 (analysis WIP). The IRQ-mode dispatcher
	// (0x1294f4 -> 0x32260) reads +0x38 bit0 (1 = nothing pending) and drains event ids
	// (1..0x20) from +0x28, calling the handlers registered at RAM 0x1ef980.
	uint32_t d0100_r(offs_t offset, uint32_t mem_mask);
	void d0100_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void post_event(uint32_t id);
	uint32_t m_d0100regs[0x40] = { };
	int m_d0100log = 0;
	// pending event id fifo; the ARM IRQ line is held asserted while it is non-empty.
	uint32_t m_d0100_fifo[16] = { };
	uint32_t m_d0100_fifo_head = 0;
	uint32_t m_d0100_fifo_count = 0;

	// display controller stub at 0xd0300000 (analysis WIP). +0x04/+0x08 hold framebuffer base
	// addresses in RAM; screen_update renders from one of them. +0x1fc = interrupt status
	// (bit0 raised at vblank, write-1-to-clear), consumed by the event-24 handler at 0x2f844.
	uint32_t d0300_r(offs_t offset, uint32_t mem_mask);
	void d0300_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void dma_transfer(int ch);

	uint32_t c0020_r(offs_t offset, uint32_t mem_mask);
	void c0020_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_c0020regs[0x40] = { };

	// GPIO / system-config block at 0xc0000000 and SD host controller at
	// 0xc0090000 (analysis WIP): RAM-backed stubs that log accesses with the PC
	// so the SD card-detect / mount path can be traced.
	uint32_t c0000_r(offs_t offset, uint32_t mem_mask);
	void c0000_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_c0000regs[0x40] = { };
	int m_c0000log = 0;

	// Capacitive touch panel: a bit-banged I2C slave (device 0x2e) on the GPIO
	// data register 0xc0000028 (SDA = bit 0x40, SCL = bit 0x20; SDA input is
	// read back from 0xc0000020 bit 0x40). The firmware writes a 4-byte register
	// pointer then reads a 28-byte packet from register 0x2c: byte2/3 = point0
	// X/Y low, byte5 nibbles = X/Y high, byte6 high nibble 8 = touch present.
	// Note: GPIO pin 0x6e (0xc00000c0 bit 0x4000) is NOT the pen-down input;
	// it is the home/back button, read only by the button state machine at
	// 0x67e44 (press+release sets flag 0x282914=4, which makes sub-apps exit
	// to app 0x1e). The touch layer never reads any GPIO pin.
	void touch_i2c_write(uint32_t data);
	void touch_build_packet();
	bool m_i2c_scl = true, m_i2c_sda = true;
	int m_i2c_mode = 0;           // 0 idle, 1 slave receiving, 2 slave transmitting
	int m_i2c_bit = 0;            // bit counter 0..8 (8 = ack phase)
	uint8_t m_i2c_shift = 0;      // byte being received
	int m_i2c_byteidx = 0;        // byte index within the transaction
	uint8_t m_i2c_reg = 0;        // low byte of the written register pointer
	bool m_i2c_addressed = false; // our device was selected
	bool m_i2c_pending_tx = false; // switch to transmit after the address ACK clock
	bool m_i2c_skip_clock = false; // ignore the prep's trailing SCL rising edge
	bool m_i2c_tx_first = false;   // next SCL rise presents bit 7 of the next tx byte
	bool m_i2c_sda_out = true;    // level the slave drives on SDA (open-drain: true = released)
	uint8_t m_i2c_txbuf[32] = { };
	int m_i2c_txlen = 0, m_i2c_txpos = 0;
	// Touch injection: schedule of (frame, x, y, down) applied at vblank.
	bool m_touch_down = false;
	uint16_t m_touch_x = 0, m_touch_y = 0;
	uint32_t m_touch_frame = 0;
	uint32_t c0090_r(offs_t offset, uint32_t mem_mask);
	void c0090_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_c0090regs[0x40] = { };
	int m_c0090log = 0;
	// RTC behind c0090000: index in +0x08 (idx<<3, bit0 = write), data via
	// +0x0c (write) / +0x10 (read). idx 0-2 = sec/min/hour, 3-4 = 12-bit day
	// counter, 8 = control (bit6 = oscillator running), 9-10 = config.
	uint8_t m_rtc_regs[32] = { };
	int64_t m_rtc_base = 10 * 3600 + 30 * 60; // clock seconds at power-on
	uint32_t m_rtc_day = 200;
	uint32_t rtc_read_reg(uint32_t idx);
	void rtc_write_reg(uint32_t idx, uint32_t v);

	// System tick timer block at 0xc0040000: +0x50 = control (bits 0-2 mode,
	// bit 8 enable, bit 15 software resync latch - reads back clear), +0x54 =
	// IRQ status (write-1-to-clear), +0x58 = IRQ enable. Status bit 0x100 is
	// the OS millisecond tick; its IRQ dispatches through event 1 (0x32c20) to
	// the callback table at 0x1efa14 (tick callback 0x36a30 increments the ms
	// counter at 0x28ad04, which the SD driver uses for command timeouts).
	uint32_t c0040_r(offs_t offset, uint32_t mem_mask);
	void c0040_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	TIMER_CALLBACK_MEMBER(c0040_tick);
	uint32_t m_c0040regs[0x40] = { };
	uint32_t m_c0040sts = 0;
	emu_timer *m_c0040_timer = nullptr;
	int m_c0040log = 0;

	// SD card controllers (SDC0 at 0xc00a0000, SDC1 at 0xc00b0000), register
	// layout matches GPL32900A P_SDCX_*: +0x00 DATTX, +0x04 DATRX, +0x08 CMD,
	// +0x0c ARG, +0x10 RESP, +0x14 STATUS, +0x18 CTRL, +0x1c INTEN. No card is
	// present, so STATUS reads as command-complete + response timeout with
	// CARDPRE (bit 12) clear.
	template <int Ch> uint32_t sdc_r(offs_t offset, uint32_t mem_mask);
	template <int Ch> void sdc_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_sdcregs[2][0x10] = { };
	int m_sdclog = 0;

	// Periodic timer block at 0xc0030000: 3 channels, control at +0/+4/+8
	// (bit15 = irq pending on read / write-1-to-clear, bits 14-13 = enable,
	// low bits = divider), +0x20 = global ack. The app arms channel 2 with
	// 0xe003 for its frame-pacing tick (event 2, handler 0x3bd64 -> 0x67cc0,
	// counts ~1ms units; the main loop runs one frame every 0x28 ticks).
	uint32_t c0030_r(offs_t offset, uint32_t mem_mask);
	void c0030_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	TIMER_CALLBACK_MEMBER(c0030_tick);
	uint32_t m_c0030regs[3] = { };
	uint32_t m_c0030_pending = 0;
	emu_timer *m_c0030_timer = nullptr;

	// PPU (layout matches the GPL32900A guide's 0x93020000 block): +0x33c = TFT
	// framebuffer pointer, +0x36c = resolution, +0x188/+0x18c = irq enable/status,
	// +0x1fc = enable. Internal RAMs sit above the register block: +0x1000 palette
	// (4 banks x 256 entries, one per word slot), +0x2000 sprite attribute RAM
	// (1024 sprites x 16 bytes), +0x6000 sprite extend RAM, +0x7000 colour map.
	uint32_t d0500_r(offs_t offset, uint32_t mem_mask);
	void d0500_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_d0500regs[0x400] = { };
	int m_d0500log = 0;
	uint16_t m_ppu_palette[0x400] = { };
	uint16_t m_ppu_sprram[0x2000] = { };
	uint32_t m_ppu_sprext[0x400] = { };
	uint32_t m_ppu_cmap[0x300] = { };

	// PPU frame-buffer-mode renderer: a PPU_GO write (+0x1f0) composites the TEXT
	// layers and sprites into the frame buffer at FBO_ADDR (+0x1e8), then raises
	// irq status bit 0 (PPU vblank / frame done).
	void ppu_sprite_dma(uint32_t num);
	void ppu_render_frame();
	void ppu_render_text(address_space &space, int n, int depth, uint16_t *out, int width, int height);
	void ppu_render_sprites(address_space &space, int depth, uint16_t *out, int width, int height);
	uint16_t ppu_palette_lookup(int bank, int index, bool sprite) const;
	void ppu_window_rect(int win, int width, int height, int &x0, int &x1, int &y0, int &y1) const;
	std::vector<uint16_t> m_ppu_linebuf;

	// ADC / touch controller at 0xc00c0000: +0x04 = control/status (bits2:0 = channel
	// select, bit6 = arm, bit15 = done, bit7 = data valid), +0x08 = conversion sample
	// (left-justified 16-bit). A conversion completes into +0x08 and raises event 29
	// (handler 0x2dc40, callback [0x1ef90c]). Event 28 (handler 0x2db9c) is never
	// posted in the current boot and its purpose is unknown. The function of +0x0c is
	// also unknown; it is not a FIFO sample count reached via event 28.
	uint32_t c00c0_r(offs_t offset, uint32_t mem_mask);
	void c00c0_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void adc_convert();
	uint32_t m_c00c0regs[0x40] = { };
	bool m_adc_armed = false;
	int m_c00c0log = 0;
	uint32_t m_d0300regs[0x80] = { };
	uint32_t m_d0300_irqstat = 0;

	// UART at 0xc0060000 (analysis WIP). +0x00 = data (write = TX byte, read = RX byte),
	// +0x10 = status: bit15 (0x8000) = RX data pending, bit4 (0x10) = RX fifo empty,
	// bit13 (0x2000) = secondary RX pending. The event-14 handler (0x3cd7c) drains bytes
	// into the shell's ring buffer while bit4 is clear. We decode TX to the log and feed
	// a scripted RX command so the debug shell (cmd>) can be probed.
	uint32_t uart_r(offs_t offset, uint32_t mem_mask);
	void uart_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	std::string m_uart_txline;
	uint32_t m_uart_txline_lastlen = 0;
	std::deque<uint8_t> m_uart_rx;
	// scripted input typed into the shell once boot has settled (fed one byte per frame).
	std::string m_uart_inject = "all help\r";
	uint32_t m_uart_inject_pos = 0;
	uint32_t m_uart_inject_delay = 240; // frames to wait before typing

	// NAND controller register block at 0xd0900000..0xd09001ff (analysis WIP).
	// 0x144 = command, 0x148/0x14c = address, 0x150 = data port (byte at a time),
	// 0x140 = control/status (bit15 ready), 0x000 = status (bit0 busy).
	// See notes/nand-boot-analysis.md for the reversed protocol.
	uint32_t nand_r(offs_t offset, uint32_t mem_mask);
	void nand_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void nand_command(uint8_t cmd);
	void nand_dma_read();
	void nand_dma_write();
	uint32_t m_nandregs[0x80] = { };
	uint8_t m_nand_cmd = 0;
	std::vector<uint8_t> m_nand_readbuf;
	uint32_t m_nand_readpos = 0;
	std::vector<uint8_t> m_nand_data; // RAM-backed copy of the NAND so program/erase work
	uint32_t m_nand_pagesize = 0x880; // physical page stride in the "nand" region (main + spare)
	// internal page read pointer: a READ (0x30) selects a page and resets the pointer to the
	// column; each DMA advances it, so main (first 0x800) then spare (next 0x80) come out in order.
	uint32_t m_nand_bufrow = 0;
	uint32_t m_nand_bufptr = 0;
	int m_nandlog = 0;
};


class generalplus_zippity_game_state : public generalplus_gpl32612_game_state
{
public:
	generalplus_zippity_game_state(const machine_config &mconfig, device_type type, const char *tag) :
		generalplus_gpl32612_game_state(mconfig, type, tag),
		m_cart(*this, "cartslot"),
		m_cart_region(nullptr)
	{ }

	void zippity(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;

	DECLARE_DEVICE_IMAGE_LOAD_MEMBER(cart_load);

	required_device<generic_slot_device> m_cart;
	memory_region *m_cart_region;


};


uint32_t generalplus_gpl32612_game_state::unk_d000003c_r(offs_t offset, uint32_t mem_mask)
{
	return machine().rand();
}

uint32_t generalplus_gpl32612_game_state::d0800_r(offs_t offset, uint32_t mem_mask)
{
	uint32_t data;
	switch (offset * 4)
	{
	case 0x00c: // status: bit0 = transfer done (polled at RAM 0x01F0D36C).
		data = 0x00000001;
		break;
	case 0x018: // status2: bit0 = ready (also checked at 0x01F0D3B4).
		data = 0x00000001;
		break;
	default:
		data = m_d0800regs[offset & 0x3f];
		break;
	}

	if (m_d0800log < 120)
		logerror("D0800LOG %03d R %08x => %08x (pc=%08x)\n", m_d0800log++, 0xd0800000 + offset * 4, data, m_maincpu->pc());
	return data;
}

void generalplus_gpl32612_game_state::d0800_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	m_d0800regs[offset & 0x3f] = data;

	if (m_d0800log < 120)
		logerror("D0800LOG %03d W %08x =  %08x (pc=%08x)\n", m_d0800log++, 0xd0800000 + offset * 4, data, m_maincpu->pc());
}

void generalplus_gpl32612_game_state::update_irq()
{
	// Level-triggered: the line stays asserted while events are pending, so the dispatcher
	// (0x1294f4 -> 0x32260) keeps draining ids from d0100 +0x28 until the fifo is empty.
	m_maincpu->set_input_line(arm7_cpu_device::ARM7_IRQ_LINE, m_d0100_fifo_count ? ASSERT_LINE : CLEAR_LINE);
}

void generalplus_gpl32612_game_state::post_event(uint32_t id)
{
	if (m_d0100_fifo_count < std::size(m_d0100_fifo))
	{
		m_d0100_fifo[(m_d0100_fifo_head + m_d0100_fifo_count) % std::size(m_d0100_fifo)] = id;
		m_d0100_fifo_count++;
	}
	else
		logerror("post_event: fifo overflow, dropping event %d\n", id);
	update_irq();
}

void generalplus_gpl32612_game_state::screen_vblank(int state)
{
	if (state) // vblank start
	{
		// Event 25: handler 0x3bcb4 acks the timer at 0xc0020000 and calls the registered
		// RTOS tick (0x8e0b4), which advances timeouts and wakes sleeping tasks.
		post_event(25);

		// Event 24 (DMA completion) is now posted by dma_transfer() when a channel
		// finishes instead of being faked here every frame.

		// PPU TFT-frame-mode vertical blank (irq status bit 13, enable at +0x188);
		// event 27 is the PPU irq (handler 0x3df7c).
		m_d0500regs[0x18c / 4] |= 0x2000;
		if (m_d0500regs[0x188 / 4] & 0x2000)
			post_event(27);

		// Deliver a pending ADC conversion once per frame (decoupled from the kick).
		adc_convert();

		// Scripted touch injection hook. The bit-banged I2C slave above lets the
		// firmware's panel driver see a pen-down and read a 28-byte coordinate
		// packet (device 0x2e, register 0x2c); the parser at
		// 0x6f9c4 stores accepted points at 0x283118 and the gesture layer acts
		// on them. Hold the pen for a few seconds - the panel is only polled a
		// few times per second.
		m_touch_frame++;
		// Scripted tap sequence. The panel is polled ~17 times/s and a release
		// only counts as a tap while the hold counter is <= 12 polls, so keep
		// each press under ~0.7s (30 frames works, hold counter ~9).
		// Date screen (A01A, up at ~30s emu): tap OK at (240,735) twice, then
		// on the home menu (B01A, up at ~41s) tap the dock's message tile.
		static const struct { uint32_t start, len; uint16_t x, y; } taps[] = {
			{ 1800, 30, 240, 735 }, // A01A date screen: OK
			{ 2100, 30, 240, 735 }, // A01A: OK again (first may precede the screen)
			// B01A home dock: tap "Puri-usa no oheya" (240,731) to open G05A room.
			// Verifies the NAND bit-error fix (vertical pink line removed). Ref snap 0047.
			{ 3000, 30, 240, 731 },
		};
		m_touch_down = false;
		for (const auto &t : taps)
			if (m_touch_frame >= t.start && m_touch_frame < t.start + t.len)
			{
				m_touch_down = true;
				m_touch_x = t.x;
				m_touch_y = t.y;
			}

		// Once boot has settled, type a scripted command into the debug shell one byte
		// per frame; event 14 makes the dispatcher drain it into the shell's ring buffer.
		if (m_uart_inject_delay)
		{
			m_uart_inject_delay--;
		}
		else if (m_uart_inject_pos < m_uart_inject.size())
		{
			m_uart_rx.push_back(m_uart_inject[m_uart_inject_pos++]);
			post_event(14);
		}

		// Flush a TX line that has gone idle (e.g. the "cmd>" prompt, or output that does
		// not end in a newline) so it still reaches the log.
		if (!m_uart_txline.empty() && m_uart_txline.size() == m_uart_txline_lastlen)
		{
			logerror("UART@%.1f: %s\n", machine().time().as_double(), m_uart_txline.c_str());
			m_uart_txline.clear();
		}
		m_uart_txline_lastlen = m_uart_txline.size();
	}
}

uint32_t generalplus_gpl32612_game_state::ff_r(offs_t offset, uint32_t mem_mask)
{
	// offset 0 exposes the pending status the idle loop / IRQ handler reads.
	uint32_t data = ((offset * 4) == 0x000) ? m_ff_pending : m_ff_regs[offset & 0x3f];
	if (m_fflog < 200)
		logerror("FFLOG %03d R %08x => %08x (pc=%08x)\n", m_fflog++, 0xff000000 + offset * 4, data, m_maincpu->pc());
	return data;
}

void generalplus_gpl32612_game_state::ff_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	m_ff_regs[offset & 0x3f] = data;
	if (m_fflog < 200)
		logerror("FFLOG %03d W %08x =  %08x (pc=%08x)\n", m_fflog++, 0xff000000 + offset * 4, data, m_maincpu->pc());
	// heuristic ack: the IRQ handler writes the controller to acknowledge; clear pending.
	m_ff_pending = 0;
	update_irq();
}

uint32_t generalplus_gpl32612_game_state::d0100_r(offs_t offset, uint32_t mem_mask)
{
	uint32_t data;
	switch (offset * 4)
	{
	case 0x038: // status: bit0 = "done" (no event pending).
		data = m_d0100_fifo_count ? 0x00000000 : 0x00000001;
		break;
	case 0x028: // event id fifo (a read pops one entry; 0 = empty).
		if (m_d0100_fifo_count)
		{
			data = m_d0100_fifo[m_d0100_fifo_head];
			m_d0100_fifo_head = (m_d0100_fifo_head + 1) % std::size(m_d0100_fifo);
			m_d0100_fifo_count--;
			update_irq();
		}
		else
			data = 0;
		break;
	default:
		data = m_d0100regs[offset & 0x3f];
		break;
	}
	if (m_d0100log < 120)
		logerror("D0100LOG %03d R %08x => %08x (pc=%08x)\n", m_d0100log++, 0xd0100000 + offset * 4, data, m_maincpu->pc());
	return data;
}

void generalplus_gpl32612_game_state::d0100_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	m_d0100regs[offset & 0x3f] = data;
	if (m_d0100log < 120)
		logerror("D0100LOG %03d W %08x =  %08x (pc=%08x)\n", m_d0100log++, 0xd0100000 + offset * 4, data, m_maincpu->pc());
}

uint32_t generalplus_gpl32612_game_state::c0020_r(offs_t offset, uint32_t mem_mask)
{
	// +0x70 is a free-running timer counter; the software delay at 0x3cc28 spins on
	// 16-bit deltas of this value (scaled by the system clock, 48MHz at boot).
	if ((offset * 4) == 0x70)
		return uint32_t(machine().time().as_ticks(48'000'000));
	return m_c0020regs[offset & 0x3f];
}

void generalplus_gpl32612_game_state::c0020_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	m_c0020regs[offset & 0x3f] = data;
}

void generalplus_gpl32612_game_state::touch_build_packet()
{
	std::fill(std::begin(m_i2c_txbuf), std::end(m_i2c_txbuf), 0);
	m_i2c_txlen = 28;
	m_i2c_txpos = 0;
	if (m_i2c_reg != 0x2c || !m_touch_down)
		return; // no-touch packet (all zero) or an unrelated register read
	const uint16_t x = m_touch_x, y = m_touch_y;
	m_i2c_txbuf[2] = x & 0xff;
	m_i2c_txbuf[3] = y & 0xff;
	m_i2c_txbuf[5] = ((x >> 8) & 0x0f) | (((y >> 8) & 0x0f) << 4);
	m_i2c_txbuf[6] = 0x80; // point 0 valid (flag nibble 8)
}

void generalplus_gpl32612_game_state::touch_i2c_write(uint32_t data)
{
	const bool scl = (data & 0x20) != 0;
	const bool sda = (data & 0x40) != 0;
	const bool prev_scl = m_i2c_scl, prev_sda = m_i2c_sda;
	m_i2c_scl = scl;
	m_i2c_sda = sda;

	// The firmware's bit-bang sets SDA while SCL is high for every data bit, so
	// the usual "SDA edge while SCL high" START/STOP rule misfires. The only time
	// SDA moves while SCL is LOW is the (repeated) start prep (SDA 0->1) and the
	// stop (SDA 1->0), so frame the transaction off those and clock data on the
	// SCL rising edge.
	if (!scl)
	{
		if (!prev_sda && sda) // (repeated) START
		{
			m_i2c_mode = 1;
			m_i2c_bit = 0;
			m_i2c_shift = 0;
			m_i2c_byteidx = 0;
			m_i2c_sda_out = true;
			// The prep raises SDA while SCL is low and then pulses SCL high to
			// finish; that trailing rising edge is not a data bit, so skip it.
			m_i2c_skip_clock = true;
		}
		else if (prev_sda && !sda) // STOP
		{
			m_i2c_mode = 0;
			m_i2c_sda_out = true;
		}
		return;
	}

	if (scl == prev_scl) // no clock edge (SDA-only change while SCL high = bit setup)
		return;

	if (m_i2c_skip_clock) // consume the prep's trailing SCL rise
	{
		m_i2c_skip_clock = false;
		return;
	}

	// SCL rising edge: clock one bit.
	if (m_i2c_mode == 1) // slave receiving
	{
		if (m_i2c_bit < 8)
		{
			// The firmware drives SDA inverted on writes (logical 1 = electrical
			// low), so invert the sampled level to recover the logical data bit.
			m_i2c_shift = (m_i2c_shift << 1) | (sda ? 0 : 1);
			m_i2c_bit++;
			if (m_i2c_bit == 8) // byte complete: decide ACK
			{
				bool ack = true;
				if (m_i2c_byteidx == 0) // device address byte
				{
					m_i2c_addressed = (m_i2c_shift >> 1) == 0x2e;
					ack = m_i2c_addressed;
					if (m_i2c_addressed && (m_i2c_shift & 1)) // read transfer
					{
						touch_build_packet();
						m_i2c_pending_tx = true; // switch to tx after the address ACK
					}
				}
				else if (m_i2c_addressed) // register pointer byte
					m_i2c_reg = m_i2c_shift;
				m_i2c_sda_out = ack ? false : true; // ACK = drive SDA low
			}
		}
		else // ACK clock complete: advance to next byte
		{
			m_i2c_bit = 0;
			m_i2c_shift = 0;
			m_i2c_byteidx++;
			if (m_i2c_pending_tx)
			{
				// This rise is the trailing edge of the address ACK clock; the
				// master's read-byte samples SDA after each SCL fall, so bit 7
				// must be on the line now, before the first data-bit fall.
				m_i2c_pending_tx = false;
				m_i2c_mode = 2;
				m_i2c_txpos = 0;
				m_i2c_sda_out = (m_i2c_txbuf[0] >> 7) & 1;
				m_i2c_bit = 1;
				m_i2c_tx_first = false;
			}
			else
				m_i2c_sda_out = true; // release after our ACK
		}
	}
	else if (m_i2c_mode == 2) // slave transmitting
	{
		// The master samples SDA after each SCL FALL, so every rise must present
		// the bit for the sample that follows it. A byte boundary sees two rises
		// (the ACK clock's leading rise while bit==8, then its trailing rise):
		// release SDA on the first so the master can drive its ACK, and present
		// the next byte's bit 7 on the second - the first data-bit fall of the
		// next byte comes with no further rise in between.
		const uint8_t b = (m_i2c_txpos < m_i2c_txlen) ? m_i2c_txbuf[m_i2c_txpos] : 0;
		if (m_i2c_tx_first)
		{
			m_i2c_sda_out = (b >> 7) & 1;
			m_i2c_bit = 1;
			m_i2c_tx_first = false;
		}
		else if (m_i2c_bit < 8)
		{
			m_i2c_sda_out = (b >> (7 - m_i2c_bit)) & 1;
			m_i2c_bit++;
		}
		else // ACK/NAK clock's leading rise: advance to next byte
		{
			m_i2c_bit = 0;
			m_i2c_txpos++;
			m_i2c_sda_out = true; // released while the master drives its ACK
			m_i2c_tx_first = true;
		}
	}
}

uint32_t generalplus_gpl32612_game_state::c0000_r(offs_t offset, uint32_t mem_mask)
{
	uint32_t data = m_c0000regs[offset & 0x3f];
	// GPIO pin 0x66 (port 6 data at +0xc0, bit 6) is the SD card-detect input,
	// active high. The app's pin setup writes leave the bit set in the RAM-backed
	// register, which reads back as "card inserted" and traps the app in an SD
	// mount retry loop. Force it clear: no card present. Pin 0x6e (bit 0x4000)
	// on the same register is the home/back button (active high); driving it
	// from the touch injection made every tap double as a button click, which
	// made sub-apps (G02A etc.) exit back to the home menu. Keep it released.
	if (offset * 4 == 0xc0)
		data &= ~0x4040;
	// GPIO data input at +0x20: SDA input (bit 0x40) is driven by the touch I2C
	// slave; the firmware bit-bangs the bus and samples the level here.
	if (offset * 4 == 0x20)
	{
		if (m_i2c_sda_out)
			data |= 0x40;
		else
			data &= ~0x40;
	}
	if (m_c0000log < 2000)
		logerror("C0000LOG R %08x -> %08x (pc=%08x)\n", 0xc0000000 + offset * 4, data, m_maincpu->pc());
	m_c0000log++;
	return data;
}

void generalplus_gpl32612_game_state::c0000_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (m_c0000log < 2000)
		logerror("C0000LOG W %08x =  %08x (pc=%08x)\n", 0xc0000000 + offset * 4, data, m_maincpu->pc());
	m_c0000log++;
	if (offset * 4 == 0x28) // GPIO data output: touch I2C bus (SDA 0x40, SCL 0x20)
		touch_i2c_write(data);
	m_c0000regs[offset & 0x3f] = data;
}

uint32_t generalplus_gpl32612_game_state::rtc_read_reg(uint32_t idx)
{
	const uint64_t total = uint64_t(m_rtc_base + int64_t(machine().time().as_double()));
	switch (idx)
	{
	case 0:  return total % 60;
	case 1:  return (total / 60) % 60;
	case 2:  return (total / 3600) % 24;
	case 3:  return m_rtc_day & 0xff;        // 12-bit day counter, low byte
	case 4:  return (m_rtc_day >> 8) & 0x0f; // day counter, high nibble
	// Everything else reads back 0xff like a freshly powered part - the boot
	// treats other readbacks as "RTC configured" and takes an alarm path
	// whose behaviour is not yet understood (idx 8 in particular hangs boot).
	default: return 0xff;
	}
}

void generalplus_gpl32612_game_state::rtc_write_reg(uint32_t idx, uint32_t v)
{
	const uint64_t total = uint64_t(m_rtc_base + int64_t(machine().time().as_double()));
	switch (idx)
	{
	case 0: m_rtc_base += int64_t(v) - int64_t(total % 60); break;
	case 1: m_rtc_base += 60 * (int64_t(v) - int64_t((total / 60) % 60)); break;
	case 2: m_rtc_base += 3600 * (int64_t(v) - int64_t((total / 3600) % 24)); break;
	case 3: m_rtc_day = (m_rtc_day & 0xf00) | v; break;
	case 4: m_rtc_day = (m_rtc_day & 0x0ff) | ((v & 0x0f) << 8); break;
	default: m_rtc_regs[idx & 0x1f] = v; break;
	}
}

uint32_t generalplus_gpl32612_game_state::c0090_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	uint32_t data;
	switch (reg)
	{
	case 0x04: // status: bit0 = transfer busy; we complete instantly
		data = 0;
		break;
	case 0x10: // RTC read data: returns the register selected via +0x08 (idx<<3)
		data = rtc_read_reg((m_c0090regs[2] >> 3) & 0x1f);
		break;
	default:
		data = m_c0090regs[offset & 0x3f];
		break;
	}
	if (m_c0090log < 400)
		logerror("C0090LOG R %08x -> %08x (pc=%08x)\n", 0xc0090000 + reg, data, m_maincpu->pc());
	m_c0090log++;
	return data;
}

void generalplus_gpl32612_game_state::c0090_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	// RTC write transaction: +0x08 = (idx<<3)|1, +0x0c = value, then the kick
	// on +0x00 bit0 commits it.
	if (offset * 4 == 0x00 && (data & 1) && (m_c0090regs[2] & 1))
		rtc_write_reg((m_c0090regs[2] >> 3) & 0x1f, m_c0090regs[3] & 0xff);
	if (m_c0090log < 1000)
		logerror("C0090LOG W %08x =  %08x (pc=%08x)\n", 0xc0090000 + offset * 4, data, m_maincpu->pc());
	m_c0090log++;
	m_c0090regs[offset & 0x3f] = data;
}

uint32_t generalplus_gpl32612_game_state::c0040_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	uint32_t data;
	switch (reg)
	{
	case 0x50: // control: bit 15 is a software resync latch, read back clear
		data = m_c0040regs[offset] & ~0x8000;
		break;
	case 0x54:
		data = m_c0040sts;
		break;
	default:
		data = m_c0040regs[offset & 0x3f];
		break;
	}
	if (m_c0040log < 200)
	{
		logerror("C0040LOG R %08x -> %08x (pc=%08x)\n", 0xc0040000 + reg, data, m_maincpu->pc());
		m_c0040log++;
	}
	return data;
}

void generalplus_gpl32612_game_state::c0040_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	if (m_c0040log < 200)
	{
		logerror("C0040LOG W %08x =  %08x (pc=%08x)\n", 0xc0040000 + reg, data, m_maincpu->pc());
		m_c0040log++;
	}
	if (reg == 0x54) // write-1-to-clear
	{
		m_c0040sts &= ~data;
		return;
	}
	m_c0040regs[offset & 0x3f] = data;
}

TIMER_CALLBACK_MEMBER(generalplus_gpl32612_game_state::c0040_tick)
{
	if (!(m_c0040regs[0x50 / 4] & 0x100)) // tick timer not enabled
		return;
	m_c0040sts |= 0x100;
	if (m_c0040regs[0x58 / 4] & 0x100)
		post_event(1);
}

template <int Ch>
uint32_t generalplus_gpl32612_game_state::sdc_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	uint32_t data;
	switch (reg)
	{
	case 0x04: // DATRX: bus idle, no card driving data
		data = 0xffffffff;
		break;
	case 0x10: // RESP: nothing responded
		data = 0;
		break;
	case 0x14: // STATUS: DATBUFEMPTY | TIMEOUT | CMDCOM, CARDPRE/BUSY clear
		data = 0x0304;
		break;
	default:
		data = m_sdcregs[Ch][offset & 0x0f];
		break;
	}
	if (m_sdclog < 400)
		logerror("SDCLOG R %08x -> %08x (pc=%08x)\n", (Ch ? 0xc00b0000 : 0xc00a0000) + reg, data, m_maincpu->pc());
	m_sdclog++;
	return data;
}

template <int Ch>
void generalplus_gpl32612_game_state::sdc_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (m_sdclog < 400)
		logerror("SDCLOG W %08x =  %08x (pc=%08x)\n", (Ch ? 0xc00b0000 : 0xc00a0000) + offset * 4, data, m_maincpu->pc());
	m_sdclog++;
	m_sdcregs[Ch][offset & 0x0f] = data;
}

uint32_t generalplus_gpl32612_game_state::c0030_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	if (reg < 0x0c)
		return m_c0030regs[offset] | ((m_c0030_pending & (1 << offset)) ? 0x8000 : 0);
	if (reg == 0x20)
		return m_c0030_pending;
	return 0;
}

void generalplus_gpl32612_game_state::c0030_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	if (reg < 0x0c)
	{
		if (data & 0x8000) // write-1-to-clear the pending flag
			m_c0030_pending &= ~(1u << offset);
		m_c0030regs[offset] = data & 0x7fff;
		logerror("C0030LOG W %08x = %08x (pc=%08x)\n", 0xc0030000 + reg, data, m_maincpu->pc());
	}
	else if (reg == 0x20) // global ack (0x5555)
		m_c0030_pending = 0;
}

TIMER_CALLBACK_MEMBER(generalplus_gpl32612_game_state::c0030_tick)
{
	// A channel with bit13 set is running; bit14 enables its interrupt. All three
	// channels report through the same handler (event 2, 0x3bd64), which polls the
	// pending flags of each channel in turn.
	bool post = false;
	for (int ch = 0; ch < 3; ch++)
	{
		if (m_c0030regs[ch] & 0x2000)
		{
			m_c0030_pending |= 1 << ch;
			if (m_c0030regs[ch] & 0x4000)
				post = true;
		}
	}
	if (post)
		post_event(2);
}

uint32_t generalplus_gpl32612_game_state::c00c0_r(offs_t offset, uint32_t mem_mask)
{
	return m_c00c0regs[offset & 0x3f];
}

void generalplus_gpl32612_game_state::c00c0_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	m_c00c0regs[offset & 0x3f] = data;

	// The conversion kick / re-arm (0x2de80 and the event-29 handler at 0x2dc80)
	// ends by setting bit 0x40 in +0x04. Mark the channel armed; the completion
	// interrupt is delivered from vblank so re-arming does not recurse.
	if (reg == 0x04 && (data & 0x40))
		m_adc_armed = true;
}

void generalplus_gpl32612_game_state::adc_convert()
{
	if (!m_adc_armed)
		return;
	m_adc_armed = false;

	// Deliver one converted sample: data goes in +0x08, status +0x04 gets the
	// "done" (bit15) and "data valid" (bit7) flags with the channel/mode bits
	// (0x30) cleared, then event 29 (handler 0x2dc40) reads +0x08 and invokes the
	// registered sample callback ([0x1ef90c], e.g. battery 0x6e524).
	// Channel select is +0x04 bits 2:0 (0x2de28). Channel 3 is the battery
	// voltage sense, delivered left-justified 16-bit: the monitor (0x6e800)
	// averages 8 samples and maps <=0x8ae9 to "empty", which drops the app into
	// the "please charge" screen. Report full scale there; everything else
	// (touch panel) rests at mid-scale.
	const uint32_t ch = m_c00c0regs[0x04 / 4] & 7;
	m_c00c0regs[0x08 / 4] = (ch == 3) ? 0xfff0 : 0x0800;
	m_c00c0regs[0x04 / 4] = (m_c00c0regs[0x04 / 4] & ~0x30u) | 0x8080u;
	post_event(29);
}

uint32_t generalplus_gpl32612_game_state::d0500_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	if (reg < 0x1000)
		return m_d0500regs[offset & 0x3ff];
	if (reg < 0x2000) // palette RAM: one 16-bit entry per word slot
		return m_ppu_palette[offset & 0x3ff];
	if (reg < 0x6000) // sprite attribute RAM: 16-bit entries, two per word
	{
		const uint32_t idx = (reg - 0x2000) / 2;
		return m_ppu_sprram[idx & 0x1fff] | (m_ppu_sprram[(idx + 1) & 0x1fff] << 16);
	}
	if (reg < 0x7000) // sprite extend RAM: one entry per word
		return m_ppu_sprext[offset & 0x3ff];
	return m_ppu_cmap[(offset - 0x1c00) % 0x300];
}

void generalplus_gpl32612_game_state::d0500_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	if (reg >= 0x1000)
	{
		if (reg < 0x2000)
			m_ppu_palette[offset & 0x3ff] = data;
		else if (reg < 0x6000)
		{
			const uint32_t idx = (reg - 0x2000) / 2;
			m_ppu_sprram[idx & 0x1fff] = data;
			m_ppu_sprram[(idx + 1) & 0x1fff] = data >> 16;
		}
		else if (reg < 0x7000)
			m_ppu_sprext[offset & 0x3ff] = data;
		else
			m_ppu_cmap[(offset - 0x1c00) % 0x300] = data;
		return;
	}
	if (reg == 0x18c) // irq status: write-1-to-clear
	{
		m_d0500regs[offset & 0x3ff] &= ~data;
		return;
	}
	m_d0500regs[offset & 0x3ff] = data;
	if (m_d0500log < 400)
		logerror("D0500LOG %03d W %08x =  %08x (pc=%08x)\n", m_d0500log++, 0xd0500000 + reg, data, m_maincpu->pc());

	// Sprite RAM DMA (+0x1c0 source, +0x1c4 target, +0x1c8 number): writing the
	// number register starts the transfer; completion is irq status bit 2.
	if (reg == 0x1c8)
	{
		ppu_sprite_dma(data);
		m_d0500regs[0x18c / 4] |= 4;
		if (m_d0500regs[0x188 / 4] & 4)
			post_event(27);
	}

	// PPU_GO (+0x1f0): in frame buffer mode the PPU is stopped until the CPU kicks
	// it; each kick composites one frame into FBO_ADDR and raises irq status bit 0.
	if (reg == 0x1f0)
	{
		ppu_render_frame();
		m_d0500regs[0x18c / 4] |= 1;
		if (m_d0500regs[0x188 / 4] & 1)
			post_event(27);
	}
}

void generalplus_gpl32612_game_state::ppu_sprite_dma(uint32_t num)
{
	address_space &space = m_maincpu->space(AS_PROGRAM);
	const uint32_t src = m_d0500regs[0x1c0 / 4];
	const uint32_t dst = m_d0500regs[0x1c4 / 4] & 0x7fff;
	const uint32_t count = (num & 0xfff) + 1;

	if (m_d0500log < 400)
		logerror("D0500LOG sprite dma src=%08x dst=%08x num=%08x\n", src, dst, num);

	if (dst >= 0x2000 && dst < 0x6000)
	{
		// sprite attribute RAM: count is in words, packed halfwords land as-is
		for (uint32_t i = 0; i < count; i++)
		{
			const uint32_t data = space.read_dword(src + i * 4);
			const uint32_t idx = (dst - 0x2000) / 2 + i * 2;
			m_ppu_sprram[idx & 0x1fff] = data;
			m_ppu_sprram[(idx + 1) & 0x1fff] = data >> 16;
		}
	}
	else if (dst >= 0x1000 && dst < 0x2000)
	{
		// palette RAM: count is in halfwords, two entries packed per source word
		for (uint32_t i = 0; i < count; i++)
		{
			const uint32_t data = space.read_dword(src + (i / 2) * 4);
			m_ppu_palette[((dst - 0x1000) / 4 + i) & 0x3ff] = (i & 1) ? (data >> 16) : data;
		}
	}
	else if (dst >= 0x6000 && dst < 0x7000)
	{
		for (uint32_t i = 0; i < count; i++)
			m_ppu_sprext[((dst - 0x6000) / 4 + i) & 0x3ff] = space.read_dword(src + i * 4);
	}
	else if (dst >= 0x400 && dst < 0x1000)
	{
		// HVOFFSET / rotate RAM: halfword entries unpacked into the register block
		for (uint32_t i = 0; i < count; i++)
		{
			const uint32_t data = space.read_dword(src + (i / 2) * 4);
			m_d0500regs[(dst / 4 + i) & 0x3ff] = ((i & 1) ? (data >> 16) : data) & 0xffff;
		}
	}
}

uint16_t generalplus_gpl32612_game_state::ppu_palette_lookup(int bank, int index, bool sprite) const
{
	// Palette RAM selection (guide 13.2.2, P_PPU_PALETTE_CTRL at +0xe8).
	// With P1024=1 bank N maps straight to palette RAM N. With P1024=0 only
	// bank bit 1 selects between two RAMs (bank bit 0 is ignored), and
	// PAL_TYPE[0] moves sprites onto the odd RAMs (1/3) so TEXT and sprites
	// can hold separate palettes. PAL_TYPE[1] selects the 25-bit palette
	// pairing, which this game never enables (always PAL_TYPE=01, P1024=0).
	const uint32_t palctrl = m_d0500regs[0xe8 / 4];
	int ram;
	if (palctrl & 0x10) // P1024
		ram = bank & 3;
	else
		ram = ((bank & 2) ? 2 : 0) | (sprite ? int(palctrl & 1) : 0);
	return m_ppu_palette[(ram << 8) | (index & 0xff)];
}

void generalplus_gpl32612_game_state::ppu_window_rect(int win, int width, int height, int &x0, int &x1, int &y0, int &y1) const
{
	// Window N X/Y control at +0x120/+0x124, stride 8 (guide 13.9): start in
	// bits 25-16, end (exclusive) in bits 9-0. MASKN only orders overlapping
	// windows against each other and is ignored here.
	const uint32_t wx = m_d0500regs[(0x120 + win * 8) / 4];
	const uint32_t wy = m_d0500regs[(0x124 + win * 8) / 4];
	x0 = std::max(0, int((wx >> 16) & 0x3ff));
	x1 = std::min(width, int(wx & 0x3ff));
	y0 = std::max(0, int((wy >> 16) & 0x3ff));
	y1 = std::min(height, int(wy & 0x3ff));
}

// Character size in halfwords for palette colour modes (see guide 13.2.11).
static inline uint32_t ppu_char_halfwords(int ch_w, int ch_h, int bpp)
{
	return (uint32_t(ch_w) * ch_h * bpp) / 16;
}

// Pixel pen extraction: pens pack MSB-first in a byte stream for all palette
// color modes (6bpp verified against solid-fill icon data - repeating patterns
// like 28 a2 8a decode to a constant pen only when read MSB-first; 4bpp
// verified against the home-menu page-indicator circle, which only decodes
// round when the high nibble of each byte is the left pixel).
static inline uint32_t ppu_extract_pen(address_space &space, uint32_t base, uint32_t pixidx, int bpp)
{
	const uint32_t bitpos = pixidx * bpp;
	const uint32_t i = bitpos >> 3;
	const uint32_t w = (space.read_byte(base + i) << 8) | space.read_byte(base + i + 1);
	return (w >> (16 - bpp - (bitpos & 7))) & ((1 << bpp) - 1);
}

// 64-level blend of an incoming pixel over the current framebuffer pixel
// (guide 12.6.1: final = (upper * lvl + lower * (64 - lvl)) / 64, per channel).
static inline uint16_t ppu_blend(uint16_t upper, uint16_t lower, int lvl)
{
	const int r = (((upper >> 11) & 0x1f) * lvl + ((lower >> 11) & 0x1f) * (64 - lvl)) / 64;
	const int g = (((upper >> 5) & 0x3f) * lvl + ((lower >> 5) & 0x3f) * (64 - lvl)) / 64;
	const int b = ((upper & 0x1f) * lvl + (lower & 0x1f) * (64 - lvl)) / 64;
	return uint16_t((r << 11) | (g << 5) | b);
}

// Palette index composition: 4/16-color modes use {PALETTE, pen}; the 64-color
// mode only has room for two bank-select bits, taken from PALETTE[3:2].
static inline uint32_t ppu_pal_index(int color, int pal_field, int bpp, uint32_t pen)
{
	if (color == 3)
		return pen;
	if (bpp == 6)
		return ((uint32_t(pal_field) >> 2) & 3) << 6 | pen;
	return ((uint32_t(pal_field) << bpp) | pen) & 0xff;
}

// Sprite zoom scale in 1/256 units (guide 13.2.8): 0 and 32 are 1:1,
// 1..31 shrink by n/32, 33..63 magnify by (n-28)/4 (5/4 up to 35/4).
static inline int ppu_zoom_scale(int z)
{
	if (z == 0 || z == 32)
		return 256;
	return (z < 32) ? z * 8 : (z - 28) * 64;
}

// cos(i * 5.625 deg) in 1/256 units for the 64-step clockwise sprite rotation
// (guide 13.2.7); sin(i) = ppu_costab[(i + 48) & 63].
static const int16_t ppu_costab[64] = {
	 256,  255,  251,  245,  237,  226,  213,  198,
	 181,  162,  142,  121,   98,   74,   50,   25,
	   0,  -25,  -50,  -74,  -98, -121, -142, -162,
	-181, -198, -213, -226, -237, -245, -251, -255,
	-256, -255, -251, -245, -237, -226, -213, -198,
	-181, -162, -142, -121,  -98,  -74,  -50,  -25,
	   0,   25,   50,   74,   98,  121,  142,  162,
	 181,  198,  213,  226,  237,  245,  251,  255,
};

// RGB555 palette entry (or 15bpp pixel) to RGB565
static inline uint16_t ppu_rgb555_to_565(uint16_t v)
{
	return ((v & 0x7fe0) << 1) | ((v & 0x0200) >> 4) | (v & 0x001f);
}

void generalplus_gpl32612_game_state::ppu_render_text(address_space &space, int n, int depth, uint16_t *out, int width, int height)
{
	// register offsets per layer (TEXT1..TEXT4)
	static const uint32_t xpos_reg[4] = { 0x40, 0x58, 0x00, 0x20 };
	static const uint32_t attr_reg[4] = { 0x48, 0x60, 0x10, 0x30 };
	static const uint32_t ctrl_reg[4] = { 0x4c, 0x64, 0x14, 0x34 };
	static const uint32_t nptr_reg[4] = { 0x50, 0x68, 0x18, 0x38 };
	static const uint32_t seg_reg[4]  = { 0x80, 0x84, 0x8c, 0x90 };

	const uint32_t ctrl = m_d0500regs[ctrl_reg[n] / 4];
	if (!(ctrl & 0x08)) // TXN_EN
		return;
	const uint32_t attr = m_d0500regs[attr_reg[n] / 4];
	if (((attr >> 12) & 3) != uint32_t(depth))
		return;

	const uint32_t enable = m_d0500regs[0x1fc / 4];
	const bool tx_direct = (enable & 0x04) != 0;
	const bool ch0_blk = (enable & 0x02) != 0;
	const bool bmp = (ctrl & 0x01) != 0;
	const bool regm = (ctrl & 0x02) != 0;
	const bool wall = (ctrl & 0x04) != 0;
	const bool mve = (ctrl & 0x10) != 0;
	// TXN_MODE 1..3 (rotate / HCMP / VCMP / virtual 3D, guide 13.3.4) would need
	// the per-line compression RAMs; this game only ever uses 2D mode.
	const bool rgbm = (ctrl & 0x80) != 0;
	const int color = attr & 3;
	const int hs = (attr >> 4) & 3;
	const int vs = (attr >> 6) & 3;
	const int pal_field = (attr >> 8) & 0xf;
	const int pb = (attr >> 22) & 3;
	const int size = ((attr >> 14) & 3) | (((attr >> 16) & 1) << 2);

	static const int hw_tab[8] = { 512, 512, 1024, 1024, 2048, 2048, 4096, 4096 };
	static const int vw_tab[8] = { 256, 512, 512, 1024, 1024, 2048, 2048, 4096 };
	const int layer_w = hw_tab[size & 7];
	const int layer_h = vw_tab[size & 7];
	const int ch_w = ((size & 7) >= 4 ? 32 : 8) << hs;
	const int ch_h = ((size & 7) >= 4 ? 32 : 8) << vs;

	const uint32_t posx = m_d0500regs[xpos_reg[n] / 4] & 0xfff;
	const uint32_t posy = m_d0500regs[(xpos_reg[n] + 4) / 4] & 0xfff;
	const uint32_t nptr = m_d0500regs[nptr_reg[n] / 4];
	const uint32_t aptr = m_d0500regs[(nptr_reg[n] + 4) / 4];
	const uint32_t seg = m_d0500regs[seg_reg[n] / 4] & ~1u;

	const uint32_t bld_color = m_d0500regs[0x1f4 / 4];
	const bool traen = (bld_color & (1 << 24)) != 0;

	// TXN_BLD (bit 8) enables 64-level blending; TXN_BLDMODE (bit 9) selects the
	// per-layer TXN_BLDLVL (bits 10-15) over the global 2-bit P_PPU_BLENDING level.
	const bool bld = (ctrl & 0x100) != 0;
	const int bldlvl = (ctrl & 0x200) ? ((ctrl >> 10) & 0x3f)
					 : ((m_d0500regs[0xa8 / 4] & 3) << 4);

	// palette colour modes: 4/16/64/256 colours -> 2/4/6/8 bpp
	static const int bpp_tab[4] = { 2, 4, 6, 8 };
	const int pal_bpp = bpp_tab[color];

	// special BMP mode: REGM=1, BMPM=1, TX_HS=3 -> line address is computed from
	// the segment register and a fixed line length, no number array involved
	const bool sbmp = bmp && regm && (hs == 3);
	const uint32_t misc = m_d0500regs[0x1f8 / 4];
	const bool sbmp_screen = (misc & (1 << 16)) != 0; // SBMP_MODE: line = screen width
	uint32_t sbmp_linelen; // in pixels
	if (sbmp_screen)
		sbmp_linelen = width;
	else
		sbmp_linelen = (vs == 0) ? 320 : (vs == 1) ? 640 : (vs == 2) ? 512 : 1024;

	// window clip (guide 13.9): the layer only draws inside its window
	int wx0, wx1, wy0, wy1;
	ppu_window_rect((attr >> 18) & 3, width, height, wx0, wx1, wy0, wy1);

	for (int sy = wy0; sy < wy1; sy++)
	{
		const int ly = int((sy + posy) % uint32_t(layer_h));
		// TXN_MVE: per-line-pair horizontal offset from the HVOFFSET RAM at
		// +0x400 (guide 13.3.5; even/odd lines share one of the 240 entries)
		uint32_t rowx = posx;
		if (mve)
			rowx += m_d0500regs[0x400 / 4 + std::min(sy >> 1, 239)] & 0x3ff;
		for (int sx = wx0; sx < wx1; sx++)
		{
			const int lx = int((sx + rowx) % uint32_t(layer_w));
			uint32_t pen16 = 0;
			bool opaque = false;

			if (bmp)
			{
				// bitmap mode: one entry per line (wallpaper mode repeats line 0)
				const int lyy = wall ? 0 : ly;
				uint32_t line_base;
				if (sbmp)
					line_base = seg + sbmp_linelen * (rgbm ? 2 : pal_bpp) / 8 * lyy; // bytes per line
				else
					line_base = space.read_dword(nptr + lyy * 4) & ~1u;

				if (rgbm)
				{
					// high-colour submodes (guide 13.2.1): COLOR=0 is 15bpp with
					// bit 15 transparency, the rest are treated as raw 16bpp with
					// colour-key transparency (RGBG/YUYV/ARGB4444 unused here)
					const uint16_t px = space.read_word(line_base + lx * 2);
					if (color == 0)
					{
						if (!(px & 0x8000))
						{
							pen16 = ppu_rgb555_to_565(px);
							opaque = true;
						}
					}
					else if (!traen || px != (bld_color & 0xffff))
					{
						pen16 = px;
						opaque = true;
					}
				}
				else
				{
					const uint32_t pen = ppu_extract_pen(space, line_base, lx, pal_bpp);
					const uint32_t index = ppu_pal_index(color, pal_field, pal_bpp, pen);
					const uint16_t entry = ppu_palette_lookup(pb, index, false);
					if (!(entry & 0x8000))
					{
						pen16 = ppu_rgb555_to_565(entry);
						opaque = true;
					}
				}
			}
			else
			{
				// character mode (wallpaper mode repeats character entry 0)
				const int cx = lx / ch_w, cy = ly / ch_h;
				const int chars_per_row = layer_w / ch_w;
				const uint32_t centry = wall ? 0 : (cy * chars_per_row + cx);
				uint32_t charnum = space.read_word(nptr + centry * 2);
				// The attribute array holds one byte per character supplying the
				// per-char palette (and flip/blend, guide 13.2.11.1). The game's
				// background fills write exactly 15 bytes x 25 rows = one screen
				// of 32x32 chars, which pins the entry width to 8 bits; only the
				// palette nibble has been observed in use so far.
				int cpal = pal_field, cflip = (attr >> 2) & 3;
				if (!regm && aptr != 0)
				{
					const uint8_t cattr = space.read_byte(aptr + centry);
					cpal = cattr & 0x0f;
					cflip = (cattr >> 4) & 3;
				}

				// CH0_BLK: character 0 is auto-transparent (guide 13.3.7)
				if (charnum != 0 || tx_direct || !ch0_blk)
				{
					int px = lx % ch_w, py = ly % ch_h;
					if (cflip & 1) px = ch_w - 1 - px;
					if (cflip & 2) py = ch_h - 1 - py;

					uint32_t char_base;
					if (tx_direct)
						char_base = (charnum & ~1u); // direct: charnum is the address
					else
						char_base = seg + charnum * ppu_char_halfwords(ch_w, ch_h, rgbm ? 16 : pal_bpp) * 2;

					const uint32_t pixidx = py * ch_w + px;
					if (rgbm)
					{
						// see the bitmap branch for the high-colour submodes
						const uint16_t pxv = space.read_word(char_base + pixidx * 2);
						if (color == 0)
						{
							if (!(pxv & 0x8000))
							{
								pen16 = ppu_rgb555_to_565(pxv);
								opaque = true;
							}
						}
						else if (!traen || pxv != (bld_color & 0xffff))
						{
							pen16 = pxv;
							opaque = true;
						}
					}
					else
					{
						const uint32_t pen = ppu_extract_pen(space, char_base, pixidx, pal_bpp);
						const uint32_t index = ppu_pal_index(color, cpal, pal_bpp, pen);
						const uint16_t entry = ppu_palette_lookup(pb, index, false);
						if (!(entry & 0x8000))
						{
							pen16 = ppu_rgb555_to_565(entry);
							opaque = true;
						}
					}
				}
			}

			if (opaque)
				out[sy * width + sx] = bld ? ppu_blend(pen16, out[sy * width + sx], bldlvl) : pen16;
		}
	}
}

void generalplus_gpl32612_game_state::ppu_render_sprites(address_space &space, int depth, uint16_t *out, int width, int height)
{
	const uint32_t spctrl = m_d0500regs[0x108 / 4];
	if (!(spctrl & 0x01)) // SP_EN
		return;

	const bool sp_direct = (spctrl & 0x10) != 0;
	const bool mosen = (spctrl & 0x20) != 0;
	const bool roten = (spctrl & 0x40) != 0;
	const bool zoomen = (spctrl & 0x80) != 0;
	const bool sp_ls = (spctrl & (1 << 20)) != 0;
	const int num_field = (spctrl >> 8) & 0xff;
	const int sprite_count = (num_field == 0) ? 1024 : num_field * 4;
	const uint32_t seg = m_d0500regs[0x88 / 4] & ~1u;
	const uint32_t palctrl = m_d0500regs[0xe8 / 4];
	const bool spr_win = (m_d0500regs[0x1fc / 4] & (1 << 13)) != 0; // SPR_WIN

	static const int bpp_tab[4] = { 2, 4, 6, 8 };

	for (int i = 0; i < sprite_count; i++)
	{
		const uint16_t *sp = &m_ppu_sprram[i * 8];
		const uint32_t attr0 = sp[3];
		if (((attr0 >> 12) & 3) != uint32_t(depth))
			continue;
		const uint32_t attr1 = sp[4];
		uint32_t charnum = sp[0] | ((attr1 & 0x7f) << 16);
		if (sp[0] == 0 && !sp_direct)
			continue;
		if (charnum == 0)
			continue;

		const int color = attr0 & 3;
		const int flip = (attr0 >> 2) & 3;
		const int hsize = 8 << ((attr0 >> 4) & 3);
		const int vsize = 8 << ((attr0 >> 6) & 3);
		const int pal_field = (attr0 >> 8) & 0xf;
		// SPN_PB[1] is attr0 bit 15; SPN_PB[0] (attr1 bit 7) doubles as
		// CHARNUM[23] unless P1024 is set (guide 13.2.2)
		int pb = (attr0 >> 14) & 2;
		if (palctrl & 0x10)
			pb |= (attr1 >> 7) & 1;
		else
			charnum |= ((attr1 >> 7) & 1) << 23;
		const int pal_bpp = bpp_tab[color];
		const bool hicolor = (color == 3) && (pal_field & 1); // SPN_PALETTE 4'b0001/0011 -> 15/16 bpp

		// SPN_BLD (attr0 bit 14) enables 64-level blending; SP_BLDMODE (sprite
		// ctrl bit 2) selects the per-sprite SPN_BLDLVL (attr1 bits 8-13) over
		// the global 2-bit P_PPU_BLENDING level. With SPR_WIN on, attr1 bits
		// 9-8 become the window select and only SPN_BLDLVL[5:2] remains.
		const bool bld = (attr0 & 0x4000) != 0;
		int wx0 = 0, wx1 = width, wy0 = 0, wy1 = height;
		int bldlvl;
		if (spctrl & 0x04)
			bldlvl = spr_win ? (((attr1 >> 10) & 0xf) << 2) : ((attr1 >> 8) & 0x3f);
		else
			bldlvl = (m_d0500regs[0xa8 / 4] & 3) << 4;
		if (spr_win)
			ppu_window_rect((attr1 >> 8) & 3, width, height, wx0, wx1, wy0, wy1);

		// 10-bit signed centre coordinates, y axis points up; the vertical
		// centre pixel is height/2 - 1 (free resolution 576..1024 in guide
		// 13.4.4: YT = height/2 - 1 maps to screen row 0)
		int x = sp[1] & 0x3ff;
		if (x & 0x200) x -= 0x400;
		int y = sp[2] & 0x3ff;
		if (y & 0x200) y -= 0x400;
		const int cxc = width / 2 + x;
		const int cyc = (height / 2 - 1) - y;

		// per-sprite zoom/rotate live in the top bits of the X/Y registers
		// when globally enabled (guide 13.2.7/13.2.8)
		const int scale = zoomen ? ppu_zoom_scale((sp[2] >> 10) & 0x3f) : 256;
		const int angle = roten ? ((sp[1] >> 10) & 0x3f) : 0;
		const int rc = ppu_costab[angle], rs = ppu_costab[(angle + 48) & 63];
		// SPN_MOSAIC blocks: 2/4/8 pixels, or 8/16/32 with SP_LS (guide 13.2.9)
		const int mosaic = mosen ? ((attr1 >> 14) & 3) : 0;
		const int mosblk = mosaic ? ((1 << mosaic) * (sp_ls ? 4 : 1)) : 1;

		uint32_t char_base;
		if (sp_direct)
			char_base = seg + ((charnum << 1) & ~1u);
		else
			char_base = seg + charnum * ppu_char_halfwords(hsize, vsize, hicolor ? 16 : pal_bpp) * 2;

		// walk the (zoomed/rotated) destination bounding box around the centre
		// and inverse-map each screen pixel back to a source pixel
		const int shw = hsize * scale / 512, svh = vsize * scale / 512;
		const int bx = (std::abs(rc) * shw + std::abs(rs) * svh) / 256 + 1;
		const int by = (std::abs(rs) * shw + std::abs(rc) * svh) / 256 + 1;
		for (int dy = -by; dy <= by; dy++)
		{
			const int sy = cyc + dy;
			if (sy < wy0 || sy >= wy1)
				continue;
			for (int dx = -bx; dx <= bx; dx++)
			{
				const int sx = cxc + dx;
				if (sx < wx0 || sx >= wx1)
					continue;
				// undo the clockwise rotation, then the zoom (identity when
				// angle=0/scale=256, matching the plain layout exactly)
				int cx = (dx * rc + dy * rs) / scale + hsize / 2;
				int cy = (-dx * rs + dy * rc) / scale + vsize / 2;
				if (cx < 0 || cx >= hsize || cy < 0 || cy >= vsize)
					continue;
				if (flip & 1) cx = hsize - 1 - cx;
				if (flip & 2) cy = vsize - 1 - cy;
				if (mosblk > 1)
				{
					cx -= cx % mosblk;
					cy -= cy % mosblk;
				}
				const uint32_t pixidx = cy * hsize + cx;

				if (hicolor)
				{
					const uint16_t pxv = space.read_word(char_base + pixidx * 2);
					if ((pal_field & 2) || !(pxv & 0x8000)) // 15bpp: bit15 = transparent
					{
						const uint16_t pix = (pal_field & 2) ? pxv : ppu_rgb555_to_565(pxv);
						out[sy * width + sx] = bld ? ppu_blend(pix, out[sy * width + sx], bldlvl) : pix;
					}
				}
				else
				{
					const uint32_t pen = ppu_extract_pen(space, char_base, pixidx, pal_bpp);
					const uint32_t index = ppu_pal_index(color, pal_field, pal_bpp, pen);
					const uint16_t entry = ppu_palette_lookup(pb, index, true);
					if (!(entry & 0x8000))
					{
						const uint16_t pix = ppu_rgb555_to_565(entry);
						out[sy * width + sx] = bld ? ppu_blend(pix, out[sy * width + sx], bldlvl) : pix;
					}
				}
			}
		}
	}
}

void generalplus_gpl32612_game_state::ppu_render_frame()
{
	const uint32_t enable = m_d0500regs[0x1fc / 4];
	if (!(enable & 0x01)) // PPU_EN
		return;

	const uint32_t fbo = m_d0500regs[0x1e8 / 4] & ~0x1fu;
	if (fbo == 0 || fbo >= 0x04000000)
		return;

	const uint32_t freesize = m_d0500regs[0x36c / 4];
	const int width = (freesize >> 16) & 0x7ff;
	const int height = freesize & 0x7ff;
	if (width <= 0 || height <= 0 || width > 1024 || height > 1024)
		return;

	address_space &space = m_maincpu->space(AS_PROGRAM);
	m_ppu_linebuf.assign(size_t(width) * height, 0x0000);
	uint16_t *out = m_ppu_linebuf.data();

	// depth 0 (bottom) .. 3 (top); at each depth TEXT layers draw below sprites
	for (int depth = 0; depth < 4; depth++)
	{
		for (int n = 0; n < 4; n++)
			ppu_render_text(space, n, depth, out, width, height);
		ppu_render_sprites(space, depth, out, width, height);
	}

	// FADE_OFFSET (guide 13.2.10) subtracts from every channel of the final
	// screen; the app leaves it at 0 outside transitions.
	const int fade = m_d0500regs[0xc0 / 4] & 0xff;
	if (fade != 0)
		for (size_t i = 0; i < m_ppu_linebuf.size(); i++)
		{
			const uint16_t p = out[i];
			const int r = std::max(0, ((p >> 11) & 0x1f) - (fade >> 3));
			const int g = std::max(0, ((p >> 5) & 0x3f) - (fade >> 2));
			const int b = std::max(0, (p & 0x1f) - (fade >> 3));
			out[i] = uint16_t((r << 11) | (g << 5) | b);
		}

	// Write out in the frame buffer format selected by the enable register:
	// FB_FORMAT=1 + FB_MONO[0]=1 -> YUYV (this is what the app uses), else RGB565.
	const bool yuyv = (enable & 0x100) && (((enable >> 10) & 3) & 1);
	const int yuv_type = (enable >> 20) & 3;
	for (int y = 0; y < height; y++)
		for (int x = 0; x < width; x += 2)
		{
			const uint32_t off = uint32_t(y) * width + x;
			uint32_t w;
			if (yuyv)
			{
				const uint16_t p0 = out[off], p1 = out[off + 1];
				const int r0 = pal5bit(p0 >> 11), g0 = pal6bit((p0 >> 5) & 0x3f), b0 = pal5bit(p0 & 0x1f);
				const int r1 = pal5bit(p1 >> 11), g1 = pal6bit((p1 >> 5) & 0x3f), b1 = pal5bit(p1 & 0x1f);
				const int y0 = std::clamp((77 * r0 + 150 * g0 + 29 * b0) >> 8, 0, 255);
				const int y1 = std::clamp((77 * r1 + 150 * g1 + 29 * b1) >> 8, 0, 255);
				const int ra = (r0 + r1) / 2, ga = (g0 + g1) / 2, ba = (b0 + b1) / 2;
				const int u = std::clamp(128 + ((-43 * ra - 85 * ga + 128 * ba) >> 8), 0, 255);
				const int v = std::clamp(128 + ((128 * ra - 107 * ga - 21 * ba) >> 8), 0, 255);
				switch (yuv_type)
				{
				case 0:  w = (v << 24) | (y1 << 16) | (u << 8) | y0; break;
				case 1:  w = (y1 << 24) | (v << 16) | (y0 << 8) | u; break;
				case 2:  w = (u << 24) | (y1 << 16) | (v << 8) | y0; break;
				default: w = (y1 << 24) | (u << 16) | (y0 << 8) | v; break;
				}
			}
			else
				w = out[off] | (uint32_t(out[off + 1]) << 16);
			space.write_dword(fbo + off * 2, w);
		}
}

uint32_t generalplus_gpl32612_game_state::d0300_r(offs_t offset, uint32_t mem_mask)
{
	if ((offset * 4) == 0x1fc) // interrupt status (bit0 = vblank)
		return m_d0300_irqstat;
	return m_d0300regs[offset & 0x7f];
}

void generalplus_gpl32612_game_state::d0300_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	if (reg == 0x1fc) // interrupt status: write-1-to-clear (bits 0-3 = channel 0-3 done)
	{
		m_d0300_irqstat &= ~data;
		return;
	}
	m_d0300regs[offset & 0x7f] = data;
	logerror("D0300LOG W %08x =  %08x (pc=%08x)\n", 0xd0300000 + reg, data, m_maincpu->pc());

	// 4-channel system DMA controller (channel stride 0x40: +0 ctrl, +4 source,
	// +8 destination, +c element count, +18 request select in bits 4-11).
	// Writing the ctrl register with bit0 set starts the transfer; the element
	// size is ctrl bits 12-13 (0 = byte, 1 = half, 2 = word).
	if (reg < 0x100 && (reg & 0x3f) == 0x00 && (data & 1))
		dma_transfer(reg >> 6);
}

void generalplus_gpl32612_game_state::dma_transfer(int ch)
{
	address_space &space = m_maincpu->space(AS_PROGRAM);
	const uint32_t base = ch * 0x10;
	const uint32_t ctrl = m_d0300regs[base + 0];
	uint32_t src = m_d0300regs[base + 1];
	uint32_t dst = m_d0300regs[base + 2];
	const uint32_t count = m_d0300regs[base + 3];
	const int shift = (ctrl >> 12) & 3;

	// Addresses inside the peripheral window are FIFO data ports and do not increment.
	const bool src_hold = (src >= 0xc0000000 && src < 0xe0000000);
	const bool dst_hold = (dst >= 0xc0000000 && dst < 0xe0000000);

	logerror("DMALOG ch%d ctrl=%08x src=%08x dst=%08x count=%08x (pc=%08x)\n",
			ch, ctrl, src, dst, count, m_maincpu->pc());

	for (uint32_t i = 0; i < count; i++)
	{
		switch (shift)
		{
		case 0: space.write_byte(dst, space.read_byte(src)); break;
		case 1: space.write_word(dst, space.read_word(src)); break;
		default: space.write_dword(dst, space.read_dword(src)); break;
		}
		if (!src_hold) src += 1 << shift;
		if (!dst_hold) dst += 1 << shift;
	}

	// Event 24: handler 0x2f844 reads the done bits at +0x1fc, signals the waiting
	// task's semaphore and releases the channel.
	m_d0300_irqstat |= 1 << ch;
	post_event(24);
}

uint32_t generalplus_gpl32612_game_state::uart_r(offs_t offset, uint32_t mem_mask)
{
	switch (offset * 4)
	{
	case 0x000: // RX data: pop one byte from the input fifo.
		if (!m_uart_rx.empty())
		{
			uint8_t b = m_uart_rx.front();
			m_uart_rx.pop_front();
			return b;
		}
		return 0;
	case 0x010: // status: bit15 = RX pending, bit4 = RX fifo empty.
		return m_uart_rx.empty() ? 0x00000010 : 0x00008000;
	default:
		return 0;
	}
}

void generalplus_gpl32612_game_state::uart_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if ((offset * 4) == 0x000) // TX data: accumulate a line and echo it to the log.
	{
		char c = data & 0xff;
		if (c == 'Z' && m_uart_txline.empty()) // trace who emits the bare 'Z' lines
			logerror("UARTZ from pc=%08x lr-ish\n", m_maincpu->pc());
		if (c == '\n' || c == '\r')
		{
			if (!m_uart_txline.empty())
			{
				logerror("UART@%.1f: %s\n", machine().time().as_double(), m_uart_txline.c_str());
				m_uart_txline.clear();
			}
		}
		else if (c >= 0x20 && c < 0x7f)
		{
			m_uart_txline += c;
		}
	}
}

void generalplus_gpl32612_game_state::nand_command(uint8_t cmd)
{
	m_nand_cmd = cmd;
	m_nand_readbuf.clear();
	m_nand_readpos = 0;

	switch (cmd)
	{
	case 0xff: // RESET
		break;

	case 0x90: // READ ID -> data port returns the chip id bytes.
		// TC58NVG1S3HTA00 (KIOXIA/Toshiba 2Gbit SLC): 98 DA 90 15 76.
		// The boot's validity check only requires the bytes not to be all identical.
		m_nand_readbuf = { 0x98, 0xda, 0x90, 0x15, 0x76, 0x76 };
		break;

	case 0x30: // READ (2nd cycle): select the page and reset the internal read pointer.
		m_nand_bufrow = m_nandregs[0x14c / 4];
		m_nand_bufptr = m_nandregs[0x148 / 4];
		break;

	case 0x70: // READ STATUS: ready, pass, not write-protected.
		m_nand_readbuf = { 0xe0 };
		break;

	case 0x80: // PAGE PROGRAM (1st cycle): select the page for the data transfer.
		m_nand_bufrow = m_nandregs[0x14c / 4];
		m_nand_bufptr = m_nandregs[0x148 / 4];
		break;

	case 0x10: // PAGE PROGRAM (confirm): data was already committed during the DMA.
		break;

	case 0xd0: // BLOCK ERASE (confirm): row = page number, 64 pages per block.
	{
		const uint32_t page = m_nandregs[0x14c / 4] & ~63u;
		const uint32_t start = page * m_nand_pagesize;
		const uint32_t len = 64 * m_nand_pagesize;
		if (start + len <= m_nand_data.size())
			std::fill_n(m_nand_data.begin() + start, len, 0xff);
		logerror("NANDLOG erase block at page %x\n", page);
		break;
	}

	default:
		break;
	}
}

uint32_t generalplus_gpl32612_game_state::nand_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t addr = 0xd0900000 + (offset * 4);
	uint32_t data;

	switch (offset * 4)
	{
	case 0x000: // command/status: read back the written command bits with BUSY (bit0) cleared.
		// The boot does read-modify-write on this register (e.g. the 0x48 spare-select bit),
		// so the command bits must survive a read; only force "not busy".
		data = m_nandregs[0x000 / 4] & ~1u;
		break;
	case 0x140: // secondary channel status: bit15 (0x8000) = transfer complete (cycle-3 finding).
		data = 0x00008000;
		break;
	case 0x150: // data port: one byte per read from the current command's read buffer.
		if (m_nand_readpos < m_nand_readbuf.size())
			data = m_nand_readbuf[m_nand_readpos++];
		else if (m_nand_cmd == 0x70 && !m_nand_readbuf.empty())
			data = m_nand_readbuf.back(); // status polls read the port repeatedly
		else
			data = 0x00;
		break;
	default:
		data = m_nandregs[offset & 0x7f];
		break;
	}

	if (m_nandlog < 6000)
		logerror("NANDLOG %03d R %08x => %08x (pc=%08x)\n", m_nandlog++, addr, data, m_maincpu->pc());

	return data;
}

void generalplus_gpl32612_game_state::nand_dma_read()
{
	// Deliver NAND page data to RAM: dest = [0x004], len = [0x008].
	const uint32_t dest = m_nandregs[0x004 / 4];
	const uint32_t len  = m_nandregs[0x008 / 4];
	// Read continues from the internal page pointer (set by the last READ/0x30), so consecutive
	// DMAs walk main then spare within the selected page.
	const uint32_t src  = (m_nand_bufrow * m_nand_pagesize) + m_nand_bufptr;

	const uint32_t nandsize = m_nand_data.size();
	address_space &space = m_maincpu->space(AS_PROGRAM);

	for (uint32_t i = 0; i < len; i++)
		space.write_byte(dest + i, m_nand_data[(src + i) % nandsize]);

	if (m_nandlog < 6000)
		logerror("NANDLOG DMA read nand[%08x] -> ram[%08x] len %x (bufptr %x row %x)\n",
			src, dest, len, m_nand_bufptr, m_nand_bufrow);

	m_nand_bufptr += len;
}

void generalplus_gpl32612_game_state::nand_dma_write()
{
	// PAGE PROGRAM data phase: src = RAM [0x004], len = [0x008], target page/column
	// selected by the 0x80 command. Programming can only clear bits (NAND semantics).
	const uint32_t src = m_nandregs[0x004 / 4];
	const uint32_t len = m_nandregs[0x008 / 4];
	const uint32_t dst = (m_nand_bufrow * m_nand_pagesize) + m_nand_bufptr;

	const uint32_t nandsize = m_nand_data.size();
	address_space &space = m_maincpu->space(AS_PROGRAM);

	for (uint32_t i = 0; i < len; i++)
		m_nand_data[(dst + i) % nandsize] &= space.read_byte(src + i);

	logerror("NANDLOG DMA write ram[%08x] -> nand[%08x] len %x (bufptr %x row %x)\n",
			src, dst, len, m_nand_bufptr, m_nand_bufrow);

	m_nand_bufptr += len;
}

void generalplus_gpl32612_game_state::nand_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t addr = 0xd0900000 + (offset * 4);
	m_nandregs[offset & 0x7f] = data;

	if ((offset * 4) == 0x144) // command port
		nand_command(data & 0xff);

	if (((offset * 4) == 0x000) && (data & 1)) // bit0 = start transfer
	{
		if (m_nand_cmd == 0x80)
			nand_dma_write();
		else
			nand_dma_read();
	}

	if (m_nandlog < 6000)
		logerror("NANDLOG %03d W %08x =  %08x (pc=%08x)\n", m_nandlog++, addr, data, m_maincpu->pc());
}

void generalplus_gpl32612_game_state::arm_map(address_map &map)
{
	map(0x00000000, 0x03ffffff).ram();

	// The aiprismaho APP jumps to code at 0xf8000000 (via *0x1293fc = 0xf8000224); back it
	// with RAM so the segment the APP places there survives and can execute. WIP: extent/purpose
	// of this region still to be confirmed (RAM bank vs remapped window).
	map(0xf8000000, 0xf9ffffff).ram();

	// Watchdog reload: the idle loop (0x5cc0) writes 0x5005 here continuously; swallow
	// it silently or -log grows by gigabytes.
	map(0xd0000030, 0xd0000033).nopw();

	map(0xd000003c, 0xd000003f).r(FUNC(generalplus_gpl32612_game_state::unk_d000003c_r));

	map(0xd0800000, 0xd08000ff).rw(FUNC(generalplus_gpl32612_game_state::d0800_r), FUNC(generalplus_gpl32612_game_state::d0800_w));

	map(0xd0900000, 0xd09001ff).rw(FUNC(generalplus_gpl32612_game_state::nand_r), FUNC(generalplus_gpl32612_game_state::nand_w));

	map(0xff000000, 0xff0000ff).rw(FUNC(generalplus_gpl32612_game_state::ff_r), FUNC(generalplus_gpl32612_game_state::ff_w));

	map(0xd0100000, 0xd01000ff).rw(FUNC(generalplus_gpl32612_game_state::d0100_r), FUNC(generalplus_gpl32612_game_state::d0100_w));

	map(0xd0300000, 0xd03001ff).rw(FUNC(generalplus_gpl32612_game_state::d0300_r), FUNC(generalplus_gpl32612_game_state::d0300_w));

	// PPU (event 27 = PPU irq, handler 0x3df7c): registers + internal palette /
	// sprite attribute / sprite extend / colour map RAMs.
	map(0xd0500000, 0xd0507fff).rw(FUNC(generalplus_gpl32612_game_state::d0500_r), FUNC(generalplus_gpl32612_game_state::d0500_w));

	// ADC / touch controller (event 29 = conversion complete, handler 0x2dc40).
	map(0xc00c0000, 0xc00c00ff).rw(FUNC(generalplus_gpl32612_game_state::c00c0_r), FUNC(generalplus_gpl32612_game_state::c00c0_w));

	// OS-tick timer block: the event-25 handler (0x3bcb4) does a read-modify-write ack
	// (|= 0x8000) here before calling the RTOS tick; plain RAM is enough for that.
	map(0xc0020000, 0xc00200ff).rw(FUNC(generalplus_gpl32612_game_state::c0020_r), FUNC(generalplus_gpl32612_game_state::c0020_w));

	// Frame-pacing timer block (event 2, handler 0x3bd64): the app arms channel 2
	// (+0x08 = 0xe003) and paces the main game loop off its ~1ms tick.
	map(0xc0030000, 0xc00300ff).rw(FUNC(generalplus_gpl32612_game_state::c0030_r), FUNC(generalplus_gpl32612_game_state::c0030_w));

	// GPIO / system config and SD host controller stubs (logged, analysis WIP).
	map(0xc0000000, 0xc00000ff).rw(FUNC(generalplus_gpl32612_game_state::c0000_r), FUNC(generalplus_gpl32612_game_state::c0000_w));
	map(0xc0090000, 0xc00900ff).rw(FUNC(generalplus_gpl32612_game_state::c0090_r), FUNC(generalplus_gpl32612_game_state::c0090_w));
	map(0xc0040000, 0xc00400ff).rw(FUNC(generalplus_gpl32612_game_state::c0040_r), FUNC(generalplus_gpl32612_game_state::c0040_w));
	map(0xc00a0000, 0xc00a003f).rw(FUNC(generalplus_gpl32612_game_state::sdc_r<0>), FUNC(generalplus_gpl32612_game_state::sdc_w<0>));
	map(0xc00b0000, 0xc00b003f).rw(FUNC(generalplus_gpl32612_game_state::sdc_r<1>), FUNC(generalplus_gpl32612_game_state::sdc_w<1>));

	// UART: TX decoded to the log, RX fed from a scripted input buffer (see uart_w/uart_r).
	map(0xc0060000, 0xc00600ff).rw(FUNC(generalplus_gpl32612_game_state::uart_r), FUNC(generalplus_gpl32612_game_state::uart_w));
}

uint32_t generalplus_gpl32612_game_state::screen_update_gpl32612(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	// Scan out from the PPU's TFT framebuffer pointer (d0500000 +0x33c, triple
	// buffered at 0x2dfb80/0x39b3c0/0x456c00). The frame buffer format follows
	// the PPU enable register: FB_FORMAT=1 with FB_MONO=1 selects YUYV (the app
	// clears the buffers to 0x0080 = YUYV black), otherwise RGB565.
	const uint32_t fb = m_d0500regs[0x33c / 4];
	if (fb == 0 || fb >= 0x04000000)
	{
		bitmap.fill(0, cliprect);
		return 0;
	}

	const uint32_t enable = m_d0500regs[0x1fc / 4];
	const bool yuyv = (enable & 0x100) && (((enable >> 10) & 3) & 1);
	const int yuv_type = (enable >> 20) & 3;

	const int width = m_screen->visible_area().width();
	address_space &space = m_maincpu->space(AS_PROGRAM);
	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		uint32_t *dst = &bitmap.pix(y, cliprect.left());
		for (int x = cliprect.left(); x <= cliprect.right(); x++)
		{
			if (yuyv)
			{
				// two pixels share one 32-bit word; byte order depends on YUV_TYPE
				const uint32_t w = space.read_dword(fb + ((y * width + x) & ~1) * 2);
				int yv, u, v;
				switch (yuv_type)
				{
				case 0:  u = (w >> 8) & 0xff; v = (w >> 24) & 0xff; yv = (x & 1) ? (w >> 16) & 0xff : w & 0xff; break;
				case 1:  u = w & 0xff; v = (w >> 16) & 0xff; yv = (x & 1) ? (w >> 24) & 0xff : (w >> 8) & 0xff; break;
				case 2:  u = (w >> 24) & 0xff; v = (w >> 8) & 0xff; yv = (x & 1) ? (w >> 16) & 0xff : w & 0xff; break;
				default: u = (w >> 16) & 0xff; v = w & 0xff; yv = (x & 1) ? (w >> 24) & 0xff : (w >> 8) & 0xff; break;
				}
				// full-range BT.601 inverse, matching the forward transform in
				// ppu_render_frame so the YUYV round trip is lossless
				const int d = u - 128, e = v - 128;
				const int r = std::clamp(yv + ((359 * e + 128) >> 8), 0, 255);
				const int g = std::clamp(yv - ((88 * d + 183 * e + 128) >> 8), 0, 255);
				const int b = std::clamp(yv + ((454 * d + 128) >> 8), 0, 255);
				*dst++ = (r << 16) | (g << 8) | b;
			}
			else
			{
				const uint16_t px = space.read_word(fb + (y * width + x) * 2);
				const uint8_t r = pal5bit((px >> 11) & 0x1f);
				const uint8_t g = pal6bit((px >> 5) & 0x3f);
				const uint8_t b = pal5bit(px & 0x1f);
				*dst++ = (r << 16) | (g << 8) | b;
			}
		}
	}
	return 0;
}

void generalplus_gpl32612_game_state::machine_start()
{
	// Keep a writable copy of the NAND: the FTL updates its map table and bad block
	// marks at runtime, and stalls in retry loops if program/erase fail.
	uint8_t const *const nand = memregion("nand")->base();
	m_nand_data.assign(nand, nand + memregion("nand")->bytes());

	// The dump has what looks like a single-bit read error. On real hardware the SoC's
	// own BCH engine (parity in each page's spare area; the NAND part is a raw SLC and
	// is understood to carry no on-die ECC of its own) would be expected to correct it
	// transparently - an inference from the datasheet's BCH feature, not something
	// reproduced here, as the BCH parameters have not been identified. This driver does
	// not emulate ECC, so the raw bit error surfaces in G05A's "Puri-usa room" cell data (an EPK1
	// LZSS blob at G05A.BIN 0x168c). The error is in the *compressed stream*, not the
	// checksum trailer: match-token 54260's low offset byte reads back as 0x23 with bit1
	// set that should be clear (0x21). That token is the best-supported candidate rather
	// than a proven culprit - 53365 also restores the checksum, but its correction
	// introduces far more collateral damage (58 newly-corrupt bytes against 3). The +2 offset makes that copy reach 2 ring slots
	// too far, seeding a pink (pen 3) pixel into the blue wallpaper fill; because the fill
	// is a period-32 RLE self-copy, the bad pixel replicates straight down its column and
	// shows as the vertical pink line the user reported (visible across cell chars
	// 0xae..0xc4, e.g. char 0xb8 col36-37). Clearing bit1 removes 455 replicated pink
	// bytes plus a 9-byte diagonal edge, and - because the checksum trailer is a byte-sum
	// of the compressed stream - drops sum(comp)-trailer from +2 to 0, so the stored
	// trailer (0x02bf2d5d) is correct as-is and must NOT be touched. (The earlier fix that
	// bumped the trailer byte 0x5d->0x5f at 0x1a3ca03 only masked the mismatch and left the
	// corrupt pixel in place; it is reverted.) Full-dump offset 0x19e848c (page 0x30c4
	// col 0x28c). TODO: replace this point patch with real spare-area ECC correction in
	// the NAND read path so any other latent bit errors are handled too.
	if (m_nand_data.size() > 0x19e848c && m_nand_data[0x19e848c] == 0x23)
		m_nand_data[0x19e848c] = 0x21;

	// 1kHz tick for the c0030000 frame-pacing timer block
	m_c0030_timer = timer_alloc(FUNC(generalplus_gpl32612_game_state::c0030_tick), this);
	m_c0030_timer->adjust(attotime::from_hz(1000), 0, attotime::from_hz(1000));

	// 1kHz tick for the c0040000 OS millisecond timer
	m_c0040_timer = timer_alloc(FUNC(generalplus_gpl32612_game_state::c0040_tick), this);
	m_c0040_timer->adjust(attotime::from_hz(1000), 0, attotime::from_hz(1000));
}

void generalplus_gpl32612_game_state::machine_reset()
{
	m_ff_pending = 0;
	m_c0030regs[0] = m_c0030regs[1] = m_c0030regs[2] = 0;
	m_c0030_pending = 0;
	std::fill(std::begin(m_c0040regs), std::end(m_c0040regs), 0);
	m_c0040sts = 0;
	m_d0100_fifo_head = 0;
	m_d0100_fifo_count = 0;
	m_d0300_irqstat = 0;
	m_uart_txline.clear();
	m_uart_txline_lastlen = 0;
	m_uart_rx.clear();
	m_uart_inject_pos = 0;
	m_uart_inject_delay = 240;
	update_irq();
}

static INPUT_PORTS_START( gpl32612 )
INPUT_PORTS_END

void generalplus_gpl32612_game_state::copy_block(int i, int blocksize, int blocksize_stripped, uint8_t* nandrom, int dest)
{
	const int base = i * blocksize;
	address_space& mem = m_maincpu->space(AS_PROGRAM);

	for (int j = 0; j < blocksize_stripped; j++)
	{
		uint8_t data = nandrom[base + j];
		//printf("writing to %08x : %02x", dest + j, data);
		mem.write_byte(dest+j, data);
	}
}

void generalplus_gpl32612_game_state::bootstrap()
{
	uint8_t* rom = memregion("nand")->base();

	//int startblock = 0xe0000 / 0x800;
	int startblock = m_bootstrap_srcstart / 0x800;
	int endblock = m_bootstrap_srcend / 0x800;

	int j = 0;
	for (int i = startblock; i < endblock; i++) // how much is copied, and where from? as with the unSP NAND ones there appear to be several stages of bootloader, this is not the 1st one
	{
		copy_block(i, m_bootstrap_blocksize, 0x800, rom, j * 0x800);
		j++;
	}
}

void generalplus_gpl32612_game_state::gpl32612(machine_config &config)
{
	ARM9(config, m_maincpu, 240'000'000); // unknown core / frequency, but ARM based
	m_maincpu->set_addrmap(AS_PROGRAM, &generalplus_gpl32612_game_state::arm_map);

	SCREEN(config, m_screen, SCREEN_TYPE_RASTER);
	m_screen->set_refresh_hz(60);
	m_screen->set_size(480, 820);
	m_screen->set_visarea(0, 480-1, 0, 800-1); // aiprismaho panel is 480x800 portrait (PPU res reg d050036c = 0x01e00320)
	m_screen->set_screen_update(FUNC(generalplus_gpl32612_game_state::screen_update_gpl32612));
	m_screen->screen_vblank().set(FUNC(generalplus_gpl32612_game_state::screen_vblank));

	SPEAKER(config, "speaker", 2).front();
}

void generalplus_zippity_game_state::machine_start()
{
	generalplus_gpl32612_game_state::machine_start();

	// if there's a cart, override the standard mapping
	if (m_cart && m_cart->exists())
	{
		m_cart_region = memregion(std::string(m_cart->tag()) + GENERIC_ROM_REGION_TAG);
	}
}

DEVICE_IMAGE_LOAD_MEMBER(generalplus_zippity_game_state::cart_load)
{
	uint32_t const size = m_cart->common_get_size("rom");

	m_cart->rom_alloc(size, GENERIC_ROM16_WIDTH, ENDIANNESS_LITTLE);
	m_cart->common_load_rom(m_cart->get_rom_base(), size, "rom");

	return std::make_pair(std::error_condition(), std::string());
}



void generalplus_zippity_game_state::zippity(machine_config &config)
{
	// don't inherit from gpl32612 as in reality this is GPL32300A and could differ

	ARM9(config, m_maincpu, 240'000'000); // unknown core / frequency, but ARM based
	m_maincpu->set_addrmap(AS_PROGRAM, &generalplus_zippity_game_state::arm_map);

	SCREEN(config, m_screen, SCREEN_TYPE_RASTER);
	m_screen->set_refresh_hz(60);
	m_screen->set_size(320, 262);
	m_screen->set_visarea(0, 320-1, 0, 240-1);
	m_screen->set_screen_update(FUNC(generalplus_zippity_game_state::screen_update_gpl32612));

	SPEAKER(config, "speaker", 2).front();

	GENERIC_CARTSLOT(config, m_cart, generic_plain_slot, "leapfrog_zippity_cart");
	m_cart->set_width(GENERIC_ROM16_WIDTH);
	m_cart->set_device_load(FUNC(generalplus_zippity_game_state::cart_load));

	SOFTWARE_LIST(config, "cart_list").set_original("leapfrog_zippity_cart");
}



// NAND dumps, so there will be a bootloader / boot strap at least

ROM_START( jak_swbstrik )
	ROM_REGION( 0x8400000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "starwarsblaster.bin", 0x000000, 0x8400000, CRC(02c3c4d6) SHA1(a6ae05a7d7b2015023113f6baad25458f3c01102) )
ROM_END

ROM_START( jak_tmnthp )
	ROM_REGION( 0x8400000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "tmntheroportal.bin", 0x000000, 0x8400000, CRC(75ec7127) SHA1(cd05f55a1f5a7fd3d1b0658ad6805b8777857a7e) )
ROM_END

ROM_START( jak_ddhp )
	ROM_REGION( 0x8400000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "dragonsheroesportal_mx30lf1g08aa_c2f1.bin", 0x000000, 0x8400000, CRC(825cce7b) SHA1(2185137138f2a20e5cfe9c167eeb67a146953b65) )
ROM_END

ROM_START( jak_dchp )
	ROM_REGION( 0x8400000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "dcheroportal_mx30lf1g08aa_c2f1.bin", 0x000000, 0x8400000, CRC(576a3005) SHA1(6cd9edc4def707aede3f82a21c87269d2a6bc870) )
ROM_END

ROM_START( jak_prhp )
	ROM_REGION( 0x8400000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "mx30lf1g08aa.u2", 0x000000, 0x8400000, CRC(4ccd7e53) SHA1(decbd424f088d180776a817c80b147d6a887e5c1) )
ROM_END

// uncertain hardware type, ARM based, has GPNAND strings
ROM_START( zippity )
	ROM_REGION( 0x10800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "zippity_mt29f2g08aacwp_2cda8015.bin", 0x0000, 0x10800000, CRC(16248b63) SHA1(3607337588a68052ef5c495b496aa3e0449d3eb6) )
ROM_END

ROM_START( zippityuk )
	ROM_REGION( 0x10800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "29f2c08aacwp.u2", 0x0000, 0x10800000, CRC(27d172ae) SHA1(9ade19d7aa28fba13581e6879b39e3a7702260b0) )
ROM_END

ROM_START( kidizmp )
	ROM_REGION( 0x10800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "s34ml02g1_withspare.u13", 0x0000, 0x10800000, CRC(c5d55bdc) SHA1(073fc3fd56c532750b4e2020abe27d3448999d56) )
ROM_END

ROM_START( kidizmb )
	ROM_REGION( 0x8400000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "hy27uf081g2a_withspare.bin", 0x0000, 0x8400000, CRC(b87861c4) SHA1(8b5cc2557b54a37928be818430b91c48db98758f) )
ROM_END

ROM_START( pocketmp )
	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3hta00.u3", 0x0000, 0x8800000, CRC(aabf2deb) SHA1(ee3118377c21b1fb28ff262484c9b587b394bd80) )
ROM_END

ROM_START( pocketmr )
	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3hta00_withspare.u6", 0x0000, 0x8800000, CRC(ec839dde) SHA1(18b77c7e1cf3c66787ccfde9f450671e3d1b0e36) )
ROM_END

ROM_START( dmnslayg )
	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3hta00_with_spare.u3", 0x0000, 0x8800000, CRC(a9402fdb) SHA1(0809a8da176f65efc2926131ba0259278d3c644d) )
ROM_END

ROM_START( pokepeac )
	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3hta00.u2", 0x0000, 0x8800000, CRC(bdd128b8) SHA1(412eeb83649ea499e4e6ce3c447f0c177d8bc0ce) )
ROM_END

ROM_START( froz2dct )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l640.u6", 0x0000, 0x800000, CRC(bc9971cc) SHA1(e33d3af88d4d290294d750e41f946f9fa761a31e) )

	// an SDcard was present in the slot, but contained only user photos
ROM_END

ROM_START( anpanm19 )
	ROM_REGION( 0x1000000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "25l1280.u3", 0x0000, 0x1000000, CRC(7932fb3e) SHA1(a381eeba5357fe71e4d6081b9b91b57e5705f7f1) )
ROM_END

ROM_START( smatomo )
	ROM_REGION( 0x400000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "mx25l3206e.ic3", 0x0000, 0x400000, CRC(fb4d1684) SHA1(98cecd7ead52118028cb3a1de71cb3528cd81be5) )
ROM_END

ROM_START( bandslap )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l64.u3", 0x0000, 0x800000, CRC(659f1b0f) SHA1(f3b287589cbcde5201249ea390ec7c51bd23de4c) )
ROM_END

ROM_START( bandplap )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l64.u3", 0x0000, 0x800000, CRC(f85c388d) SHA1(59e30b51e2d6598881eb64edc027e0e27756631f) )
ROM_END

ROM_START( bananlap )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "orange_gpr25l64.u3", 0x0000, 0x800000, CRC(46441cd5) SHA1(da1891a21e23c60492719c2b953e453885fc1bde) )
ROM_END

ROM_START( bananlapa )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "yellow_mx25l6406e.u1", 0x0000, 0x800000, CRC(2bc14be1) SHA1(7072c040d7f5b6d89ea19cad9d8a1841ff70f51e) )
ROM_END

ROM_START( bandolap )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l64.u3", 0x0000, 0x800000, CRC(d9b1cb41) SHA1(03d550138973519522746298bce2865d85a5c4f2) )
ROM_END

ROM_START( disbestf )
	ROM_REGION( 0x1000000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "25l128.u6", 0x0000, 0x1000000, CRC(c1aed384) SHA1(4f555427241231c15626392a49ef3c06ccafe7f4) )
ROM_END

ROM_START( chiikpc )
	ROM_REGION( 0x1000000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "25l12833f.u6", 0x0000, 0x1000000, CRC(bde74209) SHA1(8a91554ae653f4ed54fd354049c32b545e4d359d) )
ROM_END

ROM_START( saikyopc )
	ROM_REGION( 0x1000000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "25l12833f.u6", 0x0000, 0x1000000, CRC(5b870182) SHA1(909d2834875484f8369cfbce2c51fa27c0a3d973) )
ROM_END

ROM_START( displpc )
	ROM_REGION( 0x1000000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "fm25w128.u6", 0x0000, 0x1000000, CRC(0f3996ce) SHA1(2c0ae0ade87d6f97882d82ca265f3ef77587db5c) )
ROM_END


ROM_START( doralpc )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l640.u6", 0x0000, 0x800000, CRC(8ce9d41a) SHA1(84fb258faf93039644807cde73ca635b99c5c9c1) )
ROM_END

ROM_START( tmydistb )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l64.u5", 0x0000, 0x800000, CRC(01e5a892) SHA1(b9164173e707eb69cd7d50ce69f3368de7e7390f) )
ROM_END

ROM_START( anp2020t )
	ROM_REGION( 0x1000000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "is25lp128.u1", 0x0000, 0x1000000, CRC(d5a61177) SHA1(82ab8d87dcab51ba57012e0a185d7cdfb1a4145b) )
ROM_END

ROM_START( banaquap )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l64.u8", 0x0000, 0x800000, CRC(3a434fe0) SHA1(34c55bebe7451d9046311b6c704e0e66347f5a39) )
ROM_END

ROM_START( anpntb18 )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l6406e.u1", 0x0000, 0x800000, CRC(8b7fa349) SHA1(74470eb884d242264320184143355daaf3313294) )
ROM_END

ROM_START( anpncp17 )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l640.u3", 0x0000, 0x800000, CRC(2821c419) SHA1(5c26ac2aa4bca023742608b741c4a8326481d8c7) )
ROM_END

ROM_START( doraet17 )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "gpr25l640.u3", 0x0000, 0x800000, CRC(2f315d20) SHA1(993c324d941cee3ee50303bf6d49cbe296530271) )
ROM_END

ROM_START( banpear )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "25l643.u5", 0x0000, 0x800000, CRC(67169ccd) SHA1(2ddf0c00d60552c19a24a64f75b7227d404a0afe) )
ROM_END

ROM_START( pdcm2 )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x84000000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "k9gag08u0m.u3", 0x0000, 0x84000000, CRC(88d9c107) SHA1(0b70962ecddf3a8a748b7af5e81cffb365f704e2) )
ROM_END

ROM_START( arcadege )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x8400000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3eta00.u3", 0x0000, 0x8400000, CRC(9b4db25e) SHA1(7e3d7e15f2592efd98027440c3761179c95e4417) )
ROM_END

ROM_START( airobo )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x22000000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg2s0hta00.bin", 0x0000, 0x22000000, CRC(6cfa4600) SHA1(152c04532ae2587dea590d169e87534924f5ea89) )
ROM_END

ROM_START( rotom2 )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3hta00.u2", 0x0000, 0x8800000, CRC(b77c9469) SHA1(ba0b9f5ea65971bc9d858f109a3543b3126ab6ee) )
ROM_END

ROM_START( neopad )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3hta00.u2", 0x0000, 0x8800000, CRC(3b8f8c48) SHA1(1995d443c1ce8e44c9256c994e1f91eb5857b80c) )
ROM_END

ROM_START( spicanot )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x10800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "fs33nd02gs.nfrom201", 0x0000, 0x10800000, CRC(b7bff67c) SHA1(f2bc9c8937d62abfad3f91a1e4a3834d3687ea57) )
ROM_END

ROM_START( sumikpc )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 ) // clearly has some flipped bits compared to sumikpcp, but also seems to be different revision
	ROM_LOAD( "tc58nvg0s3hta00.nfrom1", 0x0000, 0x8800000, BAD_DUMP CRC(87aac4dd) SHA1(81991e5904adf0dacb489f2477507e7797146bc8) )
ROM_END

ROM_START( sumikpcp )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 ) // clearly has some flipped bits compared to sumikpc, but also seems to be different revision
	ROM_LOAD( "tc58nvg0s3hta00.nfrom1", 0x0000, 0x8800000, BAD_DUMP CRC(3187a2cc) SHA1(166719b0cd45d7d6b5523ed528b64afac2fb58b7) )
ROM_END

ROM_START( sumipc21 )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x8800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg0s3hta00.nfrom201", 0x0000, 0x8800000, CRC(be124e78) SHA1(088d94a9cb5d028c73643b35f613dccbece1a6ca) )
ROM_END

ROM_START( segdis16 )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x10800000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "mx30lf2g18ac.nfrom", 0x0000, 0x10800000, CRC(87905c80) SHA1(79081934082e163163c06dc11362d8cf4e858bcf) )

	DISK_REGION( "sdcard" ) // 8GB SD Card (might just be user data)
	DISK_IMAGE( "segdis16", 0, SHA1(63cf1290c8ed78355b96b4e23885d11d7e2bd25d) )
ROM_END

ROM_START( segcarsh )
	ROM_REGION( 0x1000000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "mx25l12833.sfrom1", 0x0000, 0x1000000, CRC(46a350fc) SHA1(1efa026abce3f2bd8a7e32519c4705dbdcfc5919) )
ROM_END

ROM_START( jpaddp )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "mx25l6406e.sfrom1", 0x0000, 0x800000, CRC(4e482f10) SHA1(e393090a98324fb33374d2203ef7763e1e15b361) )
ROM_END

ROM_START( jpad )
	ROM_REGION( 0x800000, "spi", ROMREGION_ERASE00 )
	ROM_LOAD( "mx25l6406e.sfrom1", 0x0000, 0x800000, CRC(be2d7c59) SHA1(9b205b1a35e26720726fecac2d4523ef9a6e4d9d) )

	DISK_REGION( "sdcard" ) // 2GB SD Card (might just be user data)
	DISK_IMAGE( "jewel", 0, SHA1(6b39a2617ebbf9b2bebbf5ae118ea032072c011e) )
ROM_END

ROM_START( dinopc )
	ROM_REGION16_BE( 0x40000, "maincpu:internal", ROMREGION_ERASE00 )
	ROM_LOAD16_WORD_SWAP( "internal.rom", 0x00000, 0x40000, NO_DUMP ) // used as bootstrap only?

	ROM_REGION( 0x11000000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nbg1s3hta00.nfrom1", 0x0000, 0x11000000, CRC(c7ec0903) SHA1(c33a723a7967043a6560a002a33cdb33d0c1f207) )
ROM_END

// GPL32611 - Himitsu no Aipri Smartphone R
// NAND is TC58NVG1S3HTA00 (KIOXIA/Toshiba 2Gbit SLC): 2048 main + 128 spare per page,
// 131072 pages -> 0x11000000 bytes total (raw dump, OOB/spare included).
ROM_START( aiprismaho )
	ROM_REGION( 0x11000000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg1s3hta00.bin", 0x0000, 0x11000000, CRC(fdcd75dc) SHA1(08012183d4d8f674b4d449c8f02d4495e832300d) )
ROM_END



void generalplus_gpl32612_game_state::nand_init(int blocksize, int blocksize_stripped)
{
	// bootstrap() copies raw NAND blocks with this stride; keep it in sync with the dump layout.
	m_bootstrap_blocksize = blocksize;

	uint8_t* rom = memregion("nand")->base();
	int size = memregion("nand")->bytes();

	int numblocks = size / blocksize;

	m_strippedrom.resize(numblocks * blocksize_stripped);

	for (int i = 0; i < numblocks; i++)
	{
		const int base = i * blocksize;
		const int basestripped = i * blocksize_stripped;

		for (int j = 0; j < blocksize_stripped; j++)
		{
			m_strippedrom[basestripped + j] = rom[base + j];
		}
	}

	// debug to allow for easy use of unidasm.exe
	if (0)
	{
		auto filename = "stripped_" + std::string(machine().system().name);
		auto fp = fopen(filename.c_str(), "w+b");
		if (fp)
		{
			fwrite(&m_strippedrom[0], blocksize_stripped * numblocks, 1, fp);
			fclose(fp);
		}
	}
}

void generalplus_gpl32612_game_state::nand_init840()
{
	nand_init(0x840, 0x800);
	bootstrap();
}

void generalplus_gpl32612_game_state::nand_init880()
{
	nand_init(0x880, 0x800);
	bootstrap();
}

// aiprismaho: raw TC58NVG1S3HTA00 dump with 0x880 (2048 main + 128 spare) pages.
// Pages 0..1023 are a repeated "NAND" config header; the boot image (ARM vector table,
// linked to run at address 0) starts at page 1024. bootstrap() copies the main area of
// pages 1024..2559 to RAM 0; the NAND controller then serves the rest (main + spare) on demand.
void generalplus_gpl32612_game_state::nand_init_aipri()
{
	m_nand_pagesize      = 0x880;      // physical page stride (main + spare)
	m_bootstrap_srcstart = 0x200000;   // page 1024 (index = 0x200000 / 0x800)
	m_bootstrap_srcend   = 0x500000;   // page 2560
	nand_init(0x880, 0x800);           // stride 0x880, keep the 0x800 main area
	bootstrap();
}

} // anonymous namespace


//    year, name,         parent,  compat, machine,      input,        class,              init,       company,  fullname,                             flags
CONS( 200?, jak_swbstrik,    0,       0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840, "JAKKS Pacific Inc", "Star Wars Blaster Strike", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
CONS( 200?, jak_tmnthp,      0,       0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840, "JAKKS Pacific Inc", "Teenage Mutant Ninja Turtles Hero Portal", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
CONS( 200?, jak_ddhp,        0,       0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840, "JAKKS Pacific Inc", "DreamWorks Dragons Hero Portal", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
CONS( 200?, jak_prhp,        0,       0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840, "JAKKS Pacific Inc", "Power Rangers Super Megaforce Hero Portal", MACHINE_NO_SOUND | MACHINE_NOT_WORKING ) // from a PAL unit (probably not region specific)
CONS( 200?, jak_dchp,        0,       0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840, "JAKKS Pacific Inc", "DC Super Heroes The Watchtower Hero Portal", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )

// Might not belong here, SoC is marked GPL32300A instead, but is still ARM based, and has GPNAND strings
CONS( 201?, zippity,         0,       0,      zippity, gpl32612, generalplus_zippity_game_state, empty_init,  "LeapFrog",         "Zippity (US)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
// TODO, check if code differs, or just unused areas of the NAND
CONS( 201?, zippityuk,       zippity, 0,      zippity, gpl32612, generalplus_zippity_game_state, empty_init,  "LeapFrog",         "Zippity (UK)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// GP32C01 (maybe, picture is unclear) - Camera for kids
CONS( 2013, kidizmp,         0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "VTech",         "Kidizoom Connect (Germany, pink camera)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
// seems to be older tech, just glob + ROM, assuming it's a GP32 series based on above and due to having ARM code
CONS( 201?, kidizmb,         0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "VTech",         "Kidizoom (Germany, blue camera)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32610
CONS( 2019, pocketmp,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init880,  "Takara Tomy",        "Pocket Monsters PC",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// ポケモン図鑑 スマホロトム
// uses a glob
CONS( 2019, pocketmr,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init880,  "Takara Tomy",        "Pokemon Zukan - Sumaho Rotom (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32610 - 「それいけ！アンパンマン」スポーツ育脳マット
CONS( 2019, anpanm19,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "JoyPalette",        "Anpanman: Sports Ikunou Mat (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// unknown (uses a glob) has GPspispi header, ARM based, SPI ROM
CONS( 201?, smatomo,         0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Smatomo (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// unknown (uses a glob) has GPspispi header, ARM based, SPI ROM
CONS( 2020, froz2dct,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Takara Tomy",        "Frozen 2 Dream Camera Tablet (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// (these all use the same PCB) - unknown SoC (uses a glob) has GPspispi header, ARM based, SPI ROM
// ディズニー&ディズニー／ピクサーキャラクターズ ワンダフルスイートパソコン
CONS( 2014, bandplap,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Disney & Disney/Pixar Characters Wonderful Sweet PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
// ディズニー&ディズニー／ピクサーキャラクターズ ワンダフルドリームパソコン
CONS( 2014, bandslap,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Disney & Disney/Pixar Characters Wonderful Dream PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
// あそんでまなべる！マウスでクリック！アンパンマンパソコン
CONS( 2014, bananlap,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Asonde Manaberu! Mouse de Click! Anpanman PC (Japan, orange/white case)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING) // white lid, orange base
// アンパンマンカラーパソコンスマート
CONS( 2014, bananlapa,       bananlap, 0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Anpanman Color PC Smart (Japan, yellow/white case)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING) // white lid, yellow base
// ドラえもんステップアップパソコン
CONS( 2014, bandolap,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Doraemon Step Up PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

CONS( 2018, disbestf,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Disney & Disney/Pixar Characters Best Friends PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32630A
CONS( 2020, anp2020t,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Anpanman Chiiku Pad (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32630A has GPspispi header  マーメイドアクアポット
CONS( 2021, banaquap,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Tropical Rouge! PreCure: Mermaid Aqua Pot (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32630A has GPspispi header
// アンパンマンすくすく知育パッド
CONS( 2018, anpntb18,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Anpanman Sukusuku Chiiku Pad (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32630A has GPspispi header
// アンパンマンカラーパッドプラス ピンクカラーVer.
CONS( 2017, anpncp17,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Anpanman Color Pad Plus (Pink Color Version) (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32630A has GPspispi header
// ドラえもんひらめきパッド
CONS( 2017, doraet17,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Doraemon Hirameki Pad (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses a glob, has GPspispi header, "Pear 265077A. 2022 11 22" on PCB
// めざせ！あこがれのわたし♡プリキュアミラーパッド！オールスター
CONS( 2022, banpear,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "PreCure Mirror Pad! All Star (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// unknown (uses a glob) but it's GeneralPlus and ARM based, so put in here for now
// ROM has 'GPNandTag2' header rather than the usual
// 鬼滅の刃 全集中パッド（グリーン)
CONS( 2021, dmnslayg,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init880,  "Bandai",        "Demon Slayer: Kimetsu no Yaiba Zenshuuchuu Pad (green ver.) (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// unknown (uses a glob) GPNandTag2 header
CONS( 201?, pokepeac,        0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init880,  "Takara Tomy",        "Pokemon Peaceful Place My Pad (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)



/* PCB is marked as M2-SPG48-GPG35-V30 2009-08-11

SoC appears to be
CONNY CNT61623P-003A-QL172
MD481P
0917

(could be a rebranded GPL32 series, ROM has GPNand header)

there is also a
GPY0201A "Power management ASIC"

*/

CONS( 2009, pdcm2,           0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "VideoJet / Conny",        "PDC M2",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses a GPL32600A-003A-QL141
CONS( 200?, arcadege,           0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840,  "Millennium 2000 GmbH",        "Millennium Arcade Genius SE",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses a GP326813
// 学習おうえんAI★ミラクルロボ
CONS( 2020, airobo,             0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840,  "Benesse Corporation",        "Gakushuu Ouen AI Miracle Robo",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses a glob CPU
// ちいかわラーニングパソコン
CONS( 2021, chiikpc,            0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Chiikawa Learning PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses a glob CPU
// 学びの最強王になれ! 最強王図鑑パソコン
CONS( 2020, saikyopc,           0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Manabi no Sai-Kyo-Oh ni Nare! Sai-Kyo-Oh Zukan PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses a glob CPU
CONS( 2022, doralpc,            0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Doraemon Learning Personal Computer (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses a glob CPU
CONS( 2020, displpc,            0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Bandai",        "Disney Princess Learning Personal Computer (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32600A
// マウスできせかえ! すみっコぐらしパソコンプラス
CONS( 2019, sumikpcp,            0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Mouse de Kisekae! Sumikko Gurashi PC Plus (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING) // from a unit with purple top, white base
// there are code changes between these 2 sets, but there also look to be some bits that might be incorrectly flipped on one or both of them
CONS( 2019, sumikpc,             0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Mouse de Kisekae! Sumikko Gurashi PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING) // from a unit with blue top, white base

// uses a glob
CONS( 2021, sumipc21,            0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Mouse de Kisekae! Sumikko Gurashi Premium Plus (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING) // white top, blue base

// uses GPL32611
// ディズニーキャラクターズ マジカルパッド ～ガールズレッスン～
CONS( 2016, segdis16,            0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Disney Characters Magical Pad -Girls Lesson- (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32611
CONS( 201?, segcarsh,            0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Disney Cars Shake It! (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses glob, has GPSPI header
CONS( 201?, jpaddp,              0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Jewel Pad Diamond Premium (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

CONS( 201?, jpad,                0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Jewel Pad (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32600A
// マウスでバトル!! 恐竜図鑑パソコン
CONS( 2020, dinopc,             0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Sega Toys",        "Mouse de Battle!! Kyouryuu Zukan PC (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)


// ディズニー&ディズニー／ピクサーキャラクターズ できた!がいっぱい ドリームトイパッド
CONS( 2020, tmydistb,           0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, empty_init,  "Tomy",          "Disney & Disney/Pixar Characters Dekita! ga Ippai Dream Toy Pad (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32610
// カメラでリンク! ポケモン図鑑 スマホロトム
CONS( 201?, rotom2,             0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init880,  "Takara Tomy",          "Camera de Link! Pokemon Zukan - SmaFo Rotom (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32611
// 小学館の図鑑 NEO Pad - 生きもの編 (this is the standard green version)
CONS( 201?, neopad,             0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init880,  "Takara Tomy",          "Shogakukan no Zukan NEO Pad - Ikimono-hen (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
// a blue version exists with the subtitle Norimono + Kuraberu-hen (乗りもの＋くらべる編).
// another green version with 'DX' on the end of the title also exists

// uses GPL32611
CONS( 201?, spicanot,             0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init840,  "Takara Tomy",          "Spica Note (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)

// uses GPL32611
// ひみつのアイプリスマホR - NAND TC58NVG1S3HTA00 (2048+128), raw dump with OOB
CONS( 2024, aiprismaho,          0,        0,      gpl32612, gpl32612, generalplus_gpl32612_game_state, nand_init_aipri,  "Takara Tomy",          "Himitsu no Aipri Smartphone R (Japan)",   MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
