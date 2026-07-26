// license:BSD-3-Clause
// copyright-holders:David Haywood, AISMIRIN
#ifndef MAME_TVGAMES_GENERALPLUS_GPL32611_H
#define MAME_TVGAMES_GENERALPLUS_GPL32611_H

#pragma once

#include "cpu/arm7/arm7.h"
#include "machine/spg2xx_audio.h"

#include "screen.h"

/*****************************************************************************

    GeneralPlus GPL32611B SoC (ARM7TDMI core, max 96MHz per datasheet).

    Peripheral behaviour in this class was reverse engineered dynamically by
    running the "Himitsu no Aipri Smartphone R" firmware and cross-checking
    against the GPL32900A programming guide, whose peripheral register
    layouts largely match. Register-level references below cite that guide.

    This is the SoC layer only: on-chip peripherals, the PPU, the NAND and
    ECC controllers, the event/interrupt fabric and the framebuffer scan-out.
    Board-level wiring (GPIO pin assignments, external I2C devices such as a
    touch panel, ADC channel sources, panel geometry) is supplied by a
    board subclass through the board_*() hooks.

*****************************************************************************/

// The GPL32611's SPU is the same register block as the SPG2xx one widened to
// 32-bit slots, but its ADPCM36 decoder only recognizes the end code in the
// frame-header position - its streams legally contain 0xffff data words
// (the aiprismaho BGM tracks carry dozens mid-stream, and their only
// header-position 0xffff is the final word). Divergences from the SPG2xx
// behaviour belong here, not in the shared device.
class gpl32611_spu_device : public spg2xx_audio_device
{
public:
	gpl32611_spu_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

protected:
	virtual bool adpcm36_end_in_header_only() const override { return true; }
};

DECLARE_DEVICE_TYPE(GPL32611_SPU, gpl32611_spu_device)


class generalplus_gpl32611_soc_state : public driver_device, public device_nvram_interface
{
public:
	generalplus_gpl32611_soc_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		device_nvram_interface(mconfig, *this),
		m_maincpu(*this, "maincpu"),
		m_screen(*this, "screen"),
		m_spu(*this, "spu")
	{ }

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	// ---- NVRAM: persist the pages the firmware's FTL has written ----------
	// The NAND is served from a writable copy of the "nand" ROM region, so the
	// only state worth keeping between sessions is the set of pages that now
	// differ from that region. The file therefore stores whole physical pages
	// (main + spare, m_nand_pagesize bytes each) keyed by page index:
	//
	//   "GP11NVR1"  magic, 8 bytes
	//   u32 le      page size in bytes (must match m_nand_pagesize)
	//   u32 le      number of page records that follow
	//   records:    u32 le page index, then page-size bytes of data
	//   "RTCMACRO"  optional trailer tag, 8 bytes
	//   32 bytes    RTC macro scratch registers (battery-backed on hardware)
	//
	// Storing whole pages keeps the file self-describing and lets the FTL's
	// spare-area bookkeeping (bad-block marks, ECC parity, generation counts)
	// ride along with the data it belongs to. A boot writes on the order of
	// 400 pages, so the file stays under a megabyte. The trailer is optional
	// so files from before it existed still load.
	virtual void nvram_default() override;
	virtual bool nvram_read(util::read_stream &file) override;
	virtual bool nvram_write(util::write_stream &file) override;

	void arm_map(address_map &map) ATTR_COLD;

	required_device<cpu_device> m_maincpu;
	required_device<screen_device> m_screen;
	optional_device<spg2xx_audio_device> m_spu;

	// Tone-color fetch for the SPU: the device asks by word address, which is
	// how the wave and loop address registers hold it.
	uint16_t spu_space_r(offs_t offset);

	uint32_t screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);
	void screen_vblank(int state);

	// ---- board hooks -------------------------------------------------------
	// GPIO reads pass through here so the board can wire inputs (buttons,
	// I2C SDA readback, card-detect overrides) onto the RAM-backed registers.
	virtual uint32_t board_gpio_in(uint32_t reg, uint32_t data) { return data; }
	// GPIO writes are forwarded here after being stored (bit-banged buses).
	virtual void board_gpio_out(uint32_t reg, uint32_t data) { }
	// ADC conversion result per channel (left-justified 16-bit).
	virtual uint16_t board_adc_sample(int ch) { return 0x0800; }
	// Called once per vblank after the SoC's own per-frame work, for
	// board-level input scheduling.
	virtual void board_vblank() { }

	// Push one byte into the UART RX fifo and raise the RX event.
	void uart_rx_push(uint8_t b);

	void postload_clear_txline();

	void post_event(uint32_t id);

	// NAND region helpers shared by the per-machine init functions.
	void nand_init(int blocksize, int blocksize_stripped);
	void bootstrap();

	// page/block size used by bootstrap() when copying NAND blocks into RAM;
	// set by nand_init() so the copy stride matches the dump layout.
	int m_bootstrap_blocksize = 0x840;
	// source byte range (in the "nand" region) that bootstrap() copies to RAM 0.
	uint32_t m_bootstrap_srcstart = 0xa0000;
	uint32_t m_bootstrap_srcend   = 0x1f0000;

	// physical page stride of the "nand" region (main + spare)
	uint32_t m_nand_pagesize = 0x880;
	// RAM-backed copy of the NAND so the FTL's program/erase work; boards may
	// patch known mastering defects here (see bch_encode for keeping the
	// spare-area parity consistent with such patches).
	std::vector<uint8_t> m_nand_data;

	// ---- NAND spare-area BCH codec ----------------------------------------
	// The ECC engine at 0xd0800000 implements a binary BCH code over GF(2^14)
	// (primitive polynomial x^14+x^12+x^11+x+1 = 0x5803) correcting t=16 bits
	// per 1024-byte sector. Each codeword covers 1024 data bytes followed by
	// four 0xff padding bytes, then 224 parity bits (28 bytes); a 2048-byte page
	// holds two codewords, laid out in its 128-byte spare area as
	// [user0(4) parity0(28) user1(4) parity1(28) 0xff*64]. Bit order is
	// LSB-first within each byte (byte i, bit b -> coefficient of
	// x^(codeword_bits-1-8*i-b)). Parameters were identified offline from the
	// dump itself: every non-erased sector of the dump decodes cleanly under
	// this code (33 sectors carry a correctable single-bit error).
	// The four bytes the padding occupies in the spare area are the FTL's own
	// bookkeeping and are outside the code - treating them as codeword content
	// makes the decoder revert the FTL's writes, which loses saved user data.
	// bch_decode corrects data (1028 bytes: sector + 0xff padding) and parity
	// (28 bytes) in place and returns the number of bits corrected, or -1 if
	// uncorrectable. bch_encode computes the 28 parity bytes for a codeword.
	int bch_decode(uint8_t *data, uint8_t *parity);
	void bch_encode(const uint8_t *data, uint8_t *parity);

private:
	void copy_block(int i, int blocksize, int blocksize_stripped, uint8_t* nandrom, int dest);

	std::vector<uint8_t> m_strippedrom;

	uint32_t unk_d000003c_r(offs_t offset, uint32_t mem_mask);

	// NAND ECC/BCH engine at 0xd0800000: +0x00 = command, +0x04 = main data
	// buffer address, +0x08 = spare buffer address, +0x14 = start (0->1),
	// +0x0c/+0x18 bit0 = done, +0x24 = corrected-bit count (the boot compares
	// it against a threshold of 0x3c at RAM 0x1f0d410). A start pulse runs the
	// BCH codec over the page buffers in RAM and corrects them in place.
	uint32_t d0800_r(offs_t offset, uint32_t mem_mask);
	void d0800_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void ecc_engine_run();
	uint32_t m_d0800regs[0x40] = { };
	int m_d0800log = 0;
	int m_ecclog = 0;

	// BCH codec internals (tables are rebuilt in machine_start, not saved).
	// GF(2^14) log/antilog tables, the degree-224 generator polynomial, a
	// byte-stepping remainder table and a bit-reversal table for the LSB-first
	// wire format.
	void bch_init();
	static constexpr int BCH_GF_M = 14;
	static constexpr int BCH_GF_N = (1 << BCH_GF_M) - 1;
	static constexpr int BCH_T = 16;
	static constexpr int BCH_PAR_BITS = 224;
	static constexpr int BCH_PAR_BYTES = 28;
	static constexpr int BCH_DATA_BYTES = 1028;
	static constexpr int BCH_CW_BITS = (BCH_DATA_BYTES + BCH_PAR_BYTES) * 8;
	static constexpr uint32_t BCH_PRIM_POLY = 0x5803;
	struct bch_rem { uint64_t w[4]; };
	bch_rem bch_remainder(const uint8_t *bytes, int n) const;
	uint16_t m_bch_exp[BCH_GF_N * 2] = { };
	int16_t m_bch_log[BCH_GF_N + 1] = { };
	uint8_t m_bch_gen[BCH_PAR_BITS + 1] = { };
	bch_rem m_bch_mod8[256] = { };
	uint8_t m_bch_rev8[256] = { };

	// interrupt controller stub at 0xff000000 (analysis WIP). A 60Hz vblank sets a pending bit;
	// while pending, the ARM IRQ line is asserted. The handler's ack write clears it.
	uint32_t ff_r(offs_t offset, uint32_t mem_mask);
	void ff_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void update_irq();
	uint32_t m_ff_regs[0x40] = { };
	uint32_t m_ff_pending = 0;
	int m_fflog = 0;

	// event/interrupt controller at 0xd0100000. The IRQ-mode dispatcher
	// (0x1294f4 -> 0x32260) reads +0x38 bit0 (1 = nothing pending) and drains event ids
	// (1..0x20) from +0x28, calling the handlers registered at RAM 0x1ef980.
	uint32_t d0100_r(offs_t offset, uint32_t mem_mask);
	void d0100_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_d0100regs[0x40] = { };
	int m_d0100log = 0;
	// pending event id fifo; the ARM IRQ line is held asserted while it is non-empty.
	uint32_t m_d0100_fifo[16] = { };
	uint32_t m_d0100_fifo_head = 0;
	uint32_t m_d0100_fifo_count = 0;

	// display controller at 0xd0300000: 4-channel system DMA + vblank/done
	// interrupt status at +0x1fc (write-1-to-clear), consumed by the event-24
	// handler at 0x2f844.
	uint32_t d0300_r(offs_t offset, uint32_t mem_mask);
	void d0300_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void dma_transfer(int ch);
	static bool dma_dst_dac_channel(uint32_t dst, int &dacch);
	uint32_t m_d0300regs[0x80] = { };
	uint32_t m_d0300_irqstat = 0;

	// RTOS-tick timer block at 0xc0020000: +0x70 free-running counter used by
	// the software delay loop at 0x3cc28.
	uint32_t c0020_r(offs_t offset, uint32_t mem_mask);
	void c0020_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_c0020regs[0x40] = { };

	// GPIO / system-config block at 0xc0000000: RAM-backed registers with the
	// board hooks applied on top (see board_gpio_in/board_gpio_out).
	uint32_t c0000_r(offs_t offset, uint32_t mem_mask);
	void c0000_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_c0000regs[0x40] = { };
	int m_c0000log = 0;

	// SD host / RTC window at 0xc0090000. RTC register file behind it:
	// index in +0x08 (idx<<3, bit0 = write), data via +0x0c (write) / +0x10
	// (read). idx 0-2 = sec/min/hour, 3-4 = 12-bit day counter, 5-7 = alarm
	// sec/min/hour, 8 = control (bit 6 is a write-key the app sets on every
	// store and expects to read back clear), 9 = interrupt status
	// (write-1-to-clear; bit 5 = 1Hz second tick, bit 4 = alarm match),
	// 10 = interrupt enable. The app's per-tick handler (0x32c20) polls
	// status AND enable and clears each bit it services, so status bits that
	// read back set forever put it in an endless service loop.
	uint32_t c0090_r(offs_t offset, uint32_t mem_mask);
	void c0090_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_c0090regs[0x40] = { };
	int m_c0090log = 0;
	// Battery-backed macro registers other than the time counter. All zero
	// after a power loss (the part's "reliable code" behaviour); persisted
	// via the NVRAM trailer so state the app stores here survives sessions.
	uint8_t m_rtc_regs[32] = { };
	uint8_t m_rtc_int_status = 0;
	// The RTC counts in its own registers, like the part does: a 1Hz tick
	// carries seconds into minutes, minutes into hours and hours into a 12-bit
	// day counter, and a write simply replaces a field. Modelling it as a
	// single seconds offset instead made writes lossy (the firmware sets
	// seconds, minutes and hours in three separate transactions, and emulated
	// time advances between them) and let the offset go negative, which wrapped
	// the read path after a reset.
	//
	// The fields are seeded from the host clock in machine_start(). The day
	// counter has no epoch we can anchor, so it gets the host's day-of-year
	// purely so it advances in step with the host date; the firmware derives
	// its displayed date from its own stored settings, not from this counter.
	uint8_t m_rtc_sec = 0;
	uint8_t m_rtc_min = 0;
	uint8_t m_rtc_hour = 0;
	uint32_t m_rtc_day = 0;
	emu_timer *m_rtc_timer = nullptr;
	TIMER_CALLBACK_MEMBER(rtc_tick);
	uint32_t rtc_read_reg(uint32_t idx);
	void rtc_write_reg(uint32_t idx, uint32_t v);
	int m_rtclog = 0;

	// System tick timer block at 0xc0040000: +0x50 = control (bit 8 enable,
	// bit 15 software resync latch - reads back clear), +0x54 = IRQ status
	// (write-1-to-clear), +0x58 = IRQ enable. Status bit 0x100 is the OS
	// millisecond tick (event 1, callback 0x36a30 -> ms counter 0x28ad04).
	uint32_t c0040_r(offs_t offset, uint32_t mem_mask);
	void c0040_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	TIMER_CALLBACK_MEMBER(c0040_tick);
	uint32_t m_c0040regs[0x40] = { };
	uint32_t m_c0040sts = 0;
	emu_timer *m_c0040_timer = nullptr;
	int m_c0040log = 0;

	// SD card controllers (SDC0 at 0xc00a0000, SDC1 at 0xc00b0000), register
	// layout matches GPL32900A P_SDCX_*. No card is present, so STATUS reads
	// as command-complete + response timeout with CARDPRE (bit 12) clear.
	template <int Ch> uint32_t sdc_r(offs_t offset, uint32_t mem_mask);
	template <int Ch> void sdc_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_sdcregs[2][0x10] = { };
	int m_sdclog = 0;

	// Periodic timer block at 0xc0030000: 3 channels, control at +0/+4/+8
	// (bit15 = irq pending on read / write-1-to-clear, bits 14-13 = enable,
	// low bits = divider), +0x20 = global ack. The app arms channel 2 with
	// 0xe003 for its frame-pacing tick (event 2, handler 0x3bd64 -> 0x67cc0).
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

	// ADC / touch controller at 0xc00c0000: +0x04 = control/status (bits2:0 =
	// channel select, bit6 = arm, bit15 = done, bit7 = data valid), +0x08 =
	// conversion sample. A conversion completes into +0x08 and raises event 29.
	uint32_t c00c0_r(offs_t offset, uint32_t mem_mask);
	void c00c0_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void adc_convert();
	uint32_t m_c00c0regs[0x40] = { };
	bool m_adc_armed = false;
	int m_c00c0log = 0;

	// SPU (sound) at 0xd0400000: globals at +0x0e00 (with a +0x80 mirror for
	// channels 16-31), 32 channel attribute sets at +0x1000 and 32 phase sets
	// at +0x1800, all on a 0x40 stride (GPL32900A guide ch.29).
	//
	// ANALYSIS SCAFFOLDING - NOT FOR UPSTREAM. The registers are forwarded to
	// MAME's spg2xx_audio_device, which implements this same Sunplus/GeneralPlus
	// sound block including ADPCM. The two are the same registers in the same
	// order, differing only in how they are packed: spg2xx indexes 16-bit words
	// as (channel << 4) | reg, this part gives each register a 32-bit slot, so
	// reg N of channel C is at +0x1000 + C*0x40 + N*4. The guide's 281.25kHz
	// frame rate is the rate that device runs its channels at, which is what
	// makes borrowing it defensible while the hardware is being explored.
	//
	// A GPL32611 driver should not reach into another SoC family's device
	// through an address shim, so this has to be replaced by a proper device
	// for this part before any upstream submission.
	uint32_t d0400_r(offs_t offset, uint32_t mem_mask);
	void d0400_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	// Audio DAC at 0xc00d0000: two channels 0x20 apart, each with a 16-entry
	// sample fifo. Reversed from the firmware's init (0x2eb24 / 0x2eb84) and
	// its fifo-refill handlers (0x2e904, 0x2e9d0):
	//
	//   +0x00  control / status. bit15 = interrupt status, written back as 1
	//          to acknowledge; bit14 is cleared by the handler when the source
	//          buffer runs out; bits 11-10 enable the channel.
	//   +0x04  fifo write port, signed 16-bit samples (the firmware feeds it
	//          either one sample at a time from the handler or in bulk over
	//          system DMA channel 0, 0x800 samples at a time).
	//   +0x08  bit15 = fifo full, bits 7:4 = refill threshold (set to 8).
	//
	// The handler acknowledges, then pushes (16 - threshold) samples while the
	// full flag is clear, so the fifo is 16 deep and the channel asks for more
	// once it has drained to the threshold. Draining is driven by a timer at
	// the sample rate.
	//
	// The rate is not programmed through these registers - the init writes
	// fixed bit patterns, not a divider - so it is taken from the content the
	// firmware plays: every audio file in the resource partition carries
	// 16000, in BGMXXA18's header, in the "SPF2ALP" DRM streams and in the
	// "GENERALPLUS SP" sound bank alike. Where the DAC actually gets that
	// clock from has not been traced.
	uint32_t c00d0_r(offs_t offset, uint32_t mem_mask);
	void c00d0_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	TIMER_CALLBACK_MEMBER(dac_tick);
	void dac_update_irq(int ch);
	// bit11 gates playback: the firmware runs a channel as 0x3800 and parks it
	// as 0x3000. bit14 is the "fifo wants data" request: it is raised when a
	// running channel drains to the threshold, and the refill handler clears
	// it once its source buffer is exhausted, which is how the firmware says
	// "stop asking" - without honouring that the channel would interrupt at
	// the sample rate forever with nothing to play.
	static constexpr uint32_t DAC_CTRL_RUN = 0x800;
	static constexpr uint32_t DAC_CTRL_REQ = 0x4000;
	static constexpr int DAC_FIFO_SIZE = 16;
	static constexpr int DAC_SAMPLE_RATE = 16000;
	uint32_t m_c00d0regs[0x10] = { };
	int16_t m_dac_fifo[2][DAC_FIFO_SIZE] = { };
	uint32_t m_dac_fifo_head[2] = { };
	uint32_t m_dac_fifo_count[2] = { };
	int16_t m_dac_last[2] = { };
	// A block handed over by system DMA. The firmware fires one of these and
	// immediately reuses the DMA channel for something else, so the hardware
	// cannot be pushing it through the 16-entry refill fifo a sample at a
	// time - it takes the whole block. Model that as a separate playback
	// buffer the channel drains from; the fifo above stays the path the
	// interrupt-driven refill handler uses. (0x800 samples at the current
	// rate is 64ms, a plausible double-buffer, but the real depth and whether
	// the DAC instead fetches from memory itself are not established.)
	std::vector<int16_t> m_dac_dma_buf[2];
	uint32_t m_dac_dma_pos[2] = { };
	uint32_t m_dac_pushed[2] = { };
	uint32_t m_dac_drained[2] = { };
	uint32_t m_dac_dropped[2] = { };
	uint32_t m_dac_starved[2] = { };
	uint32_t m_dac_ticks = 0;
	emu_timer *m_dac_timer = nullptr;
	int m_c00d0log = 0;

	// UART at 0xc0060000. +0x00 = data (write = TX byte, read = RX byte),
	// +0x10 = status: bit15 (0x8000) = RX data pending, bit4 (0x10) = RX fifo
	// empty. The event-14 handler (0x3cd7c) drains RX into the shell's ring
	// buffer. TX is decoded to the log one line at a time.
	uint32_t uart_r(offs_t offset, uint32_t mem_mask);
	void uart_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	// TX line assembly is log-cosmetic only; it is cleared on state load
	// instead of being serialized.
	std::string m_uart_txline;
	uint32_t m_uart_txline_lastlen = 0;
	// RX fifo as a fixed ring so it can be part of the save state.
	uint8_t m_uart_rx[64] = { };
	uint32_t m_uart_rx_head = 0;
	uint32_t m_uart_rx_count = 0;

	// NAND controller register block at 0xd0900000..0xd09001ff.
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
	// internal page read pointer: a READ (0x30) selects a page and resets the pointer to the
	// column; each DMA advances it, so main (first 0x800) then spare (next 0x80) come out in order.
	uint32_t m_nand_bufrow = 0;
	uint32_t m_nand_bufptr = 0;
	// set by PAGE PROGRAM (0x80), cleared once the transfer latches the address
	bool m_nand_addr_pending = false;
	int m_nandlog = 0;
};

#endif // MAME_TVGAMES_GENERALPLUS_GPL32611_H
