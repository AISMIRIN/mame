// license:BSD-3-Clause
// copyright-holders:David Haywood, AISMIRIN

/*****************************************************************************

    GeneralPlus GPL32611B based machines with external NAND storage.

    Himitsu no Aipri Smartphone R (Takara Tomy, 2024)
      SoC   GPL32611B-D01A-QLM64 (IC101 marking read off the board)
      NAND  KIOXIA TC58NVG1S3HTA00 (2Gbit SLC, 2048+128 byte pages)
      Panel 480x800 portrait TFT with a capacitive touch overlay driven
            by an external I2C touch controller (device 0x2e)
      Board BF-P253100F000L VGA Version 0.6

    The board layer here supplies what is wiring rather than silicon: the
    touch controller as a bit-banged I2C slave on the GPIO block, the
    home/back button on GPIO pin 0x6e, the battery sense on ADC channel 3,
    the panel geometry, and the NAND image bring-up.

*****************************************************************************/

#include "emu.h"
#include "generalplus_gpl32611.h"

#include "softlist_dev.h"
#include "speaker.h"


namespace {

class aiprismaho_state : public generalplus_gpl32611_soc_state
{
public:
	aiprismaho_state(const machine_config &mconfig, device_type type, const char *tag) :
		generalplus_gpl32611_soc_state(mconfig, type, tag),
		m_io_touch_x(*this, "TOUCH_X"),
		m_io_touch_y(*this, "TOUCH_Y"),
		m_io_pen(*this, "PEN"),
		m_io_home(*this, "HOME")
	{ }

	void aiprismaho(machine_config &config);

	void nand_init_aipri();

protected:
	virtual void machine_start() override ATTR_COLD;

	virtual uint32_t board_gpio_in(uint32_t reg, uint32_t data) override;
	virtual void board_gpio_out(uint32_t reg, uint32_t data) override;
	virtual uint16_t board_adc_sample(int ch) override;
	virtual void board_vblank() override;

private:
	// Live input: touch position + pen as absolute pointer ports, home/back
	// button as a digital port. Sampled once per frame in board_vblank so
	// scripted (Lua set_value) and interactive input take the same path.
	required_ioport m_io_touch_x;
	required_ioport m_io_touch_y;
	required_ioport m_io_pen;
	required_ioport m_io_home;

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

	// Current pointer state fed to the touch packet builder, sampled from the
	// ioports once per frame in board_vblank().
	bool m_touch_down = false;
	uint16_t m_touch_x = 0, m_touch_y = 0;
};


void aiprismaho_state::touch_build_packet()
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

void aiprismaho_state::touch_i2c_write(uint32_t data)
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

uint32_t aiprismaho_state::board_gpio_in(uint32_t reg, uint32_t data)
{
	// GPIO pin 0x66 (port 6 data at +0xc0, bit 6) is the SD card-detect input,
	// active high. The app's pin setup writes leave the bit set in the RAM-backed
	// register, which reads back as "card inserted" and traps the app in an SD
	// mount retry loop. Force it clear: no card present. Pin 0x6e (bit 0x4000)
	// on the same register is the home/back button (active high); it is wired
	// to the HOME port (it must never follow the touch input - doing so made
	// every tap double as a button click, exiting sub-apps back to the menu).
	if (reg == 0xc0)
	{
		data &= ~0x4040;
		if (m_io_home->read() & 1)
			data |= 0x4000;
	}
	// GPIO data input at +0x20: SDA input (bit 0x40) is driven by the touch I2C
	// slave; the firmware bit-bangs the bus and samples the level here.
	if (reg == 0x20)
	{
		if (m_i2c_sda_out)
			data |= 0x40;
		else
			data &= ~0x40;
	}
	return data;
}

void aiprismaho_state::board_gpio_out(uint32_t reg, uint32_t data)
{
	if (reg == 0x28) // GPIO data output: touch I2C bus (SDA 0x40, SCL 0x20)
		touch_i2c_write(data);
}

uint16_t aiprismaho_state::board_adc_sample(int ch)
{
	// Channel 3 is the battery voltage sense, delivered left-justified 16-bit:
	// the monitor (0x6e800) averages 8 samples and maps <=0x8ae9 to "empty",
	// which drops the app into the "please charge" screen. Report full scale
	// there; everything else (touch panel) rests at mid-scale.
	return (ch == 3) ? 0xfff0 : 0x0800;
}

void aiprismaho_state::board_vblank()
{
	// Pointer input via the ioports, sampled once per frame. The bit-banged
	// I2C slave lets the firmware's panel driver see the pen-down and read a
	// 28-byte coordinate packet (device 0x2e, register 0x2c); the parser at
	// 0x6f9c4 stores accepted points at 0x283118 and the gesture layer acts
	// on them. The panel is polled ~17 times/s and a release only counts as
	// a tap while the hold counter is <= 12 polls, so keep each press under
	// ~0.7s (30 frames works). Scripted input drives the same ports from the
	// Lua harness (tools/harness/aipri.lua), which keeps replay deterministic;
	// interactive mouse/touch input takes the identical path.
	m_touch_down = (m_io_pen->read() & 1) != 0;
	if (m_touch_down)
	{
		m_touch_x = uint16_t(m_io_touch_x->read());
		m_touch_y = uint16_t(m_io_touch_y->read());
	}
}

void aiprismaho_state::machine_start()
{
	generalplus_gpl32611_soc_state::machine_start();

	// The dump has what looks like a single-bit read error. On real hardware the SoC's
	// own BCH engine (parity in each page's spare area; the NAND part is a raw SLC and
	// is understood to carry no on-die ECC of its own) would be expected to correct it
	// transparently - an inference from the datasheet's BCH feature, not something
	// reproduced here, as the BCH parameters have not been identified. This driver does
	// not emulate ECC yet, so the raw bit error surfaces in G05A's "Puri-usa room" cell data
	// (an EPK1 LZSS blob at G05A.BIN 0x168c). The error is in the *compressed stream*, not
	// the checksum trailer: match-token 54260's low offset byte reads back as 0x23 with bit1
	// set that should be clear (0x21). That token is the best-supported candidate rather
	// than a proven culprit - 53365 also restores the checksum, but its correction
	// introduces far more collateral damage (58 newly-corrupt bytes against 3). The +2
	// offset makes that copy reach 2 ring slots too far, seeding a pink (pen 3) pixel into
	// the blue wallpaper fill; because the fill is a period-32 RLE self-copy, the bad pixel
	// replicates straight down its column and shows as a vertical pink line (visible across
	// cell chars 0xae..0xc4, e.g. char 0xb8 col36-37). Clearing bit1 removes 455 replicated
	// pink bytes plus a 9-byte diagonal edge, and - because the checksum trailer is a
	// byte-sum of the compressed stream - drops sum(comp)-trailer from +2 to 0, so the
	// stored trailer (0x02bf2d5d) is correct as-is. Full-dump offset 0x19e848c (page 0x30c4
	// col 0x28c). TODO: replace this point patch with real spare-area ECC correction in
	// the NAND read path so any other latent bit errors are handled too.
	if (m_nand_data.size() > 0x19e848c && m_nand_data[0x19e848c] == 0x23)
		m_nand_data[0x19e848c] = 0x21;

	// save-state registration for the board-level state
	save_item(NAME(m_i2c_scl));
	save_item(NAME(m_i2c_sda));
	save_item(NAME(m_i2c_mode));
	save_item(NAME(m_i2c_bit));
	save_item(NAME(m_i2c_shift));
	save_item(NAME(m_i2c_byteidx));
	save_item(NAME(m_i2c_reg));
	save_item(NAME(m_i2c_addressed));
	save_item(NAME(m_i2c_pending_tx));
	save_item(NAME(m_i2c_skip_clock));
	save_item(NAME(m_i2c_tx_first));
	save_item(NAME(m_i2c_sda_out));
	save_item(NAME(m_i2c_txbuf));
	save_item(NAME(m_i2c_txlen));
	save_item(NAME(m_i2c_txpos));
	save_item(NAME(m_touch_down));
	save_item(NAME(m_touch_x));
	save_item(NAME(m_touch_y));
}

static INPUT_PORTS_START( aiprismaho )
	PORT_START("TOUCH_X")
	PORT_BIT( 0x1ff, 240, IPT_LIGHTGUN_X ) PORT_CROSSHAIR(X, 1.0, 0.0, 0) PORT_MINMAX(0, 479) PORT_SENSITIVITY(45) PORT_KEYDELTA(15)

	PORT_START("TOUCH_Y")
	PORT_BIT( 0x3ff, 400, IPT_LIGHTGUN_Y ) PORT_CROSSHAIR(Y, 1.0, 0.0, 0) PORT_MINMAX(0, 799) PORT_SENSITIVITY(45) PORT_KEYDELTA(15)

	PORT_START("PEN")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Pen / Touch")

	PORT_START("HOME")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_NAME("Home/Back")
INPUT_PORTS_END

void aiprismaho_state::aiprismaho(machine_config &config)
{
	// GPL32611B carries an ARM7TDMI (ARMv4T); MAME's ARM7 device is the
	// matching core. The datasheet caps the CPU clock at 96MHz, but timing in
	// this driver is event-driven and was baselined at 240MHz; the clock is
	// kept until the frame-anchored input scripting can be re-anchored.
	ARM7(config, m_maincpu, 240'000'000);
	m_maincpu->set_addrmap(AS_PROGRAM, &aiprismaho_state::arm_map);

	// SCREEN_TYPE_LCD: square pixels, so the 480x800 visarea yields the panel's
	// native 3:5 portrait aspect (RASTER would fall back to a 4:3 physical aspect).
	SCREEN(config, m_screen, SCREEN_TYPE_LCD);
	m_screen->set_refresh_hz(60);
	m_screen->set_size(480, 820);
	m_screen->set_visarea(0, 480-1, 0, 800-1); // 480x800 portrait panel (PPU res reg d050036c = 0x01e00320)
	m_screen->set_screen_update(FUNC(aiprismaho_state::screen_update));
	m_screen->screen_vblank().set(FUNC(aiprismaho_state::screen_vblank));

	SPEAKER(config, "speaker", 2).front();
}

// aiprismaho: raw TC58NVG1S3HTA00 dump with 0x880 (2048 main + 128 spare) pages.
// Pages 0..1023 are a repeated "NAND" config header; the boot image (ARM vector table,
// linked to run at address 0) starts at page 1024. bootstrap() copies the main area of
// pages 1024..2559 to RAM 0; the NAND controller then serves the rest (main + spare) on demand.
void aiprismaho_state::nand_init_aipri()
{
	m_nand_pagesize      = 0x880;      // physical page stride (main + spare)
	m_bootstrap_srcstart = 0x200000;   // page 1024 (index = 0x200000 / 0x800)
	m_bootstrap_srcend   = 0x500000;   // page 2560
	nand_init(0x880, 0x800);           // stride 0x880, keep the 0x800 main area
	bootstrap();
}

// GPL32611 - Himitsu no Aipri Smartphone R
// NAND is TC58NVG1S3HTA00 (KIOXIA/Toshiba 2Gbit SLC): 2048 main + 128 spare per page,
// 131072 pages -> 0x11000000 bytes total (raw dump, OOB/spare included).
ROM_START( aiprismaho )
	ROM_REGION( 0x11000000, "nand", ROMREGION_ERASE00 )
	ROM_LOAD( "tc58nvg1s3hta00.bin", 0x0000, 0x11000000, CRC(fdcd75dc) SHA1(08012183d4d8f674b4d449c8f02d4495e832300d) )
ROM_END

} // anonymous namespace


//    year, name,        parent, compat, machine,     input,       class,            init,            company,       fullname,                                 flags
CONS( 2024, aiprismaho,  0,      0,      aiprismaho,  aiprismaho,  aiprismaho_state, nand_init_aipri, "Takara Tomy", "Himitsu no Aipri Smartphone R (Japan)",  MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
