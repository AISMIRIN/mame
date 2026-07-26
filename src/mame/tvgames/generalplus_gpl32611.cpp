// license:BSD-3-Clause
// copyright-holders:David Haywood, AISMIRIN

// GeneralPlus GPL32611B SoC peripheral implementation. See the header for an
// overview and provenance of the register-level knowledge.

#include "emu.h"
#include "generalplus_gpl32611.h"



uint32_t generalplus_gpl32611_soc_state::unk_d000003c_r(offs_t offset, uint32_t mem_mask)
{
	return machine().rand();
}


/*****************************************************************************
    NVRAM: the pages the firmware's FTL has programmed since power-on. See the
    header for the file layout.
*****************************************************************************/

static constexpr char NVRAM_MAGIC[8] = { 'G', 'P', '1', '1', 'N', 'V', 'R', '1' };

void generalplus_gpl32611_soc_state::nvram_default()
{
	// Nothing to do: machine_start() already loaded m_nand_data from the ROM
	// region, which is exactly the factory state.
}

bool generalplus_gpl32611_soc_state::nvram_read(util::read_stream &file)
{
	uint8_t header[16];
	auto const [err, actual] = read(file, header, sizeof(header));
	if (err || actual != sizeof(header))
		return false;
	if (memcmp(header, NVRAM_MAGIC, sizeof(NVRAM_MAGIC)))
	{
		logerror("nvram_read: bad magic, ignoring saved NAND pages\n");
		return false;
	}

	const uint32_t pagesize = header[8] | (header[9] << 8) | (header[10] << 16) | (header[11] << 24);
	const uint32_t pagecount = header[12] | (header[13] << 8) | (header[14] << 16) | (header[15] << 24);
	if (pagesize != m_nand_pagesize)
	{
		logerror("nvram_read: page size %u does not match this machine's %u, ignoring saved NAND pages\n",
				pagesize, m_nand_pagesize);
		return false;
	}

	const uint32_t maxpage = m_nand_data.size() / m_nand_pagesize;
	std::vector<uint8_t> page(pagesize);
	for (uint32_t i = 0; i < pagecount; i++)
	{
		uint8_t idxbuf[4];
		auto const [ierr, iact] = read(file, idxbuf, sizeof(idxbuf));
		if (ierr || iact != sizeof(idxbuf))
		{
			logerror("nvram_read: truncated after %u of %u pages\n", i, pagecount);
			return false;
		}
		const uint32_t idx = idxbuf[0] | (idxbuf[1] << 8) | (idxbuf[2] << 16) | (idxbuf[3] << 24);

		auto const [derr, dact] = read(file, &page[0], pagesize);
		if (derr || dact != pagesize)
		{
			logerror("nvram_read: truncated in page %u data\n", idx);
			return false;
		}
		if (idx >= maxpage)
		{
			logerror("nvram_read: page %u out of range (max %u), ignoring saved NAND pages\n", idx, maxpage);
			return false;
		}
		std::copy(page.begin(), page.end(), m_nand_data.begin() + (uint64_t(idx) * pagesize));
	}

	logerror("nvram_read: restored %u NAND pages\n", pagecount);
	return true;
}

bool generalplus_gpl32611_soc_state::nvram_write(util::write_stream &file)
{
	// Everything that differs from the factory image is what the FTL wrote.
	uint8_t const *const pristine = memregion("nand")->base();
	const uint32_t pagesize = m_nand_pagesize;
	const uint32_t maxpage = m_nand_data.size() / pagesize;

	std::vector<uint32_t> dirty;
	for (uint32_t p = 0; p < maxpage; p++)
	{
		const uint64_t off = uint64_t(p) * pagesize;
		if (memcmp(&m_nand_data[off], pristine + off, pagesize))
			dirty.push_back(p);
	}

	uint8_t header[16];
	memcpy(header, NVRAM_MAGIC, sizeof(NVRAM_MAGIC));
	const uint32_t count = dirty.size();
	for (int i = 0; i < 4; i++)
	{
		header[8 + i] = (pagesize >> (i * 8)) & 0xff;
		header[12 + i] = (count >> (i * 8)) & 0xff;
	}
	if (std::get<0>(write(file, header, sizeof(header))))
		return false;

	for (uint32_t p : dirty)
	{
		uint8_t idxbuf[4];
		for (int i = 0; i < 4; i++)
			idxbuf[i] = (p >> (i * 8)) & 0xff;
		if (std::get<0>(write(file, idxbuf, sizeof(idxbuf))))
			return false;
		if (std::get<0>(write(file, &m_nand_data[uint64_t(p) * pagesize], pagesize)))
			return false;
	}

	logerror("nvram_write: stored %u modified NAND pages\n", count);
	return true;
}


/*****************************************************************************
    NAND spare-area BCH codec (see the header for the code parameters and
    how they were identified from the dump).
*****************************************************************************/

void generalplus_gpl32611_soc_state::bch_init()
{
	// GF(2^14) antilog/log tables
	uint32_t x = 1;
	for (int i = 0; i < BCH_GF_N; i++)
	{
		m_bch_exp[i] = x;
		m_bch_log[x] = i;
		x <<= 1;
		if (x & (1 << BCH_GF_M))
			x ^= BCH_PRIM_POLY;
	}
	for (int i = 0; i < BCH_GF_N; i++)
		m_bch_exp[BCH_GF_N + i] = m_bch_exp[i];
	m_bch_log[0] = -1;

	auto gf_mul = [this](uint16_t a, uint16_t b) -> uint16_t
	{
		return (a && b) ? m_bch_exp[m_bch_log[a] + m_bch_log[b]] : 0;
	};

	// generator polynomial: product of the minimal polynomials of
	// alpha^1 .. alpha^(2t), degree 224. m_bch_gen[i] = coefficient of x^i.
	std::vector<uint8_t> used(BCH_GF_N, 0);
	std::vector<uint8_t> gen = { 1 };
	for (int i = 1; i <= 2 * BCH_T; i++)
	{
		if (used[i])
			continue;
		// minimal polynomial of alpha^i: roots are the conjugacy class {i*2^k}
		std::vector<uint16_t> mp = { 1 };
		int e = i;
		do
		{
			used[e] = 1;
			std::vector<uint16_t> nx(mp.size() + 1, 0);
			for (size_t j = 0; j < mp.size(); j++)
			{
				nx[j + 1] ^= mp[j];
				nx[j] ^= gf_mul(mp[j], m_bch_exp[e]);
			}
			mp = std::move(nx);
			e = (e * 2) % BCH_GF_N;
		} while (e != i);
		std::vector<uint8_t> ng(gen.size() + mp.size() - 1, 0);
		for (size_t a = 0; a < gen.size(); a++)
			if (gen[a])
				for (size_t b = 0; b < mp.size(); b++)
					ng[a + b] ^= (mp[b] & 1);
		gen = std::move(ng);
	}
	std::copy(gen.begin(), gen.end(), m_bch_gen);

	// bit-reversal table for the LSB-first wire format
	for (int v = 0; v < 256; v++)
	{
		uint8_t r = 0;
		for (int b = 0; b < 8; b++)
			if (v & (1 << b))
				r |= 0x80 >> b;
		m_bch_rev8[v] = r;
	}

	// byte-stepping remainder table: m_bch_mod8[v] = remainder of the 8-bit
	// value v (MSB-first) placed just above the 224-bit remainder register.
	// Register layout: w[0] bit63..w[2] bit0 = x^223..x^32, w[3] bits63..32 =
	// x^31..x^0 (the low half of w[3] is unused).
	for (int v = 0; v < 256; v++)
	{
		uint8_t bits[232] = { }; // bits[i] = coefficient of x^(231-i)
		for (int b = 0; b < 8; b++)
			bits[b] = (v >> (7 - b)) & 1;
		for (int i = 0; i < 8; i++)
		{
			if (!bits[i])
				continue;
			for (int j = 0; j <= BCH_PAR_BITS; j++)
				bits[231 - (7 - i + j)] ^= m_bch_gen[j];
		}
		bch_rem r{};
		for (int e = 223; e >= 0; e--)
		{
			if (!bits[231 - e])
				continue;
			const int pos = 223 - e;
			const int word = pos / 64;
			const int off = (word == 3) ? (63 - (pos - 192)) : (63 - (pos % 64));
			r.w[word] |= uint64_t(1) << off;
		}
		m_bch_mod8[v] = r;
	}
}

// Remainder of input * x^224 modulo the generator, processing the wire-format
// bytes (LSB-first per byte) through the MSB-first division register.
generalplus_gpl32611_soc_state::bch_rem generalplus_gpl32611_soc_state::bch_remainder(const uint8_t *bytes, int n) const
{
	bch_rem r{};
	for (int i = 0; i < n; i++)
	{
		const uint8_t top = uint8_t(r.w[0] >> 56);
		r.w[0] = (r.w[0] << 8) | (r.w[1] >> 56);
		r.w[1] = (r.w[1] << 8) | (r.w[2] >> 56);
		r.w[2] = (r.w[2] << 8) | (r.w[3] >> 56);
		r.w[3] = (r.w[3] << 8);
		const bch_rem &t = m_bch_mod8[top ^ m_bch_rev8[bytes[i]]];
		r.w[0] ^= t.w[0];
		r.w[1] ^= t.w[1];
		r.w[2] ^= t.w[2];
		r.w[3] ^= t.w[3];
	}
	return r;
}

void generalplus_gpl32611_soc_state::bch_encode(const uint8_t *data, uint8_t *parity)
{
	const bch_rem r = bch_remainder(data, BCH_DATA_BYTES);
	for (int i = 0; i < BCH_PAR_BYTES; i++)
	{
		uint8_t byte = 0;
		for (int b = 0; b < 8; b++)
		{
			const int pos = i * 8 + b;
			const int word = pos / 64;
			const int off = (word == 3) ? (63 - (pos - 192)) : (63 - (pos % 64));
			if ((r.w[word] >> off) & 1)
				byte |= 0x80 >> b;
		}
		parity[i] = m_bch_rev8[byte];
	}
}

int generalplus_gpl32611_soc_state::bch_decode(uint8_t *data, uint8_t *parity)
{
	uint8_t cw[BCH_DATA_BYTES + BCH_PAR_BYTES];
	memcpy(cw, data, BCH_DATA_BYTES);
	memcpy(cw + BCH_DATA_BYTES, parity, BCH_PAR_BYTES);
	const bch_rem r = bch_remainder(cw, BCH_DATA_BYTES + BCH_PAR_BYTES);
	if (!(r.w[0] | r.w[1] | r.w[2] | r.w[3]))
		return 0;

	auto gf_mul = [this](uint16_t a, uint16_t b) -> uint16_t
	{
		return (a && b) ? m_bch_exp[m_bch_log[a] + m_bch_log[b]] : 0;
	};

	// syndromes S_i = r(alpha^i); the remainder register holds bit pos p as
	// coefficient of x^(223-p)
	uint16_t synd[2 * BCH_T + 1] = { };
	for (int i = 1; i <= 2 * BCH_T; i++)
	{
		uint16_t s = 0;
		for (int pos = 0; pos < BCH_PAR_BITS; pos++)
		{
			const int word = pos / 64;
			const int off = (word == 3) ? (63 - (pos - 192)) : (63 - (pos % 64));
			if ((r.w[word] >> off) & 1)
				s ^= m_bch_exp[(int64_t(i) * (223 - pos)) % BCH_GF_N];
		}
		synd[i] = s;
	}

	// Berlekamp-Massey: find the error locator polynomial C(x), degree L
	uint16_t elp[2 * BCH_T + 2] = { }, prev[2 * BCH_T + 2] = { }, tmp[2 * BCH_T + 2];
	elp[0] = 1;
	prev[0] = 1;
	int lc = 0, shift = 1;
	uint16_t bd = 1;
	for (int n = 0; n < 2 * BCH_T; n++)
	{
		uint16_t d = synd[n + 1];
		for (int i = 1; i <= lc; i++)
			d ^= gf_mul(elp[i], synd[n + 1 - i]);
		if (d == 0)
		{
			shift++;
		}
		else
		{
			const uint16_t coef = gf_mul(d, m_bch_exp[BCH_GF_N - m_bch_log[bd]]);
			if (2 * lc <= n)
			{
				memcpy(tmp, elp, sizeof(tmp));
				for (int i = 0; i + shift <= 2 * BCH_T + 1; i++)
					if (prev[i])
						elp[i + shift] ^= gf_mul(coef, prev[i]);
				lc = n + 1 - lc;
				memcpy(prev, tmp, sizeof(prev));
				bd = d;
				shift = 1;
			}
			else
			{
				for (int i = 0; i + shift <= 2 * BCH_T + 1; i++)
					if (prev[i])
						elp[i + shift] ^= gf_mul(coef, prev[i]);
				shift++;
			}
		}
	}
	if (lc > BCH_T)
		return -1;

	// Chien search. The byte-wise division computed remainder of input*x^224,
	// so the syndromes carry an extra alpha^(224*i) factor: probe exponent
	// e+224 for codeword coefficient x^e.
	int found = 0;
	for (int e = 0; e < BCH_CW_BITS && found < lc; e++)
	{
		const int me = (BCH_GF_N - ((e + BCH_PAR_BITS) % BCH_GF_N)) % BCH_GF_N;
		uint16_t v = 0;
		for (int i = 0; i <= lc; i++)
			if (elp[i])
				v ^= gf_mul(elp[i], m_bch_exp[(int64_t(i) * me) % BCH_GF_N]);
		if (v == 0)
		{
			found++;
			const int j = BCH_CW_BITS - 1 - e; // bit index, LSB-first per byte
			const int byte = j >> 3;
			if (byte < BCH_DATA_BYTES)
				data[byte] ^= 1 << (j & 7);
			else
				parity[byte - BCH_DATA_BYTES] ^= 1 << (j & 7);
		}
	}
	if (found != lc)
		return -1;
	return found;
}

// A start pulse on d0800014 runs one ECC pass over the page buffers the
// firmware DMA'd to/from the NAND: 2048 bytes of main data at [+0x04] and the
// 128-byte spare area at [+0x08], holding two codewords as described in the
// header. The low command byte at [+0x00] selects the operation - observed
// values are 0x20000011 (boot-time read) and 0x00010311 (runtime read), both
// low byte 0x11 = decode/correct, and 0x00010301, low byte 0x01 = encode
// (parity generation for the FTL's page-program path; without it, pages the
// firmware writes would keep stale parity and later reads would "correct"
// live FTL bytes back to their old values).
//
// Decode applies corrections straight back to the RAM buffers and latches the
// corrected-bit count into +0x24. Sectors whose parity is all 0xff (erased
// pages, and the raw "NAND" config pages 0..1023 which carry no ECC at all)
// are passed through untouched with a count of 0.
void generalplus_gpl32611_soc_state::ecc_engine_run()
{
	address_space &space = m_maincpu->space(AS_PROGRAM);
	const uint32_t cmd = m_d0800regs[0x00 / 4];
	const uint32_t mainbuf = m_d0800regs[0x04 / 4];
	const uint32_t sparebuf = m_d0800regs[0x08 / 4];
	const uint8_t op = cmd & 0xff;

	if (op != 0x11 && op != 0x01)
	{
		if (m_ecclog < 200)
			logerror("ECCLOG ignored start with cmd=%08x main=%08x spare=%08x (pc=%08x)\n",
					cmd, mainbuf, sparebuf, m_maincpu->pc());
		m_ecclog++;
		return;
	}

	uint32_t total = 0;
	for (int s = 0; s < 2; s++)
	{
		uint8_t data[BCH_DATA_BYTES], parity[BCH_PAR_BYTES];
		for (int i = 0; i < 0x400; i++)
			data[i] = space.read_byte(mainbuf + s * 0x400 + i);
		for (int i = 0; i < 4; i++)
			data[0x400 + i] = space.read_byte(sparebuf + s * 0x20 + i);

		if (op == 0x01) // encode: generate parity into the spare buffer
		{
			bch_encode(data, parity);
			for (int i = 0; i < BCH_PAR_BYTES; i++)
				space.write_byte(sparebuf + s * 0x20 + 4 + i, parity[i]);
			if (m_ecclog < 400)
				logerror("ECCLOG encode main=%08x spare=%08x s%d cmd=%08x user=%02x %02x %02x %02x (pc=%08x)\n",
						mainbuf, sparebuf, s, cmd, data[0x400], data[0x401], data[0x402], data[0x403], m_maincpu->pc());
			m_ecclog++;
			continue;
		}

		for (int i = 0; i < BCH_PAR_BYTES; i++)
			parity[i] = space.read_byte(sparebuf + s * 0x20 + 4 + i);

		bool no_parity = true;
		for (int i = 0; i < BCH_PAR_BYTES && no_parity; i++)
			no_parity = (parity[i] == 0xff);
		if (no_parity)
			continue;

		uint8_t orig_data[BCH_DATA_BYTES], orig_parity[BCH_PAR_BYTES];
		memcpy(orig_data, data, sizeof(orig_data));
		memcpy(orig_parity, parity, sizeof(orig_parity));

		const int nerr = bch_decode(data, parity);
		if (nerr < 0)
		{
			if (m_ecclog < 200)
				logerror("ECCLOG uncorrectable sector: main=%08x spare=%08x s%d cmd=%08x (pc=%08x)\n",
						mainbuf, sparebuf, s, cmd, m_maincpu->pc());
			m_ecclog++;
			continue;
		}
		if (nerr == 0)
			continue;

		total += nerr;
		for (int i = 0; i < BCH_DATA_BYTES; i++)
			if (data[i] != orig_data[i])
			{
				space.write_byte((i < 0x400) ? (mainbuf + s * 0x400 + i) : (sparebuf + s * 0x20 + i - 0x400), data[i]);
				logerror("ECCLOG corrected main=%08x s%d byte %03x: %02x -> %02x\n",
						mainbuf, s, i, orig_data[i], data[i]);
			}
		for (int i = 0; i < BCH_PAR_BYTES; i++)
			if (parity[i] != orig_parity[i])
			{
				space.write_byte(sparebuf + s * 0x20 + 4 + i, parity[i]);
				logerror("ECCLOG corrected main=%08x s%d parity byte %02x: %02x -> %02x\n",
						mainbuf, s, i, orig_parity[i], parity[i]);
			}
	}

	m_d0800regs[0x24 / 4] = total;
}

uint32_t generalplus_gpl32611_soc_state::d0800_r(offs_t offset, uint32_t mem_mask)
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

void generalplus_gpl32611_soc_state::d0800_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t old = m_d0800regs[offset & 0x3f];
	m_d0800regs[offset & 0x3f] = data;

	if (m_d0800log < 120)
		logerror("D0800LOG %03d W %08x =  %08x (pc=%08x)\n", m_d0800log++, 0xd0800000 + offset * 4, data, m_maincpu->pc());

	if ((offset * 4) == 0x014 && (data & 1) && !(old & 1)) // start pulse (0 -> 1)
		ecc_engine_run();
}

void generalplus_gpl32611_soc_state::update_irq()
{
	// Level-triggered: the line stays asserted while events are pending, so the dispatcher
	// (0x1294f4 -> 0x32260) keeps draining ids from d0100 +0x28 until the fifo is empty.
	m_maincpu->set_input_line(arm7_cpu_device::ARM7_IRQ_LINE, m_d0100_fifo_count ? ASSERT_LINE : CLEAR_LINE);
}

void generalplus_gpl32611_soc_state::post_event(uint32_t id)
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

void generalplus_gpl32611_soc_state::uart_rx_push(uint8_t b)
{
	if (m_uart_rx_count < std::size(m_uart_rx))
	{
		m_uart_rx[(m_uart_rx_head + m_uart_rx_count) % std::size(m_uart_rx)] = b;
		m_uart_rx_count++;
	}
	else
		logerror("uart_rx_push: fifo overflow, dropping %02x\n", b);
	post_event(14);
}

void generalplus_gpl32611_soc_state::screen_vblank(int state)
{
	if (state) // vblank start
	{
		// Event 25: handler 0x3bcb4 acks the timer at 0xc0020000 and calls the registered
		// RTOS tick (0x8e0b4), which advances timeouts and wakes sleeping tasks.
		post_event(25);

		// Event 24 (DMA completion) is posted by dma_transfer() when a channel finishes.

		// PPU TFT-frame-mode vertical blank (irq status bit 13, enable at +0x188);
		// event 27 is the PPU irq (handler 0x3df7c).
		m_d0500regs[0x18c / 4] |= 0x2000;
		if (m_d0500regs[0x188 / 4] & 0x2000)
			post_event(27);

		// Deliver a pending ADC conversion once per frame (decoupled from the kick).
		adc_convert();

		// Board-level per-frame work (input scheduling etc.).
		board_vblank();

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

uint32_t generalplus_gpl32611_soc_state::ff_r(offs_t offset, uint32_t mem_mask)
{
	// offset 0 exposes the pending status the idle loop / IRQ handler reads.
	uint32_t data = ((offset * 4) == 0x000) ? m_ff_pending : m_ff_regs[offset & 0x3f];
	if (m_fflog < 200)
		logerror("FFLOG %03d R %08x => %08x (pc=%08x)\n", m_fflog++, 0xff000000 + offset * 4, data, m_maincpu->pc());
	return data;
}

void generalplus_gpl32611_soc_state::ff_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	m_ff_regs[offset & 0x3f] = data;
	if (m_fflog < 200)
		logerror("FFLOG %03d W %08x =  %08x (pc=%08x)\n", m_fflog++, 0xff000000 + offset * 4, data, m_maincpu->pc());
	// heuristic ack: the IRQ handler writes the controller to acknowledge; clear pending.
	m_ff_pending = 0;
	update_irq();
}

uint32_t generalplus_gpl32611_soc_state::d0100_r(offs_t offset, uint32_t mem_mask)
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

void generalplus_gpl32611_soc_state::d0100_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	m_d0100regs[offset & 0x3f] = data;
	if (m_d0100log < 120)
		logerror("D0100LOG %03d W %08x =  %08x (pc=%08x)\n", m_d0100log++, 0xd0100000 + offset * 4, data, m_maincpu->pc());
}

uint32_t generalplus_gpl32611_soc_state::c0020_r(offs_t offset, uint32_t mem_mask)
{
	// +0x70 is a free-running timer counter; the software delay at 0x3cc28 spins on
	// 16-bit deltas of this value (scaled by the system clock, 48MHz at boot).
	if ((offset * 4) == 0x70)
		return uint32_t(machine().time().as_ticks(48'000'000));
	return m_c0020regs[offset & 0x3f];
}

void generalplus_gpl32611_soc_state::c0020_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	m_c0020regs[offset & 0x3f] = data;
}

uint32_t generalplus_gpl32611_soc_state::c0000_r(offs_t offset, uint32_t mem_mask)
{
	uint32_t data = m_c0000regs[offset & 0x3f];
	// Board wiring: input pins and bit-banged bus readbacks are layered onto
	// the RAM-backed register value by the board subclass.
	data = board_gpio_in(offset * 4, data);
	if (m_c0000log < 2000)
		logerror("C0000LOG R %08x -> %08x (pc=%08x)\n", 0xc0000000 + offset * 4, data, m_maincpu->pc());
	m_c0000log++;
	return data;
}

void generalplus_gpl32611_soc_state::c0000_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (m_c0000log < 2000)
		logerror("C0000LOG W %08x =  %08x (pc=%08x)\n", 0xc0000000 + offset * 4, data, m_maincpu->pc());
	m_c0000log++;
	board_gpio_out(offset * 4, data);
	m_c0000regs[offset & 0x3f] = data;
}

TIMER_CALLBACK_MEMBER(generalplus_gpl32611_soc_state::rtc_tick)
{
	if (++m_rtc_sec < 60)
		return;
	m_rtc_sec = 0;
	if (++m_rtc_min < 60)
		return;
	m_rtc_min = 0;
	if (++m_rtc_hour < 24)
		return;
	m_rtc_hour = 0;
	m_rtc_day = (m_rtc_day + 1) & 0xfff;
}

uint32_t generalplus_gpl32611_soc_state::rtc_read_reg(uint32_t idx)
{
	uint32_t data;
	switch (idx)
	{
	case 0:  data = m_rtc_sec; break;
	case 1:  data = m_rtc_min; break;
	case 2:  data = m_rtc_hour; break;
	case 3:  data = m_rtc_day & 0xff; break;        // 12-bit day counter, low byte
	case 4:  data = (m_rtc_day >> 8) & 0x0f; break; // day counter, high nibble
	// Everything else reads back 0xff like a freshly powered part - the boot
	// treats other readbacks as "RTC configured" and takes an alarm path
	// whose behaviour is not yet understood (idx 8 in particular hangs boot).
	default: data = 0xff; break;
	}
	if (m_rtclog < 400)
	{
		logerror("RTCLOG R idx=%2u -> %3u  [%02u:%02u:%02u day=%u] (pc=%08x)\n",
				idx, data, m_rtc_hour, m_rtc_min, m_rtc_sec, m_rtc_day, m_maincpu->pc());
		m_rtclog++;
	}
	return data;
}

void generalplus_gpl32611_soc_state::rtc_write_reg(uint32_t idx, uint32_t v)
{
	switch (idx)
	{
	case 0: m_rtc_sec = v % 60; break;
	case 1: m_rtc_min = v % 60; break;
	case 2: m_rtc_hour = v % 24; break;
	case 3: m_rtc_day = (m_rtc_day & 0xf00) | (v & 0xff); break;
	case 4: m_rtc_day = (m_rtc_day & 0x0ff) | ((v & 0x0f) << 8); break;
	default: m_rtc_regs[idx & 0x1f] = v; break;
	}
	if (m_rtclog < 400)
	{
		logerror("RTCLOG W idx=%2u <- %3u  [%02u:%02u:%02u day=%u] (pc=%08x)\n",
				idx, v & 0xff, m_rtc_hour, m_rtc_min, m_rtc_sec, m_rtc_day, m_maincpu->pc());
		m_rtclog++;
	}
}

uint32_t generalplus_gpl32611_soc_state::c0090_r(offs_t offset, uint32_t mem_mask)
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

void generalplus_gpl32611_soc_state::c0090_w(offs_t offset, uint32_t data, uint32_t mem_mask)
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

uint32_t generalplus_gpl32611_soc_state::c0040_r(offs_t offset, uint32_t mem_mask)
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

void generalplus_gpl32611_soc_state::c0040_w(offs_t offset, uint32_t data, uint32_t mem_mask)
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

TIMER_CALLBACK_MEMBER(generalplus_gpl32611_soc_state::c0040_tick)
{
	if (!(m_c0040regs[0x50 / 4] & 0x100)) // tick timer not enabled
		return;
	m_c0040sts |= 0x100;
	if (m_c0040regs[0x58 / 4] & 0x100)
		post_event(1);
}

template <int Ch>
uint32_t generalplus_gpl32611_soc_state::sdc_r(offs_t offset, uint32_t mem_mask)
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
void generalplus_gpl32611_soc_state::sdc_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (m_sdclog < 400)
		logerror("SDCLOG W %08x =  %08x (pc=%08x)\n", (Ch ? 0xc00b0000 : 0xc00a0000) + offset * 4, data, m_maincpu->pc());
	m_sdclog++;
	m_sdcregs[Ch][offset & 0x0f] = data;
}

// explicit instantiations for the address map entries
template uint32_t generalplus_gpl32611_soc_state::sdc_r<0>(offs_t, uint32_t);
template uint32_t generalplus_gpl32611_soc_state::sdc_r<1>(offs_t, uint32_t);
template void generalplus_gpl32611_soc_state::sdc_w<0>(offs_t, uint32_t, uint32_t);
template void generalplus_gpl32611_soc_state::sdc_w<1>(offs_t, uint32_t, uint32_t);

uint32_t generalplus_gpl32611_soc_state::c0030_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	if (reg < 0x0c)
		return m_c0030regs[offset] | ((m_c0030_pending & (1 << offset)) ? 0x8000 : 0);
	if (reg == 0x20)
		return m_c0030_pending;
	return 0;
}

void generalplus_gpl32611_soc_state::c0030_w(offs_t offset, uint32_t data, uint32_t mem_mask)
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

TIMER_CALLBACK_MEMBER(generalplus_gpl32611_soc_state::c0030_tick)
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

uint32_t generalplus_gpl32611_soc_state::c00c0_r(offs_t offset, uint32_t mem_mask)
{
	return m_c00c0regs[offset & 0x3f];
}

void generalplus_gpl32611_soc_state::c00c0_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	m_c00c0regs[offset & 0x3f] = data;

	// The conversion kick / re-arm (0x2de80 and the event-29 handler at 0x2dc80)
	// ends by setting bit 0x40 in +0x04. Mark the channel armed; the completion
	// interrupt is delivered from vblank so re-arming does not recurse.
	if (reg == 0x04 && (data & 0x40))
		m_adc_armed = true;
}


/*****************************************************************************
    SPU at 0xd0400000 - register file only, see the header.
*****************************************************************************/

uint32_t generalplus_gpl32611_soc_state::spu_running_mask(int first) const
{
	uint32_t mask = 0;
	for (int i = 0; i < 16; i++)
		if (m_spu_playing[first + i])
			mask |= 1u << i;
	return mask;
}

void generalplus_gpl32611_soc_state::spu_start_channel(int ch)
{
	const uint32_t a = (0x1000 + ch * 0x40) / 4;
	const uint32_t p = (0x1800 + ch * 0x40) / 4;
	const uint32_t phase = ((m_spuregs[p] & 7) << 16) | (m_spuregs[p + 4] & 0xffff);

	// A channel parked with no phase never advances; the firmware sets them up
	// that way to silence them, and calling one "playing" would leave it
	// polling channel status forever.
	if (!phase)
		return;

	m_spu_addr[ch] = (m_spuregs[a] & 0xffff) | ((m_spuregs[a + 1] & 0x3f) << 16)
			| ((m_spuregs[a + 0x38 / 4] & 0x3f) << 22);
	m_spu_phase_acc[ch] = 0;
	m_spu_words[ch] = 0;
	m_spu_nibble[ch] = 0;
	m_spu_playing[ch] = true;
}

void generalplus_gpl32611_soc_state::spu_stop_channel(int ch)
{
	const uint32_t sel = (ch < 16) ? 0 : 0x80;
	const uint32_t bit = 1u << (ch & 15);

	m_spu_playing[ch] = false;
	m_spuregs[(0x0e00 + sel) / 4] &= ~bit;    // CH_EN: the hardware clears it
	m_spuregs[(0x0e2c + sel) / 4] |= bit;     // CH_STOP_STATUS
	if (m_spuregs[(0x0e08 + sel) / 4] & bit)  // CH_FIQ_EN
		m_spuregs[(0x0e0c + sel) / 4] |= bit; // CH_FIQ_STATUS
}

// Step one 16-bit word of tone-color data. Returns false once the channel has
// stopped. The end code is 0xffff for 16-bit data; ToneMode (mode bits 13:12)
// says whether meeting it ends the channel or restarts it from the loop
// address (guide 29.11.1).
bool generalplus_gpl32611_soc_state::spu_advance_word(int ch)
{
	const uint32_t a = (0x1000 + ch * 0x40) / 4;
	const uint32_t mode = m_spuregs[a + 1] & 0xffff;

	if (++m_spu_words[ch] > SPU_MAX_WORDS)
	{
		logerror("SPULOG ch%d ran past %u words without an end code, stopping\n", ch, SPU_MAX_WORDS);
		spu_stop_channel(ch);
		return false;
	}

	m_spu_addr[ch]++;
	const uint16_t word = m_maincpu->space(AS_PROGRAM).read_word(m_spu_addr[ch] * 2);
	if (word != 0xffff)
		return true;

	const int tonemode = (mode >> 12) & 3;
	if (tonemode == 2 || tonemode == 3) // auto-repeat: restart from the loop address
	{
		m_spu_addr[ch] = (m_spuregs[a + 2] & 0xffff) | (((mode >> 6) & 0x3f) << 16)
				| (((m_spuregs[a + 0x38 / 4] >> 6) & 0x3f) << 22);
		m_spu_nibble[ch] = 0;
		return true;
	}

	spu_stop_channel(ch);   // auto-end
	return false;
}

TIMER_CALLBACK_MEMBER(generalplus_gpl32611_soc_state::spu_tick)
{
	for (int ch = 0; ch < 32; ch++)
	{
		if (!m_spu_playing[ch])
			continue;

		const uint32_t a = (0x1000 + ch * 0x40) / 4;
		const uint32_t p = (0x1800 + ch * 0x40) / 4;
		const uint32_t phase = ((m_spuregs[p] & 7) << 16) | (m_spuregs[p + 4] & 0xffff);
		const bool adpcm = (m_spuregs[a + 1] & 0x8000) != 0;
		if (!phase)
			continue;

		m_spu_phase_acc[ch] += phase * SPU_FRAMES_PER_TICK;
		while (m_spu_phase_acc[ch] >= SPU_PHASE_ONE)
		{
			m_spu_phase_acc[ch] -= SPU_PHASE_ONE;

			// 4-bit ADPCM packs four samples per word; PCM is one.
			if (adpcm && ++m_spu_nibble[ch] < 4)
				continue;
			m_spu_nibble[ch] = 0;
			if (!spu_advance_word(ch))
				break;
		}
	}
}

uint32_t generalplus_gpl32611_soc_state::d0400_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	uint32_t data;

	switch (reg)
	{
	case 0x0e3c: data = spu_running_mask(0); break;
	case 0x0ebc: data = spu_running_mask(16); break;
	default:     data = m_spuregs[offset & 0x7ff]; break;
	}
	return data;
}

void generalplus_gpl32611_soc_state::d0400_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	const uint32_t old = m_spuregs[offset & 0x7ff];
	m_spuregs[offset & 0x7ff] = data;

	// A channel starts on the rising edge of its enable bit.
	if (reg == 0x0e00 || reg == 0x0e80)
	{
		const int first = (reg == 0x0e00) ? 0 : 16;
		for (int i = 0; i < 16; i++)
		{
			const uint32_t bit = 1u << i;
			if ((data & bit) && !(old & bit))
				spu_start_channel(first + i);
			else if (!(data & bit))
				m_spu_playing[first + i] = false;
		}
	}
}


/*****************************************************************************
    Audio DAC at 0xc00d0000 - see the header for the reversed register layout.
*****************************************************************************/

// Raise the channel's interrupt (and the event the firmware handler is bound
// to) while the fifo has drained to the refill threshold.
void generalplus_gpl32611_soc_state::dac_update_irq(int ch)
{
	const uint32_t ctrl = ch * 8;         // +0x00 / +0x20 as word indices
	const uint32_t stat = ctrl + 2;       // +0x08 / +0x28

	if ((m_c00d0regs[ctrl] & (DAC_CTRL_RUN | DAC_CTRL_REQ)) != (DAC_CTRL_RUN | DAC_CTRL_REQ))
		return;
	if (m_c00d0regs[ctrl] & 0x8000)       // interrupt already pending
		return;

	const uint32_t threshold = (m_c00d0regs[stat] >> 4) & 0x0f;
	if (m_dac_fifo_count[ch] > threshold)
		return;

	m_c00d0regs[ctrl] |= 0x8000;
	// The +0x00 channel is bound to event 31 and the +0x20 channel to event 30
	// (the handler registered for 0x1e at 0x2ec30 acknowledges +0x20).
	post_event(ch ? 30 : 31);
}

TIMER_CALLBACK_MEMBER(generalplus_gpl32611_soc_state::dac_tick)
{
	for (int ch = 0; ch < 2; ch++)
	{
		if (!(m_c00d0regs[ch * 8] & DAC_CTRL_RUN))
			continue;
		if (m_dac_dma_pos[ch] < m_dac_dma_buf[ch].size())
		{
			m_dac_last[ch] = m_dac_dma_buf[ch][m_dac_dma_pos[ch]++];
			m_dac_drained[ch]++;
			if (m_dac_dma_pos[ch] == m_dac_dma_buf[ch].size())
			{
				m_dac_dma_buf[ch].clear();
				m_dac_dma_pos[ch] = 0;
			}
		}
		else if (m_dac_fifo_count[ch])
		{
			m_dac_last[ch] = m_dac_fifo[ch][m_dac_fifo_head[ch]];
			m_dac_fifo_head[ch] = (m_dac_fifo_head[ch] + 1) % DAC_FIFO_SIZE;
			m_dac_fifo_count[ch]--;
			m_dac_drained[ch]++;
		}
		else
		{
			m_dac_starved[ch]++;
		}
		dac_update_irq(ch);
	}

	// once a second, a one-line summary of how well the firmware is keeping the
	// fifos fed (temporary: for pinning down the sample rate)
	if (++m_dac_ticks >= DAC_SAMPLE_RATE && m_c00d0log < 300)
	{
		m_dac_ticks = 0;
		m_c00d0log++;
		logerror("DACSTAT ch0 push=%u drain=%u drop=%u starve=%u ctrl=%04x | ch1 push=%u drain=%u drop=%u starve=%u ctrl=%04x\n",
				m_dac_pushed[0], m_dac_drained[0], m_dac_dropped[0], m_dac_starved[0], m_c00d0regs[0] & 0xffff,
				m_dac_pushed[1], m_dac_drained[1], m_dac_dropped[1], m_dac_starved[1], m_c00d0regs[8] & 0xffff);
		for (int c = 0; c < 2; c++)
			m_dac_pushed[c] = m_dac_drained[c] = m_dac_dropped[c] = m_dac_starved[c] = 0;
	}
}

uint32_t generalplus_gpl32611_soc_state::c00d0_r(offs_t offset, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	const int ch = (reg & 0x20) ? 1 : 0;
	uint32_t data = m_c00d0regs[offset & 0x0f];

	if ((reg & 0x1f) == 0x08) // status: report the fifo-full flag live
	{
		data &= ~0x8000;
		if (m_dac_fifo_count[ch] >= DAC_FIFO_SIZE)
			data |= 0x8000;
	}

	if (m_c00d0log < 200)
	{
		logerror("C00D0LOG R %08x -> %08x (pc=%08x)\n", 0xc00d0000 + reg, data, m_maincpu->pc());
		m_c00d0log++;
	}
	return data;
}

void generalplus_gpl32611_soc_state::c00d0_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	const uint32_t reg = offset * 4;
	const int ch = (reg & 0x20) ? 1 : 0;

	if ((reg & 0x1f) == 0x04) // fifo write port: signed 16-bit sample
	{
		if (m_dac_fifo_count[ch] < DAC_FIFO_SIZE)
		{
			const uint32_t tail = (m_dac_fifo_head[ch] + m_dac_fifo_count[ch]) % DAC_FIFO_SIZE;
			m_dac_fifo[ch][tail] = int16_t(data & 0xffff);
			m_dac_fifo_count[ch]++;
			m_dac_pushed[ch]++;
		}
		else
		{
			m_dac_dropped[ch]++;
		}
		// A full fifo silently drops the sample, as the hardware would; the
		// firmware checks the full flag before every push.
		return;
	}

	if ((reg & 0x1f) == 0x00)
	{
		// bit15 is the interrupt status: writing 1 acknowledges it, writing 0
		// leaves it alone. Every other bit is plain control state.
		const uint32_t old = m_c00d0regs[offset & 0x0f];
		const uint32_t pending = (data & 0x8000) ? 0 : (old & 0x8000);
		uint32_t v = (data & ~0x8000u) | pending;
		// A channel going from parked to running re-arms the data request that
		// the refill handler clears when it runs out of source samples.
		if ((data & DAC_CTRL_RUN) && !(old & DAC_CTRL_RUN))
			v |= DAC_CTRL_REQ;
		m_c00d0regs[offset & 0x0f] = v;
	}
	else
	{
		m_c00d0regs[offset & 0x0f] = data;
	}

	if (m_c00d0log < 200)
	{
		logerror("C00D0LOG W %08x =  %08x (pc=%08x)\n", 0xc00d0000 + reg, data, m_maincpu->pc());
		m_c00d0log++;
	}
}

void generalplus_gpl32611_soc_state::adc_convert()
{
	if (!m_adc_armed)
		return;
	m_adc_armed = false;

	// Deliver one converted sample: data goes in +0x08, status +0x04 gets the
	// "done" (bit15) and "data valid" (bit7) flags with the channel/mode bits
	// (0x30) cleared, then event 29 (handler 0x2dc40) reads +0x08 and invokes the
	// registered sample callback ([0x1ef90c], e.g. battery 0x6e524).
	// Channel select is +0x04 bits 2:0 (0x2de28); the value per channel is
	// board wiring (battery sense divider etc.), so it comes from the board hook.
	const uint32_t ch = m_c00c0regs[0x04 / 4] & 7;
	m_c00c0regs[0x08 / 4] = board_adc_sample(ch);
	m_c00c0regs[0x04 / 4] = (m_c00c0regs[0x04 / 4] & ~0x30u) | 0x8080u;
	post_event(29);
}

uint32_t generalplus_gpl32611_soc_state::d0500_r(offs_t offset, uint32_t mem_mask)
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

void generalplus_gpl32611_soc_state::d0500_w(offs_t offset, uint32_t data, uint32_t mem_mask)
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

void generalplus_gpl32611_soc_state::ppu_sprite_dma(uint32_t num)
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

uint16_t generalplus_gpl32611_soc_state::ppu_palette_lookup(int bank, int index, bool sprite) const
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

void generalplus_gpl32611_soc_state::ppu_window_rect(int win, int width, int height, int &x0, int &x1, int &y0, int &y1) const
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

void generalplus_gpl32611_soc_state::ppu_render_text(address_space &space, int n, int depth, uint16_t *out, int width, int height)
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

void generalplus_gpl32611_soc_state::ppu_render_sprites(address_space &space, int depth, uint16_t *out, int width, int height)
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

void generalplus_gpl32611_soc_state::ppu_render_frame()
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

uint32_t generalplus_gpl32611_soc_state::d0300_r(offs_t offset, uint32_t mem_mask)
{
	if ((offset * 4) == 0x1fc) // interrupt status (bit0 = vblank)
		return m_d0300_irqstat;
	return m_d0300regs[offset & 0x7f];
}

void generalplus_gpl32611_soc_state::d0300_w(offs_t offset, uint32_t data, uint32_t mem_mask)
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

// Which audio DAC channel, if any, a destination address feeds.
bool generalplus_gpl32611_soc_state::dma_dst_dac_channel(uint32_t dst, int &dacch)
{
	if (dst == 0xc00d0004) { dacch = 0; return true; }
	if (dst == 0xc00d0024) { dacch = 1; return true; }
	return false;
}

void generalplus_gpl32611_soc_state::dma_transfer(int ch)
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

	int dacch;
	if (dma_dst_dac_channel(dst, dacch))
	{
		// Hand the whole block to the audio channel rather than squeezing it
		// through the refill fifo, which would drop all but the first 16
		// samples. See the buffer's declaration for why this is a block.
		std::vector<int16_t> &buf = m_dac_dma_buf[dacch];
		buf.erase(buf.begin(), buf.begin() + m_dac_dma_pos[dacch]);
		m_dac_dma_pos[dacch] = 0;
		buf.reserve(buf.size() + count);
		for (uint32_t i = 0; i < count; i++)
		{
			buf.push_back(int16_t(space.read_word(src)));
			if (!src_hold) src += 2;
		}
		m_d0300_irqstat |= 1 << ch;
		post_event(24);
		return;
	}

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

uint32_t generalplus_gpl32611_soc_state::uart_r(offs_t offset, uint32_t mem_mask)
{
	switch (offset * 4)
	{
	case 0x000: // RX data: pop one byte from the input fifo.
		if (m_uart_rx_count)
		{
			uint8_t b = m_uart_rx[m_uart_rx_head];
			m_uart_rx_head = (m_uart_rx_head + 1) % std::size(m_uart_rx);
			m_uart_rx_count--;
			return b;
		}
		return 0;
	case 0x010: // status: bit15 = RX pending, bit4 = RX fifo empty.
		return m_uart_rx_count ? 0x00008000 : 0x00000010;
	default:
		return 0;
	}
}

void generalplus_gpl32611_soc_state::uart_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	// +0xf0 is not real hardware: it is a debug backdoor for the Lua harness.
	// A byte written here is queued as received UART data (with the RX event),
	// so scripted shell input does not need a rebuild. The firmware never
	// touches this offset.
	if ((offset * 4) == 0x0f0)
	{
		uart_rx_push(data & 0xff);
		return;
	}

	if ((offset * 4) == 0x000) // TX data: accumulate a line and echo it to the log.
	{
		char c = data & 0xff;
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

void generalplus_gpl32611_soc_state::nand_command(uint8_t cmd)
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

	case 0x80: // PAGE PROGRAM (1st cycle).
		// Unlike READ, whose address cycles precede the 0x30 confirm, a program
		// issues 0x80 *first* and writes the address registers afterwards, so
		// there is nothing to latch yet - doing it here would pick up whatever
		// the previous command left behind (a preceding BLOCK ERASE row, which
		// aimed programs at the config-header pages). Defer to the transfer.
		m_nand_addr_pending = true;
		break;

	case 0x10: // PAGE PROGRAM (confirm): data was already committed during the DMA.
		break;

	case 0xd0: // BLOCK ERASE (confirm): row = page number, 64 pages per block.
	{
		// +0x148/+0x14c are an address-cycle pair rather than fixed column/row
		// registers: READ and PAGE PROGRAM issue two column cycles followed by
		// three row cycles, so the column lands in +0x148 and the row in +0x14c,
		// but BLOCK ERASE has no column phase and its three row cycles start in
		// +0x148 - the row is therefore split as (+0x14c << 16) | +0x148.
		// Confirmed by the erase addresses this yields: all are 64-page aligned
		// and fall in the same two block ranges the FTL programs (blocks
		// ~509-549 and ~1025-1079), which the old "+0x14c is always the row"
		// reading did not - it always resolved to block 0.
		const uint32_t row = ((m_nandregs[0x14c / 4] & 0xff) << 16) | (m_nandregs[0x148 / 4] & 0xffff);
		const uint32_t page = row & ~63u;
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

uint32_t generalplus_gpl32611_soc_state::nand_r(offs_t offset, uint32_t mem_mask)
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
	case 0x140: // secondary channel status: bit15 (0x8000) = transfer complete.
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

void generalplus_gpl32611_soc_state::nand_dma_read()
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

void generalplus_gpl32611_soc_state::nand_dma_write()
{
	// PAGE PROGRAM data phase: src = RAM [0x004], len = [0x008], target page/column
	// selected by the 0x80 command. Programming can only clear bits (NAND semantics).
	// The address cycles follow the 0x80 command, so the page is only known
	// once the transfer is kicked off; latch it on the first DMA of a program
	// and let the following ones walk on through the spare area.
	if (m_nand_addr_pending)
	{
		m_nand_bufrow = m_nandregs[0x14c / 4];
		m_nand_bufptr = m_nandregs[0x148 / 4];
		m_nand_addr_pending = false;
	}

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

void generalplus_gpl32611_soc_state::nand_w(offs_t offset, uint32_t data, uint32_t mem_mask)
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

void generalplus_gpl32611_soc_state::arm_map(address_map &map)
{
	map(0x00000000, 0x03ffffff).ram();

	// The APP jumps to code at 0xf8000000 (via *0x1293fc = 0xf8000224); back it
	// with RAM so the segment the APP places there survives and can execute. WIP: extent/purpose
	// of this region still to be confirmed (RAM bank vs remapped window).
	map(0xf8000000, 0xf9ffffff).ram();

	// Watchdog reload: the idle loop (0x5cc0) writes 0x5005 here continuously; swallow
	// it silently or -log grows by gigabytes.
	map(0xd0000030, 0xd0000033).nopw();

	map(0xd000003c, 0xd000003f).r(FUNC(generalplus_gpl32611_soc_state::unk_d000003c_r));

	// NAND ECC/BCH engine.
	map(0xd0800000, 0xd08000ff).rw(FUNC(generalplus_gpl32611_soc_state::d0800_r), FUNC(generalplus_gpl32611_soc_state::d0800_w));

	map(0xd0900000, 0xd09001ff).rw(FUNC(generalplus_gpl32611_soc_state::nand_r), FUNC(generalplus_gpl32611_soc_state::nand_w));

	map(0xff000000, 0xff0000ff).rw(FUNC(generalplus_gpl32611_soc_state::ff_r), FUNC(generalplus_gpl32611_soc_state::ff_w));

	map(0xd0100000, 0xd01000ff).rw(FUNC(generalplus_gpl32611_soc_state::d0100_r), FUNC(generalplus_gpl32611_soc_state::d0100_w));

	map(0xd0300000, 0xd03001ff).rw(FUNC(generalplus_gpl32611_soc_state::d0300_r), FUNC(generalplus_gpl32611_soc_state::d0300_w));

	// PPU (event 27 = PPU irq, handler 0x3df7c): registers + internal palette /
	// sprite attribute / sprite extend / colour map RAMs.
	map(0xd0500000, 0xd0507fff).rw(FUNC(generalplus_gpl32611_soc_state::d0500_r), FUNC(generalplus_gpl32611_soc_state::d0500_w));

	// ADC / touch controller (event 29 = conversion complete, handler 0x2dc40).
	map(0xc00c0000, 0xc00c00ff).rw(FUNC(generalplus_gpl32611_soc_state::c00c0_r), FUNC(generalplus_gpl32611_soc_state::c00c0_w));

	// SPU: globals at +0x0e00, channel attribute sets at +0x1000, phase at +0x1800.
	map(0xd0400000, 0xd0401fff).rw(FUNC(generalplus_gpl32611_soc_state::d0400_r), FUNC(generalplus_gpl32611_soc_state::d0400_w));

	// Audio DAC, two channels 0x20 apart (events 30/31 = fifo refill).
	map(0xc00d0000, 0xc00d003f).rw(FUNC(generalplus_gpl32611_soc_state::c00d0_r), FUNC(generalplus_gpl32611_soc_state::c00d0_w));

	// RTOS-tick timer block: the event-25 handler (0x3bcb4) does a read-modify-write ack
	// (|= 0x8000) here before calling the RTOS tick; plain RAM is enough for that.
	map(0xc0020000, 0xc00200ff).rw(FUNC(generalplus_gpl32611_soc_state::c0020_r), FUNC(generalplus_gpl32611_soc_state::c0020_w));

	// Frame-pacing timer block (event 2, handler 0x3bd64): the app arms channel 2
	// (+0x08 = 0xe003) and paces the main game loop off its ~1ms tick.
	map(0xc0030000, 0xc00300ff).rw(FUNC(generalplus_gpl32611_soc_state::c0030_r), FUNC(generalplus_gpl32611_soc_state::c0030_w));

	// GPIO / system config and SD host controller.
	map(0xc0000000, 0xc00000ff).rw(FUNC(generalplus_gpl32611_soc_state::c0000_r), FUNC(generalplus_gpl32611_soc_state::c0000_w));
	map(0xc0090000, 0xc00900ff).rw(FUNC(generalplus_gpl32611_soc_state::c0090_r), FUNC(generalplus_gpl32611_soc_state::c0090_w));
	map(0xc0040000, 0xc00400ff).rw(FUNC(generalplus_gpl32611_soc_state::c0040_r), FUNC(generalplus_gpl32611_soc_state::c0040_w));
	map(0xc00a0000, 0xc00a003f).rw(FUNC(generalplus_gpl32611_soc_state::sdc_r<0>), FUNC(generalplus_gpl32611_soc_state::sdc_w<0>));
	map(0xc00b0000, 0xc00b003f).rw(FUNC(generalplus_gpl32611_soc_state::sdc_r<1>), FUNC(generalplus_gpl32611_soc_state::sdc_w<1>));

	// UART: TX decoded to the log, RX fed via uart_rx_push().
	map(0xc0060000, 0xc00600ff).rw(FUNC(generalplus_gpl32611_soc_state::uart_r), FUNC(generalplus_gpl32611_soc_state::uart_w));
}

uint32_t generalplus_gpl32611_soc_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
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

void generalplus_gpl32611_soc_state::machine_start()
{
	// Keep a writable copy of the NAND: the FTL updates its map table and bad block
	// marks at runtime, and stalls in retry loops if program/erase fail.
	uint8_t const *const nand = memregion("nand")->base();
	m_nand_data.assign(nand, nand + memregion("nand")->bytes());

	// BCH codec tables for the ECC engine (deterministic, not saved)
	bch_init();

	// Seed the RTC from the host clock, like a part that has been keeping time
	// on its backup cell, and run it from a 1Hz tick from there.
	system_time systime;
	machine().base_datetime(systime);
	m_rtc_sec = systime.local_time.second % 60;
	m_rtc_min = systime.local_time.minute % 60;
	m_rtc_hour = systime.local_time.hour % 24;
	m_rtc_day = systime.local_time.day & 0xfff;
	m_rtc_timer = timer_alloc(FUNC(generalplus_gpl32611_soc_state::rtc_tick), this);
	m_rtc_timer->adjust(attotime::from_hz(1), 0, attotime::from_hz(1));

	// 1kHz tick for the c0030000 frame-pacing timer block
	m_c0030_timer = timer_alloc(FUNC(generalplus_gpl32611_soc_state::c0030_tick), this);
	m_c0030_timer->adjust(attotime::from_hz(1000), 0, attotime::from_hz(1000));

	// SPU channel engine: 281.25kHz frame clock, stepped 250 frames at a time
	m_spu_timer = timer_alloc(FUNC(generalplus_gpl32611_soc_state::spu_tick), this);
	m_spu_timer->adjust(attotime::from_hz(SPU_TICK_RATE), 0, attotime::from_hz(SPU_TICK_RATE));

	// Sample clock for the c00d0000 audio DAC fifos
	m_dac_timer = timer_alloc(FUNC(generalplus_gpl32611_soc_state::dac_tick), this);
	m_dac_timer->adjust(attotime::from_hz(DAC_SAMPLE_RATE), 0, attotime::from_hz(DAC_SAMPLE_RATE));

	// 1kHz tick for the c0040000 OS millisecond timer
	m_c0040_timer = timer_alloc(FUNC(generalplus_gpl32611_soc_state::c0040_tick), this);
	m_c0040_timer->adjust(attotime::from_hz(1000), 0, attotime::from_hz(1000));

	// save-state registration for every piece of emulation state (allocated
	// timers are managed by the scheduler; m_strippedrom and the bootstrap
	// parameters are rebuilt deterministically at driver init and need none)
	save_item(NAME(m_d0800regs));
	save_item(NAME(m_ff_regs));
	save_item(NAME(m_ff_pending));
	save_item(NAME(m_d0100regs));
	save_item(NAME(m_d0100_fifo));
	save_item(NAME(m_d0100_fifo_head));
	save_item(NAME(m_d0100_fifo_count));
	save_item(NAME(m_d0300regs));
	save_item(NAME(m_d0300_irqstat));
	save_item(NAME(m_dac_dma_buf[0]));
	save_item(NAME(m_dac_dma_buf[1]));
	save_item(NAME(m_dac_dma_pos));
	save_item(NAME(m_c0020regs));
	save_item(NAME(m_c0000regs));
	save_item(NAME(m_c0090regs));
	save_item(NAME(m_rtc_regs));
	save_item(NAME(m_rtc_sec));
	save_item(NAME(m_rtc_min));
	save_item(NAME(m_rtc_hour));
	save_item(NAME(m_rtc_day));
	save_item(NAME(m_c0040regs));
	save_item(NAME(m_c0040sts));
	save_item(NAME(m_sdcregs));
	save_item(NAME(m_c0030regs));
	save_item(NAME(m_c0030_pending));
	save_item(NAME(m_d0500regs));
	save_item(NAME(m_ppu_palette));
	save_item(NAME(m_ppu_sprram));
	save_item(NAME(m_ppu_sprext));
	save_item(NAME(m_ppu_cmap));
	save_item(NAME(m_c00c0regs));
	save_item(NAME(m_adc_armed));
	save_item(NAME(m_spuregs));
	save_item(NAME(m_spu_addr));
	save_item(NAME(m_spu_phase_acc));
	save_item(NAME(m_spu_words));
	save_item(NAME(m_spu_nibble));
	save_item(NAME(m_spu_playing));
	save_item(NAME(m_c00d0regs));
	save_item(NAME(m_dac_fifo));
	save_item(NAME(m_dac_fifo_head));
	save_item(NAME(m_dac_fifo_count));
	save_item(NAME(m_dac_last));
	save_item(NAME(m_uart_txline_lastlen));
	save_item(NAME(m_uart_rx));
	save_item(NAME(m_uart_rx_head));
	save_item(NAME(m_uart_rx_count));
	save_item(NAME(m_nandregs));
	save_item(NAME(m_nand_cmd));
	save_item(NAME(m_nand_readbuf));
	save_item(NAME(m_nand_readpos));
	save_item(NAME(m_nand_bufrow));
	save_item(NAME(m_nand_bufptr));
	save_item(NAME(m_nand_addr_pending));
	save_item(NAME(m_nand_data));

	// the UART TX line-assembly string is log-cosmetic; drop it on load
	// instead of serializing a std::string
	machine().save().register_postload(save_prepost_delegate(FUNC(generalplus_gpl32611_soc_state::postload_clear_txline), this));
}

void generalplus_gpl32611_soc_state::postload_clear_txline()
{
	m_uart_txline.clear();
	m_uart_txline_lastlen = 0;
}

void generalplus_gpl32611_soc_state::machine_reset()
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
	m_uart_rx_head = 0;
	m_uart_rx_count = 0;
	update_irq();
}

void generalplus_gpl32611_soc_state::copy_block(int i, int blocksize, int blocksize_stripped, uint8_t* nandrom, int dest)
{
	const int base = i * blocksize;
	address_space& mem = m_maincpu->space(AS_PROGRAM);

	for (int j = 0; j < blocksize_stripped; j++)
	{
		uint8_t data = nandrom[base + j];
		mem.write_byte(dest+j, data);
	}
}

void generalplus_gpl32611_soc_state::bootstrap()
{
	uint8_t* rom = memregion("nand")->base();

	int startblock = m_bootstrap_srcstart / 0x800;
	int endblock = m_bootstrap_srcend / 0x800;

	int j = 0;
	for (int i = startblock; i < endblock; i++)
	{
		copy_block(i, m_bootstrap_blocksize, 0x800, rom, j * 0x800);
		j++;
	}
}

void generalplus_gpl32611_soc_state::nand_init(int blocksize, int blocksize_stripped)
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
}
