// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun ALM-2, Asynchronous Line Multiplexer 2 (501-1203): 16 RS-232 ports
    and a Centronics printer port on a VME board, the SunOS "mcp" device
    (the same board as the SunLink MCP, 501-1221, with the sync side
    unused).  No CPU or firmware: the host drives every chip itself.

    Sources: the SunOS 4.1.1 driver, its shipped headers (sundev/mcpreg.h,
    mcpcom.h, mcpcmd.h) and objects (sun3/OBJ/mcp.o, mcp_async.o), and the
    Field Engineer Handbook's ALM-2 page (switches and jumpers).

    Parts: 8 Z8530 SCCs (port p is chip p/2, channel A when p is odd), six
    8237 DMA controllers (0-3 transmit, four ports each; 4 receive, ports
    0-3, never started by SunOS; 5 the printer), a Z8536 CIO, a receive
    FIFO and 64 KB of RAM, all in one 64 KB VME window.  PCLK 4.9152 MHz.

    Window (byte offsets; the registers are bytes at even addresses):
      0000+4p  SCC p control; +2 data
      0100+16i 8237 i, its 16 registers in order
      0200+4p  devctl p: 0 transmit enable (gates the port's DMA request),
               1 DTR, 2 receive into the FIFO, 4 RS-449 transmit
      0300+4p  xbuf p: the port's XOFF character, 0x80 for none
      0400     CIO port C, 0402 port B, 0404 port A, 0406 control
      0500     devvector: interrupt acknowledge of the on-board chain
               (8 SCCs, then the CIO), 0xff when nothing is pending
      0601     the board's VME interrupt vector
      0700     read: board ID; write: board reset
      1000     FIFO: each read pops (port << 8) | character, 0xffff empty
      2000     RAM to the end of the window; the DMA controllers address
               it by window offset (transmit buffers 0xe000 + 0x100p,
               printer 0xf000)

    CIO: port A inputs PA0-3 DSR of ports 0-3, PA4 FIFO empty, PA5 half
    full, PA6 full; port B inputs PB0-5 EOP of DMA chips 0-5 (into ones
    catchers), PB6 printer PE, PB7 SLCT; port C PC0-1 the RS-232/RS-449
    jumpers of ports 0 and 1 (1 = RS-232), PC2 diagnostic mode, PC3 VME
    interrupt enable (both pins active low: SunOS sets the data path
    polarity to invert them, then writes 1 to enable).

    Transmit: the SCC's /DTR//REQ (WR14 REQUEST function) is the 8237's
    DREQ, gated by devctl bit 0; the 8237 writes the buffer to the SCC
    data register; its EOP sets a CIO ones catcher and interrupts.

    Inferred (no hardware document found):
    - Receive: the SCC's /W//REQ (receive request) has the board read the
      character into the FIFO, tagged with the port, when devctl bit 2 is
      set; FIFO depth 2048 words (the window's FIFO area), overflow drops.
    - A received character equal to xbuf stops the port's transmit DMA by
      clearing devctl bit 0 (the driver sets it again on the start
      character).
    - The order of the chain: SCC 0 first, the CIO last.
    - PA4 high when the FIFO is empty (the driver's pattern interrupts on
      PA4 low); PA5 and PA6 active high (the driver masks them).
    - Interrupt level 4, as in the SunOS config line (the FEH lists no
      level jumper); board ID reads 0; a write to 0700 resets every chip,
      the FIFO and the devctl registers.
    - The printer port isn't modelled: its DMA never gets a request.
*/

#include "emu.h"
#include "sun_alm2.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum devctl_mask : u8
{
	DC_TXEN = 0x01,
	DC_DTR  = 0x02,
	DC_FIFO = 0x04,
};

constexpr u8 XBUF_NONE = 0x80;
constexpr unsigned IRQ_LEVEL = 4;

} // anonymous namespace

// FEH: S0201 is A16-A23, S0202 A24-A31, switch 1 the lowest bit; On = 0.
// Set for mcp0, 0x01000000.
INPUT_PORTS_START(sun_alm2)
	PORT_START("S0201")
	PORT_DIPNAME(0x01, 0x01, "S0201-1 (A16)") PORT_DIPLOCATION("S0201:1")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x01, DEF_STR(On))
	PORT_DIPNAME(0x02, 0x02, "S0201-2 (A17)") PORT_DIPLOCATION("S0201:2")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x02, DEF_STR(On))
	PORT_DIPNAME(0x04, 0x04, "S0201-3 (A18)") PORT_DIPLOCATION("S0201:3")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x04, DEF_STR(On))
	PORT_DIPNAME(0x08, 0x08, "S0201-4 (A19)") PORT_DIPLOCATION("S0201:4")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x08, DEF_STR(On))
	PORT_DIPNAME(0x10, 0x10, "S0201-5 (A20)") PORT_DIPLOCATION("S0201:5")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x10, DEF_STR(On))
	PORT_DIPNAME(0x20, 0x20, "S0201-6 (A21)") PORT_DIPLOCATION("S0201:6")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x20, DEF_STR(On))
	PORT_DIPNAME(0x40, 0x40, "S0201-7 (A22)") PORT_DIPLOCATION("S0201:7")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x40, DEF_STR(On))
	PORT_DIPNAME(0x80, 0x80, "S0201-8 (A23)") PORT_DIPLOCATION("S0201:8")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x80, DEF_STR(On))

	PORT_START("S0202")
	PORT_DIPNAME(0x01, 0x00, "S0202-1 (A24)") PORT_DIPLOCATION("S0202:1")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x01, DEF_STR(On))
	PORT_DIPNAME(0x02, 0x02, "S0202-2 (A25)") PORT_DIPLOCATION("S0202:2")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x02, DEF_STR(On))
	PORT_DIPNAME(0x04, 0x04, "S0202-3 (A26)") PORT_DIPLOCATION("S0202:3")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x04, DEF_STR(On))
	PORT_DIPNAME(0x08, 0x08, "S0202-4 (A27)") PORT_DIPLOCATION("S0202:4")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x08, DEF_STR(On))
	PORT_DIPNAME(0x10, 0x10, "S0202-5 (A28)") PORT_DIPLOCATION("S0202:5")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x10, DEF_STR(On))
	PORT_DIPNAME(0x20, 0x20, "S0202-6 (A29)") PORT_DIPLOCATION("S0202:6")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x20, DEF_STR(On))
	PORT_DIPNAME(0x40, 0x40, "S0202-7 (A30)") PORT_DIPLOCATION("S0202:7")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x40, DEF_STR(On))
	PORT_DIPNAME(0x80, 0x80, "S0202-8 (A31)") PORT_DIPLOCATION("S0202:8")
	PORT_DIPSETTING(0x00, DEF_STR(Off)) PORT_DIPSETTING(0x80, DEF_STR(On))

	PORT_START("JUMPERS")
	PORT_CONFNAME(0x01, 0x01, "J0202 VME address size")
	PORT_CONFSETTING(0x01, "32 bit (in)")
	PORT_CONFSETTING(0x00, "24 bit (out)")
	PORT_CONFNAME(0x02, 0x02, "J1501 port 0")
	PORT_CONFSETTING(0x02, "RS-232 (in)")
	PORT_CONFSETTING(0x00, "RS-449 (out)")
	PORT_CONFNAME(0x04, 0x04, "J1502 port 1")
	PORT_CONFSETTING(0x04, "RS-232 (in)")
	PORT_CONFSETTING(0x00, "RS-449 (out)")
INPUT_PORTS_END

DEFINE_DEVICE_TYPE(VME_SUN_ALM2, vme_sun_alm2_device, "vme_sun_alm2", "Sun ALM-2 Asynchronous Line Multiplexer (501-1203)")

vme_sun_alm2_device::vme_sun_alm2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_SUN_ALM2, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_scc(*this, "scc%u", 0U)
	, m_dma(*this, "dma%u", 0U)
	, m_cio(*this, "cio")
	, m_port(*this, "port%u", 0U)
	, m_s0201(*this, "S0201")
	, m_s0202(*this, "S0202")
	, m_jumpers(*this, "JUMPERS")
{
}

ioport_constructor vme_sun_alm2_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun_alm2);
}

void vme_sun_alm2_device::device_add_mconfig(machine_config &config)
{
	XTAL const pclk = 19.6608_MHz_XTAL / 4;

	for (unsigned n = 0; n < 8; n++)
	{
		unsigned const a = 2 * n + 1; // channel A's port
		unsigned const b = 2 * n;     // channel B's port

		SCC8530(config, m_scc[n], pclk);
		m_scc[n]->out_txda_callback().set(m_port[a], FUNC(rs232_port_device::write_txd));
		m_scc[n]->out_txdb_callback().set(m_port[b], FUNC(rs232_port_device::write_txd));
		m_scc[n]->out_rtsa_callback().set(m_port[a], FUNC(rs232_port_device::write_rts));
		m_scc[n]->out_rtsb_callback().set(m_port[b], FUNC(rs232_port_device::write_rts));
		m_scc[n]->out_dtra_callback().set([this, a] (int state) { txreq_w(a, state); });
		m_scc[n]->out_dtrb_callback().set([this, b] (int state) { txreq_w(b, state); });
		m_scc[n]->out_wreqa_callback().set([this, a] (int state) { rxreq_w(a, state); });
		m_scc[n]->out_wreqb_callback().set([this, b] (int state) { rxreq_w(b, state); });
		m_scc[n]->out_int_callback().set([this] (int state) { update_irq(); });

		RS232_PORT(config, m_port[a], default_rs232_devices, nullptr);
		m_port[a]->rxd_handler().set(m_scc[n], FUNC(z80scc_device::rxa_w));
		m_port[a]->dcd_handler().set(m_scc[n], FUNC(z80scc_device::dcda_w));
		m_port[a]->cts_handler().set(m_scc[n], FUNC(z80scc_device::ctsa_w));

		RS232_PORT(config, m_port[b], default_rs232_devices, nullptr);
		m_port[b]->rxd_handler().set(m_scc[n], FUNC(z80scc_device::rxb_w));
		m_port[b]->dcd_handler().set(m_scc[n], FUNC(z80scc_device::dcdb_w));
		m_port[b]->cts_handler().set(m_scc[n], FUNC(z80scc_device::ctsb_w));
	}
	for (unsigned p = 0; p < 4; p++)
		m_port[p]->dsr_handler().set([this, p] (int state) { dsr_w(p, state); });

	for (unsigned k = 0; k < 6; k++)
	{
		// clocked from PCLK (inferred)
		AM9517A(config, m_dma[k], pclk);
		m_dma[k]->dreq_active_low();
		m_dma[k]->out_hreq_callback().set(m_dma[k], FUNC(am9517a_device::hack_w));
		m_dma[k]->in_memr_callback().set([this] (offs_t offset) { return m_ram[offset & 0xffff]; });
		m_dma[k]->out_memw_callback().set([this] (offs_t offset, u8 data) { m_ram[offset & 0xffff] = data; });
		m_dma[k]->out_eop_callback().set([this, k] (int state) { eop_w(k, state); });
	}
	for (unsigned k = 0; k < 4; k++)
	{
		m_dma[k]->out_iow_callback<0>().set([this, k] (u8 data) { scc_data_w(4 * k + 0, data); });
		m_dma[k]->out_iow_callback<1>().set([this, k] (u8 data) { scc_data_w(4 * k + 1, data); });
		m_dma[k]->out_iow_callback<2>().set([this, k] (u8 data) { scc_data_w(4 * k + 2, data); });
		m_dma[k]->out_iow_callback<3>().set([this, k] (u8 data) { scc_data_w(4 * k + 3, data); });
	}

	Z8536(config, m_cio, pclk);
	m_cio->irq_wr_cb().set([this] (int state) { update_irq(); });
	m_cio->pa_rd_cb().set(
			[this] ()
			{
				return u8((m_dsr & 0x0f)
						| (m_fifo_count ? 0x00 : 0x10)
						| ((m_fifo_count >= FIFO_SIZE / 2) ? 0x20 : 0x00)
						| ((m_fifo_count == FIFO_SIZE) ? 0x40 : 0x00));
			});
	// EOP is active low; PE and SLCT idle high (the printer isn't modelled)
	m_cio->pb_rd_cb().set([this] () { return u8(~m_eop & 0x3f) | 0xc0; });
	m_cio->pc_rd_cb().set([this] () { return u8(BIT(m_jumpers->read(), 1, 2)); });
	m_cio->pc_wr_cb().set(
			[this] (u8 data)
			{
				// active low: SunOS inverts PC2-3 (DPPR 0x0c) and sets PC3
				m_vmeinten = !BIT(data, 3);
				update_irq();
			});

	vme_iack().set(FUNC(vme_sun_alm2_device::iack_r));
}

void vme_sun_alm2_device::device_start()
{
	m_ram = std::make_unique<u8[]>(0x10000);

	m_fifo_head = 0;
	m_fifo_count = 0;
	std::fill(std::begin(m_devctl), std::end(m_devctl), 0);
	std::fill(std::begin(m_xbuf), std::end(m_xbuf), XBUF_NONE);
	std::fill(std::begin(m_txreq), std::end(m_txreq), false);
	std::fill(std::begin(m_rxreq), std::end(m_rxreq), false);
	m_ivec = 0;
	m_eop = 0;
	m_dsr = 0;
	m_vmeinten = false;
	m_irq = false;

	save_pointer(NAME(m_ram), 0x10000);
	save_item(NAME(m_fifo));
	save_item(NAME(m_fifo_head));
	save_item(NAME(m_fifo_count));
	save_item(NAME(m_devctl));
	save_item(NAME(m_xbuf));
	save_item(NAME(m_ivec));
	save_item(NAME(m_txreq));
	save_item(NAME(m_rxreq));
	save_item(NAME(m_eop));
	save_item(NAME(m_dsr));
	save_item(NAME(m_vmeinten));
	save_item(NAME(m_irq));
}

void vme_sun_alm2_device::device_reset()
{
	// the base address switches, On = 0
	offs_t base = offs_t(~m_s0201->read() & 0xff) << 16;
	if (BIT(m_jumpers->read(), 0))
	{
		base |= offs_t(~m_s0202->read() & 0xff) << 24;
		for (vme::address_modifier am : { vme::AM_09, vme::AM_0a, vme::AM_0d, vme::AM_0e })
			vme_space(am).install_device(base, base | 0xffff, *this, &vme_sun_alm2_device::map);
	}
	else
	{
		for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3d, vme::AM_3e })
			vme_space(am).install_device(base, base | 0xffff, *this, &vme_sun_alm2_device::map);
	}

	board_reset();
}

void vme_sun_alm2_device::map(address_map &map)
{
	map(0x0000, 0x0fff).rw(FUNC(vme_sun_alm2_device::regs_r), FUNC(vme_sun_alm2_device::regs_w));
	map(0x1000, 0x1fff).r(FUNC(vme_sun_alm2_device::fifo_r)).nopw();
	map(0x2000, 0xffff).rw(FUNC(vme_sun_alm2_device::ram_r), FUNC(vme_sun_alm2_device::ram_w));
}

void vme_sun_alm2_device::board_reset()
{
	for (auto &scc : m_scc)
		scc->reset();
	for (auto &dma : m_dma)
		dma->reset();
	m_cio->reset();

	m_fifo_head = 0;
	m_fifo_count = 0;
	std::fill(std::begin(m_devctl), std::end(m_devctl), 0);
	for (unsigned p = 0; p < PORTS; p++)
	{
		update_txreq(p);
		m_port[p]->write_dtr(1);
	}
	update_fifo_flags();
	update_irq();
}

u16 vme_sun_alm2_device::regs_r(offs_t offset, u16 mem_mask)
{
	offs_t const a = offset << 1;
	u16 data = 0xffff;

	// the board ID and reset register is one word
	if (a == 0x700)
		return 0x0000;

	if (ACCESSING_BITS_8_15)
		data = (data & 0x00ff) | (u16(reg_r(a)) << 8);
	if (ACCESSING_BITS_0_7)
		data = (data & 0xff00) | reg_r(a + 1);
	return data;
}

void vme_sun_alm2_device::regs_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const a = offset << 1;

	if (a == 0x700)
	{
		LOG("board reset (%s)\n", machine().describe_context().c_str());
		board_reset();
		return;
	}

	if (ACCESSING_BITS_8_15)
		reg_w(a, data >> 8);
	if (ACCESSING_BITS_0_7)
		reg_w(a + 1, data & 0xff);
}

u8 vme_sun_alm2_device::reg_r(offs_t a)
{
	u8 data = 0xff;

	if (a < 0x100)
	{
		unsigned const p = a >> 2;
		if (p < PORTS && !BIT(a, 0))
		{
			z80scc_device &scc = *m_scc[p >> 1];
			if (BIT(a, 1))
				data = BIT(p, 0) ? scc.da_r(0) : scc.db_r(0);
			else
				data = BIT(p, 0) ? scc.ca_r(0) : scc.cb_r(0);
			if (!machine().side_effects_disabled())
				update_irq();
		}
	}
	else if (a < 0x160)
	{
		data = m_dma[(a - 0x100) >> 4]->read(a & 0xf);
	}
	else if (a >= 0x200 && a < 0x240)
	{
		if (!(a & 3))
			data = m_devctl[(a - 0x200) >> 2];
	}
	else if (a >= 0x300 && a < 0x340)
	{
		if (!(a & 3))
			data = m_xbuf[(a - 0x300) >> 2];
	}
	else if (a >= 0x400 && a < 0x408)
	{
		if (!BIT(a, 0))
		{
			data = m_cio->read((a - 0x400) >> 1);
			if (!machine().side_effects_disabled())
				update_irq();
		}
	}
	else if (a == 0x500)
	{
		data = machine().side_effects_disabled() ? 0xff : devvector_r();
	}
	else if (a == 0x601)
	{
		data = m_ivec;
	}

	return data;
}

void vme_sun_alm2_device::reg_w(offs_t a, u8 data)
{
	if (a < 0x100)
	{
		unsigned const p = a >> 2;
		if (p < PORTS && !BIT(a, 0))
		{
			z80scc_device &scc = *m_scc[p >> 1];
			if (BIT(a, 1))
				scc_data_w(p, data);
			else if (BIT(p, 0))
				scc.ca_w(0, data);
			else
				scc.cb_w(0, data);
			update_irq();
		}
	}
	else if (a < 0x160)
	{
		LOG("dma %u reg %u <- 0x%02x\n", (a - 0x100) >> 4, a & 0xf, data);
		m_dma[(a - 0x100) >> 4]->write(a & 0xf, data);
	}
	else if (a >= 0x200 && a < 0x240)
	{
		if (!(a & 3))
		{
			unsigned const p = (a - 0x200) >> 2;
			u8 const old = m_devctl[p];
			m_devctl[p] = data;
			LOG("devctl %u 0x%02x\n", p, data);
			if ((old ^ data) & DC_DTR)
				m_port[p]->write_dtr(!(data & DC_DTR));
			update_txreq(p);
			if ((data & DC_FIFO) && m_rxreq[p])
				machine().scheduler().synchronize(timer_expired_delegate(FUNC(vme_sun_alm2_device::rx_pull), this), p);
		}
	}
	else if (a >= 0x300 && a < 0x340)
	{
		if (!(a & 3))
			m_xbuf[(a - 0x300) >> 2] = data;
	}
	else if (a >= 0x400 && a < 0x408)
	{
		if (!BIT(a, 0))
		{
			LOG("cio %u <- 0x%02x\n", (a - 0x400) >> 1, data);
			m_cio->write((a - 0x400) >> 1, data);
			update_irq();
		}
	}
	else if (a == 0x601)
	{
		m_ivec = data;
	}
}

u16 vme_sun_alm2_device::fifo_r()
{
	if (!m_fifo_count)
		return 0xffff;

	u16 const data = m_fifo[m_fifo_head];
	if (!machine().side_effects_disabled())
	{
		m_fifo_head = (m_fifo_head + 1) % FIFO_SIZE;
		m_fifo_count--;
		update_fifo_flags();
	}
	return data;
}

u16 vme_sun_alm2_device::ram_r(offs_t offset)
{
	offs_t const a = 0x2000 + (offset << 1);
	return (u16(m_ram[a]) << 8) | m_ram[a + 1];
}

void vme_sun_alm2_device::ram_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const a = 0x2000 + (offset << 1);
	if (ACCESSING_BITS_8_15)
		m_ram[a] = data >> 8;
	if (ACCESSING_BITS_0_7)
		m_ram[a + 1] = data & 0xff;
}

// An acknowledge cycle down the chain: the first chip with a request
// answers with its vector; one with an interrupt under service blocks
// those below it.
u8 vme_sun_alm2_device::devvector_r()
{
	u8 data = 0xff;
	bool done = false;

	for (auto &scc : m_scc)
	{
		device_z80daisy_interface &chip = *scc;
		int const state = chip.z80daisy_irq_state();
		if (state & Z80_DAISY_INT)
		{
			data = chip.z80daisy_irq_ack();
			done = true;
			break;
		}
		if (state & Z80_DAISY_IEO)
		{
			done = true;
			break;
		}
	}
	device_z80daisy_interface &cio = *m_cio;
	if (!done && (cio.z80daisy_irq_state() & Z80_DAISY_INT))
		data = cio.z80daisy_irq_ack();

	update_irq();
	LOG("devvector 0x%02x\n", data);
	return data;
}

void vme_sun_alm2_device::update_irq()
{
	bool irq = false;

	if (m_vmeinten)
	{
		bool blocked = false;
		for (auto &scc : m_scc)
		{
			int const state = static_cast<device_z80daisy_interface &>(*scc).z80daisy_irq_state();
			if (state & Z80_DAISY_INT)
				irq = true;
			if (irq || (state & Z80_DAISY_IEO))
			{
				blocked = true;
				break;
			}
		}
		if (!blocked && (static_cast<device_z80daisy_interface &>(*m_cio).z80daisy_irq_state() & Z80_DAISY_INT))
			irq = true;
	}

	if (irq != m_irq)
	{
		m_irq = irq;
		LOG("irq %d\n", irq);
		vme_irq_w<IRQ_LEVEL>(!irq);
	}
}

u8 vme_sun_alm2_device::iack_r()
{
	return m_ivec;
}

void vme_sun_alm2_device::scc_data_w(unsigned port, u8 data)
{
	z80scc_device &scc = *m_scc[port >> 1];
	if (BIT(port, 0))
		scc.da_w(0, data);
	else
		scc.db_w(0, data);
}

// /DTR//REQ: low asks for a byte
void vme_sun_alm2_device::txreq_w(unsigned port, int state)
{
	m_txreq[port] = !state;
	update_txreq(port);
}

void vme_sun_alm2_device::update_txreq(unsigned port)
{
	// active low into the 8237, which SunOS programs for that
	int const pin = !(m_txreq[port] && (m_devctl[port] & DC_TXEN));
	am9517a_device &dma = *m_dma[port >> 2];
	switch (port & 3)
	{
	case 0: dma.dreq0_w(pin); break;
	case 1: dma.dreq1_w(pin); break;
	case 2: dma.dreq2_w(pin); break;
	case 3: dma.dreq3_w(pin); break;
	}
}

// /W//REQ on receive: low when a character is waiting
void vme_sun_alm2_device::rxreq_w(unsigned port, int state)
{
	m_rxreq[port] = !state;
	if (m_rxreq[port] && (m_devctl[port] & DC_FIFO))
		machine().scheduler().synchronize(timer_expired_delegate(FUNC(vme_sun_alm2_device::rx_pull), this), port);
}

void vme_sun_alm2_device::rx_pull(s32 param)
{
	unsigned const port = param;
	z80scc_device &scc = *m_scc[port >> 1];

	// the SCC holds at most three characters
	for (int i = 0; (i < 3) && m_rxreq[port] && (m_devctl[port] & DC_FIFO); i++)
	{
		u8 const c = BIT(port, 0) ? scc.da_r(0) : scc.db_r(0);
		LOG("port %u received 0x%02x\n", port, c);
		fifo_push((port << 8) | c);
		if ((m_xbuf[port] != XBUF_NONE) && (c == m_xbuf[port]))
		{
			m_devctl[port] &= ~DC_TXEN;
			update_txreq(port);
		}
	}
	update_irq();
}

void vme_sun_alm2_device::fifo_push(u16 data)
{
	if (m_fifo_count == FIFO_SIZE)
	{
		LOG("FIFO overflow, 0x%04x lost\n", data);
		return;
	}
	m_fifo[(m_fifo_head + m_fifo_count) % FIFO_SIZE] = data;
	m_fifo_count++;
	update_fifo_flags();
}

void vme_sun_alm2_device::update_fifo_flags()
{
	m_cio->pa4_w(m_fifo_count ? 0 : 1);
	m_cio->pa5_w((m_fifo_count >= FIFO_SIZE / 2) ? 1 : 0);
	m_cio->pa6_w((m_fifo_count == FIFO_SIZE) ? 1 : 0);
	update_irq();
}

void vme_sun_alm2_device::eop_w(unsigned chip, int state)
{
	LOG("dma %u eop %d\n", chip, state);
	if (state)
		m_eop |= 1 << chip;
	else
		m_eop &= ~(1 << chip);

	// the pin is active low
	switch (chip)
	{
	case 0: m_cio->pb0_w(!state); break;
	case 1: m_cio->pb1_w(!state); break;
	case 2: m_cio->pb2_w(!state); break;
	case 3: m_cio->pb3_w(!state); break;
	case 4: m_cio->pb4_w(!state); break;
	case 5: m_cio->pb5_w(!state); break;
	}
	update_irq();
}

void vme_sun_alm2_device::dsr_w(unsigned port, int state)
{
	if (state)
		m_dsr |= 1 << port;
	else
		m_dsr &= ~(1 << port);

	switch (port)
	{
	case 0: m_cio->pa0_w(state); break;
	case 1: m_cio->pa1_w(state); break;
	case 2: m_cio->pa2_w(state); break;
	case 3: m_cio->pa3_w(state); break;
	}
}
