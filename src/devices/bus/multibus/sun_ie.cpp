// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun-2 Multibus Ethernet board, 501-1004 ("ie" on the 2/120 and 2/170):
    an Intel 82586 with its own RAM behind a page map.

    Interim copy of bus/vme/sun_ie.cpp, which is this board as the Sun-3
    sees it through the VME-Multibus adapter (501-1054).  The two differ
    only in the bus side; until the adapter is a device of its own and
    VME_SUN_IE becomes the adapter with this card in it, a fix to the board
    belongs in both files.

    Sources: Sun-2 Ethernet Interface Spec (W. M. Bradley; bitsavers
    pdf/sun/sun2/Sun-2_Ethernet), the board schematic of 22-Jun-84, the
    Sun-2 Ethernet diagnostic (Sep 85), SunOS 1.1 System Manager's Manual
    800-1110-01 7.5.

    The board answers Multibus memory cycles only, never I/O, and is never
    a bus master: the 82586 sees only the board's RAM (schematic p.5).  Two
    blocks, each placed by DIP switches:

    - registers, 4 KB on any 4 KB boundary (U503, A19-A12): 0x88000 for
      ie0, 0x8c000 for ie1 (SunOS 1.1: "ie0 at mb0 csr 0x88000 priority 3";
      NetBSD sun2 GENERIC)
    - the RAM window, 64, 128 or 256 KB on a multiple of its size (U505):
      0x40000 and 256 KB for ie0, 0xa0000 and 64 KB for ie1 (SunOS 1.1 SMM
      p.7-11)

    Register block (spec p.4):

    +000-7fe  page map, 1024 words: 15 byte order, 13 P2 memory, 11-0 page
    +800-83e  ID PROM, 32 bytes, in the low byte of each word
    +840      status: 15 RESET, 14 on-air, 13 ATTEN (the 82586 CA), 12 INT
              enable, 11 parity interrupt enable, 10 a latch reserved by the
              spec, E.RESO on the schematic, p.3 (all R/W); 9 parity
              error, 8 82586 INT (shown whatever the enable), 5 P2 memory
              enabled, 4 RAM size (0 = 256 KB), 3-0 RAM window switches
              A19-A16
    +844      parity error address high (read), acknowledge (write)
    +846      parity error address low

    Multibus INIT clears the control latch, status bits 15-10, and holds the
    82586 in reset only while it is asserted (schematic p.3): the board
    comes out of a bus reset with RESET clear.

    The 82586 sees the RAM through 24-bit addresses, A23-A20 ignored: bits
    19-10 select a page-map entry, 9-0 are the offset in its 1 KB page.  The
    host's window goes through the first 64, 128 or 256 entries of the same
    map, as the window is 64, 128 or 256 KB (schematic p.2).  The 82586 is
    clocked from the board's 16 MHz can divided by 2 (schematic p.1).

    Page-map bit 15 set (the spec's "68000 byte order"): the host sees
    each RAM byte at the address the 82586 does; clear: the bytes of each
    word are swapped.  Multibus words carry the 68010's byte order, as the
    Sun-2 CPU board puts it on P1, so the even byte is D15-D8 here.

    Status bit 14 set = on the wire, though the spec says 1 = loopback: the
    bit reaches the encoder's LOOPB pin through an inverter (schematic p.3
    U312 pin 16, U200; p.1 U117 pin 16), and the drivers set it (NetBSD
    ONAIR) in normal running.

    The interrupt is not vectored: one Multibus INT line, chosen by jumper
    block J500, INT3 as drawn and as SunOS and NetBSD configure it.

    Inferred:
    - Page numbers beyond the 256 KB of RAM wrap (the CAS decode, schematic
      p.4, not traced).
    - The page map and RAM survive RESET and INIT (NetBSD loads the map,
      then resets the board).
    - The ID PROM's contents: the spec makes it optional, its layout is
      undocumented, and SunOS and NetBSD take the Ethernet address from the
      CPU board's ID PROM.  A Sun ID PROM layout here.
    - 0x800-0xfff: the PAL that decodes them sees only some address bits
      (schematic p.3, U317, equations not given), so the registers probably
      repeat there; here they are as the spec lists them, and the rest
      ignores accesses.
    - No parity errors: the error registers read 0.

    "64 KB (NetBSD sun3)" is not a board option: it makes pages wrap at
    64 KB, which NetBSD's sun3 driver (sys/arch/sun3/dev/if_ie_vme.c)
    needs on the VME-Multibus adapter: it maps entry i to page i and
    writes the SCP at window offset 0xfff4, which the 82586's fetch from
    0xfffff4 (entry 0x3ff) reaches only if page 0x3ff aliases page 0x3f.
    SunOS 4.1.1 points entry 0x3ff at page 0 and maps pages to 0x4a, so it
    needs more than 64 KB; the Sun-2 NetBSD driver maps entry 0x3ff to
    page 0 as well.  Same setting as on bus/vme/sun_ie.

    Not modelled: the P2 memory expansion (pages on it read as 0xffff), 1 MB
    of on-board RAM.
*/

#include "emu.h"
#include "sun_ie.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum status_mask : u16
{
	ST_RESET  = 0x8000,
	ST_ONAIR  = 0x4000,
	ST_ATTEN  = 0x2000,
	ST_IENAB  = 0x1000,
	ST_PEINT  = 0x0800,
	ST_INT    = 0x0100,
	ST_RW     = 0xfc00,
};

enum page_mask : u16
{
	PG_SBORDR = 0x8000, // host sees bytes in the 82586's order
	PG_P2MEM  = 0x2000, // page on the P2 expansion bus
	PG_PAGE   = 0x0fff,
};

// on-board RAM: 256 KB (status bit 4 clear) is all that is allocated
constexpr u32 RAM_SIZE = 0x40000;

INPUT_PORTS_START(multibus_sun_ie)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x07, 0x03, "Interrupt")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x01, "INT1")
	PORT_CONFSETTING(0x02, "INT2")
	PORT_CONFSETTING(0x03, "INT3")
	PORT_CONFSETTING(0x04, "INT4")
	PORT_CONFSETTING(0x05, "INT5")
	PORT_CONFSETTING(0x06, "INT6")
	PORT_CONFSETTING(0x07, "INT7")
	PORT_CONFNAME(0x08, 0x00, "Register address")
	PORT_CONFSETTING(0x00, "0x88000 (ie0)")
	PORT_CONFSETTING(0x08, "0x8c000 (ie1)")
	// bits 7-4: window switches A19-A16; bits 9-8: size, 64 KB << n
	PORT_CONFNAME(0x3f0, 0x240, "RAM window")
	PORT_CONFSETTING(0x240, "0x40000, 256 KB (ie0)")
	PORT_CONFSETTING(0x140, "0x40000, 128 KB")
	PORT_CONFSETTING(0x160, "0x60000, 128 KB")
	PORT_CONFSETTING(0x040, "0x40000, 64 KB")
	PORT_CONFSETTING(0x0a0, "0xa0000, 64 KB (ie1)")
	PORT_CONFSETTING(0x0b0, "0xb0000, 64 KB")
	// not a board option: see "64 KB (NetBSD)" in the header comment
	PORT_CONFNAME(0x400, 0x000, "On-board RAM")
	PORT_CONFSETTING(0x000, "256 KB")
	PORT_CONFSETTING(0x400, "64 KB (NetBSD sun3)")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_SUN_IE, multibus_sun_ie_device, "multibus_sun_ie", "Sun-2 Multibus Ethernet")

multibus_sun_ie_device::multibus_sun_ie_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_SUN_IE, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_edlc(*this, "edlc")
	, m_config(*this, "CONFIG")
	, m_installed(false)
{
}

ioport_constructor multibus_sun_ie_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_sun_ie);
}

void multibus_sun_ie_device::device_add_mconfig(machine_config &config)
{
	I82586(config, m_edlc, 16_MHz_XTAL / 2);
	m_edlc->set_addrmap(0, &multibus_sun_ie_device::edlc_map);
	m_edlc->out_irq_cb().set(FUNC(multibus_sun_ie_device::edlc_irq_w));
}

void multibus_sun_ie_device::device_start()
{
	m_ram = std::make_unique<u8[]>(RAM_SIZE);
	std::fill_n(m_pgmap, std::size(m_pgmap), 0);

	// a Sun ID PROM layout: format 1, then the Ethernet address (inferred)
	static u8 const mac[6] = { 0x08, 0x00, 0x20, 0x01, 0x88, 0x00 };
	std::fill_n(m_prom, std::size(m_prom), 0);
	m_prom[0] = 0x01;
	std::copy_n(mac, 6, &m_prom[2]);

	m_status = 0;
	m_edlc_int = false;
	m_irq = false;
	m_level = 3;
	m_haddr = 4;
	m_ram_mask = RAM_SIZE - 1;

	save_pointer(NAME(m_ram), RAM_SIZE);
	save_item(NAME(m_pgmap));
	save_item(NAME(m_status));
	save_item(NAME(m_edlc_int));
	save_item(NAME(m_irq));
	save_item(NAME(m_level));
	save_item(NAME(m_haddr));
	save_item(NAME(m_ram_mask));
}

void multibus_sun_ie_device::device_reset()
{
	// INIT clears the control latch (schematic p.3); drop our interrupt
	// on the line we last drove before the jumpers are read again
	m_status = 0;
	update_irq();

	u32 const config = m_config->read();
	m_level = BIT(config, 0, 3);
	m_ram_mask = BIT(config, 10) ? 0xffff : RAM_SIZE - 1;
	if (!m_installed)
	{
		m_haddr = BIT(config, 4, 4);
		offs_t const regs = BIT(config, 3) ? 0x8c000 : 0x88000;
		offs_t const size = 0x10000 << BIT(config, 8, 2);
		offs_t const window = (offs_t(m_haddr) << 16) & ~(size - 1);
		m_bus->space(AS_PROGRAM).install_device(regs, regs | 0xfff, *this, &multibus_sun_ie_device::reg_map);
		m_bus->space(AS_PROGRAM).install_readwrite_handler(window, window + size - 1,
				read16s_delegate(*this, FUNC(multibus_sun_ie_device::ram_r)),
				write16s_delegate(*this, FUNC(multibus_sun_ie_device::ram_w)));
		m_installed = true;
	}

	status_w(0);
}

void multibus_sun_ie_device::reg_map(address_map &map)
{
	map(0x000, 0x7ff).lrw16(
		NAME([this] (offs_t offset) { return m_pgmap[offset]; }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { COMBINE_DATA(&m_pgmap[offset]); }));
	// the read-only and undefined registers ignore writes without a bus
	// error (spec p.4; SunOS probes by writing the ID PROM)
	map(0x800, 0x83f).lr16(NAME([this] (offs_t offset) { return u16(m_prom[offset]); })).nopw();
	map(0x840, 0x843).lrw16(
		NAME([this] (offs_t offset) { return offset ? 0 : status_r(); }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { if (!offset) status_w((m_status & ~mem_mask) | (data & mem_mask)); }));
	map(0x844, 0x847).lr16(NAME([] () -> u16 { return 0; })).nopw();
	map(0x848, 0xfff).noprw();
}

void multibus_sun_ie_device::edlc_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(multibus_sun_ie_device::edlc_r), FUNC(multibus_sun_ie_device::edlc_w));
}

u16 multibus_sun_ie_device::status_r()
{
	return m_status | (m_edlc_int ? ST_INT : 0) | m_haddr;
}

void multibus_sun_ie_device::status_w(u16 data)
{
	u16 const old = m_status;
	m_status = data & ST_RW;
	LOG("status 0x%04x (%s)\n", m_status, machine().describe_context());

	m_edlc->reset_w(BIT(data, 15));
	m_edlc->set_loopback(!BIT(data, 14));

	// CA follows ATTEN; the 82586 device acts on each assertion, so pass the
	// 0->1 edge only (drivers rewrite the register with ATTEN still set)
	if ((m_status & ST_ATTEN) && !(old & ST_ATTEN))
		m_edlc->ca(1);

	update_irq();
}

// Byte offset in RAM of address A through ENTRY, or -1 for a page on the
// P2 bus, which isn't fitted.
int multibus_sun_ie_device::page(offs_t a, u16 entry) const
{
	if (entry & PG_P2MEM)
		return -1;
	return ((offs_t(entry & PG_PAGE) << 10) | (a & 0x3fe)) & m_ram_mask;
}

// OFFSET is in words from the window's base: entries 0-255 at most.
u16 multibus_sun_ie_device::ram_r(offs_t offset, u16 mem_mask)
{
	offs_t const a = offset << 1;
	u16 const entry = m_pgmap[(a >> 10) & 0x3ff];
	int const r = page(a, entry);
	if (r < 0)
		return 0xffff;
	if (entry & PG_SBORDR)
		return (u16(m_ram[r]) << 8) | m_ram[r + 1];
	return (u16(m_ram[r + 1]) << 8) | m_ram[r];
}

void multibus_sun_ie_device::ram_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const a = offset << 1;
	u16 const entry = m_pgmap[(a >> 10) & 0x3ff];
	int const r = page(a, entry);
	if (r < 0)
		return;
	int const hi = (entry & PG_SBORDR) ? r : r + 1;
	if (ACCESSING_BITS_8_15)
		m_ram[hi] = data >> 8;
	if (ACCESSING_BITS_0_7)
		m_ram[hi ^ 1] = data;
}

// The 82586 is little-endian: the byte at the even address is D7-D0.
u16 multibus_sun_ie_device::edlc_r(offs_t offset, u16 mem_mask)
{
	offs_t const a = offset << 1;
	int const r = page(a, m_pgmap[(a >> 10) & 0x3ff]);
	if (r < 0)
		return 0xffff;
	return m_ram[r] | (u16(m_ram[r + 1]) << 8);
}

void multibus_sun_ie_device::edlc_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const a = offset << 1;
	int const r = page(a, m_pgmap[(a >> 10) & 0x3ff]);
	if (r < 0)
		return;
	if (ACCESSING_BITS_0_7)
		m_ram[r] = data;
	if (ACCESSING_BITS_8_15)
		m_ram[r + 1] = data >> 8;
}

void multibus_sun_ie_device::edlc_irq_w(int state)
{
	m_edlc_int = state;
	update_irq();
}

void multibus_sun_ie_device::update_irq()
{
	bool const irq = (m_status & ST_IENAB) && m_edlc_int;
	if (irq == m_irq)
		return;
	m_irq = irq;
	int_w(m_level, irq ? 0 : 1);
}
