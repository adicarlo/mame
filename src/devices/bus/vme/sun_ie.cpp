// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Interim copy: bus/multibus/sun_ie.cpp is the same board as a Multibus
    card.  Until the VME-Multibus adapter is a device and this one becomes
    the adapter with that card in it, a fix to the board belongs in both.

    Sun Ethernet board on the VME-Multibus adapter: the Sun-3 "second
    Ethernet" option (501-1153 in the Sun-3 Configuration Guide; taken to be
    the Multibus Ethernet board 501-1004 on the 501-1054 adapter, which no
    document seen spells out).  The adapter has no registers (VME-Multibus
    Adapter Users Manual 800-1193-05, 3.1): it decodes an A24 block, passes
    D16 cycles through, and turns the board's Multibus interrupt into a VME
    interrupt with a vector from its DIP switches (3.7), 0x75 as shipped.

    The board (Sun-2 Ethernet Interface Spec, Bradley; bitsavers
    pdf/sun/sun2/Sun-2_Ethernet) is an 82586 with its own RAM behind a page
    map; the 82586 masters only that RAM, never the VMEbus.  Register block,
    4 KB at a switch-set address (0xe88000 for ie1 in the SunOS 4.1.1 and NetBSD GENERIC kernels):

    +000-7fe  page map, 1024 words: 15 byte order, 13 P2 memory, 11-0 page
    +800-83e  ID PROM, 32 bytes, in the low byte of each word
    +840      status: 15 RESET, 14 on-air, 13 ATTEN (the 82586 CA), 12 INT
              enable, 11 parity interrupt enable, 10 a latch reserved by the
              spec, E.RESO on the schematic, p.3 (all R/W); 9 parity
              error, 8 82586 INT (shown whatever the enable), 5 P2 memory
              enabled, 4 RAM size (0 = 256 KB), 3-0 RAM window address
              A19-A16 (switches)
    +844      parity error address high (read), acknowledge (write)
    +846      parity error address low

    Multibus INIT (the adapter passes VME SYSRESET) clears the control
    latch, status bits 15-10, and holds the 82586 in reset only while it is
    asserted (schematic 22-Jun-84, p.3): the board comes out of a bus reset
    with RESET clear.

    The host sees the RAM through a window at A24 (register block's
    A23-A20, HADDR) and the 82586 sees it through 24-bit addresses, both
    through the same map: address bits 19-10 select an entry, 9-0 are the
    offset in its 1 KB page, A23-A20 are ignored.

    Page-map bit 15 set (the spec's "68000 byte order"): the host sees
    each RAM byte at the address the 82586 does; clear: the bytes of each
    word are swapped.

    Status bit 14 set = on the wire, though the spec says 1 = loopback:
    SunOS 4.1.1 and NetBSD (ONAIR) set it in normal running.  It reaches
    the encoder's LOOPB pin (U117, "8502") through an inverter (schematic
    22-Jun-84, p.3 U312 pin 16, U200; p.1 U117 pin 16), so that pin is
    active high, as drawn.

    Inferred, against drivers that ran on the board (NetBSD
    sys/arch/sun3/dev/if_ie_vme.c, sys/arch/sun2/dev/if_ie_mbmem.c):
    - Pages are taken modulo the RAM size.  256 KB as the spec says (status
      bit 4 tells only 256 KB from 1 MB): SunOS 4.1.1 maps pages up to 0x4a
      and points entry 0x3ff, which the 82586's SCP fetch from 0xfffff4
      uses, at page 0.  NetBSD sun3 maps entry i to page i and writes the
      SCP at window offset 0xfff4 (entry 0x3f), which the fetch reaches only
      if page 0x3ff aliases page 0x3f: the 64 KB setting.  The two drivers
      can't both be right about one board.
    - The page map and RAM survive RESET (NetBSD loads the map once, then
      resets the board).
    - A 256 KB window (SunOS 4.1.1 touches window offset 0x18056; the spec's
      switch allows 64, 128 or 256 KB); the ID PROM's layout (Sun ID PROM
      style here).
    - No parity errors: the error registers read 0.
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

} // anonymous namespace

INPUT_PORTS_START(sun_ie)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x07, 0x03, "Interrupt level")
	PORT_CONFSETTING(0x01, "1")
	PORT_CONFSETTING(0x02, "2")
	PORT_CONFSETTING(0x03, "3")
	PORT_CONFSETTING(0x04, "4")
	PORT_CONFSETTING(0x05, "5")
	PORT_CONFSETTING(0x06, "6")
	PORT_CONFSETTING(0x07, "7")
	PORT_CONFNAME(0x08, 0x00, "On-board RAM")
	PORT_CONFSETTING(0x00, "256 KB")
	PORT_CONFSETTING(0x08, "64 KB (NetBSD)")
	PORT_CONFNAME(0xf0, 0x00, "RAM window (HADDR)")
	PORT_CONFSETTING(0x00, "0xe00000")
	PORT_CONFSETTING(0x10, "0xe10000")
	PORT_CONFSETTING(0x20, "0xe20000")
	PORT_CONFSETTING(0x30, "0xe30000")
INPUT_PORTS_END

DEFINE_DEVICE_TYPE(VME_SUN_IE, vme_sun_ie_device, "vme_sun_ie", "Sun Ethernet (VME-Multibus)")

vme_sun_ie_device::vme_sun_ie_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_SUN_IE, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_edlc(*this, "edlc")
	, m_config(*this, "CONFIG")
{
}

ioport_constructor vme_sun_ie_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun_ie);
}

void vme_sun_ie_device::device_add_mconfig(machine_config &config)
{
	// 8 MHz, as on the Sun-2 and Sun-3 CPU boards' own 82586 (inferred)
	I82586(config, m_edlc, 16_MHz_XTAL / 2);
	m_edlc->set_addrmap(0, &vme_sun_ie_device::edlc_map);
	m_edlc->out_irq_cb().set(FUNC(vme_sun_ie_device::edlc_irq_w));

	vme_iack().set(FUNC(vme_sun_ie_device::iack_r));
}

void vme_sun_ie_device::device_start()
{
	m_ram = std::make_unique<u8[]>(0x40000);
	std::fill_n(m_pgmap, std::size(m_pgmap), 0);

	// a Sun ID PROM layout: format 1, then the Ethernet address (inferred)
	static u8 const mac[6] = { 0x08, 0x00, 0x20, 0x01, 0xe8, 0x80 };
	std::fill_n(m_prom, std::size(m_prom), 0);
	m_prom[0] = 0x01;
	std::copy_n(mac, 6, &m_prom[2]);

	m_status = 0;
	m_edlc_int = false;
	m_irq = false;
	m_level = 3;
	m_ram_mask = 0x3ffff;
	m_haddr = 0;

	save_pointer(NAME(m_ram), 0x40000);
	save_item(NAME(m_pgmap));
	save_item(NAME(m_status));
	save_item(NAME(m_edlc_int));
	save_item(NAME(m_irq));
	save_item(NAME(m_level));
	save_item(NAME(m_ram_mask));
	save_item(NAME(m_haddr));
}

void vme_sun_ie_device::device_reset()
{
	u32 const config = m_config->read();
	m_level = BIT(config, 0, 3);
	m_ram_mask = BIT(config, 3) ? 0xffff : 0x3ffff;
	m_haddr = BIT(config, 4, 4);

	// A24, supervisor and user, data and program
	offs_t const regs = 0xe88000;
	offs_t const window = (regs & 0xf00000) | (offs_t(m_haddr) << 16);
	for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3d, vme::AM_3e })
	{
		vme_space(am).install_device(regs, regs | 0xfff, *this, &vme_sun_ie_device::reg_map);
		vme_space(am).install_device(window, window | 0x3ffff, *this, &vme_sun_ie_device::ram_map);
	}

	// INIT clears the control latch (schematic p.3)
	status_w(0);
}

void vme_sun_ie_device::reg_map(address_map &map)
{
	map(0x000, 0x7ff).lrw16(
		NAME([this] (offs_t offset) { return m_pgmap[offset]; }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { COMBINE_DATA(&m_pgmap[offset]); }));
	// the read-only and undefined registers ignore writes without a bus
	// error, through the rest of the 4 KB block (spec p4; SunOS probes by
	// writing the ID PROM)
	map(0x800, 0x83f).lr16(NAME([this] (offs_t offset) { return u16(m_prom[offset]); })).nopw();
	map(0x840, 0x843).lrw16(
		NAME([this] (offs_t offset) { return offset ? 0 : status_r(); }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { if (!offset) status_w((m_status & ~mem_mask) | (data & mem_mask)); }));
	map(0x844, 0x847).lr16(NAME([] () -> u16 { return 0; })).nopw();
	map(0x848, 0xfff).noprw();
}

void vme_sun_ie_device::ram_map(address_map &map)
{
	map(0x00000, 0x3ffff).rw(FUNC(vme_sun_ie_device::ram_r), FUNC(vme_sun_ie_device::ram_w));
}

void vme_sun_ie_device::edlc_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(vme_sun_ie_device::edlc_r), FUNC(vme_sun_ie_device::edlc_w));
}

u16 vme_sun_ie_device::status_r()
{
	return m_status | (m_edlc_int ? ST_INT : 0) | m_haddr;
}

void vme_sun_ie_device::status_w(u16 data)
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
int vme_sun_ie_device::page(offs_t a, u16 entry) const
{
	if (entry & PG_P2MEM)
		return -1;
	return ((offs_t(entry & PG_PAGE) << 10) | (a & 0x3fe)) & m_ram_mask;
}

u16 vme_sun_ie_device::ram_r(offs_t offset, u16 mem_mask)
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

void vme_sun_ie_device::ram_w(offs_t offset, u16 data, u16 mem_mask)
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
u16 vme_sun_ie_device::edlc_r(offs_t offset, u16 mem_mask)
{
	offs_t const a = offset << 1;
	int const r = page(a, m_pgmap[(a >> 10) & 0x3ff]);
	if (r < 0)
		return 0xffff;
	return m_ram[r] | (u16(m_ram[r + 1]) << 8);
}

void vme_sun_ie_device::edlc_w(offs_t offset, u16 data, u16 mem_mask)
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

void vme_sun_ie_device::edlc_irq_w(int state)
{
	m_edlc_int = state;
	update_irq();
}

void vme_sun_ie_device::update_irq()
{
	bool const irq = (m_status & ST_IENAB) && m_edlc_int;
	if (irq == m_irq)
		return;
	m_irq = irq;
	switch (m_level)
	{
	case 1: vme_irq_w<1>(!irq); break;
	case 2: vme_irq_w<2>(!irq); break;
	case 3: vme_irq_w<3>(!irq); break;
	case 4: vme_irq_w<4>(!irq); break;
	case 5: vme_irq_w<5>(!irq); break;
	case 6: vme_irq_w<6>(!irq); break;
	case 7: vme_irq_w<7>(!irq); break;
	}
}

// the adapter's vector, from its switches as shipped (800-1193-05 fig 7C-9)
u8 vme_sun_ie_device::iack_r()
{
	return 0x75;
}
