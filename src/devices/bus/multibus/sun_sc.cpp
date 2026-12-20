// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun SCSI host adapter ("sc"), Multibus version: the Sun-2/120 and 2/170
    board.  The SCSI side and the registers are machine/sun_sc.cpp.

    The board answers a 16 KB window of Multibus memory space; DIP U305
    sections 1-6 match A19-A14 (Theory of Operation 4.2).  SunOS puts the
    first board at 0x80000 and the second at 0x84000 (1.0 GENERIC: "sc0 at
    mb0 csr 0x80000 priority 2").  In the window: the SCSI registers in the
    first 2 KB, a Z8530 in each of the next two (NetBSD zs2/zs3 at 0x80800
    and 0x81000).  The interrupt goes out on one Multibus INT line, chosen
    by DIP U312; 2 is Sun's setting (SunOS 1.1 System Manager's Manual 7.7).

    DMA is 16-bit Multibus memory cycles with 20 address lines (TO 2.2.1).
    The words carry the 68010's byte order, as the Sun CPU boards put it on
    P1 (2/120 CPU Engineering Manual 7.4), so the even byte is D15-D8 here
    as on the VME board.  A cycle no slave acknowledges times out (TO
    2.2.3.6) and sets the bus error bit.

    Not modelled: the two Z8530s (serial ports C to F) -- nothing answers in
    their 2 KB pages; the board reset by a special register address the
    Architectural Specification mentions; the slave's own errors (a DVMA
    page fault on the CPU board withholds XACK, which only an unmapped
    address does here).
*/

#include "emu.h"
#include "sun_sc.h"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

namespace {

INPUT_PORTS_START(multibus_sun_sc)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x80000 (sc0)")
	PORT_CONFSETTING(0x01, "0x84000 (sc1)")
	PORT_CONFNAME(0x70, 0x20, "Interrupt")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x10, "INT1")
	PORT_CONFSETTING(0x20, "INT2")
	PORT_CONFSETTING(0x30, "INT3")
	PORT_CONFSETTING(0x40, "INT4")
	PORT_CONFSETTING(0x50, "INT5")
	PORT_CONFSETTING(0x60, "INT6")
	PORT_CONFSETTING(0x70, "INT7")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_SUN_SC, multibus_sun_sc_device, "multibus_sun_sc", "Sun SCSI Multibus host adapter")

multibus_sun_sc_device::multibus_sun_sc_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: sun_sc_device_base(mconfig, MULTIBUS_SUN_SC, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_config(*this, "CONFIG")
	, m_installed(false)
	, m_level(2)
{
	m_addr_mask = 0x000fffff;
}

ioport_constructor multibus_sun_sc_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_sun_sc);
}

void multibus_sun_sc_device::device_start()
{
	sun_sc_device_base::device_start();

	m_bus->space(AS_PROGRAM).specific(m_mem);

	save_item(NAME(m_level));
}

void multibus_sun_sc_device::device_reset()
{
	irq_out(false);

	u32 const config = m_config->read();
	m_level = BIT(config, 4, 3);
	if (!m_installed)
	{
		offs_t const base = BIT(config, 0) ? 0x84000 : 0x80000;
		m_bus->space(AS_PROGRAM).install_device(base, base | 0x7ff, *this, &multibus_sun_sc_device::mbus_map);
		m_installed = true;
	}

	sun_sc_device_base::device_reset();
}

void multibus_sun_sc_device::mbus_map(address_map &map)
{
	map(0x000, 0x7ff).m(FUNC(multibus_sun_sc_device::regs_map));

	// no register here, but the board acknowledges: SunOS 2.0 always writes
	// the VME board's vector register at 0x00f
	map(0x006, 0x007).mirror(0x7f0).noprw();
	map(0x00e, 0x00f).mirror(0x7f0).noprw();
}

bool multibus_sun_sc_device::dma_read(offs_t addr, u16 mem_mask, u16 &data)
{
	auto const [d, flags] = m_mem.read_word_flags(addr, mem_mask);
	data = d;
	return !(flags & multibus_device::FLAG_UNMAPPED);
}

bool multibus_sun_sc_device::dma_write(offs_t addr, u16 data, u16 mem_mask)
{
	return !(m_mem.write_word_flags(addr, data, mem_mask) & multibus_device::FLAG_UNMAPPED);
}

void multibus_sun_sc_device::irq_out(bool state)
{
	int_w(m_level, state ? 0 : 1);
}
