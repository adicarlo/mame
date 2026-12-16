// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Xylogics 450 SMD disk controller, the Multibus board: Sun's "xy", part
    370-1012, in the Sun-2/120 and 2/170.  The registers and commands are
    machine/xylogics450.cpp.

    The board answers 8 bytes of Multibus I/O space.  Sun sets the first
    board to 0xee40, the second to 0xee48, both to INT2 and, in a Multibus
    machine, 20-bit addressing; 24-bit is for the VME-Multibus adapter
    (Xylogics 450/451 SMD Controller Board Configuration Procedures,
    813-2002-09, tables 1-3 and 1-6 to 1-9; the INT2 jumper is in the 451's
    table 1-9).  The 450 leaves Xylogics set to INT5 (450 User's Manual
    166-017-001E).

    The registers have the manual's numbering on the bus.  A Sun CPU puts
    the even byte of a word on D15-D8, the odd byte to the Multibus, so its
    programs see each pair swapped, as they do through the VME adapter.

    Inferred: bytes 6 and 7 of the window, where the manual gives no
    register, don't answer.  Not modelled: the slave's own errors (a DVMA
    page fault on the CPU board withholds XACK, which only an unmapped
    address does here).
*/

#include "emu.h"
#include "xylogics450.h"

namespace {

INPUT_PORTS_START(multibus_xylogics450)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0xee40 (xyc0)")
	PORT_CONFSETTING(0x01, "0xee48 (xyc1)")
	PORT_CONFNAME(0x02, 0x00, "Addressing")
	PORT_CONFSETTING(0x00, "20-bit")
	PORT_CONFSETTING(0x02, "24-bit")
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

DEFINE_DEVICE_TYPE(MULTIBUS_XYLOGICS450, multibus_xylogics450_device, "multibus_xylogics450", "Xylogics 450 SMD Disk Controller")

multibus_xylogics450_device::multibus_xylogics450_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: xylogics450_device_base(mconfig, MULTIBUS_XYLOGICS450, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_config(*this, "CONFIG")
	, m_installed(false)
	, m_level(2)
{
	m_addr24 = false;
}

ioport_constructor multibus_xylogics450_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_xylogics450);
}

void multibus_xylogics450_device::device_start()
{
	xylogics450_device_base::device_start();

	m_bus->space(AS_PROGRAM).specific(m_mem);

	save_item(NAME(m_level));
}

void multibus_xylogics450_device::device_reset()
{
	// drop the request before the interrupt jumper is read again
	xylogics450_device_base::device_reset();

	u32 const config = m_config->read();
	m_addr24 = BIT(config, 1);
	m_level = BIT(config, 4, 3);
	if (!m_installed)
	{
		offs_t const base = BIT(config, 0) ? 0xee48 : 0xee40;
		m_bus->space(AS_IO).install_device(base, base | 7, *this, &multibus_xylogics450_device::io_map);
		m_installed = true;
	}
}

void multibus_xylogics450_device::io_map(address_map &map)
{
	map(0x0, 0x5).rw(FUNC(multibus_xylogics450_device::reg_r), FUNC(multibus_xylogics450_device::reg_w));
}

bool multibus_xylogics450_device::dma_read(u32 a, u16 &data, u16 mem_mask)
{
	auto const [d, flags] = m_mem.read_word_flags(a, mem_mask);
	data = d;
	return !(flags & multibus_device::FLAG_UNMAPPED);
}

bool multibus_xylogics450_device::dma_write(u32 a, u16 data, u16 mem_mask)
{
	return !(m_mem.write_word_flags(a, data, mem_mask) & multibus_device::FLAG_UNMAPPED);
}

void multibus_xylogics450_device::irq_out(bool state)
{
	int_w(m_level, state ? 0 : 1);
}
