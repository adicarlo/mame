// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Xylogics Multibus controllers: the 450 SMD disk controller (Sun's "xy",
    part 370-1012), the later, faster 451, and the 472 half-inch tape
    controller (Sun's "xt", 370-0502).  This is their bus side; the rest is
    machine/xylogics450.cpp and machine/xylogics472.cpp.

    Each board answers 8 bytes of Multibus I/O space.  Sun sets the disk
    controllers to 0xee40 and 0xee48, both to INT2 and, in a Multibus
    machine, 20-bit addressing; 24-bit is for the VME-Multibus adapter
    (Xylogics 450/451 SMD Controller Board Configuration Procedures,
    813-2002-09, tables 1-3 and 1-6 to 1-9; the INT2 jumper and a Multibus
    setting for the 451 are in table 1-9).  The tape controllers are at
    0xee60 and 0xee68, level 3 (SunOS 4.0.3 Sun-2 GENERIC).  All leave
    Xylogics set to INT5 (450 User's Manual 166-017-001E, 472 User's Manual
    166-018-001G p.67).

    The registers have the manuals' numbering on the bus.  A Sun CPU puts
    the even byte of a word on D15-D8, the odd byte to the Multibus, so its
    programs see each pair swapped, as they do through the VME adapter: the
    high bytes of the relocation and address come first, the CSR is at +5.

    The 451 differs from the 450 in how fast a drive it can take, 2.4 MB/s
    against 1.8 (813-2002-09 ch. 1); neither limit is modelled.

    Inferred: bytes 6 and 7 of the window, where the manuals give no
    register, don't answer; the 451 reports the 450's controller type.  Not
    modelled: the slave's own errors (a DVMA page fault on the CPU board
    withholds XACK, which only an unmapped address does here).
*/

#include "emu.h"
#include "xylogics.h"

namespace {

INPUT_PORTS_START(multibus_xylogics)
	PORT_START("CONFIG")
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

INPUT_PORTS_START(multibus_xylogics450)
	PORT_INCLUDE(multibus_xylogics)
	PORT_MODIFY("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0xee40 (xyc0)")
	PORT_CONFSETTING(0x01, "0xee48 (xyc1)")
INPUT_PORTS_END

INPUT_PORTS_START(multibus_xylogics472)
	PORT_INCLUDE(multibus_xylogics)
	PORT_MODIFY("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0xee60 (xtc0)")
	PORT_CONFSETTING(0x01, "0xee68 (xtc1)")
	PORT_CONFNAME(0x70, 0x30, "Interrupt")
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
DEFINE_DEVICE_TYPE(MULTIBUS_XYLOGICS451, multibus_xylogics451_device, "multibus_xylogics451", "Xylogics 451 SMD Disk Controller")
DEFINE_DEVICE_TYPE(MULTIBUS_XYLOGICS472, multibus_xylogics472_device, "multibus_xylogics472", "Xylogics 472 Tape Controller")

template <class Controller>
multibus_xylogics_device_base<Controller>::multibus_xylogics_device_base(
		machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock,
		offs_t base)
	: Controller(mconfig, type, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_config(*this, "CONFIG")
	, m_base(base)
	, m_installed(false)
	, m_level(0)
{
	this->m_addr24 = false;
}

multibus_xylogics450_device::multibus_xylogics450_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock)
	: multibus_xylogics_device_base(mconfig, type, tag, owner, clock, 0xee40)
{
}

multibus_xylogics450_device::multibus_xylogics450_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: multibus_xylogics450_device(mconfig, MULTIBUS_XYLOGICS450, tag, owner, clock)
{
}

multibus_xylogics451_device::multibus_xylogics451_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: multibus_xylogics450_device(mconfig, MULTIBUS_XYLOGICS451, tag, owner, clock)
{
}

multibus_xylogics472_device::multibus_xylogics472_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: multibus_xylogics_device_base(mconfig, MULTIBUS_XYLOGICS472, tag, owner, clock, 0xee60)
{
}

ioport_constructor multibus_xylogics450_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_xylogics450);
}

ioport_constructor multibus_xylogics472_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_xylogics472);
}

template <class Controller>
void multibus_xylogics_device_base<Controller>::device_start()
{
	Controller::device_start();

	m_bus->space(AS_PROGRAM).specific(m_mem);

	this->save_item(NAME(m_level));
}

template <class Controller>
void multibus_xylogics_device_base<Controller>::device_reset()
{
	// drop the request before the interrupt jumper is read again
	Controller::device_reset();

	u32 const config = m_config->read();
	this->m_addr24 = BIT(config, 1);
	m_level = BIT(config, 4, 3);
	if (!m_installed)
	{
		offs_t const base = m_base + (BIT(config, 0) ? 8 : 0);
		m_bus->space(AS_IO).install_device(base, base | 7, *this, &multibus_xylogics_device_base::io_map);
		m_installed = true;
	}
}

template <class Controller>
void multibus_xylogics_device_base<Controller>::io_map(address_map &map)
{
	map(0x0, 0x5).rw(FUNC(multibus_xylogics_device_base::reg_r), FUNC(multibus_xylogics_device_base::reg_w));
}

template <class Controller>
bool multibus_xylogics_device_base<Controller>::dma_read(u32 a, u16 &data, u16 mem_mask)
{
	auto const [d, flags] = m_mem.read_word_flags(a, mem_mask);
	data = d;
	return !(flags & multibus_device::FLAG_UNMAPPED);
}

template <class Controller>
bool multibus_xylogics_device_base<Controller>::dma_write(u32 a, u16 data, u16 mem_mask)
{
	return !(m_mem.write_word_flags(a, data, mem_mask) & multibus_device::FLAG_UNMAPPED);
}

template <class Controller>
void multibus_xylogics_device_base<Controller>::irq_out(bool state)
{
	int_w(m_level, state ? 0 : 1);
}
