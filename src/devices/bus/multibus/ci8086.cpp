// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Chrislin Industries CI-8086 Multibus dynamic RAM boards, 128K and 512K
    bytes, the Multibus memory of the Sun-1 (Sun-1 System Reference Manual
    800-0345, July 1982, sections 2.9 and 6.5).

    A board answers a range of Multibus memory addresses chosen by a jumper
    at peg area B and dip switches SW1 and SW2.  Sun's examples: a 128K
    board with B2-3 and SW1-8 to SW1-5 on at 0x00000-0x1ffff, with SW1-4 to
    SW1-1 on at 0x20000; a third at 0x40000 with SW2-8 to SW2-5.  The 512K
    boards have all sixteen switches on, the first with B2-3 at
    0x00000-0x7ffff, the next with B1-2 at 0x80000.

    Inferred: each switch enables 32K, and the jumper picks the half
    megabyte; here the setting is a base address, in steps of the board's
    size.  Not modelled: parity (two chips a row) and its interrupt.
*/

#include "emu.h"
#include "ci8086.h"

namespace {

INPUT_PORTS_START(multibus_ci8086_128k)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x07, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x00000")
	PORT_CONFSETTING(0x01, "0x20000")
	PORT_CONFSETTING(0x02, "0x40000")
	PORT_CONFSETTING(0x03, "0x60000")
	PORT_CONFSETTING(0x04, "0x80000")
	PORT_CONFSETTING(0x05, "0xa0000")
	PORT_CONFSETTING(0x06, "0xc0000")
	PORT_CONFSETTING(0x07, "0xe0000")
INPUT_PORTS_END

INPUT_PORTS_START(multibus_ci8086_512k)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x00000 (B2-3)")
	PORT_CONFSETTING(0x01, "0x80000 (B1-2)")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_CI8086_128K, multibus_ci8086_128k_device, "multibus_ci8086_128k", "Chrislin CI-8086 128K Memory")
DEFINE_DEVICE_TYPE(MULTIBUS_CI8086_512K, multibus_ci8086_512k_device, "multibus_ci8086_512k", "Chrislin CI-8086 512K Memory")

multibus_ci8086_device::multibus_ci8086_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, u32 size)
	: device_t(mconfig, type, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_config(*this, "CONFIG")
	, m_size(size)
	, m_installed(false)
{
}

multibus_ci8086_128k_device::multibus_ci8086_128k_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: multibus_ci8086_device(mconfig, MULTIBUS_CI8086_128K, tag, owner, clock, 0x20000)
{
}

multibus_ci8086_512k_device::multibus_ci8086_512k_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: multibus_ci8086_device(mconfig, MULTIBUS_CI8086_512K, tag, owner, clock, 0x80000)
{
}

ioport_constructor multibus_ci8086_device::device_input_ports() const
{
	return (m_size == 0x20000) ? INPUT_PORTS_NAME(multibus_ci8086_128k) : INPUT_PORTS_NAME(multibus_ci8086_512k);
}

void multibus_ci8086_device::device_start()
{
	m_ram = std::make_unique<u16[]>(m_size / 2);

	save_pointer(NAME(m_ram), m_size / 2);
}

void multibus_ci8086_device::device_reset()
{
	if (!m_installed)
	{
		offs_t const base = m_config->read() * m_size;
		m_bus->space(AS_PROGRAM).install_ram(base, base + m_size - 1, m_ram.get());
		m_installed = true;
	}
}
