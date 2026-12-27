// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
 * Central Data Corporation Multibus Octal Serial Interface (Sun 800-0418).
 *
 * Sources:
 *  - Central Data, Multibus Octal Serial Interface Manual (March 1983),
 *    with schematics A1112 and A1113 and the Signetics 2651 data sheet
 *
 * Eight 2651 USARTs on 32 I/O ports.  A5-A15 are compared with a DIP
 * switch (A8-A15 only with the EXTENDED I/O plug), A4-A2 select the USART
 * and A1-A0 its register: data, status/SYN, mode, command.  The board has
 * only D7-D0 and takes the byte from there whatever the address.  All eight
 * BRCLK inputs share a 5.0688 MHz oscillator; TxC and RxC are unconnected.
 *
 * The TxRDY outputs are wire-ORed onto a TINT bus and the RxRDY outputs onto
 * an RINT bus; plugs enable each and a third picks the Multibus INT line.
 * There is no interrupt status or vector register: drivers poll the eight
 * status registers.  TxEMT/DSCHG is unconnected.
 *
 * Each port has TxD, RxD, DTR, RTS, CTS and DSR.  DCD is grounded (carrier
 * always on).  A strap per port takes CTS from the connector (EXT) or from
 * the USART's own RTS (INT).
 *
 * A March 1983 notice says production boards carry 2661s; the manual's
 * baud rate table is the 2651's, used here.
 *
 * Sun configures it at I/O 0x520: SunOS "oct" (priority 4), UniSoft
 * "Central Data Octal Serial Interface" (/dev/ttym0-7, interrupt level 2).
 */

#include "emu.h"
#include "cdoctal.h"

namespace {

INPUT_PORTS_START(multibus_cdoctal)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x520")
	PORT_CONFSETTING(0x01, "0x540")
	PORT_CONFNAME(0x06, 0x06, "Interrupts")
	PORT_CONFSETTING(0x00, DEF_STR(None))
	PORT_CONFSETTING(0x02, "Transmit only")
	PORT_CONFSETTING(0x04, "Receive only")
	PORT_CONFSETTING(0x06, "Transmit and receive")
	PORT_CONFNAME(0xf0, 0x20, "Interrupt line")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x10, "INT1")
	PORT_CONFSETTING(0x20, "INT2")
	PORT_CONFSETTING(0x30, "INT3")
	PORT_CONFSETTING(0x40, "INT4")
	PORT_CONFSETTING(0x50, "INT5")
	PORT_CONFSETTING(0x60, "INT6")
	PORT_CONFSETTING(0x70, "INT7")
	PORT_CONFSETTING(0x80, DEF_STR(None))

	PORT_START("CTS")
	PORT_CONFNAME(0x01, 0x00, "Port 0 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x01, "EXT (connector)")
	PORT_CONFNAME(0x02, 0x00, "Port 1 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x02, "EXT (connector)")
	PORT_CONFNAME(0x04, 0x00, "Port 2 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x04, "EXT (connector)")
	PORT_CONFNAME(0x08, 0x00, "Port 3 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x08, "EXT (connector)")
	PORT_CONFNAME(0x10, 0x00, "Port 4 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x10, "EXT (connector)")
	PORT_CONFNAME(0x20, 0x00, "Port 5 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x20, "EXT (connector)")
	PORT_CONFNAME(0x40, 0x00, "Port 6 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x40, "EXT (connector)")
	PORT_CONFNAME(0x80, 0x00, "Port 7 CTS")
	PORT_CONFSETTING(0x00, "INT (own RTS)")
	PORT_CONFSETTING(0x80, "EXT (connector)")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_CDOCTAL, multibus_cdoctal_device, "multibus_cdoctal", "Central Data Multibus Octal Serial Interface")

multibus_cdoctal_device::multibus_cdoctal_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_CDOCTAL, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_usart(*this, "usart%u", 0U)
	, m_port(*this, "port%u", 0U)
	, m_config(*this, "CONFIG")
	, m_cts_strap(*this, "CTS")
	, m_installed(false)
	, m_level(8)
	, m_tint(false)
	, m_rint(false)
	, m_txrdy(0)
	, m_rxrdy(0)
	, m_cts_ext(0xff)
{
}

ioport_constructor multibus_cdoctal_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_cdoctal);
}

void multibus_cdoctal_device::device_add_mconfig(machine_config &config)
{
	auto add = [&] <unsigned N> ()
	{
		SCN2651(config, m_usart[N], 5.0688_MHz_XTAL);
		m_usart[N]->txd_handler().set(m_port[N], FUNC(rs232_port_device::write_txd));
		m_usart[N]->dtr_handler().set(m_port[N], FUNC(rs232_port_device::write_dtr));
		m_usart[N]->rts_handler().set(FUNC(multibus_cdoctal_device::rts_w<N>));
		m_usart[N]->txrdy_handler().set(FUNC(multibus_cdoctal_device::txrdy_w<N>));
		m_usart[N]->rxrdy_handler().set(FUNC(multibus_cdoctal_device::rxrdy_w<N>));

		RS232_PORT(config, m_port[N], default_rs232_devices, nullptr);
		m_port[N]->rxd_handler().set(m_usart[N], FUNC(scn2651_device::rxd_w));
		m_port[N]->dsr_handler().set(m_usart[N], FUNC(scn2651_device::dsr_w));
		m_port[N]->cts_handler().set(FUNC(multibus_cdoctal_device::cts_w<N>));
	};
	add.template operator()<0>();
	add.template operator()<1>();
	add.template operator()<2>();
	add.template operator()<3>();
	add.template operator()<4>();
	add.template operator()<5>();
	add.template operator()<6>();
	add.template operator()<7>();
}

void multibus_cdoctal_device::device_start()
{
	save_item(NAME(m_level));
	save_item(NAME(m_tint));
	save_item(NAME(m_rint));
	save_item(NAME(m_txrdy));
	save_item(NAME(m_rxrdy));
	save_item(NAME(m_cts_ext));
}

void multibus_cdoctal_device::device_reset()
{
	if (m_level < 8)
		int_w(m_level, 1);

	u32 const config = m_config->read();
	m_tint = BIT(config, 1);
	m_rint = BIT(config, 2);
	m_level = std::min<u8>(BIT(config, 4, 4), 8);
	if (!m_installed)
	{
		offs_t const base = BIT(config, 0) ? 0x540 : 0x520;
		m_bus->space(AS_IO).install_readwrite_handler(base, base | 0x1f,
				emu::rw_delegate(*this, FUNC(multibus_cdoctal_device::io_r)),
				emu::rw_delegate(*this, FUNC(multibus_cdoctal_device::io_w)));
		m_installed = true;
	}

	// the DCD inputs are grounded
	for (auto &usart : m_usart)
		usart->dcd_w(0);

	update_irq();
}

// The board drives and takes D7-D0 alone, for even and odd addresses
// alike; a byte at an odd address arrives in the high half here.
u16 multibus_cdoctal_device::io_r(offs_t offset, u16 mem_mask)
{
	bool const odd = !ACCESSING_BITS_0_7;
	unsigned const reg = (offset << 1 | odd) & 0x1f;
	u8 const data = machine().side_effects_disabled() ? 0 : m_usart[reg >> 2]->read(reg & 3);
	return odd ? (data << 8 | 0xff) : (0xff00 | data);
}

void multibus_cdoctal_device::io_w(offs_t offset, u16 data, u16 mem_mask)
{
	bool const odd = !ACCESSING_BITS_0_7;
	unsigned const reg = (offset << 1 | odd) & 0x1f;
	m_usart[reg >> 2]->write(reg & 3, odd ? (data >> 8) : data);
}

template <unsigned N> void multibus_cdoctal_device::txrdy_w(int state)
{
	m_txrdy = (m_txrdy & ~(1U << N)) | (state ? 1U << N : 0);
	update_irq();
}

template <unsigned N> void multibus_cdoctal_device::rxrdy_w(int state)
{
	m_rxrdy = (m_rxrdy & ~(1U << N)) | (state ? 1U << N : 0);
	update_irq();
}

// RTS goes to the connector, and with the INT strap to the USART's own CTS
template <unsigned N> void multibus_cdoctal_device::rts_w(int state)
{
	m_port[N]->write_rts(state);
	if (!BIT(m_cts_strap->read(), N))
		m_usart[N]->cts_w(state);
}

template <unsigned N> void multibus_cdoctal_device::cts_w(int state)
{
	m_cts_ext = (m_cts_ext & ~(1U << N)) | (state ? 1U << N : 0);
	if (BIT(m_cts_strap->read(), N))
		m_usart[N]->cts_w(state);
}

void multibus_cdoctal_device::update_irq()
{
	if (m_level < 8)
		int_w(m_level, ((m_tint && m_txrdy) || (m_rint && m_rxrdy)) ? 0 : 1);
}
