// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun 1/4-inch tape interface, 1982: an 8-byte Multibus I/O port onto the
    QIC-02 cable of an Archive streaming cartridge drive.  Sun-1 and Sun-2
    (UniSoft and SunOS "ar").

    No manual or schematic of the board survives.  Sources: the register
    headers, ar.h 1.3 (UniSoft, J. Gilmore, "the preliminary PC board
    registers 2Nov82") and arreg.h 4.3 (SunOS 1.0, 83/08/16); the UniSoft
    1.3 driver, ar.o, for how they're used.

    The registers are on the odd bytes as the 68000 sees them, the even
    bytes unused; on the Multibus, D7-D0 of the even addresses:

    +1  data: a write drives HB7-0, a read samples them
    +3  write control, reads back as written: 80 interrupt on the READY
        edge, 40 interrupt on EXCEPTION, 20 catch the READY edge, 10 burst,
        08 XFER, 04 RESET, 02 REQUEST, 01 ONLINE
    +5  read control: 80 Multibus memory parity check (the one bit written
        here), 20 interrupt, 10 the READY edge caught, 08 ACK, 04 EXCEPTION,
        02 DIRC, 01 READY
    +7  unwedge: a write pretends the last burst byte was acknowledged

    In burst mode the board runs XFER and ACK itself for each access to the
    data register, holding the CPU until the drive acknowledges; the control
    register is locked until the last byte is (arreg.h).  The driver moves a
    512-byte block with burst on and 512 back-to-back byte moves, and turns
    burst off right after the last.

    Taken from the UniSoft driver, where the headers are silent:
    - The interrupt is READY edge and its enable, or EXCEPTION and its
      enable: arintr takes the board's interrupt bit as the cause, and acks
      a READY interrupt by clearing CATCHREADY and setting it again.
    - Clearing CATCHREADY clears the caught edge.
    - The board is at I/O 0x200 (sun1.h ARTCMD_V), a second at 0x208, and
      interrupts at level 3 (the UniSoft kernel's vector 27).

    Not modelled: the CPU stall itself, as the drive here answers at once,
    so the interlock and unwedge never matter; Multibus memory parity.
*/

#include "emu.h"
#include "sun_ar.h"

#include "bus/qic02/archive.h"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

namespace {

enum wctrl_mask : u8
{
	WC_ONLINE   = 0x01,
	WC_REQUEST  = 0x02,
	WC_RESET    = 0x04,
	WC_XFER     = 0x08,
	WC_BURST    = 0x10,
	WC_CATCH    = 0x20,
	WC_EXCIE    = 0x40,
	WC_RDYIE    = 0x80,
};

enum rctrl_mask : u8
{
	RC_READY    = 0x01,
	RC_DIRC     = 0x02,
	RC_EXC      = 0x04,
	RC_ACK      = 0x08,
	RC_EDGE     = 0x10,
	RC_INTR     = 0x20,
	RC_PARITY   = 0x80,
};

INPUT_PORTS_START(multibus_sun_ar)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x200 (ar0)")
	PORT_CONFSETTING(0x01, "0x208 (ar1)")
	PORT_CONFNAME(0xf0, 0x30, "Interrupt")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x10, "INT1")
	PORT_CONFSETTING(0x20, "INT2")
	PORT_CONFSETTING(0x30, "INT3")
	PORT_CONFSETTING(0x40, "INT4")
	PORT_CONFSETTING(0x50, "INT5")
	PORT_CONFSETTING(0x60, "INT6")
	PORT_CONFSETTING(0x70, "INT7")
	PORT_CONFSETTING(0x80, DEF_STR(None))
INPUT_PORTS_END

void qic02_drives(device_slot_interface &device)
{
	device.option_add("archive", QIC02_ARCHIVE);
}

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_SUN_AR, multibus_sun_ar_device, "multibus_sun_ar", "Sun 1/4-inch tape interface")

multibus_sun_ar_device::multibus_sun_ar_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_SUN_AR, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_qic(*this, "qic")
	, m_config(*this, "CONFIG")
	, m_installed(false)
	, m_level(8)
{
}

ioport_constructor multibus_sun_ar_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_sun_ar);
}

void multibus_sun_ar_device::device_add_mconfig(machine_config &config)
{
	QIC02_CONNECTOR(config, m_qic, qic02_drives, "archive");
	m_qic->ack().set(FUNC(multibus_sun_ar_device::ack_w));
	m_qic->rdy().set(FUNC(multibus_sun_ar_device::rdy_w));
	m_qic->exc().set(FUNC(multibus_sun_ar_device::exc_w));
	m_qic->dir().set(FUNC(multibus_sun_ar_device::dir_w));
}

void multibus_sun_ar_device::device_start()
{
	m_wctrl = 0;
	m_parity = false;
	m_edge = false;
	m_ack = m_rdy = m_exc = m_dir = false;

	save_item(NAME(m_level));
	save_item(NAME(m_wctrl));
	save_item(NAME(m_parity));
	save_item(NAME(m_edge));
	save_item(NAME(m_ack));
	save_item(NAME(m_rdy));
	save_item(NAME(m_exc));
	save_item(NAME(m_dir));
}

void multibus_sun_ar_device::device_reset()
{
	if (m_level < 8)
		int_w(m_level, 1);

	u32 const config = m_config->read();
	m_level = std::min<u8>(BIT(config, 4, 4), 8);
	if (!m_installed)
	{
		offs_t const base = BIT(config, 0) ? 0x208 : 0x200;
		m_bus->space(AS_IO).install_device(base, base | 7, *this, &multibus_sun_ar_device::io_map);
		m_installed = true;
	}

	// Multibus INIT clears the control register [inf]
	wctrl_w(0);
	m_parity = false;
}

void multibus_sun_ar_device::io_map(address_map &map)
{
	// the CPU's odd bytes are the Multibus even bytes, D7-D0
	map(0x0, 0x7).lr8(NAME([] () { return u8(0xff); })).nopw();
	map(0x0, 0x0).rw(FUNC(multibus_sun_ar_device::data_r), FUNC(multibus_sun_ar_device::data_w));
	map(0x2, 0x2).rw(FUNC(multibus_sun_ar_device::wctrl_r), FUNC(multibus_sun_ar_device::wctrl_w));
	map(0x4, 0x4).rw(FUNC(multibus_sun_ar_device::rctrl_r), FUNC(multibus_sun_ar_device::rctrl_w));
}

u8 multibus_sun_ar_device::data_r()
{
	u8 const data = m_qic->data_r();
	if (!machine().side_effects_disabled() && (m_wctrl & WC_BURST))
		handshake();
	return data;
}

void multibus_sun_ar_device::data_w(u8 data)
{
	m_qic->data_w(data);
	if (m_wctrl & WC_BURST)
		handshake();
}

void multibus_sun_ar_device::handshake()
{
	// XFER, which the drive acknowledges, then XFER off; a drive that
	// doesn't would hold the CPU until unwedged
	m_qic->xfr_w(0);
	m_qic->xfr_w(1);
}

u8 multibus_sun_ar_device::wctrl_r()
{
	return m_wctrl;
}

void multibus_sun_ar_device::wctrl_w(u8 data)
{
	u8 const changed = m_wctrl ^ data;
	m_wctrl = data;
	LOG("wctrl 0x%02x (%s)\n", data, machine().describe_context());

	if (changed & WC_CATCH)
		m_edge = false;

	// the cable is active low
	if (changed & WC_RESET)
		m_qic->rst_w(BIT(data, 2) ? 0 : 1);
	if (changed & WC_ONLINE)
		m_qic->onl_w(BIT(data, 0) ? 0 : 1);
	if (changed & WC_XFER)
		m_qic->xfr_w(BIT(data, 3) ? 0 : 1);
	if (changed & WC_REQUEST)
		m_qic->req_w(BIT(data, 1) ? 0 : 1);

	update_irq();
}

u8 multibus_sun_ar_device::rctrl_r()
{
	bool const intr = ((m_wctrl & WC_RDYIE) && m_edge) || ((m_wctrl & WC_EXCIE) && m_exc);

	return (m_parity ? RC_PARITY : 0)
			| (intr ? RC_INTR : 0)
			| (m_edge ? RC_EDGE : 0)
			| (m_ack ? RC_ACK : 0)
			| (m_exc ? RC_EXC : 0)
			| (m_dir ? RC_DIRC : 0)
			| (m_rdy ? RC_READY : 0);
}

void multibus_sun_ar_device::rctrl_w(u8 data)
{
	m_parity = BIT(data, 7);
}

void multibus_sun_ar_device::ack_w(int state)
{
	m_ack = !state;
}

void multibus_sun_ar_device::rdy_w(int state)
{
	bool const rdy = !state;
	if (rdy && !m_rdy && (m_wctrl & WC_CATCH))
		m_edge = true;
	m_rdy = rdy;
	update_irq();
}

void multibus_sun_ar_device::exc_w(int state)
{
	m_exc = !state;
	update_irq();
}

void multibus_sun_ar_device::dir_w(int state)
{
	m_dir = !state;
}

void multibus_sun_ar_device::update_irq()
{
	if (m_level < 8)
		int_w(m_level, (rctrl_r() & RC_INTR) ? 0 : 1);
}
