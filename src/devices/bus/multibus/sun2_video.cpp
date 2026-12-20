// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun-2 video board (501-1003, 501-1052) for the 2/120 and 2/170: the
    monochrome frame buffer, and a Z8530 for the keyboard (channel A) and
    mouse (channel B).  From the Sun-2/120 Video Board Engineering Manual,
    800-1187-01.

    The board sits in a Multibus slot but has no registers on the Multibus.
    The CPU reaches it over P2, the private bus to the memory boards, so it
    only works in a slot with P2 wired to the CPU's.  From the Multibus (P1)
    it takes power and INIT-, and it drives two interrupt lines, set by
    jumpers J1903 and J1904 (4.3).

    P2 addresses (figure 2-1), in the eighth megabyte:
      700000-71ffff  frame buffer
      780000-7807ff  Z8530, on the high byte: B control, B data, A control,
                     A data.  The low byte reads the control register's, so
                     that it has good parity (2.3).
      781800-781fff  video control register

    INIT- clears the control register and resets the Z8530 (appendix B, PAL
    M1619, as modified 9-29-84).

    Inferred: the interrupt jumpers, INT4 for the video and INT6 for the
    Z8530, from the levels the software expects; the Z8530's clock, taken to
    be the same as on the CPU board.  A read of an address with nothing at
    it, between the ones above, is left to the CPU board, which returns
    ones.
*/

#include "emu.h"
#include "sun2_video.h"

#include "bus/sunkbd/sunkbd.h"
#include "bus/sunmouse/sunmouse.h"

DEFINE_DEVICE_TYPE(MULTIBUS_SUN2_VIDEO, multibus_sun2_video_device, "multibus_sun2_video", "Sun-2 Video Board")

multibus_sun2_video_device::multibus_sun2_video_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_SUN2_VIDEO, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_bw2(*this, "bw2")
	, m_scc(*this, "scc")
{
}

void multibus_sun2_video_device::device_add_mconfig(machine_config &config)
{
	SUN2_BW2(config, m_bw2, 100_MHz_XTAL);
	m_bw2->irq_cb().set([this] (int state) { int_w<4>(state ? 0 : 1); });

	SCC8530(config, m_scc, 4.9152_MHz_XTAL);
	m_scc->out_int_callback().set([this] (int state) { int_w<6>(state ? 0 : 1); });
	m_scc->out_txda_callback().set("keyboard", FUNC(sun_keyboard_port_device::write_txd));
	m_scc->out_txdb_callback().set("mouseport", FUNC(sun_mouse_port_device::write_txd));

	SUNKBD_PORT(config, "keyboard", default_sun_keyboard_devices, "type2hle").rxd_handler().set(m_scc, FUNC(z80scc_device::rxa_w));
	SUNMOUSE_PORT(config, "mouseport", default_sun_mouse_devices, "hle1200").rxd_handler().set(m_scc, FUNC(z80scc_device::rxb_w));
}

void multibus_sun2_video_device::device_start()
{
}

void multibus_sun2_video_device::device_reset()
{
	// CTS- and DCD- of both channels are grounded on the board (sheet 19,
	// U1902), so they read as asserted
	m_scc->ctsa_w(0);
	m_scc->dcda_w(0);
	m_scc->ctsb_w(0);
	m_scc->dcdb_w(0);
}

void multibus_sun2_video_device::init()
{
	m_bw2->init();
	m_scc->reset();
}

void multibus_sun2_video_device::p2_install(address_space &space)
{
	space.install_ram(0x700000, 0x71ffff, m_bw2->vram());
	space.install_readwrite_handler(0x780000, 0x780007, 0, 0x0007f8, 0,
			read16sm_delegate(*this, FUNC(multibus_sun2_video_device::scc_r)),
			write16s_delegate(*this, FUNC(multibus_sun2_video_device::scc_w)));
	space.install_readwrite_handler(0x781800, 0x781801, 0, 0x0007fe, 0,
			read16smo_delegate(*m_bw2, FUNC(sun2_bw2_device::ctrl_r)),
			write16s_delegate(*m_bw2, FUNC(sun2_bw2_device::ctrl_w)));
}

u16 multibus_sun2_video_device::scc_r(offs_t offset)
{
	u8 const low = m_bw2->ctrl_r() & 0xff;
	if (machine().side_effects_disabled())
		return 0xff00 | low;

	u8 data;
	if (BIT(offset, 1))
		data = BIT(offset, 0) ? m_scc->da_r(0) : m_scc->ca_r(0);
	else
		data = BIT(offset, 0) ? m_scc->db_r(0) : m_scc->cb_r(0);
	return (data << 8) | low;
}

void multibus_sun2_video_device::scc_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (!ACCESSING_BITS_8_15)
		return;

	if (BIT(offset, 1))
	{
		if (BIT(offset, 0))
			m_scc->da_w(0, data >> 8);
		else
			m_scc->ca_w(0, data >> 8);
	}
	else
	{
		if (BIT(offset, 0))
			m_scc->db_w(0, data >> 8);
		else
			m_scc->cb_w(0, data >> 8);
	}
}
