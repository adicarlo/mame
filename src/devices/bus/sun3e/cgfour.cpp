// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-3/E color frame buffer (3E480, 501-8029): a cg4 "Type B" with no P4
 * register.  1152x900 at 66 Hz: 8 bits per pixel through a Brooktree Bt458,
 * plus a 1-bit overlay plane and a 1-bit overlay enable plane.
 *
 * Layout, from the 3/E boot PROM's MMU table (Rev 2.30, 0xcf94-0xd0a0)
 * and NetBSD's sun3 cg4reg.h (CG4B_OFF_*):
 *
 *   ff200000  Bt458 address, color, control, overlay color registers,
 *             one per longword in the top byte
 *   ff400000  overlay plane, 128 KB (the FEH's J100 base "FF400000"; the
 *             SunOS csr of both bwtwo1 and cgfour0)
 *   ff600000  enable plane, 128 KB
 *   ff800000  color plane, 1 MB, one byte per pixel
 *
 * Overlay wiring, inferred from the PROM: it fills the enable plane with
 * ones, draws its console in the overlay plane, and loads overlay colors 1
 * white and 3 black (0x59b2).  For black text on white the enable plane
 * drives the Bt458's OL0 input and the overlay plane OL1.  Enable clear
 * and overlay clear shows the color plane.
 *
 * The vertical retrace goes out on the private bus as the video interrupt.
 * J100 base address jumpers (only FF400000 is documented) and the J700
 * clock enable are not modelled.
 *
 * The Sun-3/60's color board on its P4 connector is the same frame buffer
 * at the same addresses, with two differences (NetBSD sun3 p4reg.h, fb.c,
 * cg4.c):
 *
 *   ff300000  P4 register, one longword.  The top byte identifies the
 *             board and cannot be written: 0x41, 8-bit color with overlay,
 *             1152x900.  The low byte is control and status: 0x20 video
 *             enable, 0x10 sync, 0x08 in vertical retrace, 0x04 interrupt
 *             pending (write 1 to clear), 0x02 interrupt enable.
 *   ff200000  the Bt458 takes a longword as four bytes in turn, most
 *             significant first, so one write loads four color map bytes
 *             ("Sun3/60 wants 32-bit access, packed", cg4.c).
 *
 * Inferred for the P4 board: the screen is blank while video enable is
 * clear, and the retrace interrupt reaches the CPU only when enabled here.
 * The 3/60's own monochrome frame buffer keeps working beside it.
 */

#include "emu.h"
#include "cgfour.h"

#include "video/bt45x.h"

#include "screen.h"

#include "endianness.h"

namespace {

class sun3e_cgfour_device : public device_t, public device_sun3e_pbus_card_interface
{
public:
	sun3e_cgfour_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: sun3e_cgfour_device(mconfig, SUN3E_CGFOUR, tag, owner, clock, false)
	{
	}

protected:
	sun3e_cgfour_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, bool p4)
		: device_t(mconfig, type, tag, owner, clock)
		, device_sun3e_pbus_card_interface(mconfig, *this)
		, m_ramdac(*this, "ramdac")
		, m_screen(*this, "screen")
		, m_p4(p4)
		, m_p4_ctrl(0)
		, m_p4_int(false)
	{
	}

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD
	{
		BT458(config, m_ramdac);

		screen_device &screen(SCREEN(config, "screen"));
		screen.set_screen_update(FUNC(sun3e_cgfour_device::screen_update));
		screen.set_size(1152, 900);
		screen.set_visarea_full();
		screen.set_refresh_hz(66);
		screen.screen_vblank().set(FUNC(sun3e_cgfour_device::vblank_w));
	}

	virtual void device_reset() override ATTR_COLD
	{
		m_p4_ctrl = 0;
		m_p4_int = false;
	}

	virtual void device_start() override ATTR_COLD
	{
		m_overlay = make_unique_clear<u32[]>(PLANE_WORDS);
		m_enable = make_unique_clear<u32[]>(PLANE_WORDS);
		m_pixels = make_unique_clear<u32[]>(PIXEL_WORDS);
		save_pointer(NAME(m_overlay), PLANE_WORDS);
		save_pointer(NAME(m_enable), PLANE_WORDS);
		save_pointer(NAME(m_pixels), PIXEL_WORDS);

		save_item(NAME(m_p4_ctrl));
		save_item(NAME(m_p4_int));

		address_space &space = slot().space();
		if (m_p4)
		{
			space.install_readwrite_handler(0xff200000, 0xff20000f, emu::rw_delegate(*this, FUNC(sun3e_cgfour_device::dac_packed_r)), emu::rw_delegate(*this, FUNC(sun3e_cgfour_device::dac_packed_w)));
			space.install_readwrite_handler(0xff300000, 0xff300003, emu::rw_delegate(*this, FUNC(sun3e_cgfour_device::p4_r)), emu::rw_delegate(*this, FUNC(sun3e_cgfour_device::p4_w)));
		}
		else
			space.install_device(0xff200000, 0xff20000f, *this, &sun3e_cgfour_device::dac_map);
		space.install_ram(0xff400000, 0xff400000 + PLANE_WORDS * 4 - 1, m_overlay.get());
		space.install_ram(0xff600000, 0xff600000 + PLANE_WORDS * 4 - 1, m_enable.get());
		space.install_ram(0xff800000, 0xff800000 + PIXEL_WORDS * 4 - 1, m_pixels.get());
	}

private:
	static constexpr unsigned PLANE_WORDS = 0x20000 / 4;
	static constexpr unsigned PIXEL_WORDS = 0x100000 / 4;

	void dac_map(address_map &map)
	{
		map(0x0, 0xf).m(m_ramdac, FUNC(bt458_device::map)).umask32(0xff000000);
	}

	// P4 board: each byte of the access that is enabled is one access to the
	// Bt458, in bus order
	u32 dac_packed_r(address_space &space, offs_t offset, u32 mem_mask)
	{
		u32 data = 0;
		for (int shift = 24; shift >= 0; shift -= 8)
		{
			if (!BIT(mem_mask, shift, 8))
				continue;
			u8 byte = 0;
			switch (offset)
			{
			case 0: byte = m_ramdac->address_r(); break;
			case 1: byte = m_ramdac->palette_r(space); break;
			case 2: byte = m_ramdac->register_r(space); break;
			case 3: byte = m_ramdac->overlay_r(space); break;
			}
			data |= u32(byte) << shift;
		}
		return data;
	}

	void dac_packed_w(offs_t offset, u32 data, u32 mem_mask)
	{
		for (int shift = 24; shift >= 0; shift -= 8)
		{
			if (!BIT(mem_mask, shift, 8))
				continue;
			u8 const byte = data >> shift;
			switch (offset)
			{
			case 0: m_ramdac->address_w(byte); break;
			case 1: m_ramdac->palette_w(byte); break;
			case 2: m_ramdac->register_w(byte); break;
			case 3: m_ramdac->overlay_w(byte); break;
			}
		}
	}

	u32 p4_r()
	{
		return (u32(P4_ID) << 24) | m_p4_ctrl | (m_screen->vblank() ? P4_VTRACE : 0) | (m_p4_int ? P4_INT : 0);
	}

	void p4_w(offs_t offset, u32 data, u32 mem_mask)
	{
		if (!ACCESSING_BITS_0_7)
			return;
		m_p4_ctrl = data & P4_WRITABLE;
		if (data & P4_INT)
			m_p4_int = false;
		update_vint();
	}

	void update_vint()
	{
		slot().vint_w(m_p4_int && (m_p4_ctrl & P4_INTEN));
	}

	void vblank_w(int state)
	{
		if (!m_p4)
			return slot().vint_w(state);
		if (state)
			m_p4_int = true;
		update_vint();
	}

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
	{
		if (m_p4 && !(m_p4_ctrl & P4_VIDEO))
		{
			bitmap.fill(rgb_t::black(), cliprect);
			return 0;
		}

		auto const overlay = util::big_endian_cast<u8 const>(m_overlay.get());
		auto const enable = util::big_endian_cast<u8 const>(m_enable.get());
		auto const pixels = util::big_endian_cast<u8 const>(m_pixels.get());
		for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
		{
			u32 *pix = &bitmap.pix(y);
			for (int x = 0; x < 1152; x++)
			{
				unsigned const bit = y * 1152 + x;
				u8 const ol = (BIT(overlay[bit >> 3], 7 - (bit & 7)) << 1) | BIT(enable[bit >> 3], 7 - (bit & 7));
				pix[x] = m_ramdac->lookup(pixels[bit], ol);
			}
		}
		return 0;
	}

	// P4 register: board type, and the bits of its low byte
	static constexpr u8 P4_ID       = 0x41; // 8-bit color with overlay, 1152x900
	static constexpr u8 P4_VIDEO    = 0x20;
	static constexpr u8 P4_VTRACE   = 0x08;
	static constexpr u8 P4_INT      = 0x04;
	static constexpr u8 P4_INTEN    = 0x02;
	static constexpr u8 P4_WRITABLE = 0xf2; // diagnostic, readback clear, video, sync, interrupt enable

	required_device<bt458_device> m_ramdac;
	required_device<screen_device> m_screen;

	bool const m_p4;    // the 3/60's P4 board
	u8 m_p4_ctrl;       // P4 register, the bits that are stored
	bool m_p4_int;      // retrace interrupt pending

	std::unique_ptr<u32[]> m_overlay;
	std::unique_ptr<u32[]> m_enable;
	std::unique_ptr<u32[]> m_pixels;
};

class sun3_p4_cgfour_device : public sun3e_cgfour_device
{
public:
	sun3_p4_cgfour_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: sun3e_cgfour_device(mconfig, SUN3_P4_CGFOUR, tag, owner, clock, true)
	{
	}
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN3E_CGFOUR, device_sun3e_pbus_card_interface, sun3e_cgfour_device, "sun3e_cgfour", "Sun-3/E Color Frame Buffer (501-8029)")
DEFINE_DEVICE_TYPE_PRIVATE(SUN3_P4_CGFOUR, device_sun3e_pbus_card_interface, sun3_p4_cgfour_device, "sun3_p4_cgfour", "Sun-3/60 P4 Color Frame Buffer (cgfour)")
