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
		: device_t(mconfig, SUN3E_CGFOUR, tag, owner, clock)
		, device_sun3e_pbus_card_interface(mconfig, *this)
		, m_ramdac(*this, "ramdac")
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
		screen.screen_vblank().set([this] (int state) { slot().vint_w(state); });
	}

	virtual void device_start() override ATTR_COLD
	{
		m_overlay = make_unique_clear<u32[]>(PLANE_WORDS);
		m_enable = make_unique_clear<u32[]>(PLANE_WORDS);
		m_pixels = make_unique_clear<u32[]>(PIXEL_WORDS);
		save_pointer(NAME(m_overlay), PLANE_WORDS);
		save_pointer(NAME(m_enable), PLANE_WORDS);
		save_pointer(NAME(m_pixels), PIXEL_WORDS);

		address_space &space = slot().space();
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

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
	{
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

	required_device<bt458_device> m_ramdac;

	std::unique_ptr<u32[]> m_overlay;
	std::unique_ptr<u32[]> m_enable;
	std::unique_ptr<u32[]> m_pixels;
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN3E_CGFOUR, device_sun3e_pbus_card_interface, sun3e_cgfour_device, "sun3e_cgfour", "Sun-3/E Color Frame Buffer (501-8029)")
