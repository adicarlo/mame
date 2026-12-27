// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-3/60 and 3/80 24-bit color frame buffer on the P4 connector (cg8, "Ibis").
 * 1152x900 at 66 Hz: 24 bits per pixel through three Brooktree Bt457
 * RAMDACs, one per color, plus a 1-bit overlay plane and a 1-bit overlay
 * enable plane as on the cg4.
 *
 * Layout, from SunOS 4.1.1 sundev/cg8reg.h, sundev/p4reg.h, sundev/ramdac.h
 * and pixrect/pixrect.h (union fbunit):
 *
 *   ff200000  the three RAMDACs' address, color, control and overlay color
 *             registers, one longword each: "3 Brooktree ramdac 457 or 458
 *             packed in a 32-bit register", blue in bits 23-16, green in
 *             15-8 and red in 7-0
 *   ff300000  P4 register (p4reg.h): 0x45, 24-bit color with overlay
 *   ff300004  a register the headers don't have: the 3/80's PROM 3.0.3
 *             (fefe6ac6) sets bit 31 before it loads the RAMDACs, and gives
 *             the board up if nothing answers.  What it does isn't known;
 *             it only holds its value here.
 *   ff308000  a PROM, 256 KB by the header.  No dump: nothing answers here.
 *   ff400000  overlay plane, 128 KB
 *   ff600000  enable plane, 128 KB
 *   ff800000  color plane, a longword per pixel: unused, blue, green, red
 *
 * Inferred: the overlay wiring is the cg4's (enable to OL0, overlay to
 * OL1), which agrees with the overlay colors SunOS loads (1 white, 3
 * black); the screen is blank while the P4 video enable is clear.
 */

#include "emu.h"
#include "cgeight.h"

#include "p4reg.h"

#include "video/bt45x.h"

#include "screen.h"

#include "endianness.h"

namespace {

class sun3_p4_cgeight_device : public device_t, public device_sun3e_pbus_card_interface
{
public:
	sun3_p4_cgeight_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: device_t(mconfig, SUN3_P4_CGEIGHT, tag, owner, clock)
		, device_sun3e_pbus_card_interface(mconfig, *this)
		, m_dac(*this, "dac%u", 0U)
		, m_screen(*this, "screen")
		, m_p4reg(sun3_p4_register::ID_COLOR24)
	{
	}

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD
	{
		for (auto &dac : m_dac)
			BT457(config, dac, 0);

		SCREEN(config, m_screen);
		m_screen->set_screen_update(FUNC(sun3_p4_cgeight_device::screen_update));
		m_screen->set_size(WIDTH, HEIGHT);
		m_screen->set_visarea_full();
		m_screen->set_refresh_hz(66);
		m_screen->screen_vblank().set(FUNC(sun3_p4_cgeight_device::vblank_w));
	}

	virtual void device_start() override ATTR_COLD
	{
		m_overlay = make_unique_clear<u32[]>(PLANE_WORDS);
		m_enable = make_unique_clear<u32[]>(PLANE_WORDS);
		m_pixels = make_unique_clear<u32[]>(PIXEL_WORDS);
		save_pointer(NAME(m_overlay), PLANE_WORDS);
		save_pointer(NAME(m_enable), PLANE_WORDS);
		save_pointer(NAME(m_pixels), PIXEL_WORDS);
		m_p4reg.save(*this);
		save_item(NAME(m_control));

		address_space &space = slot().space();
		offs_t const base = slot().video_base();
		space.install_readwrite_handler(base + 0x200000, base + 0x20000f, emu::rw_delegate(*this, FUNC(sun3_p4_cgeight_device::dac_r)), emu::rw_delegate(*this, FUNC(sun3_p4_cgeight_device::dac_w)));
		space.install_readwrite_handler(base + 0x300000, base + 0x300003, emu::rw_delegate(*this, FUNC(sun3_p4_cgeight_device::p4_r)), emu::rw_delegate(*this, FUNC(sun3_p4_cgeight_device::p4_w)));
		space.install_ram(base + 0x300004, base + 0x300007, &m_control);
		space.install_ram(base + 0x400000, base + 0x400000 + PLANE_WORDS * 4 - 1, m_overlay.get());
		space.install_ram(base + 0x600000, base + 0x600000 + PLANE_WORDS * 4 - 1, m_enable.get());
		space.install_ram(base + 0x800000, base + 0x800000 + PIXEL_WORDS * 4 - 1, m_pixels.get());
	}

	virtual void device_reset() override ATTR_COLD
	{
		m_p4reg.reset();
		m_control = 0;
	}

private:
	static constexpr unsigned WIDTH = 1152;
	static constexpr unsigned HEIGHT = 900;
	static constexpr unsigned PLANE_WORDS = 0x20000 / 4;
	static constexpr unsigned PIXEL_WORDS = 0x400000 / 4;

	// the three RAMDACs side by side on the data bus: red, green, blue from the low byte up
	u32 dac_r(address_space &space, offs_t offset, u32 mem_mask)
	{
		u32 data = 0;
		for (unsigned i = 0; i < 3; i++)
		{
			if (!BIT(mem_mask, i * 8, 8))
				continue;
			u8 byte = 0;
			switch (offset)
			{
			case 0: byte = m_dac[i]->address_r(); break;
			case 1: byte = m_dac[i]->palette_r(space); break;
			case 2: byte = m_dac[i]->register_r(space); break;
			case 3: byte = m_dac[i]->overlay_r(space); break;
			}
			data |= u32(byte) << (i * 8);
		}
		return data;
	}

	void dac_w(offs_t offset, u32 data, u32 mem_mask)
	{
		for (unsigned i = 0; i < 3; i++)
		{
			if (!BIT(mem_mask, i * 8, 8))
				continue;
			u8 const byte = data >> (i * 8);
			switch (offset)
			{
			case 0: m_dac[i]->address_w(byte); break;
			case 1: m_dac[i]->palette_w(byte); break;
			case 2: m_dac[i]->register_w(byte); break;
			case 3: m_dac[i]->overlay_w(byte); break;
			}
		}
	}

	u32 p4_r()
	{
		return m_p4reg.read(m_screen->vblank());
	}

	void p4_w(offs_t offset, u32 data, u32 mem_mask)
	{
		m_p4reg.write(data, mem_mask);
		slot().vint_w(m_p4reg.irq());
	}

	void vblank_w(int state)
	{
		if (state)
			m_p4reg.retrace();
		slot().vint_w(m_p4reg.irq());
	}

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
	{
		if (!m_p4reg.video())
		{
			bitmap.fill(rgb_t::black(), cliprect);
			return 0;
		}

		auto const overlay = util::big_endian_cast<u8 const>(m_overlay.get());
		auto const enable = util::big_endian_cast<u8 const>(m_enable.get());
		for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
		{
			u32 *pix = &bitmap.pix(y);
			for (unsigned x = 0; x < WIDTH; x++)
			{
				unsigned const bit = y * WIDTH + x;
				u8 const ol = (BIT(overlay[bit >> 3], 7 - (bit & 7)) << 1) | BIT(enable[bit >> 3], 7 - (bit & 7));
				u32 const p = m_pixels[bit];
				pix[x] = rgb_t(m_dac[0]->lookup(p, ol), m_dac[1]->lookup(p >> 8, ol), m_dac[2]->lookup(p >> 16, ol));
			}
		}
		return 0;
	}

	required_device_array<bt457_device, 3> m_dac; // red, green, blue
	required_device<screen_device> m_screen;

	sun3_p4_register m_p4reg;
	u32 m_control = 0;

	std::unique_ptr<u32[]> m_overlay;
	std::unique_ptr<u32[]> m_enable;
	std::unique_ptr<u32[]> m_pixels;
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN3_P4_CGEIGHT, device_sun3e_pbus_card_interface, sun3_p4_cgeight_device, "sun3_p4_cgeight", "Sun-3 P4 24-bit Color Frame Buffer (cgeight)")
