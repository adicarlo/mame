// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-3/E monochrome frame buffer (3E450, 501-8020): 1152x900, 66 Hz,
 * 62 kHz (FEH 800-4006-04, VID/GRA-31), 256 KB of frame buffer (Sun price
 * list, Dec 1988), no jumpers or switches.  It answers at type 0 0x1000000
 * (SunOS 4.1.1 GENERIC: "bwtwo0 at obmem 8 csr 0x1000000 # 3/E").
 *
 * No control register: GENERIC gives the board no interrupt priority and
 * SunOS and the PROM run it without one.  The CPU board's J800 "Enable
 * video board interrupt" is for a board that interrupts; not modelled.
 *
 * The monochrome board for the Sun-3/60's P4 connector is the same kind of
 * frame buffer behind a P4 register (p4reg.h) at 0xff300000, with its
 * memory 1 MB above it at 0xff400000 (SunOS sundev/p4reg.h P4_BW_OFF;
 * SunOS 4.1.1 GENERIC: "bwtwo1 at obmem 7 csr 0xff300000 priority 4 #
 * 3/60").  The register's size code says 1152x900 or 1600x1280; both are
 * offered.  Inferred: the screen is blank while video enable is clear.
 */

#include "emu.h"
#include "bwtwo.h"

#include "p4reg.h"

#include "screen.h"

#include <algorithm>
#include <array>

namespace {

class sun3e_bwtwo_device : public device_t, public device_sun3e_pbus_card_interface
{
public:
	sun3e_bwtwo_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: sun3e_bwtwo_device(mconfig, SUN3E_BWTWO, tag, owner, clock, 1152, 900, false, 0)
	{
	}

protected:
	sun3e_bwtwo_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned width, unsigned height, bool p4, u8 p4_id)
		: device_t(mconfig, type, tag, owner, clock)
		, device_sun3e_pbus_card_interface(mconfig, *this)
		, m_screen(*this, "screen")
		, m_width(width)
		, m_height(height)
		, m_p4(p4)
		, m_p4reg(p4_id)
	{
	}

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD
	{
		SCREEN(config, m_screen);
		m_screen->set_screen_update(FUNC(sun3e_bwtwo_device::screen_update));
		m_screen->set_size(m_width, m_height);
		m_screen->set_visarea_full();
		m_screen->set_refresh_hz(66);
		if (m_p4)
			m_screen->screen_vblank().set(FUNC(sun3e_bwtwo_device::vblank_w));
	}

	virtual void device_start() override ATTR_COLD
	{
		// eight pixels for each byte of frame buffer, the high bit leftmost
		for (unsigned b = 0; b < 256; b++)
			for (unsigned i = 0; i < 8; i++)
				m_expand[b][i] = BIT(b, 7 - i) ? rgb_t::black() : rgb_t::white();

		m_vram = make_unique_clear<u32[]>(VRAM_WORDS);
		save_pointer(NAME(m_vram), VRAM_WORDS);
		m_p4reg.save(*this);

		address_space &space = slot().space();
		offs_t const base = slot().video_base();
		offs_t const vram = m_p4 ? (base + 0x400000) : 0x01000000;
		space.install_ram(vram, vram + VRAM_WORDS * 4 - 1, m_vram.get());
		if (m_p4)
			space.install_readwrite_handler(base + 0x300000, base + 0x300003, emu::rw_delegate(*this, FUNC(sun3e_bwtwo_device::p4_r)), emu::rw_delegate(*this, FUNC(sun3e_bwtwo_device::p4_w)));
	}

	virtual void device_reset() override ATTR_COLD
	{
		m_p4reg.reset();
	}

private:
	static constexpr unsigned VRAM_WORDS = 0x40000 / 4;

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
		if (m_p4 && !m_p4reg.video())
		{
			bitmap.fill(rgb_t::black(), cliprect);
			return 0;
		}

		// a set bit is black: Sun monochrome is black ink on a white page.
		// Each 32-bit word is 32 pixels, its most significant bit leftmost.
		unsigned const words = m_width / 32;
		for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
		{
			u32 const *src = &m_vram[y * words];
			u32 *pix = &bitmap.pix(y);
			for (unsigned x = 0; x < words; x++, pix += 32)
			{
				u32 const w = src[x];
				std::copy_n(m_expand[w >> 24].begin(), 8, pix);
				std::copy_n(m_expand[(w >> 16) & 0xff].begin(), 8, pix + 8);
				std::copy_n(m_expand[(w >> 8) & 0xff].begin(), 8, pix + 16);
				std::copy_n(m_expand[w & 0xff].begin(), 8, pix + 24);
			}
		}
		return 0;
	}

	required_device<screen_device> m_screen;

	unsigned const m_width, m_height;
	bool const m_p4;    // the 3/60's P4 board
	sun3_p4_register m_p4reg;

	std::unique_ptr<u32[]> m_vram;
	std::array<std::array<u32, 8>, 256> m_expand;
};

class sun3_p4_bwtwo_device : public sun3e_bwtwo_device
{
public:
	sun3_p4_bwtwo_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: sun3e_bwtwo_device(mconfig, SUN3_P4_BWTWO, tag, owner, clock, 1152, 900, true, sun3_p4_register::ID_BW_1152X900)
	{
	}
};

class sun3_p4_bwtwo_hr_device : public sun3e_bwtwo_device
{
public:
	sun3_p4_bwtwo_hr_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: sun3e_bwtwo_device(mconfig, SUN3_P4_BWTWO_HR, tag, owner, clock, 1600, 1280, true, sun3_p4_register::ID_BW_1600X1280)
	{
	}
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN3E_BWTWO, device_sun3e_pbus_card_interface, sun3e_bwtwo_device, "sun3e_bwtwo", "Sun-3/E Monochrome Frame Buffer (501-8020)")
DEFINE_DEVICE_TYPE_PRIVATE(SUN3_P4_BWTWO, device_sun3e_pbus_card_interface, sun3_p4_bwtwo_device, "sun3_p4_bwtwo", "Sun-3 P4 Monochrome Frame Buffer (bwtwo)")
DEFINE_DEVICE_TYPE_PRIVATE(SUN3_P4_BWTWO_HR, device_sun3e_pbus_card_interface, sun3_p4_bwtwo_hr_device, "sun3_p4_bwtwo_hr", "Sun-3 P4 High-Resolution Monochrome Frame Buffer (bwtwo)")
