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
 */

#include "emu.h"
#include "bwtwo.h"

#include "screen.h"

#include "endianness.h"

namespace {

class sun3e_bwtwo_device : public device_t, public device_sun3e_pbus_card_interface
{
public:
	sun3e_bwtwo_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: device_t(mconfig, SUN3E_BWTWO, tag, owner, clock)
		, device_sun3e_pbus_card_interface(mconfig, *this)
	{
	}

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD
	{
		screen_device &screen(SCREEN(config, "screen"));
		screen.set_screen_update(FUNC(sun3e_bwtwo_device::screen_update));
		screen.set_size(1152, 900);
		screen.set_visarea_full();
		screen.set_refresh_hz(66);
	}

	virtual void device_start() override ATTR_COLD
	{
		m_vram = make_unique_clear<u32[]>(VRAM_WORDS);
		save_pointer(NAME(m_vram), VRAM_WORDS);
		slot().space().install_ram(0x01000000, 0x01000000 + VRAM_WORDS * 4 - 1, m_vram.get());
	}

private:
	static constexpr unsigned VRAM_WORDS = 0x40000 / 4;

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
	{
		// a set bit is black: Sun monochrome is black ink on a white page
		auto const vram = util::big_endian_cast<u8 const>(m_vram.get());
		for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
		{
			u32 *pix = &bitmap.pix(y);
			for (int x = 0; x < 1152; x++)
				pix[x] = BIT(vram[y * (1152 / 8) + (x >> 3)], 7 - (x & 7)) ? rgb_t::black() : rgb_t::white();
		}
		return 0;
	}

	std::unique_ptr<u32[]> m_vram;
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN3E_BWTWO, device_sun3e_pbus_card_interface, sun3e_bwtwo_device, "sun3e_bwtwo", "Sun-3/E Monochrome Frame Buffer (501-8020)")
