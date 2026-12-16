// license:BSD-3-Clause
// copyright-holders:Miodrag Milanovic, R. Belmont, Adam Di Carlo
/*
 * Sun monochrome frame buffer (bwtwo) on a CPU board.
 *
 * One bit per pixel, packed at the displayed width, most significant bit
 * leftmost; a set bit is black, as Sun monochrome is black ink on a white
 * page.  256 KB holds the high-resolution 1600x1280 display.
 *
 * Control register (NetBSD sun3 bw2reg.h): D15 video enable, D14 copy
 * enable, D13 interrupt enable, D12 interrupt pending, D11-D8 configuration
 * jumpers.  On the 3/60 a read of the top bit gives the resolution jumper,
 * 0 = 1600x1280 (NetBSD bw2.c), so reads return the jumpers rather than the
 * enables: all 0, the default board configuration (inferred; no interrupt
 * modelled).  Writes are latched for the debugger only: video enable is not
 * modelled.
 */

#include "emu.h"
#include "sun_bwtwo.h"

#include "endianness.h"

#define VERBOSE 0
#include "logmacro.h"


DEFINE_DEVICE_TYPE(SUN_BWTWO, sun_bwtwo_device, "sun_bwtwo", "Sun monochrome frame buffer (bwtwo)")

sun_bwtwo_device::sun_bwtwo_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN_BWTWO, tag, owner, clock)
	, m_screen(*this, "screen")
	, m_vram(*this, "vram")
	, m_resjmp(*this, "resjmp")
	, m_width(1152)
	, m_height(900)
	, m_refresh(66)
	, m_jumper(false)
	, m_ext_vram(nullptr)
	, m_ctrl(0)
{
}

void sun_bwtwo_device::vram_map(address_map &map)
{
	map(0x00000, 0x3ffff).ram().share("vram");
}

// The resolution jumper sets the display size, which the PROM reads at
// reset to size its console, so a change takes effect on the next reset.
static INPUT_PORTS_START( sun_bwtwo )
	PORT_START("resjmp")
	PORT_CONFNAME(0x80, 0x00, "Monochrome Resolution")
	PORT_CONFSETTING(0x00, "1600x1280 (high)")
	PORT_CONFSETTING(0x80, "1152x900 (low)")
INPUT_PORTS_END

ioport_constructor sun_bwtwo_device::device_input_ports() const
{
	return m_jumper ? INPUT_PORTS_NAME(sun_bwtwo) : nullptr;
}

void sun_bwtwo_device::device_add_mconfig(machine_config &config)
{
	if (!m_width)
		return;

	// square pixels: the physical aspect is the visible area's (Sun's
	// monochrome monitors; MAME would otherwise show a raster screen at
	// 4:3).  With the jumper, for its default high setting: MAME takes one
	// aspect, so the low setting (1152x900, 1.28) is shown about 2% narrow.
	SCREEN(config, m_screen);
	m_screen->set_screen_update(FUNC(sun_bwtwo_device::screen_update));
	m_screen->set_size(1600, 1280);
	m_screen->set_visarea(0, m_width - 1, 0, m_height - 1);
	m_screen->set_physical_aspect(m_width, m_height);
	m_screen->set_refresh_hz(m_refresh);
}

void sun_bwtwo_device::device_start()
{
	save_item(NAME(m_ctrl));
}

void sun_bwtwo_device::device_reset()
{
	if (m_resjmp && m_screen)
	{
		bool const low = m_resjmp->read() & 0x80;
		int const w = low ? 1152 : 1600, h = low ? 900 : 1280;
		m_screen->configure(1600, 1280, rectangle(0, w - 1, 0, h - 1), m_screen->frame_period());
	}
}

u16 sun_bwtwo_device::ctrl_r()
{
	return m_resjmp ? (m_resjmp->read() & 0x80) << 8 : 0;
}

void sun_bwtwo_device::ctrl_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOG("control <- %04x & %04x\n", data, mem_mask);
	COMBINE_DATA(&m_ctrl);
}

u32 sun_bwtwo_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	int const W = screen.visible_area().width();
	int const H = screen.visible_area().height();
	static u32 const palette[2] = { 0xffffff, 0 };
	auto const vram = util::big_endian_cast<u8 const>(this->vram());

	for (int y = 0; y < H; y++)
	{
		u32 *scanline = &bitmap.pix(y);
		for (int x = 0; x < W / 8; x++)
		{
			u8 const pixels = vram[(y * (W / 8)) + x];

			*scanline++ = palette[BIT(pixels, 7)];
			*scanline++ = palette[BIT(pixels, 6)];
			*scanline++ = palette[BIT(pixels, 5)];
			*scanline++ = palette[BIT(pixels, 4)];
			*scanline++ = palette[BIT(pixels, 3)];
			*scanline++ = palette[BIT(pixels, 2)];
			*scanline++ = palette[BIT(pixels, 1)];
			*scanline++ = palette[BIT(pixels, 0)];
		}
	}
	return 0;
}
