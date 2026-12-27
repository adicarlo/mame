// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun-2 monochrome frame buffer ("bwtwo"): 1152x900, 128 KB, with a
    control register.  The 2/50 has it on the CPU board; the 2/120 and
    2/170 have it on the video board (bus/multibus/sun2_video.cpp).

    Video interrupt (Architecture Manual 6.3; 2/50 Engineering Manual
    3.16.14).  A flip-flop is set at the start of vertical blanking while
    INTEN (bit 13) is set; it reads back as bit 12 and requests an
    interrupt.  Clearing INTEN clears it.

    The register (2/50 schematic sheet 16, U1610-U1613; 2/120 Video Board
    Engineering Manual 800-1187-01, 2.2): bit 15 display enable, 14 copy
    enable, 13 interrupt enable, 12 interrupt pending, 11-8 sense jumpers
    J1600, 6-1 copy base (A22-A17).  Bits 7 and 0 read as 0.  A sense bit
    reads 0 with its jumper fitted, and all four are fitted as shipped on
    the 2/50 (Engineering Manual 2.7.1), taken to be so on the video board.
    On the VME CPU boards the one on sense bit 1 must be out if there is a
    color board (Field Engineer Handbook 800-4006-04, CPU-26).

    Not modelled: the 1024x1024 option.
*/

#include "emu.h"
#include "sun2_bw2.h"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(SUN2_BW2, sun2_bw2_device, "sun2_bw2", "Sun-2 monochrome frame buffer")

sun2_bw2_device::sun2_bw2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN2_BW2, tag, owner, clock)
	, m_irq_cb(*this)
	, m_sense(*this, "J1600")
	, m_ctrl(0)
	, m_irq(false)
{
}

static INPUT_PORTS_START( sun2_bw2 )
	PORT_START("J1600")
	PORT_CONFNAME(0x01, 0x00, "Video Sense Bit 0 (J1600 Pins 1-2)")
	PORT_CONFSETTING(   0x00, "Fitted")
	PORT_CONFSETTING(   0x01, "Out")
	PORT_CONFNAME(0x02, 0x00, "Video Sense Bit 1, Out for a Color Board (J1600 Pins 3-4)")
	PORT_CONFSETTING(   0x00, "Fitted")
	PORT_CONFSETTING(   0x02, "Out")
	PORT_CONFNAME(0x04, 0x00, "Video Sense Bit 2 (J1600 Pins 5-6)")
	PORT_CONFSETTING(   0x00, "Fitted")
	PORT_CONFSETTING(   0x04, "Out")
	PORT_CONFNAME(0x08, 0x00, "Video Sense Bit 3 (J1600 Pins 7-8)")
	PORT_CONFSETTING(   0x00, "Fitted")
	PORT_CONFSETTING(   0x08, "Out")
INPUT_PORTS_END

ioport_constructor sun2_bw2_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun2_bw2);
}

void sun2_bw2_device::device_add_mconfig(machine_config &config)
{
	screen_device &screen(SCREEN(config, "screen"));
	screen.set_raw(100_MHz_XTAL, 1600, 0, 1152, 937, 0, 900);
	screen.set_physical_aspect(1152, 900);  // square pixels
	screen.set_screen_update(FUNC(sun2_bw2_device::screen_update));
	screen.screen_vblank().set(FUNC(sun2_bw2_device::vblank_w));
}

void sun2_bw2_device::device_start()
{
	m_vram = make_unique_clear<u16 []>(VRAM_SIZE / 2);

	save_pointer(NAME(m_vram), VRAM_SIZE / 2);
	save_item(NAME(m_ctrl));
	save_item(NAME(m_irq));
}

void sun2_bw2_device::device_reset()
{
	init();
}

void sun2_bw2_device::init()
{
	m_ctrl = 0;
	m_irq = false;
	m_irq_cb(0);
}

u16 sun2_bw2_device::ctrl_r()
{
	return (m_ctrl & 0xe07e) | (m_irq ? 0x1000 : 0) | (m_sense->read() & 0x0f) << 8;
}

void sun2_bw2_device::ctrl_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOG("%s: control %04x & %04x\n", machine().describe_context(), data, mem_mask);
	COMBINE_DATA(&m_ctrl);
	if (!BIT(m_ctrl, 13) && m_irq)
	{
		m_irq = false;
		m_irq_cb(0);
	}
}

void sun2_bw2_device::vblank_w(int state)
{
	if (state && BIT(m_ctrl, 13) && !m_irq)
	{
		m_irq = true;
		m_irq_cb(1);
	}
}

u32 sun2_bw2_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	if (!BIT(m_ctrl, 15))
	{
		// display enable off holds the video shifter from loading, so every
		// pixel is black (2/50 schematic sheets 16 and 18)
		bitmap.fill(0, cliprect);
		return 0;
	}

	// a set bit is a black pixel, as on every Sun monochrome frame buffer
	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		u32 *pix = &bitmap.pix(y);
		u16 const *src = &m_vram[y * (1152 / 16)];
		for (int x = 0; x < 1152 / 16; x++)
		{
			u16 const data = *src++;
			for (int b = 15; b >= 0; b--)
				*pix++ = BIT(data, b) ? 0 : 0xffffff;
		}
	}

	return 0;
}
