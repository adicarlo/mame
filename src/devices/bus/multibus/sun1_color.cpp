// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
    Sun-1 color board (Sun Color Video Board, 501-0289; SunOS "cg" in 1.0,
    "cgone" in 1.1 and later, pixrect "cg1"; UniSoft /dev/cgfx): a 640x480
    frame buffer, 8 bits a pixel, with a raster-op unit and three 256-entry
    color maps, four sets of them.  No hardware manual or schematic is known
    to survive (the user's manual is 800-0402); this follows the software:
    SunOS 1.0 cgreg.h and colorbuf.h, SunOS 2.0 cg1reg.h, the cg and cgone
    drivers, libpixrect's cg1 code and the 1.0 color demos, plus the Sun-1
    Color Board Diagnostic spec (Sun 900-1007-01, 1985) for which registers
    read back.  Jumpers per the Sun Hardware Reference (sunhelp.org).

    The board answers 16 KB of Multibus memory, byte accesses, at a
    multiple of 16 KB set by jumpers M0-M5 (A14-A19).  The Sun CPU boards
    put the 68000's bytes on the bus as they are, the byte at an even
    address in the high half (see the Multibus note in sun2.cpp), so the
    board takes the 16-bit cycle and picks the address's low bit from the
    half in use: the X or Y in A9-0 is otherwise off by one in its low
    bit, which shows only in one-pixel detail such as text.  The SunOS 1.0 and
    1.1 kernels look for it at 0xe8000; SunOS 2.0 and UniSoft at 0xec000.
    As on the Sun-1 graphics board, the address of an access carries
    coordinates:
      A13      update: run a frame buffer cycle at the pair's X,Y
      A12      0: coordinate, 1: register
      A11      (coordinate) 0 Y, 1 X
      A10      (coordinate) which of two X/Y pairs
      A9-0     (coordinate) the value, loaded on every access
      A11-8    (register) 0-2 red, green, blue map, 8 status, 9 mask,
               10 function, 11 coordinate read-back; A7-0 the map index
    Status: D1-0 map read and written, D3-2 map shown, D4 retrace interrupt
    enable (cleared to clear the interrupt), D5 paint, D6 video on, D7
    (read) in vertical retrace.  An update write stores, in each of the 8
    planes, Function bit (Mask*4 + Data*2 + Old); in paint mode it does so
    for the five pixels of the group of five holding X.  An update read
    returns the pixel fetched by the read before (the probe and pixrect
    depend on it) and fetches the one at X,Y.

    Inferred, and marked so in docs/upstream.org: the frame buffer holds
    1024x512 (cg1 reports 640x512 of memory; Y A9 is "not used at all");
    a read without update returns the latch and fetches nothing; paint
    covers the aligned group of five (software only uses aligned X); the
    read-back layout (A10 picks the pair, A7-6 = 0 X low, 1 Y low, 2 X
    high, 3 Y high); video timing (RS-170-like, 525 lines, about 60 Hz,
    drawn progressive); power-on state (maps and frame buffer zero, status
    zero after INIT); the interrupt jumper J3 standing for Multibus INT0-7,
    default INT3 (the drivers' "priority 3"; no software enables it).
*/

#include "emu.h"
#include "sun1_color.h"

#include "screen.h"

namespace {

class multibus_sun1_color_device
	: public device_t
	, public device_multibus_interface
{
public:
	multibus_sun1_color_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: device_t(mconfig, MULTIBUS_SUN1_COLOR, tag, owner, clock)
		, device_multibus_interface(mconfig, *this)
		, m_screen(*this, "screen")
		, m_base(*this, "BASE")
		, m_int(*this, "INT")
		, m_installed(false)
	{
	}

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	enum : u8
	{
		ST_INTEN   = 0x10,
		ST_PAINT   = 0x20,
		ST_VIDEO   = 0x40,
		ST_RETRACE = 0x80,
	};

	u16 bus_r(offs_t offset, u16 mem_mask);
	void bus_w(offs_t offset, u16 data, u16 mem_mask);
	u8 cg_r(offs_t offset);
	void cg_w(offs_t offset, u8 data);
	void select(offs_t offset);
	u8 &pixel(unsigned x, unsigned y) { return m_fb[((y & 511) << 10) | (x & 1023)]; }
	u8 rop(u8 data, u8 old) const;
	void set_irq(bool state);
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);
	void vblank(int state);

	required_device<screen_device> m_screen;
	required_ioport m_base;
	required_ioport m_int;
	bool m_installed;

	std::unique_ptr<u8[]> m_fb;     // 512 lines of 1024
	u8 m_map[4][3][256];            // map set, red/green/blue, index
	u16 m_x[2];
	u16 m_y[2];
	u8 m_status;
	u8 m_mask;
	u8 m_function;
	u8 m_read;                      // the pixel the last update read fetched
	bool m_irq;
	unsigned m_level;
};

INPUT_PORTS_START(multibus_sun1_color)
	// jumpers M0-M5 decode A14-A19; default 0xec000
	PORT_START("BASE")
	PORT_DIPNAME(0x01, 0x01, "Base A14 (M0)")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x01, "1")
	PORT_DIPNAME(0x02, 0x02, "Base A15 (M1)")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x02, "1")
	PORT_DIPNAME(0x04, 0x00, "Base A16 (M2)")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x04, "1")
	PORT_DIPNAME(0x08, 0x08, "Base A17 (M3)")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x08, "1")
	PORT_DIPNAME(0x10, 0x10, "Base A18 (M4)")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x10, "1")
	PORT_DIPNAME(0x20, 0x20, "Base A19 (M5)")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x20, "1")

	PORT_START("INT")
	PORT_CONFNAME(0x07, 0x03, "Interrupt (J3)")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x01, "INT1")
	PORT_CONFSETTING(0x02, "INT2")
	PORT_CONFSETTING(0x03, "INT3")
	PORT_CONFSETTING(0x04, "INT4")
	PORT_CONFSETTING(0x05, "INT5")
	PORT_CONFSETTING(0x06, "INT6")
	PORT_CONFSETTING(0x07, "INT7")
INPUT_PORTS_END

ioport_constructor multibus_sun1_color_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_sun1_color);
}

void multibus_sun1_color_device::device_add_mconfig(machine_config &config)
{
	SCREEN(config, m_screen);
	// RS-170-like 525 lines at about 60 Hz, drawn progressive; the
	// colormap code waits for retrace, about 1.4 ms here
	m_screen->set_raw(24'545'400, 780, 0, 640, 525, 0, 480);
	m_screen->set_screen_update(FUNC(multibus_sun1_color_device::screen_update));
	m_screen->screen_vblank().set(FUNC(multibus_sun1_color_device::vblank));
}

void multibus_sun1_color_device::device_start()
{
	m_fb = std::make_unique<u8[]>(1024 * 512);
	std::fill_n(m_fb.get(), 1024 * 512, 0);
	std::fill_n(&m_map[0][0][0], sizeof(m_map), 0);
	std::fill(std::begin(m_x), std::end(m_x), 0);
	std::fill(std::begin(m_y), std::end(m_y), 0);
	m_status = 0;
	m_mask = 0;
	m_function = 0;
	m_read = 0;
	m_irq = false;
	m_level = 3;

	save_pointer(NAME(m_fb), 1024 * 512);
	save_item(NAME(m_map));
	save_item(NAME(m_x));
	save_item(NAME(m_y));
	save_item(NAME(m_status));
	save_item(NAME(m_mask));
	save_item(NAME(m_function));
	save_item(NAME(m_read));
	save_item(NAME(m_irq));
	save_item(NAME(m_level));
}

void multibus_sun1_color_device::device_reset()
{
	if (!m_installed)
	{
		offs_t const base = (m_base->read() & 0x3f) << 14;
		m_bus->space(AS_PROGRAM).install_readwrite_handler(base, base | 0x3fff,
				emu::rw_delegate(*this, FUNC(multibus_sun1_color_device::bus_r)),
				emu::rw_delegate(*this, FUNC(multibus_sun1_color_device::bus_w)));
		m_installed = true;
	}

	// INIT: video off, interrupt disabled
	m_status = 0;
	set_irq(false);
}

void multibus_sun1_color_device::set_irq(bool state)
{
	unsigned const level = m_int->read() & 7;
	if (m_irq && (!state || level != m_level))
		int_w(m_level, 1);
	m_irq = state;
	m_level = level;
	if (m_irq)
		int_w(m_level, 0);
}

void multibus_sun1_color_device::vblank(int state)
{
	if (state && (m_status & ST_INTEN))
		set_irq(true);
}

void multibus_sun1_color_device::select(offs_t offset)
{
	unsigned const pair = BIT(offset, 10);
	if (BIT(offset, 11))
		m_x[pair] = BIT(offset, 0, 10);
	else
		m_y[pair] = BIT(offset, 0, 10);
}

u8 multibus_sun1_color_device::rop(u8 data, u8 old) const
{
	// one bit of Function per combination of mask, data and old pixel
	u8 result = 0;
	for (unsigned i = 0; i < 8; i++)
	{
		if (BIT(m_function, i))
		{
			result |= (BIT(i, 2) ? m_mask : ~m_mask)
					& (BIT(i, 1) ? data : ~data)
					& (BIT(i, 0) ? old : ~old);
		}
	}
	return result;
}

// the byte at the even address travels in D15-8, the odd one in D7-0
u16 multibus_sun1_color_device::bus_r(offs_t offset, u16 mem_mask)
{
	u16 data = 0;
	if (ACCESSING_BITS_8_15)
		data |= u16(cg_r(offset << 1)) << 8;
	if (ACCESSING_BITS_0_7)
		data |= cg_r((offset << 1) | 1);
	return data;
}

void multibus_sun1_color_device::bus_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (ACCESSING_BITS_8_15)
		cg_w(offset << 1, data >> 8);
	if (ACCESSING_BITS_0_7)
		cg_w((offset << 1) | 1, data & 0xff);
}

u8 multibus_sun1_color_device::cg_r(offs_t offset)
{
	if (BIT(offset, 12))
	{
		unsigned const index = BIT(offset, 0, 8);
		switch (BIT(offset, 8, 4))
		{
		case 0: case 1: case 2:
			return m_map[BIT(m_status, 0, 2)][BIT(offset, 8, 2)][index];
		case 8:
			return (m_status & ~ST_RETRACE) | (m_screen->vblank() ? ST_RETRACE : 0);
		case 9:
			return m_mask;
		case 10:
			return m_function;
		case 11: case 15:
		{
			unsigned const pair = BIT(offset, 10);
			switch (BIT(index, 6, 2))
			{
			case 0: return m_x[pair] & 0xff;
			case 1: return m_y[pair] & 0xff;
			case 2: return m_x[pair] >> 8;
			default: return m_y[pair] >> 8;
			}
		}
		default:
			return 0xff;
		}
	}

	if (machine().side_effects_disabled())
		return m_read;

	select(offset);
	u8 const data = m_read;
	if (BIT(offset, 13))
	{
		unsigned const pair = BIT(offset, 10);
		m_read = pixel(m_x[pair], m_y[pair]);
	}
	return data;
}

void multibus_sun1_color_device::cg_w(offs_t offset, u8 data)
{
	if (BIT(offset, 12))
	{
		unsigned const index = BIT(offset, 0, 8);
		switch (BIT(offset, 8, 4))
		{
		case 0: case 1: case 2:
			m_map[BIT(m_status, 0, 2)][BIT(offset, 8, 2)][index] = data;
			break;
		case 8:
			m_status = data & ~ST_RETRACE;
			if (!(m_status & ST_INTEN))
				set_irq(false);
			break;
		case 9:
			m_mask = data;
			break;
		case 10:
			m_function = data;
			break;
		default:
			break;
		}
		return;
	}

	select(offset);
	if (BIT(offset, 13))
	{
		unsigned const pair = BIT(offset, 10);
		unsigned const x = m_x[pair];
		unsigned const y = m_y[pair];
		if (m_status & ST_PAINT)
		{
			unsigned const left = x - (x % 5);
			for (unsigned i = 0; i < 5; i++)
			{
				u8 &p = pixel(left + i, y);
				p = rop(data, p);
			}
		}
		else
		{
			u8 &p = pixel(x, y);
			p = rop(data, p);
		}
	}
}

u32 multibus_sun1_color_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	if (!(m_status & ST_VIDEO))
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	auto const &map = m_map[BIT(m_status, 2, 2)];
	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
	{
		u32 *dest = &bitmap.pix(y, cliprect.min_x);
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
		{
			u8 const p = pixel(x, y);
			*dest++ = rgb_t(map[0][p], map[1][p], map[2][p]);
		}
	}
	return 0;
}

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(MULTIBUS_SUN1_COLOR, device_multibus_interface, multibus_sun1_color_device, "sun1_color", "Sun-1 Color Board")
