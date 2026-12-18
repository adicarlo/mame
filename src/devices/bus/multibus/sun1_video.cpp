// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
    Sun-1 graphics board ("SUN Graphics Board", SunOS bwone): a 1024x1024
    one-bit frame buffer, of which the top 800 lines are shown, with a
    16-pixel raster-op unit between the Multibus and the frame buffer.
    From the Sun-1 System Reference Manual (800-0345, section 5.5 and
    appendix B) and the Stanford report CSL-TR-82-229; checked against the
    Stanford monitor's screen code and SunOS 1.1's bw1reg.h.

    The board answers 128 KB of Multibus memory, at a multiple of 0x20000
    set by a DIP switch (standard 0xc0000).  It has no memory the CPU can
    address directly: the address of each access carries the command.

      A16      update: on a write, store the result in the frame buffer
      A15-14   operation: 0 none, 1 auxiliary register, 2 Source, 3 Mask
      A13-12   which of four X/Y register pairs
      A11      0 X, 1 Y
      A10-1    the X or Y coordinate, loaded into the pair on every access;
               for operation 1, A2-1 select Function, Width, Control or
               Interrupt Clear

    A write loads the data into the register the operation names, reads
    the frame buffer at the pair's X,Y, and with update set writes back
    Width pixels (0 meaning 16) of f(Mask, Source, Destination).  Function
    is a truth table: result bit = Function bit (Mask*4 + Source*2 + Dest).
    Source is left-justified (D15 is the pixel at X); Mask is aligned to
    X mod 16, so it repeats as a pattern.  A 1 pixel is white.

    Control: D15-13 interrupt level, D9 video enable, D8 interrupt enable
    (D12-10 are not connected: the manual's LED bit has no hardware); only
    Control is cleared by INIT.  Level L drives Multibus INT(7-L).  With
    interrupts enabled the board interrupts once a field, until Interrupt
    Clear is accessed.

    Reads never update.  Every read runs a memory cycle at X,Y: operation 2
    loads Source with the pixels there, operation 3 loads Mask with the
    word there.  The bus gets Source, through a latch loaded by the read
    before, so read data runs one access behind (5.5.5).  A run of pixels
    past the end of a line wraps within the line.

    From the SUN Graphics Board Rev C Documentation Package (VLSI Systems,
    Feb 1982; sheets G1-G7, PROM sources): a 31.25 MHz pixel clock, 81
    words a line (the g0 PROM as dumped, a later revision than the printed
    source), 2:1 interlace.  Inferred: the field rate, about 57 Hz (the
    vertical total sits behind a jumper); that a read with operation 1
    loads nothing (the package suggests it may load the register from
    memory); the reset state of registers other than Control, which the
    hardware leaves undefined (zero here).  The PROMs (video timing g0/g1,
    CAS enables g20/g21, rotate g4, memory sequencer g60/g61) are kept but
    not used.
*/

#include "emu.h"
#include "sun1_video.h"

#include "screen.h"

namespace {

class multibus_sun1_video_device
	: public device_t
	, public device_multibus_interface
{
public:
	multibus_sun1_video_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: device_t(mconfig, MULTIBUS_SUN1_VIDEO, tag, owner, clock)
		, device_multibus_interface(mconfig, *this)
		, m_screen(*this, "screen")
		, m_config(*this, "CONFIG")
		, m_installed(false)
	{
	}

protected:
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	enum : u16
	{
		CTRL_IE    = 0x0100,
		CTRL_VIDEO = 0x0200,
		CTRL_LED   = 0x0400,
	};

	u16 gx_r(offs_t offset);
	void gx_w(offs_t offset, u16 data);

	u16 fetch(unsigned x, unsigned y) const;
	void update(unsigned x, unsigned y);
	void select(offs_t offset);
	void set_irq(bool state);

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);
	void vblank(int state);

	required_device<screen_device> m_screen;
	required_ioport m_config;

	bool m_installed;

	std::unique_ptr<u16[]> m_fb;    // 1024 lines of 64 words, D15 leftmost

	u16 m_x[4];
	u16 m_y[4];
	u16 m_source;
	u16 m_mask;
	u8 m_function;
	u8 m_width;
	u16 m_control;
	u16 m_read;                     // the previous read's pixels
	bool m_irq;
	unsigned m_level;
};

INPUT_PORTS_START(multibus_sun1_video)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x07, 0x06, "Base address")
	PORT_CONFSETTING(0x00, "0x00000")
	PORT_CONFSETTING(0x01, "0x20000")
	PORT_CONFSETTING(0x02, "0x40000")
	PORT_CONFSETTING(0x03, "0x60000")
	PORT_CONFSETTING(0x04, "0x80000")
	PORT_CONFSETTING(0x05, "0xa0000")
	PORT_CONFSETTING(0x06, "0xc0000")
	PORT_CONFSETTING(0x07, "0xe0000")
INPUT_PORTS_END

ROM_START(sun1_video)
	// not used: see the notes above
	ROM_REGION(0x0a40, "proms", 0)
	ROM_LOAD("gfxu605.g4.bin", 0x0000, 0x0200, CRC(274b7b3d) SHA1(40d8be2cfcbd03512a05925991bb5030d5d4b5e9))
	ROM_LOAD("gfxu308.g21.bin", 0x0200, 0x0200, CRC(35a6eed8) SHA1(25cb2dd8e5343cd7927c3045eb4cb96dc9935a37))
	ROM_LOAD("gfxu108.g20.bin", 0x0400, 0x0200, CRC(ecee335e) SHA1(5f4d32dc918af15872cd6e700a04720caeb6c657))
	ROM_LOAD("gfxu105.g0.bin", 0x0600, 0x0200, CRC(8e1a24b3) SHA1(dad2821c3a3137ad69e78b6fc29ab582e5d78646))
	ROM_LOAD("gfxu104.g1.bin", 0x0800, 0x0200, CRC(86f7a483) SHA1(8eb3778f5497741cd4345e81ff1a903c9a63c8bb))
	ROM_LOAD("gfxu307.g61.bin", 0x0a00, 0x0020, CRC(b190f25d) SHA1(80fbdc843f1eb68a2d3713499f04d99dab88ce83))
	ROM_LOAD("gfxu107.g60.bin", 0x0a20, 0x0020, CRC(425d3a98) SHA1(9ae4ce3761c2f995d00bed8d752c55224d274062))
ROM_END

const tiny_rom_entry *multibus_sun1_video_device::device_rom_region() const
{
	return ROM_NAME(sun1_video);
}

ioport_constructor multibus_sun1_video_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_sun1_video);
}

void multibus_sun1_video_device::device_add_mconfig(machine_config &config)
{
	SCREEN(config, m_screen);
	// 2:1 interlaced at about 57 fields a second; drawn here as one
	// progressive frame per field, which is when the board interrupts
	m_screen->set_refresh_hz(57);
	m_screen->set_vblank_time(ATTOSECONDS_IN_USEC(1000));
	m_screen->set_size(1024, 800);
	m_screen->set_visarea_full();
	m_screen->set_screen_update(FUNC(multibus_sun1_video_device::screen_update));
	m_screen->screen_vblank().set(FUNC(multibus_sun1_video_device::vblank));
}

void multibus_sun1_video_device::device_start()
{
	m_fb = std::make_unique<u16[]>(1024 * 64);
	std::fill_n(m_fb.get(), 1024 * 64, 0);

	std::fill(std::begin(m_x), std::end(m_x), 0);
	std::fill(std::begin(m_y), std::end(m_y), 0);
	m_source = 0;
	m_mask = 0;
	m_function = 0;
	m_width = 0;
	m_read = 0;
	m_irq = false;
	m_level = 0;

	save_pointer(NAME(m_fb), 1024 * 64);
	save_item(NAME(m_x));
	save_item(NAME(m_y));
	save_item(NAME(m_source));
	save_item(NAME(m_mask));
	save_item(NAME(m_function));
	save_item(NAME(m_width));
	save_item(NAME(m_control));
	save_item(NAME(m_read));
	save_item(NAME(m_irq));
	save_item(NAME(m_level));
}

void multibus_sun1_video_device::device_reset()
{
	if (!m_installed)
	{
		offs_t const base = (m_config->read() & 7) << 17;
		m_bus->space(AS_PROGRAM).install_readwrite_handler(base, base | 0x1ffff,
				emu::rw_delegate(*this, FUNC(multibus_sun1_video_device::gx_r)),
				emu::rw_delegate(*this, FUNC(multibus_sun1_video_device::gx_w)));
		m_installed = true;
	}

	// INIT clears Control: video off, interrupts disabled
	m_control = 0;
	set_irq(false);
}

void multibus_sun1_video_device::set_irq(bool state)
{
	// level L drives Multibus INT(7-L)\, through a 74LS145
	unsigned const level = 7 - BIT(m_control, 13, 3);
	if (m_irq && (!state || level != m_level))
		int_w(m_level, 1);
	m_irq = state;
	m_level = level;
	if (m_irq)
		int_w(m_level, 0);
}

void multibus_sun1_video_device::select(offs_t offset)
{
	unsigned const pair = BIT(offset, 11, 2);
	if (BIT(offset, 10))
		m_y[pair] = BIT(offset, 0, 10);
	else
		m_x[pair] = BIT(offset, 0, 10);
}

u16 multibus_sun1_video_device::fetch(unsigned x, unsigned y) const
{
	u16 const *const line = &m_fb[(y & 1023) * 64];
	unsigned const shift = x & 15;
	u16 const left = line[(x >> 4) & 63];
	if (!shift)
		return left;
	u16 const right = line[((x >> 4) + 1) & 63];
	return (left << shift) | (right >> (16 - shift));
}

void multibus_sun1_video_device::update(unsigned x, unsigned y)
{
	u16 *const line = &m_fb[(y & 1023) * 64];
	unsigned const width = m_width ? m_width : 16;
	for (unsigned i = 0; i < width; i++)
	{
		unsigned const px = (x + i) & 1023;
		u16 &word = line[px >> 4];
		unsigned const bit = 15 - (px & 15);
		unsigned const dst = BIT(word, bit);
		unsigned const src = BIT(m_source, 15 - i);
		unsigned const pat = BIT(m_mask, bit);
		if (BIT(m_function, (pat << 2) | (src << 1) | dst))
			word |= 1U << bit;
		else
			word &= ~(1U << bit);
	}
}

void multibus_sun1_video_device::gx_w(offs_t offset, u16 data)
{
	select(offset);

	switch (BIT(offset, 13, 2))
	{
	case 0:
		break;
	case 1:
		switch (BIT(offset, 0, 2))
		{
		case 0: m_function = data & 0xff; break;
		case 1: m_width = data & 15; break;
		case 2:
			m_control = data;
			set_irq(m_irq && (m_control & CTRL_IE));
			break;
		case 3: set_irq(false); break;
		}
		break;
	case 2:
		m_source = data;
		break;
	case 3:
		m_mask = data;
		break;
	}

	if (BIT(offset, 15))
	{
		unsigned const pair = BIT(offset, 11, 2);
		update(m_x[pair], m_y[pair]);
	}
}

u16 multibus_sun1_video_device::gx_r(offs_t offset)
{
	if (machine().side_effects_disabled())
		return m_read;

	select(offset);

	unsigned const pair = BIT(offset, 11, 2);
	u16 const pixels = fetch(m_x[pair], m_y[pair]);

	switch (BIT(offset, 13, 2))
	{
	case 1:
		if (BIT(offset, 0, 2) == 3)
			set_irq(false);
		break;
	case 2:
		m_source = pixels;
		break;
	case 3:
		// the mask is aligned to the word, not to X
		m_mask = m_fb[(m_y[pair] & 1023) * 64 + ((m_x[pair] >> 4) & 63)];
		break;
	}

	// the bus gets the Source register, through a latch loaded by the
	// previous read
	u16 const data = m_read;
	m_read = m_source;
	return data;
}

void multibus_sun1_video_device::vblank(int state)
{
	if (state && (m_control & CTRL_IE))
		set_irq(true);
}

u32 multibus_sun1_video_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	if (!(m_control & CTRL_VIDEO))
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
	{
		u16 const *const line = &m_fb[y * 64];
		u32 *const dest = &bitmap.pix(y);
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
			dest[x] = BIT(line[x >> 4], 15 - (x & 15)) ? rgb_t::white() : rgb_t::black();
	}

	return 0;
}

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(MULTIBUS_SUN1_VIDEO, device_multibus_interface, multibus_sun1_video_device, "sun1_video", "Sun-1 Graphics Board")
