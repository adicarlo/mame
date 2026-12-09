// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
 * Sun-3 Color Graphics Board (501-1116, "CG3"; SunOS device cgtwo).
 *
 * The 1152 by 900, eight bit plane VME color board of the Sun-3/160C,
 * 3/180C, 3/260C and 3/280C.  SunOS drives it and the older Sun-2 Color
 * Board (501-1014, "CG2") with one driver, cgtwo; this is the Sun-3 board
 * only.
 *
 * Source: Sun-3 Color Graphics Board Hardware Reference Manual, 800-1377-02,
 * revision 50 of 20 February 1986 ("HRM" below; page numbers are the
 * manual's).  Where it is, and that SunOS expects it there: Sun-3
 * Configuration Guide, October 1986, table 5-5 (cgtwo0 at 0x400000 in the
 * 24-bit VME space).
 *
 * The board answers in a 4 MB window (HRM 3.1, tables 3-1 and 3-3):
 *
 *   000000-0fffff  word-mode memory: eight bit planes of 128 KB, each laid
 *                  out like a monochrome frame buffer
 *   100000-1fffff  pixel-mode memory: one byte for each pixel
 *   200000-2fffff  the same memory through the RasterOp chips, addressed as
 *                  planes or as pixels by the ropmode field of the status
 *                  register
 *   300000-308fff  the eight RasterOp chips, one for each plane, 4 KB apart,
 *                  and at 308000 all of them at once
 *   309000         status register
 *   30a000         per-plane mask register (low byte)
 *   30b000         double buffering register
 *   30c000         DMA window origin
 *   30d000         DMA window width (high byte), frame count (low byte)
 *   30f000         interrupt vector (low byte)
 *   310000-3105ff  shadow color maps: red, green, blue, 256 words each
 *
 * A RasterOp chip (HRM 4.1, 4.2) combines a source, the destination and a
 * pattern, sixteen bits at a time, by any of the 256 functions of three
 * bits, and writes the result to its plane.  The source comes through a
 * two-word FIFO and a shifter so that it can be lined up with the
 * destination; the first and last words of a line are clipped by two masks,
 * counted off by the width and opcount registers.  The eight ropmodes (HRM
 * table 3-7) say whether an access to RasterOp memory is to plane words or
 * to pixels, and whether a read or a write loads the source and the
 * destination.
 *
 * The color maps the host reads and writes are shadows.  The maps that
 * drive the DACs are copied from them (or to them) during vertical retrace
 * while either update_ecmap bit is set (HRM 4.3).
 *
 * The board interrupts on VME level 4 at the start of vertical retrace
 * while inten is set, and keeps interrupting until inten is cleared (HRM
 * 4.4).
 *
 * Not modelled:
 *  - the second megabyte of memory for double buffering and the DMA window
 *    that comes with it (HRM 2.4, 4.5, 4.6: "some color boards"; the
 *    501-1116 is listed as single buffered in the Sun-3 Hardware
 *    Configuration Guide, November 1989).  The register is there, since the
 *    color map bits are in it; nowrite_a works, the set B bits do nothing.
 *  - the jumpers: 2 MB decoding, 32-bit addressing, another base address,
 *    the 1024 by 1024 monitor, the seven flag jumpers (their settings are in
 *    Sun Configuration Procedures, 813-2000, which we do not have).  The
 *    board is as shipped: 4 MB at 0x400000 in the 24-bit space, flags 0.
 *  - the three-board 24-bit configuration (HRM 4.7).
 *  - fast_read, and the timing of anything.
 *
 * Where the manual disagrees with itself, and what was chosen:
 *  - Source FIFO: table 3-4 calls source 2 the least significant word;
 *    section 4.2 and the header file call source 1 the right-hand word.
 *    Section 4.2's account is used, read together with the programming
 *    example in 5.3, which only works if the shifter takes the sixteen bits
 *    starting "shift" places above the right-hand end, and the older word
 *    when the shift is zero.
 *  - Masks: table 3-4 has mask 1 enabled when opcount is zero and mask 2
 *    when it equals the width; section 4.2 has it the other way round, and
 *    the example loads the left-hand mask into mask 1.  Section 4.2 is used.
 *  - Frame count: table 3-3 has it at 30d001; the header file gives it 4 KB
 *    of its own after the width register, which puts it at 30e000.  It
 *    answers at both.
 *  - The last RasterOp register, for applications: 0x1a in table 3-4, the
 *    sixteenth word (0x1e) in the header file.  Both are kept, separately.
 *
 * Inferred, the manual being silent:
 *  - the monitor timing beyond 1152 by 900 at 66 Hz and the "92.94 MHz"
 *    clock (HRM 4.7): the 92.9405 MHz crystal of Sun's other 1152 by 900
 *    frame buffers and 1504 by 937 in all, which gives 65.95 Hz.
 *  - in the pixel ropmodes, the destination register is loaded with the
 *    sixteen pixels' worth of the plane around the addressed pixel, and the
 *    result is taken from the same bit positions.
 *  - a pixel at an even address goes with the odd-numbered bits of the
 *    source register (bit 15 is the leftmost pixel of sixteen), which is
 *    what the description of a word transfer says and what the description
 *    of a byte transfer contradicts.
 *  - a write to the destination register itself does not count a word off;
 *    the "manual load destination" register does.
 *  - in the ropmodes that load the source registers from the frame buffer
 *    (PRRWRD, PWRWRD), a write to a source register loads each chip with
 *    its own plane's word of the last frame buffer read.  SunOS's pixrect
 *    library primes the FIFO for a screen-to-screen copy with "source 1 =
 *    the first source word", the same statement as in the manual's example
 *    (5.3) but with the word read from the frame buffer; the word on the
 *    data bus is plane 0's alone, and the copy comes out right only if the
 *    other chips do not take it.
 *  - with the color maps coupled (update_ecmap), reads of the shadow maps
 *    still return their contents.
 *  - the per-plane mask is not applied to word-mode memory.
 */

#include "emu.h"
#include "sun_cg.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum : u16
{
	ST_VIDEO_ENAB   = 0x0001,
	ST_UPDATE_ECMAP = 0x0002,
	ST_INTEN        = 0x0004,
	ST_ROPMODE      = 0x0038,
	ST_INPEND       = 0x0040, // read only
	ST_RETRACE      = 0x0080, // read only
	ST_RESOLUTION   = 0x0100, // read only: 0 = 1152 x 900
	ST_FLAGS        = 0xfe00, // read only jumpers

	ST_WRITABLE     = ST_VIDEO_ENAB | ST_UPDATE_ECMAP | ST_INTEN | ST_ROPMODE,
};

enum : u16
{
	DB_UPDATE_ECMAP = 0x0100,
	DB_WAIT         = 0x0200,
	DB_FAST_READ    = 0x0400,
	DB_READ_ECMAP   = 0x0800,
	DB_NOWRITE_A    = 0x1000,
	DB_NOWRITE_B    = 0x2000,
	DB_READ_B       = 0x4000,
	DB_DISPLAY_B    = 0x8000,
};

// ropmode: HRM table 3-7 and the table after it
constexpr bool rop_pixel(unsigned mode)       { return BIT(mode, 0); }       // pixels, not plane words
constexpr bool rop_broadcast(unsigned mode)   { return (mode & 5) == 5; }    // PRWPIX, PWWPIX: 8 or 16 pixels
constexpr bool rop_read_dest(unsigned mode)   { return mode == 0 || mode == 1 || mode == 4 || mode == 5; }
constexpr bool rop_read_source(unsigned mode) { return mode == 4 || mode == 6; }
constexpr bool rop_write_dest(unsigned mode)  { return mode == 2 || mode == 3 || mode == 6 || mode == 7; }
constexpr bool rop_write_source(unsigned mode){ return mode != 4 && mode != 6; }

constexpr unsigned WIDTH = 1152;
constexpr unsigned HEIGHT = 900;
constexpr unsigned PLANE_WORDS = 0x10000; // 128 KB

} // anonymous namespace

DEFINE_DEVICE_TYPE(VME_SUN3_COLOR, vme_sun3_color_device, "vme_sun3_color", "Sun-3 Color Graphics Board (501-1116)")

vme_sun3_color_device::vme_sun3_color_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_SUN3_COLOR, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_screen(*this, "screen")
{
}

void vme_sun3_color_device::device_add_mconfig(machine_config &config)
{
	SCREEN(config, m_screen);
	m_screen->set_raw(92.9405_MHz_XTAL, 1504, 0, WIDTH, 937, 0, HEIGHT);
	m_screen->set_screen_update(FUNC(vme_sun3_color_device::screen_update));
	m_screen->screen_vblank().set(FUNC(vme_sun3_color_device::vblank_w));

	vme_iack().set(FUNC(vme_sun3_color_device::iack_r));
}

void vme_sun3_color_device::device_start()
{
	for (unsigned i = 0; i < 8; i++)
	{
		m_plane[i] = make_unique_clear<u16 []>(PLANE_WORDS);
		save_pointer(NAME(m_plane[i]), PLANE_WORDS, i);
	}

	// bit 7 of a plane's byte is the leftmost of its eight pixels, which is
	// the most significant byte here
	for (unsigned i = 0; i < 256; i++)
	{
		u64 spread = 0;
		for (unsigned bit = 0; bit < 8; bit++)
			if (BIT(i, bit))
				spread |= u64(1) << (bit * 8);
		m_spread[i] = spread;
	}

	std::fill(std::begin(m_ropc), std::end(m_ropc), ropc());
	m_status = 0;
	m_ppmask = 0;
	m_doublebuf = 0;
	m_framecnt = 0;
	m_vector = 0;
	for (unsigned i = 0; i < 3; i++)
	{
		std::fill(std::begin(m_ttl_cmap[i]), std::end(m_ttl_cmap[i]), 0);
		std::fill(std::begin(m_ecl_cmap[i]), std::end(m_ecl_cmap[i]), 0);
	}
	m_cmap_update = false;
	m_irq = false;
	m_wait_frames = 0;
	std::fill(std::begin(m_read_data), std::end(m_read_data), 0);

	save_item(NAME(m_read_data));
	save_item(STRUCT_MEMBER(m_ropc, dest));
	save_item(STRUCT_MEMBER(m_ropc, source1));
	save_item(STRUCT_MEMBER(m_ropc, source2));
	save_item(STRUCT_MEMBER(m_ropc, pattern));
	save_item(STRUCT_MEMBER(m_ropc, mask1));
	save_item(STRUCT_MEMBER(m_ropc, mask2));
	save_item(STRUCT_MEMBER(m_ropc, shift));
	save_item(STRUCT_MEMBER(m_ropc, op));
	save_item(STRUCT_MEMBER(m_ropc, width));
	save_item(STRUCT_MEMBER(m_ropc, opcount));
	save_item(STRUCT_MEMBER(m_ropc, x13));
	save_item(STRUCT_MEMBER(m_ropc, x15));
	save_item(STRUCT_MEMBER(m_ropc, first));
	save_item(STRUCT_MEMBER(m_ropc, last));
	save_item(NAME(m_status));
	save_item(NAME(m_ppmask));
	save_item(NAME(m_doublebuf));
	save_item(NAME(m_framecnt));
	save_item(NAME(m_vector));
	save_item(NAME(m_ttl_cmap));
	save_item(NAME(m_ecl_cmap));
	save_item(NAME(m_cmap_update));
	save_item(NAME(m_irq));
	save_item(NAME(m_wait_frames));
}

void vme_sun3_color_device::device_reset()
{
	// the status and double buffering registers are cleared by a bus reset
	// (HRM 3.2)
	m_status = 0;
	m_doublebuf = 0;
	m_cmap_update = false;
	m_wait_frames = 0;
	set_irq(false);

	// A24, supervisor and user, data and program; the base is 4 MB
	for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3d, vme::AM_3e })
		vme_space(am).install_device(0x400000, 0x7fffff, *this, &vme_sun3_color_device::vme_map);
}

void vme_sun3_color_device::vme_map(address_map &map)
{
	map(0x000000, 0x0fffff).rw(FUNC(vme_sun3_color_device::word_r), FUNC(vme_sun3_color_device::word_w));
	map(0x100000, 0x1fffff).rw(FUNC(vme_sun3_color_device::pixel_r), FUNC(vme_sun3_color_device::pixel_w));
	map(0x200000, 0x2fffff).rw(FUNC(vme_sun3_color_device::rop_r), FUNC(vme_sun3_color_device::rop_w));
	map(0x300000, 0x308fff).rw(FUNC(vme_sun3_color_device::ropc_r), FUNC(vme_sun3_color_device::ropc_w));
	map(0x309000, 0x30ffff).rw(FUNC(vme_sun3_color_device::control_r), FUNC(vme_sun3_color_device::control_w));
	map(0x310000, 0x3105ff).rw(FUNC(vme_sun3_color_device::cmap_r), FUNC(vme_sun3_color_device::cmap_w));
}

/*
 * The frame buffer.  A plane word holds sixteen pixels' worth of one bit
 * plane, the leftmost in bit 15; pixel p is in word p / 16.
 */

u16 vme_sun3_color_device::word_r(offs_t offset)
{
	return m_plane[offset >> 16][offset & (PLANE_WORDS - 1)];
}

void vme_sun3_color_device::word_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (!(m_doublebuf & DB_NOWRITE_A))
		COMBINE_DATA(&m_plane[offset >> 16][offset & (PLANE_WORDS - 1)]);
}

// two pixels, the left one in the high byte
u16 vme_sun3_color_device::get_pixels(offs_t word) const
{
	offs_t const index = word >> 3;
	unsigned const bit = 14 - ((word & 7) << 1);
	u16 data = 0;
	for (unsigned plane = 0; plane < 8; plane++)
	{
		if (BIT(m_ppmask, plane))
		{
			unsigned const pair = BIT(m_plane[plane][index], bit, 2);
			data |= (BIT(pair, 1) << (8 + plane)) | (BIT(pair, 0) << plane);
		}
	}
	return data;
}

void vme_sun3_color_device::put_pixels(offs_t word, u16 data, u16 mem_mask)
{
	if (m_doublebuf & DB_NOWRITE_A)
		return;

	offs_t const index = word >> 3;
	unsigned const bit = 14 - ((word & 7) << 1);
	u16 const enable = ((ACCESSING_BITS_8_15 ? 2 : 0) | (ACCESSING_BITS_0_7 ? 1 : 0)) << bit;
	for (unsigned plane = 0; plane < 8; plane++)
	{
		if (BIT(m_ppmask, plane))
		{
			u16 const bits = ((BIT(data, 8 + plane) << 1) | BIT(data, plane)) << bit;
			m_plane[plane][index] = (m_plane[plane][index] & ~enable) | (bits & enable);
		}
	}
}

u16 vme_sun3_color_device::pixel_r(offs_t offset)
{
	return get_pixels(offset);
}

void vme_sun3_color_device::pixel_w(offs_t offset, u16 data, u16 mem_mask)
{
	put_pixels(offset, data, mem_mask);
}

/*
 * A RasterOp chip.
 */

// The destination register is loaded.  This is what counts the words of a
// line off: the word loaded while opcount equals the width is the first,
// and gets mask 1; the one loaded when it has reached zero is the last, gets
// mask 2, and starts the count again.  With a width of zero both apply.
void vme_sun3_color_device::ropc::load_dest(u16 data)
{
	dest = data;
	first = opcount == width;
	last = opcount == 0;
	if (last)
		opcount = width;
	else
		opcount--;
}

// A word goes into the source FIFO, pushing the word that was there into the
// other half: in from the right with the direction bit set, from the left
// with it clear.  In the pixel modes only every other bit is loaded.
void vme_sun3_color_device::ropc::load_source(u16 data, u16 mask)
{
	if (BIT(shift, 8))
	{
		source2 = source1;
		source1 = (source1 & ~mask) | (data & mask);
	}
	else
	{
		source1 = source2;
		source2 = (source2 & ~mask) | (data & mask);
	}
}

// the sixteen bits of the FIFO the shifter picks out
u16 vme_sun3_color_device::ropc::source() const
{
	unsigned count = shift & 15;
	if (!count && BIT(shift, 8))
		count = 16;
	return u16(((u32(source2) << 16) | source1) >> count);
}

// The function register is a lookup table: bit (pattern, source,
// destination) of it is the result for those three bits.
u16 vme_sun3_color_device::ropc::output() const
{
	u16 const src = source();
	u16 result = 0;
	for (unsigned index = 0; index < 8; index++)
	{
		if (BIT(op, index))
		{
			result |=
					(BIT(index, 2) ? pattern : ~pattern) &
					(BIT(index, 1) ? src : ~src) &
					(BIT(index, 0) ? dest : ~dest);
		}
	}

	// a mask bit keeps the destination's bit
	if (first)
		result = (result & ~mask1) | (dest & mask1);
	if (last)
		result = (result & ~mask2) | (dest & mask2);
	return result;
}

// The source bits for one plane from a pixel-mode transfer: the plane's bit
// of the left pixel (the high byte) in the odd-numbered bits, that of the
// right pixel in the even-numbered ones.
u16 vme_sun3_color_device::pixel_source(u16 data, unsigned plane)
{
	return (BIT(data, 8 + plane) ? 0xaaaa : 0) | (BIT(data, plane) ? 0x5555 : 0);
}

void vme_sun3_color_device::rop_load_dest(offs_t word)
{
	for (unsigned plane = 0; plane < 8; plane++)
		if (BIT(m_ppmask, plane))
			m_ropc[plane].load_dest(m_plane[plane][word]);
}

void vme_sun3_color_device::rop_write(offs_t word, u16 enable)
{
	if (m_doublebuf & DB_NOWRITE_A)
		return;

	for (unsigned plane = 0; plane < 8; plane++)
	{
		if (BIT(m_ppmask, plane))
		{
			u16 const result = m_ropc[plane].output();
			m_plane[plane][word] = (m_plane[plane][word] & ~enable) | (result & enable);
		}
	}
}

u16 vme_sun3_color_device::rop_r(offs_t offset, u16 mem_mask)
{
	unsigned const mode = BIT(m_status, 3, 3);
	bool const pixel = rop_pixel(mode);
	offs_t const word = pixel ? (offset >> 3) : (offset & (PLANE_WORDS - 1));

	u16 const data = pixel ? get_pixels(offset) : m_plane[offset >> 16][word];
	LOG("rop_r mode %u %06x & %04x = %04x\n", mode, 0x200000 + (offset << 1), mem_mask, data);
	if (!machine().side_effects_disabled())
	{
		if (rop_read_source(mode))
		{
			for (unsigned plane = 0; plane < 8; plane++)
			{
				if (BIT(m_ppmask, plane))
				{
					m_read_data[plane] = m_plane[plane][word];
					m_ropc[plane].load_source(m_read_data[plane]);
				}
			}
		}
		if (rop_read_dest(mode))
			rop_load_dest(word);
	}
	return data;
}

void vme_sun3_color_device::rop_w(offs_t offset, u16 data, u16 mem_mask)
{
	unsigned const mode = BIT(m_status, 3, 3);
	bool const pixel = rop_pixel(mode);
	offs_t const word = pixel ? (offset >> 3) : (offset & (PLANE_WORDS - 1));

	LOG("rop_w mode %u %06x = %04x & %04x\n", mode, 0x200000 + (offset << 1), data, mem_mask);
	// a byte is on both halves of the data bus
	if (!ACCESSING_BITS_8_15)
		data = (data & 0x00ff) | (data << 8);
	else if (!ACCESSING_BITS_0_7)
		data = (data & 0xff00) | (data >> 8);

	// the hidden read
	if (rop_write_dest(mode))
		rop_load_dest(word);

	if (rop_write_source(mode))
	{
		for (unsigned plane = 0; plane < 8; plane++)
		{
			if (BIT(m_ppmask, plane))
			{
				if (!pixel)
					m_ropc[plane].load_source(data);
				else
					m_ropc[plane].load_source(pixel_source(data, plane), (ACCESSING_BITS_8_15 ? 0xaaaa : 0) | (ACCESSING_BITS_0_7 ? 0x5555 : 0));
			}
		}
	}

	if (!pixel || rop_broadcast(mode))
	{
		// a word of every plane, or the half of it a byte addresses
		rop_write(word, mem_mask);
	}
	else
	{
		// only the pixels addressed
		unsigned const bit = 14 - ((offset & 7) << 1);
		rop_write(word, ((ACCESSING_BITS_8_15 ? 2 : 0) | (ACCESSING_BITS_0_7 ? 1 : 0)) << bit);
	}
}

/*
 * The RasterOp chips' registers.  Chip 8 is all of them: a write goes to
 * every chip the per-plane mask enables, a read comes from plane 0.  The
 * upper half of each chip's 4 KB loads the source registers as a pixel-mode
 * transfer would (the header file's "prime").
 *
 * What a prime write does to the FIFO is in no document; it is taken from
 * how SunOS 3.5's pixrect library uses it, always with the direction bit
 * set and a shift of zero, where the operand is source2:
 *  - cg2_put primes source2 with the colour and writes one pixel in
 *    SRWPIX, which loads the FIFO once more before the operand is taken,
 *    so the colour has to be in source1 as well;
 *  - cg2_rop's fill primes source1 with the colour and writes the words
 *    in modes that load no source, so it has to be in source2 as well;
 *  - the driver's probe primes source1 with zero before a write whose
 *    result it reads back.
 * So a prime write sets both halves.
 */

u16 vme_sun3_color_device::ropc_r(offs_t offset)
{
	unsigned const chip = offset >> 11;
	ropc const &r = m_ropc[chip & 7];

	switch (offset & 15)
	{
	case 0x0: return r.dest;
	case 0x1: return r.source2;
	case 0x2: return r.source1;
	case 0x3: return r.pattern;
	case 0x4: return r.mask1;
	case 0x5: return r.mask2;
	case 0x6: return r.shift;
	case 0x7: return r.op;
	case 0x8: return r.width;
	case 0x9: return r.opcount;
	case 0xa: return r.output();
	case 0xd: return r.x13;
	case 0xf: return r.x15;
	}
	return 0;
}

void vme_sun3_color_device::ropc_w(offs_t offset, u16 data, u16 mem_mask)
{
	unsigned const chip = offset >> 11;
	bool const prime = BIT(offset, 10);
	bool const memory_source = rop_read_source(BIT(m_status, 3, 3));
	LOG("ropc_w chip %u%s reg %02x = %04x & %04x\n", chip, prime ? " prime" : "", (offset & 15) << 1, data, mem_mask);

	if (!ACCESSING_BITS_8_15)
		data = (data & 0x00ff) | (data << 8);
	else if (!ACCESSING_BITS_0_7)
		data = (data & 0xff00) | (data >> 8);

	for (unsigned plane = 0; plane < 8; plane++)
	{
		if ((chip == 8 || chip == plane) && BIT(m_ppmask, plane))
		{
			ropc &r = m_ropc[plane];

			// While the ropmode loads the source registers from the frame
			// buffer, that is where a write to one of them takes its data
			// from too: each chip gets its own plane's word of the last
			// read, not the one word on the data bus.
			// A prime write always takes the data bus: SunOS 3.5 primes
			// the fill colour while the last fill's ropmode, which loads
			// the sources on a read, is still set.
			u16 const src = prime ? pixel_source(data, plane) : memory_source ? m_read_data[plane] : data;
			u16 const src_mask = prime ? ((ACCESSING_BITS_8_15 ? 0xaaaa : 0) | (ACCESSING_BITS_0_7 ? 0x5555 : 0)) : memory_source ? 0xffff : mem_mask;

			switch (offset & 15)
			{
			case 0x0: COMBINE_DATA(&r.dest); break;
			case 0x1:
			case 0x2:
				// a prime write fills the whole FIFO, whichever of the
				// two registers it is addressed to
				if (prime || (offset & 15) == 0x1)
					r.source2 = (r.source2 & ~src_mask) | (src & src_mask);
				if (prime || (offset & 15) == 0x2)
					r.source1 = (r.source1 & ~src_mask) | (src & src_mask);
				break;
			case 0x3: COMBINE_DATA(&r.pattern); break;
			case 0x4: COMBINE_DATA(&r.mask1); break;
			case 0x5: COMBINE_DATA(&r.mask2); break;
			case 0x6: r.shift = data & 0x010f; break;
			case 0x7: r.op = u8(data); break;
			case 0x8: COMBINE_DATA(&r.width); break;
			case 0x9: COMBINE_DATA(&r.opcount); break;
			case 0xb: r.load_dest(data); break;
			case 0xc: r.load_source(src, src_mask); break;
			case 0xd: r.x13 = u8(data); break;
			case 0xf: r.x15 = u8(data); break;
			}
		}
	}
}

/*
 * Control registers
 */

// each register has 4 KB to itself
u16 vme_sun3_color_device::control_r(offs_t offset)
{
	switch (offset >> 11)
	{
	case 0x0: return status_r();
	case 0x1: return m_ppmask;
	case 0x2: return m_doublebuf;
	case 0x4: return m_framecnt;            // 30d001
	case 0x5: return u16(m_framecnt) << 8;  // 30e000
	case 0x6: return m_vector;
	}
	// the DMA window origin and width are write only
	return 0;
}

void vme_sun3_color_device::control_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOG("control_w %06x = %04x & %04x (%s)\n", 0x309000 + (offset << 1), data, mem_mask, machine().describe_context());
	switch (offset >> 11)
	{
	case 0x0: status_w(data, mem_mask); break;
	case 0x1: if (ACCESSING_BITS_0_7) m_ppmask = u8(data); break;
	case 0x2: doublebuf_w(data, mem_mask); break;
	case 0x6: if (ACCESSING_BITS_0_7) m_vector = u8(data); break;
	}
}

u16 vme_sun3_color_device::status_r()
{
	return m_status | (m_irq ? ST_INPEND : 0) | (m_screen->vblank() ? ST_RETRACE : 0);
}

void vme_sun3_color_device::status_w(u16 data, u16 mem_mask)
{
	u16 status = m_status;
	COMBINE_DATA(&status);
	m_status = status & ST_WRITABLE;

	// clearing inten is what ends the interrupt
	if (!(m_status & ST_INTEN))
		set_irq(false);

	// the color maps are uncoupled as soon as both update bits are clear,
	// but coupled only from the next retrace
	if (!cmap_busy())
		m_cmap_update = false;
}

void vme_sun3_color_device::doublebuf_w(u16 data, u16 mem_mask)
{
	u16 reg = m_doublebuf;
	COMBINE_DATA(&reg);

	// wait is set by writing a 1 and clears itself once a complete retrace
	// period has elapsed (HRM table 3-3): at the end of the next retrace,
	// or of the one after if the write lands inside a retrace.  SunOS
	// 4.1.1 tells the Sun-3 board from the Sun-2 one this way: it sets
	// wait, waits out any retrace in progress and then one whole retrace,
	// and takes a bit still set for a board without this register.
	bool const wait = (m_doublebuf | reg) & DB_WAIT;
	if (!(m_doublebuf & DB_WAIT) && (reg & DB_WAIT))
		m_wait_frames = m_screen->vblank() ? 2 : 1;
	m_doublebuf = (reg & 0xfd00) | (wait ? DB_WAIT : 0);

	if (!cmap_busy())
		m_cmap_update = false;
}

bool vme_sun3_color_device::cmap_busy() const
{
	return (m_status & ST_UPDATE_ECMAP) || (m_doublebuf & DB_UPDATE_ECMAP);
}

// entry n of a map is the low byte of word n
u16 vme_sun3_color_device::cmap_r(offs_t offset)
{
	return m_ttl_cmap[offset >> 8][offset & 0xff];
}

void vme_sun3_color_device::cmap_w(offs_t offset, u16 data, u16 mem_mask)
{
	// the host cannot write the shadow maps while they are coupled to the
	// DACs' maps
	if (ACCESSING_BITS_0_7 && !m_cmap_update)
		m_ttl_cmap[offset >> 8][offset & 0xff] = u8(data);
}

void vme_sun3_color_device::vblank_w(int state)
{
	if (state)
	{
		m_framecnt++;

		m_cmap_update = cmap_busy();
		if (m_cmap_update)
		{
			if (m_doublebuf & DB_READ_ECMAP)
				std::copy_n(&m_ecl_cmap[0][0], sizeof(m_ecl_cmap), &m_ttl_cmap[0][0]);
			else
				std::copy_n(&m_ttl_cmap[0][0], sizeof(m_ttl_cmap), &m_ecl_cmap[0][0]);
		}

		if (m_status & ST_INTEN)
			set_irq(true);
	}
	else if (m_wait_frames && !--m_wait_frames)
	{
		m_doublebuf &= ~DB_WAIT;
	}
}

void vme_sun3_color_device::set_irq(bool irq)
{
	if (irq != m_irq)
	{
		m_irq = irq;
		vme_irq_w<4>(!irq);
	}
}

u8 vme_sun3_color_device::iack_r()
{
	return m_vector;
}

u32 vme_sun3_color_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	if (!(m_status & ST_VIDEO_ENAB))
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	rgb_t pens[256];
	for (unsigned i = 0; i < 256; i++)
		pens[i] = rgb_t(m_ecl_cmap[0][i], m_ecl_cmap[1][i], m_ecl_cmap[2][i]);

	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		u32 *pix = &bitmap.pix(y);
		offs_t const line = y * (WIDTH / 16);
		for (unsigned x = 0; x < WIDTH / 16; x++)
		{
			// sixteen pixels: the left eight from the planes' high bytes
			u64 left = 0, right = 0;
			for (unsigned plane = 0; plane < 8; plane++)
			{
				u16 const data = m_plane[plane][line + x];
				left |= m_spread[data >> 8] << plane;
				right |= m_spread[data & 0xff] << plane;
			}
			for (int bit = 56; bit >= 0; bit -= 8)
				*pix++ = pens[u8(left >> bit)];
			for (int bit = 56; bit >= 0; bit -= 8)
				*pix++ = pens[u8(right >> bit)];
		}
	}
	return 0;
}
