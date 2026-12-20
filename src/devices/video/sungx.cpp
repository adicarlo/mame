// license:BSD-3-Clause
// copyright-holders:Ryan Holtz, Adam Di Carlo
/***************************************************************************

    Sun GX ("LEGO") graphics accelerator

    The chips behind the cgsix frame buffers: an 8-bit color frame buffer
    with hardware for lines, polygons, text, block copies, 2D and 3D
    transformation, and a 32x32 cursor.

    FHC     configuration
    THC     video timing, retrace interrupt, cursor
    FBC     drawing
    TEC     transformation of coordinates on their way to the FBC

    No Sun manual for these chips has turned up.  Register layouts are from
    the cg6reg.h, cg6fbc.h, cg6tec.h and cg6thc.h headers that Sun
    contributed to X11R4; behavior is derived from the software that uses
    them: the X11R6 server's sunGX.c, NetBSD's cgsix.c, and from SunOS 4.1.1
    the kernel driver, libpixrect and the OpenWindows 2.0 server.

    Drawing: vertices go to X0-Y3 (see set_vertex_x), and reading the draw
    status register draws the primitive written last.  Bit 31 of what is
    read means that the hardware can't draw it and the software must.

    In the mode and rasterop registers, a two-bit field written as 0 keeps
    its previous value.

    Inferred, not documented:
    - overlapping polygons include all their edges, non-overlapping ones
      leave out the right and bottom edges (sunGX.c writes rectangles with
      exclusive ends for one and inclusive ends for the other)
    - a quadrilateral that crosses itself, or that has more than two edges
      on one line of the screen, is refused
    - which pixels a diagonal line passes through
    - the TEC clip limits; that it drops the fraction of a pixel, which
      makes the OpenWindows server's transformed lines and polygons match
      those it draws in software on a cgfour; and that relative coordinates
      build on the previous result without the matrix's translation
    - the order of the TEC matrix multiply, from the 3D surface that Sun's
      cg6test draws: its first matrix centers the surface and the second
      rotates it; and the second and third command registers

    Not implemented: antialiased ("linear" and "unplot") rasterops, high
    resolution monochrome, the second frame buffer of double buffered boards.

***************************************************************************/

#include "emu.h"
#include "sungx.h"

#include "corefloat.h"
#include "endianness.h"

#include <algorithm>
#include <cmath>

#define LOG_UNIMPLEMENTED   (1U << 1)
#define LOG_CONFIG          (1U << 2)
#define LOG_DRAW            (1U << 3)
#define LOG_TEC             (1U << 4)

#define VERBOSE (0)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(SUN_GX, sun_gx_device, "sun_gx", "Sun GX Graphics Accelerator")

namespace {

enum : unsigned { FHC, THC, FBC, TEC };
constexpr char const *CHIP_NAMES[4] = { "FHC", "THC", "FBC", "TEC" };

// FHC configuration register
constexpr u32 CONFIG_WRITE_MASK     = 0x000f3fff;
constexpr u32 CONFIG_1152           = 0x00000800;

// THC miscellaneous register
constexpr u32 THC_REVISION          = 0x00010000;
constexpr u32 THC_RESET             = 0x00001000;
constexpr u32 THC_VIDEO             = 0x00000400;
constexpr u32 THC_SYNC              = 0x00000200;
constexpr u32 THC_VSYNC             = 0x00000100;
constexpr u32 THC_INT_ENABLE        = 0x00000020;
constexpr u32 THC_INT               = 0x00000010;
constexpr u32 THC_STORED            = 0x000014cf;

// FBC registers
enum : unsigned
{
	FBC_CONFIG      = 0x000 / 4,
	FBC_MODE        = 0x004 / 4,
	FBC_CLIP_CHECK  = 0x008 / 4,
	FBC_STATUS      = 0x010 / 4,
	FBC_DRAW_STATUS = 0x014 / 4,
	FBC_BLIT_STATUS = 0x018 / 4,
	FBC_FONT        = 0x01c / 4,
	FBC_X0          = 0x080 / 4,
	FBC_Y0          = 0x084 / 4,
	FBC_X1          = 0x090 / 4,
	FBC_Y1          = 0x094 / 4,
	FBC_X2          = 0x0a0 / 4,
	FBC_Y2          = 0x0a4 / 4,
	FBC_X3          = 0x0b0 / 4,
	FBC_Y3          = 0x0b4 / 4,
	FBC_OFFSET_X    = 0x0c0 / 4,
	FBC_OFFSET_Y    = 0x0c4 / 4,
	FBC_INC_X       = 0x0d0 / 4,
	FBC_INC_Y       = 0x0d4 / 4,
	FBC_CLIP_MIN_X  = 0x0e0 / 4,
	FBC_CLIP_MIN_Y  = 0x0e4 / 4,
	FBC_CLIP_MAX_X  = 0x0f0 / 4,
	FBC_CLIP_MAX_Y  = 0x0f4 / 4,
	FBC_FCOLOR      = 0x100 / 4,
	FBC_BCOLOR      = 0x104 / 4,
	FBC_RASTEROP    = 0x108 / 4,
	FBC_PLANE_MASK  = 0x10c / 4,
	FBC_PIXEL_MASK  = 0x110 / 4,
	FBC_PATT_ALIGN  = 0x11c / 4,
	FBC_PATTERN     = 0x120 / 4
};

// FBC mode register
constexpr u32 MODE_FIELDS           = 0x0012aa80; // low bits of the two-bit fields
constexpr u32 MODE_STORED           = 0x0037ffc0;
constexpr u32 MODE_VBLANK           = 0x00080000;
constexpr u32 MODE_INDEX_MODIFY     = 0x00000040;
constexpr u32 MODE_INDEX            = 0x00000030;
constexpr u32 MODE_DATA             = 0x00060000;
constexpr u32 MODE_DATA_COLOR1      = 0x00040000;
constexpr u32 MODE_DATA_HRMONO      = 0x00060000;
constexpr u32 MODE_DRAW             = 0x00018000;
constexpr u32 MODE_DRAW_PICK        = 0x00010000;

// FBC rasterop register
constexpr u32 ROP_FIELDS            = 0x55400000; // low bits of the two-bit fields
constexpr u32 ROP_WRITE_MASK        = 0xffc3ffff;
constexpr u32 ROP_UNPLOT            = 0x00010000;
constexpr u32 ROP_LINEAR            = 0x00020000;
constexpr u32 ROP_ATTR              = 0x00c00000;
constexpr u32 ROP_ATTR_UNSUPPORTED  = 0x00400000;
constexpr u32 ROP_POLYGON           = 0x03000000;
constexpr u32 ROP_POLYGON_OVERLAP   = 0x01000000;

// FBC status registers
constexpr u32 STATUS_EXCEPTION      = 0x80000000; // on writing, clear the accumulated bits
constexpr u32 STATUS_TEC_EXCEPTION  = 0x40000000;
constexpr u32 STATUS_UNSUPPORTED    = 0x02000000;
constexpr u32 STATUS_HRMONO         = 0x01000000;
constexpr u32 STATUS_PICK           = 0x00100000;
constexpr u32 STATUS_TEC_HIDDEN     = 0x00040000;
constexpr u32 STATUS_TEC_INTERSECT  = 0x00020000;
constexpr u32 STATUS_TEC_VISIBLE    = 0x00010000;
constexpr u32 STATUS_TEC            = STATUS_TEC_EXCEPTION | STATUS_TEC_HIDDEN | STATUS_TEC_INTERSECT | STATUS_TEC_VISIBLE;
constexpr u32 STATUS_HARDWARE       = 0x00000010;
constexpr u32 STATUS_SOFTWARE       = 0x00000008;
constexpr u32 STATUS_HIDDEN         = 0x00000004;
constexpr u32 STATUS_INTERSECT      = 0x00000002;
constexpr u32 STATUS_VISIBLE        = 0x00000001;
constexpr unsigned STATUS_BLIT_SHIFT     = 10; // hardware and software
constexpr unsigned STATUS_BLIT_SRC_SHIFT = 11;
constexpr unsigned STATUS_BLIT_DST_SHIFT = 8;

// TEC matrix register
constexpr u32 TEC_MATRIX_DIVIDE     = 0x00008000;
constexpr u32 TEC_MATRIX_AUTOLOAD   = 0x00004000; // pass the result on to the FBC
constexpr u32 TEC_MATRIX_H          = 0x00002000;
constexpr u32 TEC_MATRIX_4_ROWS     = 0x00000400;

// TEC viewport register
constexpr u32 TEC_VIEWPORT_MULTIPLY = 0x00001000;
constexpr u32 TEC_VIEWPORT_3D       = 0x00000100;

// TEC clip register
constexpr u32 TEC_CLIP_EXCEPTION    = 0x80000000;
constexpr u32 TEC_CLIP_HIDDEN       = 0x40000000;
constexpr u32 TEC_CLIP_INTERSECT    = 0x20000000;
constexpr u32 TEC_CLIP_VISIBLE      = 0x10000000;
constexpr u32 TEC_CLIP_ENABLE       = 0x01000000;

// how numbers look on the bus to the TEC
enum : unsigned { TEC_INTEGER, TEC_FIXED, TEC_FLOAT, TEC_INTERNAL_HIGH = 4, TEC_INTERNAL_LOW };

// TEC data registers that the coordinates pass through
enum : unsigned { TEC_IN = 0, TEC_OUT = 4, TEC_SCREEN = 8 };

} // anonymous namespace


sun_gx_device::sun_gx_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN_GX, tag, owner, clock)
	, m_screen(*this, finder_base::DUMMY_TAG)
	, m_ramdac(*this, finder_base::DUMMY_TAG)
	, m_irq(*this)
	, m_id(0)
	, m_revision(0)
	, m_vram_size(0)
{
}

void sun_gx_device::device_start()
{
	m_vram = make_unique_clear<u32[]>(m_vram_size / 4);
	std::fill(std::begin(m_cursor_ram), std::end(m_cursor_ram), 0);
	std::fill(std::begin(m_timing), std::end(m_timing), 0);
	std::fill(std::begin(m_fbc), std::end(m_fbc), 0);
	std::fill(std::begin(m_tec_data), std::end(m_tec_data), 0.0);
	std::fill(std::begin(m_tec_command), std::end(m_tec_command), 0);
	m_thc_misc = 0;
	m_cursor_address = 0;

	save_pointer(NAME(m_vram), m_vram_size / 4);
	save_item(NAME(m_config));
	save_item(NAME(m_timing));
	save_item(NAME(m_thc_misc));
	save_item(NAME(m_cursor_address));
	save_item(NAME(m_cursor_ram));
	save_item(NAME(m_fbc));
	save_item(NAME(m_status));
	save_item(NAME(m_primitive));
	save_item(NAME(m_tec_matrix));
	save_item(NAME(m_tec_clip));
	save_item(NAME(m_tec_viewport));
	save_item(NAME(m_tec_command));
	save_item(NAME(m_tec_data));
}

void sun_gx_device::device_reset()
{
	m_config = CONFIG_1152;
	m_thc_misc = 0;
	m_status = 0;
	m_primitive = POINT;
	m_tec_matrix = 0;
	m_tec_clip = 0;
	m_tec_viewport = 0;
	update_irq();
}


//**************************************************************************
//  ADDRESS MAPS
//**************************************************************************

void sun_gx_device::fhc_map(address_map &map)
{
	map(0x000, 0xfff).rw(FUNC(sun_gx_device::unknown_r<FHC>), FUNC(sun_gx_device::unknown_w<FHC>));
	map(0x000, 0x003).rw(FUNC(sun_gx_device::config_r), FUNC(sun_gx_device::config_w));
}

void sun_gx_device::thc_map(address_map &map)
{
	map(0x000, 0xfff).rw(FUNC(sun_gx_device::unknown_r<THC>), FUNC(sun_gx_device::unknown_w<THC>));
	map(0x800, 0x817).rw(FUNC(sun_gx_device::timing_r), FUNC(sun_gx_device::timing_w));
	map(0x818, 0x81b).rw(FUNC(sun_gx_device::thc_misc_r), FUNC(sun_gx_device::thc_misc_w));
	map(0x8fc, 0x8ff).rw(FUNC(sun_gx_device::cursor_address_r), FUNC(sun_gx_device::cursor_address_w));
	map(0x900, 0x9ff).rw(FUNC(sun_gx_device::cursor_ram_r), FUNC(sun_gx_device::cursor_ram_w));
}

void sun_gx_device::fbc_map(address_map &map)
{
	map(0x000, 0xfff).rw(FUNC(sun_gx_device::unknown_r<FBC>), FUNC(sun_gx_device::unknown_w<FBC>));
	map(0x000, 0x13f).rw(FUNC(sun_gx_device::fbc_r), FUNC(sun_gx_device::fbc_w));
	map(0x800, 0x93f).rw(FUNC(sun_gx_device::fbc_vertex_r), FUNC(sun_gx_device::fbc_vertex_w));
}

void sun_gx_device::tec_map(address_map &map)
{
	map(0x000, 0xfff).rw(FUNC(sun_gx_device::unknown_r<TEC>), FUNC(sun_gx_device::unknown_w<TEC>));
	map(0x000, 0x01f).rw(FUNC(sun_gx_device::tec_r), FUNC(sun_gx_device::tec_w));
	map(0x100, 0x1ff).rw(FUNC(sun_gx_device::tec_data_r), FUNC(sun_gx_device::tec_data_w));
	map(0x800, 0x93f).rw(FUNC(sun_gx_device::tec_vertex_r<TEC_INTEGER>), FUNC(sun_gx_device::tec_vertex_w<TEC_INTEGER>));
	map(0xa00, 0xb3f).rw(FUNC(sun_gx_device::tec_vertex_r<TEC_FIXED>), FUNC(sun_gx_device::tec_vertex_w<TEC_FIXED>));
	map(0xc00, 0xd3f).rw(FUNC(sun_gx_device::tec_vertex_r<TEC_FLOAT>), FUNC(sun_gx_device::tec_vertex_w<TEC_FLOAT>));
}

// the rest of each page answers, as the board decodes whole pages
template <unsigned Chip>
u32 sun_gx_device::unknown_r(offs_t offset, u32 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_UNIMPLEMENTED, "%s: %s read %03x & %08x\n", machine().describe_context(), CHIP_NAMES[Chip], offset << 2, mem_mask);
	return 0;
}

template <unsigned Chip>
void sun_gx_device::unknown_w(offs_t offset, u32 data, u32 mem_mask)
{
	LOGMASKED(LOG_UNIMPLEMENTED, "%s: %s write %03x = %08x & %08x\n", machine().describe_context(), CHIP_NAMES[Chip], offset << 2, data, mem_mask);
}

u32 sun_gx_device::vram_r(offs_t offset)
{
	return m_vram[offset];
}

void sun_gx_device::vram_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&m_vram[offset]);
}


//**************************************************************************
//  FHC: CONFIGURATION
//**************************************************************************

u32 sun_gx_device::config_r()
{
	return (u32(m_id) << 24) | (u32(m_revision) << 20) | m_config;
}

void sun_gx_device::config_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&m_config);
	m_config &= CONFIG_WRITE_MASK;
	LOGMASKED(LOG_CONFIG, "%s: config %05x, %u pixels per line\n", machine().describe_context(), m_config, stride());
}

unsigned sun_gx_device::stride() const
{
	static constexpr unsigned WIDTHS[4] = { 1024, 1152, 1280, 1600 };
	return WIDTHS[BIT(m_config, 11, 2)];
}


//**************************************************************************
//  THC: VIDEO TIMING AND CURSOR
//**************************************************************************

u32 sun_gx_device::timing_r(offs_t offset)
{
	// the second register also has the current line
	if (offset == 1)
		return (m_timing[1] & 0xffff0000) | (m_screen->vpos() & 0x7ff);
	return m_timing[offset];
}

void sun_gx_device::timing_w(offs_t offset, u32 data, u32 mem_mask)
{
	// the screen keeps the timing the board's crystal and monitor call for
	COMBINE_DATA(&m_timing[offset]);
}

u32 sun_gx_device::thc_misc_r()
{
	u32 data = m_thc_misc | THC_REVISION;
	if (m_screen->vblank())
		data |= THC_VSYNC;
	if (m_screen->vblank() || m_screen->hblank())
		data |= THC_SYNC;
	return data;
}

void sun_gx_device::thc_misc_w(offs_t offset, u32 data, u32 mem_mask)
{
	u32 const stored = THC_STORED & mem_mask;
	m_thc_misc = (m_thc_misc & ~stored) | (data & stored);

	// the two interrupt bits are a command: 0 is no change, 1 clears, 2 enables
	data &= mem_mask;
	if (data & THC_INT)
		m_thc_misc &= ~(THC_INT | THC_INT_ENABLE);
	if (data & THC_INT_ENABLE)
		m_thc_misc |= THC_INT_ENABLE;
	update_irq();
}

void sun_gx_device::vblank_w(int state)
{
	if (!state)
		return;
	m_fbc[FBC_MODE] |= MODE_VBLANK;
	if (m_thc_misc & THC_INT_ENABLE)
		m_thc_misc |= THC_INT;
	update_irq();
}

void sun_gx_device::update_irq()
{
	m_irq((m_thc_misc & THC_INT) ? 1 : 0);
}

u32 sun_gx_device::cursor_address_r()
{
	return m_cursor_address;
}

void sun_gx_device::cursor_address_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&m_cursor_address);
}

u32 sun_gx_device::cursor_ram_r(offs_t offset)
{
	return m_cursor_ram[offset];
}

void sun_gx_device::cursor_ram_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&m_cursor_ram[offset]);
}

u32 sun_gx_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	if (!(m_thc_misc & THC_VIDEO))
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	auto const vram = util::big_endian_cast<u8 const>(m_vram.get());
	s32 const cursor_x = s16(m_cursor_address >> 16);
	s32 const cursor_y = s16(m_cursor_address);

	for (s32 y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		u32 *pix = &bitmap.pix(y, cliprect.left());
		u32 const line = y * stride();

		// the cursor drives the RAMDAC's overlay inputs
		u32 plane_a = 0, plane_b = 0;
		if ((y >= cursor_y) && (y < (cursor_y + 32)))
		{
			plane_a = m_cursor_ram[y - cursor_y];
			plane_b = m_cursor_ram[y - cursor_y + 32];
		}

		for (s32 x = cliprect.left(); x <= cliprect.right(); x++)
		{
			u8 overlay = 0;
			if ((plane_a | plane_b) && (x >= cursor_x) && (x < (cursor_x + 32)))
			{
				unsigned const bit = 31 - (x - cursor_x);
				overlay = (BIT(plane_b, bit) << 1) | BIT(plane_a, bit);
			}
			*pix++ = m_ramdac->lookup(vram[line + x], overlay);
		}
	}
	return 0;
}


//**************************************************************************
//  FBC: DRAWING
//**************************************************************************

// take the new value of each two-bit field that isn't written as 0;
// FIELDS has the low bit of each field
u32 sun_gx_device::merge_fields(u32 old, u32 data, u32 fields)
{
	u32 const written = (data | (data >> 1)) & fields;
	u32 const keep = (fields & ~written) * 3;
	return (old & keep) | (data & ~keep);
}

u32 sun_gx_device::fbc_r(offs_t offset)
{
	switch (offset)
	{
	case FBC_CONFIG:
		return config_r();

	case FBC_STATUS:
		return m_status | draw_visibility() | blit_visibility();

	case FBC_DRAW_STATUS:
		if (machine().side_effects_disabled())
			return m_status | draw_visibility();
		return draw();

	case FBC_BLIT_STATUS:
		if (machine().side_effects_disabled())
			return m_status | blit_visibility();
		return blit();

	default:
		return m_fbc[offset];
	}
}

void sun_gx_device::fbc_w(offs_t offset, u32 data, u32 mem_mask)
{
	u32 const old = m_fbc[offset];
	u32 const value = (old & ~mem_mask) | (data & mem_mask);

	switch (offset)
	{
	case FBC_CONFIG:
	case FBC_DRAW_STATUS:
	case FBC_BLIT_STATUS:
		break;

	case FBC_MODE:
		{
			// the retrace flag stays until it is written as 1
			u32 mode = merge_fields(old, value, MODE_FIELDS) & MODE_STORED;
			mode |= old & ~value & MODE_VBLANK;
			mode |= ((value & MODE_INDEX_MODIFY) ? value : old) & MODE_INDEX;
			m_fbc[FBC_MODE] = mode;
			if ((mode & MODE_DATA) == MODE_DATA_HRMONO)
				LOGMASKED(LOG_UNIMPLEMENTED, "%s: high resolution monochrome mode\n", machine().describe_context());
		}
		break;

	case FBC_STATUS:
		m_status = 0;
		break;

	case FBC_FONT:
		font_w(value);
		break;

	case FBC_RASTEROP:
		m_fbc[FBC_RASTEROP] = merge_fields(old, value, ROP_FIELDS) & ROP_WRITE_MASK;
		if (value & (ROP_UNPLOT | ROP_LINEAR))
			LOGMASKED(LOG_UNIMPLEMENTED, "%s: rasterop %08x\n", machine().describe_context(), value);
		break;

	case FBC_FCOLOR:
	case FBC_BCOLOR:
	case FBC_PLANE_MASK:
		m_fbc[offset] = value & 0xff;
		break;

	default:
		m_fbc[offset] = value;
		break;
	}
}

u32 sun_gx_device::fbc_vertex_r(offs_t offset)
{
	return 0;
}

void sun_gx_device::fbc_vertex_w(offs_t offset, u32 data, u32 mem_mask)
{
	primitive const type = primitive(offset >> 4);
	bool const relative = BIT(offset, 2);

	if (BIT(offset, 3))
		return; // color of the vertex, only for antialiasing
	// relative to the latest vertex; a rectangle's X is one slot further back
	unsigned const index = BIT(m_fbc[FBC_MODE], 4, 2);
	switch (offset & 3)
	{
	case 0:
		set_vertex_x(type, data + m_fbc[relative ? (FBC_X0 + ((index - ((type == RECTANGLE) ? 2 : 1)) & 3) * 4) : unsigned(FBC_OFFSET_X)]);
		break;

	case 1:
		set_vertex_y(type, data + m_fbc[relative ? (FBC_Y0 + ((index - 1) & 3) * 4) : unsigned(FBC_OFFSET_Y)]);
		break;
	}
}

// X0-Y3 always describe a quadrilateral.  A vertex is written to as many of
// the four as its primitive has vertices to spare, starting at the index:
// all for a point, which also restarts at X0, three for a line, two for a
// triangle and one for a quadrilateral.  A rectangle's two corners start at
// X0 and X2; each gives two neighbors its Y, and two its X.  X and Y are separate, so
// writing only X moves a shape's sides and keeps its top and bottom: the
// OpenWindows 2.0 server draws a rectangle, then others beside it with an X
// for a point and an X for a triangle.
unsigned sun_gx_device::vertex_index(primitive type) const
{
	unsigned const index = BIT(m_fbc[FBC_MODE], 4, 2);
	return (type == POINT) ? 0 : (type == RECTANGLE) ? (index & 2) : index;
}

void sun_gx_device::set_vertex_y(primitive type, s32 y)
{
	unsigned const index = vertex_index(type);
	unsigned const count = (type == RECTANGLE) ? 2 : (4 - type);
	for (unsigned i = 0; i < count; i++)
		m_fbc[FBC_Y0 + ((index + i) & 3) * 4] = y;
}

void sun_gx_device::set_vertex_x(primitive type, s32 x)
{
	unsigned index = vertex_index(type);
	if (type == RECTANGLE)
	{
		m_fbc[FBC_X0 + index * 4] = x;
		m_fbc[FBC_X0 + ((index - 1) & 3) * 4] = x;
		index += 2;
	}
	else
	{
		for (unsigned i = type; i < 4; i++)
			m_fbc[FBC_X0 + ((index + i - type) & 3) * 4] = x;
		index++;
	}
	m_fbc[FBC_MODE] = (m_fbc[FBC_MODE] & ~MODE_INDEX) | ((index & 3) << 4);
	m_primitive = type;
}

// where a box is relative to the clip window
u32 sun_gx_device::visibility(s32 x0, s32 y0, s32 x1, s32 y1) const
{
	s32 const min_x = m_fbc[FBC_CLIP_MIN_X], max_x = m_fbc[FBC_CLIP_MAX_X];
	s32 const min_y = m_fbc[FBC_CLIP_MIN_Y], max_y = m_fbc[FBC_CLIP_MAX_Y];
	if ((x1 < min_x) || (x0 > max_x) || (y1 < min_y) || (y0 > max_y))
		return STATUS_HIDDEN;
	if ((x0 >= min_x) && (x1 <= max_x) && (y0 >= min_y) && (y1 <= max_y))
		return STATUS_VISIBLE;
	return STATUS_INTERSECT;
}

u32 sun_gx_device::draw_visibility() const
{
	s32 x0 = INT32_MAX, y0 = INT32_MAX, x1 = INT32_MIN, y1 = INT32_MIN;
	for (unsigned i = 0; i < 4; i++)
	{
		s32 const x = m_fbc[FBC_X0 + i * 4], y = m_fbc[FBC_Y0 + i * 4];
		x0 = std::min(x0, x);
		x1 = std::max(x1, x);
		y0 = std::min(y0, y);
		y1 = std::max(y1, y);
	}
	return visibility(x0, y0, x1, y1);
}

u32 sun_gx_device::blit_visibility() const
{
	return
			(visibility(m_fbc[FBC_X0], m_fbc[FBC_Y0], m_fbc[FBC_X1], m_fbc[FBC_Y1]) << STATUS_BLIT_SRC_SHIFT) |
			(visibility(m_fbc[FBC_X2], m_fbc[FBC_Y2], m_fbc[FBC_X3], m_fbc[FBC_Y3]) << STATUS_BLIT_DST_SHIFT);
}

sun_gx_device::raster sun_gx_device::get_raster() const
{
	u32 const rop = m_fbc[FBC_RASTEROP];
	u8 const f = m_fbc[FBC_FCOLOR], b = m_fbc[FBC_BCOLOR];
	raster r;

	// each plane has the operation its foreground and background bits select
	u8 const planes[4] = { u8(~f & ~b), u8(~f & b), u8(f & ~b), u8(f & b) };
	for (unsigned i = 0; i < 4; i++)
	{
		r.k[i] = 0;
		for (unsigned j = 0; j < 4; j++)
			if (BIT(rop, j * 4 + i))
				r.k[i] |= planes[j];
	}

	unsigned const plane = BIT(rop, 30, 2), pixel = BIT(rop, 28, 2);
	r.plane_mask = (plane == 3) ? m_fbc[FBC_PLANE_MASK] : (plane == 1) ? 0x00 : 0xff;
	r.pixel_mask = (pixel == 3) ? m_fbc[FBC_PIXEL_MASK] : (pixel == 1) ? 0 : ~u32(0);
	r.pattern = BIT(rop, 26, 2);
	r.pick = (m_fbc[FBC_MODE] & MODE_DRAW) == MODE_DRAW_PICK;

	r.min_x = std::max<s32>(m_fbc[FBC_CLIP_MIN_X], 0);
	r.min_y = std::max<s32>(m_fbc[FBC_CLIP_MIN_Y], 0);
	r.max_x = std::min<s32>(m_fbc[FBC_CLIP_MAX_X], stride() - 1);
	r.max_y = std::min<s32>(m_fbc[FBC_CLIP_MAX_Y], m_vram_size / stride() - 1);
	return r;
}

// the caller has clipped the coordinates
void sun_gx_device::plot(raster const &r, s32 x, s32 y, u8 source)
{
	if (!BIT(r.pixel_mask, 31 - (x & 31)))
		return;
	if (r.pick)
	{
		m_status |= STATUS_PICK;
		return;
	}
	u8 &dest = util::big_endian_cast<u8>(m_vram.get())[y * stride() + x];
	u8 const result = (~source & ~dest & r.k[0]) | (~source & dest & r.k[1]) | (source & ~dest & r.k[2]) | (source & dest & r.k[3]);
	dest = (dest & ~r.plane_mask) | (result & r.plane_mask);
}

void sun_gx_device::plot_pattern(raster const &r, s32 x, s32 y)
{
	u8 source = (r.pattern == 1) ? 0x00 : 0xff;
	if (r.pattern == 3)
	{
		u32 const align = m_fbc[FBC_PATT_ALIGN];
		unsigned const row = (y + align) & 15, column = (x + (align >> 16)) & 15;
		u32 const rows = m_fbc[FBC_PATTERN + (row >> 1)];
		source = BIT(rows, (BIT(row, 0) ? 15 : 31) - column) ? 0xff : 0x00;
	}
	plot(r, x, y, source);
}

void sun_gx_device::span(raster const &r, s32 y, s32 x0, s32 x1)
{
	if ((y < r.min_y) || (y > r.max_y))
		return;
	x0 = std::max(x0, r.min_x);
	x1 = std::min(x1, r.max_x);
	for (s32 x = x0; x <= x1; x++)
		plot_pattern(r, x, y);
}

template <typename T>
void sun_gx_device::trace_line(s32 x0, s32 y0, s32 x1, s32 y1, T &&step)
{
	s32 const dx = std::abs(x1 - x0), dy = std::abs(y1 - y0);
	s32 const step_x = (x0 < x1) ? 1 : -1, step_y = (y0 < y1) ? 1 : -1;
	s32 error = dx - dy;
	while (true)
	{
		step(x0, y0);
		if ((x0 == x1) && (y0 == y1))
			break;
		s32 const twice = error * 2;
		if (twice > -dy)
		{
			error -= dy;
			x0 += step_x;
		}
		if (twice < dx)
		{
			error += dx;
			y0 += step_y;
		}
	}
}

bool sun_gx_device::draw_quadrilateral(raster const &r, s32 const (&x)[4], s32 const (&y)[4])
{
	// no line of the screen may cross more than two edges: going around
	// the shape, Y changes direction twice at most
	unsigned turns = 0;
	int first = 0, previous = 0;
	for (unsigned i = 0; i < 4; i++)
	{
		s32 const dy = y[(i + 1) & 3] - y[i];
		int const direction = (dy > 0) - (dy < 0);
		if (!direction)
			continue;
		if (!first)
			first = direction;
		else if (direction != previous)
			turns++;
		previous = direction;
	}
	if (previous != first)
		turns++;
	if (turns > 2)
		return false;

	// nor may opposite edges cross each other
	auto const side =
			[&x, &y] (unsigned a, unsigned b, unsigned c) -> int
			{
				s64 const cross = s64(x[b] - x[a]) * (y[c] - y[a]) - s64(y[b] - y[a]) * (x[c] - x[a]);
				return (cross > 0) - (cross < 0);
			};
	for (unsigned i = 0; i < 2; i++)
	{
		unsigned const a = i, b = i + 1, c = i + 2, d = (i + 3) & 3;
		if ((side(a, b, c) * side(a, b, d) < 0) && (side(c, d, a) * side(c, d, b) < 0))
			return false;
	}

	s32 const top = *std::min_element(y, y + 4), bottom = *std::max_element(y, y + 4);
	s32 const first_line = std::max(top, r.min_y), last_line = std::min(bottom, r.max_y);
	if (first_line > last_line)
		return true;

	if ((m_fbc[FBC_RASTEROP] & ROP_POLYGON) == ROP_POLYGON_OVERLAP)
	{
		// everything from edge to edge, the edges drawn as lines
		std::vector<std::pair<s32, s32> > extent(last_line - first_line + 1, std::make_pair(INT32_MAX, INT32_MIN));
		for (unsigned i = 0; i < 4; i++)
		{
			unsigned const j = (i + 1) & 3;
			trace_line(
					x[i], y[i], x[j], y[j],
					[&extent, first_line, last_line] (s32 px, s32 py)
					{
						if ((py < first_line) || (py > last_line))
							return;
						auto &line = extent[py - first_line];
						line.first = std::min(line.first, px);
						line.second = std::max(line.second, px);
					});
		}
		for (s32 line = first_line; line <= last_line; line++)
			span(r, line, extent[line - first_line].first, extent[line - first_line].second);
	}
	else
	{
		// pixels whose centers are inside, or on a left or top edge
		for (s32 line = first_line; line <= std::min(last_line, bottom - 1); line++)
		{
			s32 left = INT32_MAX, right = INT32_MIN;
			for (unsigned i = 0; i < 4; i++)
			{
				unsigned const j = (i + 1) & 3;
				unsigned const a = (y[i] < y[j]) ? i : j, b = (y[i] < y[j]) ? j : i;
				if ((line < y[a]) || (line >= y[b]))
					continue;
				s64 const numerator = s64(line - y[a]) * (x[b] - x[a]), height = y[b] - y[a];
				s32 const crossing = x[a] + s32((numerator >= 0) ? ((numerator + height - 1) / height) : -(-numerator / height));
				left = std::min(left, crossing);
				right = std::max(right, crossing);
			}
			span(r, line, left, right - 1);
		}
	}
	return true;
}

u32 sun_gx_device::draw()
{
	u32 const status = m_status | draw_visibility();
	u32 const rop = m_fbc[FBC_RASTEROP];
	if (m_status & STATUS_TEC_EXCEPTION)
		return status | STATUS_EXCEPTION | STATUS_SOFTWARE;
	if ((rop & ROP_ATTR) == ROP_ATTR_UNSUPPORTED)
		return status | STATUS_EXCEPTION | STATUS_UNSUPPORTED | STATUS_SOFTWARE;
	if (status & STATUS_HIDDEN)
		return status | STATUS_HARDWARE;

	// coordinates have 16 bits, which also bounds the work below
	s32 x[4], y[4];
	for (unsigned i = 0; i < 4; i++)
	{
		x[i] = s16(m_fbc[FBC_X0 + i * 4]);
		y[i] = s16(m_fbc[FBC_Y0 + i * 4]);
	}

	raster const r = get_raster();
	LOGMASKED(LOG_DRAW, "%s: draw type %u %d,%d %d,%d %d,%d %d,%d, rasterop %08x colors %02x %02x\n",
			machine().describe_context(), m_primitive, x[0], y[0], x[1], y[1], x[2], y[2], x[3], y[3], rop, m_fbc[FBC_FCOLOR], m_fbc[FBC_BCOLOR]);

	if (m_primitive == POINT)
	{
		span(r, y[0], x[0], x[0]);
	}
	else if (m_primitive == LINE)
	{
		unsigned const to = (vertex_index(LINE) - 1) & 3, from = (to - 1) & 3;
		trace_line(x[from], y[from], x[to], y[to], [this, &r] (s32 px, s32 py) { span(r, py, px, px); });
	}
	else if (!draw_quadrilateral(r, x, y))
	{
		return status | STATUS_EXCEPTION | STATUS_SOFTWARE;
	}
	return (status | m_status) | STATUS_HARDWARE;
}

u32 sun_gx_device::blit()
{
	u32 const status = m_status | blit_visibility();
	u32 const rop = m_fbc[FBC_RASTEROP];
	if ((rop & ROP_ATTR) == ROP_ATTR_UNSUPPORTED)
		return status | STATUS_EXCEPTION | STATUS_UNSUPPORTED | (STATUS_SOFTWARE << (STATUS_BLIT_SHIFT + 1));

	// both corners are part of the area
	raster const r = get_raster();
	s32 const src_x = s16(m_fbc[FBC_X0]), src_y = s16(m_fbc[FBC_Y0]);
	s32 const dst_x = s16(m_fbc[FBC_X2]), dst_y = s16(m_fbc[FBC_Y2]);
	s32 const dx = src_x - dst_x, dy = src_y - dst_y;
	s32 const left = std::max({ dst_x, r.min_x, -dx });
	s32 const top = std::max({ dst_y, r.min_y, -dy });
	s32 const right = std::min<s32>({ s16(m_fbc[FBC_X3]), r.max_x, s32(stride()) - 1 - dx });
	s32 const bottom = std::min<s32>({ s16(m_fbc[FBC_Y3]), r.max_y, s32(m_vram_size / stride()) - 1 - dy });
	LOGMASKED(LOG_DRAW, "%s: blit %d,%d to %d,%d-%d,%d, rasterop %08x\n",
			machine().describe_context(), src_x, src_y, dst_x, dst_y, s16(m_fbc[FBC_X3]), s16(m_fbc[FBC_Y3]), rop);

	// work away from the overlap
	auto const vram = util::big_endian_cast<u8 const>(m_vram.get());
	bool const up = dy < 0, backwards = dx < 0;
	for (s32 i = 0; i <= (bottom - top); i++)
	{
		s32 const y = up ? (bottom - i) : (top + i);
		for (s32 j = 0; j <= (right - left); j++)
		{
			s32 const x = backwards ? (right - j) : (left + j);
			plot(r, x, y, vram[(y + dy) * stride() + x + dx]);
		}
	}
	return (status | m_status) | (STATUS_HARDWARE << (STATUS_BLIT_SHIFT + 1));
}

// pixels from the CPU, left to right from the top bit: 32 of one bit or 4 of eight bits
void sun_gx_device::font_w(u32 data)
{
	raster const r = get_raster();
	bool const color1 = (m_fbc[FBC_MODE] & MODE_DATA) == MODE_DATA_COLOR1;
	s32 const x0 = m_fbc[FBC_X0], y = m_fbc[FBC_Y0];
	s32 const x1 = std::min<s32>(m_fbc[FBC_X1], x0 + (color1 ? 31 : 3));
	if ((y >= r.min_y) && (y <= r.max_y))
	{
		for (s32 x = x0; x <= x1; x++)
		{
			u8 const source = color1 ? (BIT(data, 31) ? 0xff : 0x00) : (data >> 24);
			data <<= color1 ? 1 : 8;
			if ((x >= r.min_x) && (x <= r.max_x))
				plot(r, x, y, source);
		}
	}

	m_fbc[FBC_X0] += m_fbc[FBC_INC_X];
	m_fbc[FBC_X1] += m_fbc[FBC_INC_X];
	m_fbc[FBC_Y0] += m_fbc[FBC_INC_Y];
	m_fbc[FBC_Y1] += m_fbc[FBC_INC_Y];
}


//**************************************************************************
//  TEC: TRANSFORMATION
//**************************************************************************

double sun_gx_device::from_bus(unsigned type, double old, u32 data)
{
	switch (type)
	{
	case TEC_INTEGER:       return s32(data);
	case TEC_FIXED:         return s32(data) / 65536.0;
	case TEC_FLOAT:         return u2f(data);
	case TEC_INTERNAL_HIGH: return u2d((u64(data) << 32) | u32(d2u(old)));
	case TEC_INTERNAL_LOW:  return u2d((d2u(old) & 0xffffffff'00000000U) | data);
	default:                return old;
	}
}

u32 sun_gx_device::to_bus(unsigned type, double value)
{
	auto const integer = [] (double v) { return std::isnan(v) ? 0 : s32(std::clamp(v, -2147483648.0, 2147483647.0)); };
	switch (type)
	{
	case TEC_INTEGER:       return integer(std::floor(value));
	case TEC_FIXED:         return integer(std::floor(value * 65536.0 + 0.5));
	case TEC_FLOAT:         return f2u(float(value));
	case TEC_INTERNAL_HIGH: return d2u(value) >> 32;
	case TEC_INTERNAL_LOW:  return d2u(value);
	default:                return 0;
	}
}

u32 sun_gx_device::tec_r(offs_t offset)
{
	switch (offset)
	{
	case 0: return m_tec_matrix;
	case 1: return m_tec_clip;
	case 2: return m_tec_viewport;
	case 3: return 0;
	default: return m_tec_command[offset & 3];
	}
}

void sun_gx_device::tec_w(offs_t offset, u32 data, u32 mem_mask)
{
	LOGMASKED(LOG_TEC, "%s: TEC register %u = %08x\n", machine().describe_context(), offset, data);
	switch (offset)
	{
	case 0:
		COMBINE_DATA(&m_tec_matrix);
		break;
	case 1:
		COMBINE_DATA(&m_tec_clip);
		m_status &= ~STATUS_TEC;
		break;
	case 2:
		COMBINE_DATA(&m_tec_viewport);
		break;
	case 3:
		break;
	default:
		COMBINE_DATA(&m_tec_command[offset & 3]);
		multiply(offset & 3);
		break;
	}
}

u32 sun_gx_device::tec_data_r(offs_t offset)
{
	return to_bus(BIT(m_tec_viewport, 13, 3), m_tec_data[offset]);
}

void sun_gx_device::tec_data_w(offs_t offset, u32 data, u32 mem_mask)
{
	m_tec_data[offset] = from_bus(BIT(m_tec_viewport, 13, 3), m_tec_data[offset], data);
}

template <unsigned Type>
u32 sun_gx_device::tec_vertex_r(offs_t offset)
{
	return 0;
}

template <unsigned Type>
void sun_gx_device::tec_vertex_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (BIT(offset, 3))
		return;
	unsigned const coordinate = offset & 3;
	double const value = from_bus(Type, 0.0, data);
	m_tec_data[TEC_IN + coordinate] = value;
	if (!coordinate)
		transform(primitive(offset >> 4), BIT(offset, 2));
}

void sun_gx_device::transform(primitive type, bool relative)
{
	// model-view matrix: the coefficients of each result are consecutive
	bool const four_rows = m_tec_matrix & TEC_MATRIX_4_ROWS;
	unsigned const rows = four_rows ? 4 : 3, columns = BIT(m_tec_matrix, 8, 2) + 1;
	double const z = m_tec_data[TEC_IN + 2];
	double const w = (m_tec_matrix & TEC_MATRIX_H) ? m_tec_data[TEC_IN + 3] : 1.0;
	double const input[4] = { m_tec_data[TEC_IN + 0], m_tec_data[TEC_IN + 1], four_rows ? z : w, w };
	double output[4];
	std::copy_n(&m_tec_data[TEC_OUT], 4, output);
	for (unsigned i = 0; i < columns; i++)
	{
		// relative coordinates move on from the previous result, which
		// software can also load, and are not translated
		if (!relative)
			output[i] = 0.0;
		for (unsigned j = 0; j < (relative ? (rows - 1) : rows); j++)
			output[i] += input[j] * m_tec_data[(m_tec_matrix + i * rows + j) & 63];
	}

	if (m_tec_clip & TEC_CLIP_ENABLE)
	{
		// per axis: left to right bits are accumulated backside, low, inside, high, then low, high, and the two enables
		u32 clip = m_tec_clip & ~(TEC_CLIP_EXCEPTION | TEC_CLIP_HIDDEN | TEC_CLIP_INTERSECT | TEC_CLIP_VISIBLE);
		bool hidden = false, inside = true;
		for (unsigned axis = 0; axis < 3; axis++)
		{
			unsigned const shift = axis * 8;
			double const low_limit = (axis == 2) ? 0.0 : -output[3];
			bool const low = BIT(clip, shift + 1) && (output[axis] < low_limit);
			bool const high = BIT(clip, shift) && (output[axis] > output[3]);
			clip &= ~(0x0c << shift);
			clip |= (low ? 0x48 : high ? 0x14 : 0x20) << shift;
			u32 const seen = BIT(clip, shift + 4, 3);
			hidden = hidden || (seen == 4) || (seen == 1);
			inside = inside && (seen == 2);
		}
		clip |= hidden ? TEC_CLIP_HIDDEN : inside ? TEC_CLIP_VISIBLE : (TEC_CLIP_INTERSECT | TEC_CLIP_EXCEPTION);
		m_tec_clip = clip;
		m_status = (m_status & ~STATUS_TEC) | (hidden ? STATUS_TEC_HIDDEN : inside ? STATUS_TEC_VISIBLE : (STATUS_TEC_INTERSECT | STATUS_TEC_EXCEPTION));
	}

	if ((m_tec_matrix & TEC_MATRIX_DIVIDE) && (output[3] != 0.0))
		for (unsigned i = 0; i < 3; i++)
			output[i] /= output[3];
	std::copy(std::begin(output), std::end(output), &m_tec_data[TEC_OUT]);

	// viewport: scale and offset for each axis
	unsigned const axes = (m_tec_viewport & TEC_VIEWPORT_3D) ? 3 : 2;
	for (unsigned i = 0; i < axes; i++)
	{
		double value = output[i];
		if (m_tec_viewport & TEC_VIEWPORT_MULTIPLY)
			value = value * m_tec_data[(m_tec_viewport + i * 2) & 63] + m_tec_data[(m_tec_viewport + i * 2 + 1) & 63];
		m_tec_data[TEC_SCREEN + i] = value;
	}

	LOGMASKED(LOG_TEC, "%s: TEC type %u %f,%f to %f,%f\n", machine().describe_context(), unsigned(type), input[0], input[1], m_tec_data[TEC_SCREEN], m_tec_data[TEC_SCREEN + 1]);
	if (m_tec_matrix & TEC_MATRIX_AUTOLOAD)
	{
		set_vertex_y(type, to_bus(TEC_INTEGER, m_tec_data[TEC_SCREEN + 1]) + m_fbc[FBC_OFFSET_Y]);
		set_vertex_x(type, to_bus(TEC_INTEGER, m_tec_data[TEC_SCREEN + 0]) + m_fbc[FBC_OFFSET_X]);
	}
}

// Combine two matrices into one that applies A and then B.  Each command
// does one input component: M coefficients of A, one for each input of B,
// and N of C, one for each result.  The register that the command is
// written to sets how far apart these are: together in the first, for
// software that moves them in and out, and four apart in the fourth, for
// whole matrices in place.  There the index of B steps with the others.
void sun_gx_device::multiply(unsigned which)
{
	u32 const command = m_tec_command[which];
	LOGMASKED(LOG_TEC, "%s: TEC matrix command %u %08x\n", machine().describe_context(), which + 1, command);

	unsigned const m = BIT(command, 30, 2) + 1, n = BIT(command, 28, 2) + 1, step = which + 1;
	unsigned const a = BIT(command, 16, 6), b = BIT(command, 8, 6) & ((which == 3) ? ~3 : ~0), c = BIT(command, 0, 6);
	if ((which == 1) || (which == 2) || BIT(command, 24, 4))
		LOGMASKED(LOG_UNIMPLEMENTED, "%s: TEC matrix command %u %08x\n", machine().describe_context(), which + 1, command);

	double result[4];
	for (unsigned i = 0; i < n; i++)
	{
		result[i] = 0.0;
		for (unsigned j = 0; j < m; j++)
			result[i] += m_tec_data[(a + j * step) & 63] * m_tec_data[(b + i * m + j) & 63];
	}
	for (unsigned i = 0; i < n; i++)
		m_tec_data[(c + i * step) & 63] = result[i];
}
