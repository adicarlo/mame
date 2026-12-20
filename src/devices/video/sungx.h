// license:BSD-3-Clause
// copyright-holders:Ryan Holtz, Adam Di Carlo
/***************************************************************************

    Sun GX ("LEGO") graphics accelerator

***************************************************************************/

#ifndef MAME_VIDEO_SUNGX_H
#define MAME_VIDEO_SUNGX_H

#pragma once

#include "video/bt45x.h"

#include "screen.h"


class sun_gx_device : public device_t
{
public:
	template <typename T, typename U>
	sun_gx_device(machine_config const &mconfig, char const *tag, device_t *owner, T &&screen_tag, U &&ramdac_tag, u8 id, u8 revision, u32 vram_size)
		: sun_gx_device(mconfig, tag, owner, 0U)
	{
		m_screen.set_tag(std::forward<T>(screen_tag));
		m_ramdac.set_tag(std::forward<U>(ramdac_tag));
		m_id = id;
		m_revision = revision;
		m_vram_size = vram_size;
	}

	sun_gx_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

	auto irq() { return m_irq.bind(); }

	// each is 4 KB on the board
	void fhc_map(address_map &map) ATTR_COLD;
	void thc_map(address_map &map) ATTR_COLD;
	void fbc_map(address_map &map) ATTR_COLD;
	void tec_map(address_map &map) ATTR_COLD;

	u32 vram_r(offs_t offset);
	void vram_w(offs_t offset, u32 data, u32 mem_mask = ~0);

	void vblank_w(int state);
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	enum primitive : u8 { POINT, LINE, TRIANGLE, QUAD, RECTANGLE };

	// the part of the rasterop register's work that is the same for every pixel of a primitive
	struct raster
	{
		u8 k[4];        // planes set in the result, for each source and destination bit
		u8 plane_mask;
		u32 pixel_mask;
		int pattern;    // 1 = zeroes, 2 = ones, 3 = pattern registers
		bool pick;      // only report that something would be drawn
		s32 min_x, min_y, max_x, max_y;
	};

	template <unsigned Chip> u32 unknown_r(offs_t offset, u32 mem_mask);
	template <unsigned Chip> void unknown_w(offs_t offset, u32 data, u32 mem_mask);
	u32 config_r();
	void config_w(offs_t offset, u32 data, u32 mem_mask);
	u32 timing_r(offs_t offset);
	void timing_w(offs_t offset, u32 data, u32 mem_mask);
	u32 thc_misc_r();
	void thc_misc_w(offs_t offset, u32 data, u32 mem_mask);
	u32 cursor_address_r();
	void cursor_address_w(offs_t offset, u32 data, u32 mem_mask);
	u32 cursor_ram_r(offs_t offset);
	void cursor_ram_w(offs_t offset, u32 data, u32 mem_mask);
	u32 fbc_r(offs_t offset);
	void fbc_w(offs_t offset, u32 data, u32 mem_mask);
	u32 fbc_vertex_r(offs_t offset);
	void fbc_vertex_w(offs_t offset, u32 data, u32 mem_mask);
	u32 tec_r(offs_t offset);
	void tec_w(offs_t offset, u32 data, u32 mem_mask);
	u32 tec_data_r(offs_t offset);
	void tec_data_w(offs_t offset, u32 data, u32 mem_mask);
	template <unsigned Type> u32 tec_vertex_r(offs_t offset);
	template <unsigned Type> void tec_vertex_w(offs_t offset, u32 data, u32 mem_mask);

	void update_irq();
	unsigned stride() const;
	static u32 merge_fields(u32 old, u32 data, u32 fields);
	unsigned vertex_index(primitive type) const;
	u32 visibility(s32 x0, s32 y0, s32 x1, s32 y1) const;
	u32 draw_visibility() const;
	u32 blit_visibility() const;
	void set_vertex_y(primitive type, s32 y);
	void set_vertex_x(primitive type, s32 x);
	raster get_raster() const;
	void plot(raster const &r, s32 x, s32 y, u8 source);
	void plot_pattern(raster const &r, s32 x, s32 y);
	void span(raster const &r, s32 y, s32 x0, s32 x1);
	template <typename T> static void trace_line(s32 x0, s32 y0, s32 x1, s32 y1, T &&step);
	bool draw_quadrilateral(raster const &r, s32 const (&x)[4], s32 const (&y)[4]);
	u32 draw();
	u32 blit();
	void font_w(u32 data);

	static double from_bus(unsigned type, double old, u32 data);
	static u32 to_bus(unsigned type, double value);
	void transform(primitive type, bool relative);
	void multiply(unsigned which);

	required_device<screen_device> m_screen;
	required_device<bt458_device> m_ramdac;
	devcb_write_line m_irq;

	u8 m_id;
	u8 m_revision;
	u32 m_vram_size;

	std::unique_ptr<u32[]> m_vram;

	// FHC: configuration
	u32 m_config;

	// THC: video timing and cursor
	u32 m_timing[6];
	u32 m_thc_misc;
	u32 m_cursor_address;
	u32 m_cursor_ram[64];

	// FBC: drawing
	u32 m_fbc[0x140 / 4];
	u32 m_status;       // accumulated status bits
	u8 m_primitive;

	// TEC: transformation
	u32 m_tec_matrix;
	u32 m_tec_clip;
	u32 m_tec_viewport;
	u32 m_tec_command[4];
	double m_tec_data[64];
};

DECLARE_DEVICE_TYPE(SUN_GX, sun_gx_device)

#endif // MAME_VIDEO_SUNGX_H
