// license:BSD-3-Clause
// copyright-holders:Miodrag Milanovic, R. Belmont, Adam Di Carlo
#ifndef MAME_VIDEO_SUN_BWTWO_H
#define MAME_VIDEO_SUN_BWTWO_H

#pragma once

#include "screen.h"

// Sun monochrome frame buffer (bwtwo) on a CPU board: the 1-bit display
// of the Sun-3/50, 3/60, 3/1xx, 3/2xx and Sun-3/80.
class sun_bwtwo_device : public device_t
{
public:
	sun_bwtwo_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	// the displayed size: the memory is packed at this width, so it is also
	// the row stride.  A width of 0 gives no screen, only the memory and
	// control register, for a board that composites them as an overlay (the
	// 3/110's cg4).
	sun_bwtwo_device(machine_config const &mconfig, char const *tag, device_t *owner, unsigned width, unsigned height, u32 refresh_hz = 66)
		: sun_bwtwo_device(mconfig, tag, owner)
	{
		m_width = width;
		m_height = height;
		m_refresh = refresh_hz;
	}

	// the 3/60's resolution jumper, read back in the control register
	sun_bwtwo_device &set_resolution_jumper(bool fitted) { m_jumper = fitted; return *this; }

	// the frame buffer lives elsewhere (the 3/50's is main memory); call
	// before the first frame
	void set_vram(u32 const *vram) { m_ext_vram = vram; }

	// the board's own frame buffer memory, 256 KB
	void vram_map(address_map &map) ATTR_COLD;

	u16 ctrl_r();
	void ctrl_w(offs_t offset, u16 data, u16 mem_mask = ~0);

	// the displayed memory, 32-bit big-endian words
	u32 const *vram() const { return m_ext_vram ? m_ext_vram : m_vram.target(); }
	screen_device *screen() const { return m_screen.target(); }

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);

	optional_device<screen_device> m_screen;
	optional_shared_ptr<u32> m_vram;
	optional_ioport m_resjmp;

	unsigned m_width, m_height;
	u32 m_refresh;
	bool m_jumper;
	u32 const *m_ext_vram;

	u16 m_ctrl;
};

DECLARE_DEVICE_TYPE(SUN_BWTWO, sun_bwtwo_device)

#endif // MAME_VIDEO_SUN_BWTWO_H
