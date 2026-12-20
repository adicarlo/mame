// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_VIDEO_SUN2_BW2_H
#define MAME_VIDEO_SUN2_BW2_H

#pragma once

#include "screen.h"

class sun2_bw2_device : public device_t
{
public:
	static constexpr u32 VRAM_SIZE = 0x20000; // bytes

	sun2_bw2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

	auto irq_cb() { return m_irq_cb.bind(); }

	u16 *vram() { return m_vram.get(); }
	u16 ctrl_r();
	void ctrl_w(offs_t offset, u16 data, u16 mem_mask = ~0);

	// the INIT- input: clears the control register
	void init();

	// Copy mode: the board calls this for every write to main memory, with
	// the word offset.  If copying is enabled and A17-A22 match the base
	// field, the write also goes to the frame buffer at the same offset in
	// its 128K.
	void copy_w(offs_t offset, u16 data, u16 mem_mask)
	{
		if (BIT(m_ctrl, 14) && (offset >> 16) == BIT(m_ctrl, 1, 6))
			COMBINE_DATA(&m_vram[offset & 0xffff]);
	}

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);
	void vblank_w(int state);

	devcb_write_line m_irq_cb;
	required_ioport m_sense;

	std::unique_ptr<u16 []> m_vram;
	u16 m_ctrl;
	bool m_irq;     // the video interrupt flip-flop
};

DECLARE_DEVICE_TYPE(SUN2_BW2, sun2_bw2_device)

#endif // MAME_VIDEO_SUN2_BW2_H
