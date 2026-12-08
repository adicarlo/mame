// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN_CG_H
#define MAME_BUS_VME_SUN_CG_H

#pragma once

#include "bus/vme/vme.h"

#include "screen.h"

class vme_sun3_color_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_sun3_color_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	// one RasterOp chip; there is one for each bit plane
	struct ropc
	{
		u16 dest;
		u16 source1;   // right-hand half of the source FIFO
		u16 source2;   // left-hand half
		u16 pattern;
		u16 mask1;
		u16 mask2;
		u16 shift;     // bit 8 FIFO direction, bits 3:0 shift count
		u8 op;
		u16 width;
		u16 opcount;
		u8 x13;        // register at 0x1a
		u8 x15;        // register at 0x1e
		bool first;    // the destination was loaded for the first word of a line ...
		bool last;     // ... for the last word

		void load_dest(u16 data);
		void load_source(u16 data, u16 mask = 0xffff);
		u16 source() const;
		u16 output() const;
	};

	void vme_map(address_map &map) ATTR_COLD;

	u16 word_r(offs_t offset);
	void word_w(offs_t offset, u16 data, u16 mem_mask);
	u16 pixel_r(offs_t offset);
	void pixel_w(offs_t offset, u16 data, u16 mem_mask);
	u16 rop_r(offs_t offset, u16 mem_mask);
	void rop_w(offs_t offset, u16 data, u16 mem_mask);
	u16 ropc_r(offs_t offset);
	void ropc_w(offs_t offset, u16 data, u16 mem_mask);
	u16 control_r(offs_t offset);
	void control_w(offs_t offset, u16 data, u16 mem_mask);
	u16 status_r();
	void status_w(u16 data, u16 mem_mask);
	void doublebuf_w(u16 data, u16 mem_mask);
	u16 cmap_r(offs_t offset);
	void cmap_w(offs_t offset, u16 data, u16 mem_mask);

	u16 get_pixels(offs_t word) const;
	void put_pixels(offs_t word, u16 data, u16 mem_mask);
	void rop_load_dest(offs_t word);
	void rop_write(offs_t word, u16 enable);
	static u16 pixel_source(u16 data, unsigned plane);

	bool cmap_busy() const;
	void vblank_w(int state);
	void set_irq(bool irq);
	u8 iack_r();
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);

	required_device<screen_device> m_screen;

	std::unique_ptr<u16 []> m_plane[8]; // the frame buffer as eight bit planes
	ropc m_ropc[8];
	u16 m_read_data[8];                 // each plane's word of the last read that loaded the sources
	u16 m_status;
	u8 m_ppmask;
	u16 m_doublebuf;
	u8 m_framecnt;
	u8 m_vector;
	u8 m_ttl_cmap[3][256];              // the shadow maps the host reads and writes
	u8 m_ecl_cmap[3][256];              // the maps that drive the DACs
	bool m_cmap_update;                 // update_ecmap as sampled at the last retrace
	bool m_irq;
	u8 m_wait_frames;
	u64 m_spread[256];                  // a plane's byte as eight pixels' worth of one bit
};

DECLARE_DEVICE_TYPE(VME_SUN3_COLOR, vme_sun3_color_device)

#endif // MAME_BUS_VME_SUN_CG_H
