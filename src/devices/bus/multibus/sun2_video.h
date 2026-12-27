// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_SUN2_VIDEO_H
#define MAME_BUS_MULTIBUS_SUN2_VIDEO_H

#pragma once

#include "multibus.h"

#include "machine/z80scc.h"
#include "video/sun2_bw2.h"

class multibus_sun2_video_device
	: public device_t
	, public device_multibus_interface
{
public:
	multibus_sun2_video_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

	// The P2 side.  The CPU board gives the board its address space, and
	// passes the writes to main memory to bw2().copy_w().
	void p2_install(address_space &space);
	sun2_bw2_device &bw2() { return *m_bw2; }

	// P1.INIT-: resets the board but not the keyboard and mouse
	void init();

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u16 scc_r(offs_t offset);
	void scc_w(offs_t offset, u16 data, u16 mem_mask = ~0);

	required_device<sun2_bw2_device> m_bw2;
	required_device<scc8530_device> m_scc;
};

DECLARE_DEVICE_TYPE(MULTIBUS_SUN2_VIDEO, multibus_sun2_video_device)

#endif // MAME_BUS_MULTIBUS_SUN2_VIDEO_H
