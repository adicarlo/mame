// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_MACHINE_XYLOGICS450_H
#define MAME_MACHINE_XYLOGICS450_H

#pragma once

#include "machine/xylogics_iopb.h"

#include "imagedev/harddriv.h"

// The commands and drives of the Xylogics 450 and 451 SMD disk controllers
class xylogics450_device_base : public xylogics_iopb_device_base
{
public:
	// a drive type's size, each a count minus 1 (Set Drive Size)
	struct drive_size
	{
		u8 maxhead;
		u8 maxsect;
		u16 maxcyl;
	};

protected:
	xylogics450_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock);

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void execute() override;
	virtual bool iopb_store() override;
	virtual bool drive_ready() override;

private:
	u8 command(u32 &usec);
	u8 transfer(bool write, u32 &usec);

	required_device_array<harddisk_image_device, 2> m_disk;

	drive_size m_size[4];
};

#endif // MAME_MACHINE_XYLOGICS450_H
