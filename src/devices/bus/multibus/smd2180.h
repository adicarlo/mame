// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_SMD2180_H
#define MAME_BUS_MULTIBUS_SMD2180_H

#pragma once

#include "multibus.h"

#include "imagedev/harddriv.h"

class multibus_smd2180_device
	: public device_t
	, public device_multibus_interface
{
public:
	multibus_smd2180_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	// device_t implementation
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	void io_map(address_map &map) ATTR_COLD;
	u8 reg_r(offs_t offset);
	void reg_w(offs_t offset, u8 data);

	TIMER_CALLBACK_MEMBER(start);
	TIMER_CALLBACK_MEMBER(complete);

	void interrupt(bool state);
	bool fetch();
	u8 execute(u32 &usec);
	u8 transfer(unsigned unit, u32 &usec);
	u8 format(unsigned unit, u32 &usec);
	u8 seek(unsigned unit, unsigned cyl, u32 &usec);
	u32 buffer_address() const;
	u16 sector_bytes() const;

	required_device_array<harddisk_image_device, 4> m_disk;
	required_ioport m_config;

	memory_access<24, 1, 0, ENDIANNESS_LITTLE>::specific m_mem;

	emu_timer *m_start_timer;
	emu_timer *m_complete_timer;

	bool m_installed;
	u8 m_level;             // Multibus interrupt line, 8 = none

	u8 m_addr[3];           // R1-R3: IOPB address bits 19-16, 15-8, 7-0
	u8 m_status;            // R0: DONE and BUSY
	bool m_go;              // GO seen, command not yet started
	u32 m_iopb_addr;        // the IOPB in progress
	u8 m_iopb[18];
	u16 m_cylinder[4];      // where each drive's heads are
};

DECLARE_DEVICE_TYPE(MULTIBUS_SMD2180, multibus_smd2180_device)

#endif // MAME_BUS_MULTIBUS_SMD2180_H
