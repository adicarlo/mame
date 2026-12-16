// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_MACHINE_XYLOGICS450_H
#define MAME_MACHINE_XYLOGICS450_H

#pragma once

#include "imagedev/harddriv.h"

// The registers, command processing and drives of the Xylogics 450 and 451
// SMD disk controllers; the bus side (register decode, DMA cycles and the
// interrupt) is the board's.
class xylogics450_device_base : public device_t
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

	// the six byte registers, in the manual's (Multibus) numbering
	u8 reg_r(offs_t offset);
	void reg_w(offs_t offset, u8 data);

	// the board's bus side: a DMA cycle (false on a bus error) and the
	// interrupt request
	virtual bool dma_read(u32 a, u16 &data) = 0;
	virtual bool dma_write(u32 a, u16 data) = 0;
	virtual void irq_out(bool state) = 0;

	bool m_addr24;      // the addressing jumper: 24-bit, else 20-bit

private:
	u8 rsetup_r();
	u8 csr_r();
	void csr_w(u8 data);
	void controller_reset();
	u32 physical(u16 reloc, u16 addr) const;

	TIMER_CALLBACK_MEMBER(iopb_run);
	u8 execute(u32 &usec);
	u8 transfer(bool write, u32 &usec);
	bool iopb_fetch();
	bool iopb_store(bool all);
	void update_irq();

	required_device_array<harddisk_image_device, 2> m_disk;
	emu_timer *m_timer;

	u16 m_reloc;        // the IOPB address registers
	u16 m_addr;
	u8 m_csr;
	u16 m_iopb_reloc;   // address of the IOPB being run
	u16 m_iopb;
	u16 m_cur[12];      // the IOPB being run
	u8 m_code;          // its completion code
	drive_size m_size[4];
	bool m_irq;
};

#endif // MAME_MACHINE_XYLOGICS450_H
