// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_XYLOGICS451_H
#define MAME_BUS_VME_XYLOGICS451_H

#pragma once

#include "bus/vme/vme.h"
#include "imagedev/harddriv.h"

class vme_xylogics451_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_xylogics451_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

	// a drive type's size, each a count minus 1 (Set Drive Size)
	struct drive_size
	{
		u8 maxhead;
		u8 maxsect;
		u16 maxcyl;
	};

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	void reg_map(address_map &map) ATTR_COLD;

	u8 rsetup_r();
	u8 csr_r();
	void csr_w(u8 data);
	void controller_reset();

	TIMER_CALLBACK_MEMBER(iopb_run);
	u8 execute(u32 &usec);
	u8 transfer(bool write, u32 &usec);
	bool dma_read(u32 a, u16 &data);
	bool dma_write(u32 a, u16 data);
	bool iopb_fetch();
	bool iopb_store(bool all);

	void update_irq();
	u8 iack_r();

	required_device_array<harddisk_image_device, 2> m_disk;
	required_ioport m_config;
	emu_timer *m_timer;

	u8 m_reloc[2];      // IOPB address bits 31-16, high byte first
	u8 m_addr[2];       // IOPB address bits 15-0, high byte first
	u8 m_csr;
	u32 m_iopb;         // address of the IOPB being run
	u16 m_cur[12];      // the IOPB being run, as 16-bit VMEbus words
	u8 m_code;          // its completion code
	drive_size m_size[4];
	bool m_berr;
	bool m_irq;
	u8 m_level;
	u8 m_vector;
};

DECLARE_DEVICE_TYPE(VME_XYLOGICS451, vme_xylogics451_device)

#endif // MAME_BUS_VME_XYLOGICS451_H
