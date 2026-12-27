// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_XYLOGICS7053_H
#define MAME_BUS_VME_XYLOGICS7053_H

#pragma once

#include "bus/vme/vme.h"
#include "imagedev/harddriv.h"

class vme_xylogics7053_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_xylogics7053_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	// a unit's size from Write Drive Parameters, each zero-based
	struct drive_size
	{
		u16 maxcyl;
		u8 maxhead;
		u8 maxsect;
		u8 lastsect;    // the last head's max sector (byte 8)
	};

	void reg_map(address_map &map) ATTR_COLD;
	u8 reg_r(offs_t offset);
	void reg_w(offs_t offset, u8 data);
	void soft_reset();

	TIMER_CALLBACK_MEMBER(run);
	TIMER_CALLBACK_MEMBER(accept);
	TIMER_CALLBACK_MEMBER(reset_done);
	void start_next();
	void fatal(u8 code);
	u8 execute(u32 &usec);
	u8 transfer(bool write, u32 &usec);
	u8 parameters(bool write);
	bool dma(u8 am, u32 a, u16 &data, bool write);
	template <vme::address_modifier AM> bool dma_am(u32 a, u16 &data, bool write);
	bool queue_push(u32 addr, u8 am, bool front);
	bool iopb_fetch();
	bool iopb_store(bool all);

	void set_irq(u8 level);
	u8 iack_r();

	required_device_array<harddisk_image_device, 2> m_disk;
	required_ioport m_config;
	emu_timer *m_timer;
	emu_timer *m_accept_timer;
	emu_timer *m_reset_timer;

	u8 m_addr_in[4];        // IOPB address the host is adding, LSB first
	u8 m_am_in;
	u8 m_addr_out[4];       // address of the IOPB being removed
	u8 m_am_out;
	u8 m_csr;
	u8 m_ferr;

	// IOPBs added and not yet started
	u32 m_queue_addr[32];
	u8 m_queue_am[32];
	u8 m_queue_head;
	u8 m_queue_count;

	bool m_running;         // m_iopb is being run
	bool m_done;            // m_iopb is finished, waiting for RIO to clear
	u32 m_iopb;
	u8 m_iopb_am;
	u16 m_cur[15];          // the IOPB being run, as big-endian words
	u8 m_code;

	u8 m_param[4];          // controller parameters A, B, C and throttle
	u16 m_format[5];        // format parameters: IOPB words 3-6 and 8 as written
	drive_size m_size[2];

	bool m_berr;
	u8 m_irq_level;         // the level we're asserting, 0 for none
	u8 m_vector;
};

DECLARE_DEVICE_TYPE(VME_XYLOGICS7053, vme_xylogics7053_device)

#endif // MAME_BUS_VME_XYLOGICS7053_H
