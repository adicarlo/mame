// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_QIC02_ARCHIVE_H
#define MAME_BUS_QIC02_ARCHIVE_H

#pragma once

#include "qic02.h"

#include "imagedev/simh_tape_image.h"

class qic02_archive_device
	: public device_t
	, public device_qic02_interface
{
public:
	qic02_archive_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	// device_qic02_interface: host to drive
	virtual void onl_w(int state) override;
	virtual void req_w(int state) override;
	virtual void rst_w(int state) override;
	virtual void xfr_w(int state) override;

	virtual u8 data_r() override;
	virtual void data_w(u8 data) override;

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_qic02_interface: unused, the drive drives these
	virtual void ack_w(int state) override { }
	virtual void rdy_w(int state) override { }
	virtual void exc_w(int state) override { }
	virtual void dir_w(int state) override { }

private:
	enum state : u8
	{
		IDLE,           // READY when not in an exception
		COMMAND,        // command taken, waiting for REQUEST to drop
		STATUS,         // status byte on the bus
		WRITE,          // taking a block
		READ,           // giving a block
		BUSY,           // tape moving
	};

	enum mode : u8 { MODE_NONE, MODE_WRITE, MODE_READ };

	enum event : int
	{
		EV_ACCEPT,      // READY after a command byte is taken
		EV_EXECUTE,     // after REQUEST drops
		EV_STATUS_NEXT, // next status byte
		EV_READY,       // READY again, idle or between blocks
		EV_READ_BLOCK,  // the next block read from tape
	};

	TIMER_CALLBACK_MEMBER(timer);
	u64 tape_capacity(u64 image_size) const;

	void set_rdy(bool state);
	void set_exc(bool state);
	void set_dir(bool state);
	void set_ack(bool state);

	void reset_drive();
	void execute();
	void command_done();
	void exception(u8 st0, u8 st1);
	void offline();
	void start_read();
	void read_block();
	void write_block();
	u8 status_byte(unsigned n) const;
	bool cartridge() const;

	required_device<simh_tape_image_device> m_image;
	emu_timer *m_timer;

	// the cable
	bool m_onl, m_req, m_rst, m_xfr;
	bool m_rdy, m_exc, m_dir, m_ack;
	u8 m_host_data;
	u8 m_drive_data;

	u8 m_state;
	u8 m_mode;
	u8 m_command;
	u8 m_select;
	bool m_at_position;     // continue from the tape position, not from BOT
	bool m_last_wfm;        // the last write command was a file mark
	bool m_wrote;           // a WRITE was issued since the tape left BOT
	u8 m_st0, m_st1;        // status bits latched until read
	u8 m_status[6];
	unsigned m_status_index;
	u8 m_buf[512];
	unsigned m_count;
	attotime m_tape_free;   // when the tape has written the blocks buffered
};

DECLARE_DEVICE_TYPE(QIC02_ARCHIVE, qic02_archive_device)

#endif // MAME_BUS_QIC02_ARCHIVE_H
