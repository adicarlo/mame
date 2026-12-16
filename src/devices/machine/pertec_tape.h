// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_MACHINE_PERTEC_TAPE_H
#define MAME_MACHINE_PERTEC_TAPE_H

#pragma once

#include "imagedev/simh_tape_image.h"

class pertec_tape_device : public device_t
{
public:
	// the command lines, as go() takes them
	enum : u8
	{
		FN_WFM   = 0x01, // write filemark
		FN_ERASE = 0x02,
		FN_EDIT  = 0x04,
		FN_WRITE = 0x08,
		FN_REV   = 0x10  // reverse
	};

	pertec_tape_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	// data, one callback per strobe
	auto read_strobe() { return m_rstr_cb.bind(); }     // the byte read
	auto write_strobe() { return m_wstr_cb.bind(); }    // returns the byte to write
	auto last_word() { return m_lwd_cb.bind(); }        // last word, sampled just before the write strobe

	// pulses
	auto filemark() { return m_fmk_cb.bind(); }
	auto hard_error() { return m_her_cb.bind(); }

	// from the controller
	void go(u8 function);       // trailing edge of the initiate command pulse
	void enable_w(int state);   // formatter enable; inactive stops the tape
	void rewind();
	void unload();              // rewind, unload and go off line

	// to the controller, 1 = active
	int formatter_busy_r() const { return m_state != STATE_IDLE; }
	int data_busy_r() const { return m_data_busy; }
	int ready_r() const { return loaded() && !m_rewinding; }
	int online_r() const { return loaded(); }
	int rewinding_r() const { return m_rewinding; }
	int load_point_r() const;
	int end_of_tape_r() const;
	int write_protect_r() const;

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr u32 BUFFER_SIZE = 0x20000;

	enum : u8
	{
		STATE_IDLE,
		STATE_START,    // up to speed, across the gap
		STATE_READ,
		STATE_WRITE,
		STATE_ERASE,    // until last word
		STATE_STOP,     // the last of the block has gone by
		STATE_GAP       // data busy is off, formatter busy still on
	};

	bool loaded() const { return m_image->get_file() != nullptr; }
	u64 tape_capacity(u64 image_size);

	TIMER_CALLBACK_MEMBER(motion);
	TIMER_CALLBACK_MEMBER(rewound);
	void start_block();
	void read_block();
	void search();
	void write_byte();
	void finish(attotime const &delay);
	void pulse(devcb_write_line &cb);

	required_device<simh_tape_image_device> m_image;

	devcb_write8 m_rstr_cb;
	devcb_read8 m_wstr_cb;
	devcb_read_line m_lwd_cb;
	devcb_write_line m_fmk_cb;
	devcb_write_line m_her_cb;

	emu_timer *m_motion_timer;
	emu_timer *m_rewind_timer;

	std::unique_ptr<u8 []> m_buffer;
	u64 m_eot;          // where the end of tape marker is
	u32 m_length;       // bytes in the block
	u32 m_index;
	u8 m_function;
	u8 m_state;
	bool m_data_busy;
	bool m_rewinding;
	bool m_enabled;
	u64 m_erase_pos;        // how far a variable length erase has got
};

DECLARE_DEVICE_TYPE(PERTEC_TAPE, pertec_tape_device)

#endif // MAME_MACHINE_PERTEC_TAPE_H
