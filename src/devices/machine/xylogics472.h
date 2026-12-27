// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_MACHINE_XYLOGICS472_H
#define MAME_MACHINE_XYLOGICS472_H

#pragma once

#include "machine/pertec_tape.h"
#include "machine/xylogics_iopb.h"

// The commands and drive of the Xylogics 472 tape controller
class xylogics472_device_base : public xylogics_iopb_device_base
{
protected:
	xylogics472_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock);

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;

	virtual void controller_reset() override;
	virtual void execute() override;
	virtual bool iopb_store() override;
	virtual bool is_error(u8 code) const override;
	virtual bool interrupt_each() const override;
	virtual bool drive_ready() override;

private:
	bool online() const { return !BIT(m_cur[3], 8, 3) && m_tape->online_r(); }
	bool reverse() const { return BIT(m_cur[0], 13); }
	bool swap() const { return BIT(m_cur[0], 15); }

	TIMER_CALLBACK_MEMBER(poll);
	void go(u8 function);
	void stopped();
	void end(u8 code);

	void read_strobe(u8 data);
	u8 write_strobe();
	int last_byte() const;
	void step_address();
	void flush_word();

	required_device<pertec_tape_device> m_tape;

	emu_timer *m_poll_timer;

	u8 m_function;      // the tape command running
	bool m_active;      // false while a command waits for a rewind
	bool m_busy_seen;   // the drive has turned on data busy
	bool m_filemark;
	bool m_hard_error;
	bool m_bus_error;
	bool m_long;        // the record has more bytes than were asked for

	u16 m_remain;       // bytes, records or filemarks to go
	u16 m_actual;       // the last count done

	u16 m_data_reloc;   // the data address
	u16 m_data_addr;
	u32 m_word_addr;    // the bus word being put together or taken apart
	u16 m_word;
	u16 m_word_mask;    // the bytes in it
};

#endif // MAME_MACHINE_XYLOGICS472_H
