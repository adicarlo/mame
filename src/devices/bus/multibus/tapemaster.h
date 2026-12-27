// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_TAPEMASTER_H
#define MAME_BUS_MULTIBUS_TAPEMASTER_H

#pragma once

#include "multibus.h"

#include "cpu/i8089/i8089.h"
#include "machine/pertec_tape.h"

class multibus_tapemaster_device
	: public device_t
	, public device_multibus_interface
{
public:
	multibus_tapemaster_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual tiny_rom_entry const *device_rom_region() const override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr unsigned FIFO_SIZE = 64;

	// data control register (U2)
	enum : u8
	{
		DC_LAST_WORD_EN = 0x01,
		DC_INITIALIZED  = 0x02,
		DC_LOCK_EN      = 0x04,
		DC_TIMEOUT_EN   = 0x08,
		DC_READ         = 0x10,
		DC_WRITE        = 0x20
	};

	// tape command register (U18)
	enum : u8
	{
		TC_GO        = 0x01,
		TC_REWIND    = 0x02,
		TC_UNLOAD    = 0x04,
		TC_FORMATTER = 0x08,
		TC_HIGHSPEED = 0x10,
		TC_THRESHOLD = 0x20
	};

	// Multibus
	void channel_attention_w(u8 data);
	void software_reset_w(u8 data);
	TIMER_CALLBACK_MEMBER(attention);
	TIMER_CALLBACK_MEMBER(software_reset);
	void board_reset();

	// 8089
	void iop_mem_map(address_map &map) ATTR_COLD;
	void iop_io_map(address_map &map) ATTR_COLD;
	u16 mem_r(offs_t offset, u16 mem_mask);
	void mem_w(offs_t offset, u16 data, u16 mem_mask);
	u16 reg_r(offs_t offset, u16 mem_mask);
	void reg_w(offs_t offset, u16 data, u16 mem_mask);
	void fifo_w(offs_t offset, u16 data, u16 mem_mask);
	void int_out(int state);
	void no_acknowledge(offs_t address);

	// drive
	void tape_read_strobe(u8 data);
	u8 tape_write_strobe();
	int tape_last_word() const;
	TIMER_CALLBACK_MEMBER(tape_timeout);
	bool selected() const { return !(m_function & 0xe0); }

	void command_w(u8 data);
	void data_control_w(u8 data);
	void clear_status();
	void count_byte();
	void fifo_push(u8 data);
	u8 fifo_pop();
	void update_lines();

	required_device<i8089_device> m_iop;
	required_device<pertec_tape_device> m_tape;
	required_ioport m_config;

	memory_access<24, 1, 0, ENDIANNESS_LITTLE>::specific m_mem;

	emu_timer *m_attention_timer;
	emu_timer *m_reset_timer;
	emu_timer *m_tape_timer;

	bool m_installed;
	u8 m_level;             // Multibus interrupt line
	u32 m_scp;              // startup address, from jumpers 31-50
	bool m_startup;         // reading the system configuration pointer (U90)
	u8 m_page;              // A23-A20 (U100)

	u8 m_fifo[FIFO_SIZE];
	u8 m_fifo_head;
	u8 m_fifo_count;

	u16 m_counter;
	bool m_last_word;
	u8 m_command;
	u8 m_function;
	u8 m_data_control;
	u8 m_capture;           // hard error, corrected error, end of tape, filemark (U11)
	bool m_memory_timeout;
	bool m_tape_timeout;
	bool m_read_overflow;
	bool m_write_underflow;
	bool m_tape_trigger;    // the tape time-out's trigger input
};

DECLARE_DEVICE_TYPE(MULTIBUS_TAPEMASTER, multibus_tapemaster_device)

#endif // MAME_BUS_MULTIBUS_TAPEMASTER_H
