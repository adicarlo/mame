// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*****************************************************************************

    Fairchild F3870 / Mostek MK3870 single-chip F8 microcomputer
    (and the MK38P70 piggyback-EPROM variant)

    An F3850 CPU core plus on-chip ROM, scratchpad RAM, optional executable
    RAM, four 8-bit I/O ports (0, 1, 4, 5), an interrupt control port (6),
    a binary timer (7) and a port 4 STROBE output.

    Page numbers cited in this device are the printed ones in the 1981
    3870 F8 Microcomputer Data Book (III-n is PDF page n+25).

    Variants: the MK3870/xy suffix gives ROM size in K (x) and 0 = no
    executable RAM, 2 = 64 bytes of executable RAM at 0xFC0-0xFFF (y).
    This device defaults to the original 2K ROM, no RAM part (/20); use
    set_rom_size() and set_ram_size() for the others.  The MK38P70/02 has
    no ROM of its own: an external 2716-type EPROM supplies the program,
    modelled here as the same device ROM region.  (III-82, III-83)

*****************************************************************************/

#ifndef MAME_CPU_F8_F3870_H
#define MAME_CPU_F8_F3870_H

#pragma once

#include "f8.h"


class f3870_device : public f8_cpu_device
{
public:
	f3870_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// ROM at 0x000 (size in bytes, max 0x1000; region is the device's own ROM region),
	// executable RAM at the top of the 4K space (0 or 0x40)
	f3870_device &set_rom_size(u32 size) { m_rom_size = size; return *this; }
	f3870_device &set_ram_size(u32 size) { m_ram_size = size; return *this; }

	// Ports 0, 1, 4 and 5.  The callbacks see PIN levels (see f3870.cpp for the
	// inversion between accumulator and pins): the write callback gets the level
	// the chip drives, the read callback supplies the level an external source
	// forces onto the pin (return 0xff for "nothing pulling low").
	auto read_p0() { return m_read_port[0].bind(); }
	auto read_p1() { return m_read_port[1].bind(); }
	auto read_p4() { return m_read_port[2].bind(); }
	auto read_p5() { return m_read_port[3].bind(); }
	auto write_p0() { return m_write_port[0].bind(); }
	auto write_p1() { return m_write_port[1].bind(); }
	auto write_p4() { return m_write_port[2].bind(); }
	auto write_p5() { return m_write_port[3].bind(); }

	// STROBE pin: idles high, pulses low after an OUT to port 4
	auto strobe_callback() { return m_strobe_callback.bind(); }

	// EXT INT pin level (the active level is chosen by the program)
	void ext_int_w(int state);

protected:
	f3870_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, u32 rom_size, u32 ram_size);

	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_execute_interface implementation: the clock is the time base
	// (crystal) and phi is half of it
	virtual u64 execute_clocks_to_cycles(u64 clocks) const noexcept override { return (clocks + 2 - 1) / 2; }
	virtual u64 execute_cycles_to_clocks(u64 cycles) const noexcept override { return cycles * 2; }

	// device_memory_interface implementation
	virtual space_config_vector memory_space_config() const override;

private:
	void program_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	template <int N> u8 port_r(offs_t offset);
	template <int N> void port_w(offs_t offset, u8 data);
	u8 icp_r();
	void icp_w(u8 data);
	u8 timer_r();
	void timer_w(u8 data);

	u16 int_acknowledge();

	unsigned prescale() const;
	bool pulse_mode() const { return BIT(m_icp, 4); }
	bool ext_active() const { return bool(m_ext_pin) == bool(BIT(m_icp, 2)); }
	bool counting() const;
	void sync(u64 now);
	void advance(u64 ticks);
	void update_irq();
	void schedule();
	TIMER_CALLBACK_MEMBER(timer_event);
	TIMER_CALLBACK_MEMBER(strobe_event);

	address_space_config m_program_config;
	address_space_config m_io_config;

	devcb_read8::array<4> m_read_port;
	devcb_write8::array<4> m_write_port;
	devcb_write_line m_strobe_callback;

	emu_timer *m_timer;
	emu_timer *m_strobe_timer;

	u32 m_rom_size;
	u32 m_ram_size;

	u8 m_latch[4];          // accumulator-polarity output latches of ports 0, 1, 4, 5
	u8 m_icp;               // interrupt control port (write only)
	u8 m_count;             // timer down counter
	u8 m_modulo;            // modulo-N (time constant) register
	u32 m_phase;            // phi cycles since the last prescaler output
	u64 m_sync_cycle;       // phi cycle count the timer state is valid at
	u64 m_event_cycle;      // phi cycle count the scheduled timer event happens at
	bool m_timer_latch;     // timer interrupt request latch
	bool m_ext_latch;       // external interrupt request latch
	u8 m_ext_pin;           // EXT INT pin level
	u8 m_strobe_step;       // 0 idle, 1 waiting to go low, 2 low
};

// Mostek MK38P70: piggyback EPROM version, 64 bytes of executable RAM
class mk38p70_device : public f3870_device
{
public:
	mk38p70_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);
};

DECLARE_DEVICE_TYPE(F3870, f3870_device)
DECLARE_DEVICE_TYPE(MK38P70, mk38p70_device)

#endif // MAME_CPU_F8_F3870_H
