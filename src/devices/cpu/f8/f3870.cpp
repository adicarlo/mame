// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*****************************************************************************

    Fairchild F3870 / Mostek MK3870 single-chip F8 microcomputer, and the
    MK38P70 piggyback-EPROM variant

    Sources: "3870 F8 Microcomputer Data Book" (Mostek, 1981).  Page numbers
    below are the printed ones (III-n; the PDF page is n+25).

    This is the F8 core (f8.cpp) wrapped with the on-chip pieces the 3850 does
    not have: program ROM, executable RAM, ports 0/1/4/5, the interrupt
    control port (6) and the timer (7).  Unlike the F3853/F3856 devices in
    machine/f3853.cpp, the interrupt logic is part of the CPU device, so the
    ROMC interrupt acknowledge goes straight to int_acknowledge().

    Clocking (III-33, III-34): the external time base is divided by two to give
    phi.  A machine cycle is 4 phi (short) or 6 phi (long); the F8 core counts
    its m_icount in phi, so cycles here are phi and the device clock is the
    crystal.

    I/O pins are logically inverted (see port_r/port_w).  This is explicit for
    the F3872/F3876 sheets and for the data-book application notes ("PORTS NEG
    TRUE", "DATA AT OUTPUT IS TRUE, SO IT MUST BE COMPLEMENTED GOING OUT"),
    and it is the only way the port 4 STROBE note "use it as an input strobe
    by doing a dummy output of H'00' to Port 4" (III-133) makes sense for a
    quasi-bidirectional pin.  For the MK3870 sheet itself this is INFERRED
    from those siblings.

    Timer accuracy shortcuts:
    - The prescaler and counter are not stepped by a device timer.  State is
      brought up to date lazily from the CPU's phi cycle count whenever
      anything observes or changes it (sync()), and one emu_timer is armed
      for the next time-out only when it would raise an interrupt.
    - The interrupt request is seen by the core at its next instruction
      boundary, which models the book's ordering (III-30) but not the quoted
      +-6 phi synchronisation jitter (III-26).
    - Minimum EXT INT pulse widths (III-30) are not enforced.

*****************************************************************************/

#include "emu.h"
#include "f3870.h"


DEFINE_DEVICE_TYPE(F3870, f3870_device, "f3870", "Fairchild F3870")
DEFINE_DEVICE_TYPE(MK38P70, mk38p70_device, "mk38p70", "Mostek MK38P70")


f3870_device::f3870_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	f3870_device(mconfig, F3870, tag, owner, clock, 0x800, 0)
{ }

f3870_device::f3870_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, u32 rom_size, u32 ram_size) :
	f8_cpu_device(mconfig, type, tag, owner, clock),
	m_program_config("program", ENDIANNESS_BIG, 8, 16, 0, address_map_constructor(FUNC(f3870_device::program_map), this)),
	m_io_config("io", ENDIANNESS_BIG, 8, 8, 0, address_map_constructor(FUNC(f3870_device::io_map), this)),
	m_read_port(*this, 0xff),
	m_write_port(*this),
	m_strobe_callback(*this),
	m_timer(nullptr),
	m_strobe_timer(nullptr),
	m_rom_size(rom_size),
	m_ram_size(ram_size),
	m_ext_pin(1) // pulled up (mask option, III-81)
{
	// interrupt acknowledge comes from our own timer/EXT INT logic
	int_cycle_callback().set(*this, FUNC(f3870_device::int_acknowledge));
}

mk38p70_device::mk38p70_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	f3870_device(mconfig, MK38P70, tag, owner, clock, 0x800, 0x40) // external 2716, 64 bytes RAM (III-82, III-83)
{ }


device_memory_interface::space_config_vector f3870_device::memory_space_config() const
{
	return space_config_vector {
		std::make_pair(AS_PROGRAM, &m_program_config),
		std::make_pair(AS_DATA,    &m_regs_config),
		std::make_pair(AS_IO,      &m_io_config)
	};
}

void f3870_device::program_map(address_map &map)
{
	// 12-bit address registers (PO, P, DC, DC1): the 4K space repeats (III-82)
	assert(m_rom_size + m_ram_size <= 0x1000);
	if (m_rom_size)
		map(0x0000, m_rom_size - 1).mirror(0xf000).rom().region(DEVICE_SELF, 0);
	if (m_ram_size)
		map(0x1000 - m_ram_size, 0x0fff).mirror(0xf000).ram();
}

void f3870_device::io_map(address_map &map)
{
	map(0x00, 0x01).rw(FUNC(f3870_device::port_r<0>), FUNC(f3870_device::port_w<0>));
	map(0x04, 0x05).rw(FUNC(f3870_device::port_r<2>), FUNC(f3870_device::port_w<2>));
	map(0x06, 0x06).rw(FUNC(f3870_device::icp_r), FUNC(f3870_device::icp_w));
	map(0x07, 0x07).rw(FUNC(f3870_device::timer_r), FUNC(f3870_device::timer_w));
}


void f3870_device::device_start()
{
	f8_cpu_device::device_start();

	m_timer = timer_alloc(FUNC(f3870_device::timer_event), this);
	m_strobe_timer = timer_alloc(FUNC(f3870_device::strobe_event), this);

	std::fill(std::begin(m_latch), std::end(m_latch), 0);
	m_icp = 0;
	m_count = 0;
	m_modulo = 0;
	m_phase = 0;
	m_sync_cycle = 0;
	m_event_cycle = 0;
	m_timer_latch = false;
	m_ext_latch = false;
	m_strobe_step = 0;

	save_item(NAME(m_latch));
	save_item(NAME(m_icp));
	save_item(NAME(m_count));
	save_item(NAME(m_modulo));
	save_item(NAME(m_phase));
	save_item(NAME(m_sync_cycle));
	save_item(NAME(m_event_cycle));
	save_item(NAME(m_timer_latch));
	save_item(NAME(m_ext_latch));
	save_item(NAME(m_ext_pin));
	save_item(NAME(m_strobe_step));
}

void f3870_device::device_reset()
{
	// PC0 -> PC1, PC0 = 0, ICB cleared (III-20)
	f8_cpu_device::device_reset();

	// ports 4, 5, 6 and 7 are loaded with 00; ports 0 and 1 are "unchanged or
	// undefined" (III-20/21), so they keep their latch (0 after power-on).
	// Every port's pins are re-announced so a driver sees the current levels.
	m_latch[2] = m_latch[3] = 0;
	m_icp = 0;
	m_count = m_modulo = 0;
	m_phase = 0;
	m_sync_cycle = total_cycles();
	m_timer_latch = m_ext_latch = false; // ICB/latches cleared by reset (III-28 figure)
	m_strobe_step = 0;
	m_timer->reset();
	m_strobe_timer->reset();
	m_strobe_callback(1);

	for (int i = 0; i < 4; i++)
		m_write_port[i](u8(~m_latch[i]));

	update_irq();
}


//-------------------------------------------------
//  I/O ports 0, 1, 4, 5
//-------------------------------------------------

/*
    The pins are logically inverted relative to the accumulator: OUT latches
    the accumulator, the pin driver outputs the complement.  A pin is an input
    when its latch bit is 0 (pin driven high through the pull-up), and an
    external source pulls it low.  IN gives the complement of the pin, so with
    nothing connected IN returns what was last written.
*/

template <int N>
u8 f3870_device::port_r(offs_t offset)
{
	const int n = N + offset; // ports 0, 1, 4, 5 -> 0..3
	const u8 pins = u8(~m_latch[n]) & m_read_port[n](0);
	return ~pins;
}

template <int N>
void f3870_device::port_w(offs_t offset, u8 data)
{
	const int n = N + offset;
	m_latch[n] = data;
	m_write_port[n](u8(~data));

	if (n == 2)
	{
		// STROBE: one low pulse after the output has completed; low about
		// 3 phi after the data is valid, for 8 to 12 phi (III-90:
		// t(I/O-S) = 3 phi, tSL = 8..12 phi).  Middle of the range used.
		if (m_strobe_step == 2)
			m_strobe_callback(1);
		m_strobe_step = 1;
		m_strobe_timer->adjust(cycles_to_attotime(3));
	}
}

TIMER_CALLBACK_MEMBER(f3870_device::strobe_event)
{
	if (m_strobe_step == 1)
	{
		m_strobe_step = 2;
		m_strobe_callback(0);
		m_strobe_timer->adjust(cycles_to_attotime(10));
	}
	else
	{
		m_strobe_step = 0;
		m_strobe_callback(1);
	}
}


//-------------------------------------------------
//  Interrupt control port (6) and timer (7), III-25..III-31
//-------------------------------------------------

/*
    ICP bits: 0 EXT INT enable, 1 timer interrupt enable, 2 EXT INT active
    level (1 = high), 3 timer start, 4 pulse width mode (else interval),
    5 /2, 6 /5, 7 /20 prescale.  Prescalers multiply: 2, 5, 10, 20, 40, 100, 200.
    Interval mode with no prescale bit set is event counter mode.
    Pulse width mode with no prescale bit is not described; /1 is assumed.
*/

unsigned f3870_device::prescale() const
{
	return (BIT(m_icp, 5) ? 2 : 1) * (BIT(m_icp, 6) ? 5 : 1) * (BIT(m_icp, 7) ? 20 : 1);
}

// true while the prescaler is being clocked by phi (interval mode, or pulse
// width mode with EXT INT at its active level)
bool f3870_device::counting() const
{
	if (!BIT(m_icp, 3))
		return false;
	if (pulse_mode())
		return ext_active();
	return prescale() > 1;
}

// bring prescaler, counter and timer latch up to the phi cycle count "now"
void f3870_device::sync(u64 now)
{
	if (now <= m_sync_cycle)
		return;
	const u64 delta = now - m_sync_cycle;
	m_sync_cycle = now;

	if (!counting())
		return;

	const u64 div = prescale();
	const u64 total = m_phase + delta;
	m_phase = total % div;
	advance(total / div);
}

// apply prescaler outputs.  Each one steps the counter down; the step from
// 01 reloads the modulo register and sets the timer request latch, so a
// modulo of 00 gives 256 counts (III-26).
void f3870_device::advance(u64 ticks)
{
	const u64 first = m_count ? m_count : 256; // ticks until the first time-out
	if (ticks < first)
	{
		m_count -= u8(ticks);
		return;
	}
	ticks -= first;
	m_timer_latch = true; // latched even while ICP bit 1 is clear (III-26)
	const u64 period = m_modulo ? m_modulo : 256;
	m_count = m_modulo - u8(ticks % period);
}

void f3870_device::update_irq()
{
	const bool req = (m_timer_latch && BIT(m_icp, 1)) || (m_ext_latch && BIT(m_icp, 0));
	set_input_line(F8_INPUT_LINE_INT_REQ, req ? ASSERT_LINE : CLEAR_LINE);
}

// arm the one-shot for the next time-out, if it would interrupt the CPU
void f3870_device::schedule()
{
	m_timer->reset();
	if (!counting() || !BIT(m_icp, 1) || m_timer_latch)
		return;

	const u64 div = prescale();
	const u64 first = m_count ? m_count : 256;
	const u64 cycles = (div - m_phase) + (first - 1) * div;
	m_event_cycle = m_sync_cycle + cycles;
	m_timer->adjust(cycles_to_attotime(cycles));
}

TIMER_CALLBACK_MEMBER(f3870_device::timer_event)
{
	sync(m_event_cycle);
	update_irq();
	schedule();
}

u8 f3870_device::icp_r()
{
	// bit 7 is the EXT INT pin level whatever the active level is; the rest
	// read 0 (III-25)
	return m_ext_pin ? 0x80 : 0x00;
}

void f3870_device::icp_w(u8 data)
{
	sync(total_cycles());

	// stopping the timer resets the prescaler (III-25)
	if (BIT(m_icp, 3) && !BIT(data, 3))
		m_phase = 0;

	m_icp = data;

	// the external request is not held while its enable is clear (III-30)
	if (!BIT(m_icp, 0))
		m_ext_latch = false;

	// the prescaler only runs while it is in use; keep the phase in range
	if (prescale() > 1)
		m_phase %= prescale();
	else
		m_phase = 0;

	update_irq();
	schedule();
}

u8 f3870_device::timer_r()
{
	sync(total_cycles());
	return m_count;
}

void f3870_device::timer_w(u8 data)
{
	sync(total_cycles());

	// load counter and modulo register, reset the prescaler and drop any
	// pending timer request (III-25)
	m_count = m_modulo = data;
	m_phase = 0;
	m_timer_latch = false;

	update_irq();
	schedule();
}

void f3870_device::ext_int_w(int state)
{
	state = state ? 1 : 0;
	if (state == m_ext_pin)
		return;

	sync(total_cycles());

	const bool was_active = ext_active();
	m_ext_pin = state;
	const bool now_active = ext_active();

	if (pulse_mode())
	{
		// the prescaler is held reset while inactive; the request latch is set
		// on the trailing edge (III-28/29)
		if (was_active && !now_active)
		{
			m_phase = 0;
			if (BIT(m_icp, 0))
				m_ext_latch = true;
		}
	}
	else if (!was_active && now_active)
	{
		// edge triggered on the transition to the active level (III-30)
		if (BIT(m_icp, 0))
			m_ext_latch = true;

		// event counter mode counts these transitions (III-29/30)
		if (BIT(m_icp, 3) && prescale() == 1)
			advance(1);
	}

	update_irq();
	schedule();
}

// ROMC 0F: the interrupting element puts the low vector byte on the bus.
// Timer has priority (III-30).  The request latch clears on acknowledge.
u16 f3870_device::int_acknowledge()
{
	sync(total_cycles());

	u16 vector = 0x0020;
	if (m_timer_latch && BIT(m_icp, 1))
		m_timer_latch = false;
	else if (m_ext_latch && BIT(m_icp, 0))
	{
		m_ext_latch = false;
		vector = 0x00a0;
	}
	else
		logerror("%s: spurious interrupt acknowledge\n", machine().describe_context());

	update_irq();
	schedule();
	return vector;
}
