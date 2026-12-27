// license:BSD-3-Clause
// copyright-holders:AJR
/**********************************************************************

    Am9513A/Am9513 System Timing Controller (STC)

    The Am9513 is a five-channel counter/timer circuit introduced by
    AMD around 1980. (It was also sold as the AmZ8073, apparently due
    to a licensing deal with Zilog to develop Z8000 peripherals. No
    company is known to have second-sourced the device, however.)
    Clock source, edge selection, gating and retriggering are
    programmable for each channel. There is also a frequency divider
    which can take any of the 15 normal counter inputs and divide it
    by any number between 1 and 16.

    All internal counters are 16 bits wide (except the internal 4-bit
    counter for the FOUT divider, which is not externally accessible).
    The device defaults to an 8-bit external interface after being
    powered on or a programmed master reset, but can be configured to
    work more efficiently with an 16-bit data bus.

    There is no reset line, though the device does reset itself when
    it powers on, and there is a "master reset" software command.

    For a full description of each counter mode, see the datasheet.

**********************************************************************/

#include "emu.h"
#include "am9513.h"

#include "coreutil.h"

#include <algorithm>

#define LOG_MODE  (1U << 1)
#define LOG_INPUT (1U << 2)
#define LOG_TC    (1U << 3)
//#define VERBOSE (LOG_GENERAL | LOG_MODE)

#include "logmacro.h"


//**************************************************************************
//  TYPE DEFINITIONS
//**************************************************************************

DEFINE_DEVICE_TYPE(AM9513, am9513_device, "am9513", "Am9513 STC")
DEFINE_DEVICE_TYPE(AM9513A, am9513a_device, "am9513a", "Am9513A STC")


//**************************************************************************
//  HELPERS
//**************************************************************************

namespace {

// Returned by next_event when no edge will do more than change a count
constexpr u64 NO_EVENT = ~u64(0);


//-------------------------------------------------
//  active_edges - number of rising or falling
//  edges up to and including the given position
//-------------------------------------------------

constexpr u64 active_edges(u64 position, u32 scale, bool falling)
{
	// Odd edges are rising, even edges are falling
	if (scale > 1)
		position /= scale;
	return (position + (falling ? 0 : 1)) / 2;
}


//-------------------------------------------------
//  is_bcd - return true if all four digits are
//  decimal
//-------------------------------------------------

constexpr bool is_bcd(u16 data)
{
	return (data & 0x000f) < 0x000a && (data & 0x00f0) < 0x00a0 && (data & 0x0f00) < 0x0a00 && (data & 0xf000) < 0xa000;
}

} // anonymous namespace


//**************************************************************************
//  DEVICE CONSTRUCTION AND INITIALIZATION
//**************************************************************************

//-------------------------------------------------
//  am9513_device - constructor
//-------------------------------------------------

am9513_device::am9513_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, bool is_am9513a)
	: device_t(mconfig, type, tag, owner, clock)
	, m_out_cb(*this)
	, m_fout_cb(*this)
	, m_is_am9513a(is_am9513a)
	, m_fout_gate(-1)
{
}

am9513_device::am9513_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: am9513_device(mconfig, AM9513, tag, owner, clock, false)
{
}

am9513a_device::am9513a_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: am9513_device(mconfig, AM9513A, tag, owner, clock, true)
{
}


//-------------------------------------------------
//  device_start - device-specific startup
//-------------------------------------------------

void am9513_device::device_start()
{
	// Power-on reset
	m_dpr = 0x1f;
	m_mmr = 0;
	m_write_prefetch = true;
	m_status = 0;
	m_scaler_rate = 0;
	m_scaler_position = 0;
	m_base_position = 0;
	m_base_time = attotime::zero;
	m_event_position = NO_EVENT;
	m_syncing = false;
	m_driving_fout = false;
	m_fout = true;
	m_fout_counter = 16;
	std::fill(std::begin(m_count), std::end(m_count), 0);
	std::fill(std::begin(m_counter_load), std::end(m_counter_load), 0);
	std::fill(std::begin(m_counter_hold), std::end(m_counter_hold), 0);
	std::fill(std::begin(m_counter_mode), std::end(m_counter_mode), 0x0b00);
	std::fill(std::begin(m_alarm), std::end(m_alarm), 0);
	std::fill(std::begin(m_counter_armed), std::end(m_counter_armed), false);
	std::fill(std::begin(m_counter_running), std::end(m_counter_running), false);
	std::fill(std::begin(m_alternate_count), std::end(m_alternate_count), false);
	std::fill(std::begin(m_retrigger), std::end(m_retrigger), false);
	std::fill(std::begin(m_tc), std::end(m_tc), false);
	std::fill(std::begin(m_toggle), std::end(m_toggle), false);

	// Unused SRC and GATE inputs are typically grounded
	std::fill(std::begin(m_src), std::end(m_src), false);
	std::fill(std::begin(m_gate), std::end(m_gate), false);
	std::fill(std::begin(m_gate_active), std::end(m_gate_active), false);

	// Alternate gate inputs should be tied high if not used
	std::fill(std::begin(m_gate_alt), std::end(m_gate_alt), true);

	m_event_timer = timer_alloc(FUNC(am9513_device::event_timer), this);

	// Save device state
	save_item(NAME(m_dpr));
	save_item(NAME(m_mmr));
	save_item(NAME(m_status));
	save_item(NAME(m_write_prefetch));
	save_item(NAME(m_count));
	save_item(NAME(m_counter_load));
	save_item(NAME(m_counter_hold));
	save_item(NAME(m_counter_mode));
	save_item(NAME(m_alarm));
	save_item(NAME(m_counter_armed));
	save_item(NAME(m_counter_running));
	save_item(NAME(m_alternate_count));
	save_item(NAME(m_retrigger));
	save_item(NAME(m_src));
	save_item(NAME(m_gate));
	save_item(NAME(m_gate_alt));
	save_item(NAME(m_gate_active));
	save_item(NAME(m_tc));
	save_item(NAME(m_toggle));
	save_item(NAME(m_scaler_rate));
	save_item(NAME(m_scaler_position));
	save_item(NAME(m_base_position));
	save_item(NAME(m_base_time));
	save_item(NAME(m_event_position));
	save_item(NAME(m_fout));
	save_item(NAME(m_fout_counter));

	// Synchronize clearing of OUT n
	machine().scheduler().synchronize(timer_expired_delegate(FUNC(am9513_device::clear_outputs), this));
}


//-------------------------------------------------
//  clear_outputs - output initial clear state
//  (delayed until all devices have started)
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(am9513_device::clear_outputs)
{
	for (int c = 0; c < 5; c++)
		m_out_cb[c](0);
}


//-------------------------------------------------
//  master_reset - software-controlled reset
//-------------------------------------------------

void am9513_device::master_reset()
{
	LOGMASKED(LOG_MODE, "Master reset\n");

	// Clear master mode register
	set_master_mode(0);

	// Enable prefetch for write
	m_write_prefetch = true;

	// Clear TC state
	std::fill(std::begin(m_tc), std::end(m_tc), false);
	std::fill(std::begin(m_toggle), std::end(m_toggle), false);

	// Disarm all counters and initialize counter mode, load and hold registers
	for (int c = 0; c < 5; c++)
	{
		disarm_counter(c);
		set_counter_mode(c, 0x0b00);
		m_counter_load[c] = 0;
		m_counter_hold[c] = 0;
	}
}


//**************************************************************************
//  FREQUENCY SCALER
//**************************************************************************

// F1 is the input clock, and F2-F5 are taps on a single counter that divides
// it. Nothing but the clock and the scaler ratio (MM15) affects that counter,
// so its position follows from the time alone.
//
// A timer event on every edge of F1 would be very slow. Most edges only change
// the value in a counter, which cannot be seen until something accesses this
// device. The timer is therefore set only for the next edge that can change an
// output or a terminal count, and sync() accounts for the edges before it.

//-------------------------------------------------
//  freq_scale - number of F1 cycles in one cycle
//  of F1-F5
//-------------------------------------------------

u32 am9513_device::freq_scale(int f) const
{
	u32 scale = 1;
	while (f-- > 0)
		scale *= BIT(m_mmr, 15) ? 10 : 16;
	return scale;
}


//-------------------------------------------------
//  scaler_position - scaler position at a given
//  time
//-------------------------------------------------

u64 am9513_device::scaler_position(const attotime &time) const
{
	if (time <= m_base_time)
		return m_base_position;

	const attotime elapsed = time - m_base_time;
	u64 ticks = elapsed.as_ticks(m_scaler_rate);

	// Both conversions round down, so as_ticks can give one less than the value passed to from_ticks
	if (attotime::from_ticks(ticks + 1, m_scaler_rate) <= elapsed)
		ticks++;
	return m_base_position + ticks;
}


//-------------------------------------------------
//  counts_scaler - return true if the source of
//  a counter follows from the scaler position:
//  F1-F5, or a GATE input wired to FOUT when FOUT
//  is divided from one of them
//-------------------------------------------------

bool am9513_device::counts_scaler(int c) const
{
	const int source = BIT(m_counter_mode[c], 8, 4);
	if (source >= 11)
		return true;

	// Until the gate has followed a change of FOUT (after a reset, for one), fout_used makes that change an event
	return m_fout_gate >= 0 && source == (m_fout_gate + 6) && fout_source() >= 11 && !BIT(m_mmr, 12) && m_gate[m_fout_gate] == m_fout;
}


//-------------------------------------------------
//  edge_position - scaler position of the nth
//  active edge from now of a counter's source
//-------------------------------------------------

u64 am9513_device::edge_position(int c, u32 n) const
{
	const int source = BIT(m_counter_mode[c], 8, 4);
	const bool falling = BIT(m_counter_mode[c], 12);
	if (source >= 11)
	{
		const u32 scale = freq_scale(source - 11);
		const u64 edge = active_edges(m_scaler_position, scale, falling) + n;
		return (2 * edge - (falling ? 0 : 1)) * scale;
	}
	else
	{
		// Every other change of FOUT is an active edge
		const u32 scale = freq_scale(fout_source() - 11);
		const u64 changes = 2 * u64(n) - ((m_fout == falling) ? 1 : 0);
		return (m_scaler_position / scale + m_fout_counter + (changes - 1) * fout_divider()) * scale;
	}
}


//-------------------------------------------------
//  edges_until - number of active edges of a
//  counter's source from now up to and including
//  the given scaler position
//-------------------------------------------------

u32 am9513_device::edges_until(int c, u64 position) const
{
	const int source = BIT(m_counter_mode[c], 8, 4);
	const bool falling = BIT(m_counter_mode[c], 12);
	if (source >= 11)
	{
		const u32 scale = freq_scale(source - 11);
		return active_edges(position, scale, falling) - active_edges(m_scaler_position, scale, falling);
	}
	else
	{
		const u32 scale = freq_scale(fout_source() - 11);
		const u64 ticks = position / scale - m_scaler_position / scale;
		if (ticks < u64(m_fout_counter))
			return 0;

		const u64 changes = 1 + (ticks - m_fout_counter) / fout_divider();
		return (changes + ((m_fout == falling) ? 1 : 0)) / 2;
	}
}


//-------------------------------------------------
//  next_event - find the position of the next
//  edge that may do more than change a count
//-------------------------------------------------

u64 am9513_device::next_event() const
{
	u64 next = NO_EVENT;

	for (int c = 0; c < 5; c++)
	{
		if (counts_scaler(c) && count_enabled(c))
			next = std::min(next, edge_position(c, edges_to_event(c)));
	}

	const int source = fout_source();
	if (source >= 11 && fout_used())
	{
		const u32 scale = freq_scale(source - 11);
		next = std::min(next, (m_scaler_position / scale + m_fout_counter) * scale);
	}

	return next;
}


//-------------------------------------------------
//  advance_scaler - move to a position before the
//  next event, updating the counters in one go
//-------------------------------------------------

void am9513_device::advance_scaler(u64 position)
{
	for (int c = 0; c < 5; c++)
	{
		if (!counts_scaler(c) || !count_enabled(c))
			continue;

		const u32 edges = edges_until(c, position);
		if (edges == 0)
			continue;

		const bool up = BIT(m_counter_mode[c], 3);
		if (edges == edges_to_tc(c))
		{
			// Stop at a TC that changes nothing outside the counter; the edge that ends it is an event
			assert(hidden_tc(c));
			m_tc[c] = true;
			m_count[c] = m_counter_load[c];
			m_alternate_count[c] = !m_alternate_count[c];
			LOGMASKED(LOG_TC, "Counter %d: Terminal count (%u reloaded)\n", c + 1, m_count[c]);
		}
		else if (BIT(m_counter_mode[c], 4))
		{
			const u32 count = bcd_2_dec(m_count[c]);
			m_count[c] = dec_2_bcd((up ? (count + edges) : (count + 10000 - edges)) % 10000);
		}
		else
		{
			m_count[c] += up ? edges : -edges;
		}
	}

	const int source = fout_source();
	if (source >= 11)
	{
		const u32 scale = freq_scale(source - 11);
		const u64 edges = position / scale - m_scaler_position / scale;
		if (edges < u64(m_fout_counter))
		{
			m_fout_counter -= edges;
		}
		else
		{
			// FOUT has changed, which is an event if anything uses it: only its state has to be kept
			const u64 excess = edges - m_fout_counter;
			const int divider = fout_divider();
			if (!BIT(excess / divider, 0))
				m_fout = !m_fout;
			m_fout_counter = divider - excess % divider;
			if (m_fout_gate >= 0 && !BIT(m_mmr, 12))
				m_gate[m_fout_gate] = m_fout;
		}
	}

	m_scaler_position = position;
}


//-------------------------------------------------
//  scaler_edge - process the edges of F1-F5 at
//  the current position
//-------------------------------------------------

void am9513_device::scaler_edge()
{
	for (int f = 0; f < 5; f++)
	{
		// F2-F5 can only change when the frequency before them does
		const u32 scale = freq_scale(f);
		if (m_scaler_position % scale != 0)
			break;

		const bool level = BIT(m_scaler_position / scale, 0);
		const int source = f + 11;
		for (int c = 0; c < 5; c++)
		{
			if (BIT(m_counter_mode[c], 8, 4) == source && BIT(m_counter_mode[c], 12) == !level)
				count_edge(c);
		}

		// FOUT Source = Fn
		if (fout_source() == source)
			fout_tick();
	}
}


//-------------------------------------------------
//  advance_to - process all events up to the
//  given position, and return the position of the
//  next one
//-------------------------------------------------

u64 am9513_device::advance_to(u64 position)
{
	m_syncing = true;
	u64 next = next_event();
	while (next <= position)
	{
		advance_scaler(next - 1);
		m_scaler_position = next;
		scaler_edge();
		next = next_event();
	}
	if (position > m_scaler_position)
		advance_scaler(position);
	m_syncing = false;

	return next;
}


//-------------------------------------------------
//  sync - bring the counters and outputs up to
//  the current time
//-------------------------------------------------

void am9513_device::sync()
{
	// Outputs may be wired back to inputs: those changes belong to the edge being processed
	if (m_syncing || m_scaler_rate == 0)
		return;

	advance_to(scaler_position(machine().time()));
}


//-------------------------------------------------
//  update_timer - set the timer for the next
//  event; needed after any change of state
//-------------------------------------------------

void am9513_device::update_timer()
{
	if (!m_syncing)
		set_timer((m_scaler_rate != 0) ? next_event() : NO_EVENT);
}


//-------------------------------------------------
//  set_timer - set the timer for an event at the
//  given position
//-------------------------------------------------

void am9513_device::set_timer(u64 next)
{
	m_event_position = next;
	if (next == NO_EVENT)
	{
		m_event_timer->adjust(attotime::never);
	}
	else
	{
		const attotime now = machine().time();
		const attotime when = m_base_time + attotime::from_ticks(next - m_base_position, m_scaler_rate);
		m_event_timer->adjust((when > now) ? (when - now) : attotime::zero);
	}
}


//-------------------------------------------------
//  event_timer - an output or a terminal count
//  may be due to change
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(am9513_device::event_timer)
{
	// The position is known, so it does not have to be worked out from the time. If the timer was set late,
	// the events missed since then follow at once.
	set_timer(advance_to(m_event_position));
}


//-------------------------------------------------
//  device_clock_changed - called when the
//  device clock is altered in any way
//-------------------------------------------------

void am9513_device::device_clock_changed()
{
	// Count at the old rate up to now
	sync();

	m_base_time = machine().time();
	m_base_position = m_scaler_position;
	m_scaler_rate = clock() * 2;
	LOG("F1 = %u Hz\n", clock());

	update_timer();
}


//**************************************************************************
//  MASTER MODE SELECTION
//**************************************************************************

//-------------------------------------------------
//  set_master_mode - master mode control
//-------------------------------------------------

void am9513_device::set_master_mode(u16 data)
{
	u16 old_mmr = m_mmr;
	m_mmr = data;

	// Time-of-Day options
	if ((m_mmr & 0x0003) != (old_mmr & 0x0003))
	{
		switch (m_mmr & 0x0003)
		{
		case 0: LOGMASKED(LOG_MODE, "TOD Disabled\n"); break;
		case 1: LOGMASKED(LOG_MODE, "TOD Enabled (/5 Input)\n"); break;
		case 2: LOGMASKED(LOG_MODE, "TOD Enabled (/6 Input)\n"); break;
		case 3: LOGMASKED(LOG_MODE, "TOD Enabled (/10 Input)\n"); break;
		}
	}

	// Comparator enable
	if (BIT(m_mmr, 2) != BIT(old_mmr, 2))
		LOGMASKED(LOG_MODE, "Compare 1 %s\n", BIT(m_mmr, 2) ? "Enabled" : "Disabled");
	if (BIT(m_mmr, 3) != BIT(old_mmr, 3))
		LOGMASKED(LOG_MODE, "Compare 2 %s\n", BIT(m_mmr, 3) ? "Enabled" : "Disabled");

	// FOUT Source/Divider selection
	if ((m_mmr & 0x0ff0) != (old_mmr & 0x0ff0))
	{
		int source = (m_mmr >> 4) & 15;
		int divider = (m_mmr >> 8) & 15;
		if (source == 0)
			source = 11;
		if (divider == 0)
			divider = 16;

		if (source >= 11 && source <= 15)
			LOGMASKED(LOG_MODE, "FOUT = F%d / %d\n", source - 10, divider);
		else if (source >= 6 && source <= 10)
			LOGMASKED(LOG_MODE, "FOUT = GATE %d / %d\n", source - 5, divider);
		else
			LOGMASKED(LOG_MODE, "FOUT = SRC %d / %d\n", source, divider);
	}

	// MM12: FOUT gate control
	if (BIT(m_mmr, 12) != BIT(old_mmr, 12))
		LOGMASKED(LOG_MODE, "FOUT: Gate %s\n", BIT(m_mmr, 12) ? "Off" : "On");

	// MM13: Data bus width
	if (BIT(m_mmr, 13) != BIT(old_mmr, 13))
	{
		LOGMASKED(LOG_MODE, "Data Bus Width = %d-Bit\n", BIT(m_mmr, 13) ? 16 : 8);
		init_gates();
	}

	// MM14: Data pointer sequencing
	if (BIT(m_mmr, 14) != BIT(old_mmr, 14))
		LOGMASKED(LOG_MODE, "%s Data Pointer Increment\n", BIT(m_mmr, 14) ? "Disable" : "Enable");

	// MM15: Scaler ratio control
	if (BIT(m_mmr, 15) != BIT(old_mmr, 15))
		LOGMASKED(LOG_MODE, "%s Frequency Division\n", BIT(m_mmr, 15) ? "BCD" : "Binary");

	// FOUT is low while its gate is off
	if (BIT(m_mmr, 12) != BIT(old_mmr, 12) && m_fout)
		write_fout(!BIT(m_mmr, 12));
}


//**************************************************************************
//  COUNTER CONTROL
//**************************************************************************

//-------------------------------------------------
//  counter_is_mode_x - return true if the counter
//  is configured for the special Mode X
//-------------------------------------------------

bool am9513_device::counter_is_mode_x(int c) const
{
	// Am9513A only: CM7-CM5 = 1, CM15-CM13 = EDGE
	return m_is_am9513a && (m_counter_mode[c] & 0xc0e0) == 0xc0e0;
}


//-------------------------------------------------
//  compare_count - determine comparator output
//  for Counter 1 or Counter 2
//-------------------------------------------------

bool am9513_device::compare_count(int c) const
{
	assert(c == 0 || c == 1);

	// TOD special case: Comparator 2 does 32-bit comparison when Comparator 1 is also activated
	if (c == 1 && BIT(m_mmr, 2) && (m_mmr & 0x0003) != 0)
		return m_count[0] == m_alarm[0] && m_count[1] == m_alarm[1];
	else
		return m_count[c] == m_alarm[c];
}


//-------------------------------------------------
//  set_counter_mode - handle counter mode changes
//-------------------------------------------------

void am9513_device::set_counter_mode(int c, u16 data)
{
	if ((data & 0xe0e0) != (m_counter_mode[c] & 0xe0e0))
	{
		// CM15-CM13, CM7-CM5: Mode selection and gating control
		int mode = ((data >> 5) & 7) * 3;
		switch (data & 0xe000)
		{
		case 0x0000:
			mode += 'A';
			LOGMASKED(LOG_MODE, "Counter %d: Mode %c selected (no gating)\n", c + 1, mode);
			break;

		case 0x2000:
			mode += 'B';
			LOGMASKED(LOG_MODE, "Counter %d: Mode %c selected (active high TC%d)\n", c + 1, mode, c);
			break;

		case 0x4000:
		case 0x6000:
			mode += 'B';
			LOGMASKED(LOG_MODE, "Counter %d: Mode %c selected (active high GATE %d)\n", c + 1, mode, BIT(data, 13) ? c + 2 : c);
			break;

		case 0x8000:
		case 0xa000:
			mode += 'B';
			LOGMASKED(LOG_MODE, "Counter %d: Mode %c selected (active %s GATE %d)\n", c + 1, mode, BIT(data, 13) ? "low" : "high", c + 1);
			break;

		case 0xc000:
		case 0xe000:
			mode += 'C';
			LOGMASKED(LOG_MODE, "Counter %d: Mode %c selected (%s edge GATE %d)\n", c + 1, mode, BIT(data, 13) ? "falling" : "rising", c + 1);
			break;
		}
	}

	if ((data & 0x1f00) != (m_counter_mode[c] & 0x1f00))
	{
		// CM11-CM8: Source selection
		// CM12: Source edge control
		int source = (data >> 8) & 15;
		if (source >= 11 && source <= 15)
			LOGMASKED(LOG_MODE, "Counter %d: Count on %s edge of F%d\n", c + 1, BIT(data, 12) ? "falling" : "rising", source - 10);
		else if (source >= 6 && source <= 10)
			LOGMASKED(LOG_MODE, "Counter %d: Count on %s edge of GATE %d\n", c + 1, BIT(data, 12) ? "falling" : "rising", source - 5);
		else if (source == 0)
			LOGMASKED(LOG_MODE, "Counter %d: Count on %s edge of TC%d\n", c + 1, BIT(data, 12) ? "falling" : "rising", c);
		else
			LOGMASKED(LOG_MODE, "Counter %d: Count on %s edge of SRC %d\n", c + 1, BIT(data, 12) ? "falling" : "rising", source);
	}

	if ((data & 0x0018) != (m_counter_mode[c] & 0x0018))
		LOGMASKED(LOG_MODE, "Counter %d: %s %s count %s\n", c + 1, BIT(data, 4) ? "BCD" : "Binary", BIT(data, 3) ? "up" : "down", BIT(data, 5) ? "repetitively" : "once");

	if ((data & 0x0007) != (m_counter_mode[c] & 0x0007))
	{
		// CM2-CM0: Output form
		switch (data & 0x0007)
		{
		case 0x0000:
			LOGMASKED(LOG_MODE, "Counter %d: Output low (inactive)\n", c + 1);
			set_output(c, false);
			break;

		case 0x0004:
			LOGMASKED(LOG_MODE, "Counter %d: Output high impedance (inactive)\n", c + 1);
			break;

		case 0x0001:
			if (c < 2 && BIT(m_mmr, c + 2))
				set_output(c, compare_count(c));
			else
			{
				LOGMASKED(LOG_MODE, "Counter %d: Output active high TC pulse\n", c + 1);
				set_output(c, m_tc[c]);
			}
			break;

		case 0x0005:
			if (c < 2 && BIT(m_mmr, c + 2))
				set_output(c, !compare_count(c));
			else
			{
				LOGMASKED(LOG_MODE, "Counter %d: Output active low TC pulse\n", c + 1);
				set_output(c, !m_tc[c]);
			}
			break;

		case 0x0002:
		case 0x0003: // SCP-300F sets this up; why?
			if (c < 2 && BIT(m_mmr, c + 2))
				set_output(c, compare_count(c));
			else
			{
				LOGMASKED(LOG_MODE, "Counter %d: Output toggle on TC\n", c + 1);
				set_output(c, m_toggle[c]);
			}
			break;

		default:
			LOGMASKED(LOG_MODE, "Counter %d: Output mode %d (illegal)\n", c + 1, data & 0x0007);
			break;
		}
	}

	m_counter_mode[c] = data;
	if ((data & 0x00c0) != 0x0080)
		m_retrigger[c] = false;
	init_gates();
}


//-------------------------------------------------
//  arm_counter - arm a particular counter
//-------------------------------------------------

void am9513_device::arm_counter(int c)
{
	if (!m_counter_armed[c])
	{
		LOG("Counter %d: Arming counter\n", c + 1);
		m_counter_armed[c] = true;

		// Count starts upon first active gate edge after arming in Modes C, F, I, L, O, R, X
		m_counter_running[c] = (m_counter_mode[c] & 0xc000) != 0xc000;
	}
	m_alternate_count[c] = false;
}


//-------------------------------------------------
//  disarm_counter - disarm a particular counter
//-------------------------------------------------

void am9513_device::disarm_counter(int c)
{
	if (m_counter_armed[c])
	{
		LOG("Counter %d: Disarming counter\n", c + 1);
		m_counter_armed[c] = false;
		m_counter_running[c] = false;
	}
}


//-------------------------------------------------
//  save_counter - capture the current count
//-------------------------------------------------

void am9513_device::save_counter(int c)
{
	m_counter_hold[c] = m_count[c];
	LOG("Counter %d: Count %u saved\n", c + 1, m_count[c]);
}


//**************************************************************************
//  OUTPUT CONTROL
//**************************************************************************


//-------------------------------------------------
//  set_output - set one of the 5 main outputs
//-------------------------------------------------

void am9513_device::set_output(int c, bool state)
{
	// SR1-SR5 track the output state
	if (BIT(m_status, c + 1) == state)
		return;

	if (state)
		m_status |= 1 << (c + 1);
	else
		m_status &= ~(1 << (c + 1));
	m_out_cb[c](state);
}


//-------------------------------------------------
//  set_toggle - output level control for TC
//  toggle mode
//-------------------------------------------------

void am9513_device::set_toggle(int c, bool state)
{
	m_toggle[c] = state;
	if ((m_counter_mode[c] & 0x0006) == 0x0002)
		set_output(c, state);
}


//-------------------------------------------------
//  set_tc - register terminal count status
//-------------------------------------------------

void am9513_device::set_tc(int c, bool state)
{
	// TC stays active if the value reloaded at TC leads to another TC on the next count
	const bool held = state && m_tc[c];
	m_tc[c] = state;

	// TC output is disabled when comparator is enabled
	if (c >= 2 || !BIT(m_mmr, 2 + c))
	{
		switch (m_counter_mode[c] & 0x0007)
		{
		case 0x0001:
			// Active high TC pulse
			set_output(c, state);
			break;
		case 0x0002:
		case 0x0003: // SCP-300F sets this up; why?
			// TC toggled output (toggles on every count if TC stays active)
			if (!state || held)
				set_toggle(c, !m_toggle[c]);
			break;
		case 0x0005:
			// Active low TC pulse
			set_output(c, !state);
			break;
		}
	}

	// No edge for the next counter
	if (held)
		return;

	// TCn-1 = TC5 for Counter 1
	int d = (c + 1) % 5;

	// TC cascading
	if ((m_counter_mode[d] & 0x1f00) == (state ? 0x0000 : 0x1000))
	{
		LOGMASKED(LOG_TC, "Counter %d: TC cascade Next Count %u \n", c + 1, m_count[d]);

		count_edge(d);

	}

	// TC gating
	if ((m_counter_mode[d] & 0xe000) == 0x2000)
		gate_count(d);
}


//**************************************************************************
//  SOURCE INPUTS
//**************************************************************************

//-------------------------------------------------
//  write_source - register state changes on SRC
//  input lines
//-------------------------------------------------

void am9513_device::write_source(int s, bool level)
{
	if (level == m_src[s])
		return;

	sync();
	m_src[s] = level;
	LOGMASKED(LOG_INPUT, "Source %d: %s edge\n", s + 1, level ? "Rising" : "Falling");

	for (int c = 0; c < 5; c++)
	{
		if ((m_counter_mode[c] & 0x0f00) >> 8 == (s + 1) && BIT(m_counter_mode[c], 12) == !level)
			count_edge(c);
	}

	// FOUT Source = SRC n
	if ((m_mmr & 0x00f0) >> 4 == (s + 1))
		fout_tick();

	update_timer();
}


//**************************************************************************
//  COUNTER OPERATION
//**************************************************************************

//-------------------------------------------------
//  count_enabled - return true if the counter
//  will count the next active edge of its source
//-------------------------------------------------

bool am9513_device::count_enabled(int c) const
{
	// Counting cannot be disabled or gated during TC
	if (m_tc[c])
		return true;

	if (!m_counter_running[c])
		return false;

	// Modes B, E, H, K, N & Q: Count only during active gate level
	const int gating = BIT(m_counter_mode[c], 13, 3);
	return m_gate_active[c] || gating < 1 || gating > 5;
}


//-------------------------------------------------
//  edges_to_tc - number of counts until the
//  counter reaches zero (valid BCD digits only)
//-------------------------------------------------

u32 am9513_device::edges_to_tc(int c) const
{
	const bool bcd = BIT(m_counter_mode[c], 4);
	const u32 modulus = bcd ? 10000 : 65536;
	const u32 count = bcd ? bcd_2_dec(m_count[c]) : m_count[c];
	return (BIT(m_counter_mode[c], 3) || count == 0) ? (modulus - count) : count;
}


//-------------------------------------------------
//  hidden_tc - return true if the start of TC has
//  no effect outside the counter
//-------------------------------------------------

bool am9513_device::hidden_tc(int c) const
{
	// Only for counters that repeat from the load register and need no retriggering
	const u16 mode = m_counter_mode[c];
	if ((mode & 0x0060) != 0x0020 || (mode & 0xc000) == 0xc000)
		return false;

	// The toggled output changes at the end of TC, but the pulse outputs follow TC itself
	if ((mode & 0x0007) != 0x0002)
		return false;

	// The next counter may count or be gated by TC
	const u16 next_mode = m_counter_mode[(c + 1) % 5];
	return (next_mode & 0x0f00) != 0 && (next_mode & 0xe000) != 0x2000;
}


//-------------------------------------------------
//  edges_to_event - number of counts until the
//  terminal count or an output may change
//-------------------------------------------------

u32 am9513_device::edges_to_event(int c) const
{
	// TC lasts for one count, and the first count after a retrigger loads the counter
	if (m_tc[c] || m_retrigger[c])
		return 1;

	const bool bcd = BIT(m_counter_mode[c], 4);
	const bool tod = c < 2 && (m_mmr & 0x0003) != 0;
	const bool compare = c < 2 && BIT(m_mmr, c + 2);

	// Take the less common cases one count at a time: time of day, BCD comparison, invalid BCD digits
	if (tod || (bcd && (compare || !is_bcd(m_count[c]))))
		return 1;

	u32 result = edges_to_tc(c);

	if (compare)
	{
		const int output = m_counter_mode[c] & 0x0007;
		if (output == 1 || output == 2 || output == 5)
		{
			// The comparator output is updated by each count, so if it is active now the next count may clear it
			if (BIT(m_status, c + 1) == (output != 5))
				return 1;

			const u16 distance = BIT(m_counter_mode[c], 3) ? (m_alarm[c] - m_count[c]) : (m_count[c] - m_alarm[c]);
			if (distance != 0)
				result = std::min<u32>(result, distance);
		}
	}
	else if (hidden_tc(c))
	{
		// The end of TC is the first change that shows
		result++;
	}

	return result;
}


//-------------------------------------------------
//  count_edge - gate and count active edges
//-------------------------------------------------

void am9513_device::count_edge(int c)
{
	if (!count_enabled(c))
		return;

	// Like the load command, a retrigger does not prevent a TC that is due on this edge
	const bool load = m_retrigger[c];
	m_retrigger[c] = false;
	step_counter(c, load);
}


//-------------------------------------------------
//  reload_from_hold - return true if the current
//  reload source of the counter is the hold
//  register rather than the load register
//-------------------------------------------------

bool am9513_device::reload_from_hold(int c) const
{
	if (counter_is_mode_x(c))
		return false;

	// Modes S & V: Reload from hold register when gate is high
	else if ((m_counter_mode[c] & 0x00c0) == 0x00c0)
		return m_gate_active[c];

	// Modes G, H, I, J, K & L: Alternating reload, from the hold register on the first TC after arming
	else if ((m_counter_mode[c] & 0x00c0) == 0x0040)
		return !m_alternate_count[c];

	else
		return false;
}


//-------------------------------------------------
//  step_counter - advance the counter by one step
//  and/or reload it from the specified register
//  N.B. The "load counter" command works by
//  causing an internal step and so can affect TC
//-------------------------------------------------

void am9513_device::step_counter(int c, bool force_load)
{
	if (BIT(m_counter_mode[c], 3))
	{
		// CM3 = 1: Count up
		++m_count[c];

		// CM4 = 1: BCD adjustment
		if (BIT(m_counter_mode[c], 4))
		{
			if ((m_count[c] & 0x000f) >= 0x000a)
				m_count[c] += 0x0006;

			if (c == 0 && (m_mmr & 0x0003) == 0x0001)
			{
				// TOD: 50Hz
				if ((m_count[c] & 0x00f0) >= 0x0050)
					m_count[c] += 0x00b0;
			}
			else if (c == 0 && (m_mmr & 0x0003) == 0x0002)
			{
				// TOD: 60Hz
				if ((m_count[c] & 0x00f0) >= 0x0060)
					m_count[c] += 0x00a0;
			}
			else if (c == 1 && (m_mmr & 0x0003) != 0)
			{
				// TOD: minutes
				if ((m_count[c] & 0x00f0) >= 0x0060)
					m_count[c] += 0x00a0;
			}
			else
			{
				if ((m_count[c] & 0x00f0) >= 0x00a0)
					m_count[c] += 0x0060;
			}

			if ((m_count[c] & 0x0f00) >= 0x0a00)
				m_count[c] += 0x0600;

			if (c == 0 && (m_mmr & 0x0003) != 0)
			{
				// TOD: seconds
				if ((m_count[c] & 0xf000) >= 0x6000)
					m_count[c] += 0xa000;
			}
			else if (c == 1 && (m_mmr & 0x0003) != 0)
			{
				// TOD: hours
				if ((m_count[c] & 0xff00) >= 0x2400)
					m_count[c] += 0xdc00;
			}
			else
			{
				if ((m_count[c] & 0xf000) >= 0xa000)
					m_count[c] += 0x6000;
			}
		}
	}
	else
	{
		// CM3 = 0: Count down
		--m_count[c];

		// CM4 = 1: BCD adjustment
		if (BIT(m_counter_mode[c], 4))
		{
			if ((m_count[c] & 0x000f) >= 0x000a)
				m_count[c] -= 0x0006;

			if (c == 0 && (m_mmr & 0x0003) == 0x0001)
			{
				// TOD: 50Hz
				if ((m_count[c] & 0x00f0) >= 0x0050)
					m_count[c] -= 0x00b0;
			}
			else if (c == 0 && (m_mmr & 0x0003) == 0x0002)
			{
				// TOD: 60Hz
				if ((m_count[c] & 0x00f0) >= 0x0060)
					m_count[c] -= 0x00a0;
			}
			else if (c == 1 && (m_mmr & 0x0003) != 0)
			{
				// TOD: minutes
				if ((m_count[c] & 0x00f0) >= 0x0060)
					m_count[c] -= 0x00a0;
			}
			else
			{
				if ((m_count[c] & 0x00f0) >= 0x00a0)
					m_count[c] -= 0x0060;
			}

			if ((m_count[c] & 0x0f00) >= 0x0a00)
				m_count[c] -= 0x0600;

			if (c == 0 && (m_mmr & 0x0003) != 0)
			{
				// TOD: seconds
				if ((m_count[c] & 0xf000) >= 0x6000)
					m_count[c] -= 0xa000;
			}
			else if (c == 1 && (m_mmr & 0x0003) != 0)
			{
				// TOD: hours
				if ((m_count[c] & 0xff00) >= 0x2400)
					m_count[c] -= 0xdc00;
			}
			else
			{
				if ((m_count[c] & 0xf000) >= 0xa000)
					m_count[c] -= 0x6000;
			}
		}
	}

	if (m_count[c] == 0)
	{
		set_tc(c, true);
		m_count[c] = reload_from_hold(c) ? m_counter_hold[c] : m_counter_load[c];
		m_alternate_count[c] = !m_alternate_count[c];
		LOGMASKED(LOG_TC, "Counter %d: Terminal count (%u reloaded)\n", c + 1, m_count[c]);

		// Modes A, B, C, N & O: disarm counter after counting to TC once
		if ((m_counter_mode[c] & 0x0060) == 0x0000)
			disarm_counter(c);

		// Modes G, H, I & S: disarm counter after counting to TC twice
		if ((m_counter_mode[c] & 0x0060) == 0x0040 && !m_alternate_count[c])
			disarm_counter(c);

		// Modes C, F, O, R & X: retriggering required after first TC
		// Modes I & L: retriggering required after second TC
		if ((m_counter_mode[c] & 0xc000) == 0xc000 && ((m_counter_mode[c] & 0x00c0) != 0x0040 || !m_alternate_count[c]))
			m_counter_running[c] = false;
	}
	else
	{
		// Drive counter out of TC
		if (m_tc[c])
			set_tc(c, false);

		// Load if requested
		if (force_load)
		{
			// A disarmed counter is loaded from the load register, except in Modes S & V
			const bool from_hold = reload_from_hold(c) && (m_counter_armed[c] || (m_counter_mode[c] & 0x00c0) == 0x00c0);
			m_count[c] = from_hold ? m_counter_hold[c] : m_counter_load[c];
			LOG("Counter %d: %u loaded\n", c + 1, m_count[c]);
		}
	}

	// Active comparators
	if (c < 2 && BIT(m_mmr, c + 2))
	{
		switch (m_counter_mode[c] & 0x0007)
		{
		case 0x0001:
		case 0x0002:
			// Active high comparator output
			set_output(c, compare_count(c));
			break;

		case 0x0005:
			// Active low comparator output
			set_output(c, !compare_count(c));
			break;
		}
	}
}


//**************************************************************************
//  HARDWARE GATING
//**************************************************************************

//-------------------------------------------------
//  counter_uses_gate - return true if GATE g + 1
//  is selected as the gate (or as the Mode S & V
//  reload source select) for a counter
//-------------------------------------------------

bool am9513_device::counter_uses_gate(int c, int g) const
{
	if (g == c)
		return BIT(m_counter_mode[c], 15) || (m_counter_mode[c] & 0xe0c0) == 0x00c0;
	else if (g == (c + 1) % 5)
		return (m_counter_mode[c] & 0xe000) == 0x4000;
	else if (g == (c + 4) % 5)
		return (m_counter_mode[c] & 0xe000) == 0x6000;
	else
		return false;
}


//-------------------------------------------------
//  gate_level - return true if the gate selected
//  for a counter is at its active level
//-------------------------------------------------

bool am9513_device::gate_level(int c) const
{
	bool state = false;
	switch (m_counter_mode[c] & 0xe000)
	{
	case 0x0000:
		// No gating, but in Modes S & V GATE N selects the reload source
		state = (m_counter_mode[c] & 0x00c0) == 0x00c0 && m_gate[c];
		break;

	case 0x2000:
		// TCN-1 (TC5 for Counter 1)
		state = m_tc[(c + 4) % 5];
		break;

	case 0x4000:
		// GATE N+1
		state = m_gate[(c + 1) % 5];
		break;

	case 0x6000:
		// GATE N-1
		state = m_gate[(c + 4) % 5];
		break;

	case 0x8000:
	case 0xc000:
		// GATE N, active high level or rising edge
		state = m_gate[c];
		break;

	case 0xa000:
	case 0xe000:
		// GATE N, active low level or falling edge
		state = !m_gate[c];
		break;
	}

	// GATE NA is ANDed with the selected gate after the polarity selection
	return state && (bus_is_16_bit() || m_gate_alt[c]);
}


//-------------------------------------------------
//  init_gates - find the gate states after a
//  change of mode, which is not a gate edge
//-------------------------------------------------

void am9513_device::init_gates()
{
	for (int c = 0; c < 5; c++)
		m_gate_active[c] = gate_level(c);
}


//-------------------------------------------------
//  gate_count - track active gate state for each
//  counter
//-------------------------------------------------

void am9513_device::gate_count(int c)
{
	const bool state = gate_level(c);
	if (m_gate_active[c] == state)
		return;

	m_gate_active[c] = state;
	LOGMASKED(LOG_INPUT, "Counter %d: Gate %sactive\n", c + 1, state ? "" : "in");

	// Active gate edge handling for armed counters
	if (state && m_counter_armed[c])
	{
		// Mode X: transfer counter into Hold register but continue counting
		if (counter_is_mode_x(c))
			m_counter_hold[c] = m_count[c];

		// Modes N, O, Q & R: hardware retriggering (the next source edge loads the counter)
		if ((m_counter_mode[c] & 0x00c0) == 0x0080)
		{
			m_counter_hold[c] = m_count[c];
			m_retrigger[c] = true;
		}

		// Modes C, F, I, L, O, R & X: start count on active gate edge
		if ((m_counter_mode[c] & 0xc000) == 0xc000)
			m_counter_running[c] = true;
	}
}


//-------------------------------------------------
//  write_gate - register state changes on the
//  GATE n inputs
//-------------------------------------------------

void am9513_device::write_gate(int g, bool level)
{
	// The gate may be wired to FOUT, so its level has to be current
	sync();
	if (level == m_gate[g])
		return;

	m_gate[g] = level;

	// Check for selection of GATE n as source for any counter
	for (int c = 0; c < 5; c++)
	{
		if ((m_counter_mode[c] & 0x0f00) >> 8 == (g + 6) && BIT(m_counter_mode[c], 12) == !level)
			count_edge(c);
	}

	// Check for selection of GATE n as control (or Mode S & V reload source) for any counter
	for (int c = 0; c < 5; c++)
	{
		if (counter_uses_gate(c, g))
			gate_count(c);
	}

	// Check for selection of GATE n as source for FOUT
	if ((m_mmr & 0x00f0) >> 4 == (g + 6))
		fout_tick();

	update_timer();
}


//-------------------------------------------------
//  write_gate_alt - register state on GATE nA
//  inputs (only available in 8-bit mode)
//-------------------------------------------------

void am9513_device::write_gate_alt(int c, bool level)
{
	if (bus_is_16_bit())
	{
		logerror("Gate %dA written when configured as DB%d\n", c + 1, c + 8);
		return;
	}

	sync();
	m_gate_alt[c] = level;

	gate_count(c);
	update_timer();
}


//**************************************************************************
//  DATA PORT MUX
//**************************************************************************

//-------------------------------------------------
//  describe_register - diagnostic helper
//-------------------------------------------------

std::string am9513_device::describe_register() const
{
	switch (m_dpr)
	{
	case 0x17:
		return std::string("Master Mode");
	case 0x1f:
		return std::string("Status");
	case 0x07:
	case 0x0f:
		return string_format("Counter %d Alarm", BIT(m_dpr, 3) ? 2 : 1);
	case 0x01:
	case 0x02:
	case 0x03:
	case 0x04:
	case 0x05:
		return string_format("Counter %d Mode", m_dpr & 7);
	case 0x09:
	case 0x0a:
	case 0x0b:
	case 0x0c:
	case 0x0d:
		return string_format("Counter %d Load", m_dpr & 7);
	case 0x11: case 0x19:
	case 0x12: case 0x1a:
	case 0x13: case 0x1b:
	case 0x14: case 0x1c:
	case 0x15: case 0x1d:
		return string_format("Counter %d Hold", m_dpr & 7);
	default:
		return string_format("Illegal %02X", m_dpr);
	}
}


//-------------------------------------------------
//  internal_read - read from register selected by
//  the data pointer
//-------------------------------------------------

u16 am9513_device::internal_read() const
{
	switch (m_dpr)
	{
	case 0x17: // Master mode register
		return m_mmr;
	case 0x1f: // Status register
		return m_status | 0xff00;
	case 0x07: // Alarm 1 register
	case 0x0f: // Alarm 2 register
		return m_alarm[BIT(m_dpr, 3)];
	case 0x01: // Counter 1 mode register
	case 0x02: // Counter 2 mode register
	case 0x03: // Counter 3 mode register
	case 0x04: // Counter 4 mode register
	case 0x05: // Counter 5 mode register
		return m_counter_mode[(m_dpr & 7) - 1];
	case 0x09: // Counter 1 load register
	case 0x0a: // Counter 2 load register
	case 0x0b: // Counter 3 load register
	case 0x0c: // Counter 4 load register
	case 0x0d: // Counter 5 load register
		return m_counter_load[(m_dpr & 7) - 1];
	case 0x11: case 0x19: // Counter 1 hold register
	case 0x12: case 0x1a: // Counter 2 hold register
	case 0x13: case 0x1b: // Counter 3 hold register
	case 0x14: case 0x1c: // Counter 4 hold register
	case 0x15: case 0x1d: // Counter 5 hold register
		return m_counter_hold[(m_dpr & 7) - 1];
	default: // Invalid register
		return 0xffff;
	}
}


//-------------------------------------------------
//  internal_read - write to register selected by
//  the data pointer
//-------------------------------------------------

void am9513_device::internal_write(u16 data)
{
	switch (m_dpr)
	{
	case 0x17: // Master mode register
		set_master_mode(data);
		break;
	case 0x1f: // Status register (read only?)
		logerror("Writing %04X to status register\n", data);
		break;
	case 0x07: // Alarm 1 register
	case 0x0f: // Alarm 2 register
		if (m_alarm[BIT(m_dpr, 3)] != data)
			LOG("Counter %d: Alarm = %u\n", BIT(m_dpr, 3) ? 2 : 1, data);
		m_alarm[BIT(m_dpr, 3)] = data;
		break;
	case 0x01: // Counter 1 mode register
	case 0x02: // Counter 2 mode register
	case 0x03: // Counter 3 mode register
	case 0x04: // Counter 4 mode register
	case 0x05: // Counter 5 mode register
		if (m_counter_mode[(m_dpr & 7) - 1] != data)
			LOG("Counter %d: Mode = %04X\n", m_dpr & 7, data);
		set_counter_mode((m_dpr & 7) - 1, data);
		break;
	case 0x09: // Counter 1 load register
	case 0x0a: // Counter 2 load register
	case 0x0b: // Counter 3 load register
	case 0x0c: // Counter 4 load register
	case 0x0d: // Counter 5 load register
		if (m_counter_load[(m_dpr & 7) - 1] != data)
			LOG("Counter %d: Load = %u\n", m_dpr & 7, data);
		m_counter_load[(m_dpr & 7) - 1] = data;
		break;
	case 0x11: case 0x19: // Counter 1 hold register
	case 0x12: case 0x1a: // Counter 2 hold register
	case 0x13: case 0x1b: // Counter 3 hold register
	case 0x14: case 0x1c: // Counter 4 hold register
	case 0x15: case 0x1d: // Counter 5 hold register
		if (m_counter_hold[(m_dpr & 7) - 1] != data)
			LOG("Counter %d: Hold = %u\n", m_dpr & 7, data);
		m_counter_hold[(m_dpr & 7) - 1] = data;
		break;
	default: // Invalid register
		logerror("Writing %04X to register %02X\n", data, m_dpr);
		break;
	}
}


//**************************************************************************
//  PREFETCH LATCH
//**************************************************************************

//-------------------------------------------------
//  advance_dpr - advance the data pointer through
//  one of four cycles after a data read or write
//-------------------------------------------------

void am9513_device::advance_dpr()
{
	if (machine().side_effects_disabled())
		return;

	if (bus_is_16_bit() || !BIT(m_status, 0))
	{
		// Least significant byte (or 16-bit word) transferred next
		m_status |= 0x01;
		if (BIT(m_mmr, 14))
			return;
	}
	else
	{
		// Most significant byte transferred next
		m_status &= 0xfe;
		return;
	}

	// Cycle within group
	switch (m_dpr & 0x18)
	{
	case 0x00: // Mode/Alarm 1 -> Load/Alarm 2
	case 0x08: // Load/Alarm 2 -> Hold/Master Mode
		m_dpr += 0x08;
		return;
	case 0x10: // Hold/Master Mode -> Mode (next counter)/Alarm 1
		m_dpr -= 0x10;
		break;
	case 0x18:
		break;
	}

	// Cycle through groups
	switch (m_dpr & 0x07)
	{
	case 0x05: // Counter 5 -> Counter 1
		m_dpr -= 0x04;
		break;
	case 0x07: // In control group/status cycle
		break;
	default:
		m_dpr += 0x01;
		break;
	}
}


//**************************************************************************
//  CONTROL PORT
//**************************************************************************

//-------------------------------------------------
//  command_write - decode writes to control
//  register
//-------------------------------------------------

void am9513_device::command_write(u8 data)
{
	switch (data & 0xe0)
	{
	case 0x00:
		if ((data & 0x07) == 0x00 || (data & 0x07) == 0x06)
		{
			logerror("Invalid register selected: %02X\n", data);
			break;
		}

		// Load data pointer
		m_dpr = data;

		// Automatic prefetch
		m_status |= 0x01;
		break;

	case 0x20: // Arm
	case 0x40: // Load
	case 0x60: // Load and Arm
		for (int c = 0; c < 5; c++)
		{
			if (BIT(data, c))
			{
				if (BIT(data, 6))
					step_counter(c, true);
				if (BIT(data, 5))
				{
					LOGMASKED(LOG_MODE, "Arm Counter %d\n", c + 1);
					arm_counter(c);
				}
			}
		}
		break;

	case 0x80: // Disarm and Save
	case 0xa0: // Save
	case 0xc0: // Disarm
		for (int c = 0; c < 5; c++)
		{
			if (BIT(data, c))
			{
				if (!BIT(data, 5))
				{
					LOGMASKED(LOG_MODE, "Disarm Counter %d\n", c + 1);
					disarm_counter(c);
				}
				if (!BIT(data, 6))
				{
					LOGMASKED(LOG_MODE, "Save Counter %d\n", c + 1);
					save_counter(c);
				}
			}
		}
		break;

	default:
		switch (data)
		{
		case 0xe0: case 0xe8: // Clear/set MM14 (Enable/Disable data pointer sequencing)
			LOGMASKED(LOG_MODE, "%s Data Pointer Increment\n", BIT(data, 3) ? "Disable" : "Enable");
			m_mmr = ((m_mmr & ~(1 << 14)) | BIT(data, 3) << 14);
			break;
		case 0xe1: case 0xe9: // Clear/set toggle out for counter 1
		case 0xe2: case 0xea: // Clear/set toggle out for counter 2
		case 0xe3: case 0xeb: // Clear/set toggle out for counter 3
		case 0xe4: case 0xec: // Clear/set toggle out for counter 4
		case 0xe5: case 0xed: // Clear/set toggle out for counter 5
			LOGMASKED(LOG_MODE, "Counter %d: %s output\n", data & 7, BIT(data, 3) ? "Set" : "Clear");
			set_toggle((data & 7) - 1, BIT(data, 3));
			break;
		case 0xe6: case 0xee: // Clear/set MM12 (FOUT gate on/FOUT gate off)
			set_master_mode((m_mmr & ~(1 << 12)) | BIT(data, 3) << 12);
			break;
		case 0xe7: case 0xef: // Clear/set MM13 (8-bit bus/16-bit bus)
			LOGMASKED(LOG_MODE, "Data Bus Width = %d-Bit\n", BIT(data, 3) ? 16 : 8);
			m_mmr = ((m_mmr & ~(1 << 13)) | BIT(data, 3) << 13);
			init_gates();
			break;
		case 0xf1: // Step counter 1
		case 0xf2: // Step counter 2
		case 0xf3: // Step counter 3
		case 0xf4: // Step counter 4
		case 0xf5: // Step counter 5
			LOGMASKED(LOG_MODE, "Counter %d: Step\n", data & 7);
			step_counter((data & 7) - 1, false);
			break;
		case 0xff: // Master reset
			master_reset();
			break;
		case 0xf8: case 0xf9: // Enable/disable prefetch for write (Am9513A only)
			if (m_is_am9513a)
			{
				LOGMASKED(LOG_MODE, "Prefetch %s for write operations\n", BIT(data, 0) ? "disabled" : "enabled");
				m_write_prefetch = !BIT(data, 0);
				break;
			}
			[[fallthrough]];
		default:
			logerror("Invalid command: %02X\n", data);
			break;
		}
		break;
	}
}


//-------------------------------------------------
//  status_read - return the status register
//-------------------------------------------------

u8 am9513_device::status_read() const
{
	return m_status;
}


//**************************************************************************
//  DATA BUS MUX
//**************************************************************************

//-------------------------------------------------
//  bus_is_16_bit - determine whether or not the
//  device is configured for a 16-bit bus
//-------------------------------------------------

bool am9513_device::bus_is_16_bit() const
{
	return BIT(m_mmr, 13);
}


//-------------------------------------------------
//  data_read - generic data read access handler
//-------------------------------------------------

u16 am9513_device::data_read()
{
	u16 result = internal_read();
	if (!bus_is_16_bit() && !BIT(m_status, 0))
		result = (result >> 8) | 0xff00;

	// update the data pointer
	advance_dpr();
	return result;
}


//-------------------------------------------------
//  data_write - generic data write access handler
//-------------------------------------------------

void am9513_device::data_write(u16 data)
{
	if (!bus_is_16_bit())
	{
		data &= 0x00ff;
		if (BIT(m_status, 0))
			data |= internal_read() & 0xff00;
		else
			data = (data << 8) | (internal_read() & 0x00ff);
	}
	internal_write(data);

	// update the data pointer
	if (m_write_prefetch)
		advance_dpr();
}


//-------------------------------------------------
//  read8 - 8-bit read access
//-------------------------------------------------

u8 am9513_device::read8(offs_t offset)
{
	if (!machine().side_effects_disabled())
		sync();

	if (BIT(offset, 0))
		return status_read();
	else
		return data_read() & 0x00ff;
}


//-------------------------------------------------
//  write8 - 8-bit write access
//-------------------------------------------------

void am9513_device::write8(offs_t offset, u8 data)
{
	sync();

	if (BIT(offset, 0))
	{
		if (data == 0xef)
			logerror("16-bit data bus selected with 8-bit write\n");
		command_write(data);
	}
	else
		data_write(data | 0xff00);

	update_timer();
}


//-------------------------------------------------
//  read16 - 16-bit read access
//-------------------------------------------------

u16 am9513_device::read16(offs_t offset)
{
	if (!machine().side_effects_disabled())
		sync();

	if (BIT(offset, 0))
		return status_read() | 0xff00;
	else
	{
		if (!bus_is_16_bit())
			logerror("16-bit data read in 8-bit bus mode\n");
		return data_read();
	}
}


//-------------------------------------------------
//  write16 - 16-bit write access
//-------------------------------------------------

void am9513_device::write16(offs_t offset, u16 data)
{
	sync();

	if ((!bus_is_16_bit() || BIT(offset, 0)) && (data & 0xff00) != 0xff00)
		logerror("Errant write of %02X to upper byte of %s register in %d-bit bus mode\n",
				(data & 0xff00) >> 8,
				BIT(offset, 0) ? "control" : "data",
				bus_is_16_bit() ? 16 : 8);

	if (BIT(offset, 0))
	{
		if ((data & 0x00ff) == 0x00e7)
			logerror("8-bit data bus selected with 16-bit write\n");
		else if ((data & 0x00ff) == 0x00ef && !bus_is_16_bit())
			logerror("16-bit data bus selected\n");

		command_write(data & 0x00ff);
	}
	else
		data_write(data);

	update_timer();
}


//**************************************************************************
//  DIVIDED FREQUENCY OUTPUT
//**************************************************************************

void am9513_device::fout_tick()
{
	// If FOUT is wired to its own source, do not let it oscillate
	if (m_driving_fout)
		return;

	--m_fout_counter;
	if (m_fout_counter > 0)
		return;

	// Reload the counter
	m_fout_counter = fout_divider();

	// Toggle the output if the FOUT gate is on
	m_fout = !m_fout;
	if (!BIT(m_mmr, 12))
		write_fout(m_fout);
}


//-------------------------------------------------
//  write_fout - drive the FOUT pin
//-------------------------------------------------

void am9513_device::write_fout(bool state)
{
	m_driving_fout = true;
	if (!m_fout_cb.isunset())
		m_fout_cb(state);
	if (m_fout_gate >= 0)
		write_gate(m_fout_gate, state);
	m_driving_fout = false;
}


//-------------------------------------------------
//  fout_source - selected FOUT source, numbered
//  as for the counters (zero also selects F1)
//-------------------------------------------------

int am9513_device::fout_source() const
{
	const int source = BIT(m_mmr, 4, 4);
	return (source != 0) ? source : 11;
}


//-------------------------------------------------
//  fout_divider - selected FOUT divider ratio
//-------------------------------------------------

int am9513_device::fout_divider() const
{
	const int divider = BIT(m_mmr, 8, 4);
	return (divider != 0) ? divider : 16;
}


//-------------------------------------------------
//  fout_used - return true if every change of
//  FOUT has to be an event
//-------------------------------------------------

bool am9513_device::fout_used() const
{
	// FOUT gate off
	if (BIT(m_mmr, 12))
		return false;

	if (!m_fout_cb.isunset())
		return true;

	// Wired to a GATE input, FOUT may control a counter. Counters that only count it do not need the events:
	// the number of edges can be worked out.
	if (m_fout_gate >= 0)
	{
		if (m_gate[m_fout_gate] != m_fout)
			return true;

		for (int c = 0; c < 5; c++)
		{
			if (counter_uses_gate(c, m_fout_gate))
				return true;
		}
	}
	return false;
}
