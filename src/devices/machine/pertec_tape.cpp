// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Nine-track half-inch tape drive with its formatter, on the industry
    standard ("Pertec") formatted interface: two 50-pin cables, one for
    commands and write data, one for status and read data.

    Every command moves the tape past one block.  The controller sets the
    command lines and pulses "initiate command"; the formatter takes them on
    the trailing edge and turns on formatter busy, then data busy once the
    tape is up to speed.  On a read it strobes each byte out.  On a write it
    strobes each byte in, and the controller marks the final one with last
    word.  Data busy goes off at the end of the block and formatter busy when
    the tape has stopped.

    The command lines (as the Ciprico Tapemaster firmware and the Xylogics
    472 use them):

    none             read forward, or space if the data is ignored
    ERASE            space forward
    REV              read reverse: the bytes come last first
    REV ERASE        space reverse
    WFM ERASE        search for the next filemark
    REV WFM ERASE    search in reverse
    REV EDIT         the same, placing the head for an edit
    WRITE            write a block
    WRITE WFM        write a filemark
    WRITE ERASE      erase until last word
    WRITE ERASE WFM  erase a fixed length, 3.5 inches
    all but REV      erase to the end of the tape

    The rest select a density or speed or read sense data, differently from
    one make to the next (Xylogics 472 User's Manual 166-018-001G, p.53-54).
    This drive has one density and no sense data: it takes them and does
    nothing.

    The image is a SIMH tape file.

    The drive is a generic one at 1600 bpi and 75 inches a second, with a
    2400 foot reel whose end of tape marker is 25 feet before the end.
    Inferred: the times (gap, start and stop, rewind), and that a filemark
    being written is also reported as it is read back.

    Not modelled: an edit (the image format cuts the recording short at a
    write, so it is refused with a hard error), the blank tape a fixed or
    variable length erase leaves, corrected errors, parity, the speed,
    density and threshold lines, the ident burst, and more than one
    transport.
*/

#include "emu.h"
#include "pertec_tape.h"

#include <stdexcept>

#define VERBOSE 0
#include "logmacro.h"

namespace {

constexpr int BPI = 1600;
constexpr int IPS = 75;
constexpr int REWIND_IPS = 200;

constexpr u64 REEL = u64(2400) * 12 * BPI;
constexpr u64 TRAILER = u64(25) * 12 * BPI;     // from the marker to the end

attotime inches(double n) { return attotime::from_double(n / IPS); }

} // anonymous namespace

DEFINE_DEVICE_TYPE(PERTEC_TAPE, pertec_tape_device, "pertec_tape", "9-track Tape Drive (Pertec interface)")

pertec_tape_device::pertec_tape_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, PERTEC_TAPE, tag, owner, clock)
	, m_image(*this, "image")
	, m_rstr_cb(*this)
	, m_wstr_cb(*this, 0)
	, m_lwd_cb(*this, 1)
	, m_fmk_cb(*this)
	, m_her_cb(*this)
	, m_motion_timer(nullptr)
	, m_rewind_timer(nullptr)
	, m_eot(0)
	, m_length(0)
	, m_index(0)
	, m_function(0)
	, m_state(STATE_IDLE)
	, m_data_busy(false)
	, m_rewinding(false)
	, m_enabled(false)
	, m_erase_pos(0)
{
}

void pertec_tape_device::device_add_mconfig(machine_config &config)
{
	SIMH_TAPE_IMAGE(config, m_image).set_interface("tape");
	m_image->set_capacity_callback(*this, FUNC(pertec_tape_device::tape_capacity));
}

void pertec_tape_device::device_start()
{
	m_buffer = std::make_unique<u8 []>(BUFFER_SIZE);
	m_motion_timer = timer_alloc(FUNC(pertec_tape_device::motion), this);
	m_rewind_timer = timer_alloc(FUNC(pertec_tape_device::rewound), this);

	save_pointer(NAME(m_buffer), BUFFER_SIZE);
	save_item(NAME(m_length));
	save_item(NAME(m_index));
	save_item(NAME(m_function));
	save_item(NAME(m_state));
	save_item(NAME(m_data_busy));
	save_item(NAME(m_rewinding));
	save_item(NAME(m_enabled));
	save_item(NAME(m_erase_pos));
}

void pertec_tape_device::device_reset()
{
	m_motion_timer->adjust(attotime::never);
	m_rewind_timer->adjust(attotime::never);
	m_state = STATE_IDLE;
	m_data_busy = false;
	m_rewinding = false;
	m_enabled = false;
}

u64 pertec_tape_device::tape_capacity(u64 image_size)
{
	// a 2400 foot reel, or a longer one if the image needs it
	u64 const capacity = std::max<u64>(REEL, (image_size + TRAILER + 1) & ~u64(1));
	m_eot = capacity - TRAILER;
	return capacity;
}

int pertec_tape_device::load_point_r() const
{
	return loaded() && !m_rewinding && m_image->get_file()->get_pos() == 0;
}

int pertec_tape_device::end_of_tape_r() const
{
	return loaded() && m_image->get_file()->get_pos() >= m_eot;
}

int pertec_tape_device::write_protect_r() const
{
	return loaded() && m_image->get_file()->is_read_only();
}

void pertec_tape_device::pulse(devcb_write_line &cb)
{
	cb(1);
	cb(0);
}

void pertec_tape_device::enable_w(int state)
{
	m_enabled = state;
	if (!state && m_state != STATE_IDLE)
	{
		LOG("formatter disabled, tape stopped\n");
		m_motion_timer->adjust(attotime::never);
		m_state = STATE_IDLE;
		m_data_busy = false;
	}
}

void pertec_tape_device::rewind()
{
	if (!loaded() || m_rewinding)
		return;

	simh_tape_file &file = *m_image->get_file();
	double const length = double(file.get_pos()) / BPI;
	LOG("rewind from %u\n", file.get_pos());
	file.rewind(false);
	m_rewinding = true;
	m_rewind_timer->adjust(attotime::from_double(0.5 + length / REWIND_IPS));
}

TIMER_CALLBACK_MEMBER(pertec_tape_device::rewound)
{
	m_rewinding = false;
}

void pertec_tape_device::unload()
{
	if (!loaded())
		return;

	LOG("unload\n");
	m_rewind_timer->adjust(attotime::never);
	m_rewinding = false;
	m_image->unload();
}

void pertec_tape_device::go(u8 function)
{
	if (!m_enabled || !ready_r() || (m_state != STATE_IDLE && m_state != STATE_GAP))
	{
		LOG("command %02x ignored\n", function);
		return;
	}

	LOG("command %02x at %u\n", function, m_image->get_file()->get_pos());
	m_function = function;

	bool const motion = (function & FN_WRITE) ? !(function & FN_REV)
			: (function & (FN_EDIT | FN_ERASE)) != (FN_EDIT | FN_ERASE);
	if (!motion)
	{
		m_state = STATE_GAP;
		m_motion_timer->adjust(attotime::from_msec(1));
		return;
	}

	m_state = STATE_START;

	// the load point marker is some way before the first block
	m_motion_timer->adjust(inches(load_point_r() ? 4.0 : 0.6));
}

TIMER_CALLBACK_MEMBER(pertec_tape_device::motion)
{
	if (!loaded())
	{
		// the tape was taken away while it was moving
		m_state = STATE_IDLE;
		m_data_busy = false;
		return;
	}

	switch (m_state)
	{
	case STATE_START:
		m_data_busy = true;
		start_block();
		break;

	case STATE_READ:
		if (m_index < m_length)
		{
			m_rstr_cb((m_function & FN_REV) ? m_buffer[m_length - 1 - m_index] : m_buffer[m_index]);
			m_index++;
			m_motion_timer->adjust(inches(1.0 / BPI));
		}
		else
			finish(attotime::zero);
		break;

	case STATE_WRITE:
		write_byte();
		break;

	case STATE_ERASE:
		// the controller watches for the end of tape marker to know when to stop
		m_erase_pos += BPI / 10;
		if (m_erase_pos >= m_eot)
			m_image->get_file()->set_pos(m_erase_pos);
		if (m_lwd_cb() || m_erase_pos >= m_eot + TRAILER)
			finish(attotime::zero);
		else
			m_motion_timer->adjust(inches(0.1));
		break;

	case STATE_STOP:
		m_data_busy = false;
		m_state = STATE_GAP;
		m_motion_timer->adjust(inches(0.3));
		break;

	case STATE_GAP:
		m_state = STATE_IDLE;
		break;
	}
}

// the postamble, then the stop
void pertec_tape_device::finish(attotime const &delay)
{
	m_state = STATE_STOP;
	m_motion_timer->adjust(delay + inches(0.05));
}

void pertec_tape_device::start_block()
{
	simh_tape_file &file = *m_image->get_file();
	m_index = 0;
	m_length = 0;

	if (!(m_function & FN_WRITE))
	{
		if (m_function & FN_WFM)
			search();
		else
			read_block();
		return;
	}

	bool const security_erase = (m_function & (FN_ERASE | FN_WFM | FN_EDIT)) == (FN_ERASE | FN_WFM | FN_EDIT);
	if (file.is_read_only() || ((m_function & FN_EDIT) && !security_erase))
	{
		logerror("%s refused\n", (m_function & FN_EDIT) ? "edit" : "write to a protected tape");
		pulse(m_her_cb);
		finish(attotime::zero);
	}
	else if (security_erase)
	{
		double const left = std::max(0.0, (double(m_eot) + TRAILER - file.get_pos()) / BPI);
		file.erase(true);
		finish(inches(left));
	}
	else if ((m_function & (FN_ERASE | FN_WFM)) == (FN_ERASE | FN_WFM))
		finish(inches(3.5));
	else if (m_function & FN_ERASE)
	{
		// The image can't hold blank tape, so unless the erase gets as far as
		// the end of tape marker, the next block goes where the erase began.
		m_erase_pos = file.get_pos();
		file.erase(true);
		file.set_pos(m_erase_pos);
		m_state = STATE_ERASE;
		m_motion_timer->adjust(inches(0.1));
	}
	else if (m_function & FN_WFM)
	{
		if (file.write_filemarks(1) == tape_status::EOM)
			pulse(m_her_cb);
		else
			pulse(m_fmk_cb);
		finish(inches(0.1));
	}
	else
	{
		m_state = STATE_WRITE;
		m_motion_timer->adjust(attotime::zero);
	}
}

void pertec_tape_device::search()
{
	simh_tape_file &file = *m_image->get_file();
	u64 const start = file.get_pos();
	tape_status status;
	try
	{
		status = ((m_function & FN_REV) ? file.space_filemarks_reverse(1) : file.space_filemarks(1)).first;
	}
	catch (std::runtime_error const &e)
	{
		logerror("bad tape image at %u: %s\n", file.get_pos(), e.what());
		pulse(m_her_cb);
		finish(attotime::zero);
		return;
	}

	u64 const end = file.get_pos();
	double const length = double(end > start ? end - start : start - end) / BPI;
	LOG("searched from %u to %u\n", start, end);
	if (status == tape_status::OK || status == tape_status::EW)
		pulse(m_fmk_cb);
	finish(inches(length + (status == tape_status::EOD ? 25 * 12 : 0)));
}

void pertec_tape_device::read_block()
{
	simh_tape_file &file = *m_image->get_file();
	bool const reverse = m_function & FN_REV;
	std::pair<tape_status, u32> result;
	try
	{
		if (reverse)
		{
			result = file.space_blocks_reverse(1);
			if (result.first == tape_status::OK)
			{
				u64 const pos = file.get_pos();
				result = file.read_block(m_buffer.get(), BUFFER_SIZE);
				file.set_pos(pos);
			}
		}
		else
			result = file.read_block(m_buffer.get(), BUFFER_SIZE);
	}
	catch (std::runtime_error const &e)
	{
		logerror("bad tape image at %u: %s\n", file.get_pos(), e.what());
		pulse(m_her_cb);
		finish(attotime::zero);
		return;
	}

	switch (result.first)
	{
	case tape_status::OK:
	case tape_status::EW:
		LOG("block of %u bytes\n", result.second);
		m_length = result.second;
		m_state = STATE_READ;
		m_motion_timer->adjust(attotime::zero);
		break;

	case tape_status::FILEMARK:
	case tape_status::FILEMARK_EW:
		LOG("filemark\n");
		pulse(m_fmk_cb);
		finish(inches(0.1));
		break;

	case tape_status::BOM:
		finish(attotime::zero);
		break;

	default:
		// blank tape: the formatter gives up after 25 feet
		LOG("blank tape\n");
		finish(inches(25 * 12));
		break;
	}
}

void pertec_tape_device::write_byte()
{
	bool const last = m_lwd_cb();
	m_buffer[m_index++] = m_wstr_cb();

	if (last)
	{
		LOG("wrote %u bytes\n", m_index);
		if (m_image->get_file()->write_block(m_buffer.get(), m_index) == tape_status::EOM)
			pulse(m_her_cb);
		finish(attotime::zero);
	}
	else if (m_index == BUFFER_SIZE)
	{
		logerror("block too long\n");
		pulse(m_her_cb);
		finish(attotime::zero);
	}
	else
		m_motion_timer->adjust(inches(1.0 / BPI));
}
