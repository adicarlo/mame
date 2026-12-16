// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Xylogics 472 half-inch tape controller: the commands and the drive.  The
    registers and the chaining are machine/xylogics_iopb.cpp.

    The board runs an 8031 and a DMA sequencer, of which no schematic is
    known, so this is a simulation.  It follows the 472 User's Manual
    (166-018-001G, March 1990, "T") and, for what a command reports when it
    ends early, the board's own firmware (2732 at E10, "F" and an address).

    The IOPBs are 18 bytes; as 16-bit words, the even byte low:

    0  subfunction (swap, retry, reverse, consecutive) | command (AUD, RELO,
       CHEN, IEN, command)
    1  completion code | status (ERRS, controller type, DONE)
    2  interrupt mode | drive status
    3  unit | throttle
    4  count: bytes, records or filemarks
    5  data address bits 15-0
    6  data relocation
    7  next IOPB address bits 15-0 (same relocation)
    8  count actually done

    Where the firmware and the manual differ, this does what the firmware
    does:
    - a hard error outranks a wrong record length (F 0cb6; T table 3-5 has
      them the other way round)
    - only AUD gets the drive status byte written (F 02d7, T p.17)
    - the filemark and record length bits of the interrupt mode byte are
      never set (T p.27)
    - spacing over records reports "record length short" (22) for a filemark
      and doesn't count it (F 0a88)
    - commands that don't count anything leave the last count in the IOPB
      (F 0cd3)
    - with 24-bit addressing, a transfer past a 64 KB boundary carries into
      only the low byte of the relocation word (F 0d07)

    Inferred:
    - a record with no data, which is how this drive shows blank tape, is
      a short one.

    Not modelled: the FIFO and so the data late error, retries (this drive's
    hard errors are permanent), the ID burst, sense data, the speed and long
    gap lines, and drives other than unit 0.
*/

#include "emu.h"
#include "xylogics472.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum command : u8
{
	CMD_NOP      = 0x0,
	CMD_WRITE    = 0x1,
	CMD_READ     = 0x2,
	CMD_POSITION = 0x5,
	CMD_RESET    = 0x6,
	CMD_MARK     = 0x7,
	CMD_STATUS   = 0x9,
	CMD_SET      = 0xb,
	CMD_TEST     = 0xc
};

// completion codes (T p.22)
enum code : u8
{
	ERR_AOK  = 0x00,
	ERR_IPND = 0x01,    // interrupt pending
	ERR_TIMO = 0x04,    // operation timeout
	ERR_HARD = 0x06,
	ERR_SACK = 0x0e,    // no acknowledge from memory
	ERR_WPRT = 0x14,    // write protected
	ERR_UIMP = 0x15,    // unimplemented
	ERR_DOFF = 0x16,    // drive off line
	ERR_TMF  = 0x1d,    // filemark not written
	ERR_TMD  = 0x1e,    // filemark read
	ERR_CORR = 0x1f,    // corrected data
	ERR_RLS  = 0x22,    // record shorter than the count
	ERR_RLL  = 0x23,    // record longer
	ERR_BOT  = 0x30,    // reverse into load point
	ERR_EOT  = 0x31,
	ERR_IDB  = 0x32     // identification burst
};

constexpr u8 FN_REV   = pertec_tape_device::FN_REV;
constexpr u8 FN_WRITE = pertec_tape_device::FN_WRITE;
constexpr u8 FN_EDIT  = pertec_tape_device::FN_EDIT;
constexpr u8 FN_ERASE = pertec_tape_device::FN_ERASE;
constexpr u8 FN_WFM   = pertec_tape_device::FN_WFM;

constexpr u8 FN_VARIABLE_ERASE = FN_WRITE | FN_ERASE;

} // anonymous namespace

xylogics472_device_base::xylogics472_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock)
	: xylogics_iopb_device_base(mconfig, type, tag, owner, clock, 9, 7, 2)
	, m_tape(*this, "tape")
	, m_poll_timer(nullptr)
	, m_function(0)
	, m_active(false)
	, m_busy_seen(false)
	, m_filemark(false)
	, m_hard_error(false)
	, m_bus_error(false)
	, m_long(false)
	, m_remain(0)
	, m_actual(0)
	, m_data_reloc(0)
	, m_data_addr(0)
	, m_word_addr(0)
	, m_word(0)
	, m_word_mask(0)
{
}

void xylogics472_device_base::device_add_mconfig(machine_config &config)
{
	PERTEC_TAPE(config, m_tape);
	m_tape->read_strobe().set(FUNC(xylogics472_device_base::read_strobe));
	m_tape->write_strobe().set(FUNC(xylogics472_device_base::write_strobe));
	m_tape->last_word().set(FUNC(xylogics472_device_base::last_byte));
	m_tape->filemark().set([this] (int state) { if (state) m_filemark = true; });
	m_tape->hard_error().set([this] (int state) { if (state) m_hard_error = true; });
}

void xylogics472_device_base::device_start()
{
	xylogics_iopb_device_base::device_start();

	m_poll_timer = timer_alloc(FUNC(xylogics472_device_base::poll), this);

	save_item(NAME(m_function));
	save_item(NAME(m_active));
	save_item(NAME(m_busy_seen));
	save_item(NAME(m_filemark));
	save_item(NAME(m_hard_error));
	save_item(NAME(m_bus_error));
	save_item(NAME(m_long));
	save_item(NAME(m_remain));
	save_item(NAME(m_actual));
	save_item(NAME(m_data_reloc));
	save_item(NAME(m_data_addr));
	save_item(NAME(m_word_addr));
	save_item(NAME(m_word));
	save_item(NAME(m_word_mask));
}

void xylogics472_device_base::controller_reset()
{
	m_poll_timer->adjust(attotime::never);
	m_active = false;

	// formatter enable drops, which stops the tape
	m_tape->enable_w(0);
	m_tape->enable_w(1);

	xylogics_iopb_device_base::controller_reset();
}

bool xylogics472_device_base::drive_ready()
{
	return m_tape->online_r();
}

bool xylogics472_device_base::is_error(u8 code) const
{
	return code != ERR_AOK && code != ERR_CORR && code != ERR_IDB;
}

bool xylogics472_device_base::interrupt_each() const
{
	return BIT(m_cur[2], 14);
}

// with AUD the whole IOPB is written back
bool xylogics472_device_base::iopb_store()
{
	if (m_cur[0] & COMM_AUD)
	{
		for (unsigned i = 0; i < 9; i++)
			if (i != 1 && !iopb_store_word(i))
				return false;
	}
	return true;
}

void xylogics472_device_base::end(u8 code)
{
	m_active = false;
	m_poll_timer->adjust(attotime::never);

	u8 status = 0;
	if (!BIT(m_cur[3], 8, 3))
	{
		status |= m_tape->end_of_tape_r() ? 0x80 : 0;
		status |= m_tape->load_point_r() ? 0x40 : 0;
		status |= m_tape->write_protect_r() ? 0x20 : 0;
		status |= m_tape->rewinding_r() ? 0x10 : 0;
		status |= m_tape->online_r() ? 0x08 : 0;
		status |= m_tape->ready_r() ? 0x04 : 0;
		status |= m_tape->data_busy_r() ? 0x02 : 0;
		status |= m_tape->formatter_busy_r() ? 0x01 : 0;
	}
	m_cur[2] = (m_cur[2] & 0xff00) | status;
	m_cur[8] = m_actual;

	if (m_go_pending)
	{
		m_go_pending = false;
		code = ERR_IPND;
	}
	LOG("command %04x count %04x: code %02x status %02x did %04x\n", m_cur[0], m_cur[4], code, status, m_actual);
	complete(code, attotime::from_usec(100));
}

void xylogics472_device_base::go(u8 function)
{
	m_function = function;
	m_active = true;
	m_busy_seen = false;
	m_filemark = false;
	m_hard_error = false;
	m_tape->go(function);
	m_poll_timer->adjust(attotime::from_usec(100));
}

void xylogics472_device_base::execute()
{
	u8 const command = m_cur[0] & 0x0f;
	u8 const sub = BIT(m_cur[0], 8, 4);
	bool const consecutive = BIT(m_cur[0], 12);
	u16 const count = m_cur[4];

	// every command but a plain Get Status waits for the end of a rewind
	if (online() && m_tape->rewinding_r() && !(command == CMD_STATUS && !sub))
	{
		m_active = false;
		m_poll_timer->adjust(attotime::from_msec(1));
		return;
	}

	u8 const rev = reverse() ? FN_REV : 0;
	m_remain = count;
	m_bus_error = false;
	m_long = false;
	m_word_mask = 0;
	m_data_reloc = (m_cur[0] & COMM_RELO) ? m_cur[6] : 0;
	m_data_addr = m_cur[5];

	switch (command)
	{
	case CMD_NOP:
	case CMD_TEST:
		end(ERR_AOK);
		break;

	case CMD_RESET:
		m_tape->enable_w(0);
		m_tape->enable_w(1);
		end(sub > 1 ? ERR_UIMP : ERR_AOK);
		break;

	case CMD_WRITE:
		if (!online())
			end(ERR_DOFF);
		else if (m_tape->write_protect_r())
			end(ERR_WPRT);
		else if (sub > 1)
			end(ERR_UIMP);
		else if (!count)
			end(ERR_AOK);
		else
			go(sub ? (FN_WRITE | FN_EDIT) : FN_WRITE);
		break;

	case CMD_READ:
		if (!online())
			end(ERR_DOFF);
		else if (sub > 1 || (sub && !reverse()))
			end(ERR_UIMP);
		else
			go(rev | (sub ? FN_EDIT : 0));
		break;

	case CMD_POSITION:
		if (!online())
			end(ERR_DOFF);
		else if (sub > 3)
			end(ERR_UIMP);
		else if (sub == 2)
		{
			m_tape->rewind();
			end(ERR_AOK);
		}
		else if (sub == 3)
		{
			m_tape->unload();
			end(ERR_AOK);
		}
		else if (!count)
		{
			m_actual = 0;
			end(ERR_AOK);
		}
		else if (sub == 1 || consecutive)
			go(rev | FN_WFM | FN_ERASE);
		else
			go(rev | FN_ERASE);
		break;

	case CMD_MARK:
		if (!online())
			end(ERR_DOFF);
		else if (m_tape->write_protect_r())
			end(ERR_WPRT);
		else if (sub == 0)
			go(FN_WRITE | FN_WFM);
		else if (sub == 1)
			go(FN_WRITE | FN_WFM | FN_ERASE);
		else if (sub == 2)
			go(FN_WRITE | FN_WFM | FN_EDIT | FN_ERASE);
		else if (sub == 3)
			go(FN_VARIABLE_ERASE);
		else
			end(ERR_UIMP);
		break;

	case CMD_STATUS:
		if (!sub)
			end(ERR_AOK);
		else if (sub > 2)
			end(ERR_UIMP);
		else if (!online())
			end(ERR_DOFF);
		else
			go(sub == 1 ? (FN_REV | FN_EDIT | FN_ERASE) : (FN_REV | FN_WRITE | FN_EDIT | FN_ERASE));
		break;

	case CMD_SET:
		if (!online())
			end(ERR_DOFF);
		else switch (sub)
		{
		// density, only at load point
		case 0x0: case 0x1: case 0x6: case 0x7: case 0x8:
			if (!m_tape->load_point_r())
				end(ERR_UIMP);
			else if (sub == 0)
				go(FN_WFM | FN_EDIT | FN_ERASE);
			else if (sub == 6)
				go(FN_REV | FN_WRITE | FN_ERASE);
			else if (sub == 8)
				go(FN_REV | FN_WRITE);
			else
				go(FN_REV | FN_WFM | FN_EDIT | FN_ERASE);
			break;

		// the speed and long gap lines, levels the drive ignores
		case 0x2: case 0x3: case 0x4: case 0x5:
			end(ERR_AOK);
			break;

		// 25 and 100 inches a second
		case 0x9:
			go(FN_REV | FN_WRITE | FN_EDIT);
			break;
		case 0xa:
			go(FN_REV | FN_WRITE | FN_EDIT | FN_ERASE);
			break;

		default:
			end(ERR_UIMP);
			break;
		}
		break;

	default:
		LOG("unimplemented command %x\n", command);
		end(ERR_UIMP);
		break;
	}
}

TIMER_CALLBACK_MEMBER(xylogics472_device_base::poll)
{
	if (!m_active)
	{
		// it was waiting for a rewind
		execute();
		return;
	}

	if (m_tape->data_busy_r())
		m_busy_seen = true;

	if (!m_tape->formatter_busy_r())
		stopped();
	else if (m_function == FN_VARIABLE_ERASE)
	{
		// the count is in sixteenths of a second
		if (m_remain)
			m_remain--;
		m_poll_timer->adjust(attotime::from_hz(16));
	}
	else
		m_poll_timer->adjust(attotime::from_usec(100));
}

// the tape has stopped: go on to the next block, or work out the result
void xylogics472_device_base::stopped()
{
	u16 const count = m_cur[4];
	bool const eot = m_tape->end_of_tape_r();
	bool const bot = reverse() && m_tape->load_point_r();

	switch (m_cur[0] & 0x0f)
	{
	case CMD_WRITE:
	case CMD_READ:
	case CMD_STATUS:
	{
		bool const write = (m_cur[0] & 0x0f) == CMD_WRITE;
		if (!write && m_word_mask)
			flush_word();

		// the later ones outrank the earlier
		u8 code = ERR_AOK;
		if (eot)
			code = ERR_EOT;
		if (m_long)
			code = ERR_RLL;
		if (m_remain)
			code = ERR_RLS;
		if (m_hard_error)
			code = ERR_HARD;
		if (bot)
			code = ERR_BOT;
		if (m_filemark)
			code = ERR_TMD;
		if (!m_busy_seen)
			code = ERR_TIMO;
		if (m_bus_error)
			code = ERR_SACK;

		m_actual = count - m_remain;
		m_cur[5] = m_data_addr;
		if (m_cur[0] & COMM_RELO)
			m_cur[6] = m_data_reloc;
		end(code);
		break;
	}

	case CMD_POSITION:
	{
		bool const search = m_function & FN_WFM;
		bool const consecutive = BIT(m_cur[0], 12);
		if (!search && !consecutive)
		{
			// records
			if (!m_filemark && !bot)
				m_remain--;
			if (m_remain && !m_filemark && !bot && !eot)
			{
				go(m_function);
				return;
			}
		}
		else if (!bot)
		{
			if (search || m_filemark)
			{
				m_remain--;
				if (m_remain && !eot)
				{
					// looking for marks in a row, the next block has to be one
					go(consecutive ? (m_function & ~FN_WFM) : m_function);
					return;
				}
			}
			else if (!eot)
			{
				// it wasn't: start over
				m_remain = count;
				go(m_function | FN_WFM);
				return;
			}
		}

		m_actual = count - m_remain;
		if (bot)
			end(ERR_BOT);
		else if (eot)
			end(ERR_EOT);
		else
			end(m_remain ? ERR_RLS : ERR_AOK);
		break;
	}

	case CMD_MARK:
	{
		u8 const sub = BIT(m_cur[0], 8, 4);
		if (sub == 3)
			m_cur[4] = m_remain;
		if (m_hard_error)
			end(ERR_HARD);
		else if (sub == 0 && !m_filemark)
			end(ERR_TMF);
		else if (eot && sub != 2)
			end(ERR_EOT);
		else
			end(ERR_AOK);
		break;
	}

	default:
		end(ERR_AOK);
		break;
	}
}

/*
    Data.  A byte's place in its word on the bus follows its address, the
    even one on D7-D0, or the other way round with the swap bit (T p.40-41).
    In reverse the address starts past the end of the buffer.
*/

void xylogics472_device_base::step_address()
{
	if (reverse())
	{
		if (!m_data_addr--)
			m_data_reloc = m_addr24 ? ((m_data_reloc & 0xff00) | u8(m_data_reloc - 1)) : u16(m_data_reloc - 0x1000);
	}
	else
	{
		if (!++m_data_addr)
			m_data_reloc = m_addr24 ? ((m_data_reloc & 0xff00) | u8(m_data_reloc + 1)) : u16(m_data_reloc + 0x1000);
	}
}

void xylogics472_device_base::flush_word()
{
	if (!dma_write(m_word_addr, m_word, m_word_mask))
		m_bus_error = true;
	m_word_mask = 0;
}

void xylogics472_device_base::read_strobe(u8 data)
{
	if (!m_active || (m_cur[0] & 0x0f) != CMD_READ)
		return;

	if (!m_remain)
	{
		m_long = true;
		return;
	}
	m_remain--;

	if (reverse())
		step_address();
	u32 const a = physical(m_data_reloc, m_data_addr) ^ (swap() ? 1 : 0);
	if (!reverse())
		step_address();

	if (m_word_mask && (a & ~1) != m_word_addr)
		flush_word();
	m_word_addr = a & ~1;
	if (a & 1)
	{
		m_word = (m_word & 0x00ff) | (u16(data) << 8);
		m_word_mask |= 0xff00;
	}
	else
	{
		m_word = (m_word & 0xff00) | data;
		m_word_mask |= 0x00ff;
	}
	if (m_word_mask == 0xffff)
		flush_word();
}

u8 xylogics472_device_base::write_strobe()
{
	if (!m_active || !m_remain)
		return 0;
	m_remain--;

	u32 const a = physical(m_data_reloc, m_data_addr) ^ (swap() ? 1 : 0);
	step_address();

	if (!m_word_mask || (a & ~1) != m_word_addr)
	{
		m_word_addr = a & ~1;
		m_word_mask = 0xffff;
		if (!dma_read(m_word_addr, m_word))
			m_bus_error = true;
	}
	return (a & 1) ? (m_word >> 8) : u8(m_word);
}

int xylogics472_device_base::last_byte() const
{
	return (m_function == FN_VARIABLE_ERASE) ? (m_remain == 0) : (m_remain <= 1);
}
