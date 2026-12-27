// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Archive Sidewinder 9020 streaming cartridge drive with its Intelligent
    (QIC-02) controller: the drive end of the QIC-02 connector.  Sun's
    1/4-inch tape on the Sun-1 and Sun-2 (SunOS "ar").

    Sources:
    - Archive 20100-001C, Intelligent Tape Drive Theory of Operation, Aug 82
      ("TH", PDF sheet numbers)
    - QIC-02 Rev D, Sep 82 ("QD")
    - Archive 20092-007, Sidewinder Intelligent Product Description ("PD")

    The cable signals are active low and so are their states here.  A
    command is a byte on the bus with REQUEST: READY drops, comes back when
    the byte is taken, drops again 20-100 us after REQUEST does, and returns
    when the command is done (TH p17-19).  EXCEPTION means the host must read
    status, the only command taken while it is up; REQUEST for that command
    clears it (TH p13-17).  Status is six bytes with DIRC up, each handed
    over by READY and REQUEST.  Data is 512-byte blocks, a byte per XFER and
    ACK; READY says a block may start, and drops with its first byte (TH
    p28-29, p36-38).  The drive answers XFER at once, not 0.5-4.5 us later:
    the Sun board runs the handshake within the CPU's access to its data
    register, and the time a block takes on tape is kept instead.

    Reading or writing goes on from where the last one stopped, or from BOT
    after a reset, a position command or ONLINE dropping (PD p21).  ONLINE
    dropping during a write writes a file mark, unless the last command was
    WFM, and rewinds; during a read it just rewinds (TH p25, p33-34).  A file
    mark read ends the read with EXCEPTION and FIL (TH p37).

    Status byte 0: 80 any of the rest, 40 no cartridge, 20 drive not online,
    10 write protected, 08 end of media, 04 unrecoverable data, 02 block not
    located, 01 file mark.  Byte 1: 80 any of the rest, 40 illegal command,
    20 no data, 10 8 or more retries, 08 BOM, 01 reset.  Bytes 2-5 count
    soft errors and underruns, which never happen here.  Reading status
    clears all but the drive's own conditions: cartridge, write protect,
    BOM, EOM (TH p45-48, PD p52).

    Inferred:
    - Bit 7 of each status byte includes BOM, so status read at BOT has 88
      in byte 1 (QD p28's write protect case shows it).
    - A rejected command completes the READY handshake, then raises
      EXCEPTION with READY down.
    - After status, the drive is idle with READY up.
    - Selecting drives 2-4: there's only the one; motion then reports no
      drive.

    Not modelled: retries, rewrites and underruns; the cartridge lock light;
    tracks (the tape is one long track); the time taken by position commands,
    which is milliseconds here, not the minute a pass takes.
*/

#include "emu.h"
#include "archive.h"

#include <bit>

#define LOG_CMD  (1U << 1)
#define LOG_DATA (1U << 2)

//#define VERBOSE (LOG_GENERAL | LOG_CMD)
#include "logmacro.h"

namespace {

enum st0_bits : u8
{
	ST0_FIL = 0x01,
	ST0_BNL = 0x02,
	ST0_UDA = 0x04,
	ST0_EOM = 0x08,
	ST0_WRP = 0x10,
	ST0_USL = 0x20,
	ST0_CNI = 0x40,
	ST0_ANY = 0x80,
};

enum st1_bits : u8
{
	ST1_POR = 0x01,
	ST1_BOM = 0x08,
	ST1_RT8 = 0x10,
	ST1_NDT = 0x20,
	ST1_ILL = 0x40,
	ST1_ANY = 0x80,
};

constexpr unsigned BLOCK = 512;
constexpr unsigned CARTRIDGE_BLOCKS = 40000;    // 4 tracks of about 10,000 on a DC300XL (PD p13, p24)

// tape speed: 90 ips streams a block in 5.91 ms (TH p44)
attotime const BLOCK_TIME = attotime::from_usec(5910);

} // anonymous namespace

DEFINE_DEVICE_TYPE(QIC02_ARCHIVE, qic02_archive_device, "qic02_archive", "Archive Sidewinder 9020 (QIC-02)")

qic02_archive_device::qic02_archive_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, QIC02_ARCHIVE, tag, owner, clock)
	, device_qic02_interface(mconfig, *this)
	, m_image(*this, "tape")
	, m_timer(nullptr)
{
}

void qic02_archive_device::device_add_mconfig(machine_config &config)
{
	SIMH_TAPE_IMAGE(config, m_image).set_interface("tape");
	m_image->set_capacity_callback(*this, FUNC(qic02_archive_device::tape_capacity));
}

u64 qic02_archive_device::tape_capacity(u64 image_size) const
{
	// a short image is the cartridge with the rest of it blank; the image
	// carries 8 bytes of framing with each block
	return std::max<u64>(image_size, u64(CARTRIDGE_BLOCKS) * (BLOCK + 8));
}

void qic02_archive_device::device_start()
{
	m_timer = timer_alloc(FUNC(qic02_archive_device::timer), this);

	m_onl = m_req = m_rst = m_xfr = false;
	m_rdy = m_exc = m_dir = m_ack = false;
	m_host_data = m_drive_data = 0;
	std::fill(std::begin(m_status), std::end(m_status), 0);
	std::fill(std::begin(m_buf), std::end(m_buf), 0);
	m_status_index = 0;
	m_count = 0;
	m_command = 0;

	save_item(NAME(m_onl));
	save_item(NAME(m_req));
	save_item(NAME(m_rst));
	save_item(NAME(m_xfr));
	save_item(NAME(m_rdy));
	save_item(NAME(m_exc));
	save_item(NAME(m_dir));
	save_item(NAME(m_ack));
	save_item(NAME(m_host_data));
	save_item(NAME(m_drive_data));
	save_item(NAME(m_state));
	save_item(NAME(m_mode));
	save_item(NAME(m_command));
	save_item(NAME(m_select));
	save_item(NAME(m_at_position));
	save_item(NAME(m_last_wfm));
	save_item(NAME(m_wrote));
	save_item(NAME(m_st0));
	save_item(NAME(m_st1));
	save_item(NAME(m_status));
	save_item(NAME(m_status_index));
	save_item(NAME(m_buf));
	save_item(NAME(m_count));
	save_item(NAME(m_tape_free));
}

void qic02_archive_device::device_reset()
{
	// power-on is a reset: EXCEPTION up until status is read (TH p11)
	m_timer->adjust(attotime::never);
	set_rdy(false);
	set_ack(false);
	set_dir(false);
	reset_drive();
	set_exc(true);
}

void qic02_archive_device::reset_drive()
{
	m_state = IDLE;
	m_mode = MODE_NONE;
	m_select = 0x01;
	m_at_position = false;
	m_last_wfm = false;
	m_wrote = false;
	m_st0 = 0;
	m_st1 = ST1_POR;
	m_count = 0;
	m_tape_free = attotime::zero;
	if (m_image->get_file())
		m_image->get_file()->rewind(false);
}

//-------------------------------------------------
//  the cable
//-------------------------------------------------

void qic02_archive_device::set_rdy(bool state)
{
	if (state != m_rdy)
	{
		m_rdy = state;
		qic().rdy_w(state ? 0 : 1);
	}
}

void qic02_archive_device::set_exc(bool state)
{
	if (state != m_exc)
	{
		m_exc = state;
		qic().exc_w(state ? 0 : 1);
	}
}

void qic02_archive_device::set_dir(bool state)
{
	if (state != m_dir)
	{
		m_dir = state;
		qic().dir_w(state ? 0 : 1);
	}
}

void qic02_archive_device::set_ack(bool state)
{
	if (state != m_ack)
	{
		m_ack = state;
		qic().ack_w(state ? 0 : 1);
	}
}

u8 qic02_archive_device::data_r()
{
	return m_dir ? m_drive_data : 0xff;
}

void qic02_archive_device::data_w(u8 data)
{
	m_host_data = data;
}

void qic02_archive_device::rst_w(int state)
{
	bool const asserted = !state;
	if (asserted == m_rst)
		return;
	m_rst = asserted;

	if (asserted)
	{
		LOGMASKED(LOG_CMD, "reset\n");
		m_timer->adjust(attotime::never);
		set_rdy(false);
		set_ack(false);
		set_dir(false);
		set_exc(true);
		m_state = IDLE;
	}
	else
		reset_drive();
}

void qic02_archive_device::onl_w(int state)
{
	bool const asserted = !state;
	if (asserted == m_onl)
		return;
	m_onl = asserted;

	if (!asserted && !m_rst)
		offline();
}

void qic02_archive_device::req_w(int state)
{
	bool const asserted = !state;
	if (asserted == m_req)
		return;
	m_req = asserted;
	if (m_rst)
		return;

	if (asserted)
	{
		if (m_state == STATUS)
		{
			// the host took the byte
			if (m_rdy)
				set_rdy(false);
			return;
		}

		// a command, when READY or EXCEPTION says one may come; in a read
		// or write that's between blocks
		bool const boundary = ((m_state == READ) || (m_state == WRITE)) && !m_count;
		if ((m_state == IDLE || boundary) && (m_rdy || m_exc))
		{
			m_command = m_host_data;
			LOGMASKED(LOG_CMD, "command 0x%02x\n", m_command);
			set_rdy(false);
			set_ack(false);
			if (m_dir && m_state == READ)
				set_dir(false);
			if (m_exc && m_command == 0xc0)
				set_exc(false);
			m_state = COMMAND;
			m_timer->adjust(attotime::from_usec(100), EV_ACCEPT);
		}
	}
	else
	{
		if (m_state == COMMAND)
			m_timer->adjust(attotime::from_usec(50), EV_EXECUTE);
		else if (m_state == STATUS && !m_rdy)
			m_timer->adjust(attotime::from_usec(30), EV_STATUS_NEXT);
	}
}

void qic02_archive_device::xfr_w(int state)
{
	bool const asserted = !state;
	if (asserted == m_xfr)
		return;
	m_xfr = asserted;
	if (m_rst)
		return;

	if (m_state == WRITE)
	{
		if (asserted)
		{
			if (!m_count && !m_rdy)
				return; // no buffer free
			if (m_count < BLOCK)
				m_buf[m_count] = m_host_data;
			if (!m_count)
				set_rdy(false);
			set_ack(true);
		}
		else if (m_ack)
		{
			set_ack(false);
			if (++m_count == BLOCK)
				write_block();
		}
	}
	else if (m_state == READ)
	{
		if (asserted)
		{
			// the byte is taken
			if (!m_count)
				set_rdy(false);
			set_ack(false);
		}
		else
		{
			if (++m_count < BLOCK)
			{
				m_drive_data = m_buf[m_count];
				set_ack(true);
			}
			else
			{
				// the next block, at tape speed
				m_count = 0;
				m_timer->adjust(BLOCK_TIME, EV_READ_BLOCK);
			}
		}
	}
}

//-------------------------------------------------
//  commands
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(qic02_archive_device::timer)
{
	switch (param)
	{
	case EV_ACCEPT:
		set_rdy(true);
		break;

	case EV_EXECUTE:
		set_rdy(false);
		execute();
		break;

	case EV_STATUS_NEXT:
		if (m_status_index < std::size(m_status))
		{
			m_drive_data = m_status[m_status_index++];
			set_rdy(true);
		}
		else
		{
			set_dir(false);
			m_state = IDLE;
			set_rdy(true);
		}
		break;

	case EV_READY:
		if (m_state == BUSY)
			m_state = IDLE;
		set_rdy(true);
		break;

	case EV_READ_BLOCK:
		read_block();
		break;
	}
}

bool qic02_archive_device::cartridge() const
{
	return m_image->get_file() != nullptr;
}

void qic02_archive_device::exception(u8 st0, u8 st1)
{
	LOGMASKED(LOG_CMD, "exception %02x %02x\n", st0, st1);
	m_st0 |= st0;
	m_st1 |= st1;
	m_timer->adjust(attotime::never);
	set_ack(false);
	set_dir(false);
	set_rdy(false);
	set_exc(true);
	m_state = IDLE;
	m_count = 0;
}

void qic02_archive_device::command_done()
{
	m_state = BUSY;
	m_timer->adjust(attotime::from_usec(30), EV_READY);
}

void qic02_archive_device::execute()
{
	u8 const cmd = m_command;

	// only status while EXCEPTION is up
	if (m_exc && cmd != 0xc0)
	{
		m_state = IDLE;
		return;
	}

	if (cmd == 0xc0)
	{
		for (unsigned i = 0; i < std::size(m_status); i++)
			m_status[i] = status_byte(i);
		m_st0 = 0;
		m_st1 = 0;
		LOGMASKED(LOG_CMD, "status %02x %02x\n", m_status[0], m_status[1]);
		set_dir(true);
		m_status_index = 0;
		m_state = STATUS;
		m_timer->adjust(attotime::from_usec(30), EV_STATUS_NEXT);
		return;
	}

	// motion commands need the one drive, selected, with a cartridge
	bool const motion = (cmd & 0xe0) != 0x00;
	if (motion && m_select != 0x01)
		return exception(ST0_CNI | ST0_USL | ST0_WRP, 0);
	if (motion && !cartridge())
		return exception(ST0_CNI, 0);
	bool const wp = cartridge() && m_image->get_file()->is_read_only();

	switch (cmd & 0xe0)
	{
	case 0x00: // select, with the lock bit
		if (std::popcount(unsigned(cmd & 0x0f)) != 1)
			return exception(0, ST1_ILL);
		m_select = cmd & 0x0f;
		return command_done();

	case 0x20: // position
		if (cmd != 0x21 && cmd != 0x22 && cmd != 0x24)
			return exception(0, ST1_ILL);
		if (m_mode == MODE_WRITE && !m_last_wfm)
			return exception(0, ST1_ILL);
		if (cmd == 0x22 && wp)
			return exception(ST0_WRP, 0);
		m_image->get_file()->rewind(false);
		if (cmd == 0x22)
		{
			m_image->get_file()->erase(false);
			m_image->get_file()->rewind(false);
		}
		m_at_position = false;
		m_mode = MODE_NONE;
		m_wrote = false;
		m_state = BUSY;
		m_timer->adjust(attotime::from_msec(50), EV_READY);
		return;

	case 0x40: // write
	case 0x60: // write file mark
		if (!m_onl || m_mode == MODE_READ || (cmd & 0x1f))
			return exception(0, ST1_ILL);
		if (wp)
			return exception(ST0_WRP, 0);
		if (!m_at_position)
		{
			m_image->get_file()->rewind(false);
			m_at_position = true;
		}
		m_mode = MODE_WRITE;
		m_wrote = true;
		if (cmd == 0x40)
		{
			m_last_wfm = false;
			m_state = WRITE;
			m_count = 0;
			m_timer->adjust(attotime::from_usec(100), EV_READY);
		}
		else
		{
			m_last_wfm = true;
			m_image->get_file()->write_filemarks(1);
			m_tape_free = std::max(m_tape_free, machine().time()) + BLOCK_TIME;
			m_state = BUSY;
			m_timer->adjust(m_tape_free - machine().time(), EV_READY);
		}
		return;

	case 0x80: // read
	case 0xa0: // read file mark
		if (!m_onl || m_mode == MODE_WRITE || (cmd & 0x1f))
			return exception(0, ST1_ILL);
		{
			// from BOT the drive finds the first block in about half a second
			attotime const seek = m_at_position ? BLOCK_TIME : attotime::from_msec(500);
			if (!m_at_position)
			{
				m_image->get_file()->rewind(false);
				m_at_position = true;
			}
			m_mode = MODE_READ;
			m_state = BUSY;
			m_count = 0;
			if (cmd == 0x80)
				m_timer->adjust(seek, EV_READ_BLOCK);
			else
			{
				auto const [status, count] = m_image->get_file()->space_filemarks(1);
				if (status == tape_status::FILEMARK || status == tape_status::FILEMARK_EW || count)
					exception(ST0_FIL, 0);
				else
					exception(ST0_UDA | ST0_BNL | ((status == tape_status::EOM) ? ST0_EOM : 0), ST1_NDT);
			}
		}
		return;

	default:
		return exception(0, ST1_ILL);
	}
}

void qic02_archive_device::read_block()
{
	auto const [status, length] = m_image->get_file()->read_block(m_buf, BLOCK);

	switch (status)
	{
	case tape_status::OK:
	case tape_status::EW:
		if (length != BLOCK)
		{
			// not a block this drive could have written
			std::fill(&m_buf[std::min<u32>(length, BLOCK)], std::end(m_buf), 0);
			return exception(ST0_UDA, 0);
		}
		LOGMASKED(LOG_DATA, "read block\n");
		m_state = READ;
		m_count = 0;
		set_dir(true);
		m_drive_data = m_buf[0];
		set_rdy(true);
		set_ack(true);
		return;

	case tape_status::FILEMARK:
	case tape_status::FILEMARK_EW:
		return exception(ST0_FIL, 0);

	case tape_status::EOM:
		return exception(ST0_UDA | ST0_BNL | ST0_EOM, ST1_NDT);

	default:
		// blank tape after the recording
		return exception(ST0_UDA | ST0_BNL, ST1_NDT);
	}
}

void qic02_archive_device::write_block()
{
	LOGMASKED(LOG_DATA, "write block\n");
	tape_status const status = m_image->get_file()->write_block(m_buf, BLOCK);
	m_count = 0;

	// three buffers: READY when the tape is no more than two blocks behind
	attotime const now = machine().time();
	m_tape_free = std::max(m_tape_free, now) + BLOCK_TIME;
	attotime const wait = (m_tape_free > now + 2 * BLOCK_TIME) ? (m_tape_free - now - 2 * BLOCK_TIME) : attotime::zero;

	if (status == tape_status::EW || status == tape_status::EOM || m_image->get_file()->is_ew())
		return exception(ST0_EOM, 0);

	m_timer->adjust(std::max(wait, attotime::from_usec(100)), EV_READY);
}

void qic02_archive_device::offline()
{
	LOGMASKED(LOG_CMD, "offline\n");

	if (cartridge())
	{
		if (m_mode == MODE_WRITE && m_wrote && !m_last_wfm)
			m_image->get_file()->write_filemarks(1);
		m_image->get_file()->rewind(false);
	}
	m_at_position = false;
	m_mode = MODE_NONE;
	m_wrote = false;
	m_last_wfm = false;
	m_count = 0;
	set_ack(false);
	set_dir(false);

	if (!m_exc)
	{
		set_rdy(false);
		m_state = BUSY;
		m_timer->adjust(attotime::from_msec(50), EV_READY);
	}
	else
		m_timer->adjust(attotime::never);
}

u8 qic02_archive_device::status_byte(unsigned n) const
{
	bool const bot = cartridge() && !m_at_position;

	switch (n)
	{
	case 0:
	{
		u8 st0 = m_st0;
		if (!cartridge())
			st0 |= ST0_CNI;
		else if (m_image->get_file()->is_read_only())
			st0 |= ST0_WRP;
		return st0 | ((st0 & 0x7f) ? ST0_ANY : 0);
	}

	case 1:
	{
		u8 st1 = m_st1 | (bot ? ST1_BOM : 0);
		return st1 | ((st1 & 0x7f) ? ST1_ANY : 0);
	}

	default:
		return 0;
	}
}
