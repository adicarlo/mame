// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
 * Adaptec ACB-4000 SCSI disk controller: a SCSI target for up to two ST506/ST412 (MFM) drives, as logical units
 * 0 and 1.  Sun sold it as part 370-1010 for the Sun-2 and early Sun-3 SCSI disks.
 *
 * A behavioural model written from the manual; no firmware dump is used.  Source:
 *   Adaptec "ACB-4000 and 5000 Series Disk Controllers OEM Manual", preliminary, 12 May 1983, Sun part 800-1023-01.
 *   Page references below are its printed page numbers.  Whatever it does not state is marked "inferred".
 *
 * What the manual states, as modelled here:
 *  - Commands are 6 bytes (class 0) or 10 bytes (class 1), with the LUN in byte 1 bits 7-5 (6-2..6-4).  An IDENTIFY
 *    message at selection overrides that LUN (5-3).  Reserved bits and bytes must be zero or the command is
 *    rejected (6-1).  There is no parity, arbitration, disconnection or linking on the 4000 (4-1, 4-6, 4-10).
 *  - The 4000's commands (6-6, 6-23): TEST UNIT READY, REZERO UNIT, REQUEST SENSE, FORMAT UNIT, READ, WRITE, SEEK,
 *    TRANSLATE, WRITE BUFFER, READ BUFFER, MODE SELECT, START/STOP UNIT, RECEIVE and SEND DIAGNOSTIC, READ
 *    CAPACITY, extended READ and WRITE, WRITE AND VERIFY, VERIFY, SEARCH DATA EQUAL.  INQUIRY, RESERVE, RELEASE,
 *    MODE SENSE, SEARCH DATA HIGH/LOW and SET LIMITS are 5000-only, so the 4000 answers them as invalid commands.
 *  - Sense data is the 4-byte non-extended form only: address valid bit, error class and code, and a 21-bit block
 *    address (6-32).  A sense length of 0 to 3 means 4 (6-31).  The sense is cleared by the next command (6-31).
 *    Error codes are those of tables 6-10 to 6-12 (6-33, 6-34).
 *  - MODE SELECT (6-14..6-17) sets the block size for the next FORMAT (256, 512 or 1024) and the drive's
 *    parameters: cylinders 1-2048 (default 306), heads 1-16 (default 2), reduced write current cylinder (default
 *    150), precompensation cylinder (ignored on the 4000), landing zone and step rate.  A block size alone keeps
 *    the previous drive parameters.
 *  - FORMAT UNIT (6-7..6-10) writes every block with the fill byte, 6Ch unless byte 2 is asked for, with an
 *    interleave from byte 4 (0 is 2; byte 3 must be 0 and byte 4 below the sectors per track).  A defect list may
 *    come with it, in cylinder/head/bytes-from-index form.
 *  - READ CAPACITY (6-23) gives the last block, or with byte 8 = 1 the last block before a substantial delay
 *    after the given one (a cylinder boundary), and the block size.
 *  - SEARCH DATA EQUAL (6-24..6-27): on the 4000 only unlinked searches of whole blocks, with the pattern one block
 *    long, record size 0 or the block size and offsets 0.  A match ends with CONDITION MET status and sets the
 *    address in the sense; the invert bit searches for the first block that is not equal.
 *
 * The disk image is the formatted drive: its sector size is the format's block size and its blocks are the
 * logical blocks in order.  So:
 *  - FORMAT to a block size other than the image's is refused with a bad argument (24h): the image cannot change
 *    its sector size.  A real drive could be reformatted.
 *  - READ and WRITE use the image's sector size, whatever MODE SELECT has asked for since the last FORMAT
 *    (inferred: the 4000 reads the size from the ID fields on the disk; the manual only says FORMAT uses the
 *    previous size when there was no MODE SELECT, 6-7).
 *  - Defects are never found, so the defect list is read and checked and then has no effect.
 *
 * Inferred, because the manual does not say:
 *  - Sectors per track: 32 at 256 bytes (stated, 6-7: 33 with interleave 2 is not modelled), 17 at 512 and 9 at
 *    1024 (the usual ST506 MFM counts).
 *  - The drive parameters at power-on are the image's cylinders and heads, as if the controller had them from the
 *    drive's format (the manual's defaults, 306 x 2, are for a drive with no image).  Sun's boot programs need
 *    that: they read past cylinder 306 with no MODE SELECT.  A SCSI bus reset keeps them; SunOS 3.5's kernel
 *    resets the bus at attach and sends no MODE SELECT either.  A MODE SELECT replaces them until power-off.
 *  - A block beyond the cylinders and heads the controller has is an illegal block address (21h).  A block within those cylinders but beyond the image
 *    is a seek error (15h).
 *  - A logical unit with no image is not ready (04h).  LUNs 2 to 7 are an invalid logical unit (25h)
 *    for every command but REQUEST SENSE, INQUIRY included (NetBSD's ACB-4000 support depends on it).
 *  - Reserved bits set, an unsupported link bit, and an unknown opcode of a class above 1 are answered as for a
 *    bad argument (24h) or an invalid command (20h) as noted at each check.
 *  - REQUEST SENSE sends 4 bytes whatever larger length is asked for.
 *  - TRANSLATE's bytes from index count a 10416-byte track (5 Mbit/s at 3600 rpm) shared equally by its sectors.
 *  - RECEIVE DIAGNOSTIC returns zeros, SEND DIAGNOSTIC's data is taken and ignored: the 4000's diagnostic
 *    functions are "internal use only" (6-22).
 *
 * Not modelled: timing (the 1.5 MB/s transfer rate, 1-2; seeks and formatting complete at once), BUSY for a unit
 * with a SEEK in progress (6-12) or a FORMAT running (6-10), ECC errors and retries, the July 1983 addendum's
 * automatic head switching and faster step rate, jumpers.
 */

#include "emu.h"

#include "acb4000.h"

#include "util/multibyte.h"

#include <algorithm>

//#define VERBOSE 1
#include "logmacro.h"

namespace {

enum : int {
	BUF_DATA = 2,       // blocks of a READ or WRITE
	BUF_BUFFER,         // the RAM buffer
	BUF_PARAM,          // parameter data from the host
	BUF_ZERO            // RECEIVE DIAGNOSTIC
};

// what is in m_param while it is received
enum : u8 {
	PARAM_MODE = 1,
	PARAM_DEFECT_HEADER,
	PARAM_DEFECT_LIST,
	PARAM_SEARCH_HEADER,
	PARAM_SEARCH_PATTERN,
	PARAM_IGNORE
};

// error codes, tables 6-10 to 6-12 (6-33, 6-34)
enum : u8 {
	ERR_NONE            = 0x00,
	ERR_NOT_READY       = 0x04,
	ERR_SEEK            = 0x15,
	ERR_INVALID_CMD     = 0x20,
	ERR_ILLEGAL_BLOCK   = 0x21,
	ERR_BAD_ARGUMENT    = 0x24,
	ERR_INVALID_LUN     = 0x25
};

// class 0 opcodes of the 4000 that nscsi_full_device has no name for
enum : u8 {
	SC_TRANSLATE        = 0x0f,
	SC_WRITE_BUFFER     = 0x13,
	SC_READ_BUFFER      = 0x14
};

constexpr u16 DEFAULT_CYLINDERS = 306;
constexpr u8 DEFAULT_HEADS = 2;
constexpr u16 DEFAULT_RWC = 150;
constexpr u8 FORMAT_FILL = 0x6c;
constexpr u32 TRACK_BYTES = 10416; // inferred: 5 Mbit/s MFM at 3600 rpm

} // anonymous namespace


DEFINE_DEVICE_TYPE(NSCSI_ACB4000, nscsi_acb4000_device, "scsi_acb4000", "Adaptec ACB-4000 SCSI MFM Disk Controller")

nscsi_acb4000_device::nscsi_acb4000_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: nscsi_full_device(mconfig, NSCSI_ACB4000, tag, owner, clock)
	, m_disk(*this, "disk%u", 0U)
	, m_params{ }
	, m_sense{ }
	, m_buffer{ }
	, m_block{ }
	, m_param{ }
	, m_lun(0)
	, m_lba(0)
	, m_count(0)
	, m_cached(-1)
	, m_fill(FORMAT_FILL)
	, m_invert(false)
	, m_param_type(0)
	, m_param_base(0)
	, m_param_len(0)
	, m_bus_rst(false)
{
}

void nscsi_acb4000_device::device_add_mconfig(machine_config &config)
{
	for (auto &disk : m_disk)
		HARDDISK(config, disk).set_interface("scsi_hdd,hdd");
}

void nscsi_acb4000_device::device_start()
{
	nscsi_full_device::device_start();

	for (unsigned i = 0; i < DRIVES; i++) {
		save_item(NAME(m_params[i].cylinders), i);
		save_item(NAME(m_params[i].heads), i);
		save_item(NAME(m_params[i].rwc), i);
		save_item(NAME(m_params[i].precomp), i);
		save_item(NAME(m_params[i].landing), i);
		save_item(NAME(m_params[i].step), i);
		save_item(NAME(m_params[i].block_size), i);
	}
	save_item(NAME(m_sense));
	save_item(NAME(m_buffer));
	save_item(NAME(m_block));
	save_item(NAME(m_param));
	save_item(NAME(m_lun));
	save_item(NAME(m_lba));
	save_item(NAME(m_count));
	save_item(NAME(m_cached));
	save_item(NAME(m_fill));
	save_item(NAME(m_invert));
	save_item(NAME(m_param_type));
	save_item(NAME(m_param_base));
	save_item(NAME(m_param_len));
	save_item(NAME(m_bus_rst));
}

void nscsi_acb4000_device::device_reset()
{
	nscsi_full_device::device_reset();
	m_bus_rst = false;
	power_on_params();
	controller_reset();
}

// The RST line of the bus resets the controller (it self-tests on power-up and reset, 6-22), but the drive
// parameters stay.  Inferred: SunOS 3.5's kernel resets the bus at attach and then reads past cylinder 306 without
// a MODE SELECT, trusting the one its boot program sent.
void nscsi_acb4000_device::scsi_ctrl_changed()
{
	const bool rst = m_scsi_bus->ctrl_r() & S_RST;
	nscsi_full_device::scsi_ctrl_changed();
	if (rst && !m_bus_rst) {
		LOG("bus reset\n");
		controller_reset();
	}
	m_bus_rst = rst;
}

void nscsi_acb4000_device::controller_reset()
{
	std::fill(std::begin(m_sense), std::end(m_sense), 0);
	m_cached = -1;
	m_param_len = 0;
}

// Power-on.  Inferred: a formatted drive's parameters are known from the drive itself, as the image's cylinders and
// heads.  Sun's boot programs read past cylinder 306 of a 1022 x 8 drive straight after power-on with no MODE SELECT
// (SunOS 3.5 tape boot), so the controller cannot be at the manual's defaults (306 x 2, 6-16) then; it presumably
// records them at FORMAT.  With no image the defaults apply.  The block size for a FORMAT is the drive's (6-7).
void nscsi_acb4000_device::power_on_params()
{
	for (unsigned i = 0; i < DRIVES; i++) {
		drive_params &p = m_params[i];
		p.cylinders = DEFAULT_CYLINDERS;
		p.heads = DEFAULT_HEADS;
		if (disk(i).exists()) {
			const auto &info = disk(i).get_info();
			p.cylinders = std::clamp<u32>(info.cylinders, 1, 2048);
			p.heads = std::clamp<u32>(info.heads, 1, 16);
			if (info.sectors != sectors_per_track(i))
				LOG("disk %u: the image has %u sectors a track, the controller formats %u\n", i, info.sectors, sectors_per_track(i));
		}
		p.rwc = DEFAULT_RWC;
		p.precomp = DEFAULT_RWC;
		p.landing = 0;
		p.step = 0;
		p.block_size = disk(i).exists() ? disk_block_size(i) : 256; // the previous format's size, else 256 (6-7)
	}
}

// Commands are 6 bytes in class 0 and 10 bytes in class 1 (6-2).  Inferred: other classes take 6 bytes and are
// answered as invalid.
bool nscsi_acb4000_device::scsi_command_done(uint8_t command, uint8_t length)
{
	return length == ((command >> 5) == 1 ? 10 : 6);
}

//////////////////////////////////////////////////////////////////////////////

// geometry

u32 nscsi_acb4000_device::disk_block_size(unsigned lun) const
{
	return disk(lun).get_info().sectorbytes;
}

u32 nscsi_acb4000_device::sectors_per_track(unsigned lun) const
{
	switch (disk_block_size(lun)) {
	case 256:   return 32;
	case 1024:  return 9;
	default:    return 17;
	}
}

u32 nscsi_acb4000_device::geometry_blocks(unsigned lun) const
{
	return u32(m_params[lun].cylinders) * m_params[lun].heads * sectors_per_track(lun);
}

u32 nscsi_acb4000_device::image_blocks(unsigned lun) const
{
	const auto &info = disk(lun).get_info();
	return info.cylinders * info.heads * info.sectors;
}

//////////////////////////////////////////////////////////////////////////////

// helpers

// End the command with check status and the given error code.  Codes 10h and up are class 1 and 2; the code byte
// carries the class in bits 6-4 (6-32).
void nscsi_acb4000_device::error(u8 code, bool lba_valid, u32 lba)
{
	LOG("    error %02x%s\n", code, lba_valid ? util::string_format(" block %06x", lba) : std::string());
	m_sense[0] = (lba_valid ? 0x80 : 0x00) | (code & 0x7f);
	put_u24be(&m_sense[1], lba & 0x1fffff);
	scsi_status_complete(SS_CHECK_CONDITION);
}

// Reserved bits and bytes must be zero (6-1).  Inferred: a violation is a bad argument.  Bytes first to last are
// checked whole, the bits of byte1_mask in byte 1, and the control byte's reserved bits; the link bit asks for
// linking, which the 4000 doesn't have (4-10), so it is refused as well.
bool nscsi_acb4000_device::check_reserved(unsigned first, unsigned last, u8 byte1_mask)
{
	const unsigned control = ((m_scsi_cmdbuf[0] >> 5) == 1) ? 9 : 5;
	bool bad = (m_scsi_cmdbuf[1] & byte1_mask) || m_scsi_cmdbuf[control];
	for (unsigned i = first; i <= last; i++)
		bad = bad || m_scsi_cmdbuf[i];
	if (bad)
		error(ERR_BAD_ARGUMENT);
	return !bad;
}

bool nscsi_acb4000_device::check_drive(unsigned lun)
{
	if (lun >= DRIVES) {
		error(ERR_INVALID_LUN);
		return false;
	}
	if (!disk(lun).exists()) {
		error(ERR_NOT_READY);
		return false;
	}
	return true;
}

bool nscsi_acb4000_device::check_range(unsigned lun, u32 lba, u32 count)
{
	const u64 end = u64(lba) + count;
	if (end > geometry_blocks(lun)) {
		error(ERR_ILLEGAL_BLOCK, true, std::max(lba, geometry_blocks(lun)));
		return false;
	}
	if (end > image_blocks(lun)) {
		error(ERR_SEEK, true, std::max(lba, image_blocks(lun)));
		return false;
	}
	return true;
}

//////////////////////////////////////////////////////////////////////////////

// data

uint8_t nscsi_acb4000_device::scsi_get_data(int id, int pos)
{
	switch (id) {
	case BUF_DATA: {
		const u32 bs = disk_block_size(m_lun);
		const s32 lba = m_lba + pos / bs;
		if (lba != m_cached) {
			m_cached = lba;
			if (!disk(m_lun).read(lba, m_block)) {
				LOG("    read of block %06x failed\n", lba);
				std::fill_n(m_block, bs, 0);
			}
		}
		return m_block[pos % bs];
	}

	case BUF_BUFFER:
		return m_buffer[pos];

	case BUF_ZERO:
		return 0;

	default:
		return nscsi_full_device::scsi_get_data(id, pos);
	}
}

void nscsi_acb4000_device::scsi_put_data(int id, int pos, uint8_t data)
{
	switch (id) {
	case BUF_DATA: {
		const u32 bs = disk_block_size(m_lun);
		m_block[pos % bs] = data;
		m_cached = -1;
		if ((pos % bs) == bs - 1 && !disk(m_lun).write(m_lba + pos / bs, m_block))
			LOG("    write of block %06x failed\n", m_lba + pos / bs);
		break;
	}

	case BUF_BUFFER:
		m_buffer[pos] = data;
		break;

	case BUF_PARAM:
		if (m_param_base + pos < std::size(m_param))
			m_param[m_param_base + pos] = data;
		if (u32(pos) != m_param_len - 1)
			break;
		switch (m_param_type) {
		case PARAM_MODE:            mode_select_done(); break;
		case PARAM_DEFECT_HEADER:   handle_defect_header(); break;
		case PARAM_DEFECT_LIST:     format_drive(); break;
		case PARAM_SEARCH_HEADER:   handle_search_header(); break;
		case PARAM_SEARCH_PATTERN:  search_done(); break;
		default:                    scsi_status_complete(SS_GOOD); break;
		}
		break;

	default:
		nscsi_full_device::scsi_put_data(id, pos, data);
		break;
	}
}

// Parameter data from the host goes to m_param from base on; the last byte calls the handler for its type
void nscsi_acb4000_device::receive_param(u8 type, u32 base, u32 length)
{
	m_param_type = type;
	m_param_base = base;
	m_param_len = length;
	scsi_data_out(BUF_PARAM, length);
}

//////////////////////////////////////////////////////////////////////////////

// command dispatch

void nscsi_acb4000_device::scsi_command()
{
	const u8 cmd = m_scsi_cmdbuf[0];
	const u8 lun = get_lun(m_scsi_cmdbuf[1] >> 5);
	LOG("command %s (%02x) lun=%d cdb %s\n", command_names[cmd], cmd, lun,
			[this] () { std::string s; for (int i = 0; i < m_scsi_cmdsize; i++) s += util::string_format(" %02x", m_scsi_cmdbuf[i]); return s; } ());

	// REQUEST SENSE reports the previous command; every other command clears the sense first (6-31)
	if (cmd == SC_REQUEST_SENSE)
		return handle_request_sense();
	std::fill(std::begin(m_sense), std::end(m_sense), 0);
	m_lun = lun;

	// The 4000 has LUNs 0 and 1 only (6.2.4); others get 25h, invalid LUN
	// (table 6-12), before the opcode is looked at.  Inferred: the manual gives no
	// order, but NetBSD's ACB-4000 support takes 25h on INQUIRY as "no unit
	// here" and 20h as "unit present", so the board must check the LUN first.
	if (lun >= DRIVES) {
		error(ERR_INVALID_LUN);
		return;
	}

	switch (cmd) {
	case SC_TEST_UNIT_READY:
	case SC_REZERO_UNIT:
		if (check_reserved(2, 4) && check_drive(lun))
			scsi_status_complete(SS_GOOD);
		break;

	case SC_FORMAT_UNIT:
		handle_format();
		break;

	case SC_READ_6:
	case SC_WRITE_6:
		if (check_reserved(1, 0, 0)) {
			const u32 count = m_scsi_cmdbuf[4] ? m_scsi_cmdbuf[4] : 256;
			handle_read_write(cmd == SC_WRITE_6, get_u24be(&m_scsi_cmdbuf[1]) & 0x1fffff, count);
		}
		break;

	case SC_SEEK_6:
		// the 4000 completes a SEEK at once (6-12)
		if (check_reserved(4, 4, 0) && check_drive(lun) && check_range(lun, get_u24be(&m_scsi_cmdbuf[1]) & 0x1fffff, 1))
			scsi_status_complete(SS_GOOD);
		break;

	case SC_TRANSLATE:
		handle_translate();
		break;

	case SC_WRITE_BUFFER:
	case SC_READ_BUFFER:
		// 1K of the buffer RAM (6-13)
		if (check_reserved(2, 4)) {
			if (cmd == SC_WRITE_BUFFER)
				scsi_data_out(BUF_BUFFER, BUFFER_SIZE);
			else
				scsi_data_in(BUF_BUFFER, BUFFER_SIZE);
			scsi_status_complete(SS_GOOD);
		}
		break;

	case SC_MODE_SELECT_6:
		handle_mode_select();
		break;

	case SC_START_STOP_UNIT:
		// Immed is not supported on the 4000 (6-21).  STOP moves to the landing zone, START reinitializes the drive;
		// neither changes what the model can see.
		if (!check_reserved(2, 3))
			break;
		if (m_scsi_cmdbuf[4] & 0xfe)
			error(ERR_BAD_ARGUMENT);
		else if (check_drive(lun))
			scsi_status_complete(SS_GOOD);
		break;

	case SC_RECEIVE_DIAGNOSTIC_RESULTS:
	case SC_SEND_DIAGNOSTIC: {
		// length in bytes 3 and 4 (6-22); UOF and DOF are byte 1 bits 0 and 1 of SEND DIAGNOSTIC
		const u16 length = get_u16be(&m_scsi_cmdbuf[3]);
		if (!check_reserved(2, 2, cmd == SC_SEND_DIAGNOSTIC ? 0x1c : 0x1f))
			break;
		if (cmd == SC_SEND_DIAGNOSTIC && length)
			return receive_param(PARAM_IGNORE, 0, length);
		if (cmd == SC_RECEIVE_DIAGNOSTIC_RESULTS && length)
			scsi_data_in(BUF_ZERO, length);
		scsi_status_complete(SS_GOOD);
		break;
	}

	case SC_READ_CAPACITY:
		handle_read_capacity();
		break;

	case SC_READ_10:
	case SC_WRITE_10:
	case SC_WRITE_AND_VERIFY_10:
	case SC_VERIFY_10:
		// byte 1 bit 0 is RelAdr, which needs linking; byte 6 is reserved
		if (check_reserved(6, 6)) {
			const u32 lba = get_u32be(&m_scsi_cmdbuf[2]);
			const u16 count = get_u16be(&m_scsi_cmdbuf[7]);
			if (cmd == SC_VERIFY_10) {
				// the ECC of every block is good
				if (check_drive(lun) && check_range(lun, lba, count))
					scsi_status_complete(SS_GOOD);
			} else {
				handle_read_write(cmd != SC_READ_10, lba, count);
			}
		}
		break;

	case SC_SEARCH_DATA_EQUAL_10:
		handle_search();
		break;

	default:
		error(ERR_INVALID_CMD);
		break;
	}
}

//////////////////////////////////////////////////////////////////////////////

// command handling

// REQUEST SENSE 03 (6-31, 6-32): 4 bytes, a length of 0 to 3 meaning 4; never check status.  The sense is cleared
// once reported.
void nscsi_acb4000_device::handle_request_sense()
{
	LOG("    sense %02x %02x %02x %02x\n", m_sense[0], m_sense[1], m_sense[2], m_sense[3]);
	std::copy(std::begin(m_sense), std::end(m_sense), m_scsi_cmdbuf);
	std::fill(std::begin(m_sense), std::end(m_sense), 0);
	scsi_data_in(SBUF_MAIN, 4);
	scsi_status_complete(SS_GOOD);
}

// FORMAT UNIT 04 (6-7..6-10)
void nscsi_acb4000_device::handle_format()
{
	const u8 flags = m_scsi_cmdbuf[1] & 0x1f;
	if (!check_drive(m_lun))
		return;

	// Data (bit 4), list format (bits 2 and 0): 0/0/0 is no list, 1/1/0 a cylinder/head/bytes list; nothing else.
	// The complete list bit (3) must always be set (6-8), with a list or without; Sun's diag sends 04 08.  Bit 1
	// takes the fill byte from byte 2.
	const u8 list = flags & 0x15;
	if ((list != 0x00 && list != 0x14) || !(flags & 0x08)) {
		error(ERR_BAD_ARGUMENT);
		return;
	}

	// interleave in bytes 3 and 4: byte 3 must be 0 and byte 4 below the sectors per track (6-7)
	if (m_scsi_cmdbuf[3] || m_scsi_cmdbuf[4] >= sectors_per_track(m_lun) || m_scsi_cmdbuf[5]) {
		error(ERR_BAD_ARGUMENT);
		return;
	}

	// the image's sectors cannot change size
	if (m_params[m_lun].block_size != disk_block_size(m_lun)) {
		LOG("    format to %u-byte blocks refused: the image has %u-byte sectors\n", m_params[m_lun].block_size, disk_block_size(m_lun));
		error(ERR_BAD_ARGUMENT);
		return;
	}

	m_fill = (flags & 0x02) ? m_scsi_cmdbuf[2] : FORMAT_FILL;
	if (list)
		receive_param(PARAM_DEFECT_HEADER, 0, 4);
	else
		format_drive();
}

// The defect list header has the list's length in bytes 2 and 3, 8 bytes a defect; the list must fit in the 1K
// buffer (6-8, 6-9).
void nscsi_acb4000_device::handle_defect_header()
{
	const u16 length = get_u16be(&m_param[2]);
	if (m_param[0] || m_param[1] || (length % 8) || length + 4 > BUFFER_SIZE) {
		error(ERR_BAD_ARGUMENT);
		return;
	}
	if (length)
		receive_param(PARAM_DEFECT_LIST, 4, length);
	else
		format_drive();
}

// Write every block the drive parameters reach with the fill byte.  The emulated drive has no defects, so the
// defect list changes nothing.
void nscsi_acb4000_device::format_drive()
{
	const u32 bs = disk_block_size(m_lun);
	const u32 blocks = std::min(geometry_blocks(m_lun), image_blocks(m_lun));
	LOG("    format %u blocks of %u bytes, fill %02x, %u cylinders %u heads\n", blocks, bs, m_fill, m_params[m_lun].cylinders, m_params[m_lun].heads);
	std::fill_n(m_block, bs, m_fill);
	m_cached = -1;
	for (u32 lba = 0; lba < blocks; lba++) {
		if (!disk(m_lun).write(lba, m_block)) {
			error(ERR_NOT_READY);
			return;
		}
	}
	scsi_status_complete(SS_GOOD);
}

// READ 08, WRITE 0A (6-11) and their class 1 forms 28, 2A, 2E (6-23)
void nscsi_acb4000_device::handle_read_write(bool write, u32 lba, u32 count)
{
	if (!check_drive(m_lun) || !check_range(m_lun, lba, count))
		return;
	// no read-only check: a CHD opened read-only with a diff file still
	// takes writes (they go to the diff), and is_readonly() can't tell

	m_lba = lba;
	m_count = count;
	m_cached = -1;
	if (count) {
		if (write)
			scsi_data_out(BUF_DATA, count * disk_block_size(m_lun));
		else
			scsi_data_in(BUF_DATA, count * disk_block_size(m_lun));
	}
	scsi_status_complete(SS_GOOD);
}

// TRANSLATE 0F (6-12): the block's cylinder (3 bytes), head (1) and bytes from index (4), the defect list's form
void nscsi_acb4000_device::handle_translate()
{
	if (!check_reserved(4, 4, 0) || !check_drive(m_lun))
		return;
	const u32 lba = get_u24be(&m_scsi_cmdbuf[1]) & 0x1fffff;
	if (!check_range(m_lun, lba, 1))
		return;

	const u32 spt = sectors_per_track(m_lun);
	const u32 track = lba / spt;
	put_u24be(&m_scsi_cmdbuf[0], track / m_params[m_lun].heads);
	m_scsi_cmdbuf[3] = track % m_params[m_lun].heads;
	// inferred: sequential sectors, each taking an equal share of the track
	put_u32be(&m_scsi_cmdbuf[4], (lba % spt) * (TRACK_BYTES / spt));
	scsi_data_in(SBUF_MAIN, 8);
	scsi_status_complete(SS_GOOD);
}

// MODE SELECT 15 (6-14..6-17): byte 4 is 12 (header and extent) or 22 (with the drive parameter list)
void nscsi_acb4000_device::handle_mode_select()
{
	if (!check_reserved(2, 3) || !check_drive(m_lun))
		return;
	const u8 length = m_scsi_cmdbuf[4];
	if (length != 12 && length != 22) {
		error(ERR_BAD_ARGUMENT);
		return;
	}
	receive_param(PARAM_MODE, 0, length);
}

void nscsi_acb4000_device::mode_select_done()
{
	const u8 *const p = m_param;
	const u32 block_size = get_u32be(&p[8]);

	// header: three reserved bytes and the extent list's length, 8; extent: density 0, three reserved bytes and
	// the block size, 256, 512 or 1024 on the 4000 (6-15)
	bool bad = p[0] || p[1] || p[2] || p[3] != 8 || p[4] || p[5] || p[6] || p[7]
			|| (block_size != 256 && block_size != 512 && block_size != 1024);

	// the drive parameter list must be complete and within limits (6-16, 6-17)
	drive_params params = m_params[m_lun];
	if (m_param_len == 22) {
		const u8 *const d = &p[12];
		params.cylinders = get_u16be(&d[1]);
		params.heads = d[3];
		params.rwc = get_u16be(&d[4]);
		params.precomp = get_u16be(&d[6]);
		params.landing = d[8];
		params.step = d[9];
		bad = bad || d[0] != 0x01 || !params.cylinders || params.cylinders > 2048 || !params.heads || params.heads > 16
				|| params.rwc > 2047 || params.precomp > 2047 || params.step > 3;
	}
	if (bad) {
		error(ERR_BAD_ARGUMENT);
		return;
	}

	params.block_size = block_size;
	m_params[m_lun] = params;
	LOG("    mode select: %u-byte blocks, %u cylinders, %u heads, rwc %u, landing %02x, step %u\n", params.block_size,
			params.cylinders, params.heads, params.rwc, params.landing, params.step);
	scsi_status_complete(SS_GOOD);
}

// READ CAPACITY 25 (6-23): with byte 8 = 0 the last block, with 1 the last block before the next cylinder boundary
// after the given one, then the block size
void nscsi_acb4000_device::handle_read_capacity()
{
	if (!check_reserved(6, 7) || !check_drive(m_lun))
		return;
	const u32 total = std::min(geometry_blocks(m_lun), image_blocks(m_lun));
	const u32 lba = get_u32be(&m_scsi_cmdbuf[2]);
	u32 last;
	switch (m_scsi_cmdbuf[8]) {
	case 0x00:
		last = total - 1;
		break;
	case 0x01: {
		const u32 cylinder = sectors_per_track(m_lun) * m_params[m_lun].heads;
		if (lba >= total) {
			error(ERR_ILLEGAL_BLOCK, true, lba);
			return;
		}
		last = std::min((lba / cylinder + 1) * cylinder, total) - 1;
		break;
	}
	default:
		error(ERR_BAD_ARGUMENT);
		return;
	}
	put_u32be(&m_scsi_cmdbuf[0], last);
	put_u32be(&m_scsi_cmdbuf[4], disk_block_size(m_lun));
	scsi_data_in(SBUF_MAIN, 8);
	scsi_status_complete(SS_GOOD);
}

// SEARCH DATA EQUAL 31 (6-24..6-27): the 20-byte argument header, then the pattern
void nscsi_acb4000_device::handle_search()
{
	// byte 1: invert is bit 4, RelAdr bit 0 needs linking
	if (!check_reserved(6, 6, 0x0f) || !check_drive(m_lun))
		return;
	m_lba = get_u32be(&m_scsi_cmdbuf[2]);
	m_count = get_u16be(&m_scsi_cmdbuf[7]);
	m_invert = BIT(m_scsi_cmdbuf[1], 4);
	if (!check_range(m_lun, m_lba, m_count))
		return;
	receive_param(PARAM_SEARCH_HEADER, 0, 20);
}

void nscsi_acb4000_device::handle_search_header()
{
	const u32 bs = disk_block_size(m_lun);
	const u32 record = get_u32be(&m_param[0]);
	const u32 records = get_u32be(&m_param[8]);
	const u16 arg_len = get_u16be(&m_param[12]);
	const u16 pattern_len = get_u16be(&m_param[18]);
	if ((record && record != bs) || get_u32be(&m_param[4]) || !records || records > m_count
			|| pattern_len != bs || arg_len != pattern_len + 6 || get_u32be(&m_param[14])) {
		error(ERR_BAD_ARGUMENT);
		return;
	}
	m_count = records;
	receive_param(PARAM_SEARCH_PATTERN, 20, pattern_len);
}

void nscsi_acb4000_device::search_done()
{
	const u32 bs = disk_block_size(m_lun);
	const u8 *const pattern = &m_param[20];
	m_cached = -1;
	for (u32 i = 0; i < m_count; i++) {
		if (!disk(m_lun).read(m_lba + i, m_block)) {
			error(ERR_NOT_READY);
			return;
		}
		if (std::equal(pattern, pattern + bs, m_block) != m_invert) {
			LOG("    search satisfied at block %06x\n", m_lba + i);
			m_sense[0] = 0x80;
			put_u24be(&m_sense[1], (m_lba + i) & 0x1fffff);
			scsi_status_complete(SS_CONDITION_MET);
			return;
		}
	}
	scsi_status_complete(SS_GOOD);
}
