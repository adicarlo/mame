// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
 * Emulex MT02 SCSI tape controller, with its QIC-36 quarter-inch cartridge drive: the 60 MB QIC-24 tape subsystem
 * Sun sold as part 370-1061 for the Sun-3.
 *
 * This is a behavioural model written from the manual only; no firmware dump exists.  Source:
 *   Emulex "MT02 Titleist Tape Controller Technical Manual", MT0251001, Revision F (August 1987).
 * Page numbers in comments are the manual's printed ones (section-page).  Whatever the manual does not
 * state is marked "inferred".
 *
 * The MT02 is a SCSI-1 device: asynchronous, 6-byte CDBs only, one LUN, and its INQUIRY data, sense format, mode
 * data and tape semantics differ from SCSI-2 tape, so it does not share code with nscsi_tape_device.
 *
 * What the controller does, as modelled here:
 *  - Blocks are always 512 bytes and every transfer is a fixed-block transfer.
 *  - The tape is never overwritten (5.3.8, 5-13).  A write at the beginning of tape erases the whole tape first,
 *    and after that data can only be appended at the end of recorded data.
 *  - A write cannot follow a read without moving to the end of data, and a read cannot follow a write without a
 *    rewind (5-6).
 *  - Errors are reported as CHECK CONDITION with the controller's own sense data: a 4-byte standard format or an
 *    extended format of up to 11 bytes (8.3.12), carrying a vendor error class/code byte (table 8-4).
 *
 * Not modelled: the 14 KB cache (data goes straight to the image, so BUFM, DEA and IMED are stored or ignored),
 * recoverable errors and retries (the soft error count is always 0), the BUSY status returned during an autoload
 * (the cartridge is ready as soon as an image is mounted), COPY, synchronous transfer, reservations, linked
 * commands, the LEDs, and the QIC-11 formats (the density codes are accepted and reported back, nothing more).
 */

#include "emu.h"

#include "mt02.h"

#include "util/multibyte.h"
#include "util/tape_file_interface.h"

#include <cstring>

//#define VERBOSE 1
#include "logmacro.h"

namespace {

constexpr u32 BLOCK_SIZE = 512;

// the number of blocks MODE SENSE reports for a 600 foot cartridge.  The manual says only that it is an estimate
// (8-23); this is the 60 MB capacity divided by the block size (inferred).  The tape API has no capacity query.
constexpr u32 BLOCKS_600FT = 60000000 / BLOCK_SIZE;

// MODE SENSE media type (8-22): 81h is a low-corrosivity cartridge, 80h a high-corrosivity one.  Fixed at 600 foot
// for now; the image does not say which kind of cartridge it is.
constexpr u8 MEDIA_TYPE = 0x81;

constexpr u8 DEFAULT_DENSITY = 0x05;            // QIC-24, 9 tracks

constexpr u8 SC_READ_REVISION_LEVEL = 0xc1;     // vendor command, group code 6 (8.4.1)

// nonexistent LUN bit in the status byte (7.3.3.4); there is no data phase
constexpr u8 SS_NONEXISTENT_LUN = 0x01;

constexpr int BUF_BLOCK = 2;                    // data buffer id for block transfers
constexpr int BUF_MODE = 3;                     // data buffer id for the MODE SELECT parameter list

// Emulex error class (bits 6:4) and code (bits 3:0) in one byte, table 8-4 (8-36 .. 8-38)
enum : u8 {
	ERR_NO_SENSE                = 0x00,
	ERR_DRIVE_NOT_READY         = 0x04,
	ERR_MEDIA_NOT_LOADED        = 0x09,
	ERR_INSUFFICIENT_CAPACITY   = 0x0a,
	ERR_DRIVE_TIMEOUT           = 0x0b,
	ERR_UNCORRECTABLE_DATA      = 0x11,
	ERR_BLOCK_NOT_FOUND         = 0x14,
	ERR_DMA_TIMEOUT             = 0x16,
	ERR_WRITE_PROTECTED         = 0x17,
	ERR_CORRECTABLE_DATA_CHECK  = 0x18,
	ERR_BAD_BLOCK_FOUND         = 0x19,
	ERR_FILE_MARK_DETECTED      = 0x1c,
	ERR_COMPARE_ERROR           = 0x1d,
	ERR_INVALID_COMMAND         = 0x20,
	ERR_UNIT_ATTENTION          = 0x30,
	ERR_COMMAND_TIMEOUT         = 0x31,
	ERR_APPEND_ERROR            = 0x33,
	ERR_READ_END_OF_MEDIA       = 0x34
};

// where the tape is, as far as the append rules care (5-6, 5.3.8, tables 8-2 and 8-8)
enum : u8 {
	POS_BOT,        // at the beginning of tape: a write here erases the tape
	POS_READING,    // somewhere in recorded data after a read or a space: appending is an error
	POS_AT_EOD,     // at the end of recorded data: appending is allowed, so is reading (finds blank tape)
	POS_WRITING     // after a write: appending is allowed, reading needs a rewind first
};

enum : u8 {
	XFER_NONE,
	XFER_READ,
	XFER_WRITE,
	XFER_VERIFY_BC  // VERIFY with byte compare: the host sends the data to compare against
};

} // anonymous namespace


DEFINE_DEVICE_TYPE(NSCSI_MT02, nscsi_mt02_device, "mt02", "Emulex MT02 tape controller")

nscsi_mt02_device::nscsi_mt02_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: nscsi_full_device(mconfig, NSCSI_MT02, tag, owner, clock)
	, m_image(*this, "image")
	, m_sequence_counter(0)
	, m_has_tape(false)
	, m_loaded(false)
	, m_unit_attention(false)
	, m_ua_on_load(false)
	, m_pos_state(POS_BOT)
	, m_ew_warned(false)
	, m_bufm(false)
	, m_density(DEFAULT_DENSITY)
	, m_dea(false)
	, m_aui(false)
	, m_sec(false)
	, m_sense_key(SK_NO_SENSE)
	, m_sense_code(ERR_NO_SENSE)
	, m_sense_valid(false)
	, m_sense_fm(false)
	, m_sense_eom(false)
	, m_sense_info(0)
	, m_xfer_op(XFER_NONE)
	, m_xfer_total(0)
	, m_xfer_done(0)
	, m_pl_len(0)
	, m_bus_rst(false)
{
	std::fill(std::begin(m_pl_buf), std::end(m_pl_buf), 0);
}

void nscsi_mt02_device::device_add_mconfig(machine_config &config)
{
	SIMH_TAPE_IMAGE(config, m_image).set_interface("tape");
	m_image->set_capacity_callback(*this, FUNC(nscsi_mt02_device::tape_capacity));
}

u64 nscsi_mt02_device::tape_capacity(u64 image_size) const
{
	// The drive takes one cartridge, the 600 ft DC600A, whatever the length of the image: a short image is that
	// cartridge with the rest of it blank.  The length is in bytes of image file, which carries 8 bytes of framing
	// with each 512-byte block.  An image holding more than the cartridge could is a full tape of its own length.
	return std::max<u64>(image_size, u64(BLOCKS_600FT) * (BLOCK_SIZE + 8));
}

void nscsi_mt02_device::device_start()
{
	nscsi_full_device::device_start();

	m_sequence_counter = m_image->sequence_counter();
	m_has_tape = bool(tape());
	m_buf = std::make_unique<u8[]>(BLOCK_SIZE);

	save_item(NAME(m_sequence_counter));
	save_item(NAME(m_has_tape));
	save_item(NAME(m_loaded));
	save_item(NAME(m_unit_attention));
	save_item(NAME(m_ua_on_load));
	save_item(NAME(m_pos_state));
	save_item(NAME(m_ew_warned));
	save_item(NAME(m_bufm));
	save_item(NAME(m_density));
	save_item(NAME(m_dea));
	save_item(NAME(m_aui));
	save_item(NAME(m_sec));
	save_item(NAME(m_sense_key));
	save_item(NAME(m_sense_code));
	save_item(NAME(m_sense_valid));
	save_item(NAME(m_sense_fm));
	save_item(NAME(m_sense_eom));
	save_item(NAME(m_sense_info));
	save_pointer(NAME(m_buf), BLOCK_SIZE);
	save_item(NAME(m_xfer_op));
	save_item(NAME(m_xfer_total));
	save_item(NAME(m_xfer_done));
	save_item(NAME(m_pl_buf));
	save_item(NAME(m_pl_len));
	save_item(NAME(m_bus_rst));
}

// A SCSI hard reset has the same effect as power-on (7.6.1, 7-14): operating modes return to their defaults, and
// the first command from each initiator gets UNIT ATTENTION (7.6.3).  A cartridge that is present is auto-loaded
// (AUI defaults to 0, 8.3.5.1), which positions it at the beginning of tape.
void nscsi_mt02_device::device_reset()
{
	nscsi_full_device::device_reset();
	m_bus_rst = false;
	hard_reset();
}

// The RST line of the SCSI bus does the same.  The base class only returns its own bus state to idle then.
void nscsi_mt02_device::scsi_ctrl_changed()
{
	const bool rst = m_scsi_bus->ctrl_r() & S_RST;
	nscsi_full_device::scsi_ctrl_changed();
	if (rst && !m_bus_rst)
		hard_reset();
	m_bus_rst = rst;
}

void nscsi_mt02_device::hard_reset()
{
	m_sequence_counter = m_image->sequence_counter();
	m_has_tape = bool(tape());
	reset_modes();
	m_unit_attention = true;
	m_ua_on_load = false;
	m_loaded = m_has_tape;
	m_pos_state = POS_BOT;
	m_ew_warned = false;
	m_xfer_op = XFER_NONE;
	clear_sense();
	if (m_has_tape)
		tape()->rewind(false);
}

// Group code 6 holds the one vendor command, READ REVISION LEVEL, which has a 6-byte CDB like everything else
// here.  The base class would consider a group 6 command complete after its first byte.
bool nscsi_mt02_device::scsi_command_done(uint8_t command, uint8_t length)
{
	if ((command >> 5) == 6)
		return length == 6;
	return nscsi_full_device::scsi_command_done(command, length);
}

// ABORT or BUS DEVICE RESET: drop the transfer in progress.
// TODO: a bus device reset should also restore the mode defaults and release reservations (7.6.1); the base class
// does not tell us which of the two this was.
void nscsi_mt02_device::scsi_abort()
{
	nscsi_full_device::scsi_abort();
	m_xfer_op = XFER_NONE;
}

uint8_t nscsi_mt02_device::scsi_get_data(int id, int pos)
{
	if (id != BUF_BLOCK)
		return nscsi_full_device::scsi_get_data(id, pos);

	// each block of a READ goes out in its own DATA IN phase; reading the next one when the last byte of this
	// one is taken queues that block's DATA IN, or the final status
	const u8 data = m_buf[pos];
	if (m_xfer_op == XFER_READ && u32(pos) == BLOCK_SIZE - 1)
		continue_read();
	return data;
}

void nscsi_mt02_device::scsi_put_data(int id, int pos, uint8_t data)
{
	switch (id) {
	case BUF_BLOCK:
		if (m_xfer_op == XFER_NONE) // an error ended the command already; the initiator still sends the rest
			return;
		m_buf[pos % BLOCK_SIZE] = data;
		if ((pos % BLOCK_SIZE) == BLOCK_SIZE - 1)
			finish_block_out();
		return;

	case BUF_MODE:
		m_pl_buf[pos] = data;
		if (u32(pos) == u32(m_pl_len) - 1)
			finish_mode_select();
		return;

	default:
		nscsi_full_device::scsi_put_data(id, pos, data);
	}
}

//////////////////////////////////////////////////////////////////////////////

// helpers

// A cartridge change is noticed the next time a command arrives (7.6.3, table 7-3, 7-15).  With auto-load enabled
// (AUI=0) the new cartridge is loaded at once and the next command gets UNIT ATTENTION.  With AUI=1 it is not
// loaded: commands get NOT READY until a LOAD, and that LOAD gets UNIT ATTENTION.
// Inferred: the LOAD that reports UNIT ATTENTION still loads the cartridge, so the command after it works.
void nscsi_mt02_device::check_tape_change()
{
	if (m_sequence_counter == m_image->sequence_counter())
		return;

	m_sequence_counter = m_image->sequence_counter();
	m_has_tape = bool(tape());
	m_pos_state = POS_BOT;
	m_ew_warned = false;
	m_xfer_op = XFER_NONE;
	m_loaded = false;
	m_ua_on_load = false;
	if (m_has_tape) {
		if (!m_aui) {
			m_loaded = true;
			m_unit_attention = true;
		} else {
			m_ua_on_load = true;
		}
	}
}

// The image can be unmounted or changed while a READ, WRITE or VERIFY is still moving blocks.  A cartridge removed
// during a command ends it with ABORTED COMMAND and MEDIA NOT LOADED (table A-1).
bool nscsi_mt02_device::cartridge_gone()
{
	if (tape() && m_sequence_counter == m_image->sequence_counter())
		return false;
	m_xfer_op = XFER_NONE;
	check_condition(SK_ABORTED_COMMAND, ERR_MEDIA_NOT_LOADED);
	return true;
}

// the mode defaults that reset and self-test restore (7.6.1, 8.3.15); the default for BUFM is inferred
void nscsi_mt02_device::reset_modes()
{
	m_bufm = false;
	m_density = DEFAULT_DENSITY;
	m_dea = false;
	m_aui = false;
	m_sec = false;
}

// Sense data is cleared by a new command (8.3.12, 8-33).  The base class's 18-byte sense buffer is not used for
// this device's errors, but a bus device reset leaves UNIT ATTENTION in it, which handle_request_sense() looks
// for; it must not go stale.
void nscsi_mt02_device::clear_sense()
{
	m_sense_key = SK_NO_SENSE;
	m_sense_code = ERR_NO_SENSE;
	m_sense_valid = false;
	m_sense_fm = false;
	m_sense_eom = false;
	m_sense_info = 0;
	sense(false, SK_NO_SENSE);
}

void nscsi_mt02_device::check_condition(u8 key, u8 code, bool valid, u32 info, bool fm, bool eom)
{
	LOG("    check condition: key=%02x code=%02x valid=%d info=%u fm=%d eom=%d\n", key, code, valid, info, fm, eom);
	m_sense_key = key;
	m_sense_code = code;
	m_sense_valid = valid;
	m_sense_info = info;
	m_sense_fm = fm;
	m_sense_eom = eom;
	scsi_status_complete(SS_CHECK_CONDITION);
}

// 8.3.12, table 8-4, code 20: the command cannot be implemented or does not apply
void nscsi_mt02_device::invalid_command()
{
	check_condition(SK_ILLEGAL_REQUEST, ERR_INVALID_COMMAND);
}

// Commands that need a loaded cartridge are rejected otherwise (8-2, A-1)
bool nscsi_mt02_device::require_loaded()
{
	if (m_loaded && m_has_tape)
		return true;
	check_condition(SK_NOT_READY, ERR_MEDIA_NOT_LOADED);
	return false;
}

void nscsi_mt02_device::report_media_error(const char *what, const std::exception &e, u32 residue)
{
	osd_printf_error("%s FAILURE: nscsi_mt02_device: %s\n", what, e.what());
	check_condition(SK_MEDIUM_ERROR, ERR_UNCORRECTABLE_DATA, true, residue);
}

// Tracking the position: the end-of-data state is not left by a space once a write has made the tape "written".
void nscsi_mt02_device::note_position(u8 state)
{
	if (m_pos_state != POS_WRITING)
		m_pos_state = state;
}

// The MT02 never overwrites (5.3.8, 5-13).  A write or file mark at the beginning of tape erases the whole tape,
// and from then on, or after reading or spacing to the end of recorded data, writes append.  Writing anywhere
// else is an append error (table 8-8, 8-55; table 8-4 code 33).  Returns false after reporting.
bool nscsi_mt02_device::prepare_append()
{
	switch (m_pos_state) {
	case POS_BOT:
		try {
			// erase() moves to the end of the tape, so rewind again afterwards
			tape()->rewind(false);
			tape()->erase(true);
			tape()->rewind(false);
		} catch (std::exception &e) {
			report_media_error("ERASE", e, 0);
			return false;
		}
		m_ew_warned = false;
		m_pos_state = POS_WRITING;
		return true;

	case POS_AT_EOD:
	case POS_WRITING:
		m_pos_state = POS_WRITING;
		return true;

	default:
		check_condition(SK_ILLEGAL_REQUEST, ERR_APPEND_ERROR);
		return false;
	}
}

// Reads the next block into dest.  On anything else than a block it reports the condition (with the number of
// blocks not transferred as residue) and returns false.  Conditions per 8.3.8 and table 8-2 (8-27, 8-28).
bool nscsi_mt02_device::read_block_or_report(u8 *dest, u32 residue)
{
	try {
		const auto [status, len] = tape()->read_block(dest, BLOCK_SIZE);
		switch (status) {
		case tape_status::OK:
			// inferred: a record that is not 512 bytes cannot be a MT02 block, treat it as unreadable
			if (len != BLOCK_SIZE) {
				m_xfer_op = XFER_NONE;
				check_condition(SK_MEDIUM_ERROR, ERR_UNCORRECTABLE_DATA, true, residue);
				return false;
			}
			note_position(POS_READING);
			return true;

		case tape_status::FILEMARK:
		case tape_status::FILEMARK_EW:
			// NO SENSE with FM set; the tape is left after the file mark
			note_position(POS_READING);
			m_xfer_op = XFER_NONE;
			check_condition(SK_NO_SENSE, ERR_FILE_MARK_DETECTED, true, residue, true);
			return false;

		case tape_status::EOD:
		case tape_status::EOD_EW:
			// logical end of media: no more recorded data.  Inferred: the tape stays where later writes can append.
			note_position(POS_AT_EOD);
			m_xfer_op = XFER_NONE;
			check_condition(SK_BLANK_CHECK, ERR_READ_END_OF_MEDIA, true, residue);
			return false;

		case tape_status::EOM:
			// physical end of tape: NO SENSE with EOM set
			m_xfer_op = XFER_NONE;
			check_condition(SK_NO_SENSE, ERR_READ_END_OF_MEDIA, true, residue, false, true);
			return false;

		default:
			m_xfer_op = XFER_NONE;
			check_condition(SK_MEDIUM_ERROR, ERR_UNCORRECTABLE_DATA, true, residue);
			return false;
		}
	} catch (std::exception &e) {
		m_xfer_op = XFER_NONE;
		report_media_error("READ", e, residue);
		return false;
	}
}

//////////////////////////////////////////////////////////////////////////////

// command dispatch

void nscsi_mt02_device::scsi_command()
{
	const u8 cmd = m_scsi_cmdbuf[0];
	const u8 lun = get_lun(m_scsi_cmdbuf[1] >> 5);
	LOG("command %s (%02x) lun=%d\n", command_names[cmd], cmd, lun);

	check_tape_change();

	// REQUEST SENSE reports the sense data and must not disturb it first
	if (cmd == SC_REQUEST_SENSE)
		return handle_request_sense();

	// 1-8, 7.3.3.4: a nonexistent LUN gets no data, just the NED bit in the status byte.  The manual says so for
	// INQUIRY; applying it to every command is inferred.
	if (lun != 0)
		return scsi_status_complete(SS_NONEXISTENT_LUN);

	// "Significant sense information is only cleared upon receipt of an I/O or access-type command" (8-33);
	// INQUIRY is neither, and is answered whatever the unit attention state (7-15).
	if (cmd != SC_INQUIRY) {
		clear_sense();
		if (m_unit_attention) {
			m_unit_attention = false;
			return check_condition(SK_UNIT_ATTENTION, ERR_UNIT_ATTENTION);
		}
	}

	switch (cmd) {
	case SC_TEST_UNIT_READY:                return handle_test_unit_ready();
	case SC_REWIND:                         return handle_rewind();
	case SC_READ_BLOCK_LIMITS:              return handle_read_block_limits();
	case SC_READ_6:                         return handle_read();
	case SC_WRITE_6:                        return handle_write();
	case SC_WRITE_FILEMARKS:                return handle_write_file_mark();
	case SC_SPACE:                          return handle_space();
	case SC_INQUIRY:                        return handle_inquiry();
	case SC_VERIFY_6:                       return handle_verify();
	case SC_RECOVER_BUFFERED_DATA:          return handle_recover_buffered_data();
	case SC_MODE_SELECT_6:                  return handle_mode_select();
	case SC_RESERVE_UNIT:
	case SC_RELEASE_UNIT:                   return handle_reserve_release();
	case SC_ERASE:                          return handle_erase();
	case SC_MODE_SENSE_6:                   return handle_mode_sense();
	case SC_LOAD_UNLOAD:                    return handle_load_unload();
	case SC_SEND_DIAGNOSTIC:                return handle_send_diagnostic();
	case SC_PREVENT_ALLOW_MEDIUM_REMOVAL:   return handle_prevent_allow();
	case SC_READ_REVISION_LEVEL:            return handle_read_revision_level();
	case SC_COPY:   // TODO: COPY (8.3.1) is not implemented
	default:
		return invalid_command();
	}
}

//////////////////////////////////////////////////////////////////////////////

// command handling

// REQUEST SENSE 03 (8.3.12, 8-33 .. 8-43).  An allocation of 4 bytes or fewer (0 means 4) gets the standard
// 4-byte format; more gets the extended format, up to 11 bytes.
void nscsi_mt02_device::handle_request_sense()
{
	const u8 alloc_len = m_scsi_cmdbuf[4];

	// Inferred: a unit attention condition nobody has been told about yet (after reset, or after a bus device
	// reset, which the base class records in its own sense buffer) is reported here when no other sense is held.
	const bool nothing_held = m_sense_key == SK_NO_SENSE && m_sense_code == ERR_NO_SENSE && !m_sense_fm && !m_sense_eom;
	if (nothing_held && (m_unit_attention || (m_scsi_sense_buffer[2] & 0x0f) == SK_UNIT_ATTENTION)) {
		m_unit_attention = false;
		m_sense_key = SK_UNIT_ATTENTION;
		m_sense_code = ERR_UNIT_ATTENTION;
	}

	std::fill_n(m_scsi_cmdbuf, 11, 0);
	u8 len;
	if (alloc_len <= 4) {
		// 8.3.12.1: valid bit, error class and code, then 21 bits of information
		m_scsi_cmdbuf[0] = (m_sense_valid ? 0x80 : 0x00) | (m_sense_code & 0x7f);
		m_scsi_cmdbuf[1] = (m_sense_info >> 16) & 0x1f;
		m_scsi_cmdbuf[2] = (m_sense_info >> 8) & 0xff;
		m_scsi_cmdbuf[3] = m_sense_info & 0xff;
		len = 4;
	} else {
		// 8.3.12.2: byte 0 is 70h or F0h, byte 1 the segment number (COPY only), byte 7 the additional length (3),
		// byte 8 the error class and code, bytes 9-10 the soft error count (never any here)
		m_scsi_cmdbuf[0] = m_sense_valid ? 0xf0 : 0x70;
		m_scsi_cmdbuf[2] = (m_sense_fm ? 0x80 : 0x00) | (m_sense_eom ? 0x40 : 0x00) | (m_sense_key & 0x0f);
		put_u32be(&m_scsi_cmdbuf[3], m_sense_info);
		m_scsi_cmdbuf[7] = 3;
		m_scsi_cmdbuf[8] = m_sense_code;
		len = std::min<u8>(alloc_len, 11);
	}
	scsi_data_in(SBUF_MAIN, len);
	scsi_status_complete(SS_GOOD);

	// the sense data stays: only the next I/O or access command clears it (8-33), so asking twice gets it twice
}

// INQUIRY 12 (8.3.3, 8-13, 8-14): five bytes, no vendor or product strings.  SunOS asks for 56 and takes the short
// transfer.  The manual is inconsistent about byte 0: 8.3.3.1 says the DTYP bit is set (sequential access, 01h),
// table 1-2 says the device type is always 0.  01h is used, verify against hardware.  Byte 1: RMB set (8.3.3.1);
// table 1-2 says the qualifier is always 0, but also that RMB is always 1.  Byte 2 is the version, 1.
void nscsi_mt02_device::handle_inquiry()
{
	const u8 alloc_len = m_scsi_cmdbuf[4];
	std::fill_n(m_scsi_cmdbuf, 5, 0);
	m_scsi_cmdbuf[0] = 0x01;
	m_scsi_cmdbuf[1] = 0x80;
	m_scsi_cmdbuf[2] = 0x01;
	if (alloc_len)
		scsi_data_in(SBUF_MAIN, std::min<u8>(alloc_len, 5));
	scsi_status_complete(SS_GOOD);
}

// TEST UNIT READY 00 (8.3.17, 8-50).  The BUSY status during autoload is not modelled.
void nscsi_mt02_device::handle_test_unit_ready()
{
	if (!require_loaded())
		return;
	scsi_status_complete(SS_GOOD);
}

// REWIND 01 (8.3.14, 8-46): to the beginning of tape.  No Immediate bit.
void nscsi_mt02_device::handle_rewind()
{
	if (!require_loaded())
		return;
	tape()->rewind(false);
	m_pos_state = POS_BOT;
	m_ew_warned = false;
	scsi_status_complete(SS_GOOD);
}

// READ BLOCK LIMITS 05 (8.3.9, 8-29, 8-30): maximum and minimum are both 512
void nscsi_mt02_device::handle_read_block_limits()
{
	std::fill_n(m_scsi_cmdbuf, 6, 0);
	put_u24be(&m_scsi_cmdbuf[1], BLOCK_SIZE);
	put_u16be(&m_scsi_cmdbuf[4], BLOCK_SIZE);
	scsi_data_in(SBUF_MAIN, 6);
	scsi_status_complete(SS_GOOD);
}

// READ 08 (8.3.8, 8-26 .. 8-28, table 8-2).  Fixed bit required; count is blocks.
void nscsi_mt02_device::handle_read()
{
	if (!require_loaded())
		return;
	if (!(m_scsi_cmdbuf[1] & 0x01))
		return invalid_command();

	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0) // no transfer, position unchanged, not an error
		return scsi_status_complete(SS_GOOD);

	// a read after a write needs a rewind in between (5-6, table 8-2)
	if (m_pos_state == POS_WRITING)
		return check_condition(SK_ILLEGAL_REQUEST, ERR_READ_END_OF_MEDIA);

	m_xfer_op = XFER_READ;
	m_xfer_total = count;
	m_xfer_done = 0;
	continue_read();
}

// Reads one block and queues its DATA IN phase; scsi_get_data() calls this again after each block is taken
void nscsi_mt02_device::continue_read()
{
	if (cartridge_gone())
		return;

	if (!read_block_or_report(m_buf.get(), m_xfer_total - m_xfer_done))
		return;

	m_xfer_done++;
	scsi_data_in(BUF_BLOCK, BLOCK_SIZE);
	if (m_xfer_done == m_xfer_total) {
		m_xfer_op = XFER_NONE;
		scsi_status_complete(SS_GOOD);
	}
}

// WRITE 0A (8.3.19, 8-54 .. 8-56, table 8-8).  The blocks are written as they arrive.
//
// The early warning is reported once per tape pass (5.3.3, 5-6..5-8): the first write that reaches it stops there
// with CHECK CONDITION, NO SENSE, EOM and error code 0A, the information bytes holding the blocks not transferred
// (0 if the last block was the one that crossed it); later writes go on until the physical end of tape, which is
// VOLUME OVERFLOW (OD) with code 0A and the blocks not transferred.  Where the early warning lies is up to the tape
// file (is_ew()); on the real drive it is the pseudo EOM point, about 300 blocks before the EW hole.
void nscsi_mt02_device::handle_write()
{
	if (!require_loaded())
		return;
	if (!(m_scsi_cmdbuf[1] & 0x01))
		return invalid_command();
	if (tape()->is_read_only())
		return check_condition(SK_DATA_PROTECT, ERR_WRITE_PROTECTED);

	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0) // no transfer, position unchanged, not an error
		return scsi_status_complete(SS_GOOD);
	if (count > 0x3fffff) // more than scsi_data_out() can count in bytes; inferred, no real initiator does this
		return invalid_command();
	if (!prepare_append())
		return;

	m_xfer_op = XFER_WRITE;
	m_xfer_total = count;
	m_xfer_done = 0;
	scsi_data_out(BUF_BLOCK, count * BLOCK_SIZE);
}

// A block of data from the initiator is complete: write it (WRITE) or compare it with the next tape block (VERIFY
// with byte compare, 8.3.18, 8-53)
void nscsi_mt02_device::finish_block_out()
{
	const u32 residue = m_xfer_total - m_xfer_done;

	if (cartridge_gone())
		return;

	if (m_xfer_op == XFER_VERIFY_BC) {
		u8 tape_data[BLOCK_SIZE];
		if (!read_block_or_report(tape_data, residue))
			return;
		if (std::memcmp(tape_data, m_buf.get(), BLOCK_SIZE) != 0) {
			// the information bytes are the blocks not verified (8-53)
			m_xfer_op = XFER_NONE;
			return check_condition(SK_MISCOMPARE, ERR_COMPARE_ERROR, true, residue);
		}
		m_xfer_done++;
	} else {
		try {
			const tape_status status = tape()->write_block(m_buf.get(), BLOCK_SIZE);
			if (status == tape_status::EOM) { // physical end of tape; this block was not written
				m_xfer_op = XFER_NONE;
				return check_condition(SK_VOLUME_OVERFLOW, ERR_INSUFFICIENT_CAPACITY, true, residue);
			}
			m_xfer_done++;
			if (status == tape_status::EW && !m_ew_warned) {
				m_ew_warned = true;
				m_xfer_op = XFER_NONE;
				return check_condition(SK_NO_SENSE, ERR_INSUFFICIENT_CAPACITY, true, m_xfer_total - m_xfer_done, false, true);
			}
		} catch (std::exception &e) {
			m_xfer_op = XFER_NONE;
			return report_media_error("WRITE", e, residue);
		}
	}

	if (m_xfer_done == m_xfer_total) {
		m_xfer_op = XFER_NONE;
		scsi_status_complete(SS_GOOD);
	}
}

// WRITE FILE MARK 10 (8.3.20, 8-57, 8-58): the count is bytes 2-4.  The IMED bit (byte 5 bit 6) only affects
// timing and is ignored.  Zero marks writes nothing: with no cache there is nothing to purge.  The CDB table in
// the manual shows opcode 00h for this command, a misprint; 10h is given everywhere else.  The early warning and
// end of tape are reported as for WRITE.
void nscsi_mt02_device::handle_write_file_mark()
{
	if (!require_loaded())
		return;
	if (tape()->is_read_only())
		return check_condition(SK_DATA_PROTECT, ERR_WRITE_PROTECTED);

	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0)
		return scsi_status_complete(SS_GOOD);
	if (!prepare_append())
		return;

	try {
		const tape_status status = tape()->write_filemarks(count);
		if (status == tape_status::EOM) // nothing was written
			return check_condition(SK_VOLUME_OVERFLOW, ERR_INSUFFICIENT_CAPACITY, true, count);
		if (status == tape_status::EW && !m_ew_warned) {
			m_ew_warned = true;
			return check_condition(SK_NO_SENSE, ERR_INSUFFICIENT_CAPACITY, true, 0, false, true);
		}
	} catch (std::exception &e) {
		return report_media_error("WRITE FILE MARK", e, count);
	}
	scsi_status_complete(SS_GOOD);
}

// SPACE 11 (8.3.16, 8-48, 8-49): forward only.  Code field (byte 1 bits 1:0): 0 blocks, 1 file marks, 2 sequential
// file marks, 3 physical end of data (count ignored).  A zero count does not move the tape; a negative one is
// ILLEGAL REQUEST (error code 20 is inferred; the manual names only the sense key).
void nscsi_mt02_device::handle_space()
{
	if (!require_loaded())
		return;

	const u8 code = m_scsi_cmdbuf[1] & 0x03;
	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);

	try {
		if (code == STC_END_OF_DATA) {
			// forward to blank tape, ready for appending
			if (tape()->space_eod() == tape_status::OK) {
				note_position(POS_AT_EOD);
				return scsi_status_complete(SS_GOOD);
			}
			note_position(POS_AT_EOD);
			return check_condition(SK_BLANK_CHECK, ERR_READ_END_OF_MEDIA, true, 0, false, true);
		}

		// TODO: sequential file marks; the tape file does not support them yet
		if (code == STC_SEQUENTIAL_FILEMARKS)
			return invalid_command();

		if (count & 0x800000)
			return invalid_command();
		if (count == 0)
			return scsi_status_complete(SS_GOOD);

		const auto [status, done] = (code == STC_FILEMARKS) ? tape()->space_filemarks(count) : tape()->space_blocks(count);
		const u32 residue = count - done;
		switch (status) {
		case tape_status::OK:
			note_position(POS_READING);
			return scsi_status_complete(SS_GOOD);

		case tape_status::FILEMARK:
		case tape_status::FILEMARK_EW:
			// stopped after the file mark; with file marks being counted this is only reached by blocks
			note_position(POS_READING);
			return check_condition(SK_NO_SENSE, ERR_FILE_MARK_DETECTED, true, residue, true);

		case tape_status::EOD:
		case tape_status::EOD_EW:
			// logical end of media; per 8-49 the information bytes are the marks not spaced over
			// The manual sets EOM as well when it was file marks being counted, and does not for blocks.
			note_position(POS_AT_EOD);
			return check_condition(SK_BLANK_CHECK, ERR_READ_END_OF_MEDIA, true, residue, false, code == STC_FILEMARKS);

		default:
			// physical end of media: EOM and BLANK CHECK (8-49)
			return check_condition(SK_BLANK_CHECK, ERR_READ_END_OF_MEDIA, true, residue, false, true);
		}
	} catch (std::exception &e) {
		return report_media_error("SPACE", e, 0);
	}
}

// VERIFY 13 (8.3.18, 8-51 .. 8-54, table 8-7).  Fixed bit required.  Without BC (byte 1 bit 1) the blocks are only
// read and discarded (the CRC check); with BC the initiator sends the data and each block is compared with the next
// tape block.  A VERIFY after a WRITE is INVALID COMMAND.  The IMED bit only affects timing.
void nscsi_mt02_device::handle_verify()
{
	if (!require_loaded())
		return;
	if (!(m_scsi_cmdbuf[1] & 0x01))
		return invalid_command();

	const bool byte_compare = m_scsi_cmdbuf[1] & 0x02;
	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0)
		return scsi_status_complete(SS_GOOD);
	if (m_pos_state == POS_WRITING)
		return invalid_command();

	if (byte_compare) {
		if (count > 0x3fffff)
			return invalid_command();
		m_xfer_op = XFER_VERIFY_BC;
		m_xfer_total = count;
		m_xfer_done = 0;
		scsi_data_out(BUF_BLOCK, count * BLOCK_SIZE);
		return;
	}

	for (u32 done = 0; done < count; done++) {
		if (!read_block_or_report(m_buf.get(), count - done))
			return;
	}
	scsi_status_complete(SS_GOOD);
}

// RECOVER BUFFERED DATA 14 (8.3.10, 8-30, 8-31).  The cache is not modelled, so it is always empty: asking for
// blocks is reading more than the buffer holds, which is BLANK CHECK with the number not transferred (8-31).  The
// error code is inferred (READ EOM, as for a blank check on tape).  Fixed bit required.
void nscsi_mt02_device::handle_recover_buffered_data()
{
	if (!(m_scsi_cmdbuf[1] & 0x01))
		return invalid_command();

	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0)
		return scsi_status_complete(SS_GOOD);
	check_condition(SK_BLANK_CHECK, ERR_READ_END_OF_MEDIA, true, count);
}

// MODE SELECT 15 (8.3.5, 8-17 .. 8-20): a parameter list of 0, or 4 to 13 bytes
void nscsi_mt02_device::handle_mode_select()
{
	const u8 len = m_scsi_cmdbuf[4];
	if (len == 0) // no data, not an error
		return scsi_status_complete(SS_GOOD);
	if (len < 4 || len > 13)
		return invalid_command();

	m_pl_len = len;
	scsi_data_out(BUF_MODE, len);
}

// Parameter list (8.3.5.1): byte 2 bit 4 BUFM; byte 3 descriptor length, 0 or 8; then the descriptor (density code,
// number of blocks and block size, the last two ignored) and the vendor byte (bit 2 DEA, bit 1 AUI, bit 0 SEC).
// The vendor byte follows the descriptor, wherever that ends.  Density codes 00 and 05 are QIC-24, 04 QIC-11 4-track,
// 84 QIC-11 9-track; they are stored and reported but do not change the behaviour.  Nothing is stored if any
// field is rejected (inferred).
void nscsi_mt02_device::finish_mode_select()
{
	const u8 desc_len = m_pl_buf[3];
	if ((desc_len != 0 && desc_len != 8) || m_pl_len < 4 + desc_len)
		return invalid_command();

	u8 density = m_density;
	if (desc_len == 8) {
		switch (m_pl_buf[4]) {
		case 0x00:
		case 0x05: density = DEFAULT_DENSITY; break;
		case 0x04:
		case 0x84: density = m_pl_buf[4]; break;
		default:   return invalid_command();
		}
	}

	m_bufm = m_pl_buf[2] & 0x10;
	m_density = density;
	if (m_pl_len > 4 + desc_len) {
		const u8 vendor = m_pl_buf[4 + desc_len];
		m_dea = vendor & 0x04;
		m_aui = vendor & 0x02;
		m_sec = vendor & 0x01;
	}
	scsi_status_complete(SS_GOOD);
}

// MODE SENSE 1A (8.3.6, 8-21 .. 8-24): up to 13 bytes.  The BUSY status during an autoload is not modelled.
void nscsi_mt02_device::handle_mode_sense()
{
	const u8 alloc_len = m_scsi_cmdbuf[4];
	std::fill_n(m_scsi_cmdbuf, 13, 0);
	m_scsi_cmdbuf[0] = 12;                      // data length, not counting this byte
	m_scsi_cmdbuf[1] = MEDIA_TYPE;
	m_scsi_cmdbuf[2] = ((m_has_tape && tape()->is_read_only()) ? 0x80 : 0x00) // WRP
			| (m_bufm ? 0x10 : 0x00)
			| 0x02;                             // speed 10b: 90 ips
	m_scsi_cmdbuf[3] = 8;                       // descriptor length, not counting the vendor byte
	m_scsi_cmdbuf[4] = m_density;
	put_u24be(&m_scsi_cmdbuf[5], BLOCKS_600FT);
	put_u24be(&m_scsi_cmdbuf[9], BLOCK_SIZE);
	m_scsi_cmdbuf[12] = (m_dea ? 0x04 : 0x00) | (m_aui ? 0x02 : 0x00) | (m_sec ? 0x01 : 0x00);

	if (alloc_len)
		scsi_data_in(SBUF_MAIN, std::min<u8>(alloc_len, 13));
	scsi_status_complete(SS_GOOD);
}

// RESERVE UNIT 16 / RELEASE UNIT 17 (8.3.13, 8.3.11).  TODO: nscsi_full_device does not expose the initiator id,
// so there is nothing to compare; always GOOD and no reservation conflicts.
void nscsi_mt02_device::handle_reserve_release()
{
	if (!require_loaded())
		return;
	scsi_status_complete(SS_GOOD);
}

// ERASE 19 (8.3.2, 8-12): erases the whole tape, and needs the Long bit (byte 1 bit 0) or it is an error
// (error code 20 is inferred).  Inferred: the tape ends up at the beginning.
void nscsi_mt02_device::handle_erase()
{
	if (!require_loaded())
		return;
	if (!(m_scsi_cmdbuf[1] & 0x01))
		return invalid_command();
	if (tape()->is_read_only())
		return check_condition(SK_DATA_PROTECT, ERR_WRITE_PROTECTED);

	try {
		tape()->rewind(false);
		tape()->erase(true);
		tape()->rewind(false);
	} catch (std::exception &e) {
		return report_media_error("ERASE", e, 0);
	}
	m_pos_state = POS_BOT;
	m_ew_warned = false;
	scsi_status_complete(SS_GOOD);
}

// LOAD/UNLOAD 1B (8.3.4, 8-15, 8-16, 7.6.3): byte 4 bit 0 selects load, bit 1 is re-tension (no effect).  Load
// positions at the beginning of tape and makes the cartridge available.  Unload positions to the beginning too and
// makes it unavailable until the next load.  The EOT bit (byte 5 bit 7) would leave the tape at the end of tape
// for a faster re-tension later; it is treated as a plain unload here.  No Immediate bit.  Unloading with no
// cartridge is GOOD (inferred).  These two commands are accepted whether or not the unit is loaded.
void nscsi_mt02_device::handle_load_unload()
{
	if (m_scsi_cmdbuf[4] & 0x01) {
		if (!m_has_tape)
			return check_condition(SK_NOT_READY, ERR_MEDIA_NOT_LOADED);
		tape()->rewind(false);
		m_loaded = true;
		m_pos_state = POS_BOT;
		m_ew_warned = false;
		if (m_ua_on_load) { // table 7-3: the first LOAD after a cartridge change with AUI=1
			m_ua_on_load = false;
			return check_condition(SK_UNIT_ATTENTION, ERR_UNIT_ATTENTION);
		}
	} else {
		if (m_has_tape)
			tape()->rewind(false);
		m_loaded = false;
		m_pos_state = POS_BOT;
		m_ew_warned = false;
	}
	scsi_status_complete(SS_GOOD);
}

// SEND DIAGNOSTIC 1D (8.3.15, 8-47): the only function is the self-test (byte 1 bit 2), which resets the
// controller.  Inferred: the reset restores the mode defaults but does not raise a unit attention; a CDB without
// the self-test bit does nothing.
void nscsi_mt02_device::handle_send_diagnostic()
{
	if (m_scsi_cmdbuf[1] & 0x04)
		reset_modes();
	scsi_status_complete(SS_GOOD);
}

// PREVENT/ALLOW MEDIUM REMOVAL 1E (8.3.7, 8-25): only drives the "unsafe to remove" LEDs
void nscsi_mt02_device::handle_prevent_allow()
{
	if (!require_loaded())
		return;
	scsi_status_complete(SS_GOOD);
}

// READ REVISION LEVEL C1 (8.4.1, 8-59, 8-60): "A08", a major revision, an engineering revision and a checksum.
// The firmware list in appendix B ends with Rev J (June 1986), the latest in this manual: major revision 'J'.
// The engineering revision is 0 because it applies only to preliminary versions.  The manual gives no rule for
// the checksum (it covers the PROM); 0 is inferred.
void nscsi_mt02_device::handle_read_revision_level()
{
	m_scsi_cmdbuf[0] = 'A';
	m_scsi_cmdbuf[1] = '0';
	m_scsi_cmdbuf[2] = '8';
	m_scsi_cmdbuf[3] = 'J';
	m_scsi_cmdbuf[4] = 0;
	m_scsi_cmdbuf[5] = 0;
	scsi_data_in(SBUF_MAIN, 6);
	scsi_status_complete(SS_GOOD);
}
