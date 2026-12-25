// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
 * Sysgen SC 4000 Intelligent Tape Controller, with its QIC-02 quarter-inch cartridge drive: the tape subsystem
 * Sun sold for the Sun-2 as part 800-1024-01.
 *
 * This is a behavioural model written from the manual and from the behaviour of Sun software; no firmware dump
 * exists.  Sources:
 *   Sysgen "SC 4000 Intelligent Tape Controller, Installation and Product Specification", Sun part 800-1024-01.
 *   The scan has only the odd pages of the specification, so every even page, and with them the definitions of
 *   several commands, is missing.  Page references below are "IN-n" for the installation procedure and "PS-n" for
 *   the product specification (printed page numbers).
 *   The SunOS 2.0 tape driver (st) and the Sun-2 boot PROM, for what they send and what they expect back.
 * Whatever neither source states is marked "inferred".
 *
 * The controller sits on a SASI/SCSI-1 style bus that has no ATN line (PS-17), so there are no messages except
 * the one that ends a command, no disconnect and no identify.  Commands are 6 bytes.  It turns most commands into
 * the equivalent QIC-02 drive command, so the drive's own rules apply and the controller adds little (PS-5).
 *
 * What the manual states, as modelled here:
 *  - Blocks are always 512 bytes (PS-7, PS-15).
 *  - Completion status is a byte with only bit 1 meaningful, the "composite error bit": 0x00 is good and 0x02 is
 *    check condition.  The completion message is a byte of zeros (PS-25).  After an error the host must ask for
 *    the sense data with REQUEST SENSE, which also clears the error (PS-7, PS-9).
 *  - REQUEST SENSE (03) always returns 16 bytes (PS-7): four bytes from the disk controller, six from the tape
 *    drive (its QIC-02 status), three more for the disk and three with the number of 512-byte blocks moved by the
 *    last tape operation, which the controller clears after the REQUEST SENSE that reports them.
 *  - READ (08) and WRITE (0A) carry a 24-bit block count in CDB bytes 2 to 4 and start at the current tape
 *    position (PS-9, PS-11).  This is not the disk layout: there is no block address and no "fixed" bit.
 *  - SPACE (11) moves forward over blocks (code 0) or file marks (code 1), or to the end of recorded data (code 3,
 *    ready for appending).  A file mark met while spacing blocks is an error (PS-13).
 *  - A cartridge must be erased before the first write, or the drive cannot find the end of data afterwards
 *    (PS-13).
 *  - Reading until the last block of data raises the error condition, and the host should expect it (PS-9).
 *
 * What is inferred from the SunOS 2.0 st driver and the PROM, because the pages that define it are missing:
 *  - The opcodes and CDB layouts of TEST UNIT READY (00), REWIND (01), WRITE FILE MARK (10) and ERASE (19).  Sun's
 *    "Sysgen Controller Diagnostic" (Apr 1985, section 2.7) confirms only 19 as erase.  The driver also sets bit 7
 *    of CDB byte 5 on REWIND to ask for a re-tension; the model treats it as a plain rewind.
 *  - Opcode 0D, which hands a QIC-02 command to the drive, from the same drivers of SunOS 3; see
 *    handle_qic02_command().
 *  - What an unknown opcode does, from the SunOS 3.5 st driver; see reject_command().
 *  - The bits of sense bytes 4 and 5, which are the QIC-02 drive status bytes, under the names the driver prints.
 *  - The Sun-2 PROM sends REWIND and then READ as its first commands, without REQUEST SENSE.  The manual says the
 *    drive goes online on the first command, which should be REQUEST SENSE, or on REWIND (PS-5); that is not
 *    modelled, so every command works from the start.
 *  - After a file mark ends a READ, the tape is left after the mark (QIC-02 behaviour; the driver relies on it).
 *  - REQUEST SENSE sends no more bytes than CDB byte 4 asks for (the Sun-3 boot PROM asks for 12), and rejects a
 *    length below 12 with no data (the Sun-2 rev 1.0F PROM asks for 11 and must not get them).
 *
 * Not modelled: LUN mode (the controller answering at the disk's ID to a LUN of 4 to 7 and passing every other
 * command to a disk controller, PS-3), the disk to tape copy function (PS-15), the on-board diagnostics and
 * switches (PS-27, PS-29), the LEDs, timing (every command completes at once), any difference between the QIC-11
 * and QIC-24 formats, track selection (the manual states none), parity, and the drive's own retries (the retry and
 * underrun counts in the sense data are always 0).
 */

#include "emu.h"

#include "sysgen_sc4000.h"

#include "util/multibyte.h"
#include "util/tape_file_interface.h"

#include <algorithm>

//#define VERBOSE 1
#include "logmacro.h"

namespace {

constexpr u32 BLOCK_SIZE = 512;

// The manual does not say what drives were sold with the controller or how long the tape is.  Inferred: a 600 foot
// cartridge of 60 MB, as in the Emulex MT02 subsystem Sun sold later.
constexpr u32 CARTRIDGE_BLOCKS = 60000000 / BLOCK_SIZE;

constexpr int BUF_BLOCK = 2;                    // data buffer id for block transfers

// Sense bytes 4 and 5 taken together as a 16-bit word, byte 4 first.  The names are the ones the SunOS driver
// prints; the bits are those of the QIC-02 status bytes.  The driver also names NoDrive (0x2000, drive not
// selected) and Flaking (0x0010, marginal block); the model has no way to cause either, so they are never set.
enum : u16 {
	SS_NO_CART      = 0x4000,   // no cartridge in the drive
	SS_WRITE_PROT   = 0x1000,   // the cartridge is write protected
	SS_END_MEDIUM   = 0x0800,   // the physical end of the tape was reached
	SS_HARD_ERR     = 0x0400,   // a block could not be read or written
	SS_WRONG_BLOCK  = 0x0200,   // the block is not the right one or not the right size
	SS_FILE_MARK    = 0x0100,   // a file mark was met
	SS_INV_CMD      = 0x0040,   // the drive was given a command it does not have
	SS_NO_DATA      = 0x0020,   // the end of recorded data was met
	SS_BOT          = 0x0008,   // the tape is at the beginning of tape
	SS_GOT_RESET    = 0x0001,   // power-on or reset

	// The QIC-02 convention, not stated in the manual: bit 7 of each status byte is set when any other bit of that
	// byte is.  They are in sense byte 4 and byte 5.
	SS_EXC_BYTE4    = 0x8000,
	SS_BYTE4_BITS   = 0x7f00,
	SS_EXC_BYTE5    = 0x0080,
	SS_BYTE5_BITS   = 0x007f
};

// Not a name of the SCSI standard: hands the QIC-02 command in CDB byte 2 to the drive
constexpr u8 SC_QIC02_COMMAND = 0x0d;

// Sense byte 0, from the controller itself: the SASI "invalid command" code
constexpr u8 CE_INVALID_COMMAND = 0x20;

enum : u8 {
	XFER_NONE,
	XFER_READ,
	XFER_WRITE
};

} // anonymous namespace


DEFINE_DEVICE_TYPE(NSCSI_SYSGEN_SC4000, nscsi_sysgen_sc4000_device, "sysgen_sc4000", "Sysgen SC 4000 QIC tape controller")

nscsi_sysgen_sc4000_device::nscsi_sysgen_sc4000_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: nscsi_full_device(mconfig, NSCSI_SYSGEN_SC4000, tag, owner, clock)
	, m_image(*this, "image")
	, m_sequence_counter(0)
	, m_at_bot(true)
	, m_status(0)
	, m_blocks(0)
	, m_controller_error(0)
	, m_por(true)
	, m_xfer_op(XFER_NONE)
	, m_xfer_total(0)
	, m_xfer_done(0)
	, m_bus_rst(false)
{
}

void nscsi_sysgen_sc4000_device::device_add_mconfig(machine_config &config)
{
	SIMH_TAPE_IMAGE(config, m_image).set_interface("tape");
	m_image->set_capacity_callback(*this, FUNC(nscsi_sysgen_sc4000_device::tape_capacity));
}

u64 nscsi_sysgen_sc4000_device::tape_capacity(u64 image_size) const
{
	// A short image is the one cartridge with the rest of it blank; an image holding more than the cartridge could
	// is a full tape of its own length.  The length is in bytes of image file, which carries 8 bytes of framing
	// with each 512-byte block.
	return std::max<u64>(image_size, u64(CARTRIDGE_BLOCKS) * (BLOCK_SIZE + 8));
}

void nscsi_sysgen_sc4000_device::device_start()
{
	nscsi_full_device::device_start();

	m_sequence_counter = m_image->sequence_counter();
	m_buf = std::make_unique<u8[]>(BLOCK_SIZE);

	save_item(NAME(m_sequence_counter));
	save_item(NAME(m_at_bot));
	save_item(NAME(m_status));
	save_item(NAME(m_blocks));
	save_item(NAME(m_controller_error));
	save_item(NAME(m_por));
	save_pointer(NAME(m_buf), BLOCK_SIZE);
	save_item(NAME(m_xfer_op));
	save_item(NAME(m_xfer_total));
	save_item(NAME(m_xfer_done));
	save_item(NAME(m_bus_rst));
}

// Power-on: the cartridge is at the beginning of tape.
void nscsi_sysgen_sc4000_device::device_reset()
{
	nscsi_full_device::device_reset();
	m_bus_rst = false;
	m_sequence_counter = m_image->sequence_counter();
	if (tape())
		tape()->rewind(false);
	m_at_bot = true;
	controller_reset();
}

// The RST line of the bus reinitializes the controller (PS-21, 7.1.3).  The base class only returns its own bus
// state to idle then.  Inferred: the tape stays where it is.
void nscsi_sysgen_sc4000_device::scsi_ctrl_changed()
{
	const bool rst = m_scsi_bus->ctrl_r() & S_RST;
	nscsi_full_device::scsi_ctrl_changed();
	if (rst && !m_bus_rst)
		controller_reset();
	m_bus_rst = rst;
}

// Inferred from the QIC-02 power-on/reset status bit: the first REQUEST SENSE afterwards reports GotReset.  It is
// kept apart from the per-command status so that a command sent before that REQUEST SENSE does not lose it.
void nscsi_sysgen_sc4000_device::controller_reset()
{
	m_por = true;
	m_status = 0;
	m_blocks = 0;
	m_controller_error = 0;
	m_xfer_op = XFER_NONE;
}

// The controller has only 6-byte commands, whatever the opcode (PS-5, 4.1).  The base class would take other
// lengths for opcodes above 1Fh.
bool nscsi_sysgen_sc4000_device::scsi_command_done(uint8_t command, uint8_t length)
{
	return length == 6;
}

// Drop the transfer in progress.  Nothing in the manual leads here (there is no ATN line to send an abort
// message), but the base class may call it.
void nscsi_sysgen_sc4000_device::scsi_abort()
{
	nscsi_full_device::scsi_abort();
	m_xfer_op = XFER_NONE;
}

uint8_t nscsi_sysgen_sc4000_device::scsi_get_data(int id, int pos)
{
	if (id != BUF_BLOCK)
		return nscsi_full_device::scsi_get_data(id, pos);

	// Each block of a READ goes out in its own DATA IN phase.  The next block is read from the tape when the last
	// byte of this one is taken, so the tape position always matches what the initiator has been given, however
	// early it stops taking data.
	const u8 data = m_buf[pos];
	if (m_xfer_op == XFER_READ && u32(pos) == BLOCK_SIZE - 1)
		continue_read();
	return data;
}

void nscsi_sysgen_sc4000_device::scsi_put_data(int id, int pos, uint8_t data)
{
	if (id != BUF_BLOCK) {
		nscsi_full_device::scsi_put_data(id, pos, data);
		return;
	}

	if (m_xfer_op != XFER_WRITE) // the command ended already; ignore whatever the initiator still sends
		return;
	m_buf[pos % BLOCK_SIZE] = data;
	if ((pos % BLOCK_SIZE) == BLOCK_SIZE - 1)
		finish_block_out();
}

//////////////////////////////////////////////////////////////////////////////

// helpers

// A cartridge change is noticed the next time a command arrives.  Inferred: the new cartridge is at the beginning
// of tape.  The power-on/reset bit is not set: a QIC-02 drive sets it only for RESET and power-up (Archive Scorpion
// Maintenance Manual 20542-001, status byte 1).
void nscsi_sysgen_sc4000_device::check_tape_change()
{
	if (m_sequence_counter == m_image->sequence_counter())
		return;

	m_sequence_counter = m_image->sequence_counter();
	m_at_bot = true;
	m_xfer_op = XFER_NONE;
}

// The image can be unmounted or changed while a READ or WRITE is still moving blocks.  Inferred: that ends the
// command with no cartridge.
bool nscsi_sysgen_sc4000_device::cartridge_gone()
{
	if (tape() && m_sequence_counter == m_image->sequence_counter())
		return false;
	m_xfer_op = XFER_NONE;
	check_tape_change();
	finish(SS_NO_CART);
	return true;
}

// End a command.  With no status bits it succeeds; otherwise the bits are the QIC-02 status to report and the
// status byte is check condition.  blocks is what REQUEST SENSE reports as moved.
void nscsi_sysgen_sc4000_device::finish(u16 bits, u32 blocks)
{
	m_blocks = blocks;
	if (!bits) {
		scsi_status_complete(SS_GOOD);
		return;
	}
	LOG("    check condition: status=%04x blocks=%u\n", bits, blocks);
	m_status |= bits;
	scsi_status_complete(SS_CHECK_CONDITION);
}

void nscsi_sysgen_sc4000_device::report_media_error(const char *what, const std::exception &e, u32 blocks)
{
	osd_printf_error("%s FAILURE: nscsi_sysgen_sc4000_device: %s\n", what, e.what());
	m_xfer_op = XFER_NONE;
	finish(SS_HARD_ERR, blocks);
}

//////////////////////////////////////////////////////////////////////////////

// command dispatch

void nscsi_sysgen_sc4000_device::scsi_command()
{
	const u8 cmd = m_scsi_cmdbuf[0];
	LOG("command %s (%02x) lun=%d cdb %02x %02x %02x %02x %02x %02x\n", command_names[cmd], cmd, m_scsi_cmdbuf[1] >> 5,
			m_scsi_cmdbuf[0], m_scsi_cmdbuf[1], m_scsi_cmdbuf[2], m_scsi_cmdbuf[3], m_scsi_cmdbuf[4], m_scsi_cmdbuf[5]);

	check_tape_change();

	// REQUEST SENSE reports the status of the previous command and must not disturb it first
	if (cmd == SC_REQUEST_SENSE)
		return handle_request_sense();

	// Inferred: a new command starts with no exception bits and a block count of 0.  The power-on/reset bit
	// is the exception, it stays until a REQUEST SENSE has reported it.
	m_status = 0;
	m_blocks = 0;
	m_controller_error = 0;

	// Inferred: the LUN in CDB byte 1 bits 7:5 is ignored.  In ID mode the controller has its own bus ID and the
	// manual does not say which LUN it answers to (PS-3); the Sun driver sends the one from its unit number.
	switch (cmd) {
	case SC_TEST_UNIT_READY:
	case SC_REWIND:
	case SC_READ_6:
	case SC_WRITE_6:
	case SC_WRITE_FILEMARKS:
	case SC_SPACE:
	case SC_ERASE:
	case SC_QIC02_COMMAND:
		break;
	default:
		return reject_command();
	}

	// Every command that goes to the drive needs a cartridge
	if (!tape())
		return finish(SS_NO_CART);

	switch (cmd) {
	case SC_TEST_UNIT_READY:    return handle_test_unit_ready();
	case SC_REWIND:             return handle_rewind();
	case SC_READ_6:             return handle_read();
	case SC_WRITE_6:            return handle_write();
	case SC_WRITE_FILEMARKS:    return handle_write_file_mark();
	case SC_SPACE:              return handle_space();
	case SC_ERASE:              return handle_erase();
	case SC_QIC02_COMMAND:      return handle_qic02_command();
	}
}

// An opcode the controller does not have.  The manual does not say what happens; this is inferred from the SunOS
// 3.5 st driver, which sends INQUIRY and then REQUEST SENSE to find out what it is talking to.  It takes the
// controller for a Sysgen only if sense byte 0 is 20h and the drive's own illegal command bit (40h in byte 5) is
// clear, so the controller turns the command down itself and the drive never sees it.
void nscsi_sysgen_sc4000_device::reject_command()
{
	LOG("    unknown command rejected\n");
	m_controller_error = CE_INVALID_COMMAND;
	scsi_status_complete(SS_CHECK_CONDITION);
}

//////////////////////////////////////////////////////////////////////////////

// command handling

// REQUEST SENSE 03 (PS-7): the CDB has the fixed length 10h in byte 4.  Inferred: the 16 bytes are returned
// whatever the allocation length says.  The status is good.
//
// Sense bytes 0 to 3 are the disk controller's, 0 with no disk except that byte 0 tells of an unknown opcode (see
// reject_command()).  Bytes 6 to 12 are the retry and underrun counts and the disk blocks, all 0 here.  Bytes 4
// and 5 are the QIC-02 status of the last command, plus the state of the drive now: no cartridge, write protection
// and the beginning of tape are reported as they are, not as they were when some command failed.  Bytes 13 to 15
// are the blocks moved by the last tape operation.
// All of it is cleared after being reported (PS-7).
void nscsi_sysgen_sc4000_device::handle_request_sense()
{
	// Inferred: the allocation length in CDB byte 4 limits the transfer.  The manual shows only the value 16
	// (PS-7), but the Sun-3 boot PROM asks for 12 bytes from its tape controllers and goes wrong when more come
	// back.  A length of 0 is taken as 16.  Read it before the sense data overwrites the command buffer.
	const unsigned length = m_scsi_cmdbuf[4] ? std::min<unsigned>(m_scsi_cmdbuf[4], 16) : 16;

	// Inferred: a length below 12 is rejected with no data.  The Sun-2 rev 1.0F boot PROM probes with 11 bytes and
	// takes a full 11-byte reply as another kind of tape controller; every other host seen asks for 12 or more.
	if (length < 12) {
		LOG("    request sense length %u rejected\n", length);
		return finish(SS_INV_CMD);
	}

	u16 w = m_status;
	if (!tape()) {
		w |= SS_NO_CART;
	} else {
		if (tape()->is_read_only())
			w |= SS_WRITE_PROT;
		if (m_at_bot)
			w |= SS_BOT;
	}
	if (m_por)
		w |= SS_GOT_RESET;
	if (w & SS_BYTE4_BITS)
		w |= SS_EXC_BYTE4;
	if (w & SS_BYTE5_BITS)
		w |= SS_EXC_BYTE5;

	std::fill_n(m_scsi_cmdbuf, 16, 0);
	m_scsi_cmdbuf[0] = m_controller_error;
	put_u16be(&m_scsi_cmdbuf[4], w);
	put_u24be(&m_scsi_cmdbuf[13], m_blocks);
	LOG("    sense: status=%04x blocks=%u\n", w, m_blocks);

	m_status = 0;
	m_blocks = 0;
	m_controller_error = 0;
	m_por = false;

	scsi_data_in(SBUF_MAIN, length);
	scsi_status_complete(SS_GOOD);
}

// 0D: a QIC-02 command for the drive, in CDB byte 2.  Not in the pages held; inferred from the SunOS 3.2 and 3.5 st
// drivers, which send 26h (select the QIC-11 format) and 27h (QIC-24).  Both are legal only at the beginning of tape
// (Archive Scorpion Maintenance Manual 20542-001, 3.8.3 and 3.8.4).  On a 2/120 they first send E0h, which the
// drive does not have: a controller that lets it pass is taken for one that cannot change the format.  The image
// has no format, so selecting one has no effect here.
void nscsi_sysgen_sc4000_device::handle_qic02_command()
{
	switch (m_scsi_cmdbuf[2]) {
	case 0x26:
	case 0x27:
		return finish(m_at_bot ? 0 : SS_INV_CMD);
	default:
		return finish(SS_INV_CMD);
	}
}

// TEST UNIT READY 00: the cartridge is there, which was checked already
void nscsi_sysgen_sc4000_device::handle_test_unit_ready()
{
	finish(0);
}

// REWIND 01: to the beginning of tape.  CDB byte 5 bit 7 asks for a re-tension first; it has the same effect here.
void nscsi_sysgen_sc4000_device::handle_rewind()
{
	tape()->rewind(false);
	m_at_bot = true;
	finish(0);
}

// READ 08 (PS-9): the count is blocks in CDB bytes 2 to 4.  Byte 1 below the LUN is not defined in the manual
// and is ignored (inferred).  Blocks are sent until the count is met or something other than a block is found:
// a file mark, the end of recorded data or the end of the tape.  A count of 0 reads nothing (inferred).
void nscsi_sysgen_sc4000_device::handle_read()
{
	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0)
		return finish(0);

	m_xfer_op = XFER_READ;
	m_xfer_total = count;
	m_xfer_done = 0;
	continue_read();
}

// Reads one block and queues its DATA IN phase; scsi_get_data() calls this again after each block is taken
void nscsi_sysgen_sc4000_device::continue_read()
{
	if (cartridge_gone())
		return;

	m_at_bot = false;
	u16 bits;
	try {
		const auto [status, len] = tape()->read_block(m_buf.get(), BLOCK_SIZE);
		switch (status) {
		case tape_status::OK:
			// Inferred: a block that is not 512 bytes cannot be a block of this controller's
			bits = (len == BLOCK_SIZE) ? 0 : (SS_WRONG_BLOCK | SS_HARD_ERR);
			break;

		case tape_status::FILEMARK:
		case tape_status::FILEMARK_EW:
			// Inferred: the transfer ends with the blocks before the mark, and the tape is left after the mark
			bits = SS_FILE_MARK;
			break;

		case tape_status::EOD:
		case tape_status::EOD_EW:
			bits = SS_NO_DATA;
			break;

		case tape_status::EOM:
			// the physical end; the end of recorded data was not found first
			bits = SS_NO_DATA | SS_END_MEDIUM;
			break;

		default:
			bits = SS_HARD_ERR;
			break;
		}
	} catch (std::exception &e) {
		// The tape file refuses a record longer than a block; that is the wrong size as well as unreadable.
		// Inferred: the same goes for a damaged image.  The tape stays before the record.
		osd_printf_error("READ FAILURE: nscsi_sysgen_sc4000_device: %s\n", e.what());
		bits = SS_WRONG_BLOCK | SS_HARD_ERR;
	}

	if (bits) {
		m_xfer_op = XFER_NONE;
		return finish(bits, m_xfer_done);
	}

	m_xfer_done++;
	scsi_data_in(BUF_BLOCK, BLOCK_SIZE);
	if (m_xfer_done == m_xfer_total) {
		m_xfer_op = XFER_NONE;
		finish(0, m_xfer_done);
	}
}

// WRITE 0A (PS-11): the count is blocks in CDB bytes 2 to 4.  The blocks are written at the current position as
// they arrive, one DATA OUT phase each.  The manual states no rule about where writing is allowed (it says only
// that a new cartridge must be erased first), so inferred: writing anywhere is allowed, and what lies beyond
// the last block written is gone, as the tape file makes it.  A count of 0 writes nothing (inferred).
void nscsi_sysgen_sc4000_device::handle_write()
{
	if (tape()->is_read_only())
		return finish(SS_WRITE_PROT);

	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0)
		return finish(0);

	m_xfer_op = XFER_WRITE;
	m_xfer_total = count;
	m_xfer_done = 0;
	scsi_data_out(BUF_BLOCK, BLOCK_SIZE);
}

// A block of data from the initiator is complete: write it, then ask for the next
void nscsi_sysgen_sc4000_device::finish_block_out()
{
	if (cartridge_gone())
		return;

	m_at_bot = false;
	try {
		// the early warning (EW) is not modelled: the block is written
		if (tape()->write_block(m_buf.get(), BLOCK_SIZE) == tape_status::EOM) { // the block was not written
			m_xfer_op = XFER_NONE;
			return finish(SS_END_MEDIUM, m_xfer_done);
		}
	} catch (std::exception &e) {
		return report_media_error("WRITE", e, m_xfer_done);
	}

	m_xfer_done++;
	if (m_xfer_done == m_xfer_total) {
		m_xfer_op = XFER_NONE;
		finish(0, m_xfer_done);
	} else {
		scsi_data_out(BUF_BLOCK, BLOCK_SIZE);
	}
}

// WRITE FILE MARK 10: the SunOS driver sends a count of 1 in CDB byte 4.  The manual page is missing; inferred:
// the count is bytes 2 to 4 as for WRITE, and 0 writes no mark.
void nscsi_sysgen_sc4000_device::handle_write_file_mark()
{
	if (tape()->is_read_only())
		return finish(SS_WRITE_PROT);

	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);
	if (count == 0)
		return finish(0);

	m_at_bot = false;
	try {
		if (tape()->write_filemarks(count) == tape_status::EOM) // nothing was written
			return finish(SS_END_MEDIUM);
	} catch (std::exception &e) {
		return report_media_error("WRITE FILE MARK", e, 0);
	}
	finish(0);
}

// SPACE 11 (PS-13): forward only.  Code in CDB byte 1 bits 1:0: 0 blocks, 1 file marks, 3 to the end of
// recorded data (the count is ignored).  Code 2 is not described; inferred: an illegal command.  A count of 0
// does not move the tape (inferred).
//
// Not stated: where the tape is left after a file mark met while spacing blocks.  The manual says the mark is
// not skipped over, but the tape file always passes it, and so does READ here; the tape is left after the mark
// (inferred).  The blocks reported are the number of blocks or marks spaced over (inferred).
void nscsi_sysgen_sc4000_device::handle_space()
{
	const u8 code = m_scsi_cmdbuf[1] & 0x03;
	const u32 count = get_u24be(&m_scsi_cmdbuf[2]);

	if (code == 2)
		return finish(SS_INV_CMD);

	try {
		if (code == STC_END_OF_DATA) {
			m_at_bot = false;
			// the end of the tape before any end of recorded data: the end of recorded data was never written
			return finish(tape()->space_eod() == tape_status::OK ? 0 : (SS_END_MEDIUM | SS_NO_DATA));
		}

		if (count == 0)
			return finish(0);

		m_at_bot = false;
		const auto [status, done] = (code == STC_FILEMARKS) ? tape()->space_filemarks(count) : tape()->space_blocks(count);
		switch (status) {
		case tape_status::OK:
			return finish(0, done);

		case tape_status::FILEMARK:
		case tape_status::FILEMARK_EW:
			return finish(SS_FILE_MARK, done);

		case tape_status::EOD:
		case tape_status::EOD_EW:
			return finish(SS_NO_DATA, done);

		case tape_status::EOM:
			return finish(SS_NO_DATA | SS_END_MEDIUM, done);

		default:
			return finish(SS_HARD_ERR, done);
		}
	} catch (std::exception &e) {
		return report_media_error("SPACE", e, 0);
	}
}

// ERASE 19 (named in PS-13, CDB from the SunOS driver).  Not stated: how much it erases.  Inferred, as for the
// QIC-02 erase command: the whole cartridge, leaving the tape at the beginning.
void nscsi_sysgen_sc4000_device::handle_erase()
{
	if (tape()->is_read_only())
		return finish(SS_WRITE_PROT);

	try {
		// erase() works from the current position to the end and leaves the tape there
		tape()->rewind(false);
		tape()->erase(true);
		tape()->rewind(false);
	} catch (std::exception &e) {
		return report_media_error("ERASE", e, 0);
	}
	m_at_bot = true;
	finish(0);
}
