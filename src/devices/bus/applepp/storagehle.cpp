// license:BSD-3-Clause
// copyright-holders:Olivier Galibert, Adam Di Carlo
/***************************************************************************

  HLE emulation of Profile & Widget

  The protocol follows Apple's "ProFile Communications Protocol"
  (bitsavers apple/disk/profile/Profile_Communication_Protocol.pdf).
  Line levels are as the Lisa sees them through its non-inverting
  buffers (I/O board 050-4008 sheet 3): CMD/, PSTRB/ and CRES/ are
  active low, BSY low means the drive has a response or is working,
  OCD low means a drive is attached.

  Every exchange starts with a handshake: the host asserts CMD/, the
  drive puts a response byte on the bus and asserts BSY, the host
  answers $55 and releases CMD/, and the drive releases BSY once it is
  ready for the next step.  The responses are $01 (send the command
  bytes), $02 (read done, send status and block), $03, $04 or $05 (send
  the block to write, write and verify, or write and spare) and $06 (do
  the write).  Bytes move one per PSTRB/ pulse.  Details follow the 5 MB
  firmware 341-0080-B (disassembly by Patrick Schaefer, bitsavers
  apple/disk/profile/firmware) where the 10 MB one doesn't differ.

  Images are hard disk images with 532-byte sectors: the 20 tag bytes,
  then the 512 data bytes, as they go over the wire.  A 5 MB ProFile has
  9728 blocks: chdman createhd -o profile.chd -chs 152,4,16 -ss 532

  Not modelled: the power-on spin-up and scan (about 70 s with BSY
  held), seek, rotation and interleave timing (one fixed access time),
  sparing and the retry count, the spare table update on the first
  command, the separate read and write buffers behind $FFFFFE.

***************************************************************************/

#include "emu.h"
#include "storagehle.h"

#include <bit>

#define LOG_COMMAND (1U << 1)

#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(APPLEPP_PROFILE, applepp_profile_device, "profilehle", "Apple Profile drive HLE")
DEFINE_DEVICE_TYPE(APPLEPP_WIDGET,  applepp_widget_device,  "widgethle",  "Apple Widget drive HLE")

namespace {

// Inferred: the drive's Z8 answers the handshake in a few tens of
// microseconds, and a block access costs about half a revolution at
// 3600 rpm plus a short seek
const attotime RESPOND_TIME = attotime::from_usec(20);
const attotime ACCESS_TIME = attotime::from_msec(10);

}

applepp_storage_device::applepp_storage_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, type, tag, owner, clock),
	  device_applepp_interface(mconfig, *this),
	  m_image(*this, "image")
{
}

void applepp_storage_device::device_add_mconfig(machine_config &config)
{
	HARDDISK(config, m_image).set_device_load(FUNC(applepp_storage_device::image_load));
	m_image->set_device_unload(FUNC(applepp_storage_device::image_unload));
}

// Without an image there is no drive on the cable: OCD floats high
std::error_condition applepp_storage_device::image_load(device_image_interface &image)
{
	if(m_image->get_info().sectorbytes != BLOCK_SIZE)
		return image_error::INVALIDIMAGE;
	m_connector->pchk_set(0);
	return std::error_condition();
}

void applepp_storage_device::image_unload(device_image_interface &image)
{
	m_connector->pchk_set(1);
}

void applepp_storage_device::device_start()
{
	m_respond_timer = timer_alloc(FUNC(applepp_storage_device::respond), this);
	m_ready_timer = timer_alloc(FUNC(applepp_storage_device::ready), this);

	save_item(NAME(m_strb));
	save_item(NAME(m_rw));
	save_item(NAME(m_cmd));
	save_item(NAME(m_res));
	save_item(NAME(m_state));
	save_item(NAME(m_pd));
	save_item(NAME(m_out));
	save_item(NAME(m_response));
	save_item(NAME(m_nak));
	save_item(NAME(m_reset_status));
	save_item(NAME(m_index));
	save_item(NAME(m_count));
	save_item(NAME(m_command));
	save_item(NAME(m_buffer));

	m_strb = m_rw = m_cmd = m_res = 1;
	m_pd = 0;
	m_out = 0xff;
	std::fill(std::begin(m_buffer), std::end(m_buffer), 0);
}

void applepp_storage_device::device_reset()
{
	m_connector->pchk_set(m_image->exists() ? 0 : 1);
	m_connector->pbsy_set(1);
	present(0xff);

	m_respond_timer->enable(false);
	m_ready_timer->enable(false);
	m_state = IDLE;
	m_response = 0;
	m_nak = false;
	m_reset_status = false;
	m_index = m_count = 0;
	std::fill(std::begin(m_command), std::end(m_command), 0);
}

// Inferred: the drive drives PARITY/ for the bytes the host puts on the
// bus too (DR/W low), since the Lisa OS checks the parity latch after it
// writes
void applepp_storage_device::pd_w(u8 data)
{
	m_pd = data;
	if(!m_rw)
		m_connector->pparity_set((std::popcount(data) + 1) & 1);
}

void applepp_storage_device::prw_w(int level)
{
	if(m_rw == level)
		return;
	m_rw = level;

	// Back to driving the bus: the byte and its parity
	if(level)
		m_connector->pd_set(m_out);
}

void applepp_storage_device::present(u8 data)
{
	m_out = data;
	m_connector->pd_set(data);
}

void applepp_storage_device::pstrb_w(int level)
{
	if(m_strb == level)
		return;
	m_strb = level;

	// Bytes move at the end of the strobe: the host has written the
	// byte, or read the one on the bus
	if(!level || !m_res)
		return;

	switch(m_state) {
	case RECV_CMD:
		recv_command(m_pd);
		break;

	case RECV_DATA:
		// The firmware spots an overlong write by the fence bytes after
		// the buffer, which the 534th byte reaches
		if(m_index < BLOCK_SIZE)
			m_buffer[STATUS_SIZE + m_index] = m_pd;
		if(m_index < BLOCK_SIZE + 2)
			m_index++;
		break;

	case SEND_DATA:
		if(m_index + 1 < m_count)
			present(m_buffer[++m_index]);
		break;
	}
}

void applepp_storage_device::pcmd_w(int level)
{
	if(m_cmd == level)
		return;
	m_cmd = level;

	if(!m_res)
		return;

	if(!level) {
		// A drive still busy answers once it's done
		if(!m_ready_timer->enabled())
			start_handshake();

	} else if(m_state == HANDSHAKE) {
		m_respond_timer->enable(false);
		host_reply(m_pd);
	}
}

// Extra command bytes are ignored
void applepp_storage_device::recv_command(u8 data)
{
	if(m_index < 6)
		m_command[m_index++] = data;
}

void applepp_storage_device::host_reply(u8 data)
{
	if(data == 0x55)
		accept_response();
	else
		nak();
}

// Anything but $55 is a NAK: back to idle, which also drops the reset bit
// (SendState clears status byte 3)
void applepp_storage_device::nak()
{
	m_nak = true;
	m_reset_status = false;
	m_state = IDLE;
	m_ready_timer->adjust(RESPOND_TIME);
}

void applepp_storage_device::start_handshake()
{
	if(m_state == RECV_CMD)
		LOGMASKED(LOG_COMMAND, "command %02x %02x %02x %02x %02x %02x (%d bytes)\n",
				m_command[0], m_command[1], m_command[2], m_command[3], m_command[4], m_command[5], m_index);
	m_response = response();
	LOGMASKED(LOG_COMMAND, "response %02x\n", m_response);
	m_state = HANDSHAKE;
	m_respond_timer->adjust(RESPOND_TIME);
}

// The response depends on where the host is in the exchange
u8 applepp_storage_device::response()
{
	if(m_state == RECV_CMD) {
		switch(m_command[0]) {
		case 0x00: return 0x02; // read
		case 0x01: return 0x03; // write
		case 0x02: return 0x04; // write and verify
		case 0x03: return 0x05; // write and spare the block
		default:
			// An unknown command starts over (WarmStart2)
			logerror("unknown command %02x\n", m_command[0]);
			return 0x01;
		}
	} else if(m_state == RECV_DATA)
		return 0x06;
	else
		return 0x01;
}

void applepp_storage_device::send_status()
{
	m_state = SEND_DATA;
	m_index = 0;
	m_count = STATUS_SIZE;
}

void applepp_storage_device::pres_w(int level)
{
	if(m_res == level)
		return;
	m_res = level;

	// A reset after power-on is a warm start: the drive skips spin-up
	// and its scan, and reports the reset in the next status
	if(!level) {
		m_respond_timer->enable(false);
		m_ready_timer->enable(false);
		m_state = IDLE;
		m_nak = false;
		m_reset_status = true;
		m_connector->pbsy_set(1);
	}
}

TIMER_CALLBACK_MEMBER(applepp_storage_device::respond)
{
	present(m_response);
	m_connector->pbsy_set(0);
}

TIMER_CALLBACK_MEMBER(applepp_storage_device::ready)
{
	if(m_state == SEND_DATA)
		present(m_buffer[0]);
	m_connector->pbsy_set(1);
	if(!m_cmd && m_res)
		start_handshake();
}

void applepp_storage_device::accept_response()
{
	const u32 block = (m_command[1] << 16) | (m_command[2] << 8) | m_command[3];

	switch(m_response) {
	case 0x01:
		// A short command leaves the old bytes in place
		m_state = RECV_CMD;
		m_index = 0;
		m_ready_timer->adjust(RESPOND_TIME);
		break;

	case 0x02:
		// Accepting the command clears an earlier NAK
		m_nak = false;
		read_block(block);
		m_state = SEND_DATA;
		m_index = 0;
		m_count = STATUS_SIZE + BLOCK_SIZE;
		m_ready_timer->adjust(ACCESS_TIME);
		break;

	case 0x03:
	case 0x04:
	case 0x05:
		m_nak = false;
		m_index = 0;
		if(!tenmeg() && block != 0xfffffe && block >= blocks()) {
			// The 5 MB firmware drops a write to a bad block before the
			// data stage and just reports it
			set_status(0x00, 0x00, block == 0xffffff ? 0x00 : 0x40);
			send_status();
		} else
			m_state = RECV_DATA;
		// The drive seeks before it takes the data
		m_ready_timer->adjust(block == 0xfffffe ? RESPOND_TIME : ACCESS_TIME);
		break;

	case 0x06:
		write_block(block);
		send_status();
		m_ready_timer->adjust(ACCESS_TIME);
		break;
	}
}

// Status byte 1: bit 7 NAK received, bit 6 write aborted, bit 5 spare
// table updated, bit 0 failed.  Byte 3: bit 7 drive reset, bit 6 invalid
// block number.  Byte 4 counts retries.  (DefsProFile5RW.inc)
void applepp_storage_device::set_status(u8 s1, u8 s2, u8 s3)
{
	m_buffer[0] = s1 | (m_nak ? 0x80 : 0x00);
	m_buffer[1] = s2;
	m_buffer[2] = s3 | (m_reset_status ? 0x80 : 0x00);
	m_buffer[3] = 0;
	m_nak = false;
	m_reset_status = false;
}

u32 applepp_storage_device::blocks() const
{
	if(!m_image->exists())
		return 0;
	const auto &info = m_image->get_info();
	return info.cylinders * info.heads * info.sectors;
}

bool applepp_storage_device::tenmeg() const
{
	return blocks() > 9728;
}

void applepp_storage_device::read_block(u32 block)
{
	u8 *const data = m_buffer + STATUS_SIZE;

	// $FFFFFF is the spare table, $FFFFFE the drive's buffer as it is
	if(block == 0xffffff) {
		build_spare_table(data);
		set_status(0x00, 0x00, 0x00);
	} else if(block == 0xfffffe)
		set_status(0x00, 0x00, 0x00);
	else if(!m_image->exists())
		set_status(0x01, 0x00, 0x00);
	else if(block >= blocks())
		// Only the 10 MB firmware also flags the operation as failed
		set_status(tenmeg() ? 0x01 : 0x00, 0x00, 0x40);
	else if(!m_image->read(block, data))
		set_status(0x01, 0x00, 0x00);
	else
		set_status(0x00, 0x00, 0x00);
}

void applepp_storage_device::write_block(u32 block)
{
	// An overrun also rereads the spare table, hence bit 5
	if(m_index > BLOCK_SIZE + 1)
		set_status(0x61, 0x00, 0x00);
	else if(block == 0xfffffe)
		set_status(0x00, 0x00, 0x00);
	else if(!m_image->exists())
		set_status(0x01, 0x00, 0x00);
	else if(block >= blocks())
		set_status(0x01, 0x00, 0x40);
	else if(!m_image->write(block, m_buffer + STATUS_SIZE))
		set_status(0x01, 0x00, 0x00);
	else
		set_status(0x00, 0x00, 0x00);
}

// The spare table starts at the first byte of the block (Lisa OS
// PROFILEASM reads the block count at offset 18 of the stream).  It
// lives on the disk, written by the formatter: the 5 MB name is padded
// with blanks, the 10 MB one with NULs, and the map area after the
// header is $FF (profile5LLF.asm, profile10LLF).  The firmware writes
// its own revision into it.
void applepp_storage_device::build_spare_table(u8 *dest)
{
	const bool ten = tenmeg();
	const u32 count = blocks();

	std::fill_n(dest, BLOCK_SIZE, 0);
	std::fill_n(dest + 26, 200, 0xff);
	u8 *p = std::copy_n(ten ? "PROFILE 10M\0\0" : "PROFILE      ", 13, dest);
	*p++ = 0x00; // device number
	*p++ = 0x00;
	*p++ = ten ? 0x10 : 0x00;
	*p++ = ten ? 0x04 : 0x03; // firmware revision, 4.04 or 3.98
	*p++ = ten ? 0x04 : 0x98;
	*p++ = count >> 16;
	*p++ = count >> 8;
	*p++ = count;
	*p++ = BLOCK_SIZE >> 8;
	*p++ = BLOCK_SIZE & 0xff;
	*p++ = 0x20; // spares
	*p++ = 0x00; // spares allocated
	*p++ = 0x00; // bad blocks
	// Both lists are empty: their FF FF FF ends are in the $FF fill
}

applepp_profile_device::applepp_profile_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: applepp_storage_device(mconfig, APPLEPP_PROFILE, tag, owner, clock)
{
}

/***************************************************************************

  Widget

  Apple's "Widget Firmware Specification" 1.0 (Oct 1983) and 2.0 (May
  1984), and the controller source listing ("Widget-10: System-Code: Rev
  1-A.4.2", Dec 1983; bitsavers apple/disk/widget).  The Widget keeps the
  ProFile's lines and handshake and its read, write and write-verify
  commands ($00-$02), and adds two kinds of command whose first byte has
  the type in its high nibble and the count of the bytes that follow in
  its low nibble, the last of them a check byte, the complement of the
  sum of the others:

    $1n  diagnostic: instruction byte, parameters; the response is the
         instruction plus 2
    $2n  system: multi-block read $26 $00 count block, write $26 $01
         count block (the data follows the command bytes at once), and
         write-verify $25 $02 block

  A multi-block read answers $22 for each block, then $01; a write
  answers $23 for each block taken, then $27 (or $A3 after an error)
  before the status.  The host frees the controller by answering $69
  instead of $55, as the Lisa OS does at the end of a multi-block read
  and on a response it didn't expect.  A command the controller can't
  take aborts it: back to $01, with bit 0 of status bytes 1 and 2 set.

  Block $FFFFFF is the identity, $FFFFFE the spare table (the other way
  round from a ProFile).  A Widget-10 has 19456 blocks:
  chdman createhd -o widget.chd -chs 512,2,19 -ss 532

  Not modelled: the diagnostic read, header read and write by physical
  address, formatting, the spare table on the disk (it's made up on each
  read, and a write is dropped), the servo.

***************************************************************************/

namespace {

// Abort codes, the caller's address in the controller (FS 2.0 p43-44)
constexpr u16 ABORT_CHECKBYTE = 0x1204;
constexpr u16 ABORT_HOST_NAK = 0x02ea;
constexpr u16 ABORT_BAD_BLOCK = 0x21e7;

}

applepp_widget_device::applepp_widget_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: applepp_storage_device(mconfig, APPLEPP_WIDGET, tag, owner, clock)
{
}

void applepp_widget_device::device_start()
{
	applepp_storage_device::device_start();

	save_item(NAME(m_sys));
	save_item(NAME(m_left));
	save_item(NAME(m_lba));
	save_item(NAME(m_last_lba));
	save_item(NAME(m_sys_failed));
	save_item(NAME(m_abort_code));
	save_item(NAME(m_seek));
}

void applepp_widget_device::device_reset()
{
	applepp_storage_device::device_reset();

	m_sys = SYS_NONE;
	m_left = 0;
	m_lba = m_last_lba = 0;
	m_sys_failed = false;
	m_abort_code = 0;
	std::fill(std::begin(m_seek), std::end(m_seek), 0);
}

// The bytes a command takes, the first one included.  The controller
// decodes the first four bytes of a ProFile command and ignores the rest.
u8 applepp_widget_device::command_length() const
{
	switch(m_command[0] >> 4) {
	case 0x0: return 6;
	case 0x1:
	case 0x2: return (m_command[0] & 0x0f) + 1;
	default:  return 1;
	}
}

bool applepp_widget_device::command_valid() const
{
	const u8 length = command_length();
	if(length > std::size(m_command) || m_index < length)
		return false;
	u8 sum = 0;
	for(unsigned i = 0; i != length; i++)
		sum += m_command[i];
	return sum == 0xff;
}

void applepp_widget_device::recv_command(u8 data)
{
	if(!m_index || m_index < command_length()) {
		if(m_index < std::size(m_command))
			m_command[m_index] = data;
		m_index++;
	} else if(m_command[0] == 0x26 && m_command[1] == 0x01) {
		// A multi-block write's first block follows the command bytes
		m_state = RECV_DATA;
		m_buffer[STATUS_SIZE] = data;
		m_index = 1;
	}
}

u8 applepp_widget_device::abort(u16 code)
{
	logerror("abort %04x, command %02x %02x\n", code, m_command[0], m_command[1]);
	set_status(0x01, 0x01, 0x00);
	m_abort_code = code;
	m_sys = SYS_NONE;
	return 0x01;
}

u8 applepp_widget_device::response()
{
	if(m_state == RECV_CMD) {
		switch(m_command[0] >> 4) {
		case 0x0:
			if(m_command[0] > 0x02)
				return abort(0);
			return m_command[0] + 2;

		case 0x1:
			if(!command_valid())
				return abort(ABORT_CHECKBYTE);
			if(m_command[1] > 0x13)
				return abort(0);
			if(m_command[1] == 0x07) {
				// Soft_Reset doesn't answer; inferred: it comes back as
				// from a reset, ready for a command
				m_reset_status = true;
				m_nak = false;
				return 0x01;
			}
			return m_command[1] + 2;

		case 0x2:
			if(!command_valid())
				return abort(ABORT_CHECKBYTE);
			if(m_command[0] == 0x26 && m_command[1] == 0x00 && m_command[2]) {
				m_sys = SYS_READ;
				m_left = m_command[2];
				m_lba = (m_command[3] << 16) | (m_command[4] << 8) | m_command[5];
				return 0x22;
			}
			if(m_command[0] == 0x25 && m_command[1] == 0x02)
				return 0x24;
			return abort(0);

		default:
			// FreeProcess as a command byte ($Fx)
			m_sys = SYS_NONE;
			return 0x01;
		}
	}

	if(m_state == RECV_DATA) {
		if(m_sys == SYS_NONE && m_command[0] == 0x26 && m_command[1] == 0x01) {
			if(!command_valid())
				return abort(ABORT_CHECKBYTE);
			if(!m_command[2])
				return abort(0);
			m_sys = SYS_WRITE;
			m_left = m_command[2];
			m_lba = (m_command[3] << 16) | (m_command[4] << 8) | m_command[5];
		}
		// Inferred: a write that failed is reported at the next
		// handshake, even with more blocks sent
		if(m_sys == SYS_WRITE_END)
			return m_sys_failed ? 0xa3 : 0x27;
		if(m_sys == SYS_WRITE)
			return 0x23;
		return 0x06;
	}

	if(m_sys == SYS_READ && m_left)
		return 0x22;
	if(m_sys == SYS_WRITE_END)
		return m_sys_failed ? 0xa3 : 0x27;
	m_sys = SYS_NONE;
	return 0x01;
}

void applepp_widget_device::host_reply(u8 data)
{
	if(data == 0x55)
		accept_response();
	else if(data == 0x69) {
		// FreeProcess: the host is done with the controller
		m_sys = SYS_NONE;
		m_state = IDLE;
		m_ready_timer->adjust(RESPOND_TIME);
	} else {
		m_sys = SYS_NONE;
		m_abort_code = ABORT_HOST_NAK;
		nak();
	}
}

void applepp_widget_device::accept_response()
{
	u8 *const data = m_buffer + STATUS_SIZE;
	const u8 type = m_command[0] >> 4;

	// The ProFile commands and the handshakes they share
	if(type == 0x0 || m_response == 0x01 || m_response == 0x06) {
		if(m_response == 0x06 && m_command[0] == 0x25) {
			// Sys_WrVer's block number starts a byte later
			m_last_lba = (m_command[2] << 16) | (m_command[3] << 8) | m_command[4];
			write_block(m_last_lba);
			send_status();
			m_ready_timer->adjust(ACCESS_TIME);
		} else if(m_response == 0x06 && m_command[0] == 0x16) {
			// Write_SpareTable: the table isn't kept
			set_status(0x00, 0x00, 0x00);
			send_status();
			m_ready_timer->adjust(ACCESS_TIME);
		} else {
			if(type == 0x0)
				m_last_lba = (m_command[1] << 16) | (m_command[2] << 8) | m_command[3];
			applepp_storage_device::accept_response();
		}
		return;
	}

	m_nak = false;
	switch(m_response) {
	case 0x22:
		m_last_lba = m_lba;
		read_block(m_lba++);
		// The controller stops a multi-block read at an error
		m_left = (m_buffer[0] & 0x01) ? 0 : m_left - 1;
		m_state = SEND_DATA;
		m_index = 0;
		m_count = STATUS_SIZE + BLOCK_SIZE;
		m_ready_timer->adjust(ACCESS_TIME);
		return;

	case 0x23:
		m_last_lba = m_lba;
		write_block(m_lba++);
		if(m_buffer[0] & 0x01) {
			m_sys = SYS_WRITE_END;
			m_sys_failed = true;
		} else if(!--m_left) {
			m_sys = SYS_WRITE_END;
			m_sys_failed = false;
		}
		// The status goes out only at the end
		m_state = RECV_DATA;
		m_index = 0;
		m_ready_timer->adjust(ACCESS_TIME);
		return;

	case 0x24:
		m_state = RECV_DATA;
		m_index = 0;
		m_ready_timer->adjust(ACCESS_TIME);
		return;

	case 0x27:
	case 0xa3:
		m_sys = SYS_NONE;
		send_status();
		m_ready_timer->adjust(RESPOND_TIME);
		return;
	}

	// Diagnostic commands: the instruction is the response less 2
	switch(m_command[1]) {
	case 0x00: // Read_ID
		std::fill_n(data, BLOCK_SIZE, 0);
		build_id(data);
		set_status(0x00, 0x00, 0x00);
		m_state = SEND_DATA;
		m_index = 0;
		m_count = STATUS_SIZE + BLOCK_SIZE;
		break;

	case 0x01: // Read_Controller_Status
		controller_status(m_command[2]);
		send_status();
		break;

	case 0x02: // Read_Servo_Status: a servo with nothing to report
		std::fill_n(m_buffer, STATUS_SIZE, 0);
		send_status();
		break;

	case 0x04: // Send_Seek
		std::copy_n(m_command + 2, 4, m_seek);
		set_status(0x00, 0x00, 0x00);
		send_status();
		break;

	case 0x0d: // Read_SpareTable
		build_widget_spare_table(data);
		set_status(0x00, 0x00, 0x00);
		m_state = SEND_DATA;
		m_index = 0;
		m_count = STATUS_SIZE + BLOCK_SIZE;
		break;

	case 0x0e: // Write_SpareTable: the table follows
		m_state = RECV_DATA;
		m_index = 0;
		break;

	case 0x11: // Read_Abort_Status: the status, then 16 bytes of
		// registers, the abort's caller at 14 and 15
		std::fill_n(data, 16, 0);
		data[14] = m_abort_code >> 8;
		data[15] = m_abort_code;
		m_state = SEND_DATA;
		m_index = 0;
		m_count = STATUS_SIZE + 16;
		break;

	case 0x09: // Diag_Read
	case 0x0a: // Diag_ReadHeader
	case 0x0b: // Diag_Write
		logerror("diagnostic %02x not modelled\n", m_command[1]);
		set_status(0x01, 0x00, 0x00);
		send_status();
		break;

	default:
		// Servo command, restore, recovery, park, auto offset, format,
		// spare table init, servo reset and scan: nothing to do here
		set_status(0x00, 0x00, 0x00);
		send_status();
		break;
	}
	m_ready_timer->adjust(ACCESS_TIME);
}

// The four bytes a Read_Controller_Status request returns in place of the
// status (FS 2.0 p9-16); the internal and register states read as idle
void applepp_widget_device::controller_status(u8 request)
{
	switch(request) {
	case 0x00: // Standard_Status: the last one
		break;
	case 0x01: // Last_Logical_Block
		m_buffer[0] = 0;
		m_buffer[1] = m_last_lba >> 16;
		m_buffer[2] = m_last_lba >> 8;
		m_buffer[3] = m_last_lba;
		break;
	case 0x02: // Current_Seek_Address
	case 0x07: // Last_Seek_Address
		std::copy_n(m_seek, 4, m_buffer);
		break;
	case 0x03: // Current_Cylinder
		m_buffer[0] = m_seek[0];
		m_buffer[1] = m_seek[1];
		m_buffer[2] = m_buffer[3] = 0;
		break;
	default:
		std::fill_n(m_buffer, STATUS_SIZE, 0);
		break;
	}
}

void applepp_widget_device::read_block(u32 block)
{
	u8 *const data = m_buffer + STATUS_SIZE;

	if(block == 0xffffff) {
		std::fill_n(data, BLOCK_SIZE, 0);
		build_id(data);
		set_status(0x00, 0x00, 0x00);
	} else if(block == 0xfffffe) {
		build_widget_spare_table(data);
		set_status(0x00, 0x00, 0x00);
	} else {
		applepp_storage_device::read_block(block);
		if(block >= blocks())
			m_abort_code = ABORT_BAD_BLOCK;
	}
}

// Neither special block takes a write
void applepp_widget_device::write_block(u32 block)
{
	if(block >= 0xfffffe && m_index <= BLOCK_SIZE + 1) {
		set_status(0x01, 0x00, 0x40);
		m_abort_code = ABORT_BAD_BLOCK;
	} else
		applepp_storage_device::write_block(block);
}

// Device_ID (FS 2.0 p7-8), with the values a Widget-10 with firmware $1A45
// returns (dump in LisaEm's dc42-to-raw.c): two spares in use, holding the
// spare table, then format offset 0 and interleave 1
void applepp_widget_device::build_id(u8 *dest)
{
	const u32 count = blocks();
	static const u8 tail[] = {
		0x00, 0x01, 0x00,       // device type: Widget, 10 MB, system code
		0x1a, 0x45,             // firmware revision
		0x00, 0x00, 0x00,       // blocks, below
		0x02, 0x14,             // bytes per block
		0x02, 0x02,             // cylinders
		0x02,                   // heads
		0x13,                   // sectors per track
		0x00, 0x00, 0x4c,       // spares
		0x00, 0x00, 0x02,       // spares in use
		0x00, 0x00, 0x00,       // bad blocks
		0x00, 0x01, 0x80, 0x80  // from the spare table: offset, interleave
	};
	u8 *p = std::copy_n("Widget-10    ", 13, dest);
	p = std::copy(std::begin(tail), std::end(tail), p);
	dest[0x12] = count >> 16;
	dest[0x13] = count >> 8;
	dest[0x14] = count;
}

// The spare table (FS 2.0 p29-31) of a freshly formatted drive: nothing
// spared, interleave 1.  The Lisa OS checks the interleave and the start
// of the soft interleave map ($000C0511 at 454, PROFILEASM W_IMAP); the
// rest of the map is inferred from it, a step of 12 sectors of 19
void applepp_widget_device::build_widget_spare_table(u8 *dest)
{
	static const u8 fence[] = { 0xf0, 0x78, 0x3c, 0x1e };

	std::fill_n(dest, BLOCK_SIZE, 0);
	std::copy(std::begin(fence), std::end(fence), dest);
	dest[0x009] = 1;                     // format interleave
	std::fill_n(dest + 0x00a, 128, 0x80); // empty hash chains
	dest[0x08a] = 2;                     // spares in use
	for(unsigned i = 0; i != 19; i++)
		dest[0x1c6 + i] = (i * 12) % 19;
	// Inferred: the checksum covers everything before it
	u16 sum = 0;
	for(unsigned i = 0; i != 0x1d9; i++)
		sum += dest[i];
	dest[0x1d9] = sum >> 8;
	dest[0x1da] = sum;
	std::copy(std::begin(fence), std::end(fence), dest + 0x1db);
	std::copy(std::begin(fence), std::end(fence), dest + 0x200);
}
