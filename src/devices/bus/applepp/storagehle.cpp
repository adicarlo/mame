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

#include "multibyte.h"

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
  1-A.4.2", Dec 1983; bitsavers apple/disk/widget/firmware/code).  The
  Widget keeps the ProFile's lines and handshake and its read, write and
  write-verify commands ($00-$02), and adds two kinds of command whose
  first byte has the type in its high nibble and the count of the bytes
  that follow in its low nibble, the last of them a check byte, the
  complement of the sum of the others:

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

  The image is the disk as the controller lays it out: 514 cylinders, 2
  heads, 19 sectors a track, each sector the 6-byte header (cylinder,
  head << 6 | sector, then the complement of the three) and the 532-byte
  block, kept in the order the sectors pass the heads:
  chdman createhd -o widget.chd -chs 514,2,19 -ss 538
  A new image is an unformatted drive: no headers and no spare table,
  so only the diagnostic commands work until Format_Track has been run
  over every track and Init_SpareTable has written the table.

  Of the 19532 physical blocks (cylinder * 38 + head * 19 + sector
  index) every 256th is a spare and the rest hold the 19456 logical
  blocks in order (CnvrtLogical, SrchSpTabl).  A track's sector index
  goes through the interleave map in the spare table to the sector
  number in the header.  The spare table lives in two spare blocks,
  found at power-on by their fences and checksum, the newer by its run
  number, and rewritten with the next run number whenever it changes.
  Block $FFFFFF is the identity, $FFFFFE the spare table (the other way
  round from a ProFile).

  Not modelled: media errors, and with them sparing, bad blocks and the
  retry count; rotation, so the sector order on a track and the format
  offset only decide which header a header read finds; the servo; the
  self-test besides the spare table search, and its time with BSY held.

***************************************************************************/

namespace {

// Abort codes, the caller's address in the controller (FS 2.0 p43-44,
// FS 1.0 appendix C)
constexpr u16 ABORT_CHECKBYTE = 0x1204;
constexpr u16 ABORT_SELFTEST = 0x1216;
constexpr u16 ABORT_HOST_NAK = 0x02ea;
constexpr u16 ABORT_BAD_BLOCK = 0x21e7;
constexpr u16 ABORT_MAP = 0x18a8;
constexpr u16 ABORT_RESTORE = 0x1b5f;
constexpr u16 ABORT_SERVO = 0x2688;
constexpr u16 ABORT_SPARE_WRITE = 0x2483;
constexpr u16 ABORT_SPARE_FIND = 0x2493;

// Widget-10 (Defs2 W_10MB)
constexpr unsigned CYLINDERS = 514, HEADS = 2, SECTORS = 19;
constexpr u32 MAX_LOGICAL = 0x4bff;
constexpr unsigned SPARES = 76;
constexpr unsigned PARK_CYLINDER = 0x235;
constexpr unsigned HEADER_SIZE = 6;
constexpr u8 FORMAT_FILL = 0xc6; // Zero_Fmt

// The spare table (Defs2 SpareArray)
constexpr unsigned SPR_STAMP = 0x004, SPR_OFFSET = 0x008, SPR_INTERLEAVE = 0x009, SPR_HEADPTR = 0x00a;
constexpr unsigned SPR_BAD = 0x08b, SPR_BITMAP = 0x08c, SPR_HEAP = 0x096;
constexpr unsigned SPR_MAP = 0x1c6, SPR_CHECKSUM = 0x1d9, SPR_FENCE2 = 0x1db, SPR_LENGTH = 0x1df;
constexpr unsigned SPR_BLOCKID = 512;

// The logical numbers the two copies are filed under (Spr(0), Spr(1))
constexpr u32 SPR_BLOCKS[2] = { 0x001955, 0x0032aa };

// Heap elements: status, two token bytes, next.  The status has the end
// of chain, used, useable and spare (else bad block) bits and the type.
constexpr u8 E_NIL = 0x80, E_USED = 0x40, E_USEABLE = 0x20, E_SPARE = 0x10, E_TYPE = 0x0e;
constexpr u8 T_USER = 0x02, T_SPRTBL = 0x08;

const u8 PASSWORD[4] = { 0xf0, 0x78, 0x3c, 0x1e };

// Format_Track's interleave parameter 0-6 as a step in sectors (Format
// InterTable, 10 MB); Init_SprTbl's default map steps by Map_Dflt
const u8 INTERLEAVE[7] = { 2, 1, 7, 10, 8, 13, 3 };
constexpr u8 MAP_DEFAULT = 0x0c;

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
	save_item(NAME(m_cylinder));
	save_item(NAME(m_head));
	save_item(NAME(m_sector));
	save_item(NAME(m_recovery));
	save_item(NAME(m_selftest));
	save_item(NAME(m_spare));

	m_cylinder = 0;
	m_head = m_sector = 0;
	m_recovery = true;
	m_selftest = 0x01;
	std::fill(std::begin(m_spare), std::end(m_spare), 0);
}

// A Lisa reset reaches the drive only as CRES/; the drive keeps its
// spare table and self-test result
void applepp_widget_device::device_reset()
{
	applepp_storage_device::device_reset();

	m_sys = SYS_NONE;
	m_left = 0;
	m_lba = m_last_lba = 0;
	m_sys_failed = false;
	m_abort_code = 0;
}

std::error_condition applepp_widget_device::image_load(device_image_interface &image)
{
	const auto &info = m_image->get_info();
	if(info.sectorbytes != HEADER_SIZE + BLOCK_SIZE || info.cylinders != CYLINDERS || info.heads != HEADS || info.sectors != SECTORS)
		return image_error::INVALIDIMAGE;
	m_connector->pchk_set(0);
	power_on();
	return std::error_condition();
}

// What the controller does after a power reset or Soft_Reset that the
// host can see: it looks for the spare table and, finding one, writes it
// back with the next run number (Load_SprTbl; FS 1.0 p51 self-test step
// 7, "find both spare tables and write verify them")
void applepp_widget_device::power_on()
{
	m_cylinder = 0;
	m_head = m_sector = 0;
	m_recovery = true;
	m_reset_status = true;
	m_selftest = load_spare_table() ? 0x00 : 0x01;
	if(!m_selftest)
		update_spare_table();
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

bool applepp_widget_device::password_ok(unsigned offset) const
{
	return std::equal(std::begin(PASSWORD), std::end(PASSWORD), m_command + offset);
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
		const u8 type = m_command[0] >> 4;

		// With the self-test failed only the diagnostic commands run
		// (Start_Command)
		if((type == 0x0 || type == 0x2) && m_selftest)
			return abort(ABORT_SELFTEST);

		switch(type) {
		case 0x0: {
			if(m_command[0] > 0x02)
				return abort(0);
			const u32 block = (m_command[1] << 16) | (m_command[2] << 8) | m_command[3];
			// Get_Type: past the last block only the two special
			// blocks, and only to read
			if(block > MAX_LOGICAL && (m_command[0] || block < 0xfffffe)) {
				set_status(0x01, 0x01, 0x40);
				m_abort_code = ABORT_BAD_BLOCK;
				return 0x01;
			}
			return m_command[0] + 2;
		}

		case 0x1:
			if(!command_valid())
				return abort(ABORT_CHECKBYTE);
			return diagnostic_response();

		case 0x2: {
			if(!command_valid())
				return abort(ABORT_CHECKBYTE);
			if(m_command[0] == 0x26 && m_command[1] == 0x00 && m_command[2]) {
				m_sys = SYS_READ;
				m_left = m_command[2];
				m_lba = (m_command[3] << 16) | (m_command[4] << 8) | m_command[5];
				if(m_lba > MAX_LOGICAL)
					return abort(ABORT_BAD_BLOCK);
				return 0x22;
			}
			if(m_command[0] == 0x25 && m_command[1] == 0x02) {
				if(((m_command[2] << 16) | (m_command[3] << 8) | m_command[4]) > MAX_LOGICAL)
					return abort(ABORT_BAD_BLOCK);
				return 0x24;
			}
			return abort(0);
		}

		default:
			// FreeProcess as a command byte ($Fx)
			m_sys = SYS_NONE;
			return 0x01;
		}
	}

	if(m_state == RECV_DATA) {
		if(m_sys == SYS_NONE && m_command[0] == 0x26 && m_command[1] == 0x01) {
			if(m_selftest)
				return abort(ABORT_SELFTEST);
			if(!command_valid())
				return abort(ABORT_CHECKBYTE);
			m_lba = (m_command[3] << 16) | (m_command[4] << 8) | m_command[5];
			if(!m_command[2] || m_lba > MAX_LOGICAL)
				return abort(m_command[2] ? ABORT_BAD_BLOCK : 0);
			m_sys = SYS_WRITE;
			m_left = m_command[2];
		}
		// Inferred: a write that failed is reported at the next
		// handshake, even with more blocks sent
		if(m_sys == SYS_WRITE_END)
			return m_sys_failed ? 0xa3 : 0x27;
		if(m_sys == SYS_WRITE)
			return 0x23;

		// The diagnostic writes act on the data once it's all in
		if(m_command[0] == 0x16 && m_command[1] == 0x0e) {
			// Write_SpareTable: the table is taken as it comes, the run
			// number counts on from the host's
			if(!password_ok(2))
				return abort(0);
			std::copy_n(m_buffer + STATUS_SIZE, SPR_LENGTH, m_spare);
			if(!update_spare_table())
				return 0x01;
		}
		return 0x06;
	}

	if(m_sys == SYS_READ && m_left)
		return 0x22;
	if(m_sys == SYS_WRITE_END)
		return m_sys_failed ? 0xa3 : 0x27;
	m_sys = SYS_NONE;
	return 0x01;
}

// The commands that change the drive's state do it before they answer
u8 applepp_widget_device::diagnostic_response()
{
	switch(m_command[1]) {
	case 0x04: // Send_Seek: no range check, a cylinder the heads can't
		// reach is a servo error
		m_cylinder = (m_command[2] << 8) | m_command[3];
		m_head = m_command[4] ? 1 : 0;
		m_sector = m_command[5];
		if(m_cylinder > PARK_CYLINDER) {
			set_status(0x03, 0x01, 0x00);
			m_abort_code = ABORT_SERVO;
			return 0x01;
		}
		break;

	case 0x05: // Send_Restore: data or format recal
		if(m_command[2] != 0x40 && m_command[2] != 0x70)
			return abort(ABORT_RESTORE);
		break;

	case 0x06: // Set_Recovery
		m_recovery = m_command[2] != 0;
		break;

	case 0x07: // Soft_Reset: as from power on, no answer; inferred: it
		// comes back ready for a command
		power_on();
		m_nak = false;
		m_sys = SYS_NONE;
		return 0x01;

	case 0x0f: { // Format_Track offset interleave password
		if(!password_ok(4))
			return abort(0);
		if(m_command[3] > 6)
			return abort(0);
		format_track(m_command[2], INTERLEAVE[m_command[3]]);
		break;
	}

	case 0x10: // Init_SpareTable offset interleave password
		if(!password_ok(4))
			return abort(0);
		init_spare_table(m_command[2], m_command[3]);
		if(!update_spare_table())
			return 0x01;
		break;

	case 0x13: // Scan: needs the spare table
		if(m_selftest)
			return abort(ABORT_SELFTEST);
		break;
	}

	if(m_command[1] > 0x13)
		return abort(0);
	return m_command[1] + 2;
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

void applepp_widget_device::send_block()
{
	m_state = SEND_DATA;
	m_index = 0;
	m_count = STATUS_SIZE + BLOCK_SIZE;
}

void applepp_widget_device::accept_response()
{
	u8 *const data = m_buffer + STATUS_SIZE;
	const u8 type = m_command[0] >> 4;

	// The ProFile commands and the handshakes everything shares
	if(type == 0x0 || m_response == 0x01 || m_response == 0x06) {
		if(m_response == 0x06 && m_command[0] == 0x25) {
			// Sys_WrVer's block number starts a byte later
			m_last_lba = (m_command[2] << 16) | (m_command[3] << 8) | m_command[4];
			write_block(m_last_lba);
			send_status();
			m_ready_timer->adjust(ACCESS_TIME);
		} else if(m_response == 0x06 && m_command[0] == 0x16) {
			// Write_SpareTable, done before the answer
			set_status(0x00, 0x00, 0x00);
			send_status();
			m_ready_timer->adjust(ACCESS_TIME);
		} else if(m_response == 0x06 && m_command[0] == 0x12) {
			// Diag_Write at the last seek address
			physical_status(access(m_cylinder, m_head, m_sector, true));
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
		m_left = ((m_buffer[0] & 0x01) || m_lba > MAX_LOGICAL) ? 0 : m_left - 1;
		send_block();
		m_ready_timer->adjust(ACCESS_TIME);
		return;

	case 0x23:
		m_last_lba = m_lba;
		write_block(m_lba++);
		if(m_buffer[0] & 0x01) {
			m_sys = SYS_WRITE_END;
			m_sys_failed = true;
		} else if(!--m_left || m_lba > MAX_LOGICAL) {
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
		build_id(data);
		set_status(0x00, 0x00, 0x00);
		send_block();
		break;

	case 0x01: // Read_Controller_Status
		controller_status(m_command[2]);
		send_status();
		break;

	case 0x02: // Read_Servo_Status: a servo with nothing to report
		std::fill_n(m_buffer, STATUS_SIZE, 0);
		send_status();
		break;

	case 0x09: // Diag_Read at the last seek address
		physical_status(access(m_cylinder, m_head, m_sector, false));
		send_block();
		break;

	case 0x0a: // Diag_ReadHeader: the header, the gap and the block
		read_header(m_command[2]);
		set_status(0x00, 0x00, 0x00);
		m_state = SEND_DATA;
		m_index = 0;
		m_count = STATUS_SIZE + HEADER_SIZE + 7 + BLOCK_SIZE + 2;
		break;

	case 0x0b: // Diag_Write: the block follows
	case 0x0e: // Write_SpareTable: the table follows
		m_state = RECV_DATA;
		m_index = 0;
		break;

	case 0x0d: // Read_SpareTable
		spare_block(data);
		set_status(0x00, 0x00, 0x00);
		send_block();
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

	default:
		// Seek, restore, recovery, park, auto offset, format, spare
		// table init, servo, scan: done, or nothing for a model to do
		set_status(0x00, 0x00, 0x00);
		send_status();
		break;
	}
	m_ready_timer->adjust(ACCESS_TIME);
}

// The four bytes a Read_Controller_Status request returns in place of the
// status (FS 2.0 p9-16)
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
		m_buffer[0] = m_cylinder >> 8;
		m_buffer[1] = m_cylinder;
		m_buffer[2] = m_head;
		m_buffer[3] = m_sector;
		break;
	case 0x03: // Current_Cylinder
		m_buffer[0] = m_cylinder >> 8;
		m_buffer[1] = m_cylinder;
		m_buffer[2] = m_buffer[3] = 0;
		break;
	case 0x05: // State_Registers: byte 1 is the self-test result, bit 0
		// no spare table found
		m_buffer[0] = 0;
		m_buffer[1] = m_selftest;
		m_buffer[2] = m_buffer[3] = 0;
		break;
	default:
		// Internal and exception registers read as idle
		std::fill_n(m_buffer, STATUS_SIZE, 0);
		break;
	}
}

// One sector as stored: header, then block
offs_t applepp_widget_device::sector_index(unsigned cylinder, unsigned head, unsigned slot) const
{
	return (cylinder * HEADS + head) * SECTORS + slot;
}

bool applepp_widget_device::header_matches(const u8 *header, unsigned cylinder, unsigned head, unsigned sector) const
{
	return header[0] == u8(cylinder >> 8) && header[1] == u8(cylinder) && header[2] == ((head << 6) | sector)
		&& header[3] == u8(~header[0]) && header[4] == u8(~header[1]) && header[5] == u8(~header[2]);
}

// The sector on a track whose header carries this number, as the
// controller finds it after up to two revolutions
int applepp_widget_device::find_sector(unsigned cylinder, unsigned head, unsigned sector, u8 *dest)
{
	if(!m_image->exists() || cylinder >= CYLINDERS)
		return -1;
	for(unsigned slot = 0; slot != SECTORS; slot++)
		if(m_image->read(sector_index(cylinder, head, slot), dest) && header_matches(dest, cylinder, head, sector))
			return slot;
	return -1;
}

// Read the block with this header into the buffer, or write the buffer
// to it; false if the header isn't there
bool applepp_widget_device::access(unsigned cylinder, unsigned head, unsigned sector, bool write)
{
	u8 raw[HEADER_SIZE + BLOCK_SIZE];
	const int slot = find_sector(cylinder, head, sector, raw);
	if(slot < 0)
		return false;
	if(write) {
		std::copy_n(m_buffer + STATUS_SIZE, BLOCK_SIZE, raw + HEADER_SIZE);
		return m_image->write(sector_index(cylinder, head, slot), raw);
	}
	std::copy_n(raw + HEADER_SIZE, BLOCK_SIZE, m_buffer + STATUS_SIZE);
	return true;
}

// A physical block: cylinder, head and sector index, which the
// interleave map turns into the header's sector number
bool applepp_widget_device::access_physical(u32 block, bool write)
{
	const unsigned cylinder = block / (HEADS * SECTORS);
	const unsigned head = (block / SECTORS) % HEADS;
	return access(cylinder, head, m_spare[SPR_MAP + block % SECTORS], write);
}

// Without a matching header: read error, no header and failed in byte 0,
// header timeout in byte 3 (Read_Common NoHdr_State, Data_Ex_Handler);
// with recovery off the controller doesn't get as far as the no header
// bit
void applepp_widget_device::physical_status(bool ok)
{
	if(ok)
		set_status(0x00, 0x00, 0x00);
	else {
		set_status(m_recovery ? 0x0d : 0x09, 0x00, 0x00);
		m_buffer[3] = 0x20;
	}
}

// CnvrtLogical: a block filed in the spare table lives in a spare;
// otherwise the logical blocks run in order around a spare every 256
u32 applepp_widget_device::physical_block(u32 logical, u8 type) const
{
	u8 next = m_spare[SPR_HEADPTR + ((logical >> 10) & 0x7f)];
	for(unsigned guard = 0; !(next & 0x80) && next < SPARES && guard != SPARES; guard++) {
		const u8 *const e = m_spare + SPR_HEAP + 4 * next;
		const u16 token = ((e[1] & 0x03) << 8) | e[2];
		if((e[0] & E_USED) && (e[0] & E_USEABLE) && (e[0] & E_TYPE) == type && token == (logical & 0x3ff)) {
			if(e[0] & E_SPARE)
				return (next + 1) * 256;
			break; // a bad block stays where it is
		}
		if(e[0] & E_NIL)
			break;
		next = e[3];
	}
	u32 physical = logical + (logical >> 8);
	if(((physical >> 8) & 0xff) != ((logical >> 8) & 0xff))
		physical++;
	return physical;
}

void applepp_widget_device::read_block(u32 block)
{
	u8 *const data = m_buffer + STATUS_SIZE;

	if(block == 0xffffff) {
		build_id(data);
		set_status(0x00, 0x00, 0x00);
	} else if(block == 0xfffffe) {
		spare_block(data);
		set_status(0x00, 0x00, 0x00);
	} else
		physical_status(access_physical(physical_block(block, T_USER), false));
}

void applepp_widget_device::write_block(u32 block)
{
	if(m_index > BLOCK_SIZE + 1) {
		// The fence after the buffer caught an overlong write
		set_status(0x41, 0x00, 0x00);
		return;
	}
	physical_status(access_physical(physical_block(block, T_USER), true));
}

// Diag_ReadHeader: the controller waits for this many sector marks and
// reads whatever passes, header match or not; inferred: the mark count
// picks the sector in order from index
void applepp_widget_device::read_header(u8 mark)
{
	u8 *const dest = m_buffer + STATUS_SIZE;
	std::fill_n(dest, HEADER_SIZE + 7 + BLOCK_SIZE + 2, 0);
	if(!m_image->exists() || m_cylinder >= CYLINDERS || mark >= SECTORS)
		return;
	u8 raw[HEADER_SIZE + BLOCK_SIZE];
	if(!m_image->read(sector_index(m_cylinder, m_head, mark), raw))
		return;
	std::copy_n(raw, HEADER_SIZE, dest);
	std::copy_n(raw + HEADER_SIZE, BLOCK_SIZE, dest + HEADER_SIZE + 7);
}

// Format_Track on the last seek address: new headers, the step between
// sector numbers set by the interleave, the first after `offset` sector
// marks, and the fill pattern in every block
void applepp_widget_device::format_track(u8 offset, u8 step)
{
	if(!m_image->exists() || m_cylinder >= CYLINDERS)
		return;
	u8 raw[HEADER_SIZE + BLOCK_SIZE];
	std::fill(std::begin(raw), std::end(raw), FORMAT_FILL);
	for(unsigned i = 0; i != SECTORS; i++) {
		const u8 sector = (i * step) % SECTORS;
		raw[0] = m_cylinder >> 8;
		raw[1] = m_cylinder;
		raw[2] = (m_head << 6) | sector;
		raw[3] = ~raw[0];
		raw[4] = ~raw[1];
		raw[5] = ~raw[2];
		m_image->write(sector_index(m_cylinder, m_head, (offset + i) % SECTORS), raw);
	}
}

// Init_SprTbl: an empty table but for the two copies of itself, each in
// the spare slot nearest its own number
void applepp_widget_device::init_spare_table(u8 offset, u8 interleave)
{
	std::fill(std::begin(m_spare), std::end(m_spare), 0);
	std::copy(std::begin(PASSWORD), std::end(PASSWORD), m_spare);
	m_spare[SPR_OFFSET] = offset;
	m_spare[SPR_INTERLEAVE] = interleave;
	std::fill_n(m_spare + SPR_HEADPTR, 128, 0x80);
	for(u32 block : SPR_BLOCKS) {
		const u8 slot = (block >> 8) & 0xff;
		u8 *const e = m_spare + SPR_HEAP + 4 * slot;
		e[0] = E_NIL | E_USED | E_USEABLE | E_SPARE | T_SPRTBL;
		e[1] = (block >> 8) & 0x03;
		e[2] = block;
		e[3] = 0;
		m_spare[SPR_HEADPTR + ((block >> 10) & 0x7f)] = slot;
		// Inferred: the bitmap's bit order (SprUtils isn't listed)
		m_spare[SPR_BITMAP + slot / 8] |= 0x80 >> (slot % 8);
	}
	for(unsigned i = 0; i != SECTORS; i++)
		m_spare[SPR_MAP + i] = (i * MAP_DEFAULT) % SECTORS;
	std::copy(std::begin(PASSWORD), std::end(PASSWORD), m_spare + SPR_FENCE2);
}

u16 applepp_widget_device::spare_checksum(const u8 *table) const
{
	u16 sum = 0;
	for(unsigned i = 0; i != SPR_CHECKSUM; i++)
		sum += table[i];
	return sum;
}

// The spare table as a block: the table, then the block password at 512
void applepp_widget_device::spare_block(u8 *dest) const
{
	std::fill_n(dest, BLOCK_SIZE, 0);
	std::copy_n(m_spare, SPR_LENGTH, dest);
	std::copy(std::begin(PASSWORD), std::end(PASSWORD), dest + SPR_BLOCKID);
}

// Load_SprTbl: every spare slot's track is read sector by sector, by
// header number, for a block with both passwords and a good checksum;
// of two, the higher run number wins
bool applepp_widget_device::load_spare_table()
{
	if(!m_image->exists())
		return false;

	unsigned found = 0;
	s32 best = 0;
	u8 raw[HEADER_SIZE + BLOCK_SIZE];
	for(unsigned slot = SPARES; slot && found < 2; slot--) {
		const u32 block = slot * 256;
		const unsigned cylinder = block / (HEADS * SECTORS);
		const unsigned head = (block / SECTORS) % HEADS;
		for(unsigned sector = 0; sector != SECTORS && found < 2; sector++) {
			if(find_sector(cylinder, head, sector, raw) < 0)
				continue;
			const u8 *const table = raw + HEADER_SIZE;
			if(!std::equal(std::begin(PASSWORD), std::end(PASSWORD), table)
					|| !std::equal(std::begin(PASSWORD), std::end(PASSWORD), table + SPR_BLOCKID)
					|| spare_checksum(table) != get_u16be(table + SPR_CHECKSUM))
				continue;
			const s32 stamp = s32(get_u32be(table + SPR_STAMP));
			if(!found || stamp > best) {
				best = stamp;
				std::copy_n(table, SPR_LENGTH, m_spare);
			}
			found++;
		}
	}
	return found;
}

// UpDate_SprTbl: next run number, new checksum, both copies written
bool applepp_widget_device::update_spare_table()
{
	put_u32be(m_spare + SPR_STAMP, get_u32be(m_spare + SPR_STAMP) + 1);
	put_u16be(m_spare + SPR_CHECKSUM, spare_checksum(m_spare));

	for(u32 block : SPR_BLOCKS) {
		const u32 physical = physical_block(block, T_SPRTBL);
		if(physical % 256) {
			// Not filed as a spare: nowhere to put it
			set_status(0x01, 0x01, 0x00);
			m_abort_code = ABORT_SPARE_FIND;
			return false;
		}
		spare_block(m_buffer + STATUS_SIZE);
		if(!access_physical(physical, true)) {
			set_status(0x01, 0x01, 0x00);
			m_abort_code = ABORT_SPARE_WRITE;
			return false;
		}
	}
	return true;
}

// Device_ID (FS 2.0 p7-8): the fixed Widget-10 values, firmware $1A45
// as a real drive reports it (dump in LisaEm's dc42-to-raw.c), then the
// spares in use, the bad blocks, and the format offset, interleave and
// first two hash heads straight from the spare table
void applepp_widget_device::build_id(u8 *dest) const
{
	static const u8 head[] = {
		0x00, 0x01, 0x00,       // device type: Widget, 10 MB, system code
		0x1a, 0x45,             // firmware revision
		0x00, 0x4c, 0x00,       // blocks
		0x02, 0x14,             // bytes per block
		0x02, 0x02,             // cylinders
		0x02,                   // heads
		0x13,                   // sectors per track
		0x00, 0x00, 0x4c,       // spares
	};
	unsigned used = 0;
	for(unsigned i = 0; i != 10; i++)
		used += std::popcount(m_spare[SPR_BITMAP + i]);

	std::fill_n(dest, BLOCK_SIZE, 0);
	u8 *p = std::copy_n("Widget-10    ", 13, dest);
	p = std::copy(std::begin(head), std::end(head), p);
	*p++ = 0;
	*p++ = 0;
	*p++ = used;
	*p++ = 0;
	*p++ = 0;
	*p++ = m_spare[SPR_BAD];
	std::copy_n(m_spare + SPR_OFFSET, 4, p);
}
