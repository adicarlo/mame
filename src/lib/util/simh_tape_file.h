// license:BSD-3-Clause
// copyright-holders:Mietek Bak
#ifndef MAME_UTIL_SIMH_TAPE_FILE_H
#define MAME_UTIL_SIMH_TAPE_FILE_H

#pragma once

#include "tape_file_interface.h"
#include "utilfwd.h"

#include "osdcomm.h"

#include <algorithm>
#include <string>

//////////////////////////////////////////////////////////////////////////////

class simh_tape_file : public tape_file_interface
{
public:
	// construction and destruction
	// The image file holds only what has been recorded: the tape past the end of the file is blank, and the file grows as
	// the tape is written.  How long the tape is does not come from the file: capacity gives it, in bytes of image file,
	// and it is for the drive to say what cartridge or reel it has.  An image longer than that is a tape of its own length.
	simh_tape_file(util::random_read_write &file, osd::u64 file_size, osd::u64 capacity, bool read_only, bool create = false);
	virtual ~simh_tape_file();

	// position-preserving operations
	virtual bool is_read_only() const override { return m_read_only; }
	virtual bool is_ew() const override { return m_pos + 32768 >= m_capacity; } // 32KB from EOM; TODO: ANSI says EW should be 10ft from EOM regardless of density
	virtual osd::u8 get_density_code() const override { return 0; } // TODO: SIMH doesn't define density
	virtual std::pair<tape_status, osd::u32> read_position() const override;

	// raw tape position (byte offset into the image), for save states
	osd::u64 get_pos() const { return m_pos; }
	void set_pos(osd::u64 pos) { m_pos = std::min<osd::u64>(pos & ~osd::u64(1), m_capacity); } // positions are always even

	// non-destructive operations
	virtual void rewind(bool eom) override;
	virtual tape_status locate_block(osd::u32 req_block_addr) override;
	virtual tape_status space_eod() override;
	virtual std::pair<tape_status, osd::u32> space_blocks(osd::u32 req_blocks_num) override;
	virtual std::pair<tape_status, osd::u32> space_blocks_reverse(osd::u32 req_blocks_num) override;
	virtual std::pair<tape_status, osd::u32> space_filemarks(osd::u32 req_marks_num, bool setmarks = false, bool sequential = false) override;
	virtual std::pair<tape_status, osd::u32> space_filemarks_reverse(osd::u32 req_marks_num, bool setmarks = false, bool sequential = false) override;
	virtual std::pair<tape_status, osd::u32> read_block(osd::u8 *buf, osd::u32 buf_size) override;

	// destructive operations
	virtual void erase(bool eom) override;
	virtual tape_status write_block(const osd::u8 *buf, osd::u32 len) override;
	virtual tape_status write_filemarks(osd::u32 req_marks_num, bool setmarks = false) override;

protected:
	// internal operations
	void raw_seek(const osd::u64 pos) const;
	void raw_read(osd::u8 *const buf, const osd::u32 len) const;
	void raw_write(const osd::u8 *const buf, const osd::u32 len) const;
	void read_bytes(const osd::u64 pos, osd::u8 *const buf, const osd::u32 len) const;
	osd::u32 read_word(const osd::u64 pos) const;
	void write_bytes(const osd::u64 pos, const osd::u8 *const buf, const osd::u32 len);
	void write_byte_repeat(const osd::u64 pos, const osd::u8 data, const osd::u32 len);
	void write_word(const osd::u64 pos, const osd::u32 data);
	void end_recording();

	// state
	util::random_read_write &m_file; // tape image file
	osd::u64 m_capacity; // length of the tape, in bytes of image file; physical EOM is here
	osd::u64 m_data_size; // how far the tape is recorded; the tape beyond that reads as erased (0xff)
	osd::u64 m_file_len; // length of the tape image file; more than m_data_size after a write has cut a recording short
	bool m_read_only; // should we disallow destructive operations on tape image
	osd::u64 m_pos; // tape position
};

//////////////////////////////////////////////////////////////////////////////

#endif // MAME_UTIL_SIMH_TAPE_FILE_H
