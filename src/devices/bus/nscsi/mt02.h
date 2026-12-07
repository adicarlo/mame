// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_NSCSI_MT02_H
#define MAME_BUS_NSCSI_MT02_H

#pragma once

#include "imagedev/simh_tape_image.h"
#include "machine/nscsi_hle.h"

DECLARE_DEVICE_TYPE(NSCSI_MT02, nscsi_mt02_device)

//////////////////////////////////////////////////////////////////////////////

// Emulex MT02 SCSI-to-QIC-36 tape controller with a quarter-inch cartridge drive (Sun part 370-1061)
class nscsi_mt02_device : public nscsi_full_device
{
public:
	nscsi_mt02_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

protected:
	// device_t implementation
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;

	// nscsi_full_device implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void scsi_command() override;
	virtual bool scsi_command_done(uint8_t command, uint8_t length) override;
	virtual void scsi_abort() override;
	virtual void scsi_ctrl_changed() override;
	virtual uint8_t scsi_get_data(int id, int pos) override;
	virtual void scsi_put_data(int id, int pos, uint8_t data) override;
	virtual attotime scsi_data_command_delay() override { return scsi_command_decode_time(); }

private:
	u64 tape_capacity(u64 image_size) const;

	// helpers
	simh_tape_file *tape() const { return m_image->get_file(); }
	void check_tape_change();
	void hard_reset();
	bool cartridge_gone();
	void reset_modes();
	void clear_sense();
	void check_condition(u8 key, u8 code, bool valid = false, u32 info = 0, bool fm = false, bool eom = false);
	void invalid_command();
	bool require_loaded();
	bool prepare_append();
	void note_position(u8 state);
	bool read_block_or_report(u8 *dest, u32 residue);
	void report_media_error(const char *what, const std::exception &e, u32 residue);
	void finish_block_out();
	void finish_mode_select();

	// command handling
	void handle_request_sense();
	void handle_inquiry();
	void handle_test_unit_ready();
	void handle_rewind();
	void handle_read_block_limits();
	void handle_read();
	void continue_read();
	void handle_write();
	void handle_write_file_mark();
	void handle_space();
	void handle_verify();
	void handle_recover_buffered_data();
	void handle_mode_select();
	void handle_mode_sense();
	void handle_reserve_release();
	void handle_erase();
	void handle_load_unload();
	void handle_send_diagnostic();
	void handle_prevent_allow();
	void handle_read_revision_level();

	// tape image
	required_device<simh_tape_image_device> m_image;
	u32 m_sequence_counter;     // identifies the mounted image, to notice a cartridge change
	bool m_has_tape;            // a cartridge image is mounted
	bool m_loaded;              // cartridge is logically loaded (autoload or LOAD)
	bool m_unit_attention;      // report UNIT ATTENTION on the next command
	bool m_ua_on_load;          // AUI=1 and the cartridge changed: the next LOAD reports UNIT ATTENTION
	u8 m_pos_state;             // where the tape is relative to recorded data (POS_* in mt02.cpp)
	bool m_ew_warned;           // the one-time early warning has been reported since the last rewind

	// mode parameters (MODE SELECT / MODE SENSE); restored by reset
	bool m_bufm;                // buffered mode (stored only, the cache is not modelled)
	u8 m_density;               // density code
	bool m_dea;                 // disable erase ahead (stored only)
	bool m_aui;                 // auto-load inhibit
	bool m_sec;                 // soft error count (stored only)

	// sense data, returned by REQUEST SENSE
	u8 m_sense_key;
	u8 m_sense_code;            // Emulex error class (bits 6:4) and code (bits 3:0)
	bool m_sense_valid;         // information bytes are valid (VADD)
	bool m_sense_fm;            // file mark
	bool m_sense_eom;           // end of media
	u32 m_sense_info;           // residue in blocks

	// block transfer in progress (READ, WRITE, VERIFY with byte compare)
	std::unique_ptr<u8[]> m_buf; // one 512-byte block
	u8 m_xfer_op;               // XFER_* in mt02.cpp; XFER_NONE when idle
	u32 m_xfer_total;           // blocks requested
	u32 m_xfer_done;            // blocks completed so far

	// MODE SELECT parameter list
	u8 m_pl_buf[16];
	u8 m_pl_len;

	bool m_bus_rst;             // last seen state of the bus RST line
};

//////////////////////////////////////////////////////////////////////////////

#endif // MAME_BUS_NSCSI_MT02_H
