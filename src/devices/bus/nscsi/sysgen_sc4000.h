// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_NSCSI_SYSGEN_SC4000_H
#define MAME_BUS_NSCSI_SYSGEN_SC4000_H

#pragma once

#include "imagedev/simh_tape_image.h"
#include "machine/nscsi_hle.h"

DECLARE_DEVICE_TYPE(NSCSI_SYSGEN_SC4000, nscsi_sysgen_sc4000_device)

//////////////////////////////////////////////////////////////////////////////

// Sysgen SC 4000 Intelligent Tape Controller with a QIC-02 cartridge tape drive (Sun part 800-1024-01)
class nscsi_sysgen_sc4000_device : public nscsi_full_device
{
public:
	nscsi_sysgen_sc4000_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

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
	bool cartridge_gone();
	void controller_reset();
	void finish(u16 bits, u32 blocks = 0);
	void report_media_error(const char *what, const std::exception &e, u32 blocks);
	void reject_command();
	void finish_block_out();
	void handle_qic02_command();

	// command handling
	void handle_request_sense();
	void handle_test_unit_ready();
	void handle_rewind();
	void handle_read();
	void continue_read();
	void handle_write();
	void handle_write_file_mark();
	void handle_space();
	void handle_erase();

	// tape image
	required_device<simh_tape_image_device> m_image;
	u32 m_sequence_counter;     // identifies the mounted image, to notice a cartridge change
	bool m_at_bot;              // the tape is at the beginning of tape

	// what REQUEST SENSE reports
	u16 m_status;               // QIC-02 status bytes 0 and 1 of the last command (SS_* in the .cpp), without the current-state bits
	u32 m_blocks;               // 512-byte blocks moved by the last tape operation
	u8 m_controller_error;      // sense byte 0: the controller's own error code, 0 for none
	bool m_por;                 // power-on or reset not yet reported

	// block transfer in progress (READ, WRITE)
	std::unique_ptr<u8[]> m_buf; // one 512-byte block
	u8 m_xfer_op;               // XFER_* in the .cpp; XFER_NONE when idle
	u32 m_xfer_total;           // blocks requested
	u32 m_xfer_done;            // blocks completed so far

	bool m_bus_rst;             // last seen state of the bus RST line
};

//////////////////////////////////////////////////////////////////////////////

#endif // MAME_BUS_NSCSI_SYSGEN_SC4000_H
