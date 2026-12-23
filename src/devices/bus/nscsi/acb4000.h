// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_NSCSI_ACB4000_H
#define MAME_BUS_NSCSI_ACB4000_H

#pragma once

#include "imagedev/harddriv.h"
#include "machine/nscsi_hle.h"

DECLARE_DEVICE_TYPE(NSCSI_ACB4000, nscsi_acb4000_device)

//////////////////////////////////////////////////////////////////////////////

// Adaptec ACB-4000 SCSI to ST506 (MFM) disk controller with up to two drives (Sun part 370-1010)
class nscsi_acb4000_device : public nscsi_full_device
{
public:
	nscsi_acb4000_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

protected:
	// device_t implementation
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;

	// nscsi_full_device implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void scsi_command() override;
	virtual bool scsi_command_done(uint8_t command, uint8_t length) override;
	virtual void scsi_ctrl_changed() override;
	virtual uint8_t scsi_get_data(int id, int pos) override;
	virtual void scsi_put_data(int id, int pos, uint8_t data) override;
	virtual attotime scsi_data_command_delay() override { return scsi_command_decode_time(); }

private:
	static constexpr unsigned DRIVES = 2;
	static constexpr unsigned BUFFER_SIZE = 1024;

	// what the controller knows about one drive
	struct drive_params
	{
		u16 cylinders;
		u8 heads;
		u16 rwc;        // reduced write current cylinder
		u16 precomp;    // write precompensation cylinder (ignored by the 4000)
		u8 landing;     // landing zone
		u8 step;        // step rate code
		u16 block_size; // block size for the next FORMAT
	};

	harddisk_image_device &disk(unsigned lun) const { return *m_disk[lun]; }
	u32 sectors_per_track(unsigned lun) const;
	u32 disk_block_size(unsigned lun) const;
	u32 geometry_blocks(unsigned lun) const;
	u32 image_blocks(unsigned lun) const;

	void power_on_params();
	void controller_reset();
	void error(u8 code, bool lba_valid = false, u32 lba = 0);
	bool check_reserved(unsigned first, unsigned last, u8 byte1_mask = 0x1f);
	bool check_drive(unsigned lun);
	bool check_range(unsigned lun, u32 lba, u32 count);

	void receive_param(u8 type, u32 base, u32 length);

	void handle_request_sense();
	void handle_format();
	void handle_defect_header();
	void format_drive();
	void handle_read_write(bool write, u32 lba, u32 count);
	void handle_translate();
	void handle_mode_select();
	void mode_select_done();
	void handle_read_capacity();
	void handle_search();
	void handle_search_header();
	void search_done();

	required_device_array<harddisk_image_device, DRIVES> m_disk;

	drive_params m_params[DRIVES];
	u8 m_sense[4];              // non-extended sense of the last command
	u8 m_buffer[BUFFER_SIZE];   // the controller's RAM buffer (READ/WRITE BUFFER)
	u8 m_block[BUFFER_SIZE];    // the block being transferred
	u8 m_param[BUFFER_SIZE + 20]; // parameter data being received (MODE SELECT, defect list, search argument)

	u8 m_lun;                   // LUN of the command in progress
	u32 m_lba;                  // first block of the transfer
	u32 m_count;                // blocks in the transfer
	s32 m_cached;               // block held in m_block, -1 for none
	u8 m_fill;                  // FORMAT data pattern
	bool m_invert;              // SEARCH for the first block that is not equal
	u8 m_param_type;            // what the parameter data being received is
	u32 m_param_base;           // where in m_param it goes
	u32 m_param_len;            // parameter bytes expected
	bool m_bus_rst;
};

//////////////////////////////////////////////////////////////////////////////

#endif // MAME_BUS_NSCSI_ACB4000_H
