// license:BSD-3-Clause
// copyright-holders:Olivier Galibert, Adam Di Carlo
/***************************************************************************

  HLE emulation of Profile & Widget

***************************************************************************/

#ifndef MAME_BUS_APPLEPP_STORAGEHLE_H
#define MAME_BUS_APPLEPP_STORAGEHLE_H

#pragma once

#include "applepp.h"

#include "imagedev/harddriv.h"

class applepp_storage_device : public device_t, public device_applepp_interface
{
public:
	virtual void pd_w(u8 data) override;

	virtual void pstrb_w(int level) override;
	virtual void prw_w(int level) override;
	virtual void pcmd_w(int level) override;
	virtual void pres_w(int level) override;

protected:
	// A block on the wire, 532 bytes: on the ProFile the 20 tag bytes come
	// first, the Lisa OS sends a Widget's data first
	static constexpr unsigned BLOCK_SIZE = 532;
	static constexpr unsigned STATUS_SIZE = 4;

	enum : u8 {
		IDLE,       // waiting for CMD/
		HANDSHAKE,  // response byte offered, waiting for CMD/ to drop
		RECV_CMD,   // host strobes in the command bytes
		RECV_DATA,  // host strobes in a block to write
		SEND_DATA   // host strobes out the status (and block)
	};

	applepp_storage_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock);

	void device_add_mconfig(machine_config &config) override ATTR_COLD;
	void device_start() override ATTR_COLD;
	void device_reset() override ATTR_COLD;

	TIMER_CALLBACK_MEMBER(respond);
	TIMER_CALLBACK_MEMBER(ready);

	virtual std::error_condition image_load(device_image_interface &image);
	void image_unload(device_image_interface &image);
	void present(u8 data);
	void start_handshake();
	void nak();
	virtual void recv_command(u8 data);
	virtual u8 response();
	virtual void host_reply(u8 data);
	virtual void accept_response();
	virtual void read_block(u32 block);
	virtual void write_block(u32 block);
	void build_spare_table(u8 *dest);
	void set_status(u8 s1, u8 s2, u8 s3);
	void send_status();
	u32 blocks() const;
	bool tenmeg() const;

	required_device<harddisk_image_device> m_image;
	emu_timer *m_respond_timer;
	emu_timer *m_ready_timer;

	int m_strb, m_rw, m_cmd, m_res;
	u8 m_state;
	u8 m_pd;  // the host's byte
	u8 m_out; // the drive's byte
	u8 m_response;
	bool m_nak;
	bool m_reset_status;
	u16 m_index, m_count;
	u8 m_command[10];
	// Status, then the drive's block buffer, with room for a Widget header
	// read (header, gap, block, CRC)
	u8 m_buffer[STATUS_SIZE + 6 + 7 + BLOCK_SIZE + 2];
};

class applepp_profile_device : public applepp_storage_device
{
public:
	applepp_profile_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);
};

class applepp_widget_device : public applepp_storage_device
{
public:
	applepp_widget_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

protected:
	void device_start() override ATTR_COLD;
	void device_reset() override ATTR_COLD;

	virtual void recv_command(u8 data) override;
	virtual u8 response() override;
	virtual void host_reply(u8 data) override;
	virtual void accept_response() override;
	virtual void read_block(u32 block) override;
	virtual void write_block(u32 block) override;
	virtual std::error_condition image_load(device_image_interface &image) override;

private:
	enum : u8 {
		SYS_NONE,
		SYS_READ,      // Sys_Read: blocks left to send
		SYS_WRITE,     // Sys_Write: blocks left to take
		SYS_WRITE_END  // Sys_Write: all written, $27 or $A3 next
	};

	void power_on();
	u8 command_length() const;
	bool command_valid() const;
	bool password_ok(unsigned offset) const;
	u8 abort(u16 code);
	u8 diagnostic_response();
	void send_block();
	void controller_status(u8 request);

	offs_t sector_index(unsigned cylinder, unsigned head, unsigned slot) const;
	bool header_matches(const u8 *header, unsigned cylinder, unsigned head, unsigned sector) const;
	int find_sector(unsigned cylinder, unsigned head, unsigned sector, u8 *dest);
	bool access(unsigned cylinder, unsigned head, unsigned sector, bool write);
	bool access_physical(u32 block, bool write);
	void physical_status(bool ok);
	u32 physical_block(u32 logical, u8 type) const;
	void read_header(u8 mark);
	void format_track(u8 offset, u8 step);

	void init_spare_table(u8 offset, u8 interleave);
	u16 spare_checksum(const u8 *table) const;
	void spare_block(u8 *dest) const;
	bool load_spare_table();
	bool update_spare_table();
	void build_id(u8 *dest) const;

	u8 m_sys;
	u8 m_left;
	u32 m_lba;
	u32 m_last_lba;
	bool m_sys_failed;
	u16 m_abort_code;
	u16 m_cylinder; // the last seek address
	u8 m_head;
	u8 m_sector;
	bool m_recovery;
	u8 m_selftest;  // bit 0: no spare table found
	u8 m_spare[0x1df];
};


DECLARE_DEVICE_TYPE(APPLEPP_PROFILE, applepp_profile_device)
DECLARE_DEVICE_TYPE(APPLEPP_WIDGET,  applepp_widget_device)

#endif // MAME_BUS_APPLEPP_STORAGEHLE_H
