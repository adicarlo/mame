// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_NSCSI_DAYNAPORT_H
#define MAME_BUS_NSCSI_DAYNAPORT_H

#pragma once

#include "machine/nscsi_bus.h"
#include "machine/nscsi_hle.h"

#include "dinetwork.h"

class nscsi_daynaport_device : public nscsi_full_device, public device_network_interface
{
public:
	nscsi_daynaport_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// device_network_interface
	virtual int recv_start_cb(u8 *buf, int len) override;

protected:
	// device_t
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// nscsi_full_device
	virtual void scsi_command() override;
	virtual u8 scsi_get_data(int id, int pos) override;
	virtual void scsi_put_data(int id, int pos, u8 data) override;

private:
	enum : int { SBUF_OUT = 2, SBUF_RX = 3 };

	// receive buffer: frames as delivered, FCS included, counted as the
	// DP8390 family stores them -- a 4-byte header and the frame in 256-byte
	// pages -- in about 6 KB (SLINKCMD; the ring's real size is unknown)
	static constexpr unsigned RX_PAGES = 24;
	static constexpr unsigned RX_SLOTS = RX_PAGES; // a frame takes at least one page
	static constexpr unsigned RX_SLOT_SIZE = 1518;
	static constexpr unsigned rx_pages(unsigned len) { return (4 + len + 255) / 256; }

	void set_enabled(bool enabled);
	void flush_rx();
	bool accept(const u8 *dest);
	static u8 multicast_hash(const u8 *address);
	const u8 *current_mac() { return m_mac_override ? m_override_mac : &get_mac()[0]; }
	void command_read();
	void read_segment(unsigned start, unsigned size, bool header);
	TIMER_CALLBACK_MEMBER(read_next);
	void command_write();
	void data_out_done();
	void transmit(u8 *buf, unsigned len);
	void write_segment(unsigned size, bool header);
	void write_chain_next();

	u8 m_rx_buf[RX_SLOTS][RX_SLOT_SIZE];
	u16 m_rx_len[RX_SLOTS];
	u8 m_rx_head;
	u8 m_rx_count;
	u8 m_rx_pages;
	bool m_dropped;

	bool m_enabled;
	bool m_mac_override;
	u8 m_override_mac[6];
	u8 m_mar[8]; // multicast hash filter

	// READ reply, sent from m_scsi_cmdbuf a header or a frame at a time
	emu_timer *m_read_timer;
	u16 m_read_start;
	u16 m_read_size;
	u16 m_read_end;
	bool m_read_header;

	u8 m_out_command;
	u8 m_out_format;
	u16 m_out_size;
	bool m_out_header;
	u8 m_out_buf[4096];
};

DECLARE_DEVICE_TYPE(NSCSI_DAYNAPORT, nscsi_daynaport_device)

#endif // MAME_BUS_NSCSI_DAYNAPORT_H
