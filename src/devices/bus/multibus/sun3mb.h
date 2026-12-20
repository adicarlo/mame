// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_SUN3MB_H
#define MAME_BUS_MULTIBUS_SUN3MB_H

#pragma once

#include "multibus.h"

#include "dinetwork.h"

#include <deque>

class multibus_sun3mb_device
	: public device_t
	, public device_multibus_interface
	, public device_network_interface
{
public:
	multibus_sun3mb_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void send_complete_cb(int result) override;
	virtual int recv_start_cb(u8 *buf, int len) override;
	virtual void recv_complete_cb(int result) override;

private:
	void io_map(address_map &map) ATTR_COLD;

	u16 data_r();
	void data_w(u16 data);
	u16 status_r();
	void status_w(u16 data);
	u16 address_r();
	void address_w(u16 data);

	void init();
	void transmit();
	void receive(u16 const *words, unsigned count);
	void update_irq();

	required_ioport m_config;
	required_ioport m_switch;

	bool m_installed;
	u8 m_level;             // Multibus interrupt line driven, or 8 for none

	u16 m_wstatus;          // write status register, bits 15-8
	bool m_tx_int;          // transmitter interrupt, before enable
	bool m_tx_timeout;
	u8 m_filter[256];       // address filter, 1 to accept
	u16 m_tx[2048];         // transmit buffer
	unsigned m_tx_count;    // words still to come, 0 when the next is a count
	unsigned m_tx_length;   // words written
	bool m_tx_busy;
	std::deque<u16> m_rx;   // receiver FIFO
	u16 m_rx_latch;         // the look-ahead word
	bool m_rx_overflow;     // a packet was lost since the last one queued
	u8 m_frame[14 + 2 + 2 * 2048]; // the encapsulated frame sent
};

DECLARE_DEVICE_TYPE(MULTIBUS_SUN3MB, multibus_sun3mb_device)

#endif // MAME_BUS_MULTIBUS_SUN3MB_H
