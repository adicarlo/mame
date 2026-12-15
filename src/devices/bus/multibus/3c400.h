// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_3C400_H
#define MAME_BUS_MULTIBUS_3C400_H

#pragma once

#include "multibus.h"

#include "dinetwork.h"

class multibus_3c400_device
	: public device_t
	, public device_multibus_interface
	, public device_network_interface
{
public:
	multibus_3c400_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void send_complete_cb(int result) override;
	virtual int recv_start_cb(u8 *buf, int len) override;
	virtual void recv_complete_cb(int result) override;

private:
	void mbus_map(address_map &map) ATTR_COLD;

	u16 csr_r();
	void csr_w(offs_t offset, u16 data, u16 mem_mask);
	u16 arom_r(offs_t offset);
	u16 aram_r(offs_t offset);
	void aram_w(offs_t offset, u16 data, u16 mem_mask);
	template <unsigned N> u16 buf_r(offs_t offset);
	template <unsigned N> void buf_w(offs_t offset, u16 data, u16 mem_mask);

	void transmit();
	void update_irq();

	required_ioport m_config;

	bool m_installed;
	u8 m_level;         // Multibus interrupt line, from the INT jumpers

	u16 m_csr;
	u8 m_arom[8];       // station address PROM
	u8 m_aram[8];       // station address RAM
	u8 m_buf[3][2048];  // transmit, receive A, receive B
	u8 m_frame[2052];   // the frame on the wire, with its FCS
	u8 m_rx_buf;        // buffer taking the current frame
	u16 m_rx_header;    // its header word, written once the frame is in
};

DECLARE_DEVICE_TYPE(MULTIBUS_3C400, multibus_3c400_device)

#endif // MAME_BUS_MULTIBUS_3C400_H
