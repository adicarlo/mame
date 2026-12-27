// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_CDOCTAL_H
#define MAME_BUS_MULTIBUS_CDOCTAL_H

#pragma once

#include "multibus.h"

#include "bus/rs232/rs232.h"
#include "machine/scn_pci.h"

class multibus_cdoctal_device
	: public device_t
	, public device_multibus_interface
{
public:
	multibus_cdoctal_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u16 io_r(offs_t offset, u16 mem_mask);
	void io_w(offs_t offset, u16 data, u16 mem_mask);

	template <unsigned N> void txrdy_w(int state);
	template <unsigned N> void rxrdy_w(int state);
	template <unsigned N> void rts_w(int state);
	template <unsigned N> void cts_w(int state);
	void update_irq();

	required_device_array<scn2651_device, 8> m_usart;
	required_device_array<rs232_port_device, 8> m_port;
	required_ioport m_config;
	required_ioport m_cts_strap;

	bool m_installed;
	u8 m_level;     // Multibus interrupt line, or 8 for none
	bool m_tint, m_rint;
	u8 m_txrdy, m_rxrdy;
	u8 m_cts_ext;   // CTS from the connector (strap EXT), per port
};

DECLARE_DEVICE_TYPE(MULTIBUS_CDOCTAL, multibus_cdoctal_device)

#endif // MAME_BUS_MULTIBUS_CDOCTAL_H
