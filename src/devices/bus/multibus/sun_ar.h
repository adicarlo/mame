// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_SUN_AR_H
#define MAME_BUS_MULTIBUS_SUN_AR_H

#pragma once

#include "multibus.h"

#include "bus/qic02/qic02.h"

class multibus_sun_ar_device
	: public device_t
	, public device_multibus_interface
{
public:
	multibus_sun_ar_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	void io_map(address_map &map) ATTR_COLD;

	u8 data_r();
	void data_w(u8 data);
	u8 wctrl_r();
	void wctrl_w(u8 data);
	u8 rctrl_r();
	void rctrl_w(u8 data);

	void ack_w(int state);
	void rdy_w(int state);
	void exc_w(int state);
	void dir_w(int state);

	void handshake();
	void update_irq();

	required_device<qic02_connector_device> m_qic;
	required_ioport m_config;

	bool m_installed;
	u8 m_level;         // Multibus interrupt line, or 8 for none

	u8 m_wctrl;
	bool m_parity;
	bool m_edge;        // READY rose while CATCHREADY was set
	bool m_ack, m_rdy, m_exc, m_dir;
};

DECLARE_DEVICE_TYPE(MULTIBUS_SUN_AR, multibus_sun_ar_device)

#endif // MAME_BUS_MULTIBUS_SUN_AR_H
