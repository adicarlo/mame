// license:BSD-3-Clause
// copyright-holders:smf

#ifndef MAME_BUS_RS232_LOOPBACK_H
#define MAME_BUS_RS232_LOOPBACK_H

#pragma once

#include "rs232.h"

class rs232_loopback_device : public device_t, public device_rs232_port_interface
{
public:
	rs232_loopback_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	virtual void input_txd(int state) override;
	virtual void input_rts(int state) override;
	virtual void input_dtr(int state) override;

protected:
	virtual void device_start() override ATTR_COLD;
};

class dec_rs232_loopback_device : public device_t, public device_rs232_port_interface
{
public:
	dec_rs232_loopback_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	virtual void input_txd(int state) override;
	virtual void input_rts(int state) override;
	virtual void input_dtr(int state) override;
	virtual void input_spds(int state) override;

protected:
	virtual void device_start() override ATTR_COLD;
};

class rs232_loopback_cable_device : public device_t, public device_rs232_port_interface
{
public:
	rs232_loopback_cable_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	virtual void input_txd(int state) override;
	virtual void input_rts(int state) override;
	virtual void input_dtr(int state) override;

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	rs232_loopback_cable_device *m_peer;

	// this end's inputs, sent to the other end
	int m_txd;
	int m_rts;
	int m_dtr;
};

DECLARE_DEVICE_TYPE(RS232_LOOPBACK, rs232_loopback_device)
DECLARE_DEVICE_TYPE(DEC_RS232_LOOPBACK, dec_rs232_loopback_device)
DECLARE_DEVICE_TYPE(RS232_LOOPBACK_CABLE, rs232_loopback_cable_device)

#endif // MAME_BUS_RS232_LOOPBACK_H
