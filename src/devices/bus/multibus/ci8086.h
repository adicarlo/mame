// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_CI8086_H
#define MAME_BUS_MULTIBUS_CI8086_H

#pragma once

#include "multibus.h"

class multibus_ci8086_device
	: public device_t
	, public device_multibus_interface
{
protected:
	multibus_ci8086_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, u32 size);

	// device_t implementation
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	required_ioport m_config;

	u32 const m_size;
	std::unique_ptr<u16[]> m_ram;
	bool m_installed;
};

class multibus_ci8086_128k_device : public multibus_ci8086_device
{
public:
	multibus_ci8086_128k_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);
};

class multibus_ci8086_512k_device : public multibus_ci8086_device
{
public:
	multibus_ci8086_512k_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);
};

DECLARE_DEVICE_TYPE(MULTIBUS_CI8086_128K, multibus_ci8086_128k_device)
DECLARE_DEVICE_TYPE(MULTIBUS_CI8086_512K, multibus_ci8086_512k_device)

#endif // MAME_BUS_MULTIBUS_CI8086_H
