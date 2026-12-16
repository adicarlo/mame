// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_XYLOGICS_H
#define MAME_BUS_MULTIBUS_XYLOGICS_H

#pragma once

#include "multibus.h"

#include "machine/xylogics450.h"
#include "machine/xylogics472.h"

// the Multibus side of the boards; Controller is the rest of the board
template <class Controller>
class multibus_xylogics_device_base
	: public Controller
	, public device_multibus_interface
{
protected:
	multibus_xylogics_device_base(
			machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock,
			offs_t base);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual bool dma_read(u32 a, u16 &data, u16 mem_mask) override;
	virtual bool dma_write(u32 a, u16 data, u16 mem_mask) override;
	virtual void irq_out(bool state) override;

private:
	void io_map(address_map &map) ATTR_COLD;

	required_ioport m_config;

	memory_access<24, 1, 0, ENDIANNESS_LITTLE>::specific m_mem;

	offs_t const m_base;    // Sun's address for the first board
	bool m_installed;
	u8 m_level;             // Multibus interrupt line
};

class multibus_xylogics450_device : public multibus_xylogics_device_base<xylogics450_device_base>
{
public:
	multibus_xylogics450_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	multibus_xylogics450_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock);

	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

class multibus_xylogics451_device : public multibus_xylogics450_device
{
public:
	multibus_xylogics451_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);
};

class multibus_xylogics472_device : public multibus_xylogics_device_base<xylogics472_device_base>
{
public:
	multibus_xylogics472_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

DECLARE_DEVICE_TYPE(MULTIBUS_XYLOGICS450, multibus_xylogics450_device)
DECLARE_DEVICE_TYPE(MULTIBUS_XYLOGICS451, multibus_xylogics451_device)
DECLARE_DEVICE_TYPE(MULTIBUS_XYLOGICS472, multibus_xylogics472_device)

#endif // MAME_BUS_MULTIBUS_XYLOGICS_H
