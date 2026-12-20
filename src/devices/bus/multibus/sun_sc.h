// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_SUN_SC_H
#define MAME_BUS_MULTIBUS_SUN_SC_H

#pragma once

#include "multibus.h"

#include "machine/sun_sc.h"

class multibus_sun_sc_device
	: public sun_sc_device_base
	, public device_multibus_interface
{
public:
	multibus_sun_sc_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual bool dma_read(offs_t addr, u16 mem_mask, u16 &data) override;
	virtual bool dma_write(offs_t addr, u16 data, u16 mem_mask) override;
	virtual void irq_out(bool state) override;

private:
	void mbus_map(address_map &map) ATTR_COLD;

	required_ioport m_config;

	memory_access<24, 1, 0, ENDIANNESS_LITTLE>::specific m_mem;

	bool m_installed;
	u8 m_level;         // Multibus interrupt line, from DIP U312
};

DECLARE_DEVICE_TYPE(MULTIBUS_SUN_SC, multibus_sun_sc_device)

#endif // MAME_BUS_MULTIBUS_SUN_SC_H
