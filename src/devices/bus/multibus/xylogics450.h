// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_MULTIBUS_XYLOGICS450_H
#define MAME_BUS_MULTIBUS_XYLOGICS450_H

#pragma once

#include "multibus.h"

#include "machine/xylogics450.h"

class multibus_xylogics450_device
	: public xylogics450_device_base
	, public device_multibus_interface
{
public:
	multibus_xylogics450_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual bool dma_read(u32 a, u16 &data, u16 mem_mask) override;
	virtual bool dma_write(u32 a, u16 data, u16 mem_mask) override;
	virtual void irq_out(bool state) override;

private:
	void io_map(address_map &map) ATTR_COLD;

	required_ioport m_config;

	memory_access<24, 1, 0, ENDIANNESS_LITTLE>::specific m_mem;

	bool m_installed;
	u8 m_level;         // Multibus interrupt line, from jumper block JX
};

DECLARE_DEVICE_TYPE(MULTIBUS_XYLOGICS450, multibus_xylogics450_device)

#endif // MAME_BUS_MULTIBUS_XYLOGICS450_H
