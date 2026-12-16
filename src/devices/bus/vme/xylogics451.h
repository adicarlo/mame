// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_XYLOGICS451_H
#define MAME_BUS_VME_XYLOGICS451_H

#pragma once

#include "bus/vme/vme.h"
#include "machine/xylogics450.h"

class vme_xylogics451_device
	: public xylogics450_device_base
	, public device_vme_card_interface
{
public:
	vme_xylogics451_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual bool dma_read(u32 a, u16 &data, u16 mem_mask) override;
	virtual bool dma_write(u32 a, u16 data, u16 mem_mask) override;
	virtual void irq_out(bool state) override;

private:
	void reg_map(address_map &map) ATTR_COLD;

	u8 iack_r();

	required_ioport m_config;

	bool m_berr;
	u8 m_level;
	u8 m_vector;
};

DECLARE_DEVICE_TYPE(VME_XYLOGICS451, vme_xylogics451_device)

#endif // MAME_BUS_VME_XYLOGICS451_H
