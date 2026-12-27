// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_VME_SUN_SC_H
#define MAME_BUS_VME_SUN_SC_H

#pragma once

#include "bus/vme/vme.h"
#include "machine/mm58167.h"
#include "machine/sun_sc.h"

class vme_sun_sc_device
	: public sun_sc_device_base
	, public device_vme_card_interface
{
public:
	vme_sun_sc_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual bool dma_read(offs_t addr, u16 mem_mask, u16 &data) override;
	virtual bool dma_write(offs_t addr, u16 data, u16 mem_mask) override;
	virtual void irq_out(bool state) override;

private:
	void vme_map(address_map &map) ATTR_COLD;

	u16 rtc_r(offs_t offset, u16 mem_mask);
	void rtc_w(offs_t offset, u16 data, u16 mem_mask);
	u8 iack_r();

	required_device<mm58167_device> m_rtc;
	required_ioport m_config;

	u8 m_vector;        // VME interrupt vector
	bool m_berr;        // /BERR seen during the current DMA cycle
	u8 m_level;         // VME interrupt level, from the jumpers
};

DECLARE_DEVICE_TYPE(VME_SUN_SC, vme_sun_sc_device)

#endif // MAME_BUS_VME_SUN_SC_H
