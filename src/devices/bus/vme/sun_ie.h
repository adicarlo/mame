// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN_IE_H
#define MAME_BUS_VME_SUN_IE_H

#pragma once

#include "bus/vme/vme.h"
#include "machine/i82586.h"

class vme_sun_ie_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_sun_ie_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	void reg_map(address_map &map) ATTR_COLD;
	void ram_map(address_map &map) ATTR_COLD;
	void edlc_map(address_map &map) ATTR_COLD;

	u16 status_r();
	void status_w(u16 data);
	u16 ram_r(offs_t offset, u16 mem_mask);
	void ram_w(offs_t offset, u16 data, u16 mem_mask);
	u16 edlc_r(offs_t offset, u16 mem_mask);
	void edlc_w(offs_t offset, u16 data, u16 mem_mask);
	int page(offs_t a, u16 entry) const;
	void edlc_irq_w(int state);
	void update_irq();
	u8 iack_r();

	required_device<i82586_device> m_edlc;
	required_ioport m_config;

	std::unique_ptr<u8[]> m_ram;
	u16 m_pgmap[1024];
	u8 m_prom[32];
	u16 m_status;       // the writable bits, 15:11
	bool m_edlc_int;    // the 82586 INT pin
	bool m_irq;         // our VME interrupt, as asserted
	u8 m_level;         // VME interrupt level, from the jumpers
	u32 m_ram_mask;     // on-board RAM size - 1
	u8 m_haddr;         // RAM window switches, A19-A16
};

DECLARE_DEVICE_TYPE(VME_SUN_IE, vme_sun_ie_device)

#endif // MAME_BUS_VME_SUN_IE_H
