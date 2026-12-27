// license:BSD-3-Clause
// copyright-holders:Ryan Holtz
/***************************************************************************

    Sun cgsix-series accelerated 8-bit color video controller

***************************************************************************/

#ifndef MAME_BUS_SBUS_CGSIX_H
#define MAME_BUS_SBUS_CGSIX_H

#pragma once

#include "sbus.h"
#include "video/bt45x.h"
#include "video/sungx.h"
#include "screen.h"

class sbus_cgsix_device : public device_t, public device_sbus_card_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::GRAPHICS; }

protected:
	// construction/destruction
	sbus_cgsix_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock);

	// device_t overrides
	virtual void device_start() override ATTR_COLD;

	// call after adding the screen and RAMDAC
	void add_gx(machine_config &config, uint32_t vram_size) ATTR_COLD;

	uint32_t rom_r(offs_t offset);
	uint32_t unknown_r(offs_t offset, uint32_t mem_mask = ~0);
	void unknown_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);

	void base_map(address_map &map) ATTR_COLD;

	required_memory_region m_rom;
	required_device<screen_device> m_screen;
	required_device<bt458_device> m_ramdac;
	required_device<sun_gx_device> m_gx;
};

class sbus_turbogx_device : public sbus_cgsix_device
{
public:
	sbus_turbogx_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

protected:
	// device_t overrides
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	void device_add_mconfig(machine_config &config) override;

	// device_sbus_slot_interface overrides
	virtual void install_device() override;

	void mem_map(address_map &map) override;
};

class sbus_turbogxp_device : public sbus_cgsix_device
{
public:
	sbus_turbogxp_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

protected:
	// device_t overrides
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	void device_add_mconfig(machine_config &config) override;

	// device_sbus_slot_interface overrides
	virtual void install_device() override;

	void mem_map(address_map &map) override;
};

DECLARE_DEVICE_TYPE(SBUS_TURBOGX, sbus_turbogx_device)
DECLARE_DEVICE_TYPE(SBUS_TURBOGXP, sbus_turbogxp_device)

#endif // MAME_BUS_SBUS_CGSIX_H
