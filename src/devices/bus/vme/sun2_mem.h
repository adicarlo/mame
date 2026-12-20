// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN2_MEM_H
#define MAME_BUS_VME_SUN2_MEM_H

#pragma once

#include "bus/vme/vme.h"

// The position on a Sun-2 memory expansion board for a piggy-backed VME
// board.  The board in it is on the VMEbus of the slot the memory board
// is in.
class sun2_piggyback_slot_device
	: public device_t
	, public device_single_card_slot_interface<device_vme_card_interface>
{
public:
	template <typename T>
	sun2_piggyback_slot_device(machine_config const &mconfig, char const *tag, device_t *owner, T &&opts, char const *dflt)
		: sun2_piggyback_slot_device(mconfig, tag, owner, DERIVED_CLOCK(1, 1))
	{
		option_reset();
		opts(*this);
		set_default_option(dflt);
		set_fixed(false);
	}
	sun2_piggyback_slot_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_config_complete() override ATTR_COLD;
	virtual void device_start() override ATTR_COLD { }
};

// A Sun-2 memory expansion board takes the VME slot next to the CPU board,
// but its memory is on the CPU board's private memory bus on P2, not on
// VME: the machine asks the board how much it carries and does the rest.
class vme_sun2_mem_device_base
	: public device_t
	, public device_vme_card_interface
{
public:
	unsigned megabytes() const { return m_megabytes; }

protected:
	vme_sun2_mem_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned megabytes);

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD { }

private:
	unsigned const m_megabytes;
};

DECLARE_DEVICE_TYPE(SUN2_PIGGYBACK_SLOT, sun2_piggyback_slot_device)
DECLARE_DEVICE_TYPE(VME_SUN2_MEM0, vme_sun2_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN2_MEM1, vme_sun2_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN2_MEM2, vme_sun2_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN2_MEM3, vme_sun2_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN2_MEM4, vme_sun2_mem_device_base)

#endif // MAME_BUS_VME_SUN2_MEM_H
