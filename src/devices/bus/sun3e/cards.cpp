// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#include "emu.h"
#include "cards.h"

#include "bwtwo.h"
#include "cgfour.h"
#include "mem.h"

void sun3e_pbus_cards(device_slot_interface &device)
{
	device.option_add("bwtwo", SUN3E_BWTWO);
	device.option_add("cgfour", SUN3E_CGFOUR);
	device.option_add("mem4", SUN3E_MEM4);
	device.option_add("mem12", SUN3E_MEM12);
}
