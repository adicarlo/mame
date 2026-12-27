// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#include "emu.h"
#include "cards.h"

#include "bwtwo.h"
#include "cgeight.h"
#include "cgfour.h"
#include "cgsix.h"
#include "mem.h"

void sun3e_pbus_cards(device_slot_interface &device)
{
	device.option_add("bwtwo", SUN3E_BWTWO);
	device.option_add("cgfour", SUN3E_CGFOUR);
	device.option_add("mem4", SUN3E_MEM4);
	device.option_add("mem12", SUN3E_MEM12);
}

// The P4 connector of the 3/60 and 3/80 takes one frame buffer board.  It is
// not the 3/E's private bus, but a board there answers in the same on-board
// memory space and raises the same video interrupt, so it uses the same slot.
void sun3_p4_cards(device_slot_interface &device)
{
	device.option_add("bwtwo", SUN3_P4_BWTWO);
	device.option_add("bwtwo_hr", SUN3_P4_BWTWO_HR);
	device.option_add("cgfour", SUN3_P4_CGFOUR);
	device.option_add("cgeight", SUN3_P4_CGEIGHT);
	device.option_add("cgsix", SUN3_P4_CGSIX);
}
