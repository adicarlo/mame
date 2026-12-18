// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
    Sun keyboard/mouse loopback connector, keyboard half

    A DB15 shorting plug for the keyboard/mouse connector of Sun-2 VME
    and Sun-3 CPU boards, used by the boot PROM's extended test (x, then
    mk).  PROM User's Manual 800-1736-10, section 1.5, Table 1-2: pin
    5 (keyboard RxD) - 7 (keyboard TxD).  The emulated machines have separate keyboard and mouse
    ports, so the one plug is this option on each.
*/

#include "emu.h"
#include "loopback.h"

namespace {

class sun_keyboard_loopback_device : public device_t, public device_sun_keyboard_port_interface
{
public:
	sun_keyboard_loopback_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0)
		: device_t(mconfig, SUN_KEYBOARD_LOOPBACK, tag, owner, clock)
		, device_sun_keyboard_port_interface(mconfig, *this)
	{
	}

protected:
	virtual void device_start() override ATTR_COLD { }

	virtual void input_txd(int state) override { output_rxd(state); }
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN_KEYBOARD_LOOPBACK, device_t, sun_keyboard_loopback_device, "sunkbd_loop", "Sun keyboard port loopback connector")
