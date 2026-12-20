// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
    Sun-1 style parallel keyboard and mouse port

    The Sun-1 CPU board (Sun 68000 Board User's Manual, Feb 83, 3.8) and
    the Sun-2 Multibus CPU board (501-1007, Engineering Manual 800-1185-01,
    table 1-2 and schematic sheet 8) have sixteen TTL input lines on a
    50-pin connector, J2, with nothing else: no strobe, no latch and no
    interrupt.  The CPU reads the lines as one word, through 4.7K pull-ups,
    and re-reads until two reads agree.  A cable splits J2 into a keyboard
    and a mouse plug (Sun-1/100U and 150U System Manager's Manual
    800-1085-01, fig. on p. 120).

    J2: odd pins 1-31 are IN0-IN15, the even pins are ground, 37, 39 and 49
    are +5V; 41 INT7-, 43 POR-, 45 P.RESET-, 47 P.HALT-.

    The keyboard is on IN8-IN15, the byte the Sun-1 monitor reads, and the
    mouse on IN0-IN7 (SunOS 1.1-4.0.3 pi driver).  IN0 doubles as the
    mouse's power, from jumper J801 on the 2/120 board; the host handles it.
*/

#include "emu.h"
#include "sunpar.h"

#include "kbd.h"
#include "mouse.h"


DEFINE_DEVICE_TYPE(SUN_PAR_PORT, sun_par_port_device, "sunpar", "Sun-1 Parallel Port Plug")


sun_par_port_device::sun_par_port_device(machine_config const &mconfig, char const *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, SUN_PAR_PORT, tag, owner, clock)
	, device_single_card_slot_interface<device_sun_par_interface>(mconfig, *this)
	, m_dev(nullptr)
{
}

void sun_par_port_device::device_start()
{
	m_dev = get_card_device();
}

u8 sun_par_port_device::data_r()
{
	return m_dev ? m_dev->data_r() : 0xff;
}


device_sun_par_interface::device_sun_par_interface(machine_config const &mconfig, device_t &device)
	: device_interface(device, "sunpar")
{
}


void sun_par_keyboards(device_slot_interface &device)
{
	device.option_add("ms103sd30", SUN1_KEYBOARD_MS103SD30);
	device.option_add("p2441", SUN1_KEYBOARD_P2441);
}

void sun_par_mice(device_slot_interface &device)
{
	device.option_add("mouse", SUN1_MOUSE);
}
