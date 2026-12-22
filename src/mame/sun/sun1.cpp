// license:BSD-3-Clause
// copyright-holders:Miodrag Milanovic
/***************************************************************************

        Sun-1 Models
        ------------

    Sun-1

        Processor(s):   68000
        P/N:            270-0001
        Notes:          Large black desktop boxes with 17" monitors.
                        Uses the original Stanford-designed video board
                        and a parallel microswitch keyboard (type 1) and
                        parallel mouse (Sun-1).

    100
        Processor(s):   68000 @ 10MHz
        Bus:            Multibus, serial
        Notes:          Uses a design similar to original SUN (Stanford
                        University Network) CPU. The version 1.5 CPU can
                        take larger RAMs.

    100U
        Processor(s):   68010 @ 10MHz
        CPU:            501-1007
        Bus:            Multibus, serial
        Notes:          "Brain transplant" for 100 series. Replaced CPU
                        and memory boards with first-generation Sun-2
                        CPU and memory boards so original customers
                        could run SunOS 1.x. Still has parallel kb/mouse
                        interface so type 1 keyboards and Sun-1 mice
                        could be connected.

    170
        Processor(s):   68010?
        Bus:            Multibus?
        Chassis type:   rackmount
        Notes:          Server. Slightly different chassis design than
                        2/170's


        Documentation:
            http://www.bitsavers.org/pdf/sun/sun1/800-0345_Sun-1_System_Ref_Man_Jul82.pdf
            (page 39,40 of pdf contain memory map)

        This "Draft Version 1.0" reference claims a 10MHz clock for the
        MC68000 and a 5MHz clock for the Am9513; though the original design
        may have specified a 10MHz CPU, and though this speed may have been
        realized in later models, schematics suggest the system's core
        devices actually run at 8/4MHz (divided from a 16MHz XTAL), which
        lets the 1.0 monitor ROM's Am9513 configuration generate a more
        plausible baud rate.

        04/12/2009 Skeleton driver.

        04/04/2011 Modernised, added terminal keyboard.

 TODO:
  - graphic cards
  - network cards
  - storage cards

****************************************************************************/

#include "emu.h"

#include "bus/multibus/multibus.h"
#include "bus/multibus/sun1.h"
#include "bus/multibus/3c400.h"
#include "bus/multibus/ci8086.h"
#include "bus/multibus/sun1_video.h"
#include "bus/multibus/smd2180.h"
#include "bus/multibus/cdoctal.h"
#include "bus/multibus/sun3mb.h"
#include "bus/multibus/sun1_color.h"
#include "bus/multibus/sun_ar.h"
#include "bus/multibus/tapemaster.h"
#include "bus/multibus/xylogics.h"
#include "bus/sunpar/sunpar.h"

namespace {

class sun1_state : public driver_device
{
public:
	sun1_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_bus(*this, "bus")
	{
	}

	void sun1(machine_config &config);
	void sun1_100(machine_config &config);
	void sun1_150(machine_config &config);

private:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	required_device<multibus_device> m_bus;
};

void sun1_state::machine_start()
{
}

void sun1_state::machine_reset()
{
}

static void sun1_cards(device_slot_interface &device)
{
	device.option_add("processor", MULTIBUS_SUN1);
	device.option_add("processor68010", MULTIBUS_SUN1_68010);
	device.option_add("graphics", MULTIBUS_SUN1_VIDEO);
	device.option_add("sun1_color", MULTIBUS_SUN1_COLOR);
	device.option_add("3c400", MULTIBUS_3C400);
	device.option_add("sun3mb", MULTIBUS_SUN3MB);
	device.option_add("sun_ar", MULTIBUS_SUN_AR);
	device.option_add("cdoctal", MULTIBUS_CDOCTAL);
	device.option_add("ci8086_128k", MULTIBUS_CI8086_128K);
	device.option_add("ci8086_512k", MULTIBUS_CI8086_512K);
	device.option_add("smd2180", MULTIBUS_SMD2180);
	device.option_add("tapemaster", MULTIBUS_TAPEMASTER);
	device.option_add("xy450", MULTIBUS_XYLOGICS450);
	device.option_add("xy451", MULTIBUS_XYLOGICS451);
	device.option_add("xt472", MULTIBUS_XYLOGICS472);
}

void sun1_state::sun1(machine_config &config)
{
	// FIXME: CPU board can optionally drive Multibus clocks
	MULTIBUS(config, m_bus, 19.6608_MHz_XTAL / 2);

	// slot 1 is physically located at top, only slots 1-3 have P2
	MULTIBUS_SLOT(config, "slot1", m_bus, sun1_cards, nullptr, false); // memory expansion 2
	MULTIBUS_SLOT(config, "slot2", m_bus, sun1_cards, nullptr, false); // memory expansion 1
	MULTIBUS_SLOT(config, "slot3", m_bus, sun1_cards, "processor", false);
	MULTIBUS_SLOT(config, "slot4", m_bus, sun1_cards, nullptr, false); // bus master 1
	MULTIBUS_SLOT(config, "slot5", m_bus, sun1_cards, nullptr, false); // bus master 2
	MULTIBUS_SLOT(config, "slot6", m_bus, sun1_cards, nullptr, false); // multibus memory, optional
	MULTIBUS_SLOT(config, "slot7", m_bus, sun1_cards, nullptr, false); // graphics
}

// The Sun-1/100 workstation: the generic Sun-1 with the graphics board, and
// the Sun-1 keyboard and mouse on the CPU board's J2.  The Rev D/E monitor
// draws its console on the graphics board and reads the VT100-layout
// keyboard, the Key Tronic.
void sun1_state::sun1_100(machine_config &config)
{
	sun1(config);

	subdevice<multibus_slot_device>("slot3")->set_option_machine_config("processor",
			[] (device_t *device)
			{
				device->set_default_bios_tag("de");
				device->subdevice<sun_par_port_device>("j2kbd")->set_default_option("p2441");
				device->subdevice<sun_par_port_device>("j2mouse")->set_default_option("mouse");
			});
	subdevice<multibus_slot_device>("slot7")->set_default_option("graphics");
}

// The Sun-1/150: the same boards in the rackmount fifteen-slot cardcage.  No
// Sun-1/150 document survives; this follows the Sun-1/150U's factory layout
// (System Manager's Manual 800-1085-01, 8.2): CPU in slot 1, its memory
// expansion boards beside it on the first P2 bus (slots 1-7, the CPU card's
// memory expansion setting here), bus masters from slot 8, the monochrome
// display board in slot 15.  The 150U has parallel bus arbitration, slot 1
// highest; the Multibus here doesn't model arbitration.
void sun1_state::sun1_150(machine_config &config)
{
	MULTIBUS(config, m_bus, 19.6608_MHz_XTAL / 2);

	MULTIBUS_SLOT(config, "slot1", m_bus, sun1_cards, "processor", false);
	for (unsigned i = 2; i <= 15; i++)
		MULTIBUS_SLOT(config, util::string_format("slot%u", i).c_str(), m_bus, sun1_cards, (i == 15) ? "graphics" : nullptr, false);

	subdevice<multibus_slot_device>("slot1")->set_option_machine_config("processor",
			[] (device_t *device)
			{
				device->set_default_bios_tag("de");
				device->subdevice<sun_par_port_device>("j2kbd")->set_default_option("p2441");
				device->subdevice<sun_par_port_device>("j2mouse")->set_default_option("mouse");
			});
}

ROM_START(sun1)
ROM_END

ROM_START(sun1_100)
ROM_END

ROM_START(sun1_150)
ROM_END

} // anonymous namespace

//    YEAR  NAME  PARENT  COMPAT  MACHINE  INPUT  CLASS       INIT        COMPANY             FULLNAME  FLAGS
COMP( 1982, sun1, 0,      0,      sun1,    0,     sun1_state, empty_init, "Sun Microsystems", "Sun-1",  MACHINE_NOT_WORKING | MACHINE_NO_SOUND )

COMP( 1983, sun1_100, sun1, 0,      sun1_100, 0,     sun1_state, empty_init, "Sun Microsystems", "Sun-1/100", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )

// The upgrades with the Sun-2 CPU and memory boards, the Sun-1/100U and 150U,
// are in sun2.cpp, which has that CPU board.
COMP( 1983, sun1_150, sun1, 0,      sun1_150, 0,     sun1_state, empty_init, "Sun Microsystems", "Sun-1/150", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )
