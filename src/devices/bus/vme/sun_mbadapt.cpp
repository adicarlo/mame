// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun VME-Multibus adapter, 501-1054: a carrier that puts one Multibus
    board into a VME slot.  It has no registers software can change (UM 3.1
    p.29); everything is set by DIP switches.

    Sources: UM = Sun VME-Multibus Adapter Board User's Manual 800-1193-05
    (Sep 86), pages given as printed; HW = VME-Multibus Adapter Hardware
    Reference: ch. 7C and the 501-1054-05 rev B schematics, sheets 1-7.

    - VME A24 cycles become Multibus memory cycles, VME A16 cycles become
      Multibus I/O cycles, at the same address: no translation (UM p.10).
    - Data is 16 bits, D15-D0 straight through (UM p.34, HW sheet 1).  VME is
      big-endian and Multibus little-endian, so the byte at an even VME
      address is the byte at the following odd Multibus address: the
      address of a byte is exchanged with its neighbour (XOR 1).  Passing
      words unchanged does that by itself.
    - The board on the Multibus can do DMA: the adapter turns its memory
      cycles into VME A24 cycles (UM 3.8 p.36).
    - Multibus INT1-INT7 drive VME IRQ1-IRQ7 one to one; INT0 isn't
      connected (UM p.36, HW sheet 4).  The acknowledge cycle returns one
      vector from switches, for every level (UM p.23).
    - VME SYSRESET drives Multibus INIT (HW sheets 1 and 6).  Here the bus
      and the board on it are subdevices and reset with the adapter.

    Switches.  A section that is ON matches a 0 address bit (UM pp.9-19).  The
    size switches say which bits are compared (ON) and which are ignored
    (OFF); an ignored bit must also be OFF in the base switches, and a
    window is disabled by setting all of its size switches OFF and all of
    its base switches ON (UM pp.15, 19).  Inferred from those rules: an
    ignored bit with its base switch ON never matches.

    Sun sold the adapter with a board as a kit, the switches already set (HW
    ch. 7C.9; kit numbers from the Sun-3 Hardware Configuration Guide, Nov
    89):

        501-1153  second Ethernet (figure 7C-9): memory 1 MB at 0xe00000, no
                  I/O window, 20-bit DMA with A23-A20 = 0, vector 0x75;
                  the board taken to be the Sun-2 Multibus Ethernet,
                  501-1004 (no document seen says so), its registers at
                  0xe88000, where the SunOS 4.1.1 and NetBSD GENERIC
                  kernels look for ie1
        501-1166  Xylogics 451, xyc0 (7C-7): I/O 8 bytes at 0xee40, no
                  memory window, 24-bit DMA, vector 0x48; for the
                  Sun-3/1xx and 3/2xx, the 3/280S's standard disk
                  controller.  UM Appendix B.1 gives the same for the 450,
                  and the Sun-3 Customer Maintenance Training (Sep 88)
                  p.2-45 one setting for the 450 and 451.
        501-1155  Xylogics 472, xtc0 (7C-11): I/O 8 bytes at 0xee60, no
                  memory window, 20-bit DMA with A23-A20 = 0, vector 0x64

    The defaults are those of the Ethernet kit; the other two are separate
    VME slot options.  The 501-1154 Xylogics 450 kit has the 451's settings:
    put an xy450 in the 451 kit.  Second boards (xyc1, xtc1) need the switches
    and the board's address jumper changed by hand; xyc1 is 0xee48, vector
    0x49 (Xylogics 450/451 Configuration Procedures 813-2002-09, table 2-1).

    The interrupt level is jumpered on the Multibus board.  The 450 and 451
    default to INT2; the 472 to INT3, the level in
    SunOS's Sun-2 configuration (inferred to be the same on a Sun-3).

    Inferred:
    - User and supervisor, program and data address modifiers are not told
      apart: the decode sees only AM5 and AM4 (HW sheet 3).
    - A card's DMA that gets a VME bus error completes as if it had worked:
      DTACK and BERR are one signal that returns XACK (HW sheet 3).
    - An address that no board on the Multibus decodes gets no XACK, so the
      VME master times out; the adapter has no timer of its own.

    Not modelled: the optional 32x8 PROM giving a vector per level (UM p.24),
    D32 cycles (MAME splits them into two word cycles), A32 decoding through
    the unused DIP9/10, Multibus arbitration and the VME bus request.
*/

#include "emu.h"
#include "sun_mbadapt.h"

#include "bus/multibus/sun_ie.h"
#include "bus/multibus/xylogics.h"


namespace {

// no forwarded cycle in progress
constexpr u32 NO_ADDRESS = ~u32(0);

// one section of a switch bank: a bit that reads 0 is a switch that is ON
#define MBADAPT_SW(location, bit, def, name, on, off) \
	PORT_DIPNAME(bit, (def) & (bit), name) PORT_DIPLOCATION(location) \
	PORT_DIPSETTING(0x00, on) \
	PORT_DIPSETTING(bit, off)

/*
    UM 2.1-2.2, pp.9-23.  The banks are numbered as on the board; 9 and 10
    are not used.  In the address banks section 1 is the most significant
    bit (bank 1 and 2 leave section 1 unused, as there is no A0 switch); in
    bank 12, the vector, section 1 is D0.  HW sheet 2 labels the pins of
    banks 2, 4 and 6 differently; the manual is followed here.
*/
INPUT_PORTS_START(sun_mbadapt)
	PORT_START("SW1")
	PORT_DIPUNUSED_DIPLOC(0x80, 0x00, "SW1:1")
	MBADAPT_SW("SW1:2", 0x40, 0x00, "I/O base A7", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW1:3", 0x20, 0x00, "I/O base A6", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW1:4", 0x10, 0x00, "I/O base A5", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW1:5", 0x08, 0x00, "I/O base A4", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW1:6", 0x04, 0x00, "I/O base A3", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW1:7", 0x02, 0x00, "I/O base A2", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW1:8", 0x01, 0x00, "I/O base A1", "0 (ON)", "1 (OFF)")

	PORT_START("SW2")
	PORT_DIPUNUSED_DIPLOC(0x80, 0x80, "SW2:1")
	MBADAPT_SW("SW2:2", 0x40, 0xff, "I/O size A7", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW2:3", 0x20, 0xff, "I/O size A6", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW2:4", 0x10, 0xff, "I/O size A5", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW2:5", 0x08, 0xff, "I/O size A4", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW2:6", 0x04, 0xff, "I/O size A3", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW2:7", 0x02, 0xff, "I/O size A2", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW2:8", 0x01, 0xff, "I/O size A1", "Compared (ON)", "Ignored (OFF)")

	PORT_START("SW3")
	MBADAPT_SW("SW3:1", 0x80, 0x00, "I/O base A15", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW3:2", 0x40, 0x00, "I/O base A14", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW3:3", 0x20, 0x00, "I/O base A13", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW3:4", 0x10, 0x00, "I/O base A12", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW3:5", 0x08, 0x00, "I/O base A11", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW3:6", 0x04, 0x00, "I/O base A10", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW3:7", 0x02, 0x00, "I/O base A9", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW3:8", 0x01, 0x00, "I/O base A8", "0 (ON)", "1 (OFF)")

	PORT_START("SW4")
	MBADAPT_SW("SW4:1", 0x80, 0xff, "I/O size A15", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW4:2", 0x40, 0xff, "I/O size A14", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW4:3", 0x20, 0xff, "I/O size A13", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW4:4", 0x10, 0xff, "I/O size A12", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW4:5", 0x08, 0xff, "I/O size A11", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW4:6", 0x04, 0xff, "I/O size A10", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW4:7", 0x02, 0xff, "I/O size A9", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW4:8", 0x01, 0xff, "I/O size A8", "Compared (ON)", "Ignored (OFF)")

	PORT_START("SW5")
	MBADAPT_SW("SW5:1", 0x80, 0xff, "Memory base A15", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW5:2", 0x40, 0xff, "Memory base A14", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW5:3", 0x20, 0xff, "Memory base A13", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW5:4", 0x10, 0xff, "Memory base A12", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW5:5", 0x08, 0xff, "Memory base A11", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW5:6", 0x04, 0xff, "Memory base A10", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW5:7", 0x02, 0xff, "Memory base A9", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW5:8", 0x01, 0xff, "Memory base A8", "0 (ON)", "1 (OFF)")

	PORT_START("SW6")
	MBADAPT_SW("SW6:1", 0x80, 0xff, "Memory size A15", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW6:2", 0x40, 0xff, "Memory size A14", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW6:3", 0x20, 0xff, "Memory size A13", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW6:4", 0x10, 0xff, "Memory size A12", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW6:5", 0x08, 0xff, "Memory size A11", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW6:6", 0x04, 0xff, "Memory size A10", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW6:7", 0x02, 0xff, "Memory size A9", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW6:8", 0x01, 0xff, "Memory size A8", "Compared (ON)", "Ignored (OFF)")

	PORT_START("SW7")
	MBADAPT_SW("SW7:1", 0x80, 0xef, "Memory base A23", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW7:2", 0x40, 0xef, "Memory base A22", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW7:3", 0x20, 0xef, "Memory base A21", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW7:4", 0x10, 0xef, "Memory base A20", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW7:5", 0x08, 0xef, "Memory base A19", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW7:6", 0x04, 0xef, "Memory base A18", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW7:7", 0x02, 0xef, "Memory base A17", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW7:8", 0x01, 0xef, "Memory base A16", "0 (ON)", "1 (OFF)")

	PORT_START("SW8")
	MBADAPT_SW("SW8:1", 0x80, 0x0f, "Memory size A23", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW8:2", 0x40, 0x0f, "Memory size A22", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW8:3", 0x20, 0x0f, "Memory size A21", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW8:4", 0x10, 0x0f, "Memory size A20", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW8:5", 0x08, 0x0f, "Memory size A19", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW8:6", 0x04, 0x0f, "Memory size A18", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW8:7", 0x02, 0x0f, "Memory size A17", "Compared (ON)", "Ignored (OFF)")
	MBADAPT_SW("SW8:8", 0x01, 0x0f, "Memory size A16", "Compared (ON)", "Ignored (OFF)")

	PORT_START("SW11")
	MBADAPT_SW("SW11:1", 0x80, 0xff, "DMA A23", "1 (ON)", "0 (OFF)")
	MBADAPT_SW("SW11:2", 0x40, 0xff, "DMA A22", "1 (ON)", "0 (OFF)")
	MBADAPT_SW("SW11:3", 0x20, 0xff, "DMA A21", "1 (ON)", "0 (OFF)")
	MBADAPT_SW("SW11:4", 0x10, 0xff, "DMA A20", "1 (ON)", "0 (OFF)")
	MBADAPT_SW("SW11:5", 0x08, 0xff, "Card A23-A20, section 5", "From card (ON)", "Not passed (OFF)")
	MBADAPT_SW("SW11:6", 0x04, 0xff, "Card A23-A20, section 6", "From card (ON)", "Not passed (OFF)")
	MBADAPT_SW("SW11:7", 0x02, 0xff, "Card A23-A20, section 7", "From card (ON)", "Not passed (OFF)")
	MBADAPT_SW("SW11:8", 0x01, 0xff, "Card A23-A20, section 8", "From card (ON)", "Not passed (OFF)")

	PORT_START("SW12")
	MBADAPT_SW("SW12:1", 0x01, 0x75, "Vector D0", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW12:2", 0x02, 0x75, "Vector D1", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW12:3", 0x04, 0x75, "Vector D2", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW12:4", 0x08, 0x75, "Vector D3", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW12:5", 0x10, 0x75, "Vector D4", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW12:6", 0x20, 0x75, "Vector D5", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW12:7", 0x40, 0x75, "Vector D6", "0 (ON)", "1 (OFF)")
	MBADAPT_SW("SW12:8", 0x80, 0x75, "Vector D7", "0 (ON)", "1 (OFF)")
INPUT_PORTS_END

// Behind the adapter the 450 and 451 use 24-bit addresses (Xylogics 450/451
// Configuration Procedures 813-2002-09); the 472 stays at 20 bits.
static DEVICE_INPUT_DEFAULTS_START(mbadapt_xy450)
	DEVICE_INPUT_DEFAULTS("CONFIG", 0x02, 0x02)
DEVICE_INPUT_DEFAULTS_END

// boards that can be plugged into the adapter
void mbadapt_cards(device_slot_interface &device)
{
	device.option_add("sun_ie", MULTIBUS_SUN_IE); // Sun-2 Multibus Ethernet
	device.option_add("xy450", MULTIBUS_XYLOGICS450).input_device_defaults(DEVICE_INPUT_DEFAULTS_NAME(mbadapt_xy450));
	device.option_add("xy451", MULTIBUS_XYLOGICS451).input_device_defaults(DEVICE_INPUT_DEFAULTS_NAME(mbadapt_xy450));
	device.option_add("xt472", MULTIBUS_XYLOGICS472);
}

// an input default names one switch section, so a bank takes eight
#define MBADAPT_BANK(tag, value) \
	DEVICE_INPUT_DEFAULTS(tag, 0x80, (value) & 0x80) \
	DEVICE_INPUT_DEFAULTS(tag, 0x40, (value) & 0x40) \
	DEVICE_INPUT_DEFAULTS(tag, 0x20, (value) & 0x20) \
	DEVICE_INPUT_DEFAULTS(tag, 0x10, (value) & 0x10) \
	DEVICE_INPUT_DEFAULTS(tag, 0x08, (value) & 0x08) \
	DEVICE_INPUT_DEFAULTS(tag, 0x04, (value) & 0x04) \
	DEVICE_INPUT_DEFAULTS(tag, 0x02, (value) & 0x02) \
	DEVICE_INPUT_DEFAULTS(tag, 0x01, (value) & 0x01)

// HW ch. 7C, figure 7C-7
static DEVICE_INPUT_DEFAULTS_START(mbadapt_kit_xy451)
	MBADAPT_BANK("SW1", 0x23)
	MBADAPT_BANK("SW2", 0x83)
	MBADAPT_BANK("SW3", 0xee)
	MBADAPT_BANK("SW4", 0x00)
	MBADAPT_BANK("SW5", 0x00)
	MBADAPT_BANK("SW6", 0xff)
	MBADAPT_BANK("SW7", 0x00)
	MBADAPT_BANK("SW8", 0xff)
	MBADAPT_BANK("SW11", 0xf0)
	MBADAPT_BANK("SW12", 0x48)
DEVICE_INPUT_DEFAULTS_END

// HW ch. 7C, figure 7C-11
static DEVICE_INPUT_DEFAULTS_START(mbadapt_kit_xt472)
	MBADAPT_BANK("SW1", 0x33)
	MBADAPT_BANK("SW2", 0x83)
	MBADAPT_BANK("SW3", 0xee)
	MBADAPT_BANK("SW4", 0x00)
	MBADAPT_BANK("SW5", 0x00)
	MBADAPT_BANK("SW6", 0xff)
	MBADAPT_BANK("SW7", 0x00)
	MBADAPT_BANK("SW8", 0xff)
	MBADAPT_BANK("SW11", 0xff)
	MBADAPT_BANK("SW12", 0x64)
DEVICE_INPUT_DEFAULTS_END

} // anonymous namespace


DEFINE_DEVICE_TYPE(VME_SUN_MBADAPT, vme_sun_mbadapt_device, "sun_mbadapt", "Sun VME-Multibus Adapter (501-1054)")

vme_sun_mbadapt_device::vme_sun_mbadapt_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_SUN_MBADAPT, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_bus(*this, "bus")
	, m_sw1(*this, "SW1")
	, m_sw2(*this, "SW2")
	, m_sw3(*this, "SW3")
	, m_sw4(*this, "SW4")
	, m_sw5(*this, "SW5")
	, m_sw6(*this, "SW6")
	, m_sw7(*this, "SW7")
	, m_sw8(*this, "SW8")
	, m_sw11(*this, "SW11")
	, m_sw12(*this, "SW12")
	, m_installed(false)
	, m_mem_base(0)
	, m_io_base(0)
	, m_sw11_value(0xff)
	, m_vector(0)
	, m_slave_addr(NO_ADDRESS)
	, m_master_addr(NO_ADDRESS)
	, m_unclaimed(false)
	, m_dma_berr(false)
{
}

// A kit is the adapter with one card in its slot and the adapter's
// switches set for that card.
static void set_kit(device_slot_interface::slot_option &option, char const *card, input_device_default const *switches)
{
	option
			.machine_config([card] (device_t *device) { device->subdevice<multibus_slot_device>("slot")->set_default_option(card); })
			.input_device_defaults(switches);
}

void vme_sun_mbadapt_device::kit_xy451(device_slot_interface::slot_option &option)
{
	set_kit(option, "xy451", DEVICE_INPUT_DEFAULTS_NAME(mbadapt_kit_xy451));
}

void vme_sun_mbadapt_device::kit_xt472(device_slot_interface::slot_option &option)
{
	set_kit(option, "xt472", DEVICE_INPUT_DEFAULTS_NAME(mbadapt_kit_xt472));
}

ioport_constructor vme_sun_mbadapt_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun_mbadapt);
}

void vme_sun_mbadapt_device::device_add_mconfig(machine_config &config)
{
	// BCLK is the adapter's 19.6608 MHz crystal divided by 2 (UM p.26)
	MULTIBUS(config, m_bus, 19.6608_MHz_XTAL / 2);
	m_bus->int_callback<1>().set(FUNC(vme_sun_mbadapt_device::mbus_int_w<1>));
	m_bus->int_callback<2>().set(FUNC(vme_sun_mbadapt_device::mbus_int_w<2>));
	m_bus->int_callback<3>().set(FUNC(vme_sun_mbadapt_device::mbus_int_w<3>));
	m_bus->int_callback<4>().set(FUNC(vme_sun_mbadapt_device::mbus_int_w<4>));
	m_bus->int_callback<5>().set(FUNC(vme_sun_mbadapt_device::mbus_int_w<5>));
	m_bus->int_callback<6>().set(FUNC(vme_sun_mbadapt_device::mbus_int_w<6>));
	m_bus->int_callback<7>().set(FUNC(vme_sun_mbadapt_device::mbus_int_w<7>));

	// one board: the adapter is a carrier, not a card cage
	MULTIBUS_SLOT(config, "slot", m_bus, mbadapt_cards, "sun_ie", false);

	vme_iack().set(FUNC(vme_sun_mbadapt_device::iack_r));
	vme_berr().set([this] (int state) { if (!state) m_dma_berr = true; });
}

void vme_sun_mbadapt_device::device_start()
{
	m_bus->space(AS_PROGRAM).specific(m_mbus_mem);
	m_bus->space(AS_IO).specific(m_mbus_io);

	// Every Multibus memory address that no board decodes is a DMA cycle for
	// VME.  This goes in first: the boards install their handlers over it
	// when they are reset.
	m_bus->space(AS_PROGRAM).install_readwrite_handler(0x000000, 0xffffff,
			read16s_delegate(*this, FUNC(vme_sun_mbadapt_device::mbus_dma_r)),
			write16s_delegate(*this, FUNC(vme_sun_mbadapt_device::mbus_dma_w)));

	save_item(NAME(m_mem_base));
	save_item(NAME(m_io_base));
	save_item(NAME(m_sw11_value));
	save_item(NAME(m_vector));
}

void vme_sun_mbadapt_device::device_reset()
{
	m_slave_addr = NO_ADDRESS;
	m_master_addr = NO_ADDRESS;

	// the switches are read once: a change takes effect at the next hard reset
	if (m_installed)
		return;
	m_installed = true;

	m_sw11_value = m_sw11->read();
	m_vector = m_sw12->read();

	// A window is where (address OR ignored bits) equals the base switches.
	// The low address bits with no switch are always ignored.
	u32 const mem_base = (m_sw7->read() << 16) | (m_sw5->read() << 8) | 0xff;
	u32 const mem_ignore = (m_sw8->read() << 16) | (m_sw6->read() << 8) | 0xff;
	u32 const io_base = (m_sw3->read() << 8) | ((m_sw1->read() & 0x7f) << 1) | 1;
	u32 const io_ignore = (m_sw4->read() << 8) | ((m_sw2->read() & 0x7f) << 1) | 1;

	// The manual allows only a power of two for the size, naturally aligned;
	// other settings get no window here.
	auto const usable =
			[this] (char const *what, u32 base, u32 ignore)
			{
				if ((base & ignore) != ignore)
					return false; // disabled
				if (ignore & (ignore + 1))
				{
					logerror("%s window size switches are not a power of two, window disabled\n", what);
					return false;
				}
				return true;
			};

	if (usable("memory", mem_base, mem_ignore))
	{
		m_mem_base = mem_base & ~mem_ignore;
		for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3b, vme::AM_3d, vme::AM_3e, vme::AM_3f })
			vme_space(am).install_readwrite_handler(m_mem_base, m_mem_base | mem_ignore,
					read16s_delegate(*this, FUNC(vme_sun_mbadapt_device::vme_mem_r)),
					write16s_delegate(*this, FUNC(vme_sun_mbadapt_device::vme_mem_w)));
	}

	if (usable("I/O", io_base, io_ignore))
	{
		m_io_base = io_base & ~io_ignore;
		for (vme::address_modifier am : { vme::AM_29, vme::AM_2d })
			vme_space(am).install_readwrite_handler(m_io_base, m_io_base | io_ignore,
					read16s_delegate(*this, FUNC(vme_sun_mbadapt_device::vme_io_r)),
					write16s_delegate(*this, FUNC(vme_sun_mbadapt_device::vme_io_w)));
	}
}

// Nobody on the Multibus answered.  There is no way for a VME slave to decline
// a cycle here, so assert /BERR: the host sees a bus error, though not as the
// bus timeout it would be on the real machine (inferred).
void vme_sun_mbadapt_device::no_xack(char const *space, u32 addr)
{
	if (machine().side_effects_disabled())
		return;
	logerror("no XACK from Multibus %s address %06x\n", space, addr);
	vme_berr_w(0);
}

// The card sees all 24 address bits if switch 11 sections 5-8 are all ON, else
// the low 20 (UM p.20); the same switches choose the DMA addressing.
u16 vme_sun_mbadapt_device::vme_mem_r(offs_t offset, u16 mem_mask)
{
	u32 const vme_addr = m_mem_base + (offset << 1);
	if (vme_addr == m_master_addr)
	{
		logerror("DMA to the adapter's own VME address %06x\n", vme_addr);
		return 0xffff;
	}

	u32 const addr = vme_addr & ((m_sw11_value & 0x0f) ? 0x0f'ffff : 0xff'ffff);
	u32 const outer = std::exchange(m_slave_addr, addr);
	m_unclaimed = false;
	auto const [data, flags] = m_mbus_mem.read_word_flags(addr, mem_mask);
	m_slave_addr = outer;

	if (m_unclaimed || (flags & multibus_device::FLAG_UNMAPPED))
	{
		no_xack("memory", addr);
		return 0xffff;
	}
	return data;
}

void vme_sun_mbadapt_device::vme_mem_w(offs_t offset, u16 data, u16 mem_mask)
{
	u32 const vme_addr = m_mem_base + (offset << 1);
	if (vme_addr == m_master_addr)
	{
		logerror("DMA to the adapter's own VME address %06x\n", vme_addr);
		return;
	}

	u32 const addr = vme_addr & ((m_sw11_value & 0x0f) ? 0x0f'ffff : 0xff'ffff);
	u32 const outer = std::exchange(m_slave_addr, addr);
	m_unclaimed = false;
	u16 const flags = m_mbus_mem.write_word_flags(addr, data, mem_mask);
	m_slave_addr = outer;

	if (m_unclaimed || (flags & multibus_device::FLAG_UNMAPPED))
		no_xack("memory", addr);
}

u16 vme_sun_mbadapt_device::vme_io_r(offs_t offset, u16 mem_mask)
{
	u16 const addr = m_io_base + (offset << 1);
	auto const [data, flags] = m_mbus_io.read_word_flags(addr, mem_mask);
	if (flags & multibus_device::FLAG_UNMAPPED)
	{
		no_xack("I/O", addr);
		return 0xffff;
	}
	return data;
}

void vme_sun_mbadapt_device::vme_io_w(offs_t offset, u16 data, u16 mem_mask)
{
	u16 const addr = m_io_base + (offset << 1);
	if (m_mbus_io.write_word_flags(addr, data, mem_mask) & multibus_device::FLAG_UNMAPPED)
		no_xack("I/O", addr);
}

// A23-A20 of a DMA cycle come from the card (switch 11 sections 5-8 ON) or
// from sections 1-4, ON = 1 (UM pp.21-23, 32-33).
u32 vme_sun_mbadapt_device::dma_address(u32 addr) const
{
	if (!(m_sw11_value & 0x0f))
		return addr & 0xff'ffff;
	return (u32(~m_sw11_value & 0xf0) << 16) | (addr & 0x0f'ffff);
}

// Also reached when a VME cycle is forwarded to an address no board decodes.
// That case is told from a board's DMA by its address, as a board may start
// DMA from within the register write that asks for it.
u16 vme_sun_mbadapt_device::mbus_dma_r(offs_t offset, u16 mem_mask)
{
	u32 const addr = offset << 1;
	if (addr == m_slave_addr)
	{
		m_unclaimed = true;
		return 0xffff;
	}

	bool const outer_berr = std::exchange(m_dma_berr, false);
	u32 const outer = std::exchange(m_master_addr, dma_address(addr));
	// A24 non-privileged data, fixed (HW sheet 3)
	u16 data = vme_read16<vme::AM_39>(m_master_addr >> 1, mem_mask);
	if (m_dma_berr)
	{
		logerror("VME bus error on DMA read at %06x\n", m_master_addr);
		data = 0xffff;
	}
	m_master_addr = outer;
	m_dma_berr = outer_berr;
	return data;
}

void vme_sun_mbadapt_device::mbus_dma_w(offs_t offset, u16 data, u16 mem_mask)
{
	u32 const addr = offset << 1;
	if (addr == m_slave_addr)
	{
		m_unclaimed = true;
		return;
	}

	bool const outer_berr = std::exchange(m_dma_berr, false);
	u32 const outer = std::exchange(m_master_addr, dma_address(addr));
	vme_write16<vme::AM_39>(m_master_addr >> 1, data, mem_mask);
	if (m_dma_berr)
		logerror("VME bus error on DMA write at %06x\n", m_master_addr);
	m_master_addr = outer;
	m_dma_berr = outer_berr;
}

// one vector for all levels, switch 12, ON = 0 (UM p.23)
u8 vme_sun_mbadapt_device::iack_r()
{
	return m_vector;
}
