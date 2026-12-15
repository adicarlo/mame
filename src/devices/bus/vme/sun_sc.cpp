// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun-2 SCSI host adapter ("sc"), VME version (501-1045; the Sun-3
    configuration guides list 501-1138, 501-1149 and 501-1167 as "Sun-2
    SCSI" controllers too).

    The SCSI side and the registers are machine/sun_sc.cpp, written from
    Sun's documents for the Multibus board, which this one inherits.
    Nothing Sun wrote about the VME board has turned up; its VME side is what
    NetBSD's sunscpal.c and sc_vme.c drive.  It adds an interrupt vector
    register at +0f (VME only; NetBSD sc_vme.c).

    The board also carries the time-of-day clock of the VME Sun-2s, a
    58167 with a 32.768 kHz crystal and a battery (schematic sheet
    scsi18).  Its data lines are on D15-D8 and its five address lines on
    A5-A1, so the 32 registers are the even bytes of a 64-byte block.  Its
    interrupt output is not connected.

    Inferred, not documented:
    - the second 2 KB, the Multibus board's UARTs, is the clock here
      (NetBSD has it at +0x800, and tells the board from the 2 KB "si"
      by +0x801 answering): PAL U709 makes the two selects and its
      equations aren't in the schematic set;
    - the interrupt level is a jumper (NetBSD uses 2); the vector reads back;
    - DMA is VME A24 D16, supervisor data (AM 0x3d, NetBSD).
*/


#include "emu.h"
#include "sun_sc.h"

namespace {

INPUT_PORTS_START(sun_sc)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x200000 (sc0)")
	PORT_CONFSETTING(0x01, "0x204000 (sc1)")
	PORT_CONFNAME(0x70, 0x20, "Interrupt level")
	PORT_CONFSETTING(0x10, "1")
	PORT_CONFSETTING(0x20, "2")
	PORT_CONFSETTING(0x30, "3")
	PORT_CONFSETTING(0x40, "4")
	PORT_CONFSETTING(0x50, "5")
	PORT_CONFSETTING(0x60, "6")
	PORT_CONFSETTING(0x70, "7")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(VME_SUN_SC, vme_sun_sc_device, "vme_sun_sc", "Sun-2 SCSI VME host adapter")

vme_sun_sc_device::vme_sun_sc_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: sun_sc_device_base(mconfig, VME_SUN_SC, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_rtc(*this, "rtc")
	, m_config(*this, "CONFIG")
{
}

ioport_constructor vme_sun_sc_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun_sc);
}

void vme_sun_sc_device::device_add_mconfig(machine_config &config)
{
	sun_sc_device_base::device_add_mconfig(config);

	// SunOS keeps a count in the clock, not the calendar date, and takes the
	// year from the disk, so the chip has to keep what was written to it
	MM58167(config, m_rtc, 32.768_kHz_XTAL);
	m_rtc->set_keep_time(true);

	vme_iack().set(FUNC(vme_sun_sc_device::iack_r));
	vme_berr().set([this] (int state) { if (!state) m_berr = true; });
}

void vme_sun_sc_device::device_start()
{
	sun_sc_device_base::device_start();

	m_vector = 0;
	m_berr = false;
	m_level = 2;

	save_item(NAME(m_vector));
	save_item(NAME(m_berr));
	save_item(NAME(m_level));
}

void vme_sun_sc_device::device_reset()
{
	irq_out(false);

	u32 const config = m_config->read();
	m_level = BIT(config, 4, 3);
	offs_t const base = BIT(config, 0) ? 0x204000 : 0x200000;

	// A24, supervisor and user, data and program
	for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3d, vme::AM_3e })
		vme_space(am).install_device(base, base | 0xfff, *this, &vme_sun_sc_device::vme_map);

	sun_sc_device_base::device_reset();
}

void vme_sun_sc_device::vme_map(address_map &map)
{
	map(0x000, 0x7ff).m(FUNC(vme_sun_sc_device::regs_map));
	map(0x00e, 0x00f).mirror(0x7f0).lrw16(
		NAME([this] () -> u16 { return m_vector; }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { if (ACCESSING_BITS_0_7) m_vector = u8(data); }));
	map(0x800, 0x83f).mirror(0x7c0).rw(FUNC(vme_sun_sc_device::rtc_r), FUNC(vme_sun_sc_device::rtc_w));
}

// the clock is on the high data byte only; the low byte reads open
u16 vme_sun_sc_device::rtc_r(offs_t offset, u16 mem_mask)
{
	return ACCESSING_BITS_8_15 ? ((m_rtc->read(offset) << 8) | 0x00ff) : 0xffff;
}

void vme_sun_sc_device::rtc_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (ACCESSING_BITS_8_15)
		m_rtc->write(offset, data >> 8);
}

bool vme_sun_sc_device::dma_read(offs_t addr, u16 mem_mask, u16 &data)
{
	m_berr = false;
	data = vme_read16<vme::AM_3d>(addr >> 1, mem_mask);
	return !m_berr;
}

bool vme_sun_sc_device::dma_write(offs_t addr, u16 data, u16 mem_mask)
{
	m_berr = false;
	vme_write16<vme::AM_3d>(addr >> 1, data, mem_mask);
	return !m_berr;
}

void vme_sun_sc_device::irq_out(bool state)
{
	switch (m_level)
	{
	case 1: vme_irq_w<1>(!state); break;
	case 2: vme_irq_w<2>(!state); break;
	case 3: vme_irq_w<3>(!state); break;
	case 4: vme_irq_w<4>(!state); break;
	case 5: vme_irq_w<5>(!state); break;
	case 6: vme_irq_w<6>(!state); break;
	case 7: vme_irq_w<7>(!state); break;
	}
}

u8 vme_sun_sc_device::iack_r()
{
	return m_vector;
}
