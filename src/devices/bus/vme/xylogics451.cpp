// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Xylogics 451 SMD disk controller on the Sun VME-Multibus adapter, as
    Sun fitted it (501-1166) to the Sun-3/1xx and 3/2xx; the Sun-3/280S's
    standard disk controller.  The registers and commands are
    machine/xylogics450.cpp.

    The 451 is a Multibus board (Xylogics schematic 300-160-400, rev G,
    1986), a later 450 with the same command set.  The
    adapter has no registers: it maps an A16 window onto the board's
    Multibus I/O space, passes D16 cycles and the board's DMA (24-bit
    addresses) through, and answers interrupt acknowledge with a vector
    from its own switches (VME-Multibus Adapter Board User's Manual
    800-1193-05, Appendix B.1: Xylogics 450, I/O 8 bytes at 0xee40, 24-bit
    DMA, vector 0x48; Sun-3 Customer Maintenance Training, Sep 1988,
    p.2-45, gives one adapter setting for the 450 and 451).  The adapter
    swaps each pair of the board's byte registers, so the host sees the
    high bytes of the relocation and address first, and the CSR at +5.

    The second board's address and vector, 0xee48 and 0x49, are in Sun's
    450/451 Configuration Procedures (813-2002-09, table 2-1).
*/

#include "emu.h"
#include "xylogics451.h"

INPUT_PORTS_START(xylogics451)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0xee40 (xyc0)")
	PORT_CONFSETTING(0x01, "0xee48 (xyc1)")
	PORT_CONFNAME(0x0e, 0x04, "Interrupt level")
	PORT_CONFSETTING(0x02, "1")
	PORT_CONFSETTING(0x04, "2")
	PORT_CONFSETTING(0x06, "3")
	PORT_CONFSETTING(0x08, "4")
	PORT_CONFSETTING(0x0a, "5")
	PORT_CONFSETTING(0x0c, "6")
	PORT_CONFSETTING(0x0e, "7")
INPUT_PORTS_END

DEFINE_DEVICE_TYPE(VME_XYLOGICS451, vme_xylogics451_device, "vme_xylogics451", "Xylogics 451 SMD Disk Controller (VME-Multibus)")

vme_xylogics451_device::vme_xylogics451_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: xylogics450_device_base(mconfig, VME_XYLOGICS451, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_config(*this, "CONFIG")
	, m_berr(false)
	, m_level(2)
	, m_vector(0x48)
{
	m_addr24 = true;
}

ioport_constructor vme_xylogics451_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(xylogics451);
}

void vme_xylogics451_device::device_add_mconfig(machine_config &config)
{
	xylogics450_device_base::device_add_mconfig(config);

	vme_iack().set(FUNC(vme_xylogics451_device::iack_r));
	vme_berr().set([this] (int state) { if (!state) m_berr = true; });
}

void vme_xylogics451_device::device_start()
{
	xylogics450_device_base::device_start();

	save_item(NAME(m_berr));
	save_item(NAME(m_level));
	save_item(NAME(m_vector));
}

void vme_xylogics451_device::device_reset()
{
	u32 const config = m_config->read();
	offs_t const base = BIT(config, 0) ? 0xee48 : 0xee40;
	m_vector = BIT(config, 0) ? 0x49 : 0x48;
	m_level = BIT(config, 1, 3);

	// A16, supervisor and user
	for (vme::address_modifier am : { vme::AM_29, vme::AM_2d })
		vme_space(am).install_device(base, base | 7, *this, &vme_xylogics451_device::reg_map);

	xylogics450_device_base::device_reset();
}

void vme_xylogics451_device::reg_map(address_map &map)
{
	map(0x0, 0x5).lrw8(
		NAME([this] (offs_t offset) { return reg_r(offset ^ 1); }),
		NAME([this] (offs_t offset, u8 data) { reg_w(offset ^ 1, data); }));
}

bool vme_xylogics451_device::dma_read(u32 a, u16 &data, u16 mem_mask)
{
	m_berr = false;
	data = vme_read16<vme::AM_3d>((a & 0x00ffffff) >> 1, mem_mask);
	return !m_berr;
}

bool vme_xylogics451_device::dma_write(u32 a, u16 data, u16 mem_mask)
{
	m_berr = false;
	vme_write16<vme::AM_3d>((a & 0x00ffffff) >> 1, data, mem_mask);
	return !m_berr;
}

void vme_xylogics451_device::irq_out(bool state)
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

u8 vme_xylogics451_device::iack_r()
{
	return m_vector;
}
