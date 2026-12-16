// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-3/E expansion memory boards: 4 MB (3E204, 501-8031) and 12 MB
 * (3E212, 501-8030), byte parity.
 *
 * The CPU board's own 4 MB is at 0; the boards fill 4 MB steps from 4 to
 * 16 MB, chosen by J100 (FEH 800-4006-04, MEM-18 and MEM-19).  On the
 * 4 MB board one J100 position picks its step; on the 12 MB board each
 * position enables one of its three 4 MB banks, normally all three.
 * Parity is not modelled.
 */

#include "emu.h"
#include "mem.h"

namespace {

class sun3e_mem_device_base : public device_t, public device_sun3e_pbus_card_interface
{
public:
	// a board whose J100 moves stops answering at once; it answers at its
	// new steps from the next reset.  Hand-back happens here, not at reset,
	// so a board's reset can't undo a step another board has just taken.
	INPUT_CHANGED_MEMBER(j100_changed)
	{
		for (unsigned step = 0; step < 3; step++)
			if (BIT(m_mapped, step))
				slot().unmap((step + 1) << 22, ((step + 2) << 22) - 1);
		m_mapped = 0;
	}

protected:
	sun3e_mem_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned banks)
		: device_t(mconfig, type, tag, owner, clock)
		, device_sun3e_pbus_card_interface(mconfig, *this)
		, m_j100(*this, "J100")
		, m_banks(banks)
		, m_mapped(0)
	{
	}

	virtual void device_start() override ATTR_COLD
	{
		m_ram = make_unique_clear<u32[]>(m_banks << 20);
		save_pointer(NAME(m_ram), m_banks << 20);
	}

	// J100 is read at reset: install each 4 MB step the board answers at
	virtual void device_reset() override ATTR_COLD
	{
		for (unsigned step = 0; step < 3; step++)
		{
			int const bank = bank_at(step);
			if (bank >= 0)
			{
				offs_t const start = (step + 1) << 22;
				slot().space().install_ram(start, start + 0x3fffff, &m_ram[bank << 20]);
				m_mapped |= 1U << step;
			}
		}
	}

	// which of the board's banks answers at 4 MB step 0-2 (4, 8, 12 MB), or -1
	virtual int bank_at(unsigned step) const = 0;

	required_ioport m_j100;

private:
	unsigned const m_banks;
	std::unique_ptr<u32[]> m_ram;
	u8 m_mapped;
};

class sun3e_mem4_device : public sun3e_mem_device_base
{
public:
	sun3e_mem4_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: sun3e_mem_device_base(mconfig, SUN3E_MEM4, tag, owner, clock, 1)
	{
	}

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual int bank_at(unsigned step) const override { return (m_j100->read() == step) ? 0 : -1; }
};

class sun3e_mem12_device : public sun3e_mem_device_base
{
public:
	sun3e_mem12_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: sun3e_mem_device_base(mconfig, SUN3E_MEM12, tag, owner, clock, 3)
	{
	}

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual int bank_at(unsigned step) const override { return BIT(m_j100->read(), step) ? step : -1; }
};

INPUT_PORTS_START(mem4)
	PORT_START("J100")
	PORT_CONFNAME(0x03, 0x00, "J100 address") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(sun3e_mem_device_base::j100_changed), 0)
	PORT_CONFSETTING(0x00, "4-8 MB")
	PORT_CONFSETTING(0x01, "8-12 MB")
	PORT_CONFSETTING(0x02, "12-16 MB")
INPUT_PORTS_END

INPUT_PORTS_START(mem12)
	PORT_START("J100")
	PORT_CONFNAME(0x01, 0x01, "J100 4-8 MB") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(sun3e_mem_device_base::j100_changed), 0)
	PORT_CONFSETTING(0x00, DEF_STR(Off))
	PORT_CONFSETTING(0x01, DEF_STR(On))
	PORT_CONFNAME(0x02, 0x02, "J100 8-12 MB") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(sun3e_mem_device_base::j100_changed), 0)
	PORT_CONFSETTING(0x00, DEF_STR(Off))
	PORT_CONFSETTING(0x02, DEF_STR(On))
	PORT_CONFNAME(0x04, 0x04, "J100 12-16 MB") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(sun3e_mem_device_base::j100_changed), 0)
	PORT_CONFSETTING(0x00, DEF_STR(Off))
	PORT_CONFSETTING(0x04, DEF_STR(On))
INPUT_PORTS_END

ioport_constructor sun3e_mem4_device::device_input_ports() const { return INPUT_PORTS_NAME(mem4); }
ioport_constructor sun3e_mem12_device::device_input_ports() const { return INPUT_PORTS_NAME(mem12); }

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN3E_MEM4, device_sun3e_pbus_card_interface, sun3e_mem4_device, "sun3e_mem4", "Sun-3/E 4 MB Memory (501-8031)")
DEFINE_DEVICE_TYPE_PRIVATE(SUN3E_MEM12, device_sun3e_pbus_card_interface, sun3e_mem12_device, "sun3e_mem12", "Sun-3/E 12 MB Memory (501-8030)")
