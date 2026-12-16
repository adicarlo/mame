// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-3 memory expansion boards.  They are triple-height VME boards and
 * take a slot in the card cage, but the memory is on the CPU board's
 * private memory bus on P2 ("MEMORY EXPANSIONS and FPA are on the same
 * Private Memory bus", Sun-3 Customer Maintenance Training, Sep 88, 3-1),
 * so nothing here is on VME.
 *
 * 3/75, 3/110, 3/140, 3/150, 3/160, 3/180 (the Sun 3004 "Carrera" CPU and
 * its relatives, 2 or 4 MB on the CPU board):
 *
 *   501-1131  2 MB   byte parity
 *   501-1132  4 MB   byte parity
 *
 * Sun didn't support the 2 MB board in the 3/110 or 3/150 (Field Engineer
 * Handbook, 800-4006-04, SLOT-37); it is offered there anyway: nothing is
 * documented about why.
 *
 * Jumper J3101 (2 MB) or J3102 (4 MB) says how much is fitted.  Two
 * 8-position DIP switches give the board's place in memory: the switch
 * that is on in U3118 is its first megabyte (switch 1 = 0 MB, 2 = 2 MB
 * ... 8 = 14 MB) and the one on in U3119 its last (switch 1 = 1 MB, 2 =
 * 3 MB ... 8 = 15 MB).  The first 4 MB board is set U3118-3, U3119-4 (4
 * to 7 MB), the second U3118-5, U3119-6; 2 MB boards U3118-3, U3119-3,
 * then 4 and 4.  Switches 1 and 2 stay off: that memory is on the CPU
 * board (Training 3.10, 3-21 to 3-23, figure 3-16).  Up to three boards,
 * 16 MB in all (Sun-3 Configuration Guide, Oct 86, table 2-1).
 *
 * 3/260, 3/280 (the Sun 3200 CPU, which has no main memory of its own):
 *
 *   501-1102   8 MB  ECC
 *   501-1576  16 MB  ECC
 *   501-1254  32 MB  ECC
 *
 * Each board has three registers in the CPU's device (type 1) space at
 * 0x001e0000, address bits 7:6 being the board number set by a jumper on
 * the board and bits 3:0 the register (Sun-3 Architecture Manual, rev 2.0,
 * May 85, 10.4):
 *
 *   0  ECC Memory Enable, 16 bits
 *        5:0    base address, compared with address bits 27:22
 *        6      board enable; zero after reset
 *        7      ECC generation and checking on bus cycles
 *        8      scrub during refresh
 *        10:9   board size, read only: 4, 8, 16, 32 MB
 *        11,12  the Am2960's DM0 and DM1 pins
 *        15:13  board type, read only: 0
 *   4  Correctable Error, 32 bits, read only; a write to its high byte
 *      clears it
 *        0      a correctable error is latched
 *        23:1   its address, bits 25:3
 *        31:24  its syndrome
 *   8  ECC chip diagnostic, 64 bits, write only
 *
 * Once enabled the board answers when address bits 27:22 are at or above
 * its base and below the base plus its size (10.4.1).  That is how the boot
 * PROM finds memory: it reads each board number's size and gives the
 * boards bases one after the other, in board number order.  10.4.2 asks
 * for a base that is a multiple of the board's size and lets the board's
 * logic rely on it, but the rev 3.0 PROM does not keep to that when the
 * boards differ (an 8 MB board 0 puts a 16 MB board 1 at 8 MB), so the
 * comparison is done as 10.4.1 words it.
 *
 * The first board goes in slot 6 and further ones in slots 2, 3 and 4
 * (813-2018-05, 501-1102 Memory Board Configuration Procedures).
 *
 * Not modelled: parity on the 2 and 4 MB boards; error correction, the
 * scrub and the Am2960 on the ECC boards.  What the 3/2xx boot PROM's ECC
 * test looks for is answered by rote in diag_ram_r, carried over from the
 * driver and not derived from the Am2960 data sheet.
 *
 * Inferred, not from a document: a 2 or 4 MB board whose switches span
 * more than it holds answers only for what it holds; an ECC board's
 * register address bits 5:4 are not decoded and its diagnostic register
 * reads as zero.
 */

#include "emu.h"
#include "sun3_mem.h"

#include <bit>

namespace {

class vme_sun3_mem2061_device : public vme_sun3_mem_device_base
{
public:
	// the address comparison follows the switches as they are moved
	INPUT_CHANGED_MEMBER(switch_changed)
	{
		unmap_memory();
		map_memory();
	}

protected:
	vme_sun3_mem2061_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned megabytes)
		: vme_sun3_mem_device_base(mconfig, type, tag, owner, clock, megabytes)
		, m_first(*this, "U3118")
		, m_last(*this, "U3119")
		, m_mapped(false)
		, m_start(0)
		, m_end(0)
	{
	}

	virtual void device_start() override ATTR_COLD
	{
		vme_sun3_mem_device_base::device_start();
		save_item(NAME(m_mapped));
		save_item(NAME(m_start));
		save_item(NAME(m_end));
	}

	virtual void device_reset() override ATTR_COLD
	{
		unmap_memory();
		map_memory();
	}

	virtual void device_post_load() override ATTR_COLD
	{
		if (m_mapped)
			memory().install_ram(m_start, m_end, ram());
	}

private:
	void map_memory()
	{
		u8 const first = m_first->read();
		u8 const last = m_last->read();
		if (!first || !last)
			return;

		// the lowest switch on in U3118 and the highest on in U3119
		unsigned const first_mb = 2 * std::countr_zero(first);
		unsigned const last_mb = 2 * (std::bit_width(last) - 1) + 1;
		if (last_mb < first_mb)
			return;

		unsigned const mb = std::min(last_mb - first_mb + 1, megabytes());
		m_start = offs_t(first_mb) << 20;
		m_end = m_start + (offs_t(mb) << 20) - 1;
		memory().install_ram(m_start, m_end, ram());
		m_mapped = true;
	}

	void unmap_memory()
	{
		if (m_mapped)
			unmap(m_start, m_end);
		m_mapped = false;
	}

	required_ioport m_first;
	required_ioport m_last;

	bool m_mapped;
	offs_t m_start, m_end;
};

class vme_sun3_mem2_device : public vme_sun3_mem2061_device
{
public:
	vme_sun3_mem2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun3_mem2061_device(mconfig, VME_SUN3_MEM2, tag, owner, clock, 2)
	{
	}

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

class vme_sun3_mem4_device : public vme_sun3_mem2061_device
{
public:
	vme_sun3_mem4_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun3_mem2061_device(mconfig, VME_SUN3_MEM4, tag, owner, clock, 4)
	{
	}

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

class vme_sun3_ecc8_device : public vme_sun3_ecc_mem_device_base
{
public:
	vme_sun3_ecc8_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun3_ecc_mem_device_base(mconfig, VME_SUN3_ECC8, tag, owner, clock, 8)
	{
	}
};

class vme_sun3_ecc16_device : public vme_sun3_ecc_mem_device_base
{
public:
	vme_sun3_ecc16_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun3_ecc_mem_device_base(mconfig, VME_SUN3_ECC16, tag, owner, clock, 16)
	{
	}
};

class vme_sun3_ecc32_device : public vme_sun3_ecc_mem_device_base
{
public:
	vme_sun3_ecc32_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun3_ecc_mem_device_base(mconfig, VME_SUN3_ECC32, tag, owner, clock, 32)
	{
	}
};

// The documents set one switch on in each package, so each is shown as one
// choice of which.
#define SUN3_MEM_SWITCHES(first, last) \
	PORT_START("U3118") \
	PORT_DIPNAME(0xff, 1U << ((first) - 1), "U3118 switch on (first MB)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(vme_sun3_mem2061_device::switch_changed), 0) \
	PORT_DIPSETTING(0x00, "none") \
	PORT_DIPSETTING(0x01, "1 (0 MB)") \
	PORT_DIPSETTING(0x02, "2 (2 MB)") \
	PORT_DIPSETTING(0x04, "3 (4 MB)") \
	PORT_DIPSETTING(0x08, "4 (6 MB)") \
	PORT_DIPSETTING(0x10, "5 (8 MB)") \
	PORT_DIPSETTING(0x20, "6 (10 MB)") \
	PORT_DIPSETTING(0x40, "7 (12 MB)") \
	PORT_DIPSETTING(0x80, "8 (14 MB)") \
	PORT_START("U3119") \
	PORT_DIPNAME(0xff, 1U << ((last) - 1), "U3119 switch on (last MB)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(vme_sun3_mem2061_device::switch_changed), 0) \
	PORT_DIPSETTING(0x00, "none") \
	PORT_DIPSETTING(0x01, "1 (1 MB)") \
	PORT_DIPSETTING(0x02, "2 (3 MB)") \
	PORT_DIPSETTING(0x04, "3 (5 MB)") \
	PORT_DIPSETTING(0x08, "4 (7 MB)") \
	PORT_DIPSETTING(0x10, "5 (9 MB)") \
	PORT_DIPSETTING(0x20, "6 (11 MB)") \
	PORT_DIPSETTING(0x40, "7 (13 MB)") \
	PORT_DIPSETTING(0x80, "8 (15 MB)")

// as the first expansion board: 4 and 5 MB, or 4 to 7 MB
INPUT_PORTS_START(mem2)
	SUN3_MEM_SWITCHES(3, 3)
INPUT_PORTS_END

INPUT_PORTS_START(mem4)
	SUN3_MEM_SWITCHES(3, 4)
INPUT_PORTS_END

// the jumper block on the board's edge, one position per board number
INPUT_PORTS_START(ecc)
	PORT_START("BOARD")
	PORT_CONFNAME(0x03, 0x00, "Board number") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(vme_sun3_ecc_mem_device_base::board_changed), 0)
	PORT_CONFSETTING(0x00, "0")
	PORT_CONFSETTING(0x01, "1")
	PORT_CONFSETTING(0x02, "2")
	PORT_CONFSETTING(0x03, "3")
INPUT_PORTS_END

ioport_constructor vme_sun3_mem2_device::device_input_ports() const { return INPUT_PORTS_NAME(mem2); }
ioport_constructor vme_sun3_mem4_device::device_input_ports() const { return INPUT_PORTS_NAME(mem4); }

} // anonymous namespace


vme_sun3_mem_device_base::vme_sun3_mem_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned megabytes)
	: device_t(mconfig, type, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_memory(*this, finder_base::DUMMY_TAG, -1)
	, m_buserr(*this)
	, m_megabytes(megabytes)
{
}

void vme_sun3_mem_device_base::device_start()
{
	m_ram = make_unique_clear<u32 []>(m_megabytes << 18);
	save_pointer(NAME(m_ram), m_megabytes << 18);
}

void vme_sun3_mem_device_base::timeout()
{
	if (!machine().side_effects_disabled())
		m_buserr(1);
}

void vme_sun3_mem_device_base::unmap(offs_t start, offs_t end)
{
	m_memory->install_read_handler(start, end, read32smo_delegate(*this, [this] () { timeout(); return 0xffffffffU; }, "timeout_r"));
	m_memory->install_write_handler(start, end, write32smo_delegate(*this, [this] (u32 data) { timeout(); }, "timeout_w"));
}


vme_sun3_ecc_mem_device_base::vme_sun3_ecc_mem_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned megabytes)
	: vme_sun3_mem_device_base(mconfig, type, tag, owner, clock, megabytes)
	, m_device(*this, finder_base::DUMMY_TAG, -1)
	, m_board(*this, "BOARD")
	, m_enable(0)
	, m_ce(0)
	, m_diag{ 0, 0 }
	, m_reg_board(-1)
	, m_mapped(false)
	, m_mapped_at(0)
{
}

ioport_constructor vme_sun3_ecc_mem_device_base::device_input_ports() const
{
	return INPUT_PORTS_NAME(ecc);
}

void vme_sun3_ecc_mem_device_base::device_start()
{
	vme_sun3_mem_device_base::device_start();
	save_item(NAME(m_enable));
	save_item(NAME(m_ce));
	save_item(NAME(m_diag));
}

void vme_sun3_ecc_mem_device_base::device_reset()
{
	unmap_memory();
	m_enable = 0;
	m_ce = 0;
	m_diag[0] = m_diag[1] = 0;
	map_registers();
}

// the mapping follows the Enable register as loaded
void vme_sun3_ecc_mem_device_base::device_post_load()
{
	unmap_memory();
	map_memory();
}

INPUT_CHANGED_MEMBER(vme_sun3_ecc_mem_device_base::board_changed)
{
	map_registers();
}

// the registers answer at the board number's 0x40 bytes of the ECC page
void vme_sun3_ecc_mem_device_base::map_registers()
{
	int const board = m_board->read();
	if (board == m_reg_board)
		return;

	if (m_reg_board >= 0)
	{
		offs_t const old = 0x001e0000 + (m_reg_board << 6);
		m_device->install_read_handler(old, old + 0x3f, read32smo_delegate(*this, [this] () { timeout(); return 0xffffffffU; }, "timeout_r"));
		m_device->install_write_handler(old, old + 0x3f, write32smo_delegate(*this, [this] (u32 data) { timeout(); }, "timeout_w"));
	}

	offs_t const start = 0x001e0000 + (board << 6);
	m_device->install_readwrite_handler(start, start + 0x3f,
			read32s_delegate(*this, FUNC(vme_sun3_ecc_mem_device_base::reg_r)),
			write32s_delegate(*this, FUNC(vme_sun3_ecc_mem_device_base::reg_w)));
	m_reg_board = board;
}

u32 vme_sun3_ecc_mem_device_base::reg_r(offs_t offset, u32 mem_mask)
{
	switch (offset & 3)
	{
	case 0:
		return u32(m_enable | ((std::bit_width(megabytes() >> 2) - 1) << 9)) << 16;
	case 1:
		return m_ce;
	default:
		return 0;
	}
}

void vme_sun3_ecc_mem_device_base::reg_w(offs_t offset, u32 data, u32 mem_mask)
{
	switch (offset & 3)
	{
	case 0:
		if (ACCESSING_BITS_16_31)
		{
			u16 const mask = (mem_mask >> 16) & 0x19ff;
			unmap_memory();
			m_enable = (m_enable & ~mask) | ((data >> 16) & mask);
			map_memory();
		}
		break;
	case 1:
		if (ACCESSING_BITS_24_31)
			m_ce = 0;
		break;
	default:
		COMBINE_DATA(&m_diag[offset & 1]);
		break;
	}
}

offs_t vme_sun3_ecc_mem_device_base::base() const
{
	return offs_t(m_enable & 0x3f) << 22;
}

void vme_sun3_ecc_mem_device_base::map_memory()
{
	if (!BIT(m_enable, 6))
		return;

	m_mapped_at = base();
	offs_t const end = m_mapped_at + (offs_t(megabytes()) << 20) - 1;
	if (m_enable & 0x1800)
	{
		// the Am2960 is in one of its diagnostic modes
		memory().install_readwrite_handler(m_mapped_at, end,
				read32sm_delegate(*this, FUNC(vme_sun3_ecc_mem_device_base::diag_ram_r)),
				write32s_delegate(*this, FUNC(vme_sun3_ecc_mem_device_base::diag_ram_w)));
	}
	else
		memory().install_ram(m_mapped_at, end, ram());
	m_mapped = true;
}

void vme_sun3_ecc_mem_device_base::unmap_memory()
{
	if (m_mapped)
		unmap(m_mapped_at, m_mapped_at + (offs_t(megabytes()) << 20) - 1);
	m_mapped = false;
}

// What the 3/2xx boot PROM's ECC test expects, by rote (see above): with
// DM1 set and these diagnostic words written, a read latches the syndrome
// the test looks for, and the single-bit test reads its first word back
// with one bit wrong.
u32 vme_sun3_ecc_mem_device_base::diag_ram_r(offs_t offset)
{
	if (!machine().side_effects_disabled() && (m_enable & 0x18c0) == 0x10c0)
	{
		if (m_diag[0] == 0x01000000)
		{
			m_ce = (m_ce & 0x00ffffff) | 0x8f000000;
			if (offset == 0)
				return 0x80000000;
		}
		else if (m_diag[0] == 0x01000200)
			m_ce = (m_ce & 0x00ffffff) | 0xfc000000;
	}
	return ram()[offset];
}

void vme_sun3_ecc_mem_device_base::diag_ram_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&ram()[offset]);
}


DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN3_MEM2, vme_sun3_mem_device_base, vme_sun3_mem2_device, "vme_sun3_mem2", "Sun-3 2 MB Memory Expansion (501-1131)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN3_MEM4, vme_sun3_mem_device_base, vme_sun3_mem4_device, "vme_sun3_mem4", "Sun-3 4 MB Memory Expansion (501-1132)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN3_ECC8, vme_sun3_ecc_mem_device_base, vme_sun3_ecc8_device, "vme_sun3_ecc8", "Sun-3 8 MB ECC Memory (501-1102)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN3_ECC16, vme_sun3_ecc_mem_device_base, vme_sun3_ecc16_device, "vme_sun3_ecc16", "Sun-3 16 MB ECC Memory (501-1576)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN3_ECC32, vme_sun3_ecc_mem_device_base, vme_sun3_ecc32_device, "vme_sun3_ecc32", "Sun-3 32 MB ECC Memory (501-1254)")
