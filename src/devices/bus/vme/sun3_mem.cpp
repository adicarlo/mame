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
 * 3/260, 3/280 (the Sun 3200 CPU) and 3/460, 3/470, 3/480 (the Sun 3400),
 * which have no main memory of their own:
 *
 *   501-1102   8 MB  ECC
 *   501-1576  16 MB  ECC
 *   501-1254  32 MB  ECC, not for the Sun 3400 (Field Engineer Handbook,
 *                    800-4006-04, CPU-44)
 *
 * Each board has three registers in the CPU's device (type 1) space at
 * 0x001e0000 (0x6a1e0000 on the Sun 3400), address bits 7:6 being the
 * board number set by a jumper on the board and bits 3:0 the register
 * (Sun-3 Architecture Manual, rev 2.0, May 85, 10.4):
 *
 *   0  ECC Memory Enable, 16 bits
 *        5:0    base address, compared with address bits 27:22 (type 0)
 *               or 27:24 (type 1)
 *        6      board enable; zero after reset
 *        7      ECC generation and checking on bus cycles
 *        8      scrub during refresh
 *        10:9   board size, read only: 4, 8, 16, 32 MB
 *        11,12  the Am2960's DM0 and DM1 pins
 *        15:13  board type, read only: 0, or 1 on the 16 and 32 MB boards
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
 * for a base that is a multiple of the board's size, so larger boards have
 * to come first.
 *
 * The manual only has board type 0.  That the 16 and 32 MB boards are type
 * 1, with the base in units of 16 MB, is inferred from two boot PROMs: the
 * 3/2xx's (rev 2.7) shifts the base that far when bit 13 is set, the
 * 3/4xx's (rev 3.0) when the size is 16 or 32 MB.
 *
 * The first board goes in slot 6 and further ones in slots 2, 3 and 4 of
 * the 3/260 (813-2018-05, 501-1102 Memory Board Configuration Procedures).
 *
 * Four Am2960s check each 64-bit word against 8 check bits.  Emulated
 * memory has no errors, so the code only matters in the Am2960's
 * diagnostic detect mode (DM1 set, DM0 clear), where reads are checked
 * against check bits taken from the diagnostic register instead of from
 * memory; the boot PROMs test error reporting that way.  The code itself
 * comes from the 3/4xx boot PROM (rev 3.0), which has a table of the
 * check bits to force for an error in each of the 64 data bits and the
 * syndrome to expect.
 *
 * Not modelled: parity on the 2 and 4 MB boards; on the ECC boards the
 * scrub and the other diagnostic modes.
 *
 * Inferred, not from a document: a 2 or 4 MB board whose switches span
 * more than it holds answers only for what it holds; an ECC board's
 * register address bits 5:4 are not decoded and its diagnostic register
 * reads as zero.  The syndrome of an uncorrectable error appears in the
 * Correctable Error register without its status bit: the 3/4xx PROM's test
 * looks for the syndrome there, and the manual doesn't mention the case.
 */

#include "emu.h"
#include "sun3_mem.h"

#include <algorithm>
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

DEVICE_INPUT_DEFAULTS_START(ecc_board1)
	DEVICE_INPUT_DEFAULTS("BOARD", 0x03, 0x01)
DEVICE_INPUT_DEFAULTS_END

DEVICE_INPUT_DEFAULTS_START(ecc_board2)
	DEVICE_INPUT_DEFAULTS("BOARD", 0x03, 0x02)
DEVICE_INPUT_DEFAULTS_END

DEVICE_INPUT_DEFAULTS_START(ecc_board3)
	DEVICE_INPUT_DEFAULTS("BOARD", 0x03, 0x03)
DEVICE_INPUT_DEFAULTS_END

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
	, m_ce_cb(*this)
	, m_ue_cb(*this)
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

void vme_sun3_ecc_mem_device_base::set_board_number(vme_slot_device &slot, unsigned board)
{
	static input_device_default const *const numbers[] = { nullptr, DEVICE_INPUT_DEFAULTS_NAME(ecc_board1), DEVICE_INPUT_DEFAULTS_NAME(ecc_board2), DEVICE_INPUT_DEFAULTS_NAME(ecc_board3) };
	for (char const *const option : { "mem8", "mem16", "mem32" })
	{
		if (slot.option(option))
			slot.set_option_device_input_defaults(option, numbers[board]);
	}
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
	m_ce_cb(0);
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
		return u32(m_enable | ((std::bit_width(megabytes() >> 2) - 1) << 9) | (type() << 13)) << 16;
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
		{
			m_ce = 0;
			m_ce_cb(0);
		}
		break;
	default:
		COMBINE_DATA(&m_diag[offset & 1]);
		break;
	}
}

unsigned vme_sun3_ecc_mem_device_base::type() const
{
	return (megabytes() >= 16) ? 1 : 0;
}

offs_t vme_sun3_ecc_mem_device_base::base() const
{
	return type() ? (offs_t(m_enable & 0x0f) << 24) : (offs_t(m_enable & 0x3f) << 22);
}

void vme_sun3_ecc_mem_device_base::map_memory()
{
	if (!BIT(m_enable, 6))
		return;

	m_mapped_at = base();
	m_mapped = true;
	install_memory();
}

void vme_sun3_ecc_mem_device_base::install_memory()
{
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
}

void vme_sun3_ecc_mem_device_base::unmap_memory()
{
	if (!m_mapped)
		return;

	unmap(m_mapped_at, m_mapped_at + (offs_t(megabytes()) << 20) - 1);
	m_mapped = false;

	// The 3/4xx PROM enables every board at 0 before it gives them their
	// bases, so another board may still answer at these addresses.
	for (device_vme_card_interface &card : device_interface_enumerator<device_vme_card_interface>(*owner()->owner()))
	{
		auto *const board = dynamic_cast<vme_sun3_ecc_mem_device_base *>(&card);
		if (board && board->m_mapped)
			board->install_memory();
	}
}

// The syndrome of an error in each data bit, from bit 63 (bit 31 of the
// first longword) down.  It is also what each data bit contributes to the
// check bits.
static u8 const s_syndrome[64] =
{
	0x8f, 0x8a, 0x92, 0x94, 0x97, 0x98, 0x9b, 0x9d,
	0x62, 0x64, 0x67, 0x68, 0x6b, 0x6d, 0x70, 0x75,
	0x4f, 0x4a, 0x52, 0x54, 0x57, 0x58, 0x5b, 0x5d,
	0xa2, 0xa4, 0xa7, 0xa8, 0xab, 0xad, 0xb0, 0xb5,
	0x0e, 0x0b, 0x13, 0x15, 0x16, 0x19, 0x1a, 0x1c,
	0xe3, 0xe5, 0xe6, 0xe9, 0xea, 0xec, 0xf1, 0xf4,
	0xce, 0xcb, 0xd3, 0xd5, 0xd6, 0xd9, 0xda, 0xdc,
	0x23, 0x25, 0x26, 0x29, 0x2a, 0x2c, 0x31, 0x34,
};

// check bits for a 64-bit word; two of the eight are inverted, so that an
// all-zero word doesn't have all-zero check bits
static u8 check_bits(u64 data)
{
	u8 check = 0x0c;
	for (unsigned i = 0; i < 64; i++)
	{
		if (BIT(data, 63 - i))
			check ^= s_syndrome[i];
	}
	return check;
}

// a read in the Am2960's diagnostic detect mode
u32 vme_sun3_ecc_mem_device_base::diag_ram_r(offs_t offset)
{
	// DM1 set, DM0 clear, checking enabled
	if (machine().side_effects_disabled() || (m_enable & 0x1880) != 0x1080)
		return ram()[offset];

	u64 data = (u64(ram()[offset & ~1]) << 32) | ram()[offset | 1];

	// the check bits are spread over the four chips' diagnostic registers
	u8 const forced = (BIT(m_diag[0], 24) << 7) | (BIT(m_diag[0], 9) << 6) | bitswap<6>(m_diag[1] >> 10, 0, 1, 2, 3, 4, 5);
	u8 const syndrome = check_bits(data) ^ forced;
	if (syndrome)
	{
		// one wrong data bit or one wrong check bit can be put right
		u8 const *const bad_bit = std::find(std::begin(s_syndrome), std::end(s_syndrome), syndrome);
		bool const bad_data = bad_bit != std::end(s_syndrome);
		bool const correctable = bad_data || std::has_single_bit(syndrome);
		if (bad_data)
			data ^= u64(1) << (63 - (bad_bit - std::begin(s_syndrome)));

		// the first correctable error is kept until the register is cleared
		if (!BIT(m_ce, 0))
		{
			offs_t const address = m_mapped_at + (offset << 2);
			m_ce = (u32(syndrome) << 24) | (BIT(address, 3, 23) << 1) | (correctable ? 1 : 0);
			if (correctable)
				m_ce_cb(1);
		}
		if (!correctable)
			m_ue_cb(1);
	}

	return BIT(offset, 0) ? u32(data) : u32(data >> 32);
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
