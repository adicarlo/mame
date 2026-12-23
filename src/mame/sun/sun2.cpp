// license:BSD-3-Clause
// copyright-holders:Miodrag Milanovic, R. Belmont
/***************************************************************************

        Sun-2 Models
        ------------

    2/120
        Processor(s):   68010 @ 10MHz
        CPU:            501-1007/1051
        Chassis type:   deskside
        Bus:            Multibus (9 slots)
        Oscillator(s):  39.3216MHz
        Memory:         7M physical
        Notes:          First machines in deskside chassis. Serial
                        microswitch keyboard (type 2), Mouse Systems
                        optical mouse (Sun-2).

    2/100U
        Processor(s):   68010 @ 10MHz
        CPU:            501-1007
        Bus:            Multibus
        Notes:          Upgraded Sun 100. Replaced CPU and memory boards
                        with first-generation Sun-2 CPU and memory
                        boards so original customers could run SunOS
                        1.x. Still has parallel kb/mouse interface so
                        type 1 keyboards and Sun-1 mice could be
                        connected.

    2/150U
        Notes:          Apparently also an upgraded Sun-1.

    2/170
        Chassis type:   rackmount
        Bus:            Multibus (15 slots)
        Notes:          Rackmount version of 2/120, with more slots.
                        Standard without the video board, so without
                        monitor, keyboard and mouse; the console is
                        serial port A.

    2/50
        Processor(s):   68010 @ 10MHz
        CPU:            501-1141/1142/1143/1426/1427/1428
        Chassis type:   wide pizza box
        Bus:            VME (2 slots)
        Oscillator(s):  19.6608MHz, 16MHz (Ethernet/VMEbus), 100MHz
                        (video), 24MHz ("for special applications")
        Memory:         8M physical (1, 2 or 4M on the CPU board,
                        up to 4M on a memory expansion board)
        Notes:          The (type 2) keyboard and mouse attach via an
                        adapter that accepts two modular plugs and
                        attaches to a DB15 port; later on, units were
                        apparently shipped with type 3 keyboards. The
                        CPU boards have a double-width back panel but
                        are otherwise identical to those in the 2/130
                        and 2/160.

    2/130
    2/160
        Processor(s):   68010 @ 10MHz
        CPU:            501-1144/1145/1146/1429/1430/1431
        Chassis type:   deskside
        Bus:            VME (12 slots)
        Memory:         8M physical (1, 2 or 4M on the CPU board,
                        up to 4M on a memory expansion board)
        Notes:          First machine in 12-slot deskside VME chassis.
                        Has four-fan cooling tray instead of six as in
                        later machines, which led to cooling problems
                        with lots of cards. Backplane has only four P2
                        memory connectors bussed instead of six as in
                        later 12-slot backplanes; SCSI passthrough is in
                        slot 6 instead of 7 as in later 12-slot
                        backplanes. Upgradeable to a 3/160 by replacing
                        the CPU board. The 2/130 is the monochrome
                        model and the 2/160 the color one; the boards
                        are otherwise the same. (The setup.cards file
                        of SunOS 3.2 and 3.5 gives only the 2/160 and
                        the 3/160C, not the 2/130 or the 3/160M, the
                        larger swap space.)


        25/08/2009 Skeleton driver.
        31/05/2016 Main screen turn on.

How the architecture works:
    - There are 3 address sub-spaces: CPU layer, MMU layer, and device layer
    - CPU layer uses MOVS instructions to output FC 3.
    - CPU layer: the low-order address bits A4-A1 specify the device
        0100x = ID Prom
        0101x = Diagnostic register (8 bits, 8 LEDs, bit = 0 for ON, 1 for OFF)
        0110x = Bus error register
        0111x = System enable register

        Bits A5+ address the actual individual parts of these things.  ID Prom bytes
        are at 0x0008, 0x0808, 0x1008, 0x1808, 0x2008, 0x2808, 0x3008, etc.

        System enable bits:
            b0 = enable parity generation
            b1 = cause level 1 IRQ
            b2 = cause level 2 IRQ
            b3 = cause level 3 IRQ
            b4 = enable parity error checking
            b5 = enable DVMA
            b6 = enable all interrupts
            b7 = boot state (0 = boot, 1 = normal)
                In boot state, all supervisor program reads go to the EPROM.

    - MMU layer: also accessed via FC 3
        PAGE MAP at 0 + V
        SEGMENT MAP at 4 + V
        CONTEXT REG at 6 + V

    There are 8 hardware contexts.  Supervisor and User FCs can have different contexts.

    Segment map is 4096 entries, from bits 23-15 of the virtual address + 3 context bits.
    Entries are 8 bits, which point to a page map entry group (PMEG), which is 16 consecutive
    page table entries (32 KB of space).

    Page map is 4096 entries each mapping a 2K page.  There are 256 groups of 16 entries;
    the PMEG points to these 256 groups.  The page map contains a 20-bit page number,
    which combines with the 11 low bits of the original address to get a 31-bit physical address.
    The entry from 0-15 is picked with bits 15-11 of the original address.

    Page map entries are written to the PMEG determined by their segment map entry; you must
    set the segment map validly in order to write to the page map.  This is how they get away
    with having 16 MB of segment entries and only 8 MB of PMEGs.

    See http://sunstuff.org/Sun-Hardware-Ref/s2hr/part2
****************************************************************************/

#include "emu.h"

#include "bus/multibus/3c400.h"
#include "bus/multibus/sun1_video.h"
#include "bus/multibus/multibus.h"
#include "bus/multibus/sun2_video.h"
#include "bus/multibus/sun_sc.h"
#include "bus/multibus/sun_ie.h"
#include "bus/multibus/cdoctal.h"
#include "bus/multibus/sun3mb.h"
#include "bus/multibus/sun1_color.h"
#include "bus/multibus/sun_ar.h"
#include "bus/multibus/tapemaster.h"
#include "bus/multibus/xylogics.h"
#include "bus/rs232/rs232.h"
#include "bus/sunkbd/sunkbd.h"
#include "bus/sunmouse/sunmouse.h"
#include "bus/sunpar/sunpar.h"
#include "bus/vme/vme.h"
#include "bus/vme/sun2_mem.h"
#include "bus/vme/sun_cg.h"
#include "bus/vme/sun_ie.h"
#include "bus/vme/sun_sc.h"
#include "bus/vme/xylogics451.h"
#include "cpu/m68000/m68010.h"
#include "machine/am9513.h"
#include "machine/bankdev.h"
#include "machine/i82586.h"
#include "machine/input_merger.h"
#include "machine/mm58167.h"
#include "machine/ram.h"
#include "machine/z80scc.h"
#include "video/sun2_bw2.h"

//#define VERBOSE 1
#include "logmacro.h"

#include "sunleds.lh"


namespace {

#define SCC1_TAG        "scc1"
#define SCC2_TAG        "scc2"
#define RS232A_TAG      "rs232a"
#define RS232B_TAG      "rs232b"
#define KEYBOARD_TAG    "keyboard"
#define MOUSE_TAG       "mouseport"

// page table entry constants
#define PM_VALID    (0x80000000)    // page is valid
#define PM_PROTMASK (0x7e000000)    // protection mask
#define PM_TYPEMASK (0x01c00000)    // type mask
#define PM_ACCESSED (0x00200000)    // accessed flag
#define PM_MODIFIED (0x00100000)    // modified flag

// bus error register (a set bit names the cause, except PAGEVALID)
#define BE_PARERRL   (0x01)         // parity error in the low byte of an earlier memory read
#define BE_PARERRU   (0x02)         // and in the high byte
#define BE_PROTERR   (0x08)         // the page's protection bits refuse the access
#define BE_TIMEOUT   (0x04)         // nothing answered the cycle
#define BE_BUSMASTER (0x10)         // 2/120: the CPU board was driving the Multibus (AEN)
#define BE_VMEBERR   (0x40)         // a VME slave ended the cycle with BERR* (2/50 schematic sheet 5; the manuals call the bit reserved)
#define BE_PAGEVALID (0x80)         // the page map entry was valid

class sun2_state : public driver_device
{
public:
	sun2_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_rom(*this, "bootprom")
		, m_idprom(*this, "idprom")
		, m_ram(*this, RAM_TAG)
		, m_type0space(*this, "type0")
		, m_type1space(*this, "type1")
		, m_type2space(*this, "type2")
		, m_type3space(*this, "type3")
		, m_edlc(*this, "edlc")
		, m_vme(*this, "vme")
		, m_multibus(*this, "multibus")
		, m_bw2(*this, "bw2")
		, m_video_slot(*this, "slot6")
		, m_j2kbd(*this, "j2kbd")
		, m_j2mouse(*this, "j2mouse")
		, m_j801(*this, "J801")
		, m_leds(*this, "led%u", 0U)
	{ }

	void sun2_120(machine_config &config);
	void sun2_170(machine_config &config);
	void sun1_100u(machine_config &config);
	void sun1_150u(machine_config &config);
	void sun2vme(machine_config &config);
	void sun2_50(machine_config &config);
	void sun2_130(machine_config &config);
	void sun2_160(machine_config &config);

private:
	required_device<m68010_device> m_maincpu;
	required_memory_region m_rom, m_idprom;
	required_device<ram_device> m_ram;
	required_device<address_map_bank_device> m_type0space, m_type1space, m_type2space, m_type3space;
	optional_device<i82586_device> m_edlc;
	optional_device<vme_bus_device> m_vme;
	optional_device<multibus_device> m_multibus;
	optional_device<sun2_bw2_device> m_bw2;             // the 2/50's frame buffer
	optional_device<multibus_slot_device> m_video_slot; // the 2/120's and 2/170's video board
	optional_device<sun_par_port_device> m_j2kbd, m_j2mouse; // the Multibus CPU board's parallel port
	optional_ioport m_j801;
	output_finder<8> m_leds;    // the CPU board's diagnostic LEDs, by register bit

	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void update_leds();
	void idprom_mac();

	uint16_t mmu_r(offs_t offset, uint16_t mem_mask = ~0);
	void mmu_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0);
	uint16_t tl_mmu_r(uint8_t fc, offs_t offset, uint16_t mem_mask);
	void tl_mmu_w(uint8_t fc, offs_t offset, uint16_t data, uint16_t mem_mask);
	uint16_t ram_r(offs_t offset, uint16_t mem_mask = ~0);
	void ram_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0);
	uint8_t ethernet_r();
	void ethernet_w(uint8_t data);
	void ethernet_int_w(int state);
	uint16_t parallel_r();
	uint16_t edlc_mmu_r(offs_t offset, uint16_t mem_mask);
	void edlc_mmu_w(offs_t offset, uint16_t data, uint16_t mem_mask);

	void vme(machine_config &config) ATTR_COLD;
	void keyboard_mouse(machine_config &config);
	void serial_ports(machine_config &config);
	uint16_t vme_lo_r(offs_t offset, uint16_t mem_mask = ~0) { return vme_master(offset << 1, 0, mem_mask, false); }
	void vme_lo_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0) { vme_master(offset << 1, data, mem_mask, true); }
	uint16_t vme_hi_r(offs_t offset, uint16_t mem_mask = ~0) { return vme_master(0x800000 | (offset << 1), 0, mem_mask, false); }
	void vme_hi_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0) { vme_master(0x800000 | (offset << 1), data, mem_mask, true); }
	uint16_t vme_master(offs_t addr, uint16_t data, uint16_t mem_mask, bool write);
	uint32_t vme_slave_r(offs_t offset, uint32_t mem_mask = ~0);
	void vme_slave_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	bool vme_slave(offs_t va, bool write, uint16_t &data, uint16_t mem_mask);
	bool dvma(offs_t va, bool write, uint16_t &data, uint16_t mem_mask);
	void bus_error(uint8_t cause);
	uint16_t mbus_mem_r(offs_t offset, uint16_t mem_mask = ~0) { return mbus_master(AS_PROGRAM, (offset << 1) & 0xfffff, 0, mem_mask, false); }
	void mbus_mem_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0) { mbus_master(AS_PROGRAM, (offset << 1) & 0xfffff, data, mem_mask, true); }
	uint16_t mbus_io_r(offs_t offset, uint16_t mem_mask = ~0) { return mbus_master(AS_IO, (offset << 1) & 0xffff, 0, mem_mask, false); }
	void mbus_io_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0) { mbus_master(AS_IO, (offset << 1) & 0xffff, data, mem_mask, true); }
	uint16_t mbus_master(int spacenum, offs_t addr, uint16_t data, uint16_t mem_mask, bool write);
	uint16_t mbus_slave_r(offs_t offset, uint16_t mem_mask = ~0);
	void mbus_slave_w(offs_t offset, uint16_t data, uint16_t mem_mask = ~0);
	void sun2mbus(machine_config &config) ATTR_COLD;
	void multibus(machine_config &config) ATTR_COLD;
	bool parity_abort(uint32_t pte, uint8_t fc);
	bool page_fault(uint32_t pte, uint8_t fc, bool write);
	void cpu_reset_w(int state);
	void cpu_halt_w(int state);
	TIMER_CALLBACK_MEMBER(watchdog_reset);
	void reset_board();
	void reset_bus();
	void update_irqs();
	void set_irq(unsigned level, bool state);
	template <unsigned L> void irq_w(int state) { set_irq(L, state); }
	template <unsigned L> void vme_irq_w(int state);
	template <unsigned L> void mbus_irq_w(int state);
	uint8_t iack_r(offs_t offset);
	void cpu_space_map(address_map &map) ATTR_COLD;
	void vmetype2space_vme_map(address_map &map) ATTR_COLD;
	void vmetype3space_vme_map(address_map &map) ATTR_COLD;

	void mbustype0space_map(address_map &map) ATTR_COLD;
	void mbustype1space_map(address_map &map) ATTR_COLD;
	void mbustype2space_map(address_map &map) ATTR_COLD;
	void mbustype3space_map(address_map &map) ATTR_COLD;
	void sun2_mem(address_map &map) ATTR_COLD;
	void edlc_mem(address_map &map) ATTR_COLD;
	void vmetype0space_map(address_map &map) ATTR_COLD;
	void vmetype1space_map(address_map &map) ATTR_COLD;
	void vmetype2space_map(address_map &map) ATTR_COLD;
	void vmetype3space_map(address_map &map) ATTR_COLD;

	uint16_t *m_rom_ptr, *m_ram_ptr;
	offs_t m_rom_mask;          // the PROM pair's size in words, less one
	uint8_t *m_idprom_ptr;
	device_network_interface *m_nic;    // the Ethernet interface, if any
	std::array<u8, 6> m_nic_default;    // its address before the configuration
	uint16_t m_diagreg, m_sysenable, m_buserror;
	uint16_t m_context;
	uint8_t m_segmap[8][512];
	uint32_t m_pagemap[4097];
	uint32_t m_ram_size, m_ram_size_words;
	std::unique_ptr<uint16_t []> m_main_ram; // the CPU board's memory, then the expansion board's
	std::unique_ptr<uint8_t []> m_parity_bad; // per RAM word: bit 0 the low byte holds wrong parity, bit 1 the high byte
	uint8_t m_parerr;           // the parity error flip-flops, as bus error register bits
	multibus_sun2_video_device *m_video = nullptr;
	sun2_bw2_device *m_fb = nullptr; // the frame buffer, wherever it is
	uint8_t m_ethernet_status;
	bool m_ethernet_err;        // a bus error on an 82586 cycle, until its reset

	uint8_t m_fc;               // function code of the access being translated
	offs_t m_fault_va;          // and its virtual address and direction, for the bus error frame
	bool m_fault_write;
	bool m_dvma_cycle;          // the MMU is translating for a bus master, not the CPU
	bool m_dvma_error;
	bool m_vme_cycle;           // the CPU is master of a VME cycle
	bool m_vme_berr, m_vme_bto;
	bool m_mbus_cycle;          // the CPU is master of a Multibus cycle
	bool m_mbus_selfref;        // and the cycle came back to the board's own DVMA slave
	uint8_t m_onboard_irq, m_vme_irq, m_mbus_irq;
	memory_access<24, 1, 0, ENDIANNESS_LITTLE>::specific m_mbus_mem;
	memory_access<16, 1, 0, ENDIANNESS_LITTLE>::specific m_mbus_io;
	bool m_watchdog;            // a watchdog reset is on its way
};

/*
    Main memory parity (2/50 Engineering Manual 3.12.4, Architecture Manual
    4.4 and 4.5).  Each byte has a parity bit.  A write stores odd parity
    while EN.PAR (system enable bit 0) is set and even parity, which is
    wrong, while it is clear; that is how software tests the checker.  So
    all that has to be kept for a byte is whether it was last written with
    EN.PAR clear.

    A read of a byte with wrong parity sets that byte's error flip-flop,
    provided EN.PARERR (bit 4) is set; clear, it holds both flip-flops
    reset.  The error is found too late to stop the read.  Instead the
    CPU's next cycle that can take a bus error is aborted (see
    parity_abort), wherever it points.  Only page type 0 memory has parity;
    the 2/50 frame buffer has none.

    The parity RAM's power-on contents are undefined, and software writes
    all of memory before it enables checking.  Here it starts out good.

    Inferred: a byte read checks only that byte; a parity error on a DVMA
    read aborts the bus master's cycle (Architecture Manual 7) and is not
    reported to the CPU as well.
*/
uint16_t sun2_state::ram_r(offs_t offset, uint16_t mem_mask)
{
	if (offset >= m_ram_size_words)
		return 0xffff;

	if (BIT(m_sysenable, 4) && !machine().side_effects_disabled())
	{
		uint8_t const bad = m_parity_bad[offset] & ((ACCESSING_BITS_0_7 ? BE_PARERRL : 0) | (ACCESSING_BITS_8_15 ? BE_PARERRU : 0));
		if (bad && m_dvma_cycle)
			m_dvma_error = true;
		else
			m_parerr |= bad;
	}
	return m_ram_ptr[offset];
}

void sun2_state::ram_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	if (offset < m_ram_size_words)
	{
		COMBINE_DATA(&m_ram_ptr[offset]);
		uint8_t const written = (ACCESSING_BITS_0_7 ? BE_PARERRL : 0) | (ACCESSING_BITS_8_15 ? BE_PARERRU : 0);
		m_parity_bad[offset] = (m_parity_bad[offset] & ~written) | (BIT(m_sysenable, 0) ? 0 : written);
	}

	// copy mode: the frame buffer watches the writes to main memory
	// (Architecture Manual 6.2; 2/50 schematic sheet 16, U1623)
	if (m_fb)
		m_fb->copy_w(offset, data, mem_mask);
}

uint16_t sun2_state::mmu_r(offs_t offset, uint16_t mem_mask)
{
	return tl_mmu_r(m_maincpu->get_fc(), offset, mem_mask);
}

uint16_t sun2_state::tl_mmu_r(uint8_t fc, offs_t offset, uint16_t mem_mask)
{
	if ((fc == 3) && !machine().side_effects_disabled())
	{
		if (offset & 0x4)   // set for CPU space
		{
			switch (offset & 7)
			{
				case 4:
					LOG("sun2: Read IDPROM @ %x (PC=%x)\n", offset<<1, m_maincpu->pc());
					return m_idprom_ptr[(offset>>10) & 0x1f]<<8;

				case 5:
					LOG("sun2: Read diag reg\n");
					return m_diagreg;

				case 6:
					LOG("sun2: Read bus error @ PC %x\n", m_maincpu->pc());
					return m_buserror;

				case 7:
					LOG("sun2: Read sysenable\n");
					return m_sysenable;
			}
		}
		else                // clear for MMU space
		{
			int page;

			switch (offset & 3)
			{
				case 0: // page map
				case 1:
					page = m_segmap[m_context & 7][offset >> 14] << 4;
					page += ((offset >> 10) & 0xf);

					LOG("sun2: Read page map at %x (entry %d)\n", offset<<1, page);
					if (offset & 1) // low-order 16 bits
					{
						return m_pagemap[page] & 0xffff;
					}
					return m_pagemap[page] >> 16;

				case 2: // segment map
					LOG("sun2: Read segment map at %x (entry %d, user ctx %d)\n", offset<<1, offset>>14, m_context & 7);
					return m_segmap[m_context & 7][offset >> 14];

				case 3: // context reg
					LOG("sun2: Read context reg\n");
					return m_context;
			}
		}
	}

	// boot mode?
	if ((fc == M68K_FC_SUPERVISOR_PROGRAM) && !(m_sysenable & 0x80))
	{
		return m_rom_ptr[offset & m_rom_mask];
	}

	// debugger hack
	if (machine().side_effects_disabled() && (offset >= (0xef0000>>1)) && (offset <= (0xefffff>>1)))
	{
		return m_rom_ptr[offset & m_rom_mask];
	}

	// it's translation time
	m_fc = fc;
	m_fault_va = offset << 1;
	m_fault_write = false;
	uint8_t context = (fc & 4) ? ((m_context >> 8) & 7) : (m_context & 7);
	uint8_t pmeg = m_segmap[context][offset >> 14];
	uint32_t entry = (pmeg << 4) + ((offset >> 10) & 0xf);

	LOG("sun2: Context = %d, pmeg = %d, offset >> 14 = %x, entry = %d, page = %d\n", context, pmeg, offset >> 14, entry, (offset >> 10) & 0xf);

	if (parity_abort(m_pagemap[entry], fc) || page_fault(m_pagemap[entry], fc, false))
		return 0xffff;

	if (m_pagemap[entry] & PM_VALID)
	{
		m_pagemap[entry] |= PM_ACCESSED;

		// Sun2 implementations only use 12 bits from the page entry
		uint32_t tmp = (m_pagemap[entry] & 0xfff) << 10;
		tmp |= (offset & 0x3ff);

		if (!machine().side_effects_disabled())
			LOG("sun2: Translated addr: %08x, type %d (page %d page entry %08x, orig virt %08x, FC %d)\n", tmp << 1, (m_pagemap[entry] >> 22) & 7, entry, m_pagemap[entry], offset<<1, fc);

		switch ((m_pagemap[entry] >> 22) & 7)
		{
			case 0: // type 0 space
				return m_type0space->read16(tmp, mem_mask);

			case 1: // type 1 space
				// EPROM space is special: the MMU has a trap door
				// where the original bits of the virtual address are
				// restored so that the entire EPROM (32K, or 64K with
				// 27256s) can be accessed via a 2K single page view.  This isn't
				// obvious in the sun2 manual, but the sun3 manual
				// (sun3 has the same mechanism) explains it well.
				// the 2/50 ROM tests this specifically at $EF0DF0.
				if (m_idprom_ptr[1] == 0x02)    // 2/50 VMEbus has EPROM at 0x7F0000
				{
					if ((tmp >= (0x7f0000>>1)) && (tmp <= (0x7f07ff>>1)))
					{
						return m_rom_ptr[offset & m_rom_mask];
					}
				}
				else    // Multibus has EPROM at 0x000000
				{
					if (tmp <= (0x7ff>>1))
					{
						return m_rom_ptr[offset & m_rom_mask];
					}
				}

				LOG("read device space @ %x\n", tmp<<1);
				return m_type1space->read16(tmp, mem_mask);

			case 2: // type 2 space
				return m_type2space->read16(tmp, mem_mask);

			case 3: // type 3 space
				return m_type3space->read16(tmp, mem_mask);
		}
	}
	else
	{
		if (!machine().side_effects_disabled())
			logerror("sun2: pagemap entry not valid!\n");
	}

	if (!machine().side_effects_disabled())
		logerror("sun2: Unmapped read @ %08x (FC %d, mask %04x, PC=%x, seg %x)\n", offset<<1, fc, mem_mask, m_maincpu->pc(), offset>>15);

	return 0xffff;
}

void sun2_state::mmu_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	tl_mmu_w(m_maincpu->get_fc(), offset, data, mem_mask);
}

void sun2_state::tl_mmu_w(uint8_t fc, offs_t offset, uint16_t data, uint16_t mem_mask)
{
	LOG("sun2: Write %04x (FC %d, mask %04x, PC=%x) to %08x\n", data, fc, mem_mask, m_maincpu->pc(), offset<<1);

	if (fc == 3)
	{
		if (offset & 0x4)   // set for CPU space
		{
			switch (offset & 7)
			{
				case 4:
					LOG("sun2: Write? IDPROM @ %x\n", offset<<1);
					return;

				case 5:
					// XOR to match Table 2-1 in the 2/50 Field Service Manual
					LOG("sun2: CPU LEDs to %02x (PC=%x)\n", (data & 0xff) ^ 0xff, m_maincpu->pc());
					m_diagreg = data & 0xff;
					update_leds();
					return;

				case 6:
					LOG("sun2: Write %04x to bus error not allowed\n", data);
					return;

				case 7:
					LOG("sun2: Write %04x to system enable\n", data);
					COMBINE_DATA(&m_sysenable);
					if (!BIT(m_sysenable, 4))
						m_parerr = 0;
					update_irqs();
					return;
			}
		}
		else                // clear for MMU space
		{
			int page;

			switch (offset & 3)
			{
				case 0: // page map
				case 1:
					page = m_segmap[m_context & 7][offset >> 14] << 4;
					page += ((offset >> 10) & 0xf);

					LOG("sun2: Write %04x to page map at %x (entry %d), ", data, offset<<1, page);
					if (offset & 1) // low-order 16 bits
					{
						m_pagemap[page] &= 0xffff0000;
						m_pagemap[page] |= data;
					}
					else
					{
						m_pagemap[page] &= 0x0000ffff;
						m_pagemap[page] |= (data<<16);
					}
					LOG("entry now %08x (adr %08x  PC=%x)\n", m_pagemap[page], (m_pagemap[page] & 0xfffff) << 11, m_maincpu->pc());
					return;

				case 2: // segment map
					LOG("sun2: Write %02x to segment map at %x (entry %d, user ctx %d PC=%x)\n", data & 0xff, offset<<1, offset>>14, m_context & 7, m_maincpu->pc());
					m_segmap[m_context & 7][offset >> 14] = data & 0xff;
					return;

				case 3: // context reg
					LOG("sun2: Write %04x to context\n", data);
					COMBINE_DATA(&m_context);
					return;
			}
		}
	}

	// it's translation time
	m_fc = fc;
	m_fault_va = offset << 1;
	m_fault_write = true;
	uint8_t context = (fc & 4) ? ((m_context >> 8) & 7) : (m_context & 7);
	uint8_t pmeg = m_segmap[context][offset >> 14];
	uint32_t entry = (pmeg << 4) + ((offset >> 10) & 0xf);

	if (parity_abort(m_pagemap[entry], fc) || page_fault(m_pagemap[entry], fc, true))
		return;

	if (m_pagemap[entry] & PM_VALID)
	{
		m_pagemap[entry] |= (PM_ACCESSED | PM_MODIFIED);

		// only 12 of the 20 bits in the page table entry are used on either Sun2 implementation
		uint32_t tmp = (m_pagemap[entry] & 0xfff) << 10;
		tmp |= (offset & 0x3ff);

		if (!machine().side_effects_disabled())
			LOG("sun2: Translated addr: %08x, type %d (page entry %08x, orig virt %08x)\n", tmp << 1, (m_pagemap[entry] >> 22) & 7, m_pagemap[entry], offset<<1);

		switch ((m_pagemap[entry] >> 22) & 7)
		{
			case 0: // type 0
				m_type0space->write16(tmp, data, mem_mask);
				return;

			case 1: // type 1
				LOG("write device space @ %x\n", tmp<<1);
				m_type1space->write16(tmp, data, mem_mask);
				return;

			case 2: // type 2
				m_type2space->write16(tmp, data, mem_mask);
				return;

			case 3: // type 3
				m_type3space->write16(tmp, data, mem_mask);
				return;
		}
	}
	else
	{
		if (!machine().side_effects_disabled())
			logerror("sun2: pagemap entry not valid!\n");
	}

	logerror("sun2: Unmapped write %04x (FC %d, mask %04x, PC=%x) to %08x\n", data, fc, mem_mask, m_maincpu->pc(), offset<<1);
}

// 82586 Ethernet Data Link Controller interface
/*
    Ethernet control register (2/50 schematic sheet 7, U716 and U717;
    Engineering Manual 3.13).  Written: bit 7 RESET- (0 holds the 82586
    in reset), 6 LOOPB- (0 = loopback), 5 CA, 4 INTEN.  Read: the same
    four, then 3 always 0, 2 DCL- (jumper J704, 0 as shipped), 1 ERR and
    0 the 82586's interrupt request, whatever INTEN is.

    ERR is set by a bus error on one of the 82586's memory cycles.  While
    it is set the chip's bus requests are refused, and only RESET- low
    clears it.  It does not interrupt.

    The 82586 device acts on every call that asserts CA, so it is passed
    on only when the bit goes from 0 to 1 (as sun3.cpp does).
*/
uint8_t sun2_state::ethernet_r()
{
	return (m_ethernet_status & 0xf1) | (m_ethernet_err ? 0x02 : 0);
}

void sun2_state::ethernet_w(uint8_t data)
{
	bool const ca = BIT(data, 5) && !BIT(m_ethernet_status, 5);

	m_edlc->reset_w(!BIT(data, 7));
	m_edlc->set_loopback(!BIT(data, 6)); // LBC on MB502
	if (!BIT(data, 7))
		m_ethernet_err = false;
	if (ca)
		m_edlc->ca(1);

	m_ethernet_status = (data & 0xf0) | (m_ethernet_status & 0x0f);
	set_irq(3, BIT(m_ethernet_status, 0) && BIT(m_ethernet_status, 4));
}

void sun2_state::ethernet_int_w(int state)
{
	if (state)
		m_ethernet_status |= 0x01;
	else
		m_ethernet_status &= 0xfe;
	set_irq(3, BIT(m_ethernet_status, 0) && BIT(m_ethernet_status, 4));
}

// The 82586 reaches memory as a DVMA master: through the MMU in the system
// context as supervisor data.  A fault on its cycle is not a CPU bus error.
uint16_t sun2_state::edlc_mmu_r(offs_t offset, uint16_t mem_mask)
{
	if (m_ethernet_err || machine().side_effects_disabled())
		return 0xffff;

	m_dvma_cycle = true;
	m_dvma_error = false;
	uint16_t const data = swapendian_int16(tl_mmu_r(M68K_FC_SUPERVISOR_DATA, offset, swapendian_int16(mem_mask)));
	m_dvma_cycle = false;
	if (m_dvma_error)
	{
		logerror("sun2: Ethernet DVMA read error at %06x\n", offset << 1);
		m_ethernet_err = true;
		return 0xffff;
	}
	return data;
}

void sun2_state::edlc_mmu_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	if (m_ethernet_err)
		return;

	m_dvma_cycle = true;
	m_dvma_error = false;
	tl_mmu_w(M68K_FC_SUPERVISOR_DATA, offset, swapendian_int16(data), swapendian_int16(mem_mask));
	m_dvma_cycle = false;
	if (m_dvma_error)
	{
		logerror("sun2: Ethernet DVMA write error at %06x\n", offset << 1);
		m_ethernet_err = true;
	}
}

/*
    VMEbus master (2/50 Engineering Manual 800-1146-01, 1.9, 2.3, 3.14;
    schematic sheet 9).  Page type 2 is VME A24 0-8 MB and type 3 is 8-16 MB:
    the type's low bit is A23, the page number A22-A11.  The top 64K of type
    3 goes out as a 16-bit address instead (M64K).  D16 only.  The address
    modifier is 1, M64K-, 1, FC2-0, so user or supervisor, data or program
    follow the CPU's function code.  No standard A16 program AM exists, so
    nothing answers a program fetch from the 64K window (inferred).

    A cycle nobody answers: the board reruns it until a counter gives up and
    sets TIMEOUT (100 us in the data sheet).  A slave's BERR* sets its own
    bit.  PAGEVALID is set with either, the page having been valid.
*/
uint16_t sun2_state::vme_master(offs_t addr, uint16_t data, uint16_t mem_mask, bool write)
{
	// a bus master's DVMA page maps back onto the bus: the board can't
	// master the bus while a card holds it (inferred, as on the Sun-3)
	if (m_dvma_cycle)
	{
		m_dvma_error = true;
		return 0xffff;
	}

	bool const a16 = addr >= 0xff0000;
	bool const program = BIT(m_fc, 1);
	if (!BIT(m_fc, 0, 2) || (a16 && program))
	{
		bus_error(BE_PAGEVALID | BE_TIMEOUT);
		return 0xffff;
	}

	address_space &space = m_vme->space(vme::address_modifier((a16 ? 0x28 : 0x38) | (m_fc & 7)));
	if (a16)
		addr &= 0xffff;

	m_vme_cycle = true;
	m_vme_berr = m_vme_bto = false;
	if (write)
		space.write_word(addr, data, mem_mask);
	else
		data = space.read_word(addr, mem_mask);
	m_vme_cycle = false;

	if (m_vme_bto)
	{
		if (!machine().side_effects_disabled())
			LOG("sun2: VME timeout at %06x, PC=%x\n", addr, m_maincpu->pc());
		bus_error(BE_PAGEVALID | BE_TIMEOUT);
	}
	else if (m_vme_berr)
		bus_error(BE_PAGEVALID | BE_VMEBERR);

	return data;
}

/*
    VMEbus slave, DVMA (Engineering Manual 3.14.6; schematic sheet 9): a
    megabyte of VME A24, any A24 address modifier, is the top megabyte of
    the system context's virtual space, as supervisor data, when EN.DVMA
    (system enable bit 5) is set.  A fault gives the master BERR*; the CPU
    sees nothing.  Which megabyte is set by jumper J900 (A23-A20); its
    factory setting isn't documented.  0 here is inferred: Sun's drivers
    give a board the address less the DVMA base, as they do on Multibus.
*/
bool sun2_state::vme_slave(offs_t va, bool write, uint16_t &data, uint16_t mem_mask)
{
	if (machine().side_effects_disabled())
		return false;

	if (m_vme_cycle || !dvma(va, write, data, mem_mask))
	{
		m_vme->berr_w(0);
		data = 0xffff;
		return false;
	}
	return true;
}

// A bus master's cycle into the DVMA window, as the system context's
// supervisor data at VA (both buses: EN.DVMA, system enable bit 5, gates it)
bool sun2_state::dvma(offs_t va, bool write, uint16_t &data, uint16_t mem_mask)
{
	if (!BIT(m_sysenable, 5))
	{
		data = 0xffff;
		return false;
	}

	m_dvma_cycle = true;
	m_dvma_error = false;
	if (write)
		tl_mmu_w(M68K_FC_SUPERVISOR_DATA, va >> 1, data, mem_mask);
	else
		data = tl_mmu_r(M68K_FC_SUPERVISOR_DATA, va >> 1, mem_mask);
	m_dvma_cycle = false;

	if (m_dvma_error)
	{
		data = 0xffff;
		return false;
	}
	return true;
}

// the bus spaces are 32 bits wide; the board is a D16 slave
uint32_t sun2_state::vme_slave_r(offs_t offset, uint32_t mem_mask)
{
	uint32_t result = 0;
	for (unsigned half = 0; half < 2; half++)
	{
		unsigned const shift = half ? 0 : 16;
		uint16_t const mask = uint16_t(mem_mask >> shift);
		if (!mask)
			continue;
		uint16_t data = 0;
		if (!vme_slave(0xf00000 | (offset << 2) | (half << 1), false, data, mask))
			return 0xffffffff;
		result |= uint32_t(data) << shift;
	}
	return result;
}

void sun2_state::vme_slave_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	for (unsigned half = 0; half < 2; half++)
	{
		unsigned const shift = half ? 0 : 16;
		uint16_t const mask = uint16_t(mem_mask >> shift);
		if (!mask)
			continue;
		uint16_t word = uint16_t(data >> shift);
		if (!vme_slave(0xf00000 | (offset << 2) | (half << 1), true, word, mask))
			return;
	}
}

// Raise a bus error for the CPU access in progress.  The MMU is outside the
// 68010, so this takes the core's external-MMU path: the instruction is
// abandoned and the frame carries the fault's address, direction and
// function code, so a handler can fix the cause and rerun it.
void sun2_state::bus_error(uint8_t cause)
{
	if (machine().side_effects_disabled())
		return;

	if (m_dvma_cycle)
	{
		m_dvma_error = true;
		return;
	}

	m_buserror = cause;
	m_maincpu->set_buserror_details(m_fault_va, m_fault_write ? 0 : 1, m_fc, true);
}

// A parity error left by an earlier memory read aborts this cycle instead:
// the bus error register takes the flip-flops, which are then cleared.  The
// faulting address is this cycle's and says nothing about where the bad
// byte was.  Cycles that cannot take a bus error (MMU space, boot-state
// program fetches) never get here, and the error waits for one that can.
// Returns true if the cycle is aborted.
bool sun2_state::parity_abort(uint32_t pte, uint8_t fc)
{
	if (!m_parerr || m_dvma_cycle || BIT(fc, 0, 2) == 3 || machine().side_effects_disabled())
		return false;

	uint8_t const cause = m_parerr | ((pte & PM_VALID) ? BE_PAGEVALID : 0);
	logerror("sun2: parity error (bus error register %02x) aborts the %s at %06x FC %d PC=%x\n", cause, m_fault_write ? "write" : "read", m_fault_va, fc, m_maincpu->pc());
	m_parerr = 0;
	bus_error(cause);
	return true;
}

/*
    Invalid page and protection errors (Architecture Manual 4.4, 5.6; 2/50
    schematic sheet 3, U315).  The page map entry's protection field is,
    from bit 30 down, supervisor read, write, execute, then user read,
    write, execute; a set bit allows the access.  A data read needs read, a
    write needs write, a program fetch needs execute.  The field is checked
    whether or not the page is valid, so an invalid page can report a
    protection error as well.  Accessed and modified are left alone on a
    faulting cycle.  Returns true if the cycle faults.

    Not checked here: accesses in MMU space (FC 3) and supervisor program
    fetches in boot state, which never reach the map.
*/
bool sun2_state::page_fault(uint32_t pte, uint8_t fc, bool write)
{
	if (!BIT(fc, 0, 2))
		return false;

	bool const program = BIT(fc, 1);
	unsigned const read_bit = BIT(fc, 2) ? 30 : 27;
	bool const allowed = write ? (!program && BIT(pte, read_bit - 1)) : BIT(pte, program ? read_bit - 2 : read_bit);
	bool const valid = pte & PM_VALID;
	if (valid && allowed)
		return false;

	if (!machine().side_effects_disabled())
		LOG("sun2: %s%s%s %06x FC %d pte %08x PC=%x\n", valid ? "" : "invalid page ", allowed ? "" : "protection ", write ? "write" : "read", m_fault_va, fc, pte, m_maincpu->pc());
	bus_error((valid ? BE_PAGEVALID : 0) | (allowed ? 0 : BE_PROTERR));
	return true;
}

/*
    Interrupts (Engineering Manual 2.4; Architecture Manual 4.5).  On-board
    sources are autovectored; a VME card at the same level shares the line
    and gives a vector.  System enable bits 1-3 request levels 1-3 from
    software, and bit 6 (EN.INT) gates every level, 7 included.
*/
void sun2_state::update_irqs()
{
	uint8_t const pending = BIT(m_sysenable, 6) ? (m_onboard_irq | m_vme_irq | m_mbus_irq | (m_sysenable & 0x0e)) : 0;
	for (unsigned level = 1; level <= 7; level++)
		m_maincpu->set_input_line(INPUT_LINE_IRQ0 + level, BIT(pending, level) ? ASSERT_LINE : CLEAR_LINE);
}

void sun2_state::set_irq(unsigned level, bool state)
{
	if (state)
		m_onboard_irq |= 1U << level;
	else
		m_onboard_irq &= ~(1U << level);
	update_irqs();
}

template <unsigned L> void sun2_state::vme_irq_w(int state)
{
	if (!state)
		m_vme_irq |= 1U << L;
	else
		m_vme_irq &= ~(1U << L);
	update_irqs();
}

template <unsigned L> void sun2_state::mbus_irq_w(int state)
{
	if (!state)
		m_mbus_irq |= 1U << L;
	else
		m_mbus_irq &= ~(1U << L);
	update_irqs();
}

// Interrupt acknowledge (Engineering Manual 3.14.7): if a VME card is
// requesting at the level, the board runs a VME IACK cycle and the card
// gives the vector; otherwise the level is autovectored.  A VME request
// takes precedence over an on-board one at the same level (PAL A105).
// If no card answers, the cycle times out (spurious interrupt).
uint8_t sun2_state::iack_r(offs_t offset)
{
	unsigned const level = offset & 7;
	if (machine().side_effects_disabled() || !m_vme || !BIT(m_vme_irq, level))
		return m68000_base_device::autovector(level);

	uint32_t const vector = m_vme->space(vme::IACK).read_dword(level << 1);
	if (!m_vme->iackin_r())
	{
		m_vme->iackout_w(1);
		LOG("sun2: VME IACK level %u: no response\n", level);
		return 0x18;
	}
	return uint8_t(vector);
}

void sun2_state::cpu_space_map(address_map &map)
{
	map(0xfffff0, 0xffffff).r(FUNC(sun2_state::iack_r)).umask16(0x00ff);
}

void sun2_state::sun2_mem(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(sun2_state::mmu_r), FUNC(sun2_state::mmu_w));
}

void sun2_state::edlc_mem(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(sun2_state::edlc_mmu_r), FUNC(sun2_state::edlc_mmu_w));
}

// VME memory spaces
// type 0 device space
void sun2_state::vmetype0space_map(address_map &map)
{
	map(0x000000, 0x7fffff).rw(FUNC(sun2_state::ram_r), FUNC(sun2_state::ram_w));
}

// type 1 device space
void sun2_state::vmetype1space_map(address_map &map)
{
	// 000000-01ffff: the frame buffer (machine_start)
	map(0x020000, 0x020001).mirror(0x01fffe).rw(m_bw2, FUNC(sun2_bw2_device::ctrl_r), FUNC(sun2_bw2_device::ctrl_w)); // A17 alone selects it (schematic sheet 16)
	map(0x7f0000, 0x7f07ff).rom().region("bootprom", 0);    // uses MMU loophole to read 32k from a 2k window
	map(0x7f0800, 0x7f0800).mirror(0x7fe).rw(FUNC(sun2_state::ethernet_r), FUNC(sun2_state::ethernet_w)).cswidth(16);
	// 7f1000-7f17ff: AM9518 encryption processor
	// keyboard (channel A) and mouse (channel B)
	map(0x7f1800, 0x7f1800).rw(SCC1_TAG, FUNC(z80scc_device::cb_r), FUNC(z80scc_device::cb_w));
	map(0x7f1802, 0x7f1802).rw(SCC1_TAG, FUNC(z80scc_device::db_r), FUNC(z80scc_device::db_w));
	map(0x7f1804, 0x7f1804).rw(SCC1_TAG, FUNC(z80scc_device::ca_r), FUNC(z80scc_device::ca_w));
	map(0x7f1806, 0x7f1806).rw(SCC1_TAG, FUNC(z80scc_device::da_r), FUNC(z80scc_device::da_w));
	map(0x7f2000, 0x7f2000).rw(SCC2_TAG, FUNC(z80scc_device::cb_r), FUNC(z80scc_device::cb_w));
	map(0x7f2002, 0x7f2002).rw(SCC2_TAG, FUNC(z80scc_device::db_r), FUNC(z80scc_device::db_w));
	map(0x7f2004, 0x7f2004).rw(SCC2_TAG, FUNC(z80scc_device::ca_r), FUNC(z80scc_device::ca_w));
	map(0x7f2006, 0x7f2006).rw(SCC2_TAG, FUNC(z80scc_device::da_r), FUNC(z80scc_device::da_w));
	map(0x7f2800, 0x7f2803).mirror(0x7fc).rw("timer", FUNC(am9513_device::read16), FUNC(am9513_device::write16));
}

// type 2 device space
void sun2_state::vmetype2space_map(address_map &map)
{
}

// type 3 device space
void sun2_state::vmetype3space_map(address_map &map)
{
}

// type 2 and 3 with the VMEbus fitted
void sun2_state::vmetype2space_vme_map(address_map &map)
{
	map(0x000000, 0x7fffff).rw(FUNC(sun2_state::vme_lo_r), FUNC(sun2_state::vme_lo_w));
}

void sun2_state::vmetype3space_vme_map(address_map &map)
{
	map(0x000000, 0x7fffff).rw(FUNC(sun2_state::vme_hi_r), FUNC(sun2_state::vme_hi_w));
}

// Multibus memory spaces
/*
    Type 0 device space: the private P2 bus.  Nothing on it has to answer:
    P2.WAIT- has a pull-up on the CPU board, so a cycle to an empty address
    ends normally (800-1185-01 schematic sheet 1, S105 and U111).  Inferred:
    the undriven data lines read as ones, which is also good parity.  The
    video board adds itself in machine_start.
*/
void sun2_state::mbustype0space_map(address_map &map)
{
	map(0x000000, 0x7fffff).rw(FUNC(sun2_state::ram_r), FUNC(sun2_state::ram_w));
}

// type 1 device space
void sun2_state::mbustype1space_map(address_map &map)
{
	map(0x000000, 0x0007ff).rom().region("bootprom", 0);    // uses MMU loophole to read 32k from a 2k window
	// 001000-0017ff: AM9518 encryption processor
	// The parallel port: 16 inputs from connector J2, for a Sun-1 style
	// keyboard and mouse, read through two 74S373s (schematic sheet 8, U800
	// and U801).  Only A11-A13 are decoded.  A write is acknowledged and
	// does nothing.
	map(0x001800, 0x001801).mirror(0x0007fe).r(FUNC(sun2_state::parallel_r)).nopw();
	map(0x002000, 0x0027ff).rw(SCC2_TAG, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask16(0xff00);
	map(0x002800, 0x002803).mirror(0x7fc).rw("timer", FUNC(am9513_device::read16), FUNC(am9513_device::write16));
	map(0x003800, 0x00383f).mirror(0x7c0).rw("rtc", FUNC(mm58167_device::read), FUNC(mm58167_device::write)).umask16(0xff00); // 12 wait states generated by PAL16R6 (U415)
}

/*
    The Multibus (P1) on the 2/120: page type 2 is its memory space and type
    3 its I/O space (Architecture Manual 8.2).  Words go out in the 68010's
    byte order (CPU Engineering Manual 800-1185-01 7.4), and the cards here
    are Sun's own, built for it, so a word passes through as it is.  Inferred:
    P1 carries A19-A0 in memory space and A15-A0 in I/O space, so the rest of
    a page type's 16 MB repeats them.

    A cycle no card acknowledges times out (5 us on the 2/120; the length is
    not modelled).  2/120 bus error register (800-1185-01 5.3; schematic
    sheet 4, U412, an inverting 74LS534): bit 4 comes from AEN-, which is low
    while the CPU board drives the Multibus, so it reads 1 after an error on
    a Multibus cycle (the memory diagnostic prints it as BUSMASTER).  Bits 5
    and 6 have their inputs tied high and read 0.  Inferred: PAGEVALID is set
    along with TIMEOUT, as on the 2/50.

    A cycle into the board's own DVMA window is aborted (800-1185-01 8.4) and
    times out the same way.
*/
uint16_t sun2_state::mbus_master(int spacenum, offs_t addr, uint16_t data, uint16_t mem_mask, bool write)
{
	// a bus master's DVMA page maps back onto the bus: the board can't
	// master the bus while a card holds it (inferred, as on the 2/50)
	if (m_dvma_cycle)
	{
		m_dvma_error = true;
		return 0xffff;
	}

	m_mbus_cycle = true;
	m_mbus_selfref = false;
	u16 flags;
	if (spacenum == AS_PROGRAM)
	{
		if (write)
			flags = m_mbus_mem.write_word_flags(addr, data, mem_mask);
		else
			std::tie(data, flags) = m_mbus_mem.read_word_flags(addr, mem_mask);
	}
	else
	{
		if (write)
			flags = m_mbus_io.write_word_flags(addr, data, mem_mask);
		else
			std::tie(data, flags) = m_mbus_io.read_word_flags(addr, mem_mask);
	}
	m_mbus_cycle = false;

	if ((flags & multibus_device::FLAG_UNMAPPED) || m_mbus_selfref)
	{
		if (!machine().side_effects_disabled())
			LOG("sun2: Multibus %s timeout at %05x, PC=%x\n", spacenum == AS_PROGRAM ? "memory" : "I/O", addr, m_maincpu->pc());
		bus_error(BE_PAGEVALID | BE_BUSMASTER | BE_TIMEOUT);
		return 0xffff;
	}
	return data;
}

/*
    Multibus DVMA (800-1185-01 8.4, Architecture Manual 8.4): the board
    answers memory cycles at P1 0x00000-0x3ffff while EN.DVMA is set, and
    maps them to the low 256 KB of the top megabyte of the system context
    (VA 0xf00000-0xf3ffff), supervisor data.  A fault withholds XACK and
    the master times out; the card is not told here (see
    bus/multibus/sun_sc.cpp).
*/
uint16_t sun2_state::mbus_slave_r(offs_t offset, uint16_t mem_mask)
{
	uint16_t data = 0xffff;
	if (machine().side_effects_disabled())
		return data;
	if (m_mbus_cycle)
	{
		m_mbus_selfref = true;
		return data;
	}
	if (!dvma(0xf00000 | (offset << 1), false, data, mem_mask))
		LOG("sun2: Multibus DVMA read fault at %05x\n", offset << 1);
	return data;
}

void sun2_state::mbus_slave_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	if (machine().side_effects_disabled())
		return;
	if (m_mbus_cycle)
	{
		m_mbus_selfref = true;
		return;
	}
	if (!dvma(0xf00000 | (offset << 1), true, data, mem_mask))
		LOG("sun2: Multibus DVMA write fault at %05x\n", offset << 1);
}

void sun2_state::mbustype2space_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(sun2_state::mbus_mem_r), FUNC(sun2_state::mbus_mem_w));
}

void sun2_state::mbustype3space_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(sun2_state::mbus_io_r), FUNC(sun2_state::mbus_io_w));
}

// SunOS configures the octal serial board at priority 4, which is INT4 here
static DEVICE_INPUT_DEFAULTS_START(sun2_cdoctal)
	DEVICE_INPUT_DEFAULTS("CONFIG", 0xf0, 0x40)
DEVICE_INPUT_DEFAULTS_END

static void sun2_multibus_cards(device_slot_interface &device)
{
	device.option_add("3c400", MULTIBUS_3C400);
	device.option_add("sun3mb", MULTIBUS_SUN3MB);
	device.option_add("sun_ar", MULTIBUS_SUN_AR);
	device.option_add("cdoctal", MULTIBUS_CDOCTAL).input_device_defaults(DEVICE_INPUT_DEFAULTS_NAME(sun2_cdoctal));
	device.option_add("sun_sc", MULTIBUS_SUN_SC);
	device.option_add("sun_ie", MULTIBUS_SUN_IE);
	device.option_add("sun1_video", MULTIBUS_SUN1_VIDEO);
	device.option_add("sun1_color", MULTIBUS_SUN1_COLOR);
	device.option_add("tapemaster", MULTIBUS_TAPEMASTER);
	device.option_add("xy450", MULTIBUS_XYLOGICS450);
	device.option_add("xy451", MULTIBUS_XYLOGICS451);
	device.option_add("xt472", MULTIBUS_XYLOGICS472);
}

/*
    The Multibus card cages.  The CPU and memory boards are part of the
    machine here; the machines' slots are for the rest.
    INTn reaches the 68010 as level n, autovectored (800-1184-01 1.2,
    Architecture Manual 4.6.3); INT0 is not used.
*/
void sun2_state::multibus(machine_config &config)
{
	MULTIBUS(config, m_multibus, 10_MHz_XTAL);
	m_multibus->int_callback<1>().set(FUNC(sun2_state::mbus_irq_w<1>));
	m_multibus->int_callback<2>().set(FUNC(sun2_state::mbus_irq_w<2>));
	m_multibus->int_callback<3>().set(FUNC(sun2_state::mbus_irq_w<3>));
	m_multibus->int_callback<4>().set(FUNC(sun2_state::mbus_irq_w<4>));
	m_multibus->int_callback<5>().set(FUNC(sun2_state::mbus_irq_w<5>));
	m_multibus->int_callback<6>().set(FUNC(sun2_state::mbus_irq_w<6>));
	m_multibus->int_callback<7>().set(FUNC(sun2_state::mbus_irq_w<7>));
}

/* Input ports */
static INPUT_PORTS_START( sun2 )
INPUT_PORTS_END

static INPUT_PORTS_START( sun2mbus )
	// J801 feeds +5V to J2 pin 1, IN0, which is the mouse's power (2/120
	// CPU board schematic sheet 8; "Mouse VCC", installed as shipped,
	// 100U/150U System Manager's Manual).  Without it a plugged-in mouse
	// draws its power through IN0's 4.7K pull-up, which then reads 0
	// [inferred].
	PORT_START("J801")
	PORT_CONFNAME(0x01, 0x01, "J801 Mouse VCC")
	PORT_CONFSETTING(0x00, "Removed")
	PORT_CONFSETTING(0x01, "Installed")
INPUT_PORTS_END

// J2: the keyboard on the high byte, IN8-IN15, the mouse on the low byte.
// The lines aren't latched; software re-reads them until they settle.
uint16_t sun2_state::parallel_r()
{
	uint8_t mouse = m_j2mouse->data_r();
	if (!BIT(m_j801->read(), 0) && m_j2mouse->present())
		mouse &= ~1;
	return (uint16_t(m_j2kbd->data_r()) << 8) | mouse;
}

// a 0 in the diagnostic register lights the LED
void sun2_state::update_leds()
{
	for (int i = 0; i < 8; i++)
		m_leds[i] = BIT(~m_diagreg, i);
}

void sun2_state::machine_start()
{
	m_rom_ptr = (uint16_t *)m_rom->base();
	m_rom_mask = (m_rom->bytes() >> 1) - 1;
	m_idprom_ptr = (uint8_t *)m_idprom->base();
	// The onboard Ethernet of the 2/50, 2/130 and 2/160, else a board's (the
	// 2/120's and 2/170's 3Com).  All devices have started, and the network
	// configuration is not loaded yet, so this is the device's own address.
	m_nic = m_edlc.found() ? m_edlc.target() : nullptr;
	if (!m_nic)
	{
		network_interface_enumerator nics(*this);
		m_nic = nics.first();
	}
	if (m_nic)
		m_nic_default = m_nic->get_mac();
	// Main memory is the CPU board's plus, on the VME machines, that of a
	// memory expansion board in the next slot.  The expansion board's is on
	// the same private bus, placed straight after the CPU board's.
	m_ram_size = m_ram->size();
	if (vme_slot_device *const slot = subdevice<vme_slot_device>("vme:slot2"))
	{
		if (vme_sun2_mem_device_base *const exp = dynamic_cast<vme_sun2_mem_device_base *>(slot->get_card_device()))
			m_ram_size += exp->megabytes() << 20;
	}
	m_ram_size_words = m_ram_size >> 1;
	m_main_ram = make_unique_clear<uint16_t []>(m_ram_size_words);
	m_ram_ptr = m_main_ram.get();
	m_parity_bad = make_unique_clear<uint8_t []>(m_ram_size_words);
	m_parerr = 0;

	// Both channels of the keyboard and mouse SCC have CTS- and DCD-
	// grounded, so they read as asserted (2/50 schematic sheet 6, U600 pins
	// 18, 19, 22 and 21).  SYNC- is not connected.
	if (z80scc_device *const scc1 = subdevice<z80scc_device>(SCC1_TAG))
	{
		scc1->ctsa_w(0);
		scc1->dcda_w(0);
		scc1->ctsb_w(0);
		scc1->dcdb_w(0);
	}

	if (m_bw2.found())
	{
		m_fb = m_bw2;
		m_type1space->space(AS_PROGRAM).install_ram(0x000000, 0x01ffff, m_bw2->vram());
	}
	else if (m_video_slot.found())
	{
		m_video = dynamic_cast<multibus_sun2_video_device *>(m_video_slot->get_card_device());
		if (m_video)
		{
			m_fb = &m_video->bw2();
			m_video->p2_install(m_type0space->space(AS_PROGRAM));
		}
	}

	m_ethernet_status = 0;
	m_ethernet_err = false;

	// No reset reaches the context register, the segment and page maps or
	// the bus error register (Architecture Manual: "Initialization: none").
	// The PROM relies on that: after a watchdog reset it leaves boot state
	// with the maps it had set up before.
	m_context = 0;
	m_buserror = 0;
	memset(m_segmap, 0, sizeof(m_segmap));
	memset(m_pagemap, 0, sizeof(m_pagemap));

	m_fc = 0;
	m_fault_va = 0;
	m_fault_write = false;
	m_dvma_cycle = m_dvma_error = false;
	m_vme_cycle = m_vme_berr = m_vme_bto = false;
	m_onboard_irq = m_vme_irq = m_mbus_irq = 0;
	m_mbus_cycle = m_mbus_selfref = false;

	save_pointer(NAME(m_main_ram), m_ram_size_words);
	save_pointer(NAME(m_parity_bad), m_ram_size_words);
	save_item(NAME(m_diagreg));
	save_item(NAME(m_sysenable));
	save_item(NAME(m_buserror));
	save_item(NAME(m_context));
	save_item(NAME(m_segmap));
	save_item(NAME(m_pagemap));
	save_item(NAME(m_parerr));
	save_item(NAME(m_ethernet_status));
	save_item(NAME(m_ethernet_err));
	save_item(NAME(m_fc));
	save_item(NAME(m_fault_va));
	save_item(NAME(m_fault_write));
	save_item(NAME(m_dvma_cycle));
	save_item(NAME(m_dvma_error));
	save_item(NAME(m_vme_cycle));
	save_item(NAME(m_vme_berr));
	save_item(NAME(m_vme_bto));
	save_item(NAME(m_onboard_irq));
	save_item(NAME(m_vme_irq));
	save_item(NAME(m_mbus_irq));
	save_item(NAME(m_watchdog));

	// the DVMA slave window (see vme_slave and mbus_slave_r)
	if (m_multibus)
	{
		m_multibus->space(AS_PROGRAM).specific(m_mbus_mem);
		m_multibus->space(AS_IO).specific(m_mbus_io);
		m_multibus->space(AS_PROGRAM).install_readwrite_handler(0x00000, 0x3ffff,
				read16s_delegate(*this, FUNC(sun2_state::mbus_slave_r)), write16s_delegate(*this, FUNC(sun2_state::mbus_slave_w)));
	}
	if (m_vme)
	{
		for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3b, vme::AM_3d, vme::AM_3e, vme::AM_3f })
			m_vme->space(am).install_readwrite_handler(0x000000, 0x0fffff,
					read32s_delegate(*this, FUNC(sun2_state::vme_slave_r)), write32s_delegate(*this, FUNC(sun2_state::vme_slave_w)));
	}
}

/*
    Resets (Architecture Manual 4.6.1).  Power-on and the watchdog clear the
    system enable register, which forces boot state, and the diagnostic
    register; machine_reset() is that reset.

    The 68010's RESET instruction resets I/O devices that have a reset
    input and leaves the system enable and diagnostic registers alone.
    Here that is the Ethernet interface, the 2/50's video control register
    (its clear is P2.INIT-, which the processor's reset drives: schematic
    sheets 1 and 16) and the cards on the bus: the
    Multibus (Architecture Manual 8.8), or the VMEbus with the board as its
    reset master (2/50 Engineering Manual 2.5.5; the master setting is taken
    to be the usual one for the board in slot 1).
*/
void sun2_state::cpu_reset_w(int state)
{
	if (!state)
		return;
	logerror("sun2: RESET instruction at %06x\n", m_maincpu->pc());
	if (m_edlc.found())
		ethernet_w(0);
	if (m_bw2.found())
		m_bw2->init();
	reset_bus();
}

void sun2_state::reset_bus()
{
	if (m_vme.found())
	{
		for (device_t &slot : m_vme->subdevices())
		{
			device_slot_interface *const intf = dynamic_cast<device_slot_interface *>(&slot);
			if (intf && intf->get_card_device())
				intf->get_card_device()->reset(); // and any board piggy-backed on it
		}
	}
	for (multibus_slot_device &slot : device_type_enumerator<multibus_slot_device>(*this))
	{
		device_t *const card = slot.get_card_device();
		if (card && card == m_video)
			m_video->init(); // not the keyboard and mouse plugged into it
		else if (card)
			card->reset();
	}
}

// The watchdog: a 68010 halted by a double bus fault is reset as at
// power-on (Architecture Manual 4.6.1; 2/50 Engineering Manual 3.7.1).  The
// timer and the CPU board's SCCs have no reset input and carry on as they were
// (Architecture Manual 6.6 to 6.8).  The PROM counts on that: it does not set
// up the console's serial port again.
void sun2_state::cpu_halt_w(int state)
{
	if (!state || m_watchdog)
		return;
	logerror("sun2: double bus fault at %06x, watchdog reset\n", m_maincpu->pc());
	m_watchdog = true;
	machine().scheduler().synchronize(timer_expired_delegate(FUNC(sun2_state::watchdog_reset), this));
}

TIMER_CALLBACK_MEMBER(sun2_state::watchdog_reset)
{
	reset_bus();
	reset_board();
	m_maincpu->pulse_input_line(INPUT_LINE_RESET, attotime::zero);
}

void sun2_state::machine_reset()
{
	// This is the power-on reset, so memory has lost its contents.  The PROM
	// takes a reset with its variables still intact for a watchdog reset.
	std::fill_n(m_main_ram.get(), m_ram_size_words, 0);
	std::fill_n(m_parity_bad.get(), m_ram_size_words, 0);

	reset_board();
	idprom_mac();
}

// The PROM and the OS take the Ethernet address from the IDPROM (bytes 2-7,
// with byte 15 the XOR checksum of bytes 0-14) and load it into the Ethernet
// chip; on the 3Com board too, whose own address ROM goes unused (SunOS
// 4.0.3 puts the IDPROM's in the board's address RAM).  A "mac" in the
// machine's network configuration replaces the IDPROM's, so several emulated
// machines can share a network with the stock IDPROM dump.  The
// configuration is loaded before the first reset; an address still the
// device's own means it gave none, and the IDPROM is left alone.
void sun2_state::idprom_mac()
{
	if (!m_nic)
		return;

	auto const &mac = m_nic->get_mac();
	if (mac == m_nic_default)
		return;

	std::copy(mac.begin(), mac.end(), &m_idprom_ptr[2]);
	u8 sum = 0;
	for (int i = 0; i < 15; i++)
		sum ^= m_idprom_ptr[i];
	m_idprom_ptr[15] = sum;
}

void sun2_state::reset_board()
{
	m_watchdog = false;

	// P2.INIT- clears the 2/50's video control register (schematic sheet 16)
	if (m_bw2.found())
		m_bw2->init();
	m_diagreg = 0;
	update_leds();
	m_sysenable = 0;
	update_irqs();
	m_parerr = 0;
	m_maincpu->set_emmu_enable(true);

	if (m_edlc.found())
		ethernet_w(0);
}

void sun2_state::sun2vme(machine_config &config)
{
	/* basic machine hardware */
	M68010(config, m_maincpu, 19.6608_MHz_XTAL / 2); // or 24_MHz_XTAL / 2 by jumper setting
	m_maincpu->reset_cb().set(FUNC(sun2_state::cpu_reset_w));
	m_maincpu->halt_cb().set(FUNC(sun2_state::cpu_halt_w));
	m_maincpu->set_addrmap(AS_PROGRAM, &sun2_state::sun2_mem);

	RAM(config, RAM_TAG).set_default_size("1M").set_extra_options("2M,4M").set_default_value(0x00); // the CPU board's own

	// MMU Type 0 device space
	ADDRESS_MAP_BANK(config, "type0").set_map(&sun2_state::vmetype0space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	// MMU Type 1 device space
	ADDRESS_MAP_BANK(config, "type1").set_map(&sun2_state::vmetype1space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	// MMU Type 2 device space
	ADDRESS_MAP_BANK(config, "type2").set_map(&sun2_state::vmetype2space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	// MMU Type 3 device space
	ADDRESS_MAP_BANK(config, "type3").set_map(&sun2_state::vmetype3space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	SUN2_BW2(config, m_bw2, 100_MHz_XTAL);
	m_bw2->irq_cb().set(FUNC(sun2_state::irq_w<4>));
	config.set_default_layout(layout_sunleds);

	I82586(config, m_edlc, 16_MHz_XTAL / 2);
	m_edlc->set_addrmap(0, &sun2_state::edlc_mem);
	m_edlc->out_irq_cb().set(FUNC(sun2_state::ethernet_int_w));

	am9513a_device &timer(AM9513A(config, "timer", 19.6608_MHz_XTAL / 4));
	timer.set_fout_gate(1);
	timer.out1_cb().set(FUNC(sun2_state::irq_w<7>));
	timer.out2_cb().set("irq5", FUNC(input_merger_device::in_w<0>));
	timer.out3_cb().set("irq5", FUNC(input_merger_device::in_w<1>));
	timer.out4_cb().set("irq5", FUNC(input_merger_device::in_w<2>));
	timer.out5_cb().set("irq5", FUNC(input_merger_device::in_w<3>));

	INPUT_MERGER_ANY_HIGH(config, "irq5").output_handler().set(FUNC(sun2_state::irq_w<5>)); // 74LS05 open collectors

	SCC8530(config, SCC1_TAG, 19.6608_MHz_XTAL / 4);
	SCC8530(config, SCC2_TAG, 19.6608_MHz_XTAL / 4);
	serial_ports(config);

	keyboard_mouse(config);
}

/*
    Serial ports A and B (2/50 schematic sheet 6; Engineering Manual
    2.6.1).  Each DB-25 is wired as a DTE: TxD, RTS and DTR out; RxD, CTS
    and DCD in; DSR to the SCC's SYNC pin, which software reads as a
    status bit; and the modem's receive and transmit clocks (pins 17 and
    15) to RTxC and TRxC for synchronous use.  The 2/120 is taken to be
    wired the same way.

    Not connected here: TRxC as an output drives pin 24, the terminal's
    transmit clock.
*/
void sun2_state::serial_ports(machine_config &config)
{
	// level 6 is shared with the 2/50's keyboard and mouse SCC
	INPUT_MERGER_ANY_HIGH(config, "irq6").output_handler().set(FUNC(sun2_state::irq_w<6>));

	scc8530_device &scc2(*subdevice<scc8530_device>(SCC2_TAG));
	scc2.out_int_callback().set("irq6", FUNC(input_merger_device::in_w<1>));
	scc2.out_txda_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_txd));
	scc2.out_rtsa_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_rts));
	scc2.out_dtra_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_dtr));
	scc2.out_txdb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_txd));
	scc2.out_rtsb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_rts));
	scc2.out_dtrb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_dtr));

	rs232_port_device &rs232a(RS232_PORT(config, RS232A_TAG, default_rs232_devices, nullptr));
	rs232a.rxd_handler().set(SCC2_TAG, FUNC(z80scc_device::rxa_w));
	rs232a.cts_handler().set(SCC2_TAG, FUNC(z80scc_device::ctsa_w));
	rs232a.dcd_handler().set(SCC2_TAG, FUNC(z80scc_device::dcda_w));
	rs232a.dsr_handler().set(SCC2_TAG, FUNC(z80scc_device::synca_w));
	rs232a.rxc_handler().set(SCC2_TAG, FUNC(z80scc_device::rtxca_w));
	rs232a.txc_handler().set(SCC2_TAG, FUNC(z80scc_device::trxca_w));

	rs232_port_device &rs232b(RS232_PORT(config, RS232B_TAG, default_rs232_devices, nullptr));
	rs232b.rxd_handler().set(SCC2_TAG, FUNC(z80scc_device::rxb_w));
	rs232b.cts_handler().set(SCC2_TAG, FUNC(z80scc_device::ctsb_w));
	rs232b.dcd_handler().set(SCC2_TAG, FUNC(z80scc_device::dcdb_w));
	rs232b.dsr_handler().set(SCC2_TAG, FUNC(z80scc_device::syncb_w));
	rs232b.rxc_handler().set(SCC2_TAG, FUNC(z80scc_device::rtxcb_w));
	rs232b.txc_handler().set(SCC2_TAG, FUNC(z80scc_device::trxcb_w));
}

// The keyboard and mouse SCC: channel A is the keyboard, channel B the
// mouse (2/50 Field Service Manual).  It shares level 6 with the serial port
// SCC.
void sun2_state::keyboard_mouse(machine_config &config)
{
	scc8530_device &scc1(*subdevice<scc8530_device>(SCC1_TAG));
	scc1.out_int_callback().set("irq6", FUNC(input_merger_device::in_w<0>));
	scc1.out_txda_callback().set(KEYBOARD_TAG, FUNC(sun_keyboard_port_device::write_txd));
	scc1.out_txdb_callback().set(MOUSE_TAG, FUNC(sun_mouse_port_device::write_txd));

	SUNKBD_PORT(config, KEYBOARD_TAG, default_sun_keyboard_devices, "type2hle").rxd_handler().set(SCC1_TAG, FUNC(z80scc_device::rxa_w));
	SUNMOUSE_PORT(config, MOUSE_TAG, default_sun_mouse_devices, "hle1200").rxd_handler().set(SCC1_TAG, FUNC(z80scc_device::rxb_w));
}

// the VMEbus itself; the slots are the machine's
void sun2_state::vme(machine_config &config)
{
	VME(config, m_vme);
	m_vme->berr().set([this] (int state) { if (!state && m_vme_cycle) m_vme_berr = true; });
	m_vme->bto().set([this] (int state) { if (!state && m_vme_cycle) m_vme_bto = true; });
	m_vme->irq<1>().set(FUNC(sun2_state::vme_irq_w<1>));
	m_vme->irq<2>().set(FUNC(sun2_state::vme_irq_w<2>));
	m_vme->irq<3>().set(FUNC(sun2_state::vme_irq_w<3>));
	m_vme->irq<4>().set(FUNC(sun2_state::vme_irq_w<4>));
	m_vme->irq<5>().set(FUNC(sun2_state::vme_irq_w<5>));
	m_vme->irq<6>().set(FUNC(sun2_state::vme_irq_w<6>));
	m_vme->irq<7>().set(FUNC(sun2_state::vme_irq_w<7>));

	m_maincpu->set_addrmap(m68000_base_device::AS_CPU_SPACE, &sun2_state::cpu_space_map);
	subdevice<address_map_bank_device>("type2")->set_map(&sun2_state::vmetype2space_vme_map);
	subdevice<address_map_bank_device>("type3")->set_map(&sun2_state::vmetype3space_vme_map);
}

/*
    2/50: a two-slot backplane.  The CPU board is in slot 1 with 1, 2 or
    4 MB (501-1141, -1142, -1143); slot 2 takes only a memory expansion
    board of 0 to 4 MB, which can carry the VME SCSI controller piggy-backed
    ("-vme:slot2 mem4 -vme:slot2:mem4:piggy sun_sc"); see bus/vme/sun2_mem.cpp.
    The standard machine is the 1 MB CPU board alone (Field Service Manual
    800-1222-01, 1.1).
*/
static void sun2_50_slot2_cards(device_slot_interface &device)
{
	device.option_add("mem0", VME_SUN2_MEM0);
	device.option_add("mem1", VME_SUN2_MEM1);
	device.option_add("mem2", VME_SUN2_MEM2);
	device.option_add("mem3", VME_SUN2_MEM3);
	device.option_add("mem4", VME_SUN2_MEM4);
}

void sun2_state::sun2_50(machine_config &config)
{
	sun2vme(config);
	vme(config);
	VME_SLOT(config, "vme:slot2", sun2_50_slot2_cards, nullptr, false);
}

/*
    2/130 and 2/160: the 2/50's CPU board (501-1144, -1145, -1146: 1, 2 or
    4 MB) in a 12-slot cage.  The slot numbers are Sun's, with the CPU in
    slot 1.  Slot 2 takes only memory; Sun puts the color board in slot 5
    and the SCSI controller in slot 6, where the backplane has the SCSI
    cable, and the other boards where there is room (Cardcage Slot
    Assignments, Sep 88, table 4-3).  Slots 3 and 4 were for the graphics
    processor and its buffer, which aren't emulated.

    The color board here is the Sun-3 one (501-1116), which Sun lists for
    these machines beside the Sun-2's own (501-1014, not emulated).

    With a color board, jumper J1600 pins 3-4 on the CPU board must be out
    (Field Engineer Handbook 800-4006-04, CPU-26), so it is on the 2/160.

    No ID PROM or boot PROM dump is known to be from either; the 2/50's
    stand in.  Both boot PROMs call the machine "Sun-2/50 or Sun-2/160".
*/
static void sun2_vme_mem_cards(device_slot_interface &device)
{
	device.option_add("mem1", VME_SUN2_MEM1);
	device.option_add("mem2", VME_SUN2_MEM2);
	device.option_add("mem3", VME_SUN2_MEM3);
	device.option_add("mem4", VME_SUN2_MEM4);
}

static void sun2_vme_cards(device_slot_interface &device)
{
	device.option_add("sun_cg", VME_SUN3_COLOR);
	device.option_add("sun_ie", VME_SUN_IE);
	device.option_add("sun_sc", VME_SUN_SC);
	device.option_add("xy451",  VME_XYLOGICS451);
}

static DEVICE_INPUT_DEFAULTS_START( color_board )
	DEVICE_INPUT_DEFAULTS("J1600", 0x02, 0x02)
DEVICE_INPUT_DEFAULTS_END

void sun2_state::sun2_130(machine_config &config)
{
	sun2vme(config);
	vme(config);

	vme_slot_device &slot2(VME_SLOT(config, "vme:slot2", sun2_vme_mem_cards, nullptr, false));
	for (char const *const board : { "mem1", "mem2", "mem3", "mem4" })
	{
		// these versions have no connectors for a piggy-backed board
		slot2.set_option_machine_config(board,
				[] (device_t *device)
				{
					sun2_piggyback_slot_device &piggy(*device->subdevice<sun2_piggyback_slot_device>("piggy"));
					piggy.option_reset();
					piggy.set_fixed(true);
				});
	}
	for (unsigned i = 3; i <= 12; i++)
		VME_SLOT(config, util::string_format("vme:slot%u", i).c_str(), sun2_vme_cards, nullptr, false);
}

void sun2_state::sun2_160(machine_config &config)
{
	sun2_130(config);
	subdevice<vme_slot_device>("vme:slot5")->set_default_option("sun_cg");
	m_bw2->set_input_default(DEVICE_INPUT_DEFAULTS_NAME(color_board));
}

// what the 2/120 and 2/170 have in common
void sun2_state::sun2mbus(machine_config &config)
{
	/* basic machine hardware */
	M68010(config, m_maincpu, 39.3216_MHz_XTAL / 4);
	m_maincpu->reset_cb().set(FUNC(sun2_state::cpu_reset_w));
	m_maincpu->halt_cb().set(FUNC(sun2_state::cpu_halt_w));
	m_maincpu->set_addrmap(AS_PROGRAM, &sun2_state::sun2_mem);

	// 1 MB (501-1013, 501-1048) and 4 MB (501-1232) boards.  Sun supported up to
	// 6 MB (Cardcage Slot Assignments, Sep 88, table 4-2); the frame buffer at
	// 0x700000 leaves room for 7.
	RAM(config, RAM_TAG).set_default_size("2M").set_extra_options("4M,6M,7M").set_default_value(0x00);

	// MMU Type 0 device space
	ADDRESS_MAP_BANK(config, "type0").set_map(&sun2_state::mbustype0space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	// MMU Type 1 device space
	ADDRESS_MAP_BANK(config, "type1").set_map(&sun2_state::mbustype1space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	// MMU Type 2 device space
	ADDRESS_MAP_BANK(config, "type2").set_map(&sun2_state::mbustype2space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	// MMU Type 3 device space
	ADDRESS_MAP_BANK(config, "type3").set_map(&sun2_state::mbustype3space_map).set_options(ENDIANNESS_BIG, 16, 32, 0x1000000);

	am9513a_device &timer(AM9513A(config, "timer", 39.3216_MHz_XTAL / 8));
	timer.set_fout_gate(1);
	timer.out1_cb().set(FUNC(sun2_state::irq_w<7>));
	timer.out2_cb().set("irq5", FUNC(input_merger_device::in_w<0>));
	timer.out3_cb().set("irq5", FUNC(input_merger_device::in_w<1>));
	timer.out4_cb().set("irq5", FUNC(input_merger_device::in_w<2>));
	timer.out5_cb().set("irq5", FUNC(input_merger_device::in_w<3>));

	INPUT_MERGER_ANY_HIGH(config, "irq5").output_handler().set(FUNC(sun2_state::irq_w<5>)); // 74LS05 open collectors

	SCC8530(config, SCC2_TAG, 39.3216_MHz_XTAL / 8);
	serial_ports(config);

	MM58167(config, "rtc", 32.768_kHz_XTAL);

	// J2, split by its cable into a keyboard and a mouse plug.  The 2/120
	// came with the Sun-2 keyboard and mouse on the video board, so both
	// are empty by default.
	SUN_PAR_PORT(config, m_j2kbd, sun_par_keyboards, nullptr);
	SUN_PAR_PORT(config, m_j2mouse, sun_par_mice, nullptr);

	multibus(config);
}

// The video board works only in a slot with the private P2 bus.  Slot 6 is its
// usual place in both card cages (Cardcage Slot Assignments, Sep 88, tables 4-2
// and 4-4).
static void sun2_video_cards(device_slot_interface &device)
{
	device.option_add("video", MULTIBUS_SUN2_VIDEO);
}

// 2/120: nine Multibus slots, the CPU, memory and video boards in three of
// them (2/120 Backplane Engineering Manual 800-1184-01).  Slots 1 to 4 here are
// the ones for other cards, not Sun's numbers.
void sun2_state::sun2_120(machine_config &config)
{
	sun2mbus(config);
	config.set_default_layout(layout_sunleds);

	MULTIBUS_SLOT(config, "slot1", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot2", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot3", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot4", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, m_video_slot, m_multibus, sun2_video_cards, "video", false);
}

// SunOS uses 7 data bits and even parity on its console.  The PROM sends
// eight bits with the top one clear, which shows the same.
static DEVICE_INPUT_DEFAULTS_START(sun2_170_terminal)
	DEVICE_INPUT_DEFAULTS("RS232_DATABITS", 0xff, RS232_DATABITS_7)
	DEVICE_INPUT_DEFAULTS("RS232_PARITY", 0xff, RS232_PARITY_EVEN)
DEVICE_INPUT_DEFAULTS_END

/*
    2/170: the 2/120's boards in a 15-slot rackmount card cage (Installation
    and Maintenance manual 800-1110-01, 7.1.2).  The CPU board is in slot 1
    and memory in slots 2 to 5.  The standard machine has 2 MB, and a P2
    terminator board in slot 6 in place of the video board, so the console
    is a terminal on serial port A.  With the video board ("-slot6 video")
    the console is the screen and keyboard, as on the 2/120.  The slot
    numbers are Sun's.
*/
// The Sun-1/100U and 150U: Sun-1s upgraded with the Sun-2 Multibus CPU and
// memory boards, keeping the Sun-1 graphics board and the Sun-1 keyboard
// and mouse on J2.  The PROMs say which keyboard they expect.
void sun2_state::sun1_100u(machine_config &config)
{
	sun2mbus(config);

	m_j2kbd->set_default_option("ms103sd30");
	m_j2mouse->set_default_option("mouse");

	MULTIBUS_SLOT(config, "slot1", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot2", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot3", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot4", m_multibus, sun2_multibus_cards, "sun1_video", false);
	MULTIBUS_SLOT(config, m_video_slot, m_multibus, sun2_video_cards, nullptr, false);
}

// The 150U: the same in the Sun-1/150's fifteen-slot rackmount cardcage.
// The factory layout (System Manager's Manual 800-1085-01, 8.2): the CPU in
// slot 1 and memory in 2 and 3, here on the board; 3Com Ethernet in 8, the
// half-inch tape controller in 9, the Xylogics 450 in 11, the color board
// in 13 and the monochrome one in 15.  Only the monochrome board is
// fitted by default, as on the 100U.
void sun2_state::sun1_150u(machine_config &config)
{
	sun2mbus(config);

	m_j2kbd->set_default_option("ms103sd30");
	m_j2mouse->set_default_option("mouse");

	for (unsigned i = 4; i <= 15; i++)
		MULTIBUS_SLOT(config, util::string_format("slot%u", i).c_str(), m_multibus, sun2_multibus_cards, (i == 15) ? "sun1_video" : nullptr, false);
}

void sun2_state::sun2_170(machine_config &config)
{
	sun2mbus(config);

	rs232_port_device &rs232a(*subdevice<rs232_port_device>(RS232A_TAG));
	rs232a.set_default_option("terminal");
	rs232a.set_option_device_input_defaults("terminal", DEVICE_INPUT_DEFAULTS_NAME(sun2_170_terminal));

	MULTIBUS_SLOT(config, m_video_slot, m_multibus, sun2_video_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot7", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot8", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot9", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot10", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot11", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot12", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot13", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot14", m_multibus, sun2_multibus_cards, nullptr, false);
	MULTIBUS_SLOT(config, "slot15", m_multibus, sun2_multibus_cards, nullptr, false);
}

/* ROM definition */
ROM_START( sun2_120 ) // ROMs are located on the '501-1007' CPU PCB at locations B11 and B10; J400 is set to 1-2 for 27128 EPROMs and 3-4 for 27256 EPROMs
	// The PROMs are addressed straight from the CPU's low address bits, in
	// boot state as well: 0x4000 words with 27128s, 0x8000 with 27256s
	// (800-1185-01 section 5.5).  A 27128 has no A14 pin (pin 27 is PGM-,
	// which J400 selects), so a 27128 pair repeats in the upper 32K.
	ROM_REGION16_BE(0x10000, "bootprom", ROMREGION_ERASEFF)
	// There is an undumped revision 1.1.2, which uses 27256 EPROMs
	ROM_SYSTEM_BIOS(0, "rev10f", "Bootrom Rev 1.0F")
	ROMX_LOAD("1.0f.b11", 0x0000, 0x8000, CRC(8fb0050a) SHA1(399cdb894b2a66d847d76d8a5d266906fb1d3430), ROM_SKIP(1) | ROM_BIOS(0)) // actual rom stickers had fallen off
	ROMX_LOAD("1.0f.b10", 0x0001, 0x8000, CRC(70de816d) SHA1(67e980497f463dbc529f64ec5f3e0046b3901b7e), ROM_SKIP(1) | ROM_BIOS(0)) // "
	ROM_SYSTEM_BIOS(1, "revr", "Bootrom Rev R")
	ROMX_LOAD("520-1102-03.b11", 0x0000, 0x4000, CRC(020bb0a8) SHA1(a7b60e89a40757975a5d345d57ea02781dea4f89), ROM_SKIP(1) | ROM_BIOS(1))
	ROM_RELOAD(0x8000, 0x4000)
	ROMX_LOAD("520-1101-03.b10", 0x0001, 0x4000, CRC(b97c61f7) SHA1(9f08fe232cfc3da48539fa66673fc1f89a362b1e), ROM_SKIP(1) | ROM_BIOS(1))
	ROM_RELOAD(0x8001, 0x4000)
	// There is an undumped revision Q, with roms:
	//ROM_SYSTEM_BIOS( 8, "revq", "Bootrom Rev Q")
	// ROMX_LOAD( "520-1104-02.b11", 0x0000, 0x4000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(8))
	// ROMX_LOAD( "520-1103-02.b10", 0x0001, 0x4000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(8))
	ROM_SYSTEM_BIOS( 2, "revn", "Bootrom Rev N") // SunOS 2.0 requires this bootrom version at a minimum; this version supports the sun-2 keyboard
	ROMX_LOAD("revn.b11", 0x0000, 0x4000, CRC(b1e70965) SHA1(726b3ed9323750a1ae238cf6dccaed6ff5981ad1), ROM_SKIP(1) | ROM_BIOS(2)) // actual rom stickers had fallen off
	ROM_RELOAD(0x8000, 0x4000)
	ROMX_LOAD("revn.b10", 0x0001, 0x4000, CRC(95fd9242) SHA1(1eee2d291f4b18f6aafdde1a9521d88e454843b9), ROM_SKIP(1) | ROM_BIOS(2)) // "
	ROM_RELOAD(0x8001, 0x4000)
	ROM_SYSTEM_BIOS( 3, "revm", "Bootrom Rev M") // SunOS 1.0 apparently requires this bootrom revision; this version might only support the sun-1 keyboard?
	ROMX_LOAD("sun2-revm-8.b11", 0x0000, 0x4000, CRC(98b8ae55) SHA1(55485f4d8fd1ebc218aa8527c8bb62752c34abf7), ROM_SKIP(1) | ROM_BIOS(3)) // handwritten label: "SUN2-RevM-8"
	ROM_RELOAD(0x8000, 0x4000)
	ROMX_LOAD("sun2-revm-0.b10", 0x0001, 0x4000, CRC(5117f431) SHA1(fce85c11ada1614152dde35bb329350f6fb2ecd9), ROM_SKIP(1) | ROM_BIOS(3)) // handwritten label: "SUN2-RevM-0"
	ROM_RELOAD(0x8001, 0x4000)

	ROM_REGION(0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD("sun2120-idprom.bin", 0x000000, 0x000020, CRC(eec8cd1d) SHA1(6a78dc0ea6f9cc7687cffea754d65864fb751ebf))
ROM_END

// The same CPU board, and Sun lists one ID PROM part for both (Field Engineer
// Handbook 800-4006-04).  No dump from a 2/170 is known, so the 2/120 one
// stands in.
#define rom_sun2_170 rom_sun2_120
#define rom_sun1_150u rom_sun1_100u

ROM_START( sun1_100u )
	// Rev N for the 100U and 150U, in two versions: NK for the two-tone
	// (Micro Switch) keyboard and NV for the VT100-style (Key Tronic) one
	ROM_REGION16_BE(0x10000, "bootprom", ROMREGION_ERASEFF)
	ROM_SYSTEM_BIOS(0, "revnk", "Bootrom Rev N, two-tone keyboard")
	ROMX_LOAD("revnk.b11", 0x0000, 0x4000, CRC(1f2dc473) SHA1(eb30f979b528f15c5139d604e0a99b393582920e), ROM_SKIP(1) | ROM_BIOS(0))
	ROM_RELOAD(0x8000, 0x4000)
	ROMX_LOAD("revnk.b10", 0x0001, 0x4000, CRC(c79b439f) SHA1(6cf0a41834a4189b20778a88b3badb600e4c5674), ROM_SKIP(1) | ROM_BIOS(0))
	ROM_RELOAD(0x8001, 0x4000)
	ROM_SYSTEM_BIOS(1, "revnv", "Bootrom Rev N, VT100 keyboard")
	ROMX_LOAD("revnv.b11", 0x0000, 0x4000, CRC(9aa30312) SHA1(4d977d1d99e92bf6d8c74fad6d7e29c432e71412), ROM_SKIP(1) | ROM_BIOS(1))
	ROM_RELOAD(0x8000, 0x4000)
	ROMX_LOAD("revnv.b10", 0x0001, 0x4000, CRC(878c7f51) SHA1(f8530dac49440ce9c7818466f5b507c06db42d1d), ROM_SKIP(1) | ROM_BIOS(1))
	ROM_RELOAD(0x8001, 0x4000)

	ROM_REGION(0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD("sun2120-idprom.bin", 0x000000, 0x000020, CRC(eec8cd1d) SHA1(6a78dc0ea6f9cc7687cffea754d65864fb751ebf))
ROM_END

ROM_START( sun2_50 )
	// J600 is set to 1-2 and 5-6 for 27128 EPROMs, 3-4 and 5-6 for 27256s and 3-4 and 7-8 for 27512s
	ROM_REGION16_BE(0x10000, "bootprom", ROMREGION_ERASEFF)
	// There is an undumped revision 1.1.2, which uses 27256 EPROMs
	ROM_SYSTEM_BIOS(0, "revq", "Bootrom Rev Q")
	ROMX_LOAD("250_q_8.rom", 0x0000, 0x4000, CRC(5bfacb5c) SHA1(ec7fb3fb0217b0138ba4748b7c79b8ff0cad896b), ROM_SKIP(1) | ROM_BIOS(0))
	ROM_RELOAD(0x8000, 0x4000)
	ROMX_LOAD("250_q_0.rom", 0x0001, 0x4000, CRC(2ee29abe) SHA1(82f52b9f25e92387329581f7c8ba50a171784968), ROM_SKIP(1) | ROM_BIOS(0))
	ROM_RELOAD(0x8001, 0x4000)
	ROM_SYSTEM_BIOS(1, "rev10f", "Bootrom Rev 1.0F") // dumped from a 2/120; the same image names the 2/50, 2/130 and 2/160
	ROMX_LOAD("1.0f.b11", 0x0000, 0x8000, CRC(8fb0050a) SHA1(399cdb894b2a66d847d76d8a5d266906fb1d3430), ROM_SKIP(1) | ROM_BIOS(1))
	ROMX_LOAD("1.0f.b10", 0x0001, 0x8000, CRC(70de816d) SHA1(67e980497f463dbc529f64ec5f3e0046b3901b7e), ROM_SKIP(1) | ROM_BIOS(1))

	ROM_REGION(0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD("sun250-idprom.bin", 0x000000, 0x000020, CRC(927744ab) SHA1(d29302b69128165e69dd3a79b8c8d45f2163b88a))
ROM_END

// the same CPU board; no dump from either is known
#define rom_sun2_130 rom_sun2_50
#define rom_sun2_160 rom_sun2_50

} // anonymous namespace


/* Driver */

//    YEAR   NAME       PARENT    COMPAT  MACHINE   INPUT     CLASS       INIT        COMPANY             FULLNAME     FLAGS
COMP( 1983,  sun2_120,  0,        0,      sun2_120, sun2mbus, sun2_state, empty_init, "Sun Microsystems", "Sun 2/120", MACHINE_SUPPORTS_SAVE)
COMP( 1983,  sun2_170,  sun2_120, 0,      sun2_170, sun2mbus, sun2_state, empty_init, "Sun Microsystems", "Sun 2/170", MACHINE_SUPPORTS_SAVE)
COMP( 1984,  sun1_100u, sun2_120, 0,     sun1_100u, sun2mbus, sun2_state, empty_init, "Sun Microsystems", "Sun-1/100U", MACHINE_SUPPORTS_SAVE | MACHINE_NO_SOUND_HW)
COMP( 1984,  sun1_150u, sun2_120, 0,     sun1_150u, sun2mbus, sun2_state, empty_init, "Sun Microsystems", "Sun-1/150U", MACHINE_SUPPORTS_SAVE | MACHINE_NO_SOUND_HW)
COMP( 1984,  sun2_50,   0,        0,      sun2_50,  sun2,     sun2_state, empty_init, "Sun Microsystems", "Sun 2/50",  MACHINE_SUPPORTS_SAVE)
COMP( 1985?, sun2_130,  sun2_50,  0,      sun2_130, sun2,     sun2_state, empty_init, "Sun Microsystems", "Sun 2/130", MACHINE_SUPPORTS_SAVE)
COMP( 1984,  sun2_160,  sun2_50,  0,      sun2_160, sun2,     sun2_state, empty_init, "Sun Microsystems", "Sun 2/160", MACHINE_SUPPORTS_SAVE)
