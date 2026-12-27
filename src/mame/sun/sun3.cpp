// license:BSD-3-Clause
// copyright-holders:Miodrag Milanovic, R. Belmont
/***************************************************************************

  sun3.c: preliminary driver for Sun 3 models

    Sun-3 Models
    ------------

    3/160
        Processor(s):   68020 @ 16.67MHz, 68881, Sun-3 MMU, 8 hardware
                        contexts, 2 MIPS
        CPU:            501-1074/1096/1163/1164/1208
        Chassis type:   deskside
        Bus:            VME, 12 slots
        Memory:         16M physical (documented), 256M virtual, 270ns cycle
        Notes:          First 68020-based Sun machine. Uses the 3004
                        "Carrera" CPU, which is used in most other Sun
                        3/1xx models and the 3/75. Sun supplied 4M
                        memory expansion boards; third parties had up to
                        32M on one card. SCSI optional. One variant of
                        the memory card holds a 6U VME SCSI board; there
                        is also a SCSI board which sits in slot 7 of the
                        backplane and runs the SCSI bus out the back of
                        the backplane to the internal disk/tape (slot 6
                        in very early backplanes). CPU has two serial
                        ports, Ethernet, keyboard. Type 3 keyboard plugs
                        into the CPU; Sun-3 mouse plugs into the
                        keyboard. Upgradeable to a 3/260 by replacing
                        CPU and memory boards.

    3/75
        Processor(s):   68020 @ 16.67MHz, 68881, Sun-3 MMU, 8 hardware
                        contexts, 2 MIPS
        CPU:            501-1074/1094/1163/1164
        Chassis type:   wide pizza box
        Bus:            VME, 2 slot
        Memory:         16M physical (documented), 256M virtual, 270ns cycle
        Notes:          Optional SCSI sits on memory expansion board in
                        second slot.

    3/140
        Processor(s):   68020 @ 16.67MHz, 68881, Sun-3 MMU, 8 hardware
                        contexts, 2 MIPS
        CPU:            501-1074/1094/1163/1164/1208
        Chassis type:   deskside
        Bus:            VME, 3 slots
        Memory:         16M physical (documented), 256M virtual, 270ns cycle

    3/150
        Processor(s):   68020 @ 16.67MHz, 68881, Sun-3 MMU, 8 hardware
                        contexts, 2 MIPS
        CPU:            501-1074/1094/1163/1164/1208
        Chassis type:   deskside
        Bus:            VME, 6 slots
        Memory:         16M physical (documented), 256M virtual, 270ns cycle

    3/180
        Processor(s):   68020 @ 16.67MHz, 68881, Sun-3 MMU, 8 hardware
                        contexts, 2 MIPS
        CPU:            501-1074/1094/1163/1164/1208
        Chassis type:   rackmount
        Bus:            VME, 12 slots
        Memory:         16M physical (documented), 256M virtual, 270ns cycle
        Notes:          Rackmount version of 3/160. Upgradeable to a
                        3/280 by replacing the CPU and memory boards.
                        Very early backplanes have the special SCSI
                        hookup on slot 6 rather than 7.

    3/110
        Processor(s):   68020
        CPU:            501-1134/1209
        Chassis type:   deskside
        Bus:            VME, 3 slots
        Notes:          Similar to the "Carerra" CPU, but has 8-bit
                        color framebuffer (cgfour) on board and uses 1M
                        RAM chips for 4M on-CPU memory. Code-named
                        "Prism".

    3/50
        Processor(s):   68020 @ 15.7MHz, 68881 (socket for
                        501-1075/1133/1162, installed for 501-1207),
                        Sun-3 MMU, 8 hardware contexts, 1.5 MIPS
        CPU:            501-1075/1133/1162/1207
        Chassis type:   wide pizza box
        Bus:            none
        Memory:         4M physical (documented), 256M virtual, 270ns cycle
        Notes:          Cycle-stealing monochrome frame buffer. 4M
                        memory maximum stock, but third-party memory
                        expansion boards were sold, allowing up to at
                        least 12M. No bus or P4 connector. Onboard SCSI.
                        Thin coax or AUI Ethernet. Code-named "Model
                        25".

    3/60
        Processor(s):   68020 @ 20MHz, 68881 (stock), Sun-3 MMU,
                        8 hardware contexts, 3 MIPS
        CPU:            501-1205/1322/1334/1345
        Chassis type:   wide pizza box
        Bus:            P4 connector (not same as P4 on 3/80)
        Memory:         24M physical, 256M virtual, 200ns cycle
        Notes:          VRAM monochome frame buffer for 501-1205/1334.
                        Optional color frame buffer (can run mono and
                        color simultaneously) on P4 connector. Onboard
                        SCSI. SIMM memory (100ns 1M x 9 SIMMs). High
                        (1600 * 1280) or low (1152 * 900) resolution
                        mono selectable by jumper. Thin coax or AUI
                        Ethernet. Code-named "Ferrari". 4M stock on
                        501-1205/1322, 0M stock on 501-1322/1345.

    3/60LE
        Processor(s):   68020 @ 20MHz, 68881 (stock), Sun-3 MMU,
                        8 hardware contexts, 3 MIPS
        CPU:            501-1378
        Bus:            P4 connector (not same as P4 on 3/80)
        Memory:         12M physical, 256M virtual, 200ns cycle
        Notes:          A version of the 3/60 with no onboard
                        framebuffer and limited to 12M of RAM (4M of
                        256K SIMMs and 8M of 1M SIMMs).

    3/260
        Processor(s):   68020 @ 25MHz, 68881 @ 20MHz (stock), Sun-3 MMU,
                        8 hardware contexts, 4 MIPS
        CPU:            501-1100/1206
        Chassis type:   deskside
        Bus:            VME, 12 slot
        Memory:         64M (documented) physical with ECC, 256M virtual;
                        64K write-back cache, direct-mapped,
                        virtually-indexed and virtually-tagged, with
                        16-byte lines; 80ns cycle
        Notes:          Two serial ports, AUI Ethernet, keyboard, and
                        video on CPU. Video is mono, high-resolution
                        only. Sun supplied 8M memory boards. Sun 4/2xx
                        32M boards work up to 128M. First Sun with an
                        off-chip cache. Upgradeable to a 4/260 by
                        replacing the CPU board. Code-named "Sirius".

    3/280
        Processor(s):   68020 @ 25MHz, 68881 @ 20MHz (stock), Sun-3 MMU,
                        8 hardware contexts, 4 MIPS
        CPU:            501-1100/1206
        Chassis type:   rackmount
        Bus:            VME, 12 slot
        Memory:         64M (documented) physical with ECC, 256M virtual;
                        64K write-back cache, direct-mapped,
                        virtually-indexed and virtually-tagged, with
                        16-byte lines; 80ns cycle
        Notes:          Rackmount version of the 3/260. Upgradeable to a
                        4/280 by replacing the CPU board. Code-named
                        "Sirius".

    3/E
        Processor(s):   68020
        CPU:            501-8028
        Bus:            VME
        Notes:          Single-board VME Sun-3, presumably for use as a
                        controller, not as a workstation. 6U form
                        factor. Serial and keyboard ports. External RAM,
                        framebuffer, and SCSI/ethernet boards
                        available.

3/60 ROM breakpoints of interest
fefb104 - bus error test
fefb18e - interrupt test
fefb1da - clock IRQ test
fefb344 - MMU page valid test
fefb3c4 - MMU read-only permissions test
fefb45e - parity test: no spurious NMI generated from normal parity operation
fefb50c - parity test: NMI is generated when we write with inverted parity and enable parity NMIs
fefb5c8 - size memory by bus error
fef581c - EPROM mapping check
fef02b2 - main screen turn on

3/260 ROM breakpoints of interest
fefcb34 - bpset to stop before each test
fefc0c2 - start of ECC test
fefc34a - start of mem_size, which queries ECC registers for each memory board

****************************************************************************/

#include "emu.h"

#include "bus/nscsi/devices.h"
#include "bus/rs232/rs232.h"
#include "bus/sun3e/cards.h"
#include "bus/sun3e/pbus.h"
#include "bus/sunkbd/sunkbd.h"
#include "bus/sunmouse/sunmouse.h"
#include "cpu/m68000/m68020.h"
#include "machine/am79c90.h"
#include "machine/i82586.h"
#include "machine/am9516.h"
#include "machine/nscsi_bus.h"
#include "machine/bankdev.h"
#include "machine/icm7170.h"
#include "machine/ncr5380.h"
#include "machine/nvram.h"
#include "machine/ram.h"
#include "machine/timekpr.h"
#include "machine/z80scc.h"

#include "video/sun_bwtwo.h"

#include "screen.h"

#include "bus/vme/vme.h"
#include "bus/vme/sun3_mem.h"
#include "bus/vme/vme_cards.h"

#include "sun3_fpa.h"

#include "endianness.h"

//#define VERBOSE 1
#include "logmacro.h"

#include "sunleds.lh"


namespace {

#define TIMEKEEPER_TAG  "timekpr"
#define SCC1_TAG        "scc1"
#define SCC2_TAG        "scc2"
#define RS232A_TAG      "rs232a"
#define RS232B_TAG      "rs232b"
#define KEYBOARD_TAG    "keyboard"
#define MOUSE_TAG       "mouseport"

// page table entry constants
#define PM_VALID    (0x80000000)    // page is valid
#define PM_WRITEMASK (0x40000000)   // writable?
#define PM_SYSMASK  (0x20000000)    // system use only?
#define PM_CACHE    (0x10000000)    // cachable?
#define PM_TYPEMASK (0x0c000000)    // type mask
#define PM_ACCESSED (0x02000000)    // accessed flag
#define PM_MODIFIED (0x01000000)    // modified flag

#define BE_WATCHDOG (0x01)  // last reset was a watchdog reset (NetBSD buserr.h)
#define BE_FPENABLE (0x04)  // FPU not enabled
#define BE_FPBERR   (0x08)  // FPU encountered a bus error
#define BE_VMEBERR  (0x10)  // VME encountered a bus error
#define BE_TIMEOUT  (0x20)  // timeout - memory doesn't exist
#define BE_PROTERR  (0x40)  // protection failed on MMU page lookup
#define BE_INVALID  (0x80)  // invalid entry on MMU page lookup

class sun3_state : public driver_device
{
public:
	sun3_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_scc1(*this, SCC1_TAG),
		m_scc2(*this, SCC2_TAG),
		m_rtc(*this, "rtc"),
		m_sbc(*this, "sbc"),
		m_udc(*this, "udc"),
		m_scsibus(*this, "scsibus"),
		m_p_ram(*this, "p_ram"),
		m_cg4_enable(*this, "cg4_enable"),
		m_cg4_pixels(*this, "cg4_pixels"),
		m_cg4_screen(*this, "screen"),
		m_type0space(*this, "type0"),
		m_type1space(*this, "type1"),
		m_type2space(*this, "type2"),
		m_type3space(*this, "type3"),
		m_rom(*this, "user1"),
		m_idprom(*this, "idprom"),
		m_ram(*this, RAM_TAG),
		m_lance(*this, "lance"),
		m_edlc(*this, "ie"),
		m_vme(*this, "vme"),
		m_diagsw(*this, "diagsw"),
		m_j800(*this, "j800"),
		m_fpu(*this, "fpu"),
		m_fpa(*this, "fpa"),
		m_fpa_cfg(*this, "fpa_cfg"),
		m_bwtwo(*this, "bwtwo"),
		m_leds(*this, "led%u", 0U)
	{ }

	void sun3_75(machine_config &config);
	void sun3_140(machine_config &config);
	void sun3_150(machine_config &config);
	void sun3_160(machine_config &config);
	void sun3_110(machine_config &config);
	void sun3_e(machine_config &config);
	void sun3_60(machine_config &config);
	void sun3_260(machine_config &config);
	void sun3_50(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void update_leds();

private:
	required_device<m68000_musashi_device> m_maincpu;
	required_device<z80scc_device> m_scc1;
	required_device<z80scc_device> m_scc2;
	required_device<icm7170_device> m_rtc;
	optional_device<ncr5380_device> m_sbc;          // onboard SCSI: 3/50, 3/60
	optional_device<am9516_device> m_udc;
	optional_device<nscsi_bus_device> m_scsibus;

	optional_shared_ptr<uint32_t> m_p_ram;
	optional_shared_ptr<uint32_t> m_cg4_enable;     // 3/110 colour: enable plane
	optional_shared_ptr<uint32_t> m_cg4_pixels;     // 3/110 colour: 8-bit plane
	optional_device<screen_device> m_cg4_screen;    // 3/110 colour display
	optional_device<address_map_bank_device> m_type0space, m_type1space, m_type2space, m_type3space;
	required_memory_region m_rom, m_idprom;
	optional_device<ram_device> m_ram;  // the CPU board's own memory; none on the 3/2xx
	optional_device<am79c90_device> m_lance;
	optional_device<i82586_device> m_edlc;
	optional_device<vme_bus_device> m_vme;   // VME models only
	required_ioport m_diagsw;
	optional_ioport m_j800;                 // 3/E CPU board jumpers
	optional_ioport m_fpu;                  // 3/50 68881 socket
	optional_device<sun3_fpa_device> m_fpa;
	optional_ioport m_fpa_cfg;              // FPA board fitted
	optional_device<sun_bwtwo_device> m_bwtwo;
	output_finder<8> m_leds;    // the CPU board's diagnostic LEDs, by register bit

	bool fpa_space(offs_t offset, uint8_t fc, bool write, uint32_t &data, uint32_t mem_mask);
	uint32_t tl_mmu_r(offs_t offset, uint32_t mem_mask = ~0);
	void tl_mmu_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t ram_r(offs_t offset);
	void ram_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t parity_r(offs_t offset);
	void parity_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t bus_timeout_r(offs_t offset);
	void bus_timeout_w(offs_t offset, uint32_t data);
	void bus_timeout(offs_t offset);
	void bus_error(uint8_t type);
	void block_copy(offs_t offset, bool write);
	uint32_t irqctrl_r();
	void irqctrl_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	void rtc_irq_w(int state);
	void update_irq5_7();
	uint16_t scsictrl_r();
	void scsictrl_w(uint16_t data);
	uint16_t scsi_fifo_data_r();
	uint16_t scsi_fifo_count_r();
	void scsi_fifo_count_w(uint16_t data);
	void sbc_irq_w(int state);
	void sbc_drq_w(int state);
	void udc_int_w(int state);
	uint16_t udc_flyby_r();
	void udc_flyby_w(uint16_t data);
	void scsi_byte_done();
	void scsi_dma_step();
	TIMER_CALLBACK_MEMBER(scsi_final_dack);
	void udc_request(bool state);
	void update_irq2();
	void update_irq6();
	template <unsigned N> void scc_irq_w(int state) { m_scc_irq[N] = state; update_irq6(); }
	bool dvma_lookup(offs_t va, bool write, address_map_bank_device *&space, offs_t &pa, int ctx = -1, bool user = false);
	bool dvma_read(offs_t addr, uint16_t mem_mask, uint16_t &data);
	bool dvma_write(offs_t addr, uint16_t data, uint16_t mem_mask);
	uint16_t dvma_r(offs_t offset, uint16_t mem_mask);
	void dvma_w(offs_t offset, uint16_t data, uint16_t mem_mask);
	uint16_t lance_dma_r(offs_t offset, uint16_t mem_mask);
	void lance_dma_w(offs_t offset, uint16_t data, uint16_t mem_mask);
	void lance_irq_w(int state) { m_lance_irq = !state; update_irq3(); }
	void update_irq3();
	u8 ie_ctrl_r();
	void ie_ctrl_w(u8 data);
	void ie_irq_w(int state) { m_ie_int = state; update_irq3(); }
	u16 ie_dma_r(offs_t offset, u16 mem_mask);
	void ie_dma_w(offs_t offset, u16 data, u16 mem_mask);
	bool ie_dma_check(offs_t va, bool write, address_map_bank_device *&space, offs_t &pa);
	void ie_map(address_map &map) ATTR_COLD;
	void lance(machine_config &config) ATTR_COLD;
	void ie(machine_config &config) ATTR_COLD;
	void fpa(machine_config &config) ATTR_COLD;
	void cpu_reset_w(int state);
	void cpu_halt_w(int state);
	void eeprom_3200_init(nvram_device &nvram, void *data, size_t size);
	void idprom_mac();
	void onboard_scsi(machine_config &config) ATTR_COLD;
	void sun3_base(machine_config &config) ATTR_COLD;
	void sun3_3004(machine_config &config, unsigned slots, char const *memslots, char const *scsi = "sun_si") ATTR_COLD;
	void vme(machine_config &config, unsigned slots, char const *slot1 = nullptr, char const *memslots = "", bool ecc = false) ATTR_COLD;
	void set_irq(unsigned level, bool state);
	void pbus_vint_w(int state);
	template <unsigned L> void vme_irq_w(int state);
	u8 iack_r(offs_t offset);
	int vme_am(offs_t pa, offs_t &addr);
	u32 vme_master(offs_t offset, u32 data, u32 mem_mask, bool d16, bool write);
	u32 vme_d16_r(offs_t offset, u32 mem_mask) { return vme_master(offset, 0, mem_mask, true, false); }
	void vme_d16_w(offs_t offset, u32 data, u32 mem_mask) { vme_master(offset, data, mem_mask, true, true); }
	u32 vme_d32_r(offs_t offset, u32 mem_mask) { return vme_master(offset, 0, mem_mask, false, false); }
	void vme_d32_w(offs_t offset, u32 data, u32 mem_mask) { vme_master(offset, data, mem_mask, false, true); }
	bool vme_slave(offs_t va, int ctx, bool user, bool write, u32 &data, u32 mem_mask);
	void cpu_space_map(address_map &map) ATTR_COLD;
	void vmetype2space_vme_map(address_map &map) ATTR_COLD;
	void vmetype3space_vme_map(address_map &map) ATTR_COLD;
	void udc_map(address_map &map) ATTR_COLD;

	uint32_t cg4a_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);
	u8 cg4a_cmap_r(offs_t offset);
	void cg4a_cmap_w(offs_t offset, u8 data);

	void sun3_mem(address_map &map) ATTR_COLD;
	void vmetype0space_map(address_map &map) ATTR_COLD;
	void vmetype0space_novram_map(address_map &map) ATTR_COLD;
	void vmetype0space_3e_map(address_map &map) ATTR_COLD;
	void vmetype1space_map(address_map &map) ATTR_COLD;
	void vmetype1space_lance_map(address_map &map) ATTR_COLD;
	void vmetype1space_ie_map(address_map &map) ATTR_COLD;
	void vmetype0space_110_map(address_map &map) ATTR_COLD;
	void vmetype1space_110_map(address_map &map) ATTR_COLD;
	void vmetype1space_scsi_map(address_map &map) ATTR_COLD;
	void vmetype2space_map(address_map &map) ATTR_COLD;
	void vmetype3space_map(address_map &map) ATTR_COLD;

	uint32_t enable_r();

	uint32_t *m_rom_ptr, *m_ram_ptr;
	uint8_t *m_idprom_ptr;
	uint32_t m_enable, m_diag, m_dvma_enable, m_parregs[8], m_irqctrl;
	uint16_t m_scsictrl;
	uint16_t m_scsi_count;      // byte counter, 0x140016
	uint16_t m_scsi_pack;       // byte-pack latch, read back at 0x140014
	uint8_t m_scsi_packed;      // bytes in the latch not yet moved
	bool m_sbc_irq, m_udc_irq;
	bool m_sbc_drq;             // 5380 DRQ, held while the latch is busy
	bool m_udc_req;             // word waiting for the UDC
	bool m_scsi_berr;           // DVMA fault during a SCSI transfer
	bool m_scsi_final;          // a write reached its count; the closing DACK is due
	emu_timer *m_scsi_dack_timer;
	bool m_rtc_irq;             // 7170 interrupt output
	bool m_clk5, m_clk7;        // clock interrupt latches, levels 5 and 7
	bool m_scc_irq[2];
	bool m_lance_irq;
	u8 m_ie_ctrl;           // ie control register, D7:D4 as written
	bool m_ie_int;          // the 82586 INT pin
	bool m_ie_err;          // a DVMA error stopped the 82586's transfers
	bool m_parity_irq;          // parity error NMI
	bool m_vint;                // video retrace line (3/E board, 3/110 on-board)
	u8 m_cg4a_cmap[0x300];      // 3/110 colour map: 256 red, green, blue
	uint8_t m_buserr;
	offs_t m_fault_va;          // virtual address of the access in progress
	bool m_fault_write;
	bool m_watchdog = false;    // a watchdog reset is pending
	u8 m_onboard_irq = 0;       // onboard sources asserting each level (bit L)
	u8 m_vme_irq = 0;           // VME /IRQ lines asserted (bit L)
	bool m_scc_vectored = false; // the SCCs answer a level 6 IACK with a vector
	bool m_fpa_decode = false;  // the CPU board decodes FPA space (fpa())
	bool m_fpa_fitted = false;
	bool m_vme_cycle = false;   // the CPU (or onboard DVMA) is mastering VME
	bool m_vme_berr = false;    // ... and a slave asserted /BERR
	bool m_vme_bto = false;     // ... and nobody answered
	bool m_dvma_cycle = false;  // onboard DVMA in progress (AM: supervisor data)

	uint32_t m_context;
	uint8_t m_segmap[8][2048];
	uint32_t m_pagemap[4096];
	uint32_t m_ram_size, m_ram_size_words;
	bool m_bInBusErr;

	uint32_t m_cache_tags[0x4000], m_cache_data[0x4000];
	uint32_t m_bcopy[4];        // block copy line buffer (3/2xx)
};

uint32_t sun3_state::ram_r(offs_t offset)
{
	if (offset < m_ram_size_words) return m_ram_ptr[offset];

	if (!m_bInBusErr)
	{
		LOG("ram_r: bus error on timeout, access to invalid addr %08x, PC=%x\n", offset<<2, m_maincpu->pc());
		bus_error(BE_TIMEOUT);
	}

	return 0xffffffff;
}

void sun3_state::ram_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	// if writing bad parity is enabled
	if (((m_parregs[0] & 0x20000000) == 0x20000000) &&
		(m_irqctrl & 0x01000000) &&
		!(m_bInBusErr))
	{
		m_parregs[1] = offset<<2;
		LOG("Generating parity error, mem_mask %08x\n", mem_mask);
		switch (mem_mask)
		{
			case 0xff000000:
				m_parregs[0] |= 0x08<<24;
				break;

			case 0x00ff0000:
				m_parregs[1] += 1;
				m_parregs[0] |= 0x04<<24;
				break;

			case 0x0000ff00:
				m_parregs[1] += 2;
				m_parregs[0] |= 0x02<<24;
				break;

			case 0x000000ff:
				m_parregs[1] += 3;
				m_parregs[0] |= 0x01<<24;
				break;

			case 0x0000ffff:
				m_parregs[1] += 2;
				m_parregs[0] |= 0x03<<24;
				break;

			case 0xffff0000:
				m_parregs[0] |= 0x0c<<24;
				break;

			case 0xffffffff:    // no address adjust, show all 4 lanes as problematic
				m_parregs[0] |= 0x0f<<24;
				break;
		}

		// indicate parity interrupt
		m_parregs[0] |= 0x80000000;

		// and can we take that now?
		if (m_parregs[0] & 0x40000000)
		{
			m_bInBusErr = true; // prevent recursion
			m_parity_irq = true;
			update_irq5_7();
		}
	}

	if (offset < m_ram_size_words)
	{
		COMBINE_DATA(&m_ram_ptr[offset]);
		return;
	}

	if (!m_bInBusErr)
	{
		LOG("ram_w: bus error on timeout, access to invalid addr %08x, PC=%x\n", offset<<2, m_maincpu->pc());
		fflush(stdout);
		bus_error(BE_TIMEOUT);
	}
}

// byte offset, big-endian, of the first byte a 32-bit access touches
static offs_t first_byte_lane(uint32_t mem_mask)
{
	return (mem_mask & 0xff000000) ? 0 : (mem_mask & 0x00ff0000) ? 1 : (mem_mask & 0x0000ff00) ? 2 : 3;
}

// Device Space accesses by virtual address bits A31-A28, on a CPU board that
// supports the Floating Point Accelerator: 0x0 and 0xF go through the MMU,
// 0xE is the FPA, which the MMU doesn't translate, and 0x1-0xD time out.
// With the FPA disabled (enable register bit 1) an FPA access is an
// FPAENERR bus error; enabled, with no FPA, a timeout.  On other boards
// A31-A28 are ignored.  (Sun-3 Architecture Manual 2.0: Device Space, the
// System Enable register and the Bus Error register, PDF pp.7, 16, 19.)
// Returns true when the access has been dealt with here, with data read or
// written.  Control Space accesses don't come here.
bool sun3_state::fpa_space(offs_t offset, uint8_t fc, bool write, uint32_t &data, uint32_t mem_mask)
{
	if (!m_fpa_decode)
		return false;

	switch (offset >> 26)
	{
		case 0x0:
		case 0xf:
			return false;

		case 0xe:
			if (!BIT(m_enable, 24 + 1))
				bus_error(BE_FPENABLE);
			else if (!m_fpa_fitted)
				bus_error(BE_TIMEOUT);
			else if (!(write ? m_fpa->write(offset, data, mem_mask, BIT(fc, 2)) : m_fpa->read(offset, mem_mask, BIT(fc, 2), data)))
				bus_error(BE_FPBERR);
			return true;

		default:
			bus_error(BE_TIMEOUT);
			return true;
	}
}

uint32_t sun3_state::tl_mmu_r(offs_t offset, uint32_t mem_mask)
{
	uint8_t fc = m_maincpu->get_fc();

	// remembered for the bus error frame if this access faults
	if (!machine().side_effects_disabled())
	{
		m_fault_va = (offset << 2) | first_byte_lane(mem_mask);
		m_fault_write = false;
	}

	if ((fc == 3) && !machine().side_effects_disabled())
	{
		int page;

		switch (offset >> 26)
		{
			case 0: // IDPROM
				LOG("sun3: Read IDPROM at %x (mask %08x)\n", offset, mem_mask);
				return m_idprom_ptr[(offset*4)] << 24 | m_idprom_ptr[(offset*4)+1]<<16 | m_idprom_ptr[(offset*4)+2]<<8 | m_idprom_ptr[(offset*4)+3];

			case 1: // page map
				page = m_segmap[m_context & 7][(offset >> 15) & 0x7ff] << 4;
				page += (offset >> 11) & 0xf;
				LOG("sun3: Read page map at %x (entry %d)\n", offset<<1, page);
				return m_pagemap[page];

			case 2: // segment map
				LOG("sun3: Read segment map at %x (entry %d, user ctx %d mask %x)\n", offset<<2, (offset & ~0x3c000000) >> 15, m_context & 7, mem_mask);
				return m_segmap[m_context & 7][(offset >> 15) & 0x7ff]<<24;

			case 3: // context reg
				LOG("sun3: Read context reg\n");
				return m_context<<24;

			case 4: // enable reg
				return enable_r();

			case 5: // DVMA enable
				return m_dvma_enable<<24;

			case 6: // bus error
				m_bInBusErr = false;
				LOG("Reading bus error: %02x\n", m_buserr);
				return m_buserr<<24;

			case 7: // diagnostic reg
				return 0;

			case 8: // cache tags
				LOG("sun3: read cache tags @ %x, PC = %x\n", offset, m_maincpu->pc());
				return m_cache_tags[(offset & 0x3fff) >> 2];

			case 9: // cache data
				LOG("sun3: read cache data @ %x, PC = %x\n", offset, m_maincpu->pc());
				return m_cache_data[(offset & 0x3fff)];

			case 10: // flush cache
				return 0xffffffff;

			case 11: // block copy
				block_copy(offset, false);
				return 0xffffffff;

			case 15: // UART bypass
				LOG("sun3: read UART bypass @ %x, PC = %x, mask = %08x\n", offset, m_maincpu->pc(), mem_mask);
				return 0xffffffff;
		}
	}

	// boot state: until the PROM sets NOTBOOT (enable register bit 7, the
	// top byte of the longword here), supervisor program fetches go to the PROM
	if ((fc == M68K_FC_SUPERVISOR_PROGRAM) && !BIT(enable_r(), 31))
	{
		return m_rom_ptr[offset & 0x3fff];
	}

	// debugger hack
	if (machine().side_effects_disabled() && (offset >= (0xfef0000>>2)) && (offset <= (0xfefffff>>2)))
	{
		return m_rom_ptr[offset & 0x3fff];
	}

	uint32_t fpa_data = 0xffffffff;
	if ((fc != 3) && fpa_space(offset, fc, false, fpa_data, mem_mask))
		return fpa_data;

	// it's translation time
	uint8_t pmeg = m_segmap[m_context & 7][(offset >> 15) & 0x7ff];
	uint32_t entry = (pmeg << 4) + ((offset >> 11) & 0xf);

	LOG("sun3: Context = %d, pmeg = %d, offset >> 15 = %x, entry = %d, page = %d\n", m_context&7, pmeg, (offset >> 15) & 0x7ff, entry, (offset >> 11) & 0xf);

	if (m_pagemap[entry] & PM_VALID)
	{
		if ((m_pagemap[entry] & PM_SYSMASK) && (fc < M68K_FC_SUPERVISOR_DATA))
		{
			bus_error(BE_PROTERR);
			if (!machine().side_effects_disabled())
				m_bInBusErr = true;
			return 0xffffffff;
		}

		m_pagemap[entry] |= PM_ACCESSED;

		uint32_t tmp = (m_pagemap[entry] & 0x7ffff) << 11;
		tmp |= (offset & 0x7ff);

		LOG("pmeg %d, entry %d = %08x, virt %08x => tmp %08x\n", pmeg, entry, m_pagemap[entry], offset << 2, tmp);

		if (!machine().side_effects_disabled())
			LOG("sun3: Translated addr: %08x, type %d (page %d page entry %08x, orig virt %08x, FC %d)\n", tmp << 2, (m_pagemap[entry] >> 26) & 3, entry, m_pagemap[entry], offset<<2, fc);

		switch ((m_pagemap[entry] >> 26) & 3)
		{
			case 0: // type 0 space
				return m_type0space->read32(tmp, mem_mask);

			case 1: // type 1 space
				// magic ROM bypass
				if ((tmp >= (0x100000>>2)) && (tmp <= (0x10ffff>>2)))
				{
					return m_rom_ptr[offset & 0x3fff];
				}
				return m_type1space->read32(tmp, mem_mask);

			case 2: // type 2 space
				return m_type2space->read32(tmp, mem_mask);

			case 3: // type 3 space
				return m_type3space->read32(tmp, mem_mask);
		}
	}
	else
	{
		if (!machine().side_effects_disabled())
			LOG("sun3: pagemap entry not valid! (PC=%x)\n", m_maincpu->pc());
		bus_error(BE_INVALID);
		if (!machine().side_effects_disabled())
			m_bInBusErr = true;
		return 0xffffffff;
	}

	if (!machine().side_effects_disabled()) logerror("sun3: Unmapped read @ %08x (FC %d, mask %08x, PC=%x, seg %x)\n", offset<<2, fc, mem_mask, m_maincpu->pc(), offset>>15);

	return 0xffffffff;
}

void sun3_state::tl_mmu_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	uint8_t fc = m_maincpu->get_fc();

	// remembered for the bus error frame if this access faults
	if (!machine().side_effects_disabled())
	{
		m_fault_va = (offset << 2) | first_byte_lane(mem_mask);
		m_fault_write = true;
	}

	LOG("sun3: Write %08x (FC %d, mask %08x, PC=%x) to %08x\n", data, fc, mem_mask, m_maincpu->pc(), offset<<1);

	if (fc == 3)    // control space
	{
		int page;

		switch (offset >> 26)
		{
			case 0: // IDPROM
				return;

			case 1: // page map  fefaf32
				page = m_segmap[m_context & 7][(offset >> 15) & 0x7ff] << 4;
				LOG("context = %d, segment = %d, PMEG = %d, add = %d\n", m_context & 7, (offset >> 15) & 0x7ff, page, (offset >> 11) & 0xf);
				page += (offset >> 11) & 0xf;

				LOG("sun3: Write %04x to page map at %x (entry %d), ", data, offset<<2, page);
				COMBINE_DATA(&m_pagemap[page]);

				LOG("entry now %08x (adr %08x  PC=%x mask %x)\n", m_pagemap[page], (m_pagemap[page] & 0xfffff) << 13, m_maincpu->pc(), mem_mask);
				return;

			case 2: // segment map
				LOG("sun3: Write %02x to segment map at %x (entry %d, user ctx %d PC=%x mask %x)\n", (data>>24) & 0xff, offset<<2, (offset & ~0x3c000000)>>15, m_context & 7, m_maincpu->pc(), mem_mask);
				m_segmap[m_context & 7][(offset >> 15) & 0x7ff] = (data>>24) & 0xff;
				LOG("segment map[%d][%d] now %x\n", m_context & 7, (offset & ~0x3c000000) >> 15, m_segmap[m_context & 7][(offset & ~0x3c000000) >> 15] = (data>>24) & 0xff);
				return;

			case 3: // context reg
				LOG("sun3: Write (%x) %x to context\n", data, data>>24);
				m_context = data >> 24;
				return;

			case 4: // enable reg
				LOG("sun3: Write %x to enable, PC=%x\n", data, m_maincpu->pc());
				COMBINE_DATA(&m_enable);
				return;

			case 5: // DVMA enable
				m_dvma_enable = data>>24;
				return;

			case 6: // bus error (read-only)
				return;

			case 7: // diagnostic reg
				m_diag = data >> 24;
				update_leds();
				LOG("sun3: CPU LEDs to %02x (PC=%x)\n", m_diag ^ 0xff, m_maincpu->pc());
				return;

			case 8: // cache tags
				LOG("sun3: %08x to cache tags @ %x, PC = %x, mask = %08x\n", data, offset, m_maincpu->pc(), mem_mask);
				m_cache_tags[(offset & 0x3fff) >> 2] = data;
				return;

			case 9: // cache data
				LOG("sun3: %08x to cache data @ %x, PC = %x, mask = %08x\n", data, offset, m_maincpu->pc(), mem_mask);
				m_cache_data[(offset & 0x3fff)] = data;
				return;

			case 10: // flush cache
				return;

			case 11: // block copy
				block_copy(offset, true);
				return;

			case 15: // UART bypass
				LOG("sun3: %08x to UART bypass @ %x, PC = %x\n", data, offset, m_maincpu->pc());
				return;
			}
	}

	if ((fc != 3) && fpa_space(offset, fc, true, data, mem_mask))
		return;

	// it's translation time
	uint8_t pmeg = m_segmap[m_context & 7][(offset >> 15) & 0x7ff];
	uint32_t entry = (pmeg << 4) + ((offset >> 11) & 0xf);

	if (m_pagemap[entry] & PM_VALID)
	{
		if ((!(m_pagemap[entry] & PM_WRITEMASK)) ||
			((m_pagemap[entry] & PM_SYSMASK) && (fc < M68K_FC_SUPERVISOR_DATA)))
		{
			LOG("sun3: write protect MMU error (PC=%x)\n", m_maincpu->pc());
			bus_error(BE_PROTERR);
			if (!machine().side_effects_disabled())
				m_bInBusErr = true;
			return;
		}

		m_pagemap[entry] |= (PM_ACCESSED | PM_MODIFIED);

		uint32_t tmp = (m_pagemap[entry] & 0x7ffff) << 11;
		tmp |= (offset & 0x7ff);

		if (!machine().side_effects_disabled())
			LOG("sun3: Translated addr: %08x, type %d (page entry %08x, orig virt %08x)\n", tmp << 2, (m_pagemap[entry] >> 26) & 3, m_pagemap[entry], offset<<2);

		switch ((m_pagemap[entry] >> 26) & 3)
		{
			case 0: // type 0
				m_type0space->write32(tmp, data, mem_mask);
				return;

			case 1: // type 1
				LOG("write device space @ %x\n", tmp<<1);
				m_type1space->write32(tmp, data, mem_mask);
				return;

			case 2: // type 2
				m_type2space->write32(tmp, data, mem_mask);
				return;

			case 3: // type 3
				m_type3space->write32(tmp, data, mem_mask);
				return;
		}
	}
	else
	{
		if (!machine().side_effects_disabled())
			LOG("sun3: pagemap entry not valid!\n");
		bus_error(BE_INVALID);
		if (!machine().side_effects_disabled())
			m_bInBusErr = true;
		return;
	}

	logerror("sun3: Unmapped write %04x (FC %d, mask %04x, PC=%x) to %08x\n", data, fc, mem_mask, m_maincpu->pc(), offset<<2);
}

uint32_t sun3_state::parity_r(offs_t offset)
{
	uint32_t rv = m_parregs[offset];

	if (offset == 0)    // clear interrupt if any
	{
		m_parity_irq = false;
		update_irq5_7();
		m_parregs[offset] &= ~0x8f000000;
	}

	return rv;
}

void sun3_state::parity_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	LOG("sun3: %08x to parity registers @ %x (mask %08x)\n", data, offset, mem_mask);

	if (offset == 0)
	{
		m_parregs[0] &= 0x8f000000;

		if ((m_parregs[0] & 0x80000000) && (data & 0x40000000))
		{
			m_parity_irq = true;
			update_irq5_7();
		}

		m_parregs[0] |= (data & 0x70000000);
	}
	else
	{
		COMBINE_DATA(&m_parregs[offset]);
	}
}

void sun3_state::sun3_mem(address_map &map)
{
	map(0x00000000, 0xffffffff).rw(FUNC(sun3_state::tl_mmu_r), FUNC(sun3_state::tl_mmu_w));
}

// type 0 device space
void sun3_state::vmetype0space_map(address_map &map)
{
	map(0x00000000, 0x08ffffff).rw(FUNC(sun3_state::ram_r), FUNC(sun3_state::ram_w));
	map(0x09000000, 0xffffffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
	map(0xfe400000, 0xfe41ffff).ram(); // not sure what's going on here (3/110)
	map(0xff000000, 0xff03ffff).m(m_bwtwo, FUNC(sun_bwtwo_device::vram_map));
	map(0xff1c0000, 0xff1c0001).rw(m_bwtwo, FUNC(sun_bwtwo_device::ctrl_r), FUNC(sun_bwtwo_device::ctrl_w));
}

// type 0 on the 3/E: the CPU board's 4 MB; memory and frame buffer boards on
// the private bus install themselves above it (bus/sun3e)
void sun3_state::vmetype0space_3e_map(address_map &map)
{
	map(0x00000000, 0x003fffff).rw(FUNC(sun3_state::ram_r), FUNC(sun3_state::ram_w));
	map(0x00400000, 0xffffffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
}

// type 0 without VRAM (3/50)
void sun3_state::vmetype0space_novram_map(address_map &map)
{
	map(0x00000000, 0x08ffffff).rw(FUNC(sun3_state::ram_r), FUNC(sun3_state::ram_w));
	map(0x09000000, 0xffffffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
}

// type 1 device space
void sun3_state::vmetype1space_map(address_map &map)
{
	map(0x00000000, 0x0000000f).rw(m_scc1, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x00020000, 0x0002000f).rw(m_scc2, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x00040000, 0x000407ff).ram().share("nvram");   // type 2816 parallel EEPROM
	map(0x00060000, 0x0006ffff).rw(m_rtc, FUNC(icm7170_device::read), FUNC(icm7170_device::write));
	map(0x00080000, 0x0008000f).rw(FUNC(sun3_state::parity_r), FUNC(sun3_state::parity_w));
	map(0x000a0000, 0x000a0003).rw(FUNC(sun3_state::irqctrl_r), FUNC(sun3_state::irqctrl_w));
	map(0x00100000, 0x0010ffff).rom().region("user1", 0);

	// empty device slots: Intel Ethernet, color map, unassigned, and the
	// onboard SCSI on the boards without it
	map(0x000c0000, 0x000fffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
	map(0x00110000, 0x0013ffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
	map(0x00140000, 0x0015ffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
	map(0x00160000, 0x001dffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
	// the ECC memory boards' registers, 0x40 bytes a board (3/2xx)
	map(0x001e0000, 0x001e00ff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
	map(0x00200000, 0xffffffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
}

// type 1 with the AMD Ethernet (3/50, 3/60)
void sun3_state::vmetype1space_lance_map(address_map &map)
{
	vmetype1space_map(map);
	map(0x00120000, 0x00120003).rw(m_lance, FUNC(am79c90_device::regs_r), FUNC(am79c90_device::regs_w));
}

// type 1 with the Intel Ethernet (3/1xx, 3/2xx): the 2060 board's device
// table has the 82586 control register at 0xc0000 and no AMD Ethernet
// (2060 Hardware Reference p24)
void sun3_state::vmetype1space_ie_map(address_map &map)
{
	vmetype1space_map(map);
	map(0x000c0000, 0x000c0003).rw(FUNC(sun3_state::ie_ctrl_r), FUNC(sun3_state::ie_ctrl_w)).umask32(0xff000000);
}

// The 3/110's on-board colour frame buffer, the cg4 "Type A" (NetBSD
// sun3/dev/cg4reg.h; SunOS cg4reg.h as quoted on port-sun3, 1996-07-15):
// a 1-bit enable plane at 0xfe400000, an 8-bit plane at 0xfe800000 and the
// 1-bit overlay, the bwtwo the PROM and SunOS console use, at 0xff000000;
// its colour map is in type 1 space at 0xe0000.
void sun3_state::vmetype0space_110_map(address_map &map)
{
	vmetype0space_map(map);
	map(0xfe400000, 0xfe41ffff).ram().share(m_cg4_enable);
	map(0xfe800000, 0xfe8fffff).ram().share(m_cg4_pixels);
}

// The colour map: three 256-byte sections, red, green and blue, each byte
// read/write (Sun-3 Architecture Manual 2.0, 5.4 "Color Map"), then a
// status byte (NetBSD cg4reg.h struct amd_regs).
void sun3_state::vmetype1space_110_map(address_map &map)
{
	vmetype1space_ie_map(map);
	map(0x000e0000, 0x000e0303).rw(FUNC(sun3_state::cg4a_cmap_r), FUNC(sun3_state::cg4a_cmap_w));
}

// type 1 with the onboard SCSI (3/50, 3/60): the 2060 CPU board of the
// 3/110-3/150 has none (2060 Hardware Reference p24); the 3/2xx and 3/E are
// taken to match (verify)
void sun3_state::vmetype1space_scsi_map(address_map &map)
{
	vmetype1space_lance_map(map);
	// the rest of the slot answers and ignores the cycle: the PROM's si-style
	// probe writes the vector/AM register at +0x1c, which the onboard
	// logic doesn't have (decode size inferred)
	map(0x00140000, 0x0015ffff).noprw();
	map(0x00140000, 0x00140007).rw(m_sbc, FUNC(ncr5380_device::read), FUNC(ncr5380_device::write)).umask32(0xffffffff);
	map(0x00140010, 0x00140011).rw(m_udc, FUNC(am9516_device::data_r), FUNC(am9516_device::data_w));
	map(0x00140012, 0x00140013).rw(m_udc, FUNC(am9516_device::addr_r), FUNC(am9516_device::addr_w));
	map(0x00140014, 0x00140015).r(FUNC(sun3_state::scsi_fifo_data_r));
	map(0x00140016, 0x00140017).rw(FUNC(sun3_state::scsi_fifo_count_r), FUNC(sun3_state::scsi_fifo_count_w));
	map(0x00140018, 0x00140019).rw(FUNC(sun3_state::scsictrl_r), FUNC(sun3_state::scsictrl_w));
}

// type 2 device space (VME D16)
void sun3_state::vmetype2space_map(address_map &map)
{
	map(0x00000000, 0xffffffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
}

// type 3 device space (VME D32)
void sun3_state::vmetype3space_map(address_map &map)
{
	map(0x00000000, 0xffffffff).rw(FUNC(sun3_state::bus_timeout_r), FUNC(sun3_state::bus_timeout_w));
}

// type 2 and 3 on the VME models: the bus itself, D16 and D32
void sun3_state::vmetype2space_vme_map(address_map &map)
{
	map(0x00000000, 0xffffffff).rw(FUNC(sun3_state::vme_d16_r), FUNC(sun3_state::vme_d16_w));
}

void sun3_state::vmetype3space_vme_map(address_map &map)
{
	map(0x00000000, 0xffffffff).rw(FUNC(sun3_state::vme_d32_r), FUNC(sun3_state::vme_d32_w));
}

/*
    VMEbus (3/110, 3/150, 3/260, 3/E), from the 2060 CPU Hardware Reference
    800-1370-02 and Engineering Manual 800-1386-13 and the Sun-3 Architecture
    Manual 2.0 (5.16-5.17, 8).

    Master: page types 2 (D16) and 3 (D32).  Physical 0-FEFFFFFF is A32,
    FF000000-FFFEFFFF A24, FFFF0000 up A16.  The address modifier is AM5:4
    from that range, then 1, then the 68020's FC2:0 (ENG table 29-2), so
    supervisor data is 0d/3d/2d and user program 0a/3a.  A type 2 long is
    two word cycles, as the 68020's dynamic bus sizing splits it.  A slave's
    /BERR gives VMEBERR in the bus error register, no answer TIMEOUT.  The
    2060's 737 us bus timeout is not modelled: the bus error is immediate.
*/
int sun3_state::vme_am(offs_t pa, offs_t &addr)
{
	// onboard DVMA reaching VME through the MMU runs as supervisor data
	// (inferred: the DVMA path has no FC of its own)
	unsigned const fc = m_dvma_cycle ? 5 : (m_maincpu->get_fc() & 7);
	unsigned range;
	if (pa < 0xff000000)
	{
		addr = pa;
		range = 0x00;
	}
	else if (pa < 0xffff0000)
	{
		addr = pa & 0x00ffffff;
		range = 0x30;
	}
	else
	{
		addr = pa & 0x0000ffff;
		range = 0x20;
	}

	// FC 1/2/5/6 are data and program, FC 3 and 7 the block transfer codes
	// (3 is user-defined on the 68020 and only reachable through MOVES); A16
	// has no program or block AM, so those fold to its data AM (inferred).
	// FC 0 and 4 make AMs nothing on the bus decodes.
	if (fc == 0 || fc == 4)
		return -1;
	if (range == 0x20)
		return 0x29 | (fc & 4);
	return range | 0x08 | fc;
}

u32 sun3_state::vme_master(offs_t offset, u32 data, u32 mem_mask, bool d16, bool write)
{
	offs_t addr;
	int const am = vme_am(offset << 2, addr);
	if (am < 0)
	{
		bus_timeout(offset);
		return 0xffffffff;
	}

	address_space &space = m_vme->space(vme::address_modifier(am));
	m_vme_cycle = true;
	m_vme_berr = m_vme_bto = false;
	if (!d16)
	{
		if (write)
			space.write_dword(addr, data, mem_mask);
		else
			data = space.read_dword(addr, mem_mask);
	}
	else
	{
		// one word cycle per half the CPU asked for, high half first; a bus
		// error on the first ends the access
		for (unsigned half = 0; half < 2 && !m_vme_berr && !m_vme_bto; half++)
		{
			unsigned const shift = half ? 0 : 16;
			u16 const mask = u16(mem_mask >> shift);
			if (!mask)
				continue;
			if (write)
				space.write_word(addr + half * 2, u16(data >> shift), mask);
			else
				data = (data & ~(u32(0xffff) << shift)) | (u32(space.read_word(addr + half * 2, mask)) << shift);
		}
	}
	m_vme_cycle = false;

	if (m_vme_bto)
		bus_timeout(offset);
	else if (m_vme_berr)
		bus_error(BE_VMEBERR);

	return data;
}

/*
    Slave (VME DVMA), ARCH 5.17: system DVMA, A24 or A32 0-FFFFF, is the top
    megabyte of virtual space in the current context, supervisor, enabled by
    EN.SDVMA (system enable D5).  User DVMA, A32 with A31 set, takes the
    context from A30:28 and the address from A27:0, with user protection, for
    the contexts enabled in the user DVMA enable register.  A fault, or the
    slave being disabled, gives the master /BERR; the CPU sees nothing.  The
    slave decodes AM5:4 (A32 or A24) and not the rest of the AM.  A DVMA page
    that maps back onto VME is refused the same way, since the board can't
    master the bus while a card holds it (inferred).
*/
bool sun3_state::vme_slave(offs_t va, int ctx, bool user, bool write, u32 &data, u32 mem_mask)
{
	if (machine().side_effects_disabled())
		return false;

	address_map_bank_device *space;
	offs_t pa;
	bool const enabled = user ? BIT(m_dvma_enable, ctx) : BIT(m_enable, 24 + 5);
	if (m_vme_cycle || !enabled)
	{
		// not answering: the bus timer ends the cycle
		LOG("VME slave %s %08x not enabled\n", write ? "write" : "read", va);
		m_vme->berr_w(0);
		data = 0xffffffff;
		return false;
	}
	if (!dvma_lookup(va, write, space, pa, ctx, user) || space == m_type2space.target() || space == m_type3space.target())
	{
		m_vme->berr_w(0);
		data = 0xffffffff;
		return false;
	}

	if (write)
		space->write32(pa, data, mem_mask);
	else
		data = space->read32(pa, mem_mask);
	return true;
}

/*
    Block copy (3/2xx), control space 0xB0000000: a read loads the 16-byte
    line at the virtual address in A27:4 into a line buffer, a write stores
    the buffer to the line at its address; the data on the bus is ignored.
    SunOS 4.1.1 bzero and bcopy use it when _bcenable is set (zerostart: one
    read from a zeroed block, then a write per line), so ignoring it leaves
    "zeroed" memory full of garbage.  The semantics are inferred from that
    use: no Sun document for the 3/200 block copy unit is on hand.  The line
    goes through the MMU in the current context as supervisor data (the
    cache that does this in hardware isn't modelled); a missing page faults
    as an ordinary access would (inferred).
*/
void sun3_state::block_copy(offs_t offset, bool write)
{
	offs_t const va = (offset << 2) & 0x0ffffff0;
	address_map_bank_device *space;
	offs_t pa;
	if (!dvma_lookup(va, write, space, pa))
	{
		bus_error(BE_INVALID);
		m_bInBusErr = true;
		return;
	}
	for (unsigned i = 0; i < 4; i++)
	{
		if (write)
			space->write32(pa + i, m_bcopy[i]);
		else
			m_bcopy[i] = space->read32(pa + i);
	}
}

// The CPU's interrupt level is any onboard source or the VME line at it.
// A video board's retrace sets the level 4 request at its rising edge when
// the interrupt register enables it (Sun-3 Architecture Manual 2.0) and the
// 3/E's J800 5-6 "Enable video board interrupt" is in.  The 3/110's on-board
// frame buffer drives it too, without a jumper.
void sun3_state::pbus_vint_w(int state)
{
	if (state && !m_vint && (!m_j800 || BIT(m_j800->read(), 0)) && BIT(m_irqctrl, 24) && BIT(m_irqctrl, 28))
		set_irq(4, true);
	m_vint = state;
}

void sun3_state::set_irq(unsigned level, bool state)
{
	if (state)
		m_onboard_irq |= 1U << level;
	else
		m_onboard_irq &= ~(1U << level);
	m_maincpu->set_input_line(INPUT_LINE_IRQ0 + level, BIT(m_onboard_irq | m_vme_irq, level) ? ASSERT_LINE : CLEAR_LINE);
}

template <unsigned L> void sun3_state::vme_irq_w(int state)
{
	if (!state)
		m_vme_irq |= 1U << L;
	else
		m_vme_irq &= ~(1U << L);
	m_maincpu->set_input_line(INPUT_LINE_IRQ0 + L, BIT(m_onboard_irq | m_vme_irq, L) ? ASSERT_LINE : CLEAR_LINE);
}

// Interrupt acknowledge: an onboard source at the level wins and is
// autovectored (HW p19); otherwise the VME card at the level returns its
// vector on an IACK cycle with the level on A3:1.  If none answers, the
// cycle ends in a bus error and the 68020 takes the spurious interrupt
// (ARCH 8.2).
u8 sun3_state::iack_r(offs_t offset)
{
	unsigned const level = offset >> 1;
	if (machine().side_effects_disabled())
		return m68000_base_device::autovector(level);

	/*
	    The 3/1xx and 3/2xx SCCs give a vector on level 6 IACK; SunOS 4.1.1
	    programs WR2 (zs0 0x90, zs1 0x91, status low) and installs a handler
	    per chip, channel and condition, except on the 3/50, 3/60 and 3/E,
	    which autovector.  The order of the two SCCs on the IEI/IEO chain,
	    and an autovector when neither gives one (WR9 NV), are inferred.
	*/
	if (level == 6 && m_scc_vectored && BIT(m_onboard_irq, 6))
	{
		for (z80scc_device *const scc : { m_scc1.target(), m_scc2.target() })
		{
			int const vector = scc->m1_r();
			if (vector >= 0)
				return u8(vector);
		}
		return m68000_base_device::autovector(level);
	}

	if (BIT(m_onboard_irq, level) || !m_vme || !BIT(m_vme_irq, level))
		return m68000_base_device::autovector(level);

	u32 const vector = m_vme->space(vme::IACK).read_dword(level << 1);
	if (!m_vme->iackin_r())
	{
		m_vme->iackout_w(1);
		LOG("VME IACK level %u: no response, spurious\n", level);
		return 0x18;
	}
	return u8(vector);
}

void sun3_state::cpu_space_map(address_map &map)
{
	map(0xfffffff0, 0xffffffff).r(FUNC(sun3_state::iack_r));
}

// An access nothing answers ends in a bus timeout, which the PROM and SunOS
// probe with.  VME space: the 3/50 and 3/60 have no VMEbus and no VME boards
// are emulated for the others; SunOS startup() pokes VME pages 0-896KB,
// where VME masters see DVMA, and panics "dvma collision" if any write
// completes.  OBIO: the empty 128K device slots, so the kernel does not
// attach e.g. an Intel Ethernet at 0xc0000.  TIMEOUT rather than VMEBERR for
// VME is inferred.  Devices added to these maps take precedence.
// Raise a bus error for the CPU access in progress.  The Sun MMU sits outside
// the 68020, so this goes through the core's external-MMU path: the faulting
// instruction is abandoned with its registers as they were at its start, and
// the frame carries its PC and the fault's address, read/write and function
// code.  Kernels page-fault in the middle of instructions such as
// "moves.b d2,(a1)+" (copyout to a fresh user stack) and resume them after
// mapping the page; raising M68K_LINE_BUSERROR instead lets the instruction
// finish, post-increment included, so the resumed copy lands a byte late.
void sun3_state::bus_error(uint8_t type)
{
	if (machine().side_effects_disabled())
		return;

	m_buserr = type;
	m_maincpu->set_buserror_details(m_fault_va, m_fault_write ? 0 : 1, m_maincpu->get_fc(), true);
}

uint32_t sun3_state::bus_timeout_r(offs_t offset)
{
	bus_timeout(offset);
	return 0xffffffff;
}

void sun3_state::bus_timeout_w(offs_t offset, uint32_t data)
{
	bus_timeout(offset);
}

void sun3_state::bus_timeout(offs_t offset)
{
	if (machine().side_effects_disabled())
		return;

	LOG("bus timeout at %08x, PC=%x\n", offset << 2, m_maincpu->pc());
	bus_error(BE_TIMEOUT);
}

uint32_t sun3_state::enable_r()
{
	// Incorporate diag switch value.
	const uint32_t diagsw = m_diagsw->read() << 24;
	return (m_enable & ~(u32(1) << 24)) | diagsw;
}

uint32_t sun3_state::irqctrl_r()
{
	return m_irqctrl;
}

void sun3_state::irqctrl_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	LOG("sun3: %08x to interrupt control (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_irqctrl);

	// the software interrupt bits SOFT1 and SOFT3 drive levels 1 and 3 for as
	// long as they are set; handlers clear their bit to drop the level
	bool const all = BIT(m_irqctrl, 24);
	set_irq(1, all && BIT(m_irqctrl, 25));
	update_irq3();

	if (!all)    // master enable clear, clear all interrupts
		m_parity_irq = false;

	// turning off the level 4 enable (or all interrupts) clears the video
	// interrupt request (Sun-3 Architecture Manual 2.0, interrupt register)
	if (!all || !BIT(m_irqctrl, 28))
		set_irq(4, false);

	// a clock enable bit held low clears its latch
	if (!BIT(m_irqctrl, 29))
		m_clk5 = false;
	if (!BIT(m_irqctrl, 31))
		m_clk7 = false;

	update_irq2();
	update_irq5_7();
	update_irq6();
}

// The 68020's RESET instruction resets the 68881, the interrupt register and
// the Ethernet interface, nothing else (Sun-3 Architecture Manual, chapter 7
// "CPU Reset", chart).  The PROM executes it on the way back from a reboot;
// without it the LANCE keeps receiving and interrupting into the new kernel.
void sun3_state::cpu_reset_w(int state)
{
	if (!state)
		return;
	if (m_lance.found())
		m_lance->reset();
	if (m_edlc.found())
		ie_ctrl_w(0);
	irqctrl_w(0, 0);

	// A CPU reset also drives VMEbus SYSRESET-, a CPU-to-bus jumper option
	// (Sun-3 Architecture Manual 2.0 p.40, "P"; 2060 CPU Hardware Reference
	// Table 2-1).  The board in slot 1 is the bus arbiter, which is the
	// configuration that drives it (inferred: no 3/2xx board manual).
	// The memory boards are not VMEbus devices: they sit on the private P2
	// memory bus, and the same chart leaves the ECC Memory Enable register
	// alone on a CPU reset.  Resetting them disabled main memory under the
	// PROM's boot command, which executes RESET with its stack in that
	// memory (PROM 3.0 at 0x0fef05b4): its rts popped garbage and the
	// machine fell into a watchdog reset loop.
	if (m_vme.found())
	{
		for (device_t &slot : m_vme->subdevices())
		{
			device_slot_interface *const intf = dynamic_cast<device_slot_interface *>(&slot);
			device_t *const card = intf ? intf->get_card_device() : nullptr;
			if (card && !dynamic_cast<vme_sun3_mem_device_base *>(card))
				card->reset();
		}
	}
}

// The watchdog turns a CPU halted by a double bus fault into a reset that
// clears the same devices as power-on (Sun-3 Architecture Manual, chapter 7).
// The bus error register isn't initialized by it; bit 0 comes up set, which
// is how the PROM tells a watchdog reset from a cold start and prints
// "Watchdog Reset!" (PROM 3.0.1 at 0x0fef011e).
void sun3_state::cpu_halt_w(int state)
{
	if (!state || m_watchdog)
		return;
	logerror("double bus fault at %08x, watchdog reset\n", m_maincpu->pc());
	m_watchdog = true;
	machine().schedule_soft_reset();
}

// Level 2 is shared by the software interrupt bit and the onboard SCSI, whose
// 5380 and UDC interrupts are gated by the CSR's INTR_EN (Sun-3 Architecture
// Manual 5.15; NetBSD si_obio.c attaches at level 2).
void sun3_state::update_irq2()
{
	bool const scsi = BIT(m_scsictrl, 2) && (m_sbc_irq || m_udc_irq);
	bool const level2 = BIT(m_irqctrl, 24) && (BIT(m_irqctrl, 26) || scsi);
	set_irq(2, level2);
}

// Level 3 is SOFT3 or the Ethernet: the LANCE's INTR, or the 82586's INT or
// a DMA error gated by the ie control register's INTEN (2060 Hardware
// Reference p29; NetBSD attaches le0 and ie0 at ipl 3).
void sun3_state::update_irq3()
{
	bool const ie = BIT(m_ie_ctrl, 4) && (m_ie_int || m_ie_err);
	bool const level3 = BIT(m_irqctrl, 24) && (BIT(m_irqctrl, 27) || m_lance_irq || ie);
	set_irq(3, level3);
}

/*
    ie control register, OBIO 0xc0000 (2060 Hardware Reference p29; NetBSD
    if_iereg.h IEOB_*): D7 RESET- (0 resets the 82586 and clears ERR), D6
    LOOPB- (0 = loopback), D5 CA, D4 INTEN; read back with D3:D2 0, D1 ERR
    and D0 the 82586's INT, which shows whatever INTEN is.  Power-on and the
    RESET instruction clear it.  CA reaches the chip on the 0->1 edge: the
    i82586 device acts on every assertion, and drivers rewrite the register
    with CA still set.
*/
u8 sun3_state::ie_ctrl_r()
{
	return (m_ie_ctrl & 0xf0) | (m_ie_err ? 0x02 : 0) | (m_ie_int ? 0x01 : 0);
}

void sun3_state::ie_ctrl_w(u8 data)
{
	m_ie_ctrl = data & 0xf0;
	m_edlc->reset_w(!BIT(data, 7));
	m_edlc->set_loopback(!BIT(data, 6));
	if (!BIT(data, 7))
		m_ie_err = false;
	m_edlc->ca(BIT(data, 5));
	update_irq3();
}

/*
    The 82586 masters the top 16 MB of virtual space in the current context
    as supervisor data, like the other onboard DMA, with the bytes of each
    word swapped so that it sees its little-endian structures (2060 Hardware
    Reference p30; its SCP at 0xfffff4 lands at 0x0ffffff4).  It may only
    reach type 0 memory: a fault, another space or a memory error sets ERR
    and stops its transfers until RESET- (p30); the CPU sees no bus error.
*/
bool sun3_state::ie_dma_check(offs_t va, bool write, address_map_bank_device *&space, offs_t &pa)
{
	if (!m_ie_err && dvma_lookup(va, write, space, pa) && space == m_type0space.target())
		return true;
	if (!m_ie_err)
	{
		logerror("ie DVMA %s error at %08x\n", write ? "write" : "read", va);
		m_ie_err = true;
		update_irq3();
	}
	return false;
}

u16 sun3_state::ie_dma_r(offs_t offset, u16 mem_mask)
{
	if (machine().side_effects_disabled())
		return 0xffff;
	offs_t const va = 0x0f000000 | ((offset << 1) & 0x00fffffe);
	address_map_bank_device *space;
	offs_t pa;
	if (!ie_dma_check(va, false, space, pa))
		return 0xffff;
	unsigned const shift = BIT(va, 1) ? 0 : 16;
	u16 const data = space->read32(pa, u32(swapendian_int16(mem_mask)) << shift) >> shift;
	return swapendian_int16(data);
}

void sun3_state::ie_dma_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const va = 0x0f000000 | ((offset << 1) & 0x00fffffe);
	address_map_bank_device *space;
	offs_t pa;
	if (!ie_dma_check(va, true, space, pa))
		return;
	unsigned const shift = BIT(va, 1) ? 0 : 16;
	space->write32(pa, u32(swapendian_int16(data)) << shift, u32(swapendian_int16(mem_mask)) << shift);
}

void sun3_state::ie_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(sun3_state::ie_dma_r), FUNC(sun3_state::ie_dma_w));
}

// Level 6 is the two 8530s' INT outputs, wire-ORed and autovectored (NetBSD
// attaches zsc0/zsc1 at ipl 6), gated by ALL_ENAB like the other levels.
void sun3_state::update_irq6()
{
	bool const level6 = BIT(m_irqctrl, 24) && (m_scc_irq[0] || m_scc_irq[1]);
	set_irq(6, level6);
}

// The 7170's interrupt output is latched by the interrupt register on its
// rising edge, into level 5 if CLOCK_ENAB_5 (bit 5) is set and level 7 if
// CLOCK_ENAB_7 (bit 7) is; software clears a latch by taking its enable bit
// low, and the 7170 by reading its interrupt status (NetBSD sun3 clock.c
// clock_intr, interreg.h).  ALL_ENAB gates both levels.
void sun3_state::rtc_irq_w(int state)
{
	if (state && !m_rtc_irq)
	{
		if (BIT(m_irqctrl, 29))
			m_clk5 = true;
		if (BIT(m_irqctrl, 31))
			m_clk7 = true;
	}
	m_rtc_irq = state;
	update_irq5_7();
}

void sun3_state::update_irq5_7()
{
	bool const all = BIT(m_irqctrl, 24);
	set_irq(5, all && m_clk5);
	set_irq(7, (all && m_clk7) || m_parity_irq);
}

/*
    Onboard SCSI (3/50, 3/60), OBIO 0x140000.  The 5380 moves bytes through a
    byte-pack latch onto a 16-bit bus, where the Am9516 UDC's channel 1 (DR1-,
    MAME's channel 0) writes or reads them a word at a time over DVMA.  A
    16-bit byte counter, loaded by the CPU, ends the transfer: its carry drives
    the 5380's EOP.  There is no FIFO on the 3/60, though the registers keep
    the names of the earlier design.  Sources: Sun-3 Architecture Manual 2.0
    section 5.15; 3/60 schematic 501-1205-01 sheets 6-7; NetBSD sun3 sireg.h,
    si_obio.c; Linux sun3_scsi.c.

    0x140014  fifo_data   r   the latch: the odd last byte of a read in the
                              high half, or the last word if the UDC missed it
    0x140016  fifo_count  rw  byte count, counting down; residual on read
    0x140018  csr         rw  bits 0-3 written, the rest status (below)
*/

uint16_t sun3_state::scsictrl_r()
{
	// Status per the 3/60 schematic's status latch: D8 UDC interrupt, D9 5380
	// interrupt, D10 FIFO_EMPTY tied high (no FIFO), D13 DVMA bus error, D15
	// transfer active.  D11, D12 (ID, 0 on OBIO) and D14 are tied low.  D15 is
	// taken here as "a word is waiting for the UDC" (inferred: its PAL is not
	// documented).
	return (m_scsictrl & 0x000f) | 0x0400
		| (m_udc_irq ? 0x0100 : 0)
		| (m_sbc_irq ? 0x0200 : 0)
		| (m_scsi_berr ? 0x2000 : 0)
		| (m_udc_req ? 0x8000 : 0);
}

void sun3_state::scsictrl_w(uint16_t data)
{
	// bit 0 SCSI_RES-: resets the 5380 and the UDC
	if (BIT(data ^ m_scsictrl, 0) && m_sbc)
	{
		m_sbc->reset();
		m_udc->reset();
	}

	// bit 1 FIFO_RES-: empties the byte-pack latch; the byte count survives
	// (NetBSD and Linux both read it back after the reset).  Clearing the bus
	// error here too is inferred.
	if (!BIT(data, 0) || !BIT(data, 1))
	{
		m_scsi_packed = 0;
		m_scsi_berr = false;
		m_scsi_final = false;
		m_scsi_dack_timer->adjust(attotime::never);
		udc_request(false);
	}

	m_scsictrl = data & 0x000f;
	update_irq2();
}

uint16_t sun3_state::scsi_fifo_data_r()
{
	return m_scsi_pack;
}

uint16_t sun3_state::scsi_fifo_count_r()
{
	return m_scsi_count;
}

void sun3_state::scsi_fifo_count_w(uint16_t data)
{
	// NetBSD si_obio.c: the count is ignored once the bus is in a data phase.
	// Not modelled; every known driver loads it before the data phase.
	m_scsi_count = data;
}

void sun3_state::sbc_irq_w(int state)
{
	m_sbc_irq = state;
	update_irq2();
}

void sun3_state::udc_int_w(int state)
{
	m_udc_irq = state;
	update_irq2();
}

void sun3_state::udc_request(bool state)
{
	if (state != m_udc_req)
	{
		m_udc_req = state;
		m_udc->dreq_w<0>(state ? 0 : 1);
	}
}

// One byte crossed between the 5380 and the latch.  On a write, the count
// running out asserts EOP with this byte (the counter's carry, S.CO-, feeds the
// SCSI4 PAL that drives S.EOP-); a read is ended by the target's phase change
// instead ("EOP will only be asserted on a write operation", Sun-3/E SCSI board
// manual 800-8027 4.1, same si design).
void sun3_state::scsi_byte_done()
{
	if (m_scsi_count && !--m_scsi_count && BIT(m_scsictrl, 3))
	{
		m_sbc->eop_w(1);
		m_scsi_final = true;
		m_scsi_dack_timer->adjust(attotime::from_hz(16_MHz_XTAL / 4));
	}
}

// After the last byte of a write the 5380 holds ACK until DACK cycles once
// more (SP-1051 10.5.2), and the target can't move to STATUS until it drops.
// The glue makes that extra cycle: the 3/E board manual notes "one additional
// cycle" at the end of every write.  Its timing here -- once the target has
// taken the byte and dropped REQ -- is inferred from the SCSI PALs watching
// S.REQ and S.ACK; that the 3/60's count stays at 0 rather than wrapping as
// the 3/E's does is inferred from NetBSD si_obio.c, which reads the residual
// straight from it.
TIMER_CALLBACK_MEMBER(sun3_state::scsi_final_dack)
{
	if (!m_scsi_final)
		return;

	u32 const ctrl = m_scsibus->ctrl_r();
	if (ctrl & nscsi_device_interface::S_REQ)
	{
		// the target hasn't taken the last byte yet
		m_scsi_dack_timer->adjust(attotime::from_hz(16_MHz_XTAL / 4));
		return;
	}

	m_scsi_final = false;
	if (ctrl & nscsi_device_interface::S_ACK)
		m_sbc->dma_w(0);
}

void sun3_state::sbc_drq_w(int state)
{
	m_sbc_drq = state;
	scsi_dma_step();
}

// Serve the 5380's DMA request unless the latch still holds a word for the
// UDC; udc_flyby_r comes back here once the UDC has taken it, so a request
// raised meanwhile is not lost (the 5380 only signals DRQ edges).
void sun3_state::scsi_dma_step()
{
	if (!m_sbc_drq || !BIT(m_scsictrl, 1) || m_udc_req)
		return;

	if (BIT(m_scsictrl, 3))
	{
		// SEND, memory to disk: fetch a word, then hand it over a byte at a
		// time, high byte first (udc_flyby_w delivers the first)
		if (!m_scsi_packed)
			udc_request(true);
		else
		{
			m_scsi_packed = 0;
			m_sbc->dma_w(m_scsi_pack & 0xff);
			scsi_byte_done();
		}
	}
	else
	{
		// receive, disk to memory: the first byte of a pair is the high one
		u8 const data = m_sbc->dma_r();
		if (m_scsi_packed)
		{
			m_scsi_pack = (m_scsi_pack & 0xff00) | data;
			m_scsi_packed = 2;
		}
		else
		{
			m_scsi_pack = u16(data) << 8;
			m_scsi_packed = 1;
		}
		scsi_byte_done();

		// a pair is complete: the UDC writes it out (an odd last byte stays
		// in the latch for the driver to read from fifo_data)
		if (m_scsi_packed == 2)
			udc_request(true);
	}
}

uint16_t sun3_state::udc_flyby_r()
{
	// UDC writing a received word to memory; the latch is free for the next
	// byte only once the word has been taken
	u16 const data = m_scsi_pack;
	if (!machine().side_effects_disabled())
	{
		m_scsi_packed = 0;
		udc_request(false);
		scsi_dma_step();
	}
	return data;
}

void sun3_state::udc_flyby_w(uint16_t data)
{
	// UDC has read a word to send: the 5380 takes the high byte now and the
	// low byte on its next request
	m_scsi_pack = data;
	m_scsi_packed = 1;
	udc_request(false);
	m_sbc->dma_w(data >> 8);
	scsi_byte_done();
}

/*
    DVMA: the UDC's 24-bit addresses are the top 16 MB of the 256 MB virtual
    space (Sun-3 Architecture Manual 5.15), translated by the MMU in the
    current context as supervisor data accesses.  A missing or write-protected
    page sets the CSR's bus error bit instead of faulting the CPU.
*/
bool sun3_state::dvma_lookup(offs_t va, bool write, address_map_bank_device *&space, offs_t &pa, int ctx, bool user)
{
	offs_t const offset = va >> 2;   // 32-bit word index, as tl_mmu_r/w use
	uint8_t const pmeg = m_segmap[(ctx < 0 ? m_context : ctx) & 7][(offset >> 15) & 0x7ff];
	uint32_t &pte = m_pagemap[(pmeg << 4) + ((offset >> 11) & 0xf)];

	if (!(pte & PM_VALID) || (write && !(pte & PM_WRITEMASK)) || (user && (pte & PM_SYSMASK)))
	{
		LOG("DVMA %s fault at %08x, page entry %08x\n", write ? "write" : "read", va, pte);
		return false;
	}

	if (!machine().side_effects_disabled())
		pte |= write ? (PM_ACCESSED | PM_MODIFIED) : PM_ACCESSED;

	pa = ((pte & 0x7ffff) << 11) | (offset & 0x7ff);
	switch ((pte >> 26) & 3)
	{
	case 0: space = m_type0space.target(); break;
	case 1: space = m_type1space.target(); break;
	case 2: space = m_type2space.target(); break;
	default: space = m_type3space.target(); break;
	}
	return true;
}

// One 16-bit DVMA cycle at a 24-bit master address; false on an MMU fault.
bool sun3_state::dvma_read(offs_t addr, uint16_t mem_mask, uint16_t &data)
{
	offs_t const va = 0x0f000000 | (addr & 0x00fffffe);
	address_map_bank_device *space;
	offs_t pa;

	if (!dvma_lookup(va, false, space, pa))
		return false;

	unsigned const shift = BIT(va, 1) ? 0 : 16;
	m_dvma_cycle = true;
	data = space->read32(pa, u32(mem_mask) << shift) >> shift;
	m_dvma_cycle = false;
	return true;
}

bool sun3_state::dvma_write(offs_t addr, uint16_t data, uint16_t mem_mask)
{
	offs_t const va = 0x0f000000 | (addr & 0x00fffffe);
	address_map_bank_device *space;
	offs_t pa;

	if (!dvma_lookup(va, true, space, pa))
		return false;

	unsigned const shift = BIT(va, 1) ? 0 : 16;
	m_dvma_cycle = true;
	space->write32(pa, u32(data) << shift, u32(mem_mask) << shift);
	m_dvma_cycle = false;
	return true;
}

uint16_t sun3_state::dvma_r(offs_t offset, uint16_t mem_mask)
{
	uint16_t data;
	if (!dvma_read(offset << 1, mem_mask, data))
	{
		if (!machine().side_effects_disabled())
			m_scsi_berr = true;
		return 0xffff;
	}
	return data;
}

void sun3_state::dvma_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	if (!dvma_write(offset << 1, data, mem_mask))
		m_scsi_berr = true;
}

// The LANCE masters the same top-16 MB DVMA window with 24-bit byte
// addresses.  It sees a fault as a memory error.
uint16_t sun3_state::lance_dma_r(offs_t offset, uint16_t mem_mask)
{
	uint16_t data;
	if (!dvma_read(offset, mem_mask, data))
	{
		logerror("LANCE DVMA read fault at %06x\n", offset);
		m_lance->bus_error();
		return 0xffff;
	}
	return data;
}

void sun3_state::lance_dma_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	if (!dvma_write(offset, data, mem_mask))
	{
		logerror("LANCE DVMA write fault at %06x\n", offset);
		m_lance->bus_error();
	}
}

// The UDC's address-space bits (system/normal, memory/I/O) are not decoded:
// NetBSD sets "memory" in its chain table and Linux does not, and both work.
void sun3_state::udc_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(sun3_state::dvma_r), FUNC(sun3_state::dvma_w));
}

// Where the enable plane is set the overlay shows, black for a set bit as on
// a bwtwo; elsewhere the 8-bit pixel through the colour map.  Inferred: the
// PROM sets the whole enable plane and draws its console only in the
// overlay, without loading the map.
uint32_t sun3_state::cg4a_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	int const W = screen.visible_area().width();
	auto const enable = util::big_endian_cast<u8 const>(m_cg4_enable.target());
	auto const overlay = util::big_endian_cast<u8 const>(m_bwtwo->vram());
	auto const pixels = util::big_endian_cast<u8 const>(m_cg4_pixels.target());

	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
	{
		u32 *pix = &bitmap.pix(y);
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
		{
			int const bit = y * W + x;
			if (BIT(enable[bit >> 3], 7 - (bit & 7)))
				pix[x] = BIT(overlay[bit >> 3], 7 - (bit & 7)) ? 0x000000 : 0xffffff;
			else
			{
				u8 const p = pixels[bit];
				pix[x] = rgb_t(m_cg4a_cmap[p], m_cg4a_cmap[0x100 + p], m_cg4a_cmap[0x200 + p]);
			}
		}
	}
	return 0;
}

// The status byte has FIRSTHALF (0x80) and TOOLATE (0x40) (NetBSD
// cg4reg.h).  SunOS 4.1.1's level 4 handler loads the map only when
// FIRSTHALF is set.  Inferred from the names and the manual's "the map update
// must complete within 600 microseconds (the vertical retrace time)":
// FIRSTHALF in the first half of the vertical blank, TOOLATE outside it.
u8 sun3_state::cg4a_cmap_r(offs_t offset)
{
	if (offset < 0x300)
		return m_cg4a_cmap[offset];
	if (offset > 0x300)
		return 0;

	screen_device &screen = *m_cg4_screen;
	if (!screen.vblank())
		return 0x40;
	int const top = screen.visible_area().max_y + 1;
	int const mid = top + (screen.height() - top) / 2;
	int const v = screen.vpos();
	return (v >= top && v < mid) ? 0x80 : 0x00;
}

void sun3_state::cg4a_cmap_w(offs_t offset, u8 data)
{
	if (offset < 0x300)
		m_cg4a_cmap[offset] = data;
}

/* Input ports */
static INPUT_PORTS_START( sun3 )
	PORT_START("diagsw")
	PORT_CONFNAME(1, 0, "Diagnostic Switch")
	PORT_CONFSETTING(0, "Normal")
	PORT_CONFSETTING(1, "Diagnostic")
INPUT_PORTS_END

// 3/50: the 68881 socket, empty unless one is fitted (501-1207 has it)
static INPUT_PORTS_START( sun3_50 )
	PORT_INCLUDE(sun3)
	PORT_START("fpu")
	PORT_CONFNAME(0x01, 0x00, "68881")
	PORT_CONFSETTING(0x00, "Not fitted")
	PORT_CONFSETTING(0x01, "Fitted")
INPUT_PORTS_END

// the P2-bus machines: the Floating Point Accelerator (501-1105), a board
// in the card cage on the CPU board's private bus
static INPUT_PORTS_START( sun3_p2 )
	PORT_INCLUDE(sun3)
	PORT_START("fpa_cfg")
	PORT_CONFNAME(0x01, 0x00, "FPA")
	PORT_CONFSETTING(0x00, "Not fitted")
	PORT_CONFSETTING(0x01, "Fitted")
INPUT_PORTS_END

// 3/E CPU board (501-8028) J800 5-6 (FEH 800-4006-04, CPU-51)
static INPUT_PORTS_START( sun3_e )
	PORT_INCLUDE(sun3)
	PORT_START("j800")
	PORT_CONFNAME(0x01, 0x01, "J800 5-6 Video Board Interrupt")
	PORT_CONFSETTING(0x00, "Out")
	PORT_CONFSETTING(0x01, "In (enabled)")
INPUT_PORTS_END

// a 0 in the diagnostic register lights the LED
void sun3_state::update_leds()
{
	for (int i = 0; i < 8; i++)
		m_leds[i] = BIT(~m_diag, i);
}

void sun3_state::machine_start()
{
	m_rom_ptr = (uint32_t *)m_rom->base();
	m_ram_ptr = m_ram ? (uint32_t *)m_ram->pointer() : nullptr;
	m_idprom_ptr = (uint8_t *)m_idprom->base();
	m_ram_size = m_ram ? m_ram->size() : 0;

	// the 3/50's frame buffer is main memory at 1 MB
	if (m_bwtwo && !m_bwtwo->vram() && m_ram_ptr)
		m_bwtwo->set_vram(m_ram_ptr + (0x100000 >> 2));
	m_ram_size_words = m_ram_size >> 2;
	std::fill(std::begin(m_parregs), std::end(m_parregs), 0);
	m_scsictrl = 0;
	m_scsi_count = 0;
	m_scsi_pack = 0;
	m_scsi_packed = 0;
	m_sbc_irq = m_udc_irq = false;
	m_sbc_drq = false;
	m_udc_req = false;
	m_scsi_berr = false;
	m_scsi_final = false;
	m_scsi_dack_timer = timer_alloc(FUNC(sun3_state::scsi_final_dack), this);

	save_item(NAME(m_scsictrl));
	save_item(NAME(m_scsi_final));
	save_item(NAME(m_scsi_count));
	save_item(NAME(m_scsi_pack));
	save_item(NAME(m_scsi_packed));
	save_item(NAME(m_sbc_irq));
	save_item(NAME(m_udc_irq));
	save_item(NAME(m_sbc_drq));
	save_item(NAME(m_udc_req));
	save_item(NAME(m_scsi_berr));

	m_rtc_irq = m_clk5 = m_clk7 = m_parity_irq = false;
	m_vint = false;
	std::fill(std::begin(m_cg4a_cmap), std::end(m_cg4a_cmap), 0);
	save_item(NAME(m_cg4a_cmap));
	save_item(NAME(m_rtc_irq));
	save_item(NAME(m_clk5));
	save_item(NAME(m_clk7));
	save_item(NAME(m_parity_irq));
	save_item(NAME(m_scc_irq));
	save_item(NAME(m_lance_irq));
	save_item(NAME(m_ie_ctrl));
	save_item(NAME(m_ie_int));
	save_item(NAME(m_ie_err));

	m_scc_irq[0] = m_scc_irq[1] = false;
	m_lance_irq = false;
	m_ie_ctrl = 0;
	m_ie_int = m_ie_err = false;
	m_fault_va = 0;
	m_fault_write = false;
	save_item(NAME(m_fault_va));
	save_item(NAME(m_fault_write));
	save_item(NAME(m_bInBusErr));

	// the MMU and system registers: without them a saved state restores
	// with an empty segment map
	save_item(NAME(m_enable));
	save_item(NAME(m_diag));
	save_item(NAME(m_dvma_enable));
	save_item(NAME(m_irqctrl));
	save_item(NAME(m_vint));
	save_item(NAME(m_buserr));
	save_item(NAME(m_context));
	save_item(NAME(m_segmap));
	save_item(NAME(m_pagemap));
	save_item(NAME(m_parregs));
	save_item(NAME(m_watchdog));
	std::fill(std::begin(m_bcopy), std::end(m_bcopy), 0);
	save_item(NAME(m_bcopy));
	save_item(NAME(m_onboard_irq));
	save_item(NAME(m_vme_irq));

	// the VME slave: system DVMA answers A24 and A32 0-FFFFF, user DVMA
	// A32 with A31 set (see vme_slave)
	if (m_vme)
	{
		auto const sdvma_r = [this](offs_t offset, u32 mem_mask) -> u32
		{
			u32 data = 0;
			vme_slave(0x0ff00000 | (offset << 2), -1, false, false, data, mem_mask);
			return data;
		};
		auto const sdvma_w = [this](offs_t offset, u32 data, u32 mem_mask)
		{
			vme_slave(0x0ff00000 | (offset << 2), -1, false, true, data, mem_mask);
		};
		auto const udvma_r = [this](offs_t offset, u32 mem_mask) -> u32
		{
			u32 data = 0;
			vme_slave((offset << 2) & 0x0fffffff, BIT(offset, 26, 3), true, false, data, mem_mask);
			return data;
		};
		auto const udvma_w = [this](offs_t offset, u32 data, u32 mem_mask)
		{
			vme_slave((offset << 2) & 0x0fffffff, BIT(offset, 26, 3), true, true, data, mem_mask);
		};
		for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3b, vme::AM_3d, vme::AM_3e, vme::AM_3f,
				vme::AM_09, vme::AM_0a, vme::AM_0b, vme::AM_0d, vme::AM_0e, vme::AM_0f })
		{
			address_space &space = m_vme->space(am);
			space.install_readwrite_handler(0x0, 0xfffff, read32s_delegate(*this, sdvma_r, "sdvma_r"), write32s_delegate(*this, sdvma_w, "sdvma_w"));
			if (space.addr_width() == 32)
				space.install_readwrite_handler(0x80000000, 0xffffffff, read32s_delegate(*this, udvma_r, "udvma_r"), write32s_delegate(*this, udvma_w, "udvma_w"));
		}
	}

}

void sun3_state::machine_reset()
{
	m_maincpu->set_emmu_enable(true);
	if (m_fpu)
		m_maincpu->set_fpu_enable(BIT(m_fpu->read(), 0));
	m_fpa_fitted = m_fpa_cfg && BIT(m_fpa_cfg->read(), 0);

	m_enable = 0;
	m_buserr = m_watchdog ? BE_WATCHDOG : 0;
	m_watchdog = false;
	m_diag = 0; // lights all the LEDs (Sun-3 Architecture Manual 4.11)
	update_leds();
	m_dvma_enable = 0;
	m_irqctrl = 0;
	m_clk5 = m_clk7 = m_parity_irq = false;
	m_bInBusErr = false;
	if (m_edlc.found())
		ie_ctrl_w(0);

	if (m_sbc)
		scsictrl_w(0);

	idprom_mac();
}

// The PROM and the OS take the Ethernet address from the IDPROM (bytes 2-7,
// with byte 15 the XOR checksum of bytes 0-14) and load it into the
// Ethernet chip.  A "mac" in the machine's network configuration replaces
// the IDPROM's, so several emulated machines can share a network with the
// stock IDPROM dump.  The configuration is loaded before the first reset;
// with none, the interface's address is still all zeros and the IDPROM is
// left alone.  Once the chip has been set up, its address is the IDPROM's,
// and that is what is saved back to the configuration.
void sun3_state::idprom_mac()
{
	device_network_interface *nic = nullptr;
	if (m_edlc.found())
		nic = m_edlc.target();
	else if (m_lance.found())
		nic = m_lance.target();
	if (!nic)
		return;

	auto const &mac = nic->get_mac();
	if (std::all_of(mac.begin(), mac.end(), [] (u8 b) { return b == 0; }))
		return;

	std::copy(mac.begin(), mac.end(), &m_idprom_ptr[2]);
	u8 sum = 0;
	for (int i = 0; i < 15; i++)
		sum ^= m_idprom_ptr[i];
	m_idprom_ptr[15] = sum;
}

// 5380, UDC and their DMA path (see scsictrl_r)
void sun3_state::onboard_scsi(machine_config &config)
{
	auto &scsi(NSCSI_BUS(config, "scsibus"));
	NSCSI_CONNECTOR(config, "scsibus:0", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:1", sun_scsi_devices, "harddisk");
	NSCSI_CONNECTOR(config, "scsibus:2", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:3", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:4", sun_scsi_devices, "tape");
	NSCSI_CONNECTOR(config, "scsibus:5", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:6", sun_scsi_devices, "cdrom");

	NCR5380(config, m_sbc);
	scsi.set_external_device(7, m_sbc);
	m_sbc->irq_handler().set(FUNC(sun3_state::sbc_irq_w));
	m_sbc->drq_handler().set(FUNC(sun3_state::sbc_drq_w));

	AM9516(config, m_udc, 16_MHz_XTAL / 2);
	for (unsigned space : { am9516_device::SYSTEM_IO, am9516_device::SYSTEM_MEM, am9516_device::NORMAL_IO, am9516_device::NORMAL_MEM })
		m_udc->set_addrmap(space, &sun3_state::udc_map);
	m_udc->out_int().set(FUNC(sun3_state::udc_int_w)).invert();
	m_udc->flyby_word_r<0>().set(FUNC(sun3_state::udc_flyby_r));
	m_udc->flyby_word_w<0>().set(FUNC(sun3_state::udc_flyby_w));
}

// The Sun 3004 CPU board ("Carrera") of the 3/75, 3/140, 3/150, 3/160 and
// 3/180, in a cardcage with the given number of slots besides the CPU's.
// The CPU's own slot is not modelled as a slot, so the one called slot 1
// here stands for the cardcage's last slot and holds the SCSI board;
// slots 2 and up keep Sun's numbers.  memslots lists the slots that take
// memory boards, in the order they are filled.
void sun3_state::sun3_3004(machine_config &config, unsigned slots, char const *memslots, char const *scsi)
{
	sun3_base(config);
	m_scc_vectored = true;
	fpa(config);
	vme(config, slots, scsi, memslots);
	ie(config);
	// 501-1163 and 501-1074 have 2 MB on the CPU board, the others 4 MB
	m_ram->set_extra_options("2M");
}

// 3/75: a two-slot box (backplane 501-1093), so one expansion slot, for
// one memory board, 8 MB in all.  The SCSI board is the Sun-2 one ("sc",
// 501-1045), riding on the memory board (501-1111 2 MB, 501-1122 4 MB, or
// 501-1121 with none: 501-1172 with the SCSI board); the Sun-3 SCSI board
// is not supported in it (813-2004-12 p. 27; Sun-3 Configuration Guide,
// Oct 86, table 2-1).  Slot 1 here is that piggy-back position.  The
// 501-1111 and 501-1122 are modelled by the 2 and 4 MB boards of the
// larger boxes set as a first expansion board: the Field Engineer
// Handbook gives one switch table for 501-1111/1121/1122/1131/1132
// (800-4006-04, MEM-10/11).
void sun3_state::sun3_75(machine_config &config)
{
	sun3_3004(config, 2, "2", "sun_sc");
}

// 3/140: the three-slot enclosure of the 3/110 (backplane 501-1127), so two
// expansion slots: memory boards in slot 2, then 3, and SCSI in slot 3, or
// else 2 (Cardcage Slot Assignments, 813-2004-12, table 2-3).  So 4 MB on
// the CPU and one memory board with SCSI, two boards without.
void sun3_state::sun3_140(machine_config &config)
{
	sun3_3004(config, 2, "21");
}

// 3/150: six-slot deskside (backplane 501-1128), up to three 4 MB boards in
// slots 2 to 4, 16 MB in all (813-2004-12 table 2-4; Hardware Configuration
// Guide, Nov 89, table 3-8)
void sun3_state::sun3_150(machine_config &config)
{
	sun3_3004(config, 5, "234");
}

// 3/160 and 3/180: the twelve-slot backplane 501-1117, deskside or rack,
// up to three memory boards, 16 MB.  Memory slots 2, 3, 4 as in the Sun-3
// Configuration Guide (Oct 86, tables 2-3 and 2-4) and 813-2004-12's 3/180
// tables; 813-2004-12 table 2-5 has 5, 4, 3 for the 3/160 instead.
void sun3_state::sun3_160(machine_config &config)
{
	sun3_3004(config, 11, "234");
}

// The 3/110 is a desktop box for three boards: the CPU and two VME
// expansion slots ("A desktop package that will hold up to three
// Eurocard-format (triple-height VME) boards ... up to two expansion
// slots"), with 4 MB on the CPU board, "expandable from 4 to 12 megabytes"
// (Sun-3 Configuration Guide, Oct 86).
void sun3_state::sun3_110(machine_config &config)
{
	sun3_base(config);
	m_scc_vectored = true;
	fpa(config);
	// The SCSI controller takes an expansion slot of its own, so a 3/110
	// with SCSI has room for one memory board, 8 MB in all; 12 MB needs
	// both slots (Cardcage Slot Assignments, 813-2004-12, table 2-2: first
	// memory board in slot 2, second in slot 3, SCSI in slot 3 or else 2).
	// The CPU's own slot 1 is not modelled as a slot, so the SCSI board
	// sits in the one called slot 1 here.
	vme(config, 2, "sun_si", "21");
	ie(config);

	// the on-board cg4 Type A: a 1152x900 display (the PROM's only size)
	// with the bwtwo's memory as its overlay, the console
	SUN_BWTWO(config.replace(), m_bwtwo, 0, 0);
	SCREEN(config, m_cg4_screen);
	m_cg4_screen->set_screen_update(FUNC(sun3_state::cg4a_update));
	m_cg4_screen->set_size(1600, 1280);
	m_cg4_screen->set_visarea(0, 1152 - 1, 0, 900 - 1);
	m_cg4_screen->set_physical_aspect(1152, 900);
	m_cg4_screen->set_refresh_hz(66);
	m_cg4_screen->screen_vblank().set(FUNC(sun3_state::pbus_vint_w));
	subdevice<address_map_bank_device>("type0")->set_map(&sun3_state::vmetype0space_110_map);
	subdevice<address_map_bank_device>("type1")->set_map(&sun3_state::vmetype1space_110_map);
}

// VME cards, and in the slots the memory bus reaches the memory boards too:
// 2 and 4 MB boards for the 3/1xx CPU, ECC boards for the 3/2xx
static void sun3_vme_mem_cards(device_slot_interface &device)
{
	vme_cards(device);
	device.option_add("mem2", VME_SUN3_MEM2);
	device.option_add("mem4", VME_SUN3_MEM4);
}

static void sun3_vme_ecc_cards(device_slot_interface &device)
{
	vme_cards(device);
	device.option_add("mem8", VME_SUN3_ECC8);
	device.option_add("mem16", VME_SUN3_ECC16);
	device.option_add("mem32", VME_SUN3_ECC32);
}

// Where each memory board answers follows from its place in the card cage:
// the 2 and 4 MB boards' switches as the first, second or third expansion
// board (Sun-3 Customer Maintenance Training, Sep 88, 3-22; the third is
// read off the same switch table), the ECC boards' board number jumper.
// The switches and the jumper can still be moved in the machine
// configuration.
static DEVICE_INPUT_DEFAULTS_START(mem2_second)
	DEVICE_INPUT_DEFAULTS("U3118", 0xff, 0x08)
	DEVICE_INPUT_DEFAULTS("U3119", 0xff, 0x08)
DEVICE_INPUT_DEFAULTS_END

static DEVICE_INPUT_DEFAULTS_START(mem2_third)
	DEVICE_INPUT_DEFAULTS("U3118", 0xff, 0x10)
	DEVICE_INPUT_DEFAULTS("U3119", 0xff, 0x10)
DEVICE_INPUT_DEFAULTS_END

static DEVICE_INPUT_DEFAULTS_START(mem4_second)
	DEVICE_INPUT_DEFAULTS("U3118", 0xff, 0x10)
	DEVICE_INPUT_DEFAULTS("U3119", 0xff, 0x20)
DEVICE_INPUT_DEFAULTS_END

static DEVICE_INPUT_DEFAULTS_START(mem4_third)
	DEVICE_INPUT_DEFAULTS("U3118", 0xff, 0x40)
	DEVICE_INPUT_DEFAULTS("U3119", 0xff, 0x80)
DEVICE_INPUT_DEFAULTS_END

// The VMEbus, its slots and the CPU board as system controller.  Slot
// counts are the backplanes' less the CPU's slot (6 on the 3/150, 2 on the
// 3/110).  J300 sets which
// VME levels reach the CPU; all seven are taken as jumpered (verify).  The
// 3/1xx and 3/2xx come with the SCSI-3 VME board in the first slot (on the
// real backplane it has a fixed slot, 7 on the 12-slot); the 3/E has its own
// SCSI/Ethernet board instead.
void sun3_state::vme(machine_config &config, unsigned slots, char const *slot1, char const *memslots, bool ecc)
{
	VME(config, m_vme);
	m_vme->berr().set([this] (int state) { if (!state && m_vme_cycle) m_vme_berr = true; });
	m_vme->bto().set([this] (int state) { if (!state && m_vme_cycle) m_vme_bto = true; });
	m_vme->irq<1>().set(FUNC(sun3_state::vme_irq_w<1>));
	m_vme->irq<2>().set(FUNC(sun3_state::vme_irq_w<2>));
	m_vme->irq<3>().set(FUNC(sun3_state::vme_irq_w<3>));
	m_vme->irq<4>().set(FUNC(sun3_state::vme_irq_w<4>));
	m_vme->irq<5>().set(FUNC(sun3_state::vme_irq_w<5>));
	m_vme->irq<6>().set(FUNC(sun3_state::vme_irq_w<6>));
	m_vme->irq<7>().set(FUNC(sun3_state::vme_irq_w<7>));
	for (unsigned i = 1; i <= slots; i++)
	{
		// memslots lists the memory slots in the order they are filled
		char const *const found = strchr(memslots, '0' + i);
		bool const mem = found != nullptr;
		vme_slot_device &slot(VME_SLOT(config, util::string_format("vme:slot%u", i).c_str(), !mem ? vme_cards : ecc ? sun3_vme_ecc_cards : sun3_vme_mem_cards, (i == 1) ? slot1 : nullptr, false));
		if (!mem)
			continue;

		// a memory board is on the CPU board's memory bus, not on VME
		for (char const *const board : { "mem2", "mem4", "mem8", "mem16", "mem32" })
		{
			if (!slot.option(board))
				continue;
			slot.set_option_machine_config(board,
					[this] (device_t *device)
					{
						vme_sun3_mem_device_base &mem(downcast<vme_sun3_mem_device_base &>(*device));
						mem.set_memory_space(":type0", AS_PROGRAM);
						mem.buserr().set([this] (int state) { if (state) bus_error(BE_TIMEOUT); });
						if (vme_sun3_ecc_mem_device_base *const eccmem = dynamic_cast<vme_sun3_ecc_mem_device_base *>(device))
							eccmem->set_device_space(":type1", AS_PROGRAM);
					});
		}

		static input_device_default const *const mem2_place[] = { nullptr, DEVICE_INPUT_DEFAULTS_NAME(mem2_second), DEVICE_INPUT_DEFAULTS_NAME(mem2_third) };
		static input_device_default const *const mem4_place[] = { nullptr, DEVICE_INPUT_DEFAULTS_NAME(mem4_second), DEVICE_INPUT_DEFAULTS_NAME(mem4_third) };
		unsigned const place = found - memslots;
		if (!place)
			continue;
		if (ecc)
		{
			vme_sun3_ecc_mem_device_base::set_board_number(slot, place);
		}
		else
		{
			slot.set_option_device_input_defaults("mem2", mem2_place[place]);
			slot.set_option_device_input_defaults("mem4", mem4_place[place]);
		}
	}

	m_maincpu->set_addrmap(m68000_base_device::AS_CPU_SPACE, &sun3_state::cpu_space_map);
	subdevice<address_map_bank_device>("type2")->set_map(&sun3_state::vmetype2space_vme_map);
	subdevice<address_map_bank_device>("type3")->set_map(&sun3_state::vmetype3space_vme_map);
}

// what the 3/60 shares with the VME boards
void sun3_state::sun3_base(machine_config &config)
{
	/* basic machine hardware */
	// the 68881 is standard on the 3/100 series ("16.67 MHz MC68881 floating
	// point coprocessor", Sun-3 Configuration Guide, Oct 86, 1.6)
	M68020FPU(config, m_maincpu, 16670000);
	m_maincpu->reset_cb().set(FUNC(sun3_state::cpu_reset_w));
	m_maincpu->halt_cb().set(FUNC(sun3_state::cpu_halt_w));
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3_state::sun3_mem);

	SUN_BWTWO(config, m_bwtwo, 1152, 900);
	config.set_default_layout(layout_sunleds);

	// 4 MB on the CPU board; the 3/1xx add memory boards in VME slots
	RAM(config, m_ram).set_default_size("4M").set_default_value(0x00);

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0);

	// MMU Type 0 device space
	ADDRESS_MAP_BANK(config, "type0").set_map(&sun3_state::vmetype0space_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	// MMU Type 1 device space
	ADDRESS_MAP_BANK(config, "type1").set_map(&sun3_state::vmetype1space_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	// MMU Type 2 device space
	ADDRESS_MAP_BANK(config, "type2").set_map(&sun3_state::vmetype2space_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	// MMU Type 3 device space
	ADDRESS_MAP_BANK(config, "type3").set_map(&sun3_state::vmetype3space_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	ICM7170(config, m_rtc, 32.768_kHz_XTAL);
	m_rtc->set_epoch(1968);   // Sun counts the year register from 1968
	m_rtc->irq().set(FUNC(sun3_state::rtc_irq_w));

	SCC8530(config, m_scc1, 4.9152_MHz_XTAL);
	m_scc1->out_int_callback().set(FUNC(sun3_state::scc_irq_w<0>));
	m_scc1->out_txda_callback().set(KEYBOARD_TAG, FUNC(sun_keyboard_port_device::write_txd));
	m_scc1->out_txdb_callback().set(MOUSE_TAG, FUNC(sun_mouse_port_device::write_txd));

	SUNKBD_PORT(config, KEYBOARD_TAG, default_sun_keyboard_devices, "type3hle").rxd_handler().set(m_scc1, FUNC(z80scc_device::rxa_w));

	SUNMOUSE_PORT(config, MOUSE_TAG, default_sun_mouse_devices, "hle1200").rxd_handler().set(m_scc1, FUNC(z80scc_device::rxb_w));

	SCC8530(config, m_scc2, 4.9152_MHz_XTAL);
	m_scc2->out_int_callback().set(FUNC(sun3_state::scc_irq_w<1>));
	m_scc2->out_txda_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_txd));
	m_scc2->out_txdb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_txd));
	m_scc2->out_rtsa_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_rts));
	m_scc2->out_dtra_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_dtr));
	m_scc2->out_rtsb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_rts));
	m_scc2->out_dtrb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_dtr));

	rs232_port_device &rs232a(RS232_PORT(config, RS232A_TAG, default_rs232_devices, nullptr));
	rs232a.rxd_handler().set(m_scc2, FUNC(z80scc_device::rxa_w));
	rs232a.dcd_handler().set(m_scc2, FUNC(z80scc_device::dcda_w));
	rs232a.cts_handler().set(m_scc2, FUNC(z80scc_device::ctsa_w));

	rs232_port_device &rs232b(RS232_PORT(config, RS232B_TAG, default_rs232_devices, nullptr));
	rs232b.rxd_handler().set(m_scc2, FUNC(z80scc_device::rxb_w));
	rs232b.dcd_handler().set(m_scc2, FUNC(z80scc_device::dcdb_w));
	rs232b.cts_handler().set(m_scc2, FUNC(z80scc_device::ctsb_w));

}

// Sun 3/60
void sun3_state::sun3_60(machine_config &config)
{
	sun3_base(config);
	// the 68881 is standard on every 3/60 (501-1205/1322/1334/1345)
	M68020FPU(config.replace(), m_maincpu, 20000000);
	m_maincpu->reset_cb().set(FUNC(sun3_state::cpu_reset_w));
	m_maincpu->halt_cb().set(FUNC(sun3_state::cpu_halt_w));
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3_state::sun3_mem);

	SUN_BWTWO(config.replace(), m_bwtwo, 1600, 1280).set_resolution_jumper(true);

	onboard_scsi(config);
	subdevice<address_map_bank_device>("type1")->set_map(&sun3_state::vmetype1space_scsi_map);
	lance(config);

	// SIMMs in 4 MB steps to 24 MB (Sun-3 Hardware Configuration Guide,
	// Nov 89, table 1-1: upgrade options 104C to 120C)
	m_ram->set_extra_options("8M,12M,16M,20M,24M");

	// the P4 connector: empty, or the color frame buffer
	sun3e_pbus_slot_device &p4(SUN3E_PBUS_SLOT(config, "p4", 0, "type0", AS_PROGRAM, sun3_p4_cards, nullptr));
	p4.buserr().set([this] (int state) { if (state) bus_error(BE_TIMEOUT); });
	p4.vint().set(FUNC(sun3_state::pbus_vint_w));
}

void sun3_state::lance(machine_config &config)
{
	AM79C90(config, m_lance, 10'000'000); // clock is a guess
	m_lance->intr_out().set(FUNC(sun3_state::lance_irq_w));
	m_lance->dma_in().set(FUNC(sun3_state::lance_dma_r));
	m_lance->dma_out().set(FUNC(sun3_state::lance_dma_w));
}

// The CPU board decodes FPA accesses: the P2-bus machines, for which the
// Sun-3 Configuration Guide (Oct 86, ch. 1) lists the FPA option (the
// 3/110, 3/160, 3/180, 3/2xx; the 3/75, 3/140 and 3/150 share the 3/160's
// CPU board [inf]).  Whether a board is fitted is the "FPA" setting.
void sun3_state::fpa(machine_config &config)
{
	m_fpa_decode = true;
	SUN3_FPA(config, m_fpa);
}

// the 82586 runs at 8 MHz (2060 Hardware Reference p28; as the Sun-2's)
void sun3_state::ie(machine_config &config)
{
	I82586(config, m_edlc, 16_MHz_XTAL / 2);
	m_edlc->set_addrmap(0, &sun3_state::ie_map);
	m_edlc->out_irq_cb().set(FUNC(sun3_state::ie_irq_w));
	subdevice<address_map_bank_device>("type1")->set_map(&sun3_state::vmetype1space_ie_map);
}

// Sun 3/E
void sun3_state::sun3_e(machine_config &config)
{
	sun3_base(config);

	// the 68881 is standard on the 3/E CPU ("MC68881 20-MHz Floating-point
	// coprocessor", 3E120, Sun price list Dec 1988)
	M68020FPU(config.replace(), m_maincpu, 20000000);
	m_maincpu->reset_cb().set(FUNC(sun3_state::cpu_reset_w));
	m_maincpu->halt_cb().set(FUNC(sun3_state::cpu_halt_w));
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3_state::sun3_mem);

	// 4 MB on the CPU board and no video: more memory and the frame buffer
	// are boards on the private bus
	m_ram->set_extra_options(nullptr);
	config.device_remove("bwtwo");
	subdevice<address_map_bank_device>("type0")->set_map(&sun3_state::vmetype0space_3e_map);
	for (unsigned i = 1; i <= 4; i++)
	{
		sun3e_pbus_slot_device &slot(SUN3E_PBUS_SLOT(config, util::string_format("pbus%u", i).c_str(), 0, "type0", AS_PROGRAM, sun3e_pbus_cards, (i == 1) ? "bwtwo" : nullptr));
		slot.buserr().set([this] (int state) { if (state) bus_error(BE_TIMEOUT); });
		slot.vint().set(FUNC(sun3_state::pbus_vint_w));
	}

	// disk and network are on the SCSI/Ethernet board, slot 1
	vme(config, 5, "sun_se");
}

// 3/260 and 3/280 (the Sun 3200 board)
void sun3_state::sun3_260(machine_config &config)
{
	sun3_base(config);
	m_scc_vectored = true;
	fpa(config);
	// the 68881 is standard on the Sun 3200 CPU (501-1100, 501-1206): FEH Vol 1
	// CPU-42 gives both an FPP clock jumper (J200, 20 or 25 MHz)
	M68020FPU(config.replace(), m_maincpu, 25000000);
	m_maincpu->reset_cb().set(FUNC(sun3_state::cpu_reset_w));
	m_maincpu->halt_cb().set(FUNC(sun3_state::cpu_halt_w));
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3_state::sun3_mem);
	// The CPU board has no main memory: it is all on ECC boards, the first
	// in slot 6 and further ones in slots 2, 3 and 4 (813-2018-05, 501-1102
	// Memory Board Configuration Procedures).  The machine was sold with
	// one 8 MB board (Sun-3/260 Installation Manual, 800-1528-05).
	vme(config, 11, "sun_si", "6234", true);
	subdevice<vme_slot_device>("vme:slot6")->set_default_option("mem8");
	config.device_remove(RAM_TAG);
	ie(config);

	SUN_BWTWO(config.replace(), m_bwtwo, 1600, 1280);
	subdevice<nvram_device>("nvram")->set_custom_handler(FUNC(sun3_state::eeprom_3200_init));
}

// A blank 3/260 EEPROM selects a 1152 x 900 screen, which the 1600 x 1280
// frame buffer on the 3200 board then shows sheared.  Start it with the
// factory screen settings for the 3/260 and 3/280 from the PROM User's
// Manual (800-1736-10, table 10-1): screen size 0x13 (1600 x 1280, "Hi
// Res - Sun-3/200 Series") and the high resolution console's 80 columns
// and 34 rows.  The EEPROM is a 32-bit big-endian share, so its bytes are
// addressed through BYTE4_XOR_BE.
void sun3_state::eeprom_3200_init(nvram_device &nvram, void *data, size_t size)
{
	u8 *const eeprom = reinterpret_cast<u8 *>(data);
	std::fill_n(eeprom, size, 0);
	eeprom[BYTE4_XOR_BE(0x016)] = 0x13;     // monitor screen size
	eeprom[BYTE4_XOR_BE(0x050)] = 0x50;     // high res columns
	eeprom[BYTE4_XOR_BE(0x051)] = 0x22;     // high res rows
}

void sun3_state::sun3_50(machine_config &config)
{
	/* basic machine hardware */
	// the 68881 is a socket on 501-1075/1133/1162 and installed on 501-1207:
	// the "68881" setting says whether it is fitted
	M68020FPU(config, m_maincpu, 15700000);
	m_maincpu->reset_cb().set(FUNC(sun3_state::cpu_reset_w));
	m_maincpu->halt_cb().set(FUNC(sun3_state::cpu_halt_w));
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3_state::sun3_mem);

	lance(config);

	// the frame buffer is main memory at 1 MB (machine_start)
	SUN_BWTWO(config, m_bwtwo, 1152, 900);
	config.set_default_layout(layout_sunleds);

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0);

	ICM7170(config, m_rtc, 32.768_kHz_XTAL);
	m_rtc->set_epoch(1968);   // Sun counts the year register from 1968
	m_rtc->irq().set(FUNC(sun3_state::rtc_irq_w));

	RAM(config, m_ram).set_default_size("4M").set_default_value(0x00);

	// MMU Type 0 device space
	ADDRESS_MAP_BANK(config, "type0").set_map(&sun3_state::vmetype0space_novram_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	// MMU Type 1 device space
	ADDRESS_MAP_BANK(config, "type1").set_map(&sun3_state::vmetype1space_scsi_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	// MMU Type 2 device space
	ADDRESS_MAP_BANK(config, "type2").set_map(&sun3_state::vmetype2space_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	// MMU Type 3 device space
	ADDRESS_MAP_BANK(config, "type3").set_map(&sun3_state::vmetype3space_map).set_options(ENDIANNESS_BIG, 32, 32, 0x80000000);

	SCC8530(config, m_scc1, 4.9152_MHz_XTAL);
	m_scc1->out_int_callback().set(FUNC(sun3_state::scc_irq_w<0>));
	m_scc1->out_txda_callback().set(KEYBOARD_TAG, FUNC(sun_keyboard_port_device::write_txd));
	m_scc1->out_txdb_callback().set(MOUSE_TAG, FUNC(sun_mouse_port_device::write_txd));

	SUNKBD_PORT(config, KEYBOARD_TAG, default_sun_keyboard_devices, "type3hle").rxd_handler().set(m_scc1, FUNC(z80scc_device::rxa_w));

	SUNMOUSE_PORT(config, MOUSE_TAG, default_sun_mouse_devices, "hle1200").rxd_handler().set(m_scc1, FUNC(z80scc_device::rxb_w));

	SCC8530(config, m_scc2, 4.9152_MHz_XTAL);
	m_scc2->out_int_callback().set(FUNC(sun3_state::scc_irq_w<1>));
	m_scc2->out_txda_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_txd));
	m_scc2->out_txdb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_txd));
	m_scc2->out_rtsa_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_rts));
	m_scc2->out_dtra_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_dtr));
	m_scc2->out_rtsb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_rts));
	m_scc2->out_dtrb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_dtr));

	rs232_port_device &rs232a(RS232_PORT(config, RS232A_TAG, default_rs232_devices, nullptr));
	rs232a.rxd_handler().set(m_scc2, FUNC(z80scc_device::rxa_w));
	rs232a.dcd_handler().set(m_scc2, FUNC(z80scc_device::dcda_w));
	rs232a.cts_handler().set(m_scc2, FUNC(z80scc_device::ctsa_w));

	rs232_port_device &rs232b(RS232_PORT(config, RS232B_TAG, default_rs232_devices, nullptr));
	rs232b.rxd_handler().set(m_scc2, FUNC(z80scc_device::rxb_w));
	rs232b.dcd_handler().set(m_scc2, FUNC(z80scc_device::dcdb_w));
	rs232b.cts_handler().set(m_scc2, FUNC(z80scc_device::ctsb_w));

	onboard_scsi(config);
}

/* ROM definition */

ROM_START( sun3_50 )
	ROM_REGION32_BE( 0x10000, "user1", ROMREGION_ERASEFF )
/*
Sun 3/50 V1.2 Bootprom
Sun 3/50 V1.4 Bootprom
Sun 3/50 V1.6 Bootprom
Sun 3/50 V1.8 Bootprom (Req. to load SunOS QIC-24 1/4" tapes)
Sun 3/50 V2.0 Bootprom
Sun 3/50 V2.1 Bootprom
Sun 3/50 V2.3 Bootprom
Sun 3/50 V2.5 Bootprom (Req. to load SunOS QIC-24 1/4" tapes from a Sun-2 Shoebox)
Sun 3/50 V2.6 Bootprom
Sun 3/50 V2.7 Bootprom
Sun 3/50 V2.8 Bootprom
*/
	ROM_SYSTEM_BIOS(0, "rev28", "Rev 2.8")
	ROMX_LOAD( "sun3_50_v2.8", 0x0000, 0x10000, CRC(1ca6b0e8) SHA1(5773ac1c46399501d29d1758aa342862b03ec472), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rev27", "Rev 2.7")
	ROMX_LOAD( "sun3_50_v2.7", 0x0000, 0x10000, CRC(7c4a9e20) SHA1(6dcd4883a170538050fd0e1f151fae413ec9ea52), ROM_BIOS(1))
	ROM_SYSTEM_BIOS(2, "rev26", "Rev 2.6")
	ROMX_LOAD( "sun3_50_v2.6", 0x0000, 0x10000, CRC(08abbb3b) SHA1(6bfb8d5c97d801cd7bb7d564de0e68a48fb807c4), ROM_BIOS(2))
	ROM_SYSTEM_BIOS(3, "rev23", "Rev 2.3")
	ROMX_LOAD( "sun3_50_v2.3", 0x0000, 0x10000, CRC(163500b3) SHA1(437c8d539e12d442ca6877566dbbe165d577fcab), ROM_BIOS(3))
	ROM_SYSTEM_BIOS(4, "rev16", "Rev 1.6")
	ROMX_LOAD( "sun3_50_v1.6", 0x0000, 0x10000, CRC(8be20826) SHA1(2a4d73fcb7fe0f0c83eb0f4c91d957b7bf88b7ed), ROM_BIOS(4))

	ROM_REGION( 0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD( "sun3-50-idprom.bin", 0x000000, 0x000020, CRC(80610dbe) SHA1(0f37e31ed209b8905c5dc7c2663fa01a9b9baaba) )
ROM_END

ROM_START( sun3_60 )
	ROM_REGION32_BE( 0x10000, "user1", ROMREGION_ERASEFF )
/*
Sun 3/60 V1.0 Bootprom
Sun 3/60 V1.3 Bootprom
Sun 3/60 V1.5 Bootprom
Sun 3/60 V1.6 Bootprom (Req. to load SunOS QIC-24 1/4" tapes
Sun 3/60 V1.9 Bootprom
Sun 3/60 V2.8.3 Bootprom
Sun 3/60 V3.0.1 Bootprom
*/
	ROM_SYSTEM_BIOS(0, "rev301", "Rev 3.0.1")
	ROMX_LOAD( "sun_3.60v3.0.1", 0x0000, 0x10000, CRC(e55dc1d8) SHA1(6e48414ce2139282e69f57612b20f7d5c475e74c), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rev283", "Rev 2.8.3")
	ROMX_LOAD( "sun_3.60v2.8.3", 0x0000, 0x10000, CRC(de4ec54d) SHA1(e621a9c1a2a7df4975b12fa3a0d7f106383736ef), ROM_BIOS(1))
	ROM_SYSTEM_BIOS(2, "rev19", "Rev 1.9")
	ROMX_LOAD( "sun_3.60v1.9",   0x0000, 0x10000, CRC(32b6d3a9) SHA1(307756ba5698611d51059881057f8086956ce895), ROM_BIOS(2))

	ROM_REGION( 0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD( "sun3-60-idprom.bin", 0x000000, 0x000020, CRC(117e766a) SHA1(f01547be0156bd4e06bbdee4c342d1b38c7646ae) )
ROM_END

ROM_START( sun3_110 )
	ROM_REGION32_BE( 0x10000, "user1", ROMREGION_ERASEFF )
/*
Sun 3/110 V1.8 Bootprom
Sun 3/110 V2.1 Bootprom
Sun 3/110 V2.3 Bootprom
Sun 3/110 V2.6 Bootprom
Sun 3/110 V2.7 Bootprom
Sun 3/110 V2.8 Bootprom
Sun 3/110 V3.0 Bootprom
*/
	ROM_SYSTEM_BIOS(0, "rev30", "Rev 3.0")
	ROMX_LOAD( "sun3_110_v3.0", 0x0000, 0x10000, CRC(a193b26b) SHA1(0f54212ee3a5709f70e921069cca1ddb8c143b1b), ROM_BIOS(0))

	ROM_REGION( 0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD( "sun3-110-idprom.bin", 0x000000, 0x000020, CRC(d6cd934a) SHA1(b0913708fe733250ef5c1289c10146dcef6d1a67) )
ROM_END

ROM_START( sun3_150 )
	ROM_REGION32_BE( 0x10000, "user1", ROMREGION_ERASEFF )
/*
Sun 3/1[4,5,6,8]0 V1.3 Bootprom
Sun 3/1[4,5,6,8]0 V1.4 Bootprom
Sun 3/1[4,5,6,8]0 V1.5 Bootprom
Sun 3/1[4,5,6,8]0 V1.8 Bootprom (Req. to load SunOS QIC-24 1/4" tapes)
Sun 3/1[4,5,6,8]0 V2.1 Bootprom
Sun 3/1[4,5,6,8]0 V2.1 Bootprom with Capricot Rimfire 3200/3400 support (b rf(0,0,0) works)
Sun 3/1[4,5,6,8]0 V2.3 Bootprom
Sun 3/1[4,5,6,8]0 V2.6 Bootprom (Req. to load SunOS QIC-24 1/4" tapes from a Sun-2 Shoebox and for Xylogics 7053)
Sun 3/1[4,5,6,8]0 V2.7 Bootprom
Sun 3/1[4,5,6,8]0 V2.8 Bootprom
Sun 3/1[4,5,6,8]0 V2.8.4 Bootprom
Sun 3/1[4,5,6,8]0 V3.0 Bootprom
*/
	ROM_SYSTEM_BIOS(0, "rev30", "Rev 3.0")
	ROMX_LOAD( "sun3_160_v3.0",   0x0000, 0x10000, CRC(fee6e4d6) SHA1(440d532e1848298dba0f043de710bb0b001fb675), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rev284", "Rev 2.8.4")
	ROMX_LOAD( "sun3_160_v2.8.4", 0x0000, 0x10000, CRC(3befd013) SHA1(f642bb42200b794e6e32e2fe6c87d5c269c8656d), ROM_BIOS(1))
	ROM_SYSTEM_BIOS(2, "rev23", "Rev 2.3")
	ROMX_LOAD( "sun3_160_v2.3",   0x0000, 0x10000, CRC(09585745) SHA1(1de1725dd9e27f5a910989bbb5b51acfbdc1d70b), ROM_BIOS(2))
	ROM_SYSTEM_BIOS(3, "rev21rf", "Rev 2.1 RF")
	ROMX_LOAD( "sun3_160_v2.1_rf",   0x0000, 0x10000, CRC(5c7e9271) SHA1(5e4dbb50859a21f9e1d3e4a06c42494d13a9a8eb), ROM_BIOS(3))
	ROM_SYSTEM_BIOS(4, "rev15", "Rev 1.5")
	ROMX_LOAD( "sun3_160_v1.5",   0x0000, 0x10000, CRC(06daee37) SHA1(b9873cd48d78ad8e0c85d69966fc20c21cfc99aa), ROM_BIOS(4))


	ROM_REGION( 0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD( "sun3-150-idprom.bin", 0x000000, 0x000020, CRC(58956a93) SHA1(7334936dc945e05d63a94a33340e963a371672c9) )
ROM_END

// the 3/75, 3/140 and 3/160 have the 3/150's CPU board, PROM and ID PROM
#define rom_sun3_75  rom_sun3_150
#define rom_sun3_140 rom_sun3_150
#define rom_sun3_160 rom_sun3_150

ROM_START( sun3_260 )
	ROM_REGION32_BE( 0x10000, "user1", ROMREGION_ERASEFF )
/*
Sun 3/260/280 V1.8 Bootprom
Sun 3/260/280 V2.1 Bootprom ( 2x^G cause system to beep 'till reset)
Sun 3/260/280 V2.3 Bootprom
Sun 3/260/280 V2.6 Bootprom (Req. for Xylogics 7053)
Sun 3/260/280 V2.7 Bootprom
Sun 3/260/280 V2.8 Bootprom
Sun 3/260/280 V2.8.4 Bootprom
Sun 3/260/280 V3.0 Bootprom
*/
	ROM_SYSTEM_BIOS(0, "rev30", "Rev 3.0")
	ROMX_LOAD( "sun3_260_v3.0", 0x0000, 0x10000, CRC(f43ed1d3) SHA1(204880436bd087ede136f853610403d75e60bd75), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rev27", "Rev 2.7")
	ROMX_LOAD( "sun3_260_v2.7", 0x0000, 0x10000, CRC(099fcaab) SHA1(4a5233c778676f48103bdd8bab03b4264686b4aa), ROM_BIOS(1))
	ROM_SYSTEM_BIOS(2, "rev26", "Rev 2.6")
	ROMX_LOAD( "sun3_260_v2.6", 0x0000, 0x10000, CRC(e8b17951) SHA1(e1fdef42670a349d99b0eca9c50c8566b8bb7c56), ROM_BIOS(2))

	ROM_REGION( 0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD( "sun3-260-idprom.bin", 0x000000, 0x000020, CRC(d51794f3) SHA1(17930c773b6fe9a32819094ffaf69e5453d1ea4d) )
ROM_END

ROM_START( sun3_e )
	ROM_REGION32_BE( 0x10000, "user1", ROMREGION_ERASEFF )
	// the file name is old: the PROM says "Rev 2.30" (and "Rev 2.30-SFD")
	ROM_SYSTEM_BIOS(0, "rev23", "Rev 2.3")
	ROMX_LOAD( "sun3_e.32", 0x0000, 0x10000, CRC(acedde7e) SHA1(1ab6ec28f4365a613a5e326c34cb37585c3f0ecc), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rev22b", "Rev 2.2 Beta")
	ROMX_LOAD( "sun3_e_v2.2beta", 0x0000, 0x10000, CRC(7997bae4) SHA1(d245015dc8199183378a99b49c9064ac1eb2eeef), ROM_BIOS(1))

	ROM_REGION( 0x20, "idprom", ROMREGION_ERASEFF)
	ROM_LOAD( "sun3-e-idprom.bin", 0x000000, 0x000020, CRC(d1a92116) SHA1(4836f3188f2c3dd5ba49ab66e0b55caa6b1b1791) )
ROM_END

} // Anonymous namespace


//    YEAR  NAME      PARENT    COMPAT  MACHINE  INPUT    CLASS       INIT        COMPANY             FULLNAME                    FLAGS
COMP( 1986, sun3_50,  0,        0,      sun3_50,  sun3_50, sun3_state, empty_init, "Sun Microsystems", "Sun 3/50",                 MACHINE_SUPPORTS_SAVE ) // Model 25
COMP( 1987, sun3_60,  0,        0,      sun3_60,  sun3,    sun3_state, empty_init, "Sun Microsystems", "Sun 3/60",                 MACHINE_SUPPORTS_SAVE ) // Ferrari
COMP( 1986, sun3_110, 0,        0,      sun3_110, sun3_p2, sun3_state, empty_init, "Sun Microsystems", "Sun 3/110",                MACHINE_SUPPORTS_SAVE ) // Prism
COMP( 1986, sun3_150, 0,        0,      sun3_150, sun3_p2, sun3_state, empty_init, "Sun Microsystems", "Sun 3/150",                MACHINE_SUPPORTS_SAVE ) // Carrera
COMP( 1986, sun3_75,  sun3_150, 0,      sun3_75,  sun3_p2, sun3_state, empty_init, "Sun Microsystems", "Sun 3/75",                 MACHINE_SUPPORTS_SAVE ) // Carrera
COMP( 1986, sun3_140, sun3_150, 0,      sun3_140, sun3_p2, sun3_state, empty_init, "Sun Microsystems", "Sun 3/140",                MACHINE_SUPPORTS_SAVE ) // Carrera
COMP( 1985, sun3_160, sun3_150, 0,      sun3_160, sun3_p2, sun3_state, empty_init, "Sun Microsystems", "Sun 3/160/180",            MACHINE_SUPPORTS_SAVE ) // Carrera
COMP( 1986, sun3_260, 0,        0,      sun3_260, sun3_p2, sun3_state, empty_init, "Sun Microsystems", "Sun 3/260/280",            MACHINE_SUPPORTS_SAVE ) // Prism
COMP( 1988, sun3_e,   0,        0,      sun3_e,   sun3_e,  sun3_state, empty_init, "Sun Microsystems", "Sun 3/E",                  MACHINE_SUPPORTS_SAVE ) // Polaris
