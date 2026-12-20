// license:BSD-3-Clause
// copyright-holders:Miodrag Milanovic, R. Belmont
/***************************************************************************

  sun3.c: preliminary driver for Sun 3x models.

  status: 3/80 POSTs; the 3/460's PROM selftest runs, on ttya only.

  TODO:
    - Improve interrupt controller emulation.
    - Sun custom MMU for original Sun 3 models.
    - The 3/460's 82586 Ethernet and its use of the I/O mapper.
    - Much more...


    Sun-3x Models
    ------------

    3/80
        Processor(s):   68030 @ 20MHz, 68882 @ 20MHz, 68030 on-chip
                        MMU, 3 MIPS, 0.16 MFLOPS
        CPU:            501-1401/1650
        Chassis type:   square pizza box
        Bus:            P4 connector (not same as P4 on 3/60)
        Memory:         16M or 40M physical, 4G virtual, 100ns cycle
        Notes:          Similar packaging to SparcStation 1. Parallel
                        port, SCSI port, AUI Ethernet, 1.44M 3.5" floppy
                        (720K on early units?). No onboard framebuffer.
                        Code-named "Hydra". Type-4 keyboard and Sun-4
                        mouse, plugged together and into the machine
                        with a small DIN plug. 1M x 9 30-pin 100ns
                        SIMMs. Boot ROM versions 3.0.2 and later allow
                        using 4M SIMMs in some slots for up to 40M (see
                        Misc Q&A #15).

    3/460
        Processor(s):   68030 @ 33 MHz, 68882, 68030 on-chip MMU,
                        7 MIPS, 0.6 MFLOPS
        CPU:            501-1299/1550
        Bus:            VME
        Memory:         128M physical with ECC, 4G/process virtual,
                        64K cache, 80ns cycle
        Notes:          A 3/260 upgraded with a 3/4xx CPU board. Uses
                        original 3/2xx memory boards.

    3/470
        Processor(s):   68030 @ 33 MHz, 68882, 68030 on-chip MMU,
                        7 MIPS, 0.6 MFLOPS
        CPU:            501-1299/1550
        Chassis type:   deskside
        Bus:            VME
        Memory:         128M physical with ECC, 4G/process virtual,
                        64K cache, 80ns cycle
        Notes:          Rare. Code-named "Pegasus". 8M standard, uses
                        same memory boards as 3/2xx.

    3/480
        Processor(s):   68030 @ 33 MHz, 68882, 68030 on-chip MMU,
                        7 MIPS, 0.6 MFLOPS
        CPU:            501-1299/1550
        Chassis type:   rackmount
        Bus:            VME
        Memory:         128M physical with ECC, 4G/process virtual,
                        64K cache, 80ns cycle
        Notes:          Rare. Code-named "Pegasus". 8M standard, uses
                        same memory boards as 3/2xx.

    Sun3X notes from NetBSD and Linux:

    RAM_END    0x40000000
    P4DAC      0x50200000
    VIDEO_P4ID 0x50300000
    BW2_ADDR   0x50400000
    ENA_PLANE  0x50600000
    FPA_ADDR   0x5c000000
    IOMMU      0x60000000
    ENABLEREG  0x61000000
    BUSERRREG  0x61000400
    DIAGREG    0x61000800
    IDPROM1    0x61000c00 (3/470)
    MEMREG     0x61001000 (3/470: same layout as the Sun-3's for ECC memory)
    INTERREG   0x61001400
    SCC1       0x62000000 (keyboard/mouse)
    SCC2       0x62002000 (serial console)
    EEPROM     0x64000000
    IDPROM2    0x640007d8 (3/80)
    CLOCK2     0x640007f8 (3/80 Mostek 48T02)
    CLOCK1     0x64002000 (3/470 Intersil 7170)
    INTELETH   0x65000000
    LANCEETH   0x65002000
    EMULEXSCSI 0x66000000 (3/80 5394)
    EMULLEXDMA 0x66001000 (3/80, see sun_dma.cpp)
    PCACHETAG  0x68000000
    ECCPARREG  0x6a1e0000 (the 3/2xx ECC memory boards' registers)
    IOCTAGS    0x6c000000
    IOCFLUSH   0x6d000000
    FDC        0x6e000000 (3/80 Intel 82072)
    FDC_CNTRL  0x6e000400
    FDC_VEC    0x6e000800
    PRINTER    0x6f00003c (3/80)

    The Sun3x System Enable Register controls the function of a few
    on-board devices and general system operation.  It is cleared when
    the system is reset.

    15                                                               0
    +---+---+---+---+---+---+---+---+---+---+---+---+---+---.---.---+
    |BT |FPP|DMA| 0 |VID|RES|FPA|DIA| 0 |CCH|IOC|LBK|DCH|  UNUSED   |
    +---+---+---+---+---+---+---+---+---+---+---+---+---+---.---.---+

    Where: DCH = debug mode for system cache
    LBK = VME loopback
    IOC = I/O cache enable
    CCH = system cache enable
    DIA = diagnostic switch
    FPA = enable floating-point accelerator
    RES = 0 for hi-res, 1 for low res
    VID = enable video display
    DMA = enable system DVMA
    FPP = enable 68881/2 FPU
    BT  = 0 for boot state, 1 for normal state

    bad '030 MMU mapping: L fef82000 -> P 00000000

****************************************************************************/

#include "emu.h"

#include "sun_dma.h"

#include "bus/nscsi/devices.h"
#include "bus/sun3e/cards.h"
#include "bus/sun3e/pbus.h"
#include "bus/vme/sun3_mem.h"
#include "bus/vme/vme.h"
#include "bus/vme/vme_cards.h"
#include "cpu/m68000/m68030.h"
#include "imagedev/floppy.h"
#include "machine/am79c90.h"
#include "machine/bankdev.h"
#include "machine/i82586.h"
#include "machine/icm7170.h"
#include "machine/ncr53c90.h"
#include "machine/nvram.h"
#include "machine/pc_lpt.h"
#include "machine/ram.h"
#include "machine/timekpr.h"
#include "machine/timer.h"
#include "machine/upd765.h"
#include "machine/z80scc.h"

#include "bus/rs232/rs232.h"
#include "bus/sunkbd/sunkbd.h"
#include "bus/sunmouse/sunmouse.h"

#include "screen.h"

#include "util/endianness.h"

#include "sunleds.lh"


namespace {

#define TIMEKEEPER_TAG  "timekpr"
#define SCC1_TAG        "scc1"
#define SCC2_TAG        "scc2"
#define FDC_TAG         "fdc"
#define FLOPPY_CONN_TAG "fdc:0"
#define RS232A_TAG      "rs232a"
#define RS232B_TAG      "rs232b"
#define KEYBOARD_TAG    "keyboard"
#define MOUSE_TAG       "mouseport"

class sun3x_state : public driver_device
{
public:
	sun3x_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_scc1(*this, SCC1_TAG),
		m_scc2(*this, SCC2_TAG),
		m_esp(*this, "esp"),
		m_dma(*this, "dma"),
		m_lance(*this, "lance"),
		m_edlc(*this, "ie"),
		m_fdc(*this, FDC_TAG),
		m_floppy_connector(*this, FLOPPY_CONN_TAG),
		m_ram(*this, RAM_TAG),
		m_lpt(*this, "lpt"),
		m_membus(*this, "membus"),
		m_devbus(*this, "devbus"),
		m_vme(*this, "vme"),
		m_diagsw(*this, "diagsw"),
		m_leds(*this, "led%u", 0U),
		m_timekpr(*this, TIMEKEEPER_TAG),
		m_idprom(*this, "idprom")
	{ }

	void sun3_80(machine_config &config);
	void sun3_460(machine_config &config);

private:
	void serial(machine_config &config) ATTR_COLD;

	required_device<m68030_device> m_maincpu;
	required_device<z80scc_device> m_scc1;
	required_device<z80scc_device> m_scc2;
	optional_device<ncr53c90_device> m_esp;
	optional_device<sun_dma_device> m_dma;
	optional_device<am7990_device> m_lance;
	optional_device<i82586_device> m_edlc;
	optional_device<i82072_device> m_fdc;
	optional_device<floppy_connector> m_floppy_connector;
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void update_leds();

	optional_device<ram_device> m_ram;  // the 3/80's SIMMs
	optional_device<pc_lpt_device> m_lpt;
	optional_device<address_map_bank_device> m_membus;  // 3/460: main memory, 0-3fffffff
	optional_device<address_map_bank_device> m_devbus;  // 3/460: everything, as it is past the cache
	optional_device<vme_bus_device> m_vme;
	optional_ioport m_diagsw;
	output_finder<8> m_leds;    // the CPU board's diagnostic LEDs, by register bit
	optional_device<timekeeper_device> m_timekpr;
	optional_memory_region m_idprom;

	void idprom_mac();

	uint32_t enable_r();
	void enable_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t buserr_r();
	void buserr_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t diag_r();
	void diag_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	void lpt_irq_w(int state);
	void lpt_irq_clear_w(uint8_t data);
	uint32_t iommu_r(offs_t offset);
	void iommu_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t irqctrl_r();
	void irqctrl_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t memreg_r();
	void memreg_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t memrerraddr_r();
	void memrerraddr_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t fdc_control_r();
	void fdc_control_w(uint32_t data);
	uint32_t cause_buserr_r(offs_t offset);
	void cause_buserr_w(offs_t offset, uint32_t data);
	uint32_t *ram_word(offs_t offset);
	uint32_t ram_r(offs_t offset);
	void ramwrite_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t fpa_r();

	TIMER_DEVICE_CALLBACK_MEMBER(sun380_timer);

	// 3/80
	void update_irq1_3();
	void update_irq4();
	bool iommu_translate(offs_t &addr, bool write);
	uint32_t scsi_dma_r(offs_t offset, uint32_t mem_mask);
	void scsi_dma_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint16_t lance_dma_r(offs_t offset, uint16_t mem_mask);
	void lance_dma_w(offs_t offset, uint16_t data, uint16_t mem_mask);
	void esp_reset_w(int state);
	void fdc_vector_w(uint8_t data);
	void update_irq6();
	uint8_t iack_r(offs_t offset);
	void sun3_80_cpu_space_map(address_map &map) ATTR_COLD;

	// 3/460
	uint32_t ecc_control_r();
	void ecc_control_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t ecc_address_r();
	void ecc_address_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	void rtc_irq_w(int state);
	void update_ecc_error();
	void update_irq5_7();
	void sun3_460_ecc_regs(address_map &map) ATTR_COLD;
	void sun3_460_memory(address_map &map) ATTR_COLD;
	void sun3_460_cpu_space_map(address_map &map) ATTR_COLD;

	// 3/460 central cache
	uint32_t cpu_r(offs_t offset, uint32_t mem_mask);
	void cpu_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t memory_r(offs_t addr, uint32_t mem_mask = ~0);
	void memory_w(offs_t addr, uint32_t data, uint32_t mem_mask = ~0);
	bool cache_hit(offs_t addr) const { return ((m_cache_tag[BIT(addr, 4, 12)] ^ (addr | 0x80000000)) & 0xbfff0000) == 0; }
	bool cache_load(offs_t addr);
	void cache_write_back(unsigned line);
	uint32_t cache_tag_r(offs_t offset);
	void cache_tag_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t cache_data_r(offs_t offset);
	void cache_data_w(offs_t offset, uint32_t data, uint32_t mem_mask);

	// 3/460 I/O cache and VMEbus
	bool dvma_map(offs_t &addr, bool write);
	uint32_t dvma_memory_r(offs_t addr, uint32_t mem_mask = ~0);
	void dvma_memory_w(offs_t addr, uint32_t data, uint32_t mem_mask = ~0);
	bool dvma(offs_t addr, unsigned line, bool write, uint32_t &data, uint32_t mem_mask);
	uint8_t ie_ctrl_r();
	void ie_ctrl_w(uint8_t data);
	uint16_t ie_dma_r(offs_t offset, uint16_t mem_mask);
	void ie_dma_w(offs_t offset, uint16_t data, uint16_t mem_mask);
	bool ie_dma(offs_t offset, bool write, uint16_t &data, uint16_t mem_mask);
	void ie_map(address_map &map) ATTR_COLD;
	void iocache_write_back(unsigned line);
	uint32_t iocache_tag_r(offs_t offset);
	void iocache_tag_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t iocache_data_r(offs_t offset);
	void iocache_data_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void iocache_flush_w(offs_t offset, uint32_t data);
	uint32_t vme_master(unsigned window, offs_t addr, bool write, uint32_t data, uint32_t mem_mask);
	template <unsigned Window> uint32_t vme_r(offs_t offset, uint32_t mem_mask) { return vme_master(Window, offset << 2, false, 0, mem_mask); }
	template <unsigned Window> void vme_w(offs_t offset, uint32_t data, uint32_t mem_mask) { vme_master(Window, offset << 2, true, data, mem_mask); }
	uint32_t vme_dvma_r(offs_t offset, uint32_t mem_mask);
	void vme_dvma_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	template <unsigned L> void vme_irq_w(int state);
	uint8_t vme_iack_r(offs_t offset);
	void bus_error(uint32_t cause, offs_t addr, bool write);
	void cpu_reset_w(int state);
	void set_irq(unsigned level, bool state);

	void sun3_460_mem(address_map &map) ATTR_COLD;
	void sun3_460_devices(address_map &map) ATTR_COLD;
	void sun3_80_mem(address_map &map) ATTR_COLD;

	uint32_t m_enable = 0, m_buserr = 0, m_diag = 0, m_irqctrl = 0, m_memreg = 0, m_memerraddr = 0;
	uint32_t m_iommu[0x800]{};
	bool m_bInBusErr = false;

	// 3/80
	bool m_scsi_irq = false;
	bool m_lance_irq = false;
	bool m_video_irq = false;
	bool m_lpt_irq = false;
	bool m_fdc_irq = false;
	uint8_t m_scc_irq = 0;
	uint32_t m_bank_size[4] = { }, m_bank_start[4] = { };
	uint8_t m_fdc_vector = 0;

	// 3/460
	uint8_t m_ecc_control = 0;      // memory error control register, less CE and the interrupt bit
	uint8_t m_ecc_ce = 0;           // boards with a correctable error latched
	bool m_ecc_irq = false;         // memory error interrupt
	bool m_rtc_irq = false;         // 7170 interrupt output
	bool m_clk5 = false;            // clock interrupt latches, levels 5 and 7
	bool m_clk7 = false;
	uint8_t m_onboard_irq = 0;      // interrupt levels asked for by the CPU board, as bits 1-7
	uint8_t m_vme_irq = 0;          // and by the VMEbus

	memory_access<30, 2, 0, ENDIANNESS_BIG>::specific m_mem;
	memory_access<32, 2, 0, ENDIANNESS_BIG>::specific m_dev;
	uint32_t m_cache_tag[0x1000]{};
	uint32_t m_cache_data[0x4000]{};
	uint32_t m_copy_line[4]{};      // block copy buffer
	uint32_t m_iocache_tag[0x80]{};
	uint32_t m_iocache_data[0x200]{};
	uint8_t m_iocache_high[0x80]{}; // bits 23-20 of each line's address
	uint8_t m_ie_ctrl = 0;          // Ethernet control register, bits 7-4 as written
	bool m_ie_int = false;          // the 82586's interrupt output
	bool m_ie_err = false;          // a DMA error has stopped its transfers
	uint32_t m_vme_latch = 0;       // last data the CPU had on the VMEbus
	bool m_mem_timeout = false;     // no memory answered
	bool m_vme_cycle = false;       // the CPU is mastering the VMEbus ...
	bool m_vme_berr = false;        // ... and a card gave /BERR
	bool m_vme_bto = false;         // ... or none answered
};

void sun3x_state::sun3_80_mem(address_map &map)
{
	// an address where nothing answers times out; SunOS's boot program tells
	// the 3/80 from the 3/4xx by this at 61000c00
	map(0x00000000, 0xffffffff).rw(FUNC(sun3x_state::cause_buserr_r), FUNC(sun3x_state::cause_buserr_w));
	map(0x00000000, 0x03ffffff).rw(FUNC(sun3x_state::ram_r), FUNC(sun3x_state::ramwrite_w));
	// 50000000 and up: the frame buffer board on the P4 connector
	map(0x60000000, 0x60001fff).rw(FUNC(sun3x_state::iommu_r), FUNC(sun3x_state::iommu_w));
	map(0x61000000, 0x61000003).rw(FUNC(sun3x_state::enable_r), FUNC(sun3x_state::enable_w));
	map(0x61000400, 0x61000403).rw(FUNC(sun3x_state::buserr_r), FUNC(sun3x_state::buserr_w));
	map(0x61000800, 0x61000803).rw(FUNC(sun3x_state::diag_r), FUNC(sun3x_state::diag_w));
	map(0x61001000, 0x61001003).rw(FUNC(sun3x_state::memreg_r), FUNC(sun3x_state::memreg_w));
	map(0x61001004, 0x61001007).rw(FUNC(sun3x_state::memrerraddr_r), FUNC(sun3x_state::memrerraddr_w));
	map(0x61001400, 0x61001403).rw(FUNC(sun3x_state::irqctrl_r), FUNC(sun3x_state::irqctrl_w));
	map(0x62000000, 0x6200000f).rw(m_scc1, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x62002000, 0x6200200f).rw(m_scc2, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x63000000, 0x6301ffff).rom().region("user1", 0);
	map(0x64000000, 0x640007ff).rw(TIMEKEEPER_TAG, FUNC(timekeeper_device::read), FUNC(timekeeper_device::write));
	// The 3/4xx has its clock chip here.  SunOS 4.1.1 writes to it on the 3/80
	// as well, and panics on a bus error, so something answers (inferred).
	map(0x64002000, 0x6400201f).noprw();
	map(0x65002000, 0x65002003).rw(m_lance, FUNC(am7990_device::regs_r), FUNC(am7990_device::regs_w)).umask32(0xffffffff);
	map(0x66000000, 0x6600003f).noprw(); // the chips answer at registers they don't have, too
	map(0x66001000, 0x6600100f).noprw();
	map(0x6e000000, 0x6e000007).noprw();
	map(0x66000000, 0x6600003f).m(m_esp, FUNC(ncr53c90_device::map)).umask32(0xff000000);
	map(0x66001000, 0x6600100f).m(m_dma, FUNC(sun_dma_device::map));
	map(0x6e000000, 0x6e000000).rw(m_fdc, FUNC(i82072_device::msr_r), FUNC(i82072_device::dsr_w));
	map(0x6e000001, 0x6e000001).rw(m_fdc, FUNC(i82072_device::fifo_r), FUNC(i82072_device::fifo_w));
	map(0x6e000400, 0x6e000403).rw(FUNC(sun3x_state::fdc_control_r), FUNC(sun3x_state::fdc_control_w));
	map(0x6e000800, 0x6e000800).w(FUNC(sun3x_state::fdc_vector_w));
	// the parallel port (SunOS 4.1.1, sundev/ppreg.h); its driver probes 6f000000
	map(0x6f000000, 0x6f00003f).noprw();
	map(0x6f000030, 0x6f000030).w(FUNC(sun3x_state::lpt_irq_clear_w));
	map(0x6f00003c, 0x6f00003f).rw(m_lpt, FUNC(pc_lpt_device::read), FUNC(pc_lpt_device::write));
	map(0xfefe0000, 0xfeffffff).rom().region("user1", 0);
}

// the CPU's accesses all go through the central cache's logic
void sun3x_state::sun3_460_mem(address_map &map)
{
	map(0x00000000, 0xffffffff).rw(FUNC(sun3x_state::cpu_r), FUNC(sun3x_state::cpu_w));
}

// main memory is on the ECC boards, which put themselves here
void sun3x_state::sun3_460_memory(address_map &map)
{
	map(0x00000000, 0x3fffffff).lrw32(
			NAME([this] () { if (!machine().side_effects_disabled()) m_mem_timeout = true; return 0xffffffffU; }),
			NAME([this] (uint32_t data) { m_mem_timeout = true; }));
}

// VME windows: SunOS 4.1.1, sun3x/mmu.h and sun3x/cpu.h
void sun3x_state::sun3_460_devices(address_map &map)
{
	map(0x00000000, 0xffffffff).rw(FUNC(sun3x_state::cause_buserr_r), FUNC(sun3x_state::cause_buserr_w));
	// 50000000 and up: the frame buffer board on the P4 connector
	map(0x5c000f14, 0x5c000f17).r(FUNC(sun3x_state::fpa_r));
	map(0x60000000, 0x60001fff).rw(FUNC(sun3x_state::iommu_r), FUNC(sun3x_state::iommu_w));
	map(0x61000000, 0x61000003).rw(FUNC(sun3x_state::enable_r), FUNC(sun3x_state::enable_w));
	map(0x61000400, 0x61000403).rw(FUNC(sun3x_state::buserr_r), FUNC(sun3x_state::buserr_w));
	map(0x61000800, 0x61000803).rw(FUNC(sun3x_state::diag_r), FUNC(sun3x_state::diag_w));
	map(0x61000c00, 0x61000c1f).rom().region("idprom", 0);
	map(0x61001000, 0x61001003).rw(FUNC(sun3x_state::ecc_control_r), FUNC(sun3x_state::ecc_control_w));
	map(0x61001004, 0x61001007).rw(FUNC(sun3x_state::ecc_address_r), FUNC(sun3x_state::ecc_address_w));
	map(0x61001400, 0x61001403).rw(FUNC(sun3x_state::irqctrl_r), FUNC(sun3x_state::irqctrl_w));
	map(0x62000000, 0x6200000f).rw(m_scc1, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x62002000, 0x6200200f).rw(m_scc2, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x63000000, 0x6301ffff).rom().region("user1", 0);
	map(0x64000000, 0x640007ff).ram().share("nvram");
	map(0x64002000, 0x64002011).rw("rtc", FUNC(icm7170_device::read), FUNC(icm7170_device::write));
	map(0x68000000, 0x6800ffff).mirror(0x00ff0000).rw(FUNC(sun3x_state::cache_tag_r), FUNC(sun3x_state::cache_tag_w));
	map(0x69000000, 0x6900ffff).mirror(0x00ff0000).rw(FUNC(sun3x_state::cache_data_r), FUNC(sun3x_state::cache_data_w));
	map(0x6a000000, 0x6affffff).m("eccregs", FUNC(address_map_bank_device::amap32));
	map(0x65000000, 0x65000000).rw(FUNC(sun3x_state::ie_ctrl_r), FUNC(sun3x_state::ie_ctrl_w));
	map(0x6c000000, 0x6c0007ff).mirror(0x00001800).rw(FUNC(sun3x_state::iocache_tag_r), FUNC(sun3x_state::iocache_tag_w));
	map(0x6c002000, 0x6c0027ff).mirror(0x00001800).rw(FUNC(sun3x_state::iocache_data_r), FUNC(sun3x_state::iocache_data_w));
	map(0x6d000000, 0x6d0007ff).nopr().w(FUNC(sun3x_state::iocache_flush_w));
	map(0x7c000000, 0x7c00ffff).rw(FUNC(sun3x_state::vme_r<0>), FUNC(sun3x_state::vme_w<0>));
	map(0x7d000000, 0x7d00ffff).rw(FUNC(sun3x_state::vme_r<1>), FUNC(sun3x_state::vme_w<1>));
	map(0x7e000000, 0x7effffff).rw(FUNC(sun3x_state::vme_r<2>), FUNC(sun3x_state::vme_w<2>));
	map(0x7f000000, 0x7fffffff).rw(FUNC(sun3x_state::vme_r<3>), FUNC(sun3x_state::vme_w<3>));
	map(0x80000000, 0xffffffff).rw(FUNC(sun3x_state::vme_r<4>), FUNC(sun3x_state::vme_w<4>));
	map(0xfefe0000, 0xfeffffff).rom().region("user1", 0);
}

// the ECC boards' registers, 0x40 bytes a board at the same offset as in the
// Sun-3's device space; there's no answer from a board that isn't there
void sun3x_state::sun3_460_ecc_regs(address_map &map)
{
	map(0x00000000, 0x00ffffff).lrw32(
			NAME([this] (offs_t offset) { return cause_buserr_r(0x6a000000 / 4 + offset); }),
			NAME([this] (offs_t offset, uint32_t data) { cause_buserr_w(0x6a000000 / 4 + offset, data); }));
}

void  sun3x_state::fdc_control_w(uint32_t data)
{
	// bits as in NetBSD's sys/arch/sun3/dev/fdreg.h:
	//  0  terminal count, 1  eject, 2  motor on,
	//  3  select drive 1, 4  select drive 0
	if (m_fdc)
	{
		m_fdc->tc_w(BIT(data, 24));
		floppy_image_device *const fdev = m_floppy_connector->get_device();
		if (fdev)
		{
			fdev->mon_w(!(BIT(data, 26) && BIT(data, 28)));
			if (BIT(data, 25) && BIT(data, 28) && fdev->exists())
				fdev->unload();
		}
	}
}

uint32_t sun3x_state::fdc_control_r()
{
	// Type of floppy present
	// 0 = no floppy in drive
	// 1 = ed
	// 2 = hd
	// 3 = dd

	if (m_fdc)
	{
		floppy_image_device *fdev = m_floppy_connector->get_device();
		if(fdev && fdev->exists()) {
			if(fdev->floppy_is_ed())
				return 1 << 24;
			else if(fdev->floppy_is_hd())
				return 2 << 24;
			else
				return 3 << 24;
		}
	}

	return 0 << 24;
}

// The 3/80's 16 SIMM sockets are four banks of four, 16 MB apart.  1 MB SIMMs
// make a bank of 4 MB, which repeats through its 16; PROM 3.0.2 and later
// take banks of 4 MB SIMMs too.  The PROM finds a bank's size by where it
// repeats, and expects an empty bank to read as ones without a bus error
// (PROM 3.0.3, fefe9494).  That the larger banks go first is inferred.
uint32_t *sun3x_state::ram_word(offs_t offset)
{
	unsigned const bank = offset >> 22;
	if (!m_bank_size[bank])
		return nullptr;
	return reinterpret_cast<uint32_t *>(m_ram->pointer()) + m_bank_start[bank] + (offset & (m_bank_size[bank] - 1));
}

uint32_t sun3x_state::ram_r(offs_t offset)
{
	uint32_t const *const word = ram_word(offset);
	return word ? *word : 0xffffffff;
}

void sun3x_state::ramwrite_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (((m_memreg & 0xf0000000) == 0x70000000) &&
		(m_irqctrl & 0x01000000) &&
		!(m_bInBusErr))
	{
		m_memerraddr = offset<<2;

		// low 4 bits of memreg are the byte lane(s) involved, negative logic
		m_memreg |= 0x0f;
		switch (mem_mask)
		{
			case 0xff000000:
				m_memreg &= ~0x08;
				break;

			case 0x00ff0000:
				m_memerraddr += 1;
				m_memreg &= ~0x04;
				break;

			case 0x0000ff00:
				m_memerraddr += 2;
				m_memreg &= ~0x02;
				break;

			case 0x000000ff:
				m_memerraddr += 3;
				m_memreg &= ~0x01;
				break;

			case 0x0000ffff:
				m_memerraddr += 2;
				m_memreg &= ~0x03;
				break;

			case 0xffff0000:
				m_memreg &= ~0x0c;
				break;

			case 0xffffffff:    // no address adjust, show all 4 lanes as problematic
				break;
		}

		m_bInBusErr = true; // prevent recursion
		m_maincpu->set_input_line(M68K_LINE_BUSERROR, ASSERT_LINE);
		m_maincpu->set_input_line(M68K_LINE_BUSERROR, CLEAR_LINE);
	}

	if (uint32_t *const word = ram_word(offset))
		COMBINE_DATA(word);
}

// The diagnostic bit can be set by a write, or by the 3/460's switch.  The
// PROM clears it and looks again to see whether the switch is on.
uint32_t sun3x_state::enable_r()
{
	return m_enable | ((m_diagsw.read_safe(0) & 1) << 24);
}

void sun3x_state::enable_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
//  printf("sun3x: %08x to enable (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_enable);
}

uint32_t sun3x_state::buserr_r()
{
	uint32_t rv = m_buserr;
	m_buserr = 0;
	return rv;
}

void sun3x_state::buserr_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
//  printf("sun3x: %08x to buserr (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_buserr);
}

uint32_t sun3x_state::diag_r()
{
	return m_diag;
}

void sun3x_state::diag_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
//  printf("sun3x: %08x to diag (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_diag);
	update_leds();
}

// The printer's acknowledge, while enabled in the control register, sets the
// level 1 interrupt.  SunOS clears it by writing 0 to 6f000030 before it
// sends the next character.
void sun3x_state::lpt_irq_w(int state)
{
	if (state)
	{
		m_lpt_irq = true;
		update_irq1_3();
	}
}

void sun3x_state::lpt_irq_clear_w(uint8_t data)
{
	m_lpt_irq = false;
	update_irq1_3();
}

uint32_t sun3x_state::irqctrl_r()
{
	return m_irqctrl;
}

void sun3x_state::irqctrl_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
//  printf("sun3x: %08x to interrupt control (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_irqctrl);

	update_irq1_3();
	update_irq4();
	update_irq6();

	// a clock enable bit held low clears its latch
	if (!BIT(m_irqctrl, 29))
		m_clk5 = false;
	if (!BIT(m_irqctrl, 31))
		m_clk7 = false;
	update_irq5_7();
}

// Software interrupts last as long as their bits are set.  On the 3/80 the
// printer shares level 1, SCSI level 2 and Ethernet level 3 (SunOS 4.1.1,
// sys/sun3x/conf/GENERIC).
void sun3x_state::update_irq1_3()
{
	bool const all = BIT(m_irqctrl, 24);
	set_irq(1, all && (BIT(m_irqctrl, 25) || m_lpt_irq));
	set_irq(2, all && (BIT(m_irqctrl, 26) || m_scsi_irq));
	bool const ie = BIT(m_ie_ctrl, 4) && (m_ie_int || m_ie_err);
	set_irq(3, all && (BIT(m_irqctrl, 27) || m_lance_irq || ie));
}

// the frame buffer's retrace interrupt; a P4 board holds it until it is
// cleared there (P4 Bus Specification 1.0)
void sun3x_state::update_irq4()
{
	set_irq(4, BIT(m_irqctrl, 24) && BIT(m_irqctrl, 28) && m_video_irq);
}

// the two 8530s, and the 3/80's floppy controller
void sun3x_state::update_irq6()
{
	set_irq(6, BIT(m_irqctrl, 24) && (m_scc_irq || m_fdc_irq));
}

// The floppy controller's interrupt is the only vectored one on the 3/80
// (NetBSD, GENERIC3X).  That it comes before the 8530s is inferred.
uint8_t sun3x_state::iack_r(offs_t offset)
{
	unsigned const level = offset >> 1;
	return (level == 6 && m_fdc_irq) ? m_fdc_vector : m68000_base_device::autovector(level);
}

void sun3x_state::sun3_80_cpu_space_map(address_map &map)
{
	map(0xfffffff0, 0xffffffff).r(FUNC(sun3x_state::iack_r));
}

void sun3x_state::fdc_vector_w(uint8_t data)
{
	m_fdc_vector = data;
}

uint32_t sun3x_state::memreg_r()
{
	return m_memreg;
}

void sun3x_state::memreg_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
//  printf("sun3x: %08x to memory control (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_memreg);
}

uint32_t sun3x_state::memrerraddr_r()
{
	m_bInBusErr = false;
	return m_memerraddr;
}

void sun3x_state::memrerraddr_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
//  printf("sun3x: %08x to memory error address (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_memerraddr);
}

uint32_t sun3x_state::iommu_r(offs_t offset)
{
	return m_iommu[offset];
}

// IOMMU entry defs:
// address mask:  0x03ffe000
// cache inhibit: 0x00000040
// full block:    0x00000020
// modified:      0x00000010
// used:          0x00000008
// write prot:    0x00000004
// bad:           0x00000002
// valid:         0x00000001
void sun3x_state::iommu_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	COMBINE_DATA(&m_iommu[offset]);
}

// Devices master a 16 MB space, in 2048 pages of 8 KB
bool sun3x_state::iommu_translate(offs_t &addr, bool write)
{
	uint32_t &entry = m_iommu[BIT(addr, 13, 11)];
	if ((entry & 0x00000003) != 0x00000001 || (write && BIT(entry, 2)))
	{
		logerror("I/O mapper: %s fault at %06x, entry %08x\n", write ? "write" : "read", addr & 0xffffff, entry);
		return false;
	}
	entry |= write ? 0x00000018 : 0x00000008;
	addr = (entry & 0x03ffe000) | (addr & 0x1fff);
	return true;
}

uint32_t sun3x_state::scsi_dma_r(offs_t offset, uint32_t mem_mask)
{
	if (!iommu_translate(offset, false))
	{
		m_dma->bus_error();
		return 0xffffffff;
	}
	return m_maincpu->space(AS_PROGRAM).read_dword(offset, mem_mask);
}

void sun3x_state::scsi_dma_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (iommu_translate(offset, true))
		m_maincpu->space(AS_PROGRAM).write_dword(offset, data, mem_mask);
	else
		m_dma->bus_error();
}

uint16_t sun3x_state::lance_dma_r(offs_t offset, uint16_t mem_mask)
{
	if (!iommu_translate(offset, false))
	{
		m_lance->bus_error();
		return 0xffff;
	}
	return m_maincpu->space(AS_PROGRAM).read_word(offset, mem_mask);
}

void sun3x_state::lance_dma_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	if (iommu_translate(offset, true))
		m_maincpu->space(AS_PROGRAM).write_word(offset, data, mem_mask);
	else
		m_lance->bus_error();
}

void sun3x_state::esp_reset_w(int state)
{
	if (state)
		m_esp->reset();
}

// ADDR is the physical address of the access.  The 68030's bus error frame
// holds the logical one, which the CPU core supplies while its MMU is on; a
// bus error during the MMU's own table search ends the search with the B bit
// set in its status instead of taking the exception (MC68030 User's Manual,
// 9.5.1 and 8.1).
void sun3x_state::bus_error(uint32_t cause, offs_t addr, bool write)
{
	m_buserr |= cause;
	if (m_maincpu->m68851_buserror(addr))
		return;
	m_maincpu->set_buserror_details(addr, write ? 0 : 1, m_maincpu->get_fc());
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, ASSERT_LINE);
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, CLEAR_LINE);
}

uint32_t sun3x_state::fpa_r()
{
	if (!machine().side_effects_disabled())
		bus_error(0x04000000, 0x5c000f14, false);
	return 0xffffffff;
}

uint32_t sun3x_state::cause_buserr_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		bus_error(0x20000000, offset << 2, false);
	return 0xffffffff;
}

void sun3x_state::cause_buserr_w(offs_t offset, uint32_t data)
{
	bus_error(0x20000000, offset << 2, true);
}

void sun3x_state::set_irq(unsigned level, bool state)
{
	if (state)
		m_onboard_irq |= 1U << level;
	else
		m_onboard_irq &= ~(1U << level);
	m_maincpu->set_input_line(INPUT_LINE_IRQ0 + level, BIT(m_onboard_irq | m_vme_irq, level) ? ASSERT_LINE : CLEAR_LINE);
}

/*
    3/460 interrupt register, memory error registers and clock interrupt.
    No 3400 CPU manual was found; the PROM's selftest uses these as the Sun-3
    Architecture Manual (rev 2.0, May 85) describes them for a Sun-3 with ECC
    memory: 5.5 "Memory Error Registers", 5.7 "Interrupt Register".
*/

// the clock interrupts are set on the rising edge of the 7170's output
void sun3x_state::rtc_irq_w(int state)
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

void sun3x_state::update_irq5_7()
{
	bool const all = BIT(m_irqctrl, 24);
	set_irq(5, all && m_clk5);
	set_irq(7, all && (m_clk7 || m_ecc_irq));
}

// memory error control register:
//  0  CE, correctable error: a board has one latched, and bit 4 is set
//  1  UE, uncorrectable error
//  2  write back error (not emulated), 3  write back timeout (the central cache)
//  4  enable CE
//  5  hold the memory bus
//  6  enable the interrupt
//  7  interrupt, held until the address register is written
uint32_t sun3x_state::ecc_control_r()
{
	uint8_t const ce = (BIT(m_ecc_control, 4) && m_ecc_ce) ? 0x01 : 0x00;
	return uint32_t(m_ecc_control | ce | (m_ecc_irq ? 0x80 : 0x00)) << 24;
}

void sun3x_state::ecc_control_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (ACCESSING_BITS_24_31)
	{
		m_ecc_control = (m_ecc_control & 0x0e) | ((data >> 24) & 0x70);
		update_ecc_error();
	}
}

void sun3x_state::update_ecc_error()
{
	if (BIT(m_ecc_control, 6) && ((m_ecc_control & 0x0e) || (BIT(m_ecc_control, 4) && m_ecc_ce)))
		m_ecc_irq = true;
	update_irq5_7();
}

// the address of an uncorrectable error; correctable ones are in the boards'
// own registers.  Not emulated: it should be the virtual address.
uint32_t sun3x_state::ecc_address_r()
{
	return m_memerraddr;
}

void sun3x_state::ecc_address_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (ACCESSING_BITS_24_31)
	{
		m_ecc_control &= 0x70;
		m_ecc_irq = false;
		update_ecc_error();
	}
}

/*
    3/460 central cache, between the CPU and main memory (0-3fffffff): 64 KB
    by physical address, 4096 lines of 16 bytes, direct mapped, write back.
    There's no 3400 CPU manual to hand.  Everything here is what the Rev 3.0
    PROM's selftest of it expects (the test's name is given where one shows a
    rule), and what isn't tested is said to be inferred.

    A tag has the valid bit in D31, modified in D30 and address bits 29-16 in
    the same places.  In function code 3 space any address reads the tag of
    the line in A15:4, or writes it, with the address itself as the data.
    The tags and data are also at 68000000 and 69000000.

    Function code 4 is the block copy: a long read loads a line into a
    buffer, from the cache if it's there, and a long write stores the buffer
    to a line of memory and invalidates it in the cache.

    The enable register's "debug mode for system cache" isn't emulated, nor
    is the 68030's cache inhibit output.
*/
uint32_t sun3x_state::memory_r(offs_t addr, uint32_t mem_mask)
{
	return m_mem.read_dword(addr & 0x3ffffffc, mem_mask);
}

void sun3x_state::memory_w(offs_t addr, uint32_t data, uint32_t mem_mask)
{
	m_mem.write_dword(addr & 0x3ffffffc, data, mem_mask);
}

// "Writeback Timeout": a line that has no memory to go to is reported by a
// level 7 interrupt, and the CPU's access goes on
void sun3x_state::cache_write_back(unsigned line)
{
	if ((m_cache_tag[line] & 0xc0000000) != 0xc0000000)
		return;

	offs_t const addr = (m_cache_tag[line] & 0x3fff0000) | (line << 4);
	m_mem_timeout = false;
	for (unsigned i = 0; i < 4; i++)
		memory_w(addr + i * 4, m_cache_data[line * 4 + i]);
	if (m_mem_timeout)
	{
		m_mem_timeout = false;
		m_memerraddr = addr;
		m_ecc_control |= 0x08;
		update_ecc_error();
	}
}

// Fill a line after a miss.  If no memory answers, the old line stays
// (inferred).
bool sun3x_state::cache_load(offs_t addr)
{
	unsigned const line = BIT(addr, 4, 12);
	uint32_t data[4];
	m_mem_timeout = false;
	for (unsigned i = 0; i < 4; i++)
		data[i] = memory_r((addr & 0x3ffffff0) + i * 4);
	if (m_mem_timeout)
		return false;

	cache_write_back(line);
	std::copy_n(data, 4, &m_cache_data[line * 4]);
	m_cache_tag[line] = 0x80000000 | (addr & 0x3fff0000);
	return true;
}

uint32_t sun3x_state::cpu_r(offs_t offset, uint32_t mem_mask)
{
	offs_t const addr = offset << 2;
	unsigned const fc = m_maincpu->get_fc() & 7;
	if (fc == 3)
		return m_cache_tag[BIT(addr, 4, 12)];
	if (addr >= 0x40000000)
		return m_dev.read_dword(addr, mem_mask);

	bool const enabled = BIT(m_enable, 16 + 6);
	bool const hit = enabled && cache_hit(addr);
	uint32_t data;
	if (hit && fc != 4)
		return m_cache_data[BIT(offset, 0, 14)];

	if (machine().side_effects_disabled())
		return memory_r(addr, mem_mask);

	m_mem_timeout = false;
	if (fc == 4)
	{
		for (unsigned i = 0; i < 4; i++)
			m_copy_line[i] = hit ? m_cache_data[(BIT(offset, 2, 12) << 2) | i] : memory_r((addr & ~15) + i * 4);
		data = m_copy_line[offset & 3];
	}
	else if (!enabled)
		data = memory_r(addr, mem_mask);
	else if (cache_load(addr))
		return m_cache_data[BIT(offset, 0, 14)];
	else
		data = 0xffffffff;

	if (m_mem_timeout)
		bus_error(0x20000000, addr, false);
	return data;
}

void sun3x_state::cpu_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	offs_t const addr = offset << 2;
	unsigned const line = BIT(addr, 4, 12);
	unsigned const fc = m_maincpu->get_fc() & 7;
	if (fc == 3)
	{
		m_cache_tag[line] = addr & 0xffff0000;
		return;
	}
	if (addr >= 0x40000000)
	{
		m_dev.write_dword(addr, data, mem_mask);
		return;
	}

	bool const enabled = BIT(m_enable, 16 + 6);
	bool const hit = enabled && cache_hit(addr);
	m_mem_timeout = false;
	if (fc == 4)
	{
		if (hit)
			m_cache_tag[line] &= 0x7fffffff;
		for (unsigned i = 0; i < 4; i++)
			memory_w((addr & ~15) + i * 4, m_copy_line[i]);
	}
	else if (!enabled)
		memory_w(addr, data, mem_mask);
	else if (hit || cache_load(addr))
	{
		COMBINE_DATA(&m_cache_data[BIT(offset, 0, 14)]);
		m_cache_tag[line] |= 0x40000000;
	}

	if (m_mem_timeout)
		bus_error(0x20000000, addr, true);
}

// The PROM's reset code reads tags here to write the lines back, then clears
// the valid bit with a byte access
uint32_t sun3x_state::cache_tag_r(offs_t offset)
{
	return m_cache_tag[offset >> 2];
}

void sun3x_state::cache_tag_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	uint32_t &tag = m_cache_tag[offset >> 2];
	COMBINE_DATA(&tag);
	tag &= 0xffff0000;
}

uint32_t sun3x_state::cache_data_r(offs_t offset)
{
	return m_cache_data[offset];
}

void sun3x_state::cache_data_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	COMBINE_DATA(&m_cache_data[offset]);
}

/*
    3/460 DVMA: the I/O mapper at 60000000 maps a 16 MB space to memory in
    8 KB pages.  VME masters have its last megabyte (the PROM sets its entries
    from 60001e00 up for them).  Pages with bit 7 set in their entries go
    through the I/O cache.  Again this is from the PROM's selftest.

    The I/O cache has 128 lines of 16 bytes, one for each page of the VME
    megabyte, written back.  A tag has the line's VME address, with valid in
    bit 0 and modified in bit 1.  A write that misses doesn't load the rest
    of the line ("IOC Write Miss, No Writeback"), so a whole line goes to
    memory whatever was written of it; SunOS has macros to pad buffers to whole
    lines (sun3x/iocache.h).  Writing to 6d000000 + 16 x line writes the line
    back and invalidates it.

    Reads take what the central cache has, modified or not, and leave it
    there.  Writes invalidate it ("Central Cache Match" tests); that a
    modified line goes to memory first is inferred.

    The Ethernet controller has the whole 16 MB, and two lines: SunOS
    (iocache.h) has 7e for input and 7f for output.  How its lines keep the
    address bits above a VME tag's isn't known.
*/
uint32_t sun3x_state::dvma_memory_r(offs_t addr, uint32_t mem_mask)
{
	if (BIT(m_enable, 16 + 6) && cache_hit(addr))
		return m_cache_data[BIT(addr, 2, 14)];
	return memory_r(addr, mem_mask);
}

void sun3x_state::dvma_memory_w(offs_t addr, uint32_t data, uint32_t mem_mask)
{
	if (BIT(m_enable, 16 + 6) && cache_hit(addr))
	{
		unsigned const line = BIT(addr, 4, 12);
		cache_write_back(line);
		m_cache_tag[line] &= 0x7fffffff;
	}
	memory_w(addr, data, mem_mask);
}

bool sun3x_state::dvma_map(offs_t &addr, bool write)
{
	uint32_t const entry = m_iommu[BIT(addr, 13, 11)];
	if (!iommu_translate(addr, write))
		return false;
	addr |= entry & 0x3c000000;     // the 3/460 has more memory than the 3/80
	return true;
}

void sun3x_state::iocache_write_back(unsigned line)
{
	if ((m_iocache_tag[line] & 3) != 3)
		return;
	offs_t addr = (m_iocache_high[line] << 20) | (m_iocache_tag[line] & 0x000ffff0);
	if (!dvma_map(addr, true))
		return;
	for (unsigned i = 0; i < 4; i++)
		dvma_memory_w(addr + i * 4, m_iocache_data[line * 4 + i]);
}

// one DVMA cycle, by way of an I/O cache line if the page is cached; false if
// the master gets a bus error
bool sun3x_state::dvma(offs_t addr, unsigned line, bool write, uint32_t &data, uint32_t mem_mask)
{
	addr &= 0x00fffffc;
	uint32_t const entry = m_iommu[BIT(addr, 13, 11)];
	offs_t pa = addr;
	if (!dvma_map(pa, write))
		return false;

	m_mem_timeout = false;
	if (BIT(m_enable, 16 + 5) && BIT(entry, 7))
	{
		uint32_t *const cached = &m_iocache_data[line * 4];
		uint32_t &tag = m_iocache_tag[line];
		bool const hit = BIT(tag, 0) && !((tag ^ addr) & 0x000ffff0) && (m_iocache_high[line] == (addr >> 20));
		if (!hit)
		{
			iocache_write_back(line);
			tag = addr & 0x000ffff0;
			m_iocache_high[line] = addr >> 20;
			if (!write)
				for (unsigned i = 0; i < 4; i++)
					cached[i] = dvma_memory_r((pa & ~15) + i * 4);
			tag |= 1;
		}
		if (write)
		{
			COMBINE_DATA(&cached[BIT(addr, 2, 2)]);
			tag |= 2;
			if (BIT(m_enable, 16 + 6) && cache_hit(pa))
			{
				cache_write_back(BIT(pa, 4, 12));
				m_cache_tag[BIT(pa, 4, 12)] &= 0x7fffffff;
			}
		}
		else
			data = cached[BIT(addr, 2, 2)];
	}
	else if (write)
		dvma_memory_w(pa, data, mem_mask);
	else
		data = dvma_memory_r(pa, mem_mask);

	bool const ok = !m_mem_timeout;
	m_mem_timeout = false;
	return ok;
}

uint32_t sun3x_state::iocache_tag_r(offs_t offset)
{
	return m_iocache_tag[offset >> 2];
}

void sun3x_state::iocache_tag_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	COMBINE_DATA(&m_iocache_tag[offset >> 2]);
	m_iocache_high[offset >> 2] = 0xf;
}

uint32_t sun3x_state::iocache_data_r(offs_t offset)
{
	return m_iocache_data[offset];
}

void sun3x_state::iocache_data_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	COMBINE_DATA(&m_iocache_data[offset]);
}

void sun3x_state::iocache_flush_w(offs_t offset, uint32_t data)
{
	unsigned const line = offset >> 2;
	iocache_write_back(line);
	m_iocache_tag[line] &= ~1;
}

/*
    3/460 Ethernet: an 82586 with a control register, as on the 3/2xx (2060
    Hardware Reference p. 29; SunOS if_obie.h has the same register):

    7  0 = reset the 82586 and clear the DMA error
    6  0 = loopback
    5  channel attention
    4  interrupt enable
    1  DMA error, read only
    0  the 82586's interrupt, read only

    The bytes of each word are swapped between the chip and memory.  Its DMA
    stopping at an error until it is reset is also as on the 3/2xx.
*/
uint8_t sun3x_state::ie_ctrl_r()
{
	return m_ie_ctrl | (m_ie_err ? 0x02 : 0) | (m_ie_int ? 0x01 : 0);
}

void sun3x_state::ie_ctrl_w(uint8_t data)
{
	uint8_t const old = m_ie_ctrl;
	m_ie_ctrl = data & 0xf0;
	m_edlc->reset_w(!BIT(data, 7));
	m_edlc->set_loopback(!BIT(data, 6));
	if (!BIT(data, 7))
		m_ie_err = false;
	if (BIT(data, 5) && !BIT(old, 5))
		m_edlc->ca(1);
	update_irq1_3();
}

bool sun3x_state::ie_dma(offs_t offset, bool write, uint16_t &data, uint16_t mem_mask)
{
	if (m_ie_err)
		return false;

	unsigned const shift = BIT(offset, 0) ? 0 : 16;
	uint32_t wide = uint32_t(swapendian_int16(data)) << shift;
	if (dvma(offset << 1, write ? 0x7e : 0x7f, write, wide, uint32_t(swapendian_int16(mem_mask)) << shift))
	{
		data = swapendian_int16(uint16_t(wide >> shift));
		return true;
	}
	logerror("Ethernet DMA %s error at %06x\n", write ? "write" : "read", offset << 1);
	m_ie_err = true;
	update_irq1_3();
	return false;
}

uint16_t sun3x_state::ie_dma_r(offs_t offset, uint16_t mem_mask)
{
	uint16_t data = 0xffff;
	if (machine().side_effects_disabled() || !ie_dma(offset, false, data, mem_mask))
		return 0xffff;
	return data;
}

void sun3x_state::ie_dma_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	ie_dma(offset, true, data, mem_mask);
}

void sun3x_state::ie_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(sun3x_state::ie_dma_r), FUNC(sun3x_state::ie_dma_w));
}

/*
    3/460 VMEbus.  The address modifier is made from the CPU's function code
    as on the Sun-3 (inferred).  In loopback mode the CPU's own cycles reach
    the DVMA slave and not the bus; with DVMA off, a read gives back the last
    data written ("VME Loopback"), and a page that isn't valid doesn't give
    the CPU a bus error ("IO Mapper Invalid Page").
*/
uint32_t sun3x_state::vme_master(unsigned window, offs_t addr, bool write, uint32_t data, uint32_t mem_mask)
{
	// A16 D16, A16 D32, A24 D16, A24 D32 and A32 D32
	static constexpr unsigned SIZE[] = { 16, 16, 24, 24, 32 };
	unsigned const size = SIZE[window];
	bool const d16 = (window == 0) || (window == 2);

	if (machine().side_effects_disabled())
		return 0xffffffff;

	unsigned const fc = m_maincpu->get_fc() & 7;
	bool const sdvma = BIT(m_enable, 16 + 13);
	m_vme_berr = m_vme_bto = false;
	if (BIT(m_enable, 16 + 4))
	{
		if (write)
			COMBINE_DATA(&m_vme_latch);
		if (sdvma && size != 16 && addr < 0x100000 && dvma(0x00f00000 | addr, BIT(addr, 13, 7), write, data, mem_mask) && !write)
			COMBINE_DATA(&m_vme_latch);
		data = m_vme_latch;
	}
	else if (fc == 0 || fc == 4)
		m_vme_bto = true;       // no card decodes these
	else
	{
		unsigned const am = (size == 16) ? (0x29 | (fc & 4)) : ((size == 24 ? 0x38 : 0x08) | fc);
		address_space &space = m_vme->space(vme::address_modifier(am));
		m_vme_cycle = true;
		if (!d16)
		{
			if (write)
				space.write_dword(addr, data, mem_mask);
			else
				data = space.read_dword(addr, mem_mask);
		}
		else
		{
			// a word cycle for each half, the high one first
			for (unsigned half = 0; half < 2 && !m_vme_berr && !m_vme_bto; half++)
			{
				unsigned const shift = half ? 0 : 16;
				uint16_t const mask = uint16_t(mem_mask >> shift);
				if (!mask)
					continue;
				if (write)
					space.write_word(addr + half * 2, uint16_t(data >> shift), mask);
				else
					data = (data & ~(uint32_t(0xffff) << shift)) | (uint32_t(space.read_word(addr + half * 2, mask)) << shift);
			}
		}
		m_vme_cycle = false;
	}

	offs_t const cpu_addr = ((window < 4) ? 0x7c000000 + (window << 24) : 0x80000000) + addr;
	if (m_vme_bto)
		bus_error(0x20000000, cpu_addr, write);
	else if (m_vme_berr)
		bus_error(0x10000000, cpu_addr, write);
	return data;
}

// Cards reach memory at A24 and A32 0-fffff while the enable register allows
// it.  The slave can't answer the CPU's own cycles outside loopback.
uint32_t sun3x_state::vme_dvma_r(offs_t offset, uint32_t mem_mask)
{
	uint32_t data = 0xffffffff;
	if (!machine().side_effects_disabled() && (m_vme_cycle || !BIT(m_enable, 16 + 13) || !dvma(0x00f00000 | (offset << 2), BIT(offset, 11, 7), false, data, mem_mask)))
		m_vme->berr_w(0);
	return data;
}

void sun3x_state::vme_dvma_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (m_vme_cycle || !BIT(m_enable, 16 + 13) || !dvma(0x00f00000 | (offset << 2), BIT(offset, 11, 7), true, data, mem_mask))
		m_vme->berr_w(0);
}

template <unsigned L> void sun3x_state::vme_irq_w(int state)
{
	if (!state)
		m_vme_irq |= 1U << L;
	else
		m_vme_irq &= ~(1U << L);
	set_irq(L, BIT(m_onboard_irq, L));
}

// interrupts from the CPU board, other than the 8530s', are autovectored, and they
// come before a card's at the same level, as on the Sun-3 (inferred)
uint8_t sun3x_state::vme_iack_r(offs_t offset)
{
	unsigned const level = offset >> 1;
	// The 8530s give their own vectors: SunOS 4.1.1 fills in eight for each on
	// this machine, and uses the autovector on the 3/80.  Which one comes first,
	// and the autovector when neither gives one (WR9 NV), are inferred.
	if (level == 6 && BIT(m_onboard_irq, 6) && !machine().side_effects_disabled())
	{
		for (z80scc_device *const scc : { m_scc1.target(), m_scc2.target() })
		{
			int const vector = scc->m1_r();
			if (vector >= 0)
				return uint8_t(vector);
		}
	}
	if (machine().side_effects_disabled() || BIT(m_onboard_irq, level) || !BIT(m_vme_irq, level))
		return m68000_base_device::autovector(level);

	uint32_t const vector = m_vme->space(vme::IACK).read_dword(level << 1);
	if (!m_vme->iackin_r())
	{
		m_vme->iackout_w(1);
		return 0x18;    // spurious interrupt
	}
	return uint8_t(vector);
}

void sun3x_state::sun3_460_cpu_space_map(address_map &map)
{
	map(0xfffffff0, 0xffffffff).r(FUNC(sun3x_state::vme_iack_r));
}

// The RESET instruction resets the VME cards.  The memory boards aren't on
// VME and keep going: the PROM has its stack there.
void sun3x_state::cpu_reset_w(int state)
{
	if (!state)
		return;
	ie_ctrl_w(0);
	for (device_t &slot : m_vme->subdevices())
	{
		device_slot_interface *const intf = dynamic_cast<device_slot_interface *>(&slot);
		device_t *const card = intf ? intf->get_card_device() : nullptr;
		if (card && !dynamic_cast<vme_sun3_mem_device_base *>(card))
			card->reset();
	}
}

TIMER_DEVICE_CALLBACK_MEMBER(sun3x_state::sun380_timer)
{
	rtc_irq_w(1);
	rtc_irq_w(0);
}

/* Input ports */
static INPUT_PORTS_START( sun3x )
INPUT_PORTS_END

static INPUT_PORTS_START( sun3_460 )
	PORT_START("diagsw")
	PORT_DIPNAME(0x01, 0x00, "Diagnostic Switch")
	PORT_DIPSETTING(0x00, "Normal")
	PORT_DIPSETTING(0x01, "Diagnostic")
INPUT_PORTS_END


// The PROMs write the diagnostic register as a byte at 61000800; as on the
// Sun-3, a 0 lights the LED.
void sun3x_state::update_leds()
{
	for (int i = 0; i < 8; i++)
		m_leds[i] = BIT(~m_diag, 24 + i);
}

void sun3x_state::machine_start()
{
	save_item(NAME(m_enable));
	save_item(NAME(m_buserr));
	save_item(NAME(m_diag));
	save_item(NAME(m_irqctrl));
	save_item(NAME(m_memreg));
	save_item(NAME(m_memerraddr));
	save_item(NAME(m_iommu));
	save_item(NAME(m_bInBusErr));
	save_item(NAME(m_scsi_irq));
	save_item(NAME(m_lance_irq));
	save_item(NAME(m_video_irq));
	save_item(NAME(m_lpt_irq));
	save_item(NAME(m_fdc_irq));
	save_item(NAME(m_scc_irq));
	save_item(NAME(m_fdc_vector));
	save_item(NAME(m_ecc_control));
	save_item(NAME(m_ecc_ce));
	save_item(NAME(m_ecc_irq));
	save_item(NAME(m_rtc_irq));
	save_item(NAME(m_clk5));
	save_item(NAME(m_clk7));
	save_item(NAME(m_onboard_irq));
	save_item(NAME(m_vme_irq));

	if (m_vme)
	{
		m_membus->space(AS_PROGRAM).specific(m_mem);
		m_devbus->space(AS_PROGRAM).specific(m_dev);
		save_item(NAME(m_cache_tag));
		save_item(NAME(m_cache_data));
		save_item(NAME(m_copy_line));
		save_item(NAME(m_iocache_tag));
		save_item(NAME(m_iocache_data));
		save_item(NAME(m_iocache_high));
		save_item(NAME(m_ie_ctrl));
		save_item(NAME(m_ie_int));
		save_item(NAME(m_ie_err));
		save_item(NAME(m_vme_latch));

		for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3b, vme::AM_3d, vme::AM_3e, vme::AM_3f,
				vme::AM_09, vme::AM_0a, vme::AM_0b, vme::AM_0d, vme::AM_0e, vme::AM_0f })
			m_vme->space(am).install_readwrite_handler(0x0, 0xfffff,
					read32s_delegate(*this, FUNC(sun3x_state::vme_dvma_r)), write32s_delegate(*this, FUNC(sun3x_state::vme_dvma_w)));
	}

	if (m_ram)
	{
		// in words; reads go straight to the memory
		uint32_t left = m_ram->size() / 4, start = 0;
		for (unsigned bank = 0; bank < 4; bank++)
		{
			uint32_t const size = std::min<uint32_t>(left, (left > (4 - bank) * 0x100000) ? 0x400000 : 0x100000);
			m_bank_size[bank] = size;
			m_bank_start[bank] = start;
			if (size)
			{
				offs_t const base = bank << 24;
				m_maincpu->space(AS_PROGRAM).install_rom(base, base + size * 4 - 1, 0x00ffffff ^ (size * 4 - 1), m_ram->pointer() + start * 4);
			}
			start += size;
			left -= size;
		}
	}
}

void sun3x_state::machine_reset()
{
	uint8_t* user1 = memregion("user1")->base();

	if (m_ram)
		memcpy(m_ram->pointer(), user1, 0x10000);
	else
	{
		// The CPU gets its reset vector from the PROM, which then runs at
		// its own address.  It's left here until the PROM enables the
		// first memory board, which takes its place.
		m_membus->space(AS_PROGRAM).install_rom(0x00000000, 0x0001ffff, user1);
	}

	memset(m_iommu, 0, sizeof(m_iommu));

	m_enable = 0;
	m_buserr = 0;
	m_diag = 0;
	update_leds();
	m_irqctrl = 0;
	m_memreg = 0;
	m_memerraddr = 0;
	m_bInBusErr = false;
	m_fdc_vector = 0;
	m_lpt_irq = false;

	m_ecc_control = 0;
	m_ecc_irq = m_clk5 = m_clk7 = false;

	if (m_edlc)
		ie_ctrl_w(0);

	idprom_mac();
}

// The PROM and the OS take the Ethernet address from the IDPROM (bytes 2-7,
// with byte 15 the XOR checksum of bytes 0-14): on the 3/80 that is the
// clock chip's RAM from 0x7d8, on the 3/4xx a PROM of its own.  As on the
// Sun-3 (sun3.cpp), a "mac" in the machine's network configuration
// replaces the IDPROM's, so several emulated machines can share a network
// with the stock IDPROM.  The configuration is loaded before the first
// reset; with none, the interface's address is still all zeros and the
// IDPROM is left alone.  On the 3/80 the new address is kept in the clock
// chip's RAM, as if set from the PROM monitor.  The 3/4xx's is a 32-bit
// region, kept in host byte order.
void sun3x_state::idprom_mac()
{
	device_network_interface *nic = nullptr;
	if (m_lance.found())
		nic = m_lance.target();
	else if (m_edlc.found())
		nic = m_edlc.target();
	if (!nic || (!m_timekpr && !m_idprom))
		return;

	auto const &mac = nic->get_mac();
	if (std::all_of(mac.begin(), mac.end(), [] (u8 b) { return b == 0; }))
		return;

	u8 id[16];
	for (int i = 0; i < 16; i++)
		id[i] = m_timekpr ? m_timekpr->read(0x7d8 + i) : m_idprom->base()[BYTE4_XOR_BE(i)];
	std::copy(mac.begin(), mac.end(), &id[2]);
	u8 sum = 0;
	for (int i = 0; i < 15; i++)
		sum ^= id[i];
	id[15] = sum;
	for (int i = 0; i < 16; i++)
	{
		if (m_timekpr)
			m_timekpr->write(0x7d8 + i, id[i]);
		else
			m_idprom->base()[BYTE4_XOR_BE(i)] = id[i];
	}
}

// the 32 MB 501-1254 doesn't work with the 3400 CPU (Field Engineer Handbook
// Vol 1, 800-4006-04, CPU-44)
static void sun3_460_mem_cards(device_slot_interface &device)
{
	vme_cards(device);
	device.option_add("mem8", VME_SUN3_ECC8);
	device.option_add("mem16", VME_SUN3_ECC16);
}

static void sun_floppies(device_slot_interface &device)
{
	device.option_add("35hd", FLOPPY_35_HD);
}

// the keyboard and mouse on one 8530 and ttya and ttyb on the other, the same
// on both boards
void sun3x_state::serial(machine_config &config)
{
	SCC8530(config, m_scc1, 4.9152_MHz_XTAL);
	m_scc1->out_int_callback().set([this] (int state) { m_scc_irq = (m_scc_irq & ~0x01) | (state ? 0x01 : 0x00); update_irq6(); });
	m_scc1->out_txda_callback().set(KEYBOARD_TAG, FUNC(sun_keyboard_port_device::write_txd));
	m_scc1->out_txdb_callback().set(MOUSE_TAG, FUNC(sun_mouse_port_device::write_txd));

	SUNKBD_PORT(config, KEYBOARD_TAG, default_sun_keyboard_devices, "type3hle").rxd_handler().set(m_scc1, FUNC(z80scc_device::rxa_w));
	SUNMOUSE_PORT(config, MOUSE_TAG, default_sun_mouse_devices, "hle1200").rxd_handler().set(m_scc1, FUNC(z80scc_device::rxb_w));

	SCC8530(config, m_scc2, 4.9152_MHz_XTAL);
	m_scc2->out_int_callback().set([this] (int state) { m_scc_irq = (m_scc_irq & ~0x02) | (state ? 0x02 : 0x00); update_irq6(); });
	m_scc2->out_txda_callback().set(RS232A_TAG, FUNC(rs232_port_device::write_txd));
	m_scc2->out_txdb_callback().set(RS232B_TAG, FUNC(rs232_port_device::write_txd));

	rs232_port_device &rs232a(RS232_PORT(config, RS232A_TAG, default_rs232_devices, nullptr));
	rs232a.rxd_handler().set(m_scc2, FUNC(z80scc_device::rxa_w));
	rs232a.dcd_handler().set(m_scc2, FUNC(z80scc_device::dcda_w));
	rs232a.cts_handler().set(m_scc2, FUNC(z80scc_device::ctsa_w));

	rs232_port_device &rs232b(RS232_PORT(config, RS232B_TAG, default_rs232_devices, nullptr));
	rs232b.rxd_handler().set(m_scc2, FUNC(z80scc_device::rxb_w));
	rs232b.dcd_handler().set(m_scc2, FUNC(z80scc_device::dcdb_w));
	rs232b.cts_handler().set(m_scc2, FUNC(z80scc_device::ctsb_w));
}

void sun3x_state::sun3_80(machine_config &config)
{
	/* basic machine hardware */
	M68030(config, m_maincpu, 20000000);
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3x_state::sun3_80_mem);
	m_maincpu->set_addrmap(m68000_base_device::AS_CPU_SPACE, &sun3x_state::sun3_80_cpu_space_map);

	M48T02(config, TIMEKEEPER_TAG);

	serial(config);

	auto &scsi(NSCSI_BUS(config, "scsibus"));
	NSCSI_CONNECTOR(config, "scsibus:0", sun_scsi_devices, "harddisk"); // the PROM's and SunOS's sd0
	NSCSI_CONNECTOR(config, "scsibus:1", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:2", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:3", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:4", sun_scsi_devices, "tape");
	NSCSI_CONNECTOR(config, "scsibus:5", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:6", sun_scsi_devices, "cdrom");

	// the PROM's clock conversion factor, 4, is for 15 to 20 MHz
	NCR53C90(config, m_esp, 20'000'000);
	m_esp->irq_handler_cb().set(m_dma, FUNC(sun_dma_device::scsi_irq_w));
	m_esp->drq_handler_cb().set(m_dma, FUNC(sun_dma_device::scsi_drq_w));
	scsi.set_external_device(7, m_esp);

	SUN_DMA(config, m_dma);
	m_dma->irq_cb().set([this] (int state) { m_scsi_irq = state; update_irq1_3(); });
	m_dma->scsi_reset_cb().set(FUNC(sun3x_state::esp_reset_w));
	m_dma->scsi_dma_r_cb().set(m_esp, FUNC(ncr53c90_device::dma_r));
	m_dma->scsi_dma_w_cb().set(m_esp, FUNC(ncr53c90_device::dma_w));
	m_dma->mem_r_cb().set(FUNC(sun3x_state::scsi_dma_r));
	m_dma->mem_w_cb().set(FUNC(sun3x_state::scsi_dma_w));

	AM7990(config, m_lance, 10'000'000); // clock is a guess
	m_lance->intr_out().set([this] (int state) { m_lance_irq = !state; update_irq1_3(); });
	m_lance->dma_in().set(FUNC(sun3x_state::lance_dma_r));
	m_lance->dma_out().set(FUNC(sun3x_state::lance_dma_w));

	PC_LPT(config, m_lpt).irq_handler().set(FUNC(sun3x_state::lpt_irq_w));

	I82072(config, m_fdc, 24'000'000);
	m_fdc->set_ready_line_connected(false);
	m_fdc->intrq_wr_callback().set([this] (int state) { m_fdc_irq = state; update_irq6(); });
	FLOPPY_CONNECTOR(config, "fdc:0", sun_floppies, "35hd", floppy_image_device::default_pc_floppy_formats);

	// the timekeeper has no interrupt output, so 3/80 includes a dedicated timer circuit
	TIMER(config, "timer").configure_periodic(FUNC(sun3x_state::sun380_timer), attotime::from_hz(100));

	RAM(config, m_ram).set_default_size("16M").set_extra_options("4M,8M,12M,40M");

	// The frame buffer is a board on the P4 connector, at the 3/60's offsets
	// (SunOS 4.1.1, sys/sun3x/conf/GENERIC).  The boards are Sun's for both
	// machines, with another rear panel for this one (Field Engineer Handbook
	// Vol 1, VID/GRA-34 to 39).
	sun3e_pbus_slot_device &p4(SUN3E_PBUS_SLOT(config, "p4", 0, m_maincpu, AS_PROGRAM, sun3_p4_cards, "bwtwo"));
	p4.set_video_base(0x50000000);
	// the slot passes no address; with the MMU on, the CPU reports the logical one
	p4.buserr().set([this] (int state) { if (state && !machine().side_effects_disabled()) bus_error(0x20000000, 0x50000000, false); });
	p4.vint().set([this] (int state) { m_video_irq = state; update_irq4(); });
	config.set_default_layout(layout_sunleds);
}

void sun3x_state::sun3_460(machine_config &config)
{
	/* basic machine hardware */
	M68030(config, m_maincpu, 33000000);
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3x_state::sun3_460_mem);

	m_maincpu->set_addrmap(m68000_base_device::AS_CPU_SPACE, &sun3x_state::sun3_460_cpu_space_map);
	m_maincpu->reset_cb().set(FUNC(sun3x_state::cpu_reset_w));

	ADDRESS_MAP_BANK(config, m_membus).set_map(&sun3x_state::sun3_460_memory).set_options(ENDIANNESS_BIG, 32, 30);
	ADDRESS_MAP_BANK(config, m_devbus).set_map(&sun3x_state::sun3_460_devices).set_options(ENDIANNESS_BIG, 32, 32);

	VME(config, m_vme);
	m_vme->berr().set([this] (int state) { if (!state && m_vme_cycle) m_vme_berr = true; });
	m_vme->bto().set([this] (int state) { if (!state && m_vme_cycle) m_vme_bto = true; });
	m_vme->irq<1>().set(FUNC(sun3x_state::vme_irq_w<1>));
	m_vme->irq<2>().set(FUNC(sun3x_state::vme_irq_w<2>));
	m_vme->irq<3>().set(FUNC(sun3x_state::vme_irq_w<3>));
	m_vme->irq<4>().set(FUNC(sun3x_state::vme_irq_w<4>));
	m_vme->irq<5>().set(FUNC(sun3x_state::vme_irq_w<5>));
	m_vme->irq<6>().set(FUNC(sun3x_state::vme_irq_w<6>));
	m_vme->irq<7>().set(FUNC(sun3x_state::vme_irq_w<7>));

	// The CPU takes slots 1 and 2 of 12.  The first memory board goes in slot
	// 6 and further ones in slots 5, 4 and 3 (Field Engineer Handbook Vol 1,
	// SLOT-50).  The SCSI board has slot 7, as in the 3/260.
	for (unsigned i = 7; i <= 12; i++)
		VME_SLOT(config, util::string_format("vme:slot%u", i).c_str(), vme_cards, (i == 7) ? "sun_si" : nullptr, false);
	ADDRESS_MAP_BANK(config, "eccregs").set_map(&sun3x_state::sun3_460_ecc_regs).set_options(ENDIANNESS_BIG, 32, 32, 0x01000000);
	for (unsigned board = 0; board < 4; board++)
	{
		vme_slot_device &slot(VME_SLOT(config, util::string_format("vme:slot%u", 6 - board).c_str(), sun3_460_mem_cards, board ? nullptr : "mem8"));
		vme_sun3_ecc_mem_device_base::set_board_number(slot, board);
		for (char const *const option : { "mem8", "mem16" })
		{
			slot.set_option_machine_config(option,
					[this, board] (device_t *device)
					{
						vme_sun3_ecc_mem_device_base &mem(downcast<vme_sun3_ecc_mem_device_base &>(*device));
						mem.set_memory_space(":membus", AS_PROGRAM);
						mem.set_device_space(":eccregs", AS_PROGRAM);
						mem.buserr().set([this] (int state) { if (state && !machine().side_effects_disabled()) m_mem_timeout = true; });
						mem.ce().set(
								[this, board] (int state)
								{
									m_ecc_ce = (m_ecc_ce & ~(1U << board)) | (state ? (1U << board) : 0);
									update_ecc_error();
								});
						mem.ue().set(
								[this] (int state)
								{
									if (state)
									{
										m_ecc_control |= 0x02;
										update_ecc_error();
									}
								});
					});
		}
	}

	I82586(config, m_edlc, 16_MHz_XTAL / 2);    // as on the 3/2xx
	m_edlc->set_addrmap(0, &sun3x_state::ie_map);
	m_edlc->out_irq_cb().set([this] (int state) { m_ie_int = state; update_irq1_3(); });

	ICM7170(config, "rtc", 32768).irq().set(FUNC(sun3x_state::rtc_irq_w));
	subdevice<icm7170_device>("rtc")->set_epoch(1968);   // Sun counts the year register from 1968
	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0);

	serial(config);

	sun3e_pbus_slot_device &p4(SUN3E_PBUS_SLOT(config, "p4", 0, m_devbus, AS_PROGRAM, sun3_p4_cards, "bwtwo"));
	p4.set_video_base(0x50000000);
	// the slot passes no address; with the MMU on, the CPU reports the logical one
	p4.buserr().set([this] (int state) { if (state && !machine().side_effects_disabled()) bus_error(0x20000000, 0x50000000, false); });
	p4.vint().set([this] (int state) { m_video_irq = state; update_irq4(); });
	config.set_default_layout(layout_sunleds);
}

/* ROM definition */

ROM_START( sun3_80 )
	ROM_REGION32_BE( 0x20000, "user1", ROMREGION_ERASEFF )
/*
Sun 3/80 V1.0 Bootprom
Sun 3/80 V2.2 Bootprom
Sun 3/80 V2.3 Bootprom
Sun 3/80 V2.9.2 Bootprom
Sun 3/80 V3.0 Bootprom
Sun 3/80 V3.0.2 Bootprom
Sun 3/80 V3.0.3 Bootprom
*/
	ROM_SYSTEM_BIOS(0, "rev303", "Rev 3.0.3")
	ROMX_LOAD( "sun3_80_v3.0.3", 0x0000, 0x20000, CRC(8f983115) SHA1(e4be2dcbb29fc5c60ed9d838ab241c634fdd24e5), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rev302", "Rev 3.0.2")
	ROMX_LOAD( "sun3_80_v3.0.2", 0x0000, 0x20000, CRC(c09a3592) SHA1(830187dfe58e65289533717a797d2c42da86ac4e), ROM_BIOS(1))
	ROM_SYSTEM_BIOS(2, "rev30", "Rev 3.0")
	ROMX_LOAD( "sun3_80_v3.0",   0x0000, 0x20000, CRC(47e3b012) SHA1(1e045b6f542aaf7808d6567c28a9e734a8c5d815), ROM_BIOS(2))
	ROM_SYSTEM_BIOS(3, "rev292", "Rev 2.9.2")
	ROMX_LOAD( "sun3_80_v2.9.2", 0x0000, 0x20000, CRC(32bcf711) SHA1(7ecd4a0d0988c1d1d53fd79ac16c8456ed73ace1), ROM_BIOS(3))

	// default NVRAM: includes valid settings for console on framebuffer, boot from SCSI disk, Ethernet ID, more
	ROM_REGION( 0x800, TIMEKEEPER_TAG, 0 )
	ROM_LOAD( "timekpr_380.bin", 0x000000, 0x000800, CRC(e76f1aae) SHA1(8e7c36e3928887a94a8133e8416ee4126c31edd7) )
ROM_END

ROM_START( sun3_460 )
	ROM_REGION32_BE( 0x20000, "user1", ROMREGION_ERASEFF )
/*
Sun 3/460/480 V1.2.3 Bootprom
Sun 3/460/480 V2.9.1 Bootprom (2 Files, one for odd and one for even addresses)
Sun 3/460/480 V2.9.2 Bootprom
Sun 3/460/480 V2.9.3 Bootprom
Sun 3/460/480 V3.0 Bootprom (2 Files, one for odd and one for even addresses)
*/
	ROM_SYSTEM_BIOS(0, "rev30", "Rev 3.0")
	ROMX_LOAD( "3_400_l.300", 0x00000, 0x10000, CRC(1312a04b) SHA1(6c3b67ba3567991897a48fe20f589ebbfcf0a35d), ROM_BIOS(0))
	ROMX_LOAD( "3_400_h.300", 0x10000, 0x10000, CRC(8d688672) SHA1(a5593844ce6af6c4f7f39bb653dc8f964b73b095), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "rev293", "Rev 2.9.3")
	ROMX_LOAD( "3_400_l.293", 0x00000, 0x10000, CRC(b6dd3468) SHA1(159f62bda2f2358fdff9c7bf9a0d3ed959470b21), ROM_BIOS(1))
	ROMX_LOAD( "3_400_h.293", 0x10000, 0x10000, CRC(f7a4ba92) SHA1(0560035a139234e39ee011d83fd9dba51ce4be40), ROM_BIOS(1))
	ROM_SYSTEM_BIOS(2, "rev291", "Rev 2.9.1")
	ROMX_LOAD( "sun3_460_v2.9.1_0", 0x00000, 0x10000, CRC(d62dbf09) SHA1(4a6b5fd7840b44fe93c9058a8973d8dd3c9f7d24), ROM_BIOS(2))
	ROMX_LOAD( "sun3_460_v2.9.1_1", 0x10000, 0x10000, CRC(3b5a5942) SHA1(ed6250e3c07d7cb62d4dd517a8637c8d37e16dc5), ROM_BIOS(2))

	// not a dump: format 1, machine 41 (3/4xx), Ethernet address, date, serial
	// number and checksum, laid out as in SunOS 4.1.1's mon/idprom.h
	ROM_REGION32_BE( 0x20, "idprom", ROMREGION_ERASE00 )
	ROM_FILL( 0x00, 1, 0x01 )
	ROM_FILL( 0x01, 1, 0x41 )
	ROM_FILL( 0x02, 1, 0x08 )
	ROM_FILL( 0x04, 1, 0x20 )
	ROM_FILL( 0x05, 1, 0x03 )
	ROM_FILL( 0x06, 1, 0x04 )
	ROM_FILL( 0x07, 1, 0x60 )
	ROM_FILL( 0x0d, 1, 0x04 )
	ROM_FILL( 0x0e, 1, 0x60 )
	ROM_FILL( 0x0f, 1, 0x6b )
ROM_END

} // anonymous namespace


/* Driver */

//    YEAR  NAME      PARENT  COMPAT  MACHINE   INPUT     CLASS        INIT        COMPANY             FULLNAME             FLAGS
COMP( 1989, sun3_80,  0,      0,      sun3_80,  sun3x,    sun3x_state, empty_init, "Sun Microsystems", "Sun 3/80",          MACHINE_SUPPORTS_SAVE ) // Hydra
COMP( 1989, sun3_460, 0,      0,      sun3_460, sun3_460, sun3x_state, empty_init, "Sun Microsystems", "Sun 3/460/470/480", MACHINE_SUPPORTS_SAVE ) // Pegasus
