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
#include "cpu/m68000/m68030.h"
#include "imagedev/floppy.h"
#include "machine/am79c90.h"
#include "machine/bankdev.h"
#include "machine/icm7170.h"
#include "machine/ncr53c90.h"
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
		m_fdc(*this, FDC_TAG),
		m_floppy_connector(*this, FLOPPY_CONN_TAG),
		m_ram(*this, RAM_TAG),
		m_lpt(*this, "lpt"),
		m_leds(*this, "led%u", 0U)
	{ }

	void sun3_80(machine_config &config);
	void sun3_460(machine_config &config);

private:
	void serial(machine_config &config) ATTR_COLD;

	required_device<cpu_device> m_maincpu;
	required_device<z80scc_device> m_scc1;
	required_device<z80scc_device> m_scc2;
	optional_device<ncr53c90_device> m_esp;
	optional_device<sun_dma_device> m_dma;
	optional_device<am7990_device> m_lance;
	optional_device<i82072_device> m_fdc;
	optional_device<floppy_connector> m_floppy_connector;
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void update_leds();

	optional_device<ram_device> m_ram;  // the 3/80's SIMMs
	optional_device<pc_lpt_device> m_lpt;
	output_finder<8> m_leds;    // the CPU board's diagnostic LEDs, by register bit

	uint32_t enable_r();
	void enable_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t buserr_r();
	void buserr_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t diag_r();
	void diag_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	void lpt_irq_w(int state);
	void lpt_irq_clear_w(uint8_t data);
	uint32_t printer_r();
	void printer_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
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
	uint32_t cause_buserr_r();
	void cause_buserr_w(uint32_t data);
	uint32_t *ram_word(offs_t offset);
	uint32_t ram_r(offs_t offset);
	void ramwrite_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0);
	uint32_t fpa_r();
	uint32_t p4id_r();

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

	void sun3_460_mem(address_map &map) ATTR_COLD;
	void sun3_80_mem(address_map &map) ATTR_COLD;

	uint32_t m_enable = 0, m_buserr = 0, m_diag = 0, m_printer = 0, m_irqctrl = 0, m_memreg = 0, m_memerraddr = 0;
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

void sun3x_state::sun3_460_mem(address_map &map)
{
	// main memory is on the ECC boards, which put themselves here
	map(0x00000000, 0x3fffffff).rw(FUNC(sun3x_state::cause_buserr_r), FUNC(sun3x_state::cause_buserr_w));
	map(0x50300000, 0x50300003).r(FUNC(sun3x_state::p4id_r));
	map(0x50400000, 0x504fffff).ram();
	map(0x5c000f14, 0x5c000f17).r(FUNC(sun3x_state::fpa_r));
	map(0x60000000, 0x60001fff).rw(FUNC(sun3x_state::iommu_r), FUNC(sun3x_state::iommu_w));
	map(0x61000000, 0x61000003).rw(FUNC(sun3x_state::enable_r), FUNC(sun3x_state::enable_w));
	map(0x61000400, 0x61000403).rw(FUNC(sun3x_state::buserr_r), FUNC(sun3x_state::buserr_w));
	map(0x61000800, 0x61000803).rw(FUNC(sun3x_state::diag_r), FUNC(sun3x_state::diag_w));
	map(0x61001000, 0x61001003).rw(FUNC(sun3x_state::ecc_control_r), FUNC(sun3x_state::ecc_control_w));
	map(0x61001004, 0x61001007).rw(FUNC(sun3x_state::ecc_address_r), FUNC(sun3x_state::ecc_address_w));
	map(0x61001400, 0x61001403).rw(FUNC(sun3x_state::irqctrl_r), FUNC(sun3x_state::irqctrl_w));
	map(0x62000000, 0x6200000f).rw(m_scc1, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x62002000, 0x6200200f).rw(m_scc2, FUNC(z80scc_device::ab_dc_r), FUNC(z80scc_device::ab_dc_w)).umask32(0xff00ff00);
	map(0x63000000, 0x6301ffff).rom().region("user1", 0);
	map(0x64002000, 0x64002011).rw("rtc", FUNC(icm7170_device::read), FUNC(icm7170_device::write));
	map(0x6a000000, 0x6affffff).m("eccregs", FUNC(address_map_bank_device::amap32));
	map(0x6f00003c, 0x6f00003f).rw(FUNC(sun3x_state::printer_r), FUNC(sun3x_state::printer_w));
	map(0xfefe0000, 0xfeffffff).rom().region("user1", 0);
}

// the ECC boards' registers, 0x40 bytes a board at the same offset as in the
// Sun-3's device space; there's no answer from a board that isn't there
void sun3x_state::sun3_460_ecc_regs(address_map &map)
{
	map(0x00000000, 0x00ffffff).rw(FUNC(sun3x_state::cause_buserr_r), FUNC(sun3x_state::cause_buserr_w));
}

uint32_t sun3x_state::p4id_r()
{
	return (1<<24); // 0 = hires bw2 1600x1280, 1 = bw2 1152x900, 0x45 is "Ibis" color, blt 0x68 is "Lego" color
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

uint32_t sun3x_state::enable_r()
{
	return m_enable;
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

uint32_t sun3x_state::printer_r()
{
	return m_printer;
}

void sun3x_state::printer_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
//  printf("sun3x: %08x to printer (mask %08x)\n", data, mem_mask);
	COMBINE_DATA(&m_printer);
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
	m_maincpu->set_input_line(M68K_IRQ_1, (all && (BIT(m_irqctrl, 25) || m_lpt_irq)) ? ASSERT_LINE : CLEAR_LINE);
	m_maincpu->set_input_line(M68K_IRQ_2, (all && (BIT(m_irqctrl, 26) || m_scsi_irq)) ? ASSERT_LINE : CLEAR_LINE);
	m_maincpu->set_input_line(M68K_IRQ_3, (all && (BIT(m_irqctrl, 27) || m_lance_irq)) ? ASSERT_LINE : CLEAR_LINE);
}

// the frame buffer's retrace interrupt; a P4 board holds it until it is
// cleared there (P4 Bus Specification 1.0)
void sun3x_state::update_irq4()
{
	m_maincpu->set_input_line(M68K_IRQ_4, (BIT(m_irqctrl, 24) && BIT(m_irqctrl, 28) && m_video_irq) ? ASSERT_LINE : CLEAR_LINE);
}

// the two 8530s, and the 3/80's floppy controller
void sun3x_state::update_irq6()
{
	m_maincpu->set_input_line(M68K_IRQ_6, (BIT(m_irqctrl, 24) && (m_scc_irq || m_fdc_irq)) ? ASSERT_LINE : CLEAR_LINE);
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

// A fault should give the LANCE a memory error (MERR); am79c90 has no input
// for that yet
uint16_t sun3x_state::lance_dma_r(offs_t offset, uint16_t mem_mask)
{
	return iommu_translate(offset, false) ? m_maincpu->space(AS_PROGRAM).read_word(offset, mem_mask) : 0xffff;
}

void sun3x_state::lance_dma_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	if (iommu_translate(offset, true))
		m_maincpu->space(AS_PROGRAM).write_word(offset, data, mem_mask);
}

void sun3x_state::esp_reset_w(int state)
{
	if (state)
		m_esp->reset();
}

uint32_t sun3x_state::fpa_r()
{
	m_buserr |= 0x04000000;
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, ASSERT_LINE);
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, CLEAR_LINE);
	return 0xffffffff;
}

uint32_t sun3x_state::cause_buserr_r()
{
	if (machine().side_effects_disabled())
		return 0xffffffff;

	m_buserr |= 0x20000000;
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, ASSERT_LINE);
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, CLEAR_LINE);
	return 0xffffffff;
}

void sun3x_state::cause_buserr_w(uint32_t data)
{
	m_buserr |= 0x20000000;
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, ASSERT_LINE);
	m_maincpu->set_input_line(M68K_LINE_BUSERROR, CLEAR_LINE);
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
	m_maincpu->set_input_line(M68K_IRQ_5, (all && m_clk5) ? ASSERT_LINE : CLEAR_LINE);
	m_maincpu->set_input_line(M68K_IRQ_7, (all && (m_clk7 || m_ecc_irq)) ? ASSERT_LINE : CLEAR_LINE);
}

// memory error control register:
//  0  CE, correctable error: a board has one latched, and bit 4 is set
//  1  UE, uncorrectable error
//  2  write back error, 3  write back timeout (the cache; not emulated)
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

TIMER_DEVICE_CALLBACK_MEMBER(sun3x_state::sun380_timer)
{
	rtc_irq_w(1);
	rtc_irq_w(0);
}

/* Input ports */
static INPUT_PORTS_START( sun3x )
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
	save_item(NAME(m_printer));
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
		m_maincpu->space(AS_PROGRAM).install_rom(0x00000000, 0x0001ffff, user1);
	}

	memset(m_iommu, 0, sizeof(m_iommu));

	m_enable = 0;
	m_buserr = 0;
	m_diag = 0;
	update_leds();
	m_printer = 0;
	m_irqctrl = 0;
	m_memreg = 0;
	m_memerraddr = 0;
	m_bInBusErr = false;
	m_fdc_vector = 0;
	m_lpt_irq = false;

	m_ecc_control = 0;
	m_ecc_irq = m_clk5 = m_clk7 = false;
}

// the 32 MB 501-1254 doesn't work with the 3400 CPU (Field Engineer Handbook
// Vol 1, 800-4006-04, CPU-44)
static void sun3_460_mem_cards(device_slot_interface &device)
{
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
	p4.buserr().set([this] (int state) { if (state) cause_buserr_r(); });
	p4.vint().set([this] (int state) { m_video_irq = state; update_irq4(); });
	config.set_default_layout(layout_sunleds);
}

void sun3x_state::sun3_460(machine_config &config)
{
	/* basic machine hardware */
	M68030(config, m_maincpu, 33000000);
	m_maincpu->set_addrmap(AS_PROGRAM, &sun3x_state::sun3_460_mem);

	// The first memory board goes in slot 6 and further ones in slots 5, 4 and
	// 3; the CPU takes slots 1 and 2 (Field Engineer Handbook Vol 1, SLOT-50).
	// The other slots are still to do.
	VME(config, "vme");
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
						mem.set_memory_space(":maincpu", AS_PROGRAM);
						mem.set_device_space(":eccregs", AS_PROGRAM);
						mem.buserr().set([this] (int state) { if (state) cause_buserr_r(); });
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

	ICM7170(config, "rtc", 32768).irq().set(FUNC(sun3x_state::rtc_irq_w));
	subdevice<icm7170_device>("rtc")->set_epoch(1968);   // Sun counts the year register from 1968

	serial(config);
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
	ROM_SYSTEM_BIOS(1, "rev291", "Rev 2.9.1")
	ROMX_LOAD( "sun3_460_v2.9.1_0", 0x00000, 0x10000, CRC(d62dbf09) SHA1(4a6b5fd7840b44fe93c9058a8973d8dd3c9f7d24), ROM_BIOS(1))
	ROMX_LOAD( "sun3_460_v2.9.1_1", 0x10000, 0x10000, CRC(3b5a5942) SHA1(ed6250e3c07d7cb62d4dd517a8637c8d37e16dc5), ROM_BIOS(1))
ROM_END

} // anonymous namespace


/* Driver */

//    YEAR  NAME      PARENT  COMPAT  MACHINE   INPUT  CLASS        INIT        COMPANY             FULLNAME             FLAGS
COMP( 1989, sun3_80,  0,      0,      sun3_80,  sun3x, sun3x_state, empty_init, "Sun Microsystems", "Sun 3/80",          MACHINE_NOT_WORKING ) // Hydra
COMP( 1989, sun3_460, 0,      0,      sun3_460, sun3x, sun3x_state, empty_init, "Sun Microsystems", "Sun 3/460/470/480", MACHINE_NOT_WORKING ) // Pegasus
