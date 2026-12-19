// license:BSD-3-Clause
// copyright-holders:Miodrag Milanovic, Patrick Mackinlay

/*
 * This device emulates the Multibus Sun-1 CPU board, which consists of the
 * following key components:
 *
 *  - 68000 CPU @ 8/10MHz (or a 68010, a separate device here)
 *  - Sun-1 memory management unit
 *  - 256KiB RAM + up to 32KiB EPROM
 *  - Am9513 system timing controller
 *  - i8247/μPD7201 dual UART
 *
 * Sources:
 *  - Sun-1 System Reference Manual, Draft Version 1.0, July 27, 1982, Sun Microsystems, Inc.
 *  - Sun 68000 Board User's Manual, Revision B, February 1983, Sun Microsystems Inc.
 *
 * TODO:
 *  - second generation Sun-1.5 variant
 *  - variants from other companies
 *  - keyboard, mouse
 *  - jumpers
 */

/*
 * WIP:
 *  - bios 1: "t" enters CYB monitor
 *  - bios 6: top 3 bits of parallel register control tests
 */

#include "emu.h"
#include "sun1.h"

#include "bus/rs232/rs232.h"
#include "bus/sunpar/sunpar.h"
#include "cpu/m68000/m68000.h"
#include "cpu/m68000/m68010.h"
#include "machine/am9513.h"
#include "machine/clock.h"
#include "machine/sun1_mmu.h"
#include "machine/z80sio.h"

#define LOG_DOG (1U << 2)

//#define VERBOSE (LOG_GENERAL|LOG_DOG)
#include "logmacro.h"


namespace {

enum irq_mask : u8
{
	WATCHDOG = 0x80,
};

class multibus_sun1_device
	: public device_t
	, public device_multibus_interface
	, public m68000_device::mmu
{
public:
	multibus_sun1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: multibus_sun1_device(mconfig, MULTIBUS_SUN1, tag, owner, clock)
	{
	}

protected:
	multibus_sun1_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock)
		: device_t(mconfig, type, tag, owner, clock)
		, device_multibus_interface(mconfig, *this)
		, m_cpu(*this, "cpu")
		, m_mmu(*this, "mmu")
		, m_duart(*this, "duart")
		, m_stc(*this, "stc")
		, m_uart_clock(*this, "uart_clock")
		, m_j2kbd(*this, "j2kbd")
		, m_j2mouse(*this, "j2mouse")
		, m_j2conf(*this, "J2CONF")
		, m_memexp(*this, "MEMEXP")
		, m_boot(*this, "boot")
	{
	}

	// device_t implementation
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_config_complete() override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	void cpu_mem(address_map &map);

	// the processor and how it reaches the MMU differ between the 68000 and
	// 68010 boards
	virtual void add_cpu(machine_config &config);
	virtual address_space &physical() { return m_cpu->space(AS_PROGRAM); }
	virtual void mmu_enable(bool enable)
	{
		downcast<m68000_device &>(*m_cpu).set_current_mmu(enable ? static_cast<m68000_device::mmu *>(m_mmu.target()) : this);
	}
	virtual void mmu_error(int state);

	void prom0_w(u16 data);
	// J2: the keyboard on IN15-8, the mouse on IN7-0, with pull-ups, so an
	// empty plug reads ones (Sun-1 System Reference Manual 3.8); a pin
	// grounded at the connector reads 0 whatever is plugged in
	// the configuration pins are wired in a plug fitted in place of the
	// keyboard or mouse; each half reads the plug, or whatever is fitted
	u16 parallel_r()
	{
		u16 const conf = m_j2conf->read();
		u16 const kbd = m_j2kbd->get_card_device() ? u16(m_j2kbd->data_r()) << 8 : (conf & 0xff00);
		u16 const mouse = m_j2mouse->get_card_device() ? m_j2mouse->data_r() : (conf & 0x00ff);
		return kbd | mouse;
	}

	void watchdog_w(int state);
	template <unsigned N> void irq_w(int state);

	// m68000_device::mmu boot mode implementation
	virtual u16 read_program(offs_t logical, u16 mem_mask) override { return m_cpu_mem.read_word(logical, mem_mask); }
	virtual void write_program(offs_t logical, u16 data, u16 mem_mask) override { m_cpu_mem.write_word(logical, data, mem_mask); }
	virtual u16 read_data(offs_t logical, u16 mem_mask) override { return m_cpu_mem.read_word(logical, mem_mask); }
	virtual void write_data(offs_t logical, u16 data, u16 mem_mask) override { m_cpu_mem.write_word(logical, data, mem_mask); }
	virtual u16 read_cpu(offs_t logical, u16 mem_mask) override { return m_cpu_spc.read_word(logical, mem_mask); }
	virtual void set_super(bool super) override {}
	virtual bool translate(int spacenum, int intention, offs_t &address, address_space *&target_space) override {
		target_space = &m_cpu->space(spacenum);
		return true;
	}

	bool boot() const { return m_boot.entry().has_value(); }

	required_device<m68000_base_device> m_cpu;
	required_device<sun1_mmu_device> m_mmu;
	required_device<upd7201_device> m_duart;
	required_device<am9513_device> m_stc;
	required_device<clock_device> m_uart_clock;
	required_device<sun_par_port_device> m_j2kbd;
	required_device<sun_par_port_device> m_j2mouse;
	required_ioport m_j2conf;
	required_ioport m_memexp;

	memory_view m_boot;

	memory_access<24, 1, 0, ENDIANNESS_BIG>::specific m_cpu_mem;
	memory_access<24, 1, 0, ENDIANNESS_BIG>::specific m_cpu_spc;

	u8 m_irq;
	bool m_watchdog;
	bool m_parity;
	bool m_aj;

	std::unique_ptr<u16[]> m_expansion;    // the memory expansion boards
	bool m_expansion_installed;
};

void multibus_sun1_device::device_start()
{
	save_item(NAME(m_irq));
	save_item(NAME(m_watchdog));
	save_item(NAME(m_parity));

	physical().specific(m_cpu_mem);
	m_cpu->space(m68000_base_device::AS_CPU_SPACE).specific(m_cpu_spc);

	// room for two memory expansion boards, 768K each
	m_expansion = std::make_unique<u16[]>(0x180000 / 2);
	save_pointer(NAME(m_expansion), 0x180000 / 2);
	m_expansion_installed = false;

	m_irq = 0;
}

void multibus_sun1_device::device_reset()
{
	// HACK: configure oscillator, divisor and watchdog type to match selected
	// firmware until more accurate board type/configuration can be determined
	XTAL oscillator = 16_MHz_XTAL;
	unsigned divisor = 4;
	m_watchdog = false;
	m_aj = false;

	switch (system_bios())
	{
	case 1:
	case 2:
		break;
	case 3:
		divisor = 2;
		break;
	case 4:
	case 5:
		oscillator = 19.6608_MHz_XTAL;
		divisor = 8;
		break;
	case 6:
		oscillator = 19.6608_MHz_XTAL;
		m_watchdog = true;
		break;
	case 7:
		oscillator = 20_MHz_XTAL;
		m_watchdog = true;
		m_aj = true;
		break;
	case 8:
		oscillator = 20_MHz_XTAL;
		m_watchdog = true;
		break;
	}

	// the fixed uart clock only runs on the "aj" board
	m_uart_clock->set_clock_scale(m_aj ? 1.0 : 0.0);

	// configure cpu, stc and duart clocks
	m_cpu->set_clock(oscillator / 2);
	m_stc->set_clock(oscillator / divisor);
	m_duart->set_clock(oscillator / divisor);

	m_parity = false;

	// the memory expansion boards, on P2: the first from 256K, the second
	// from 1M, adding to on-board memory (Sun-1 System Reference Manual
	// 800-0345, 2.4)
	if (!m_expansion_installed)
	{
		unsigned const boards = m_memexp->read();
		if (boards >= 1)
			physical().install_ram(0x04'0000, 0x0f'ffff, &m_expansion[0]);
		if (boards >= 2)
			physical().install_ram(0x10'0000, 0x1b'ffff, &m_expansion[0xc0000 / 2]);
		m_expansion_installed = true;
	}

	if (!boot())
	{
		mmu_enable(false);

		// disable interrupts
		for (unsigned i = 0; i < 7; i++)
			if (BIT(m_irq, i))
				m_cpu->set_input_line(M68K_IRQ_1 + i, CLEAR_LINE);

		m_boot.select(0);
	}
}

void multibus_sun1_device::device_add_mconfig(machine_config &config)
{
	add_cpu(config);

	// route multibus interrupts 1..4 to cpu
	// TODO: on the Rev D board the J902 jumper block picks which interrupt
	// sources reach the 68000's priority encoder; its table names INT7
	// refresh, INT6 timer 2 and INT5 UART, with INT4-0 unused, so a stock
	// board may not take Multibus interrupts at all (Rev D Documentation
	// Package p16, the prewiring unclear in the scan)
	int_callback<1>().set(FUNC(multibus_sun1_device::irq_w<M68K_IRQ_1>)).invert();
	int_callback<2>().set(FUNC(multibus_sun1_device::irq_w<M68K_IRQ_2>)).invert();
	int_callback<3>().set(FUNC(multibus_sun1_device::irq_w<M68K_IRQ_3>)).invert();
	int_callback<4>().set(FUNC(multibus_sun1_device::irq_w<M68K_IRQ_4>)).invert();

	SUN1_MMU(config, m_mmu);
	m_mmu->error().set([this](int state) { mmu_error(state); });

	// default configuration (1=watchdog, 2=user, 3=refresh, 4=uarta, 5=uartb);
	// the "aj" board instead has refresh on counter 5 and drives both uart
	// channels from a fixed clock, so counters 3-5 are routed at run time
	AM9513(config, m_stc);
	m_stc->set_fout_gate(1);
	m_stc->out1_cb().set(FUNC(multibus_sun1_device::watchdog_w));
	m_stc->out2_cb().set(FUNC(multibus_sun1_device::irq_w<M68K_IRQ_6>));
	m_stc->out3_cb().set(
		[this](int state)
		{
			if (!m_aj)
				irq_w<M68K_IRQ_7>(state);
		});
	m_stc->out4_cb().set(
		[this](int state)
		{
			if (!m_aj)
			{
				m_duart->rxca_w(state);
				m_duart->txca_w(state);
			}
		});
	m_stc->out5_cb().set(
		[this](int state)
		{
			if (m_aj)
				irq_w<M68K_IRQ_7>(state);
			else
			{
				m_duart->rxcb_w(state);
				m_duart->txcb_w(state);
			}
		});

	// "aj" uart clock: assume both channels at 9600 baud (x16 clock)
	CLOCK(config, m_uart_clock, 9600 * 16).signal_handler().set(
		[this](int state)
		{
			m_duart->txca_w(state);
			m_duart->rxca_w(state);
			m_duart->txcb_w(state);
			m_duart->rxcb_w(state);
		});

	// port A: txd, rxd, rts, cts, dsr, dtr
	// port B: txd, rxd
	UPD7201(config, m_duart);
	m_duart->out_txda_callback().set("rs232a", FUNC(rs232_port_device::write_txd));
	m_duart->out_dtra_callback().set("rs232a", FUNC(rs232_port_device::write_dtr));
	m_duart->out_rtsa_callback().set("rs232a", FUNC(rs232_port_device::write_rts));
	m_duart->out_txdb_callback().set("rs232b", FUNC(rs232_port_device::write_txd));
	m_duart->out_int_callback().set(FUNC(multibus_sun1_device::irq_w<M68K_IRQ_5>));

	rs232_port_device &rs232a(RS232_PORT(config, "rs232a", default_rs232_devices, "terminal"));
	rs232a.rxd_handler().set(m_duart, FUNC(upd7201_device::rxa_w));
	rs232a.cts_handler().set(m_duart, FUNC(upd7201_device::ctsa_w));
	rs232a.dcd_handler().set(m_duart, FUNC(upd7201_device::dcda_w));

	rs232_port_device &rs232b(RS232_PORT(config, "rs232b", default_rs232_devices, nullptr));
	rs232b.rxd_handler().set(m_duart, FUNC(upd7201_device::rxb_w));

	SUN_PAR_PORT(config, m_j2kbd, sun_par_keyboards, nullptr);
	SUN_PAR_PORT(config, m_j2mouse, sun_par_mice, nullptr);
}

void multibus_sun1_device::add_cpu(machine_config &config)
{
	M68000(config, m_cpu, 0).set_current_mmu(this);
	m_cpu->set_addrmap(AS_PROGRAM, &multibus_sun1_device::cpu_mem);
}

void multibus_sun1_device::mmu_error(int state)
{
	m68000_device &cpu = downcast<m68000_device &>(*m_cpu);

	// check multibus access pending
	if (state == sun1_mmu_device::MMU_DEFER)
	{
		if (!m_watchdog || (m_irq & WATCHDOG))
		{
			LOGMASKED(LOG_DOG, "watchdog bus error\n");
			cpu.trigger_bus_error();
			m_mmu->reset();
		}
		else
			cpu.defer_access();
	}
	else
		cpu.trigger_bus_error();
}

void multibus_sun1_device::device_config_complete()
{
	m_mmu.lookup()->set_space<0>(m_cpu, AS_PROGRAM);
	m_mmu.lookup()->set_space<1>(m_cpu, m68000_base_device::AS_CPU_SPACE);
	m_mmu.lookup()->set_space<2>(m_bus, AS_PROGRAM);
	m_mmu.lookup()->set_space<3>(m_bus, AS_IO);
}

void multibus_sun1_device::cpu_mem(address_map &map)
{
	map(0x00'0000, 0x03'ffff).ram();

	map(0x00'0000, 0x1f'ffff).view(m_boot);
	m_boot[0](0x00'0000, 0x00'3fff).mirror(0x03'c000).rom().region("prom0", 0);

	map(0x20'0000, 0x20'3fff).mirror(0x03'c000).rom().region("prom0", 0).w(FUNC(multibus_sun1_device::prom0_w));
	map(0x40'0000, 0x40'3fff).mirror(0x03'c000).rom().region("prom1", 0);
	map(0x60'0000, 0x60'0007).mirror(0x1ffff8).rw(m_duart, FUNC(upd7201_device::ba_cd_r), FUNC(upd7201_device::ba_cd_w)).umask16(0xff00);
	map(0x80'0000, 0x80'0003).mirror(0x1ffffc).rw(m_stc, FUNC(am9513_device::read16), FUNC(am9513_device::write16));
	map(0xa0'0000, 0xbf'ffff).rw(m_mmu, FUNC(sun1_mmu_device::page_r), FUNC(sun1_mmu_device::page_w));
	map(0xc0'0000, 0xdf'ffff).rw(m_mmu, FUNC(sun1_mmu_device::segment_r), FUNC(sun1_mmu_device::segment_w));
	map(0xe0'0000, 0xe0'0001).mirror(0x1f'fffe).r(FUNC(multibus_sun1_device::parallel_r));
	map(0xe0'0000, 0xe0'0001).mirror(0x1f'fffe).w(m_mmu, FUNC(sun1_mmu_device::context_w));
}

void multibus_sun1_device::watchdog_w(int state)
{
	if (state)
		m_irq |= WATCHDOG;
	else
		m_irq &= ~WATCHDOG;

	if (!BIT(m_irq, 6))
	{
		if (state)
		{
			LOGMASKED(LOG_DOG, "watchdog reset\n");
			reset();
		}
	}
}

template <unsigned N> void multibus_sun1_device::irq_w(int state)
{
	if (state)
		m_irq |= 1U << (N - M68K_IRQ_1);
	else
		m_irq &= ~(1U << (N - M68K_IRQ_1));

	if (!boot())
		m_cpu->set_input_line(N, state);
}

void multibus_sun1_device::prom0_w(u16 data)
{
	m_parity = BIT(data, 0);

	if (boot())
	{
		LOG("boot mode disabled (%s)\n", machine().describe_context());

		mmu_enable(true);

		// enable interrupts
		for (unsigned i = 0; i < 7; i++)
			if (BIT(m_irq, i))
				m_cpu->set_input_line(M68K_IRQ_1 + i, ASSERT_LINE);

		m_boot.disable();
	}
}

ROM_START(sun1)
/*
 * These different firmware versions expect slightly different hardware/timer
 * configurations and probably come from CPU boards that were made or modified
 * by other companies. The standard configuration according to the available
 * documentation should be:
 *
 *  - stc @ 5MHz
 *  - counter 1: watchdog (@2.98ms)
 *  - counter 2: user irq 6
 *  - cuonter 3: refresh irq 7 (@2ms)
 *  - counter 4: uarta (16x baud)
 *  - counter 5: uartb (16x baud)
 *
 * Most of these firmware versions do not configure timer 1 as a watchdog, and
 * probably rely on a dedicated watchdog timer circuit like that described in
 * the VSI schematics instead.
 *
 * The "aj" firmware is quite different: it does not use the STC for the DUART
 * clocks, and uses counter 5 for refresh.
 *
 */
	ROM_SYSTEM_BIOS(0, "sun1", "Sun Monitor, Version 1.0")                                      // osc=16, div=4
	ROM_SYSTEM_BIOS(1, "cyb", "Sun Network Monitor, Version 0.10 (CYB)")                        // osc=16, div=4
	ROM_SYSTEM_BIOS(2, "test", "Interactive Tests")                                             // osc=16, div=2
	ROM_SYSTEM_BIOS(3, "fti10_11", "Sun Monitor, Version 1.1 (FTI10)")                          // osc=19.6, div=8
	ROM_SYSTEM_BIOS(4, "fti10_10", "Sun Monitor, Version 1.0 (FTI10)")                          // osc=19.6, div=8
	ROM_SYSTEM_BIOS(5, "smi10", "Sun Monitor, Version 1.1 (SMI10)")                             // osc=19.6, div=4, watchdog=1
	ROM_SYSTEM_BIOS(6, "aj", "Sun-1 Workstation Monitor; PROM 1&3: Rev AJ; PROM 2&4: Rev AJ")   // osc=20, div=4, watchdog=1
	ROM_SYSTEM_BIOS(7, "de", "Sun Workstation Monitor; PROM 1&3: 525-0510 Rev D; PROM 2&4: Rev E")  // osc=20, div=4, watchdog=1

	/*
	 * The prom0 region at 0x02'0000 holds the primary firmware, and is also
	 * readable from address 0x00'0000 until boot mode is disabled.
	 */
	ROM_REGION16_BE(0x4000, "prom0", ROMREGION_ERASEFF)

	// stc @ 4MHz (16MHz / 4)
	// counter 3 mode 0b22 load=8000 == 2ms
	// counter 4 mode 0b22 load=13
	// counter 5 mode 0b22 load=13
	ROMX_LOAD("v10.8.u103", 0x0000, 0x2000, CRC(3528a0f8) SHA1(be437dd93d1a44eccffa6f5e05935119482beab0), ROM_SKIP(1) | ROM_BIOS(0))
	ROMX_LOAD("v10.0.u101", 0x0001, 0x2000, CRC(1ad4c52a) SHA1(4bc1a19e8f202378d5d7baa8b95319275c040a6d), ROM_SKIP(1) | ROM_BIOS(0))

	// Sun Network Monitor, Version 0.10
	// stc @ 4MHz (16MHz / 4)
	// counter 3 mode 0b22 load=8000 == 2ms
	// counter 4 mode 0b22 load=13
	// counter 5 mode 0b22 load=13
	ROMX_LOAD("cybu103-sun10v.u103", 0x0000, 0x2000, CRC(32e53691) SHA1(5b0a3c4b5352d4c19067d9eb4db6cd1f76427892), ROM_SKIP(1) | ROM_BIOS(1))
	ROMX_LOAD("cybu101-sun10v.u101", 0x0001, 0x2000, CRC(900b725c) SHA1(90343de9e64ff8227c7e58c9d4df02783ecf5a76), ROM_SKIP(1) | ROM_BIOS(1))

	// Interactive Tests
	// stc @ 8MHz (16MHz / 2)
	// counter 3 mode 0b22 load=16000 == 2ms
	// counter 4 mode 0b22 load=26
	// counter 5 mode 0b22 load=26
	ROMX_LOAD("8mhzdiag.8.u103", 0x0000, 0x2000, CRC(808a549e) SHA1(d2aba014a5507c1538f2c1a73e1d2524f28034f4), ROM_SKIP(1) | ROM_BIOS(2))
	ROMX_LOAD("8mhzdiag.0.u101", 0x0001, 0x2000, CRC(7a92d506) SHA1(5df3800f7083293fc01bb6a7e7538ad425bbebfb), ROM_SKIP(1) | ROM_BIOS(2))

	// Sun Monitor, Version 1.1
	// stc @ 2.4576MHz (19.6MHz / 8)
	// counter 3 mode 0b22 load=4915 == ~2ms
	// counter 4 mode 0b22 load=8
	// counter 5 mode 0b22 load=8
	ROMX_LOAD("fti10_11.u103", 0x0000, 0x1000, CRC(1a5befa5) SHA1(cd7fc4c88a76ae393ada6a3f427993fbacb8a9c6), ROM_SKIP(1) | ROM_BIOS(3))
	ROMX_LOAD("fti10_11.u101", 0x0001, 0x1000, CRC(ac733618) SHA1(baff471248b355d761a5dab375fc88d861cb6853), ROM_SKIP(1) | ROM_BIOS(3))

	// Sun Monitor, Version 1.0
	// stc @ 2.4576MHz (19.6MHz / 8)
	// counter 3 mode 0b22 load=4915 == ~2ms
	// counter 4 mode 0b22 load=8
	// counter 5 mode 0b22 load=8
	ROMX_LOAD("fti10_10.u103", 0x0000, 0x1000, CRC(fb5e599b) SHA1(5ab1ac61034aac956fd6e39b964996e0f9d0da97), ROM_SKIP(1) | ROM_BIOS(4))
	ROMX_LOAD("fti10_10.u101", 0x0001, 0x1000, CRC(e7371fd6) SHA1(5a377a4363b59c5508f941c356d8827594a72dc8), ROM_SKIP(1) | ROM_BIOS(4))

	// Sun Monitor, Version 1.1
	// stc @ 4.9152MHz (19.6MHz / 4)
	// counter 1 mode 0621 load=7568 == ~3ms
	// counter 3 mode 0622 load=4915 == ~2ms
	// counter 4 mode 0b22 load=16
	// counter 5 mode 0b22 load=16
	ROMX_LOAD("smi10_11.u103", 0x0000, 0x1000, CRC(89e1a6ed) SHA1(2dfcba08fb6e4582e05b803c4507419c25dbdaa8), ROM_SKIP(1) | ROM_BIOS(5))
	ROMX_LOAD("smi10_11.u101", 0x0001, 0x1000, CRC(432db053) SHA1(99a54a653f18b914ae15f230a35ac55c5d076a4c), ROM_SKIP(1) | ROM_BIOS(5))

	// PROM 1&3: Rev AJ
	// stc @ 5MHz (20MHz / 4)
	// counter 1 mode 0621 load=7450 == 2.98ms
	// counter 5 mode 0622 load=5000 == 2ms
	// uarts fixed @ 9600
	ROMX_LOAD("sun1c_1h.u103", 0x0000, 0x2000, CRC(4c58de6c) SHA1(f417a0a013d4ca3aaf565b0e7a88dcf3da1347c1), ROM_SKIP(1) | ROM_BIOS(6))
	ROMX_LOAD("sun1c_1l.u101", 0x0001, 0x2000, CRC(41c47355) SHA1(a38df286ab8ba9a462862ab1cc9fa28b79fb9949), ROM_SKIP(1) | ROM_BIOS(6))

	// PROM 1&3: 525-0510 Rev D; PROM 2&4: Rev E (bitsavers sun1_roms_rD_rE)
	// stc @ 5MHz (20MHz / 4), standard counter use: counter 1 watchdog
	// (mode 0601 load=7450), counter 3 refresh (mode 0622 load=5000), 4 and 5
	// uart clocks.  Screen and keyboard console: at reset it waits 40ms for
	// the keyboard's idle code and an identity byte, else uses RS232 A.
	ROMX_LOAD("s1.103", 0x0000, 0x2000, CRC(9f01718a) SHA1(2fed6d48c97feb27b4b81aec7d4bbb06e7a26d48), ROM_SKIP(1) | ROM_BIOS(7))
	ROMX_LOAD("s1.101", 0x0001, 0x2000, CRC(091338d8) SHA1(16729e1a21f53c69d7896d66820468566ca77a81), ROM_SKIP(1) | ROM_BIOS(7))

	/*
	 * The prom1 region at 0x04'0000 holds secondary/optional diagnostic or
	 * boot firmware.
	 */
	ROM_REGION16_BE(0x4000, "prom1", ROMREGION_ERASEFF)

	// CYB Monitor - Version 2.1  6/23/84
	ROMX_LOAD("cybu104-autov.u104", 0x0000, 0x2000, CRC(46570c0e) SHA1(42ad96ffb7cb0e2d9c0aa0ace283ff646eaa4584), ROM_SKIP(1) | ROM_BIOS(1))
	ROMX_LOAD("cybu102-autov.u102", 0x0001, 0x2000, CRC(6198c5f6) SHA1(7d880395c4da03ac5130905c850ad638cd4b86e9), ROM_SKIP(1) | ROM_BIOS(1))

	// PROM 2&4: Rev AJ
	ROMX_LOAD("sun1c_2h.u104", 0x0000, 0x2000, CRC(b5cbcb2b) SHA1(8f906dbdc9b2af90bc8f942eebe7006be0ff4e86), ROM_SKIP(1) | ROM_BIOS(6))
	ROMX_LOAD("sun1c_2l.u102", 0x0001, 0x2000, CRC(dc82578b) SHA1(65bf18a8a40171ec08137a0c446da3b272b9ccbc), ROM_SKIP(1) | ROM_BIOS(6))

	ROMX_LOAD("s1.104", 0x0000, 0x2000, CRC(41a7bf62) SHA1(f52eef88079600d6398afd2006765a46c8b1b249), ROM_SKIP(1) | ROM_BIOS(7))
	ROMX_LOAD("s1.102", 0x0001, 0x2000, CRC(5b5a8ea8) SHA1(22c1d6e388143406a3fefc10f2cfc1f55c028d41), ROM_SKIP(1) | ROM_BIOS(7))

	ROM_REGION(0x10000, "cpu", ROMREGION_ERASEFF)
	ROM_LOAD("cpuu503.p2.bin", 0x0000, 0x0200, CRC(12d9a6be) SHA1(fca99f9c5afc630ac67cbd4e5ba4e5242b826848))
	ROM_LOAD("cpuu602.p1.bin", 0x0200, 0x0020, CRC(ee1e5a14) SHA1(0d3346cb3b647fa2475bd7b4fa36ea6ecfdaf805))
	ROM_LOAD("cpuu502.p0.bin", 0x0220, 0x0020, CRC(20eb1183) SHA1(9b268792b28d858d6b6a1b6c4148af88a8d6b735))
	ROM_END

const tiny_rom_entry *multibus_sun1_device::device_rom_region() const
{
	return ROM_NAME(sun1);
}

// Configuration bits on J2's input lines.  The board has no jumpers for them:
// each line has a 4.7K pull-up and reads 1 when open, so a 0 means the pin is
// grounded at the connector (SUN 68000 Board Rev D Documentation Package,
// sheets 3 and 6).  The monitors read the port once at reset as their
// configuration word (the Stanford monitor's ConfReg: host and console
// speeds, use of the frame buffer, boot file), and the diagnostic PROM reads
// IN15-13 as its test selection.  The pins are taken to be wired in a plug
// fitted where no keyboard (IN15-8) or mouse (IN7-0) is, so a fitted device
// overrides its half [inf].  The default, IN15-13 grounded, is the value MAME
// used before J2 was modelled.
static INPUT_PORTS_START(sun1)
	PORT_START("MEMEXP")
	PORT_CONFNAME(0x03, 0x00, "Memory expansion boards (P2)")
	PORT_CONFSETTING(0x00, "None (256K)")
	PORT_CONFSETTING(0x01, "One (1M)")
	PORT_CONFSETTING(0x02, "Two (1.75M)")

	PORT_START("J2CONF")
	PORT_CONFNAME(0x8000, 0x0000, "J2 IN15")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x8000, "Open")
	PORT_CONFNAME(0x4000, 0x0000, "J2 IN14")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x4000, "Open")
	PORT_CONFNAME(0x2000, 0x0000, "J2 IN13")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x2000, "Open")
	PORT_CONFNAME(0x1000, 0x1000, "J2 IN12")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x1000, "Open")
	PORT_CONFNAME(0x0800, 0x0800, "J2 IN11")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0800, "Open")
	PORT_CONFNAME(0x0400, 0x0400, "J2 IN10")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0400, "Open")
	PORT_CONFNAME(0x0200, 0x0200, "J2 IN9")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0200, "Open")
	PORT_CONFNAME(0x0100, 0x0100, "J2 IN8")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0100, "Open")
	PORT_CONFNAME(0x0080, 0x0080, "J2 IN7")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0080, "Open")
	PORT_CONFNAME(0x0040, 0x0040, "J2 IN6")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0040, "Open")
	PORT_CONFNAME(0x0020, 0x0020, "J2 IN5")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0020, "Open")
	PORT_CONFNAME(0x0010, 0x0010, "J2 IN4")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0010, "Open")
	PORT_CONFNAME(0x0008, 0x0008, "J2 IN3")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0008, "Open")
	PORT_CONFNAME(0x0004, 0x0004, "J2 IN2")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0004, "Open")
	PORT_CONFNAME(0x0002, 0x0002, "J2 IN1")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0002, "Open")
	PORT_CONFNAME(0x0001, 0x0001, "J2 IN0")
	PORT_CONFSETTING(0x0000, "Grounded")
	PORT_CONFSETTING(0x0001, "Open")
INPUT_PORTS_END

ioport_constructor multibus_sun1_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun1);
}

/*
 * The board with a 68010, which the board was designed to take (SUN
 * Workstation Architecture, CSL-TR-82-229, "designed to use the virtual
 * memory version of the 68000, the 68010, without modifications"; Sun-1
 * System Reference Manual 4.1).  SunOS 0.4 needs it: its kernel uses rtd.
 *
 * The 68010 core has no hooks for an external MMU in the access path, so
 * the whole processor address space goes to handlers that apply the boot
 * state or the Sun-1 MMU translation, and the board's own decode (on-board
 * memory, PROMs, UART, timer, MMU registers) moves to a separate physical
 * space.  An access the MMU refuses takes a bus error with the fault
 * details, and the instruction can be rerun.  A Multibus access with no
 * responder bus errors at once instead of after the watchdog's timeout.
 */
class multibus_sun1_68010_device
	: public multibus_sun1_device
	, public device_memory_interface
{
public:
	multibus_sun1_68010_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: multibus_sun1_device(mconfig, MULTIBUS_SUN1_68010, tag, owner, clock)
		, device_memory_interface(mconfig, *this)
		, m_physical_config("physical", ENDIANNESS_BIG, 16, 24, 0, address_map_constructor(FUNC(multibus_sun1_68010_device::cpu_mem), this))
		, m_fault_addr(0)
		, m_fault_read(0)
		, m_fault_fc(0)
	{
	}

	// the same PROMs as the 68000 board
	static auto parent_rom_device_type() { return &MULTIBUS_SUN1; }

protected:
	// device_t implementation
	virtual void device_config_complete() override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;

	// device_memory_interface implementation
	virtual space_config_vector memory_space_config() const override
	{
		return space_config_vector{ std::make_pair(0, &m_physical_config) };
	}

	// multibus_sun1_device implementation
	virtual void add_cpu(machine_config &config) override;
	virtual address_space &physical() override { return space(0); }
	virtual void mmu_enable(bool enable) override {}
	virtual void mmu_error(int state) override;

	void cpu_map(address_map &map) ATTR_COLD;
	u16 cpu_r(offs_t offset, u16 mem_mask);
	void cpu_w(offs_t offset, u16 data, u16 mem_mask);

private:
	address_space_config const m_physical_config;
	memory_access<24, 1, 0, ENDIANNESS_BIG>::specific m_physical;

	// the access in progress, for the bus error frame
	offs_t m_fault_addr;
	u8 m_fault_read;
	u8 m_fault_fc;
};

void multibus_sun1_68010_device::device_config_complete()
{
	multibus_sun1_device::device_config_complete();

	// the MMU's on-board space is the physical space, not the processor's
	m_mmu.lookup()->set_space<0>(*this, DEVICE_SELF, 0);
}

void multibus_sun1_68010_device::device_start()
{
	multibus_sun1_device::device_start();

	space(0).specific(m_physical);
}

void multibus_sun1_68010_device::add_cpu(machine_config &config)
{
	M68010(config, m_cpu, 0);
	m_cpu->set_addrmap(AS_PROGRAM, &multibus_sun1_68010_device::cpu_map);
}

void multibus_sun1_68010_device::cpu_map(address_map &map)
{
	map(0x00'0000, 0xff'ffff).rw(FUNC(multibus_sun1_68010_device::cpu_r), FUNC(multibus_sun1_68010_device::cpu_w));
}

u16 multibus_sun1_68010_device::cpu_r(offs_t offset, u16 mem_mask)
{
	offs_t const logical = offset << 1;

	if (boot())
		return m_physical.read_word(logical, mem_mask);

	u8 const fc = downcast<m68010_device &>(*m_cpu).get_fc();
	m_fault_addr = logical;
	m_fault_read = 1;
	m_fault_fc = fc;

	return m_mmu->cpu_read(fc, logical, mem_mask);
}

void multibus_sun1_68010_device::cpu_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const logical = offset << 1;

	if (boot())
	{
		m_physical.write_word(logical, data, mem_mask);
		return;
	}

	u8 const fc = downcast<m68010_device &>(*m_cpu).get_fc();
	m_fault_addr = logical;
	m_fault_read = 0;
	m_fault_fc = fc;

	m_mmu->cpu_write(fc, logical, data, mem_mask);
}

void multibus_sun1_68010_device::mmu_error(int state)
{
	if (machine().side_effects_disabled())
		return;

	downcast<m68010_device &>(*m_cpu).set_buserror_details(m_fault_addr, m_fault_read, m_fault_fc, true);

	// a Multibus access with no responder leaves the MMU stalled
	if (state == sun1_mmu_device::MMU_DEFER)
		m_mmu->reset();
}

class multibus_sgi_pm1_device : public multibus_sun1_device
{
public:
	multibus_sgi_pm1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: multibus_sun1_device(mconfig, MULTIBUS_SGI_PM1, tag, owner, clock)
	{
	}

protected:
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
};

void multibus_sgi_pm1_device::device_reset()
{
	multibus_sun1_device::device_reset();

	m_cpu->set_clock(16_MHz_XTAL / 2);
	m_stc->set_clock(16_MHz_XTAL / 2);
	m_duart->set_clock(16_MHz_XTAL / 2);
}

void multibus_sgi_pm1_device::device_add_mconfig(machine_config &config)
{
	multibus_sun1_device::device_add_mconfig(config);

	// TODO: mouse
}

ROM_START(sgi_pm1)
	ROM_SYSTEM_BIOS(0, "v13", "SGI Monitor, Version 1.3")

	ROM_REGION16_BE(0x4000, "prom0", 0)
	ROMX_LOAD("sgi1400_sun13.101.bin", 0x0001, 0x2000, CRC(3c17b4a2) SHA1(f8bb8e6236fd1592a0d77004af3c3749bb770448), ROM_BIOS(0) | ROM_SKIP(1))
	ROMX_LOAD("sgi1400_sun13.103.bin", 0x0000, 0x2000, CRC(0c67bb14) SHA1(cfcc1f27433158fe26ecab9ed776c47e9a9c0f28), ROM_BIOS(0) | ROM_SKIP(1))

	ROM_REGION16_BE(0x4000, "prom1", 0)
	ROMX_LOAD("sgi1400_sun13.102.bin", 0x0001, 0x2000, CRC(45c74d1c) SHA1(380094f0283f9cb81b3ba59faa2028d359bcc589), ROM_BIOS(0) | ROM_SKIP(1))
	ROMX_LOAD("sgi1400_sun13.104.bin", 0x0000, 0x2000, CRC(3ad7773e) SHA1(ec2827ec430af78446ec1c11a99742ae3be59521), ROM_BIOS(0) | ROM_SKIP(1))
ROM_END

const tiny_rom_entry *multibus_sgi_pm1_device::device_rom_region() const
{
	return ROM_NAME(sgi_pm1);
}

static INPUT_PORTS_START(sgi_pm1)
	PORT_INCLUDE(sun1)
INPUT_PORTS_END

ioport_constructor multibus_sgi_pm1_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sgi_pm1);
}

} // anonymous namespace


DEFINE_DEVICE_TYPE_PRIVATE(MULTIBUS_SUN1,    device_multibus_interface, multibus_sun1_device,    "sun1_cpu", "Sun Microsystems Sun-1 CPU board")
DEFINE_DEVICE_TYPE_PRIVATE(MULTIBUS_SUN1_68010, device_multibus_interface, multibus_sun1_68010_device, "sun1_cpu_68010", "Sun Microsystems Sun-1 CPU board (68010)")
DEFINE_DEVICE_TYPE_PRIVATE(MULTIBUS_SGI_PM1, device_multibus_interface, multibus_sgi_pm1_device, "sgi_pm1",  "Silicon Graphics PM1")
