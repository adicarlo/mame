// license:BSD-3-Clause
// copyright-holders:Raphael Nabet, Olivier Galibert
/*********************************************************************

    drivers/lisa.cpp

    Experimental LISA driver

    Raphael Nabet, 2000
    In-depth rewrite, O. Galibert, 2023

*********************************************************************/

#include "emu.h"

#include "lisafdc.h"
#include "lisammu.h"
#include "lisavideo.h"

#include "bus/applepp/applepp.h"
#include "bus/lisa/slot.h"
#include "bus/rs232/rs232.h"
#include "cpu/cop400/cop400.h"
#include "cpu/m68000/m68000.h"
#include "machine/6522via.h"
#include "machine/74259.h"
#include "machine/input_merger.h"
#include "machine/nvram.h"
#include "machine/quadmouse.h"
#include "machine/z80scc.h"
#include "sound/spkrdev.h"

#include "emupal.h"
#include "softlist_dev.h"
#include "speaker.h"

#include "formats/ap_dsk35.h"

#include <bit>


// LisaTest's serial port test ("Requires loopback plug") wants, per port:
// TxD back to RxD; on port A, RTS and DTR coming back as CTS, DCD and DSR,
// and the transmit clock output (pin 24) back into the receive clock
// input (pin 17) for its external clock pass; on port B, DTR back to DSR.
// No document of Apple's plug was found: this wiring is inferred from the
// test (SERIAL.PLT) and the port pinouts (hardware manual Fig. 3-9).
class lisa_serial_loopback_device;
DECLARE_DEVICE_TYPE(LISA_SERIAL_LOOPBACK, lisa_serial_loopback_device)

class lisa_serial_loopback_device : public device_t, public device_rs232_port_interface
{
public:
	lisa_serial_loopback_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
		device_t(mconfig, LISA_SERIAL_LOOPBACK, tag, owner, clock),
		device_rs232_port_interface(mconfig, *this)
	{
	}

	virtual void input_txd(int state) override { if(started()) output_rxd(state); }
	virtual void input_rts(int state) override { if(started()) { output_cts(state); output_dcd(state); } }
	virtual void input_dtr(int state) override { if(started()) output_dsr(state); }
	virtual void input_etc(int state) override { if(started()) output_rxc(state); }

protected:
	virtual void device_start() override { }
};

DEFINE_DEVICE_TYPE(LISA_SERIAL_LOOPBACK, lisa_serial_loopback_device, "lisa_serial_loopback", "Apple Lisa serial loopback plug")


// The mouse: the quadrature axes and the button in one device.  MAME
// numbers players device by device, so with the button left in the
// driver's own ports the axes became player 2, mapped to a second host
// mouse (as acorn/riscpc_mouse.cpp found).
class lisa_mouse_device;
DECLARE_DEVICE_TYPE(LISA_MOUSE, lisa_mouse_device)

class lisa_mouse_device : public quadmouse_device
{
public:
	lisa_mouse_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock = 0) :
		quadmouse_device(mconfig, LISA_MOUSE, tag, owner, clock),
		m_buttons(*this, "buttons")
	{
	}

	ioport_value buttons_r() { return m_buttons->read(); }

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

private:
	required_ioport m_buttons;
};

INPUT_PORTS_EXTERN(quadmouse);

static INPUT_PORTS_START( lisa_mouse )
	PORT_INCLUDE(quadmouse)

	PORT_START("buttons")
	PORT_BIT(0x0001, IP_ACTIVE_LOW, IPT_BUTTON1) PORT_NAME("Mouse Button 1")
	PORT_BIT(0x0002, IP_ACTIVE_LOW, IPT_BUTTON2) PORT_NAME("Mouse Button 2")
INPUT_PORTS_END

ioport_constructor lisa_mouse_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(lisa_mouse);
}

DEFINE_DEVICE_TYPE(LISA_MOUSE, lisa_mouse_device, "lisa_mouse", "Apple Lisa mouse")

namespace {

void lisa_rs232_devices(device_slot_interface &device)
{
	default_rs232_devices(device);
	device.option_add("lisa_loopback", LISA_SERIAL_LOOPBACK);
}

class lisa_state : public driver_device
{
public:
	lisa_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_mmu(*this, "mmu"),
		m_iocop(*this, "iocop"),
		m_kbcop(*this, "kbcop"),
		m_ioir(*this, "ioir"),
		m_via0(*this, "via6522_0"),
		m_via1(*this, "via6522_1"),
		m_video(*this, "video"),
		m_fdc(*this, "fdc"),
		m_scc(*this, "scc"),
		m_speaker(*this, "speaker"),
		m_pp(*this, "pp"),
		m_mainram(*this, "mainram"),
		m_memboards(*this, "memboards"),
		m_mouse(*this, "mouse"),
		m_power(*this, "power"),
		m_contrast_pot(*this, "contrast_pot"),
		m_keyboard(*this, "k%02x", 0U),
		m_tone_div2(false)
	{ }

	DECLARE_INPUT_CHANGED_MEMBER(contrast_pot_changed) { contrast_update(); }

	void lisa(machine_config &config) ATTR_COLD;
	void lisa2(machine_config &config) ATTR_COLD;
	void lisa210(machine_config &config) ATTR_COLD;
	void macxl(machine_config &config) ATTR_COLD;

private:
	required_device<m68000_device> m_maincpu;
	required_device<lisa_mmu_device> m_mmu;
	required_device<cop421_cpu_device> m_iocop;
	required_device<cop421_cpu_device> m_kbcop;
	required_device<input_merger_device> m_ioir;
	required_device<via6522_device> m_via0;
	required_device<via6522_device> m_via1;
	required_device<lisa_video_device> m_video;
	required_device<lisa_base_fdc_device> m_fdc;
	required_device<z80scc_device> m_scc;
	required_device<speaker_sound_device> m_speaker;
	required_device<applepp_connector> m_pp;

	required_shared_ptr<uint16_t> m_mainram;
	required_ioport m_memboards;

	required_device<lisa_mouse_device> m_mouse;
	required_ioport m_power;
	required_ioport m_contrast_pot;
	required_ioport_array<32> m_keyboard;

	// Contrast latch and speaker (050-4008 and 050-4033 sheet 5)
	u8 m_contrast;      // latched PA7-PA2: 0 brightest, 63 black
	bool m_wcnt;        // parallel port VIA PB7, the latch clock
	u8 m_spk_volume;    // keyboard VIA PB3-PB1
	bool m_tone;        // keyboard VIA CB2
	bool m_tone_div2;   // the 2/10 board halves the tone in an LS112
	bool m_tone_q;      // that flip-flop's output

	emu_timer *m_power_button_timer;
	emu_timer *m_iocop_g3;
	emu_timer *m_clock_timer;

	// The I/O COP keeps the clock on battery power; see clock_seed()
	s32 m_clock_offset;  // Lisa clock minus host time, in seconds, kept in nvram
	bool m_clock_seeded;

	bool m_power_button_forced_pressed, m_power_on, m_crdy, m_iocop_g3_forced_low;
	bool m_kbd, m_iocop_kbd, m_kbcop_kbd, m_kbcop_so;
	u8 m_iocop_select, m_kbcop_d;

	// Parallel port parity check (050-4008 sheet 3, U7E/U6E)
	u8 m_pp_drive_data, m_pp_host_data;
	bool m_pp_drive_parity, m_pp_dir, m_pp_strb, m_pp_parity_error, m_pp_pres, m_pp_cres;

	void lisa_ram_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;
	void lisa_io_map(address_map &map) ATTR_COLD;
	void lisa210_io_map(address_map &map) ATTR_COLD;
	void lisa_special_io_map(address_map &map) ATTR_COLD;

	void machine_start() override ATTR_COLD;
	void machine_reset() override ATTR_COLD;

	TIMER_CALLBACK_MEMBER(power_button_release);
	TIMER_CALLBACK_MEMBER(iocop_g3_freed);
	TIMER_CALLBACK_MEMBER(clock_track);

	static bool clock_leap(int year);
	static s32 clock_days_before(int year);
	int clock_year(const system_time::full_time &host) const;
	s32 clock_host_seconds() const;
	bool clock_read(s32 &seconds);
	void clock_write(s32 seconds);
	void clock_seed();

	u8 iocop_g_r();
	u8 kbcop_g_r();

	u8 kbcop_l_r();

	void iocop_d_w(u8 data);
	void kbcop_d_w(u8 data);

	void iocop_kbd_w(int state);
	void kbcop_kbd_w(int state);
	void kbcop_so_w(int state);

	void kbd_update();

	void pp_strb_w(int state);
	void pp_parity_update();
	void pp_diagpar_update();

	void contrast_update();
	void tone_w(int state);
	void speaker_update();
};

void lisa_state::lisa_special_io_map(address_map &map)
{
	map(0x000000, 0x003fff).rom().region("maincpu", 0).mirror(0xfe0000);
	map(0x008000, 0x008001).rw(m_mmu, FUNC(lisa_mmu_device::slr_r), FUNC(lisa_mmu_device::slr_w)).mirror(0x003ff6).select(0xfe0000);
	map(0x008008, 0x008009).rw(m_mmu, FUNC(lisa_mmu_device::sor_r), FUNC(lisa_mmu_device::sor_w)).mirror(0x003ff6).select(0xfe0000);
}

// The VIAs decode only their register selects in their 1 KB blocks (LS139
// U4E Y2 = D800-DBFF with RS = A6-A3, Y3 = DC00-DFFF with RS = A4-A1,
// 050-4008 sheet 2), so they repeat throughout: the Lisa OS's ProFile
// driver uses D801 and DC01 where the boot ROM uses D901 and DD81.
//
// The original I/O board runs both VIAs on the bus E clock and answers
// them with VPA/ (050-4008 sheet 2, U10D)
void lisa_state::lisa_io_map(address_map &map)
{
	io_map(map);
	map(0x00d801, 0x00d801).mirror(0x0386).select(0x78).flags(lisa_mmu_device::VPA)
		.lr8(NAME([this](offs_t offset) -> u8 { return m_via1->read(offset >> 3); })).lw8(NAME([this](offs_t offset, u8 data) { return m_via1->write(offset >> 3, data); }));
	map(0x00dc00, 0x00dc1f).mirror(0x03e0).m(m_via0, FUNC(via6522_device::map)).umask16(0x00ff).flags(lisa_mmu_device::VPA);
}

// The 2/10 I/O board clocks its VIAs at CPUCK/4 and answers them with
// DTACK/ (050-4033 sheet 2, U13A)
void lisa_state::lisa210_io_map(address_map &map)
{
	io_map(map);
	map(0x00d801, 0x00d801).mirror(0x0386).select(0x78)
		.lr8(NAME([this](offs_t offset) -> u8 { return m_via1->read(offset >> 3); })).lw8(NAME([this](offs_t offset, u8 data) { return m_via1->write(offset >> 3, data); }));
	map(0x00dc00, 0x00dc1f).mirror(0x03e0).m(m_via0, FUNC(via6522_device::map)).umask16(0x00ff);
}

void lisa_state::io_map(address_map &map)
{
	// Expansion slots: with no card nothing answers, so the access runs
	// into the CPU board's bus timeout (050-4009 sheet 3, 556 U15B); a
	// card installs its own handlers over its slot's two windows
	map(0x000000, 0x00bfff).lrw16(
			NAME([this]() -> u16 {
				if(!machine().side_effects_disabled())
					m_mmu->bus_timeout();
				return 0xffff;
			}),
			NAME([this](u16 data) { m_mmu->bus_timeout(); }));

	// The disk controller's RAM sits on D0-D7.  The board wires neither
	// LDS nor UDS nor A0 (050-4008 sheet 4), so a byte write to the even
	// address lands too, the 68000 driving a written byte on both halves
	// of the bus; LisaTest's diskette controller test relies on it.
	// While the 6504 holds DIS the board gives no DTACK, so the access
	// runs into the CPU board's bus timeout (HW manual Sep82 6.2.2).
	map(0x00c000, 0x00c7ff).lrw16(
			NAME([this](offs_t offset) -> u16 {
				if(m_fdc->dis()) {
					if(!machine().side_effects_disabled())
						m_mmu->bus_timeout();
					return 0xffff;
				}
				return m_fdc->ram_r(offset);
			}),
			NAME([this](offs_t offset, u16 data) {
				if(m_fdc->dis())
					m_mmu->bus_timeout();
				else
					m_fdc->ram_w(offset, data);
			}));

	// The I/O board selects the SCC for all of D200-D3FF (A9 in the D000 block)
	// and wires only A1 (A/B) and A2 (D/C), so it repeats every 8 bytes.
	// Both I/O boards answer the D000-D3FF block with VPA/ (050-4008 and
	// 050-4033 sheet 2, LS139 Y0).
	map(0x00d201, 0x00d201).mirror(0x0001f8).rw(m_scc, FUNC(z80scc_device::cb_r), FUNC(z80scc_device::cb_w)).flags(lisa_mmu_device::VPA);
	map(0x00d203, 0x00d203).mirror(0x0001f8).rw(m_scc, FUNC(z80scc_device::ca_r), FUNC(z80scc_device::ca_w)).flags(lisa_mmu_device::VPA);
	map(0x00d205, 0x00d205).mirror(0x0001f8).rw(m_scc, FUNC(z80scc_device::db_r), FUNC(z80scc_device::db_w)).flags(lisa_mmu_device::VPA);
	map(0x00d207, 0x00d207).mirror(0x0001f8).rw(m_scc, FUNC(z80scc_device::da_r), FUNC(z80scc_device::da_w)).flags(lisa_mmu_device::VPA);

	map(0x00e000, 0x00e001).lr16(NAME([this]() -> u16 { m_mmu->diag1_0();   return 0; })).lw16(NAME([this](u16) { m_mmu->diag1_0();   }));
	map(0x00e002, 0x00e003).lr16(NAME([this]() -> u16 { m_mmu->diag1_1();   return 0; })).lw16(NAME([this](u16) { m_mmu->diag1_1();   }));
	map(0x00e004, 0x00e005).lr16(NAME([this]() -> u16 { m_mmu->diag2_0();   return 0; })).lw16(NAME([this](u16) { m_mmu->diag2_0();   }));
	map(0x00e006, 0x00e007).lr16(NAME([this]() -> u16 { m_mmu->diag2_1();   return 0; })).lw16(NAME([this](u16) { m_mmu->diag2_1();   }));
	map(0x00e008, 0x00e009).lr16(NAME([this]() -> u16 { m_mmu->seg1_0();    return 0; })).lw16(NAME([this](u16) { m_mmu->seg1_0();    }));
	map(0x00e00a, 0x00e00b).lr16(NAME([this]() -> u16 { m_mmu->seg1_1();    return 0; })).lw16(NAME([this](u16) { m_mmu->seg1_1();    }));
	map(0x00e00c, 0x00e00d).lr16(NAME([this]() -> u16 { m_mmu->seg2_0();    return 0; })).lw16(NAME([this](u16) { m_mmu->seg2_0();    }));
	map(0x00e00e, 0x00e00f).lr16(NAME([this]() -> u16 { m_mmu->seg2_1();    return 0; })).lw16(NAME([this](u16) { m_mmu->seg2_1();    }));
	map(0x00e010, 0x00e011).lr16(NAME([this]() -> u16 { m_mmu->setup_1();   return 0; })).lw16(NAME([this](u16) { m_mmu->setup_1();   }));
	map(0x00e012, 0x00e013).lr16(NAME([this]() -> u16 { m_mmu->setup_0();   return 0; })).lw16(NAME([this](u16) { m_mmu->setup_0();   }));
	map(0x00e014, 0x00e015).lr16(NAME([this]() -> u16 { m_mmu->serr_1();    return 0; })).lw16(NAME([this](u16) { m_mmu->serr_1();    }));
	map(0x00e016, 0x00e017).lr16(NAME([this]() -> u16 { m_mmu->serr_0();    return 0; })).lw16(NAME([this](u16) { m_mmu->serr_0();    }));
	map(0x00e018, 0x00e019).lr16(NAME([this]() -> u16 { m_video->vtmsk_1(); return 0; })).lw16(NAME([this](u16) { m_video->vtmsk_1(); }));
	map(0x00e01a, 0x00e01b).lr16(NAME([this]() -> u16 { m_video->vtmsk_0(); return 0; })).lw16(NAME([this](u16) { m_video->vtmsk_0(); }));
	map(0x00e01c, 0x00e01d).lr16(NAME([this]() -> u16 { m_mmu->herr_1();    return 0; })).lw16(NAME([this](u16) { m_mmu->herr_1();    }));
	map(0x00e01e, 0x00e01f).lr16(NAME([this]() -> u16 { m_mmu->herr_0();    return 0; })).lw16(NAME([this](u16) { m_mmu->herr_0();    }));

	map(0x00e800, 0x00e800).rw(m_video, FUNC(lisa_video_device::base_r), FUNC(lisa_video_device::base_w));
	map(0x00f000, 0x00f001).r(m_mmu, FUNC(lisa_mmu_device::parity_error_address_r));
	map(0x00f800, 0x00f801).r(m_mmu, FUNC(lisa_mmu_device::status_r));
}

void lisa_state::lisa_ram_map(address_map &map)
{
	map(0x000000, 0x1fffff).ram().share(m_mainram);
}

/***************************************************************************
    MACHINE DRIVER
***************************************************************************/

/* Lisa1 machine */
void lisa_state::lisa(machine_config &config)
{
	// basic machine hardware
	M68000(config, m_maincpu, 20.37504_MHz_XTAL / 4); // CPUCK is nominally 5 MHz
	m_maincpu->enable_mmu();

	INPUT_MERGER_ANY_HIGH(config, m_ioir);
	m_ioir->output_handler().set_inputline(m_maincpu, 1);

	LISAMMU(config, m_mmu);
	m_mmu->set_addrmap(lisa_mmu_device::AS_RAM,        &lisa_state::lisa_ram_map);
	m_mmu->set_addrmap(                 AS_IO,         &lisa_state::lisa_io_map);
	m_mmu->set_addrmap(lisa_mmu_device::AS_SPECIAL_IO, &lisa_state::lisa_special_io_map);
	m_mmu->set_cpu(m_maincpu);
	m_mmu->set_video(m_video);
	m_mmu->write_nmi().set_inputline(m_maincpu, INPUT_LINE_NMI);

	COP421(config, m_iocop, 3.93216_MHz_XTAL); // U9F (I/O board)
	m_iocop->set_config(COP400_CKI_DIVISOR_16, COP400_CKO_OSCILLATOR_OUTPUT, true);
	m_iocop->read_si().set(m_via0, FUNC(via6522_device::ca2_r));
	m_iocop->read_g().set(FUNC(lisa_state::iocop_g_r));
	m_iocop->write_d().set(FUNC(lisa_state::iocop_d_w));
	m_iocop->write_l().set(m_via0, FUNC(via6522_device::write_pa));
	m_iocop->read_l().set(m_via0, FUNC(via6522_device::read_pa));
	m_iocop->write_so().set(m_via0, FUNC(via6522_device::write_ca1));
	m_iocop->write_sk().set(FUNC(lisa_state::iocop_kbd_w));

	COP421(config, m_kbcop, 3.93216_MHz_XTAL); // same clock as iocop - required for working serial comms
	m_kbcop->set_config(COP400_CKI_DIVISOR_16, COP400_CKO_OSCILLATOR_OUTPUT, true);
	m_kbcop->read_si().set_constant(0);
	m_kbcop->read_l().set(FUNC(lisa_state::kbcop_l_r));
	m_kbcop->write_d().set(FUNC(lisa_state::kbcop_d_w));
	m_kbcop->write_sk().set(FUNC(lisa_state::kbcop_kbd_w));
	m_kbcop->write_so().set(FUNC(lisa_state::kbcop_so_w));
	m_kbcop->read_g().set(FUNC(lisa_state::kbcop_g_r));

	LISAFDC(config, m_fdc);
	m_fdc->write_diag().set(m_via1, FUNC(mos6522_device::write_pb6));
	m_fdc->write_fdir().set(m_ioir, FUNC(input_merger_device::in_w<0>));
	m_fdc->write_fdir().append(m_via0, FUNC(mos6522_device::write_pb4));

	LISAVIDEO(config, m_video, 20.37504_MHz_XTAL);
	m_video->set_ram(m_mainram);
	m_video->write_vint().set(m_ioir, FUNC(input_merger_device::in_w<1>));

	// sound hardware
	SPEAKER(config, "mono").front_center();
	// The keyboard VIA's PB1-PB3 drive a 39K/20K/10K ladder into a
	// follower, whose level the tone on CB2 chops through Q5 (050-4008
	// sheet 5, C-4): eight amplitudes, zero being silence
	static const double speaker_levels[8] = { 0.0, 0.146, 0.285, 0.431, 0.569, 0.715, 0.854, 1.0 };
	SPEAKER_SOUND(config, m_speaker);
	m_speaker->set_levels(8, speaker_levels);
	m_speaker->add_route(ALL_OUTPUTS, "mono", 1.00);

	// software lists
	SOFTWARE_LIST(config, "disk_list").set_original("lisa");

	// via
	MOS6522(config, m_via0, 20.37504_MHz_XTAL / 40); // CPU E clock (nominally 500 kHz)
	m_via0->irq_handler().set_inputline(m_maincpu, 2);

	MOS6522(config, m_via1, 20.37504_MHz_XTAL / 40); // CPU E clock (nominally 500 kHz)
	m_via1->irq_handler().set(m_ioir, FUNC(input_merger_device::in_w<2>));

	// PCLK is the disk controller's 16 MHz divided by 4, and port B has a
	// 3.6864 MHz crystal on RTxCB (050-4008 sheets 2-4)
	SCC8530(config, m_scc, 16_MHz_XTAL / 4);
	m_scc->configure_channels(0, 0, (3.6864_MHz_XTAL).value(), 0);
	// INT goes straight to RSIR/, autovectored at level 6 (050-4009
	// sheet 3, LS148 U12F)
	m_scc->out_int_callback().set_inputline(m_maincpu, 6);

	// Serial A (port 1): RS-232 through 1488/1489, DSR on SYNCA.
	// Serial B (port 2): RS-422 through 26LS30/26LS32, DSR on CTSB; its
	// DCDB is a board signal (PSI/), not a modem line (050-4008 sheet 3)
	m_scc->out_txda_callback().set("rs232a", FUNC(rs232_port_device::write_txd));
	m_scc->out_rtsa_callback().set("rs232a", FUNC(rs232_port_device::write_rts));
	m_scc->out_dtra_callback().set("rs232a", FUNC(rs232_port_device::write_dtr));
	m_scc->out_txdb_callback().set("rs232b", FUNC(rs232_port_device::write_txd));
	m_scc->out_rtsb_callback().set("rs232b", FUNC(rs232_port_device::write_rts));
	// Port B's DTR goes out through an LS04 (050-4008 sheet 3)
	m_scc->out_dtrb_callback().set("rs232b", FUNC(rs232_port_device::write_dtr)).invert();
	// Port A's TRxC drives TxC out (pin 24); RxC in (pin 17) feeds RTxC
	m_scc->out_trxca_callback().set("rs232a", FUNC(rs232_port_device::write_etc));

	rs232_port_device &rs232a(RS232_PORT(config, "rs232a", lisa_rs232_devices, nullptr));
	rs232a.rxc_handler().set(m_scc, FUNC(z80scc_device::rtxca_w));
	rs232a.rxd_handler().set(m_scc, FUNC(z80scc_device::rxa_w));
	rs232a.cts_handler().set(m_scc, FUNC(z80scc_device::ctsa_w));
	rs232a.dcd_handler().set(m_scc, FUNC(z80scc_device::dcda_w));
	rs232a.dsr_handler().set(m_scc, FUNC(z80scc_device::synca_w));

	rs232_port_device &rs232b(RS232_PORT(config, "rs232b", lisa_rs232_devices, nullptr));
	rs232b.rxd_handler().set(m_scc, FUNC(z80scc_device::rxb_w));
	rs232b.dsr_handler().set(m_scc, FUNC(z80scc_device::ctsb_w));

	LISA_MOUSE(config, m_mouse);

	// Expansion slots: slot 1 interrupts at level 5, slot 2 at 4, slot 3
	// at 3 (hardware manual Sep82, 2.6); cards see CPUCK
	LISA_EXP_SLOT(config, "slot1", 20.37504_MHz_XTAL / 4, m_mmu, AS_IO, 0x0000, lisa_exp_cards, nullptr)
		.irq_cb().set_inputline(m_maincpu, 5);
	LISA_EXP_SLOT(config, "slot2", 20.37504_MHz_XTAL / 4, m_mmu, AS_IO, 0x4000, lisa_exp_cards, nullptr)
		.irq_cb().set_inputline(m_maincpu, 4);
	LISA_EXP_SLOT(config, "slot3", 20.37504_MHz_XTAL / 4, m_mmu, AS_IO, 0x8000, lisa_exp_cards, nullptr)
		.irq_cb().set_inputline(m_maincpu, 3);

	APPLEPP_CONNECTOR(config, m_pp, applepp_intf, nullptr);
	m_pp->write_pd().set([this](u8 data) { m_pp_drive_data = data; m_via1->write_pa(data); pp_diagpar_update(); });
	m_pp->write_pchk().set(m_via1, FUNC(mos6522_device::write_pb0));
	m_pp->write_pbsy().set(m_via1, FUNC(mos6522_device::write_pb1));
	m_pp->write_pbsy().append(m_via1, FUNC(mos6522_device::write_ca1));
	m_pp->write_pparity().set([this](int state) { m_pp_drive_parity = state; });
	m_via1->ca2_handler().set(FUNC(lisa_state::pp_strb_w));
	m_via1->writepa_handler().set([this](u8 data) { m_pp_host_data = data; m_pp->pd_w(data); pp_diagpar_update(); });
	m_via1->writepb_handler().set([this](u8 data) {
									  m_pp_dir = BIT(data, 3);
									  pp_diagpar_update();
									  m_pp->prw_w(BIT(data, 3));
									  m_pp->pcmd_w(BIT(data, 4));
									  // PB7 (WCNT, pulled up) clocks PA7-PA2 into the
									  // contrast latch, a 74C174 (sheet 5, D-3)
									  const bool wcnt = BIT(data, 7);
									  if(wcnt && !m_wcnt) {
										  m_contrast = m_pp_host_data >> 2;
										  contrast_update();
									  }
									  m_wcnt = wcnt;
								  });
	// The keyboard VIA's PB7 is CRES/, the drive reset, and PB5 PRES/,
	// which clears the parity latch; CRES/ clears it too (050-4008 sheet 2)
	m_via0->writepb_handler().set([this](u8 data) {
									  m_pp_pres = BIT(data, 5);
									  m_pp_cres = BIT(data, 7);
									  m_pp->pres_w(m_pp_cres);
									  pp_parity_update();
									  m_spk_volume = (data >> 1) & 7;
									  speaker_update();
								  });
	m_via0->cb2_handler().set(FUNC(lisa_state::tone_w));

	config.set_perfect_quantum(m_iocop);

	NVRAM(config, "clock", nvram_device::DEFAULT_ALL_0);
}

void lisa_state::lisa2(machine_config &config)
{
	lisa(config);
	LISA2FDC(config.replace(), m_fdc);
	m_fdc->write_diag().set(m_via1, FUNC(mos6522_device::write_pb6));
	m_fdc->write_fdir().set(m_ioir, FUNC(input_merger_device::in_w<0>));
	m_fdc->write_fdir().append(m_via0, FUNC(mos6522_device::write_pb4));
}

void lisa_state::lisa210(machine_config &config)
{
	lisa(config);

	MACXLFDC(config.replace(), m_fdc);
	m_fdc->write_diag().set(m_via1, FUNC(mos6522_device::write_pb6));
	m_fdc->write_fdir().set(m_ioir, FUNC(input_merger_device::in_w<0>));
	m_fdc->write_fdir().append(m_via0, FUNC(mos6522_device::write_pb4));

	m_mmu->set_addrmap(AS_IO, &lisa_state::lisa210_io_map);

	// No battery pack on this I/O board: the clock offset isn't kept
	config.device_remove("clock");

	// The tone clocks an LS112 J-K flip-flop toggling on falling edges, so
	// the speaker gets half the CB2 frequency (050-4033 sheet 5, U1F)
	m_tone_div2 = true;

	// The parallel port is inside, cabled to the built-in Widget; the
	// back panel has no ProFile connector
	m_pp->set_default_option("widget");

	// via
	m_via0->set_clock(20.37504_MHz_XTAL / 16);
	m_via1->set_clock(20.37504_MHz_XTAL / 16);
}

void lisa_state::macxl(machine_config &config)
{
	lisa210(config);

	MACXLVIDEO(config.replace(), m_video, 20.37504_MHz_XTAL);
	m_video->set_ram(m_mainram);
	m_video->write_vint().set(m_ioir, FUNC(input_merger_device::in_w<1>));
}

void lisa_state::machine_start()
{
	// Leave stopped in reset at power-on, wait for the iocop to turn on the power
	m_maincpu->suspend(SUSPEND_REASON_RESET, true);

	save_item(NAME(m_power_button_forced_pressed));
	save_item(NAME(m_power_on));
	save_item(NAME(m_iocop_select));
	save_item(NAME(m_crdy));
	save_item(NAME(m_iocop_g3_forced_low));
	save_item(NAME(m_iocop_kbd));
	save_item(NAME(m_kbcop_kbd));
	save_item(NAME(m_kbd));
	save_item(NAME(m_kbcop_so));
	save_item(NAME(m_kbcop_d));

	save_item(NAME(m_pp_drive_data));
	save_item(NAME(m_pp_host_data));
	save_item(NAME(m_pp_drive_parity));
	save_item(NAME(m_pp_dir));
	save_item(NAME(m_pp_strb));
	save_item(NAME(m_pp_parity_error));
	save_item(NAME(m_pp_pres));
	save_item(NAME(m_pp_cres));

	m_pp_drive_data = m_pp_host_data = 0xff;
	m_pp_drive_parity = m_pp_dir = m_pp_strb = true;
	m_pp_parity_error = false;
	m_pp_pres = m_pp_cres = true;

	save_item(NAME(m_contrast));
	save_item(NAME(m_wcnt));
	save_item(NAME(m_spk_volume));
	save_item(NAME(m_tone));
	save_item(NAME(m_tone_q));
	m_contrast = 0;
	m_wcnt = true;
	m_spk_volume = 0;
	m_tone = true;
	m_tone_q = false;

	save_item(NAME(m_clock_offset));
	save_item(NAME(m_clock_seeded));
	m_clock_offset = 0;
	if(nvram_device *clock = subdevice<nvram_device>("clock"))
		clock->set_base(&m_clock_offset, sizeof(m_clock_offset));
	m_clock_seeded = false;
	m_clock_timer = timer_alloc(FUNC(lisa_state::clock_track), this);
	m_clock_timer->adjust(attotime::from_seconds(1), 0, attotime::from_seconds(1));

	m_power_button_timer = timer_alloc(FUNC(lisa_state::power_button_release), this);
	m_iocop_g3 = timer_alloc(FUNC(lisa_state::iocop_g3_freed), this);

	m_power_button_forced_pressed = true;
	m_power_on = false;
	m_iocop_g3_forced_low = false;
	m_crdy = false;
	m_iocop_select = 0;
	m_iocop_kbd = false;
	m_kbcop_kbd = false;
	m_kbd = true;
	m_kbcop_so = false;
	m_kbcop_d = 0;
}

// The LS280 sums the VIA-side data byte (the drive's when DR/W is high,
// the VIA's otherwise) with the drive's PARITY/ line, and the LS109
// latches an even sum on the rising edge of PSTRB/.  The latch drives
// CB2 until PRES/ or CRES/ clears it.
void lisa_state::pp_strb_w(int state)
{
	if(state && !m_pp_strb) {
		const u8 data = m_pp_dir ? m_pp_drive_data : m_pp_host_data;
		if(!((std::popcount(data) + m_pp_drive_parity) & 1))
			m_pp_parity_error = true;
	}
	m_pp_strb = state;
	m_pp->pstrb_w(state);
	pp_parity_update();
}

void lisa_state::pp_parity_update()
{
	if(!m_pp_pres || !m_pp_cres)
		m_pp_parity_error = false;
	m_via1->write_cb2(m_pp_parity_error);
}

// DIAGPAR: an LS280 on the connector side of the data bus feeds PB5 its
// even parity (050-4008 sheet 3, U5F)
void lisa_state::pp_diagpar_update()
{
	const u8 data = m_pp_dir ? m_pp_drive_data : m_pp_host_data;
	m_via1->write_pb5(!(std::popcount(data) & 1));
}

// The latch's six bits drive a binary-weighted 10K-320K summing network
// and an inverting stage, so CONT runs linearly from about +7 V at 0
// (white) to +2 V at 63 (black) (050-4008 sheet 5; HW manual Sep82
// 6.7.4).  The video board scales that through R5 into the cathode drive
// of white pixels; black pixels stay black (HW manual 7.3.1).  How R5 is
// set and how the CRT's light follows the drive aren't documented: white
// is taken as linear in CONT, times the R5 setting (default 2, so the
// OSes' normal level, 32, is full white and their dim level visibly
// darker).
void lisa_state::contrast_update()
{
	const double gain = m_contrast_pot->read() / 25.0;
	const double white = std::min(1.0, gain * (63 - m_contrast) / 63.0);
	m_video->white_w(u8(white * 255.0 + 0.5));
}

// The tone switches Q5, which grounds the volume level: the speaker
// sees the level while the tone (after the 2/10's divider) is low
void lisa_state::tone_w(int state)
{
	if(m_tone_div2 && m_tone && !state)
		m_tone_q = !m_tone_q;
	m_tone = state;
	speaker_update();
}

void lisa_state::speaker_update()
{
	const bool q5_on = m_tone_div2 ? m_tone_q : m_tone;
	m_speaker->level_w(q5_on ? 0 : m_spk_volume);
}

void lisa_state::machine_reset()
{
	// The I/O COP restarts with the machine and its firmware clears the
	// clock, so it is seeded again at its next power-on
	m_clock_seeded = false;

	// System reset pulls CRES/, and so PRES/, low
	m_pp_parity_error = false;
	m_via1->write_cb2(0);

	// /RESET clears the contrast latch: full contrast until it's written
	m_contrast = 0;
	contrast_update();

	if(m_power_button_forced_pressed)
		m_power_button_timer->adjust(attotime::from_msec(100));

	// Each memory board fills outward from the 1 MB midpoint: the board in
	// slot 2 down from $0FFFFF, the one in slot 1 up from $100000 (Lisa
	// Hardware Manual, Sep 1982, ch. 5).  The boot ROM finds the ends by
	// writing and reading back; no RAM answers outside the boards.
	const u32 boards = m_memboards->read();
	const offs_t low = 0x100000 - BIT(boards, 2, 2) * 0x80000;
	const offs_t high = 0x100000 + BIT(boards, 0, 2) * 0x80000;
	address_space &ram = m_mmu->space(lisa_mmu_device::AS_RAM);
	ram.unmap_readwrite(0x000000, 0x1fffff);
	if(high > low)
		ram.install_ram(low, high - 1, &m_mainram[low >> 1]);
}

TIMER_CALLBACK_MEMBER(lisa_state::power_button_release)
{
	m_power_button_forced_pressed = false;
}

TIMER_CALLBACK_MEMBER(lisa_state::iocop_g3_freed)
{
	m_iocop_g3_forced_low = false;
}

// KBD is one open-collector line between the I/O COP and the keyboard's
// COP.  The I/O COP drives it from SK; the keyboard COP's SK is also its
// key matrix bank select, and reaches the line only while its SO is high
// (the manual: data goes out "via the LS03 gates"; inferred from the
// 341-0064 firmware, which transmits only with EN = 9).  Driven during the
// scan, the line looked busy to the I/O COP, which reported the keyboard
// unplugged ($80 $FD) after every key.
void lisa_state::kbd_update()
{
	m_kbd = !(m_iocop_kbd || (m_kbcop_kbd && m_kbcop_so));
	if(0)
		logerror("kbd %d %d -> %d (%d)\n", m_iocop_kbd, m_kbcop_kbd, m_kbd, (machine().time().as_ticks(3932160*2)+1)/2);
}

u8 lisa_state::iocop_g_r()
{
	// G3 is the front panel's soft power switch, low while pressed
	const bool pressed = m_power_button_forced_pressed || BIT(m_power->read(), 0);
	u8 g = ((!pressed && !m_iocop_g3_forced_low) ? 8 : 0) | 4;

	switch(m_iocop_select) {
	case 0:
		g |= (m_mouse->right_r() ? 1 : 0) | (m_mouse->left_r() ? 2 : 0);
		break;
	case 1:
		g |= (m_mouse->down_r() ? 1 : 0) | (m_mouse->up_r() ? 2 : 0);
		break;
	case 2:
		g |= m_mouse->buttons_r();
		break;
	case 3:
		g |= 2 | (m_kbd ? 1 : 0);
	}

	//  logerror("iocop g read %d\n", (machine().time().as_ticks(3932160*2)+1)/2);

	return g;
}

u8 lisa_state::kbcop_g_r()
{
	if(m_kbcop_so) {
		// bit3=0 seems to mean reset?
		return 0xe | (m_kbd ? 0 : 1);

	} else {
		int index = (m_kbcop_kbd ? 0x00 : 0x10) | m_kbcop_d;
		return m_keyboard[index]->read();
	}
}

void lisa_state::iocop_kbd_w(int state)
{
	m_iocop_kbd = state;
	kbd_update();
}

void lisa_state::kbcop_kbd_w(int state)
{
	//  logerror("kbcop sk %d\n", state);
	m_kbcop_kbd = state;
	kbd_update();
}

void lisa_state::kbcop_so_w(int state)
{
	m_kbcop_so = state;
	kbd_update();
}

u8 lisa_state::kbcop_l_r()
{
	logerror("kbcop_l_r\n");
	return 0x01;
}

void lisa_state::kbcop_d_w(u8 data)
{
	m_kbcop_d = data;
	//  logerror("kbcop_d_w %x (%03x)\n", data, m_kbcop->pcbase());
}

// The clock lives in the I/O COP's RAM, nibbles 0x10-0x1F (341-0064
// firmware): tenths, seconds, minutes, hours and day of the year in BCD
// from 0x10 up, the year from 1980 in binary at 0x1A, and the 5-nibble
// timer above it; 0x3B holds the mode bits, bits 1-0 non-zero keep it
// counting.  A real Lisa's COP runs on battery while the machine is off;
// the COP here restarts with MAME and its firmware clears the clock, so
// at its first power-on the clock is set from the host's local time plus
// the offset saved in nvram (zero until set in the Office System's
// Clock), and the offset is tracked once a second.  The new I/O board
// (Lisa 2/10, Macintosh XL) has no battery pack: its COP keeps the clock
// only while the machine is plugged in (standby power), so the offset
// lasts for the MAME session and the clock starts from host time.
//
// The year is four bits and the OS accepts only 1981-1995 (OS
// source-clock GET_TIME/SET_TIME), so the host year is replaced by a
// year with the same calendar: same leap status and the same weekday on
// January 1st (2026 becomes 1987), or the same leap status alone if
// there is none.  The search starts at 1987: the Office System's desktop
// still reports the clock as not set with 1981, by a check not in the
// released source.
bool lisa_state::clock_leap(int year)
{
	return !(year % 4) && ((year % 100) || !(year % 400));
}

s32 lisa_state::clock_days_before(int year)
{
	s32 days = 0;
	for(int y = 1980; y < year; y++)
		days += clock_leap(y) ? 366 : 365;
	return days;
}

int lisa_state::clock_year(const system_time::full_time &host) const
{
	const int jan1 = (host.weekday + 7 - host.day % 7) % 7;
	int fallback = 0;
	for(int y = 1987; y <= 1995; y++) {
		if(clock_leap(y) != clock_leap(host.year))
			continue;
		if(!fallback)
			fallback = y;
		// 1980-01-01 was a Tuesday
		if((2 + clock_days_before(y)) % 7 == jan1)
			return y;
	}
	return fallback;
}

// Host local time, moved to the stand-in year, in seconds from 1980
s32 lisa_state::clock_host_seconds() const
{
	system_time now;
	machine().current_datetime(now);
	const auto &t = now.local_time;
	return (clock_days_before(clock_year(t)) + t.day) * 86400 + t.hour * 3600 + t.minute * 60 + t.second;
}

bool lisa_state::clock_read(s32 &seconds)
{
	address_space &ram = m_iocop->space(AS_DATA);
	u8 n[11];
	for(int i = 0; i != 11; i++)
		n[i] = ram.read_byte(0x10 + i) & 0xf;
	if(!(ram.read_byte(0x3b) & 3) || !n[10] || n[10] == 0xf)
		return false;
	for(int i = 0; i != 10; i++)
		if(n[i] > 9)
			return false;
	const int day = n[9] * 100 + n[8] * 10 + n[7];
	if(!day || day > 366)
		return false;
	seconds = (clock_days_before(1980 + n[10]) + day - 1) * 86400
		+ (n[6] * 10 + n[5]) * 3600 + (n[4] * 10 + n[3]) * 60 + n[2] * 10 + n[1];
	return true;
}

void lisa_state::clock_write(s32 seconds)
{
	int year = 1980;
	s32 days = seconds / 86400;
	while(days >= (clock_leap(year) ? 366 : 365) && year < 1995)
		days -= clock_leap(year++) ? 366 : 365;
	const int day = days + 1;
	const int secs = seconds % 86400;
	const int hour = secs / 3600, minute = secs / 60 % 60, second = secs % 60;
	const u8 n[11] = {
		0, u8(second % 10), u8(second / 10), u8(minute % 10), u8(minute / 10), u8(hour % 10), u8(hour / 10),
		u8(day % 10), u8(day / 10 % 10), u8(day / 100), u8(year - 1980) };

	address_space &ram = m_iocop->space(AS_DATA);
	for(int i = 0; i != 11; i++)
		ram.write_byte(0x10 + i, n[i]);
	for(int i = 11; i != 16; i++)
		ram.write_byte(0x10 + i, 0);
	ram.write_byte(0x3b, ram.read_byte(0x3b) | 1);
}

void lisa_state::clock_seed()
{
	clock_write(clock_host_seconds() + m_clock_offset);
	m_clock_seeded = true;
}

TIMER_CALLBACK_MEMBER(lisa_state::clock_track)
{
	// Only a real change of the clock moves the offset: seeding loses the
	// fraction of a second, which would otherwise creep in every run
	s32 seconds;
	if(m_clock_seeded && clock_read(seconds)) {
		const s32 offset = seconds - clock_host_seconds();
		if(std::abs(offset - m_clock_offset) > 2)
			m_clock_offset = offset;
	}
}

void lisa_state::iocop_d_w(u8 data)
{
	bool old_power_on = m_power_on;
	m_power_on = data & 1;
	m_iocop_select = (data >> 1) & 3;
	m_crdy = data & 8;

	if(old_power_on != m_power_on) {
		m_video->power_w(m_power_on);
		if(m_power_on) {
			if(!m_clock_seeded)
				clock_seed();
			m_maincpu->resume(SUSPEND_REASON_RESET);
			m_iocop_g3_forced_low = true;
			m_iocop_g3->adjust(attotime::from_msec(5));
		} else
			m_maincpu->suspend(SUSPEND_REASON_RESET, true);
	}

	m_via0->write_pb6(m_crdy);

	if(0)
	logerror("iocop power %s select %d crdy %d\n",
			 m_power_on ? "on" : "off",
			 m_iocop_select,
			 m_crdy);
}


/* 2008-05 FP:
Small note about natural keyboard support: currently,
- "Clear" (on the Keypad) is mapped to 'F1'
- "Enter" (different from Return) is mapped to 'F2'

   2008-05 FP: Differences in European Layout (based on a couple of pictures found in the web):
- at KEYCODE_ESC, "`  ~" is replaced by "?  #"
- Shift + 3  gives the pound symbol (\xC2\xA3)
- There is no "\  |" key after "]  }"
- There is an additional key at 3rd row, 3rd key from 'L', and it's  "`  ~"
- Between Left Shift and Z there is another key, but the image is not clear on that key
*/

static INPUT_PORTS_START( lisa )
	PORT_START("power")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Power Switch") PORT_CODE(KEYCODE_END)

	// R5 on the video board: how much of the contrast voltage reaches the
	// cathode drive (50 = twice the latch's linear range)
	PORT_START("contrast_pot")
	PORT_ADJUSTER(50, "Video contrast (R5)") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(lisa_state::contrast_pot_changed), 0)

	// In kab, b = line number, a = low bit of r.  Two top bits of r are the bit number in the port

	PORT_START("k00")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Keypad Clear") PORT_CODE(KEYCODE_NUMLOCK) PORT_CHAR(UCHAR_MAMEKEY(F1))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_MINUS)             PORT_CHAR('-') PORT_CHAR('_')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_E)             PORT_CHAR('e') PORT_CHAR('E')

	PORT_START("k01")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_SLASH_PAD)         PORT_CHAR(UCHAR_MAMEKEY(MINUS_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_EQUALS)            PORT_CHAR('=') PORT_CHAR('+')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_6)             PORT_CHAR('6') PORT_CHAR('^')

	PORT_START("k02")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Keypad + [\xe2\x97\x80]") PORT_CODE(KEYCODE_ASTERISK) PORT_CHAR(UCHAR_MAMEKEY(PLUS_PAD))
#if 1
	/* US layout: scan code $42 (keyboard firmware scan table) */
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_BACKSLASH)         PORT_CHAR('\\') PORT_CHAR('|')
#else
	/* European layout */
	/* 2008-05 FP: Differences in European Layout (based on a couple of pictures found in the web):
	- at KEYCODE_ESC, "`  ~" is replaced by "?  #"
	- Shift + 3  gives the pound symbol (\xC2\xA3)
	- There is no "\  |" key after "]  }"
	- There is an additional key at 3rd row, 3rd key from 'L', and it's  "`  ~"
	- Between Left Shift and Z there is another key, but the image is not clear on that key
	*/
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("~  `") PORT_CODE(KEYCODE_BACKSLASH2)
#endif
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_7)             PORT_CHAR('7') PORT_CHAR('&')

	PORT_START("k03")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Keypad * [\xe2\x96\xb6]") PORT_CODE(KEYCODE_MINUS_PAD) PORT_CHAR(UCHAR_MAMEKEY(ASTERISK))
#if 1
	/* scan code $43 is the "< >" key, not on the US keyboard */
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_UNUSED)
#else
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_BACKSLASH)         PORT_CHAR('\\') PORT_CHAR('|') // this one would be 2nd row, 3rd key from 'P'
#endif
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_8)             PORT_CHAR('8') PORT_CHAR('*')

	PORT_START("k04")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_7_PAD)             PORT_CHAR(UCHAR_MAMEKEY(7_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_P)             PORT_CHAR('p') PORT_CHAR('P')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_5)             PORT_CHAR('5') PORT_CHAR('%')

	PORT_START("k05")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_8_PAD)             PORT_CHAR(UCHAR_MAMEKEY(8_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_BACKSPACE)     PORT_CHAR(8)
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_R)             PORT_CHAR('r') PORT_CHAR('R')

	PORT_START("k06")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_9_PAD)             PORT_CHAR(UCHAR_MAMEKEY(9_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Enter") PORT_CODE(KEYCODE_MENU) PORT_CHAR(UCHAR_MAMEKEY(F2))
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_T)             PORT_CHAR('t') PORT_CHAR('T')

	PORT_START("k07")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Keypad / [\xe2\x96\xb2]") PORT_CODE(KEYCODE_PLUS_PAD) PORT_CHAR(UCHAR_MAMEKEY(SLASH_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_Y)             PORT_CHAR('y') PORT_CHAR('Y')

	PORT_START("k08")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_4_PAD)             PORT_CHAR(UCHAR_MAMEKEY(4_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Return") PORT_CODE(KEYCODE_ENTER) PORT_CHAR(13)
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_ESC)           PORT_CHAR('`') PORT_CHAR('~')

	PORT_START("k09")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_5_PAD)             PORT_CHAR(UCHAR_MAMEKEY(5_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_0_PAD)         PORT_CHAR(UCHAR_MAMEKEY(0_PAD))
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_F)             PORT_CHAR('f') PORT_CHAR('F')

	PORT_START("k0a")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_6_PAD)             PORT_CHAR(UCHAR_MAMEKEY(6_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_G)             PORT_CHAR('g') PORT_CHAR('G')

	PORT_START("k0b")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Keypad , [\xe2\x96\xbc]") PORT_CODE(KEYCODE_COMMA_PAD) PORT_CHAR(UCHAR_MAMEKEY(COMMA_PAD))    // this one would be between '+' and 'Enter' on a modern keypad.
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_H)             PORT_CHAR('h') PORT_CHAR('H')

	PORT_START("k0c")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_DEL_PAD)           PORT_CHAR(UCHAR_MAMEKEY(DEL_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_SLASH)         PORT_CHAR('/') PORT_CHAR('?')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_V)             PORT_CHAR('v') PORT_CHAR('V')

	PORT_START("k0d")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_2_PAD)             PORT_CHAR(UCHAR_MAMEKEY(2_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_1_PAD)         PORT_CHAR(UCHAR_MAMEKEY(1_PAD))
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_C)             PORT_CHAR('c') PORT_CHAR('C')

	PORT_START("k0e")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_3_PAD)             PORT_CHAR(UCHAR_MAMEKEY(3_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Right Option") PORT_CODE(KEYCODE_RALT) PORT_CHAR(UCHAR_MAMEKEY(RALT))
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_B)             PORT_CHAR('b') PORT_CHAR('B')

	PORT_START("k0f")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_ENTER_PAD)         PORT_CHAR(UCHAR_MAMEKEY(ENTER_PAD))
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_N)             PORT_CHAR('n') PORT_CHAR('N')

	PORT_START("k10")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_9)             PORT_CHAR('9') PORT_CHAR('(')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_A)             PORT_CHAR('a') PORT_CHAR('A')

	PORT_START("k11")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_0)             PORT_CHAR('0') PORT_CHAR(')')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_2)             PORT_CHAR('2') PORT_CHAR('@')

	PORT_START("k12")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_U)             PORT_CHAR('u') PORT_CHAR('U')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_3)             PORT_CHAR('3') PORT_CHAR('#')

	PORT_START("k13")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_I)             PORT_CHAR('i') PORT_CHAR('I')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_4)             PORT_CHAR('4') PORT_CHAR('$')

	PORT_START("k14")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_J)             PORT_CHAR('j') PORT_CHAR('J')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_1)             PORT_CHAR('1') PORT_CHAR('!')

	PORT_START("k15")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_K)             PORT_CHAR('k') PORT_CHAR('K')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_Q)             PORT_CHAR('q') PORT_CHAR('Q')

	PORT_START("k16")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_OPENBRACE)     PORT_CHAR('[') PORT_CHAR('{')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_S)             PORT_CHAR('s') PORT_CHAR('S')

	PORT_START("k17")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_CLOSEBRACE)    PORT_CHAR(']') PORT_CHAR('}')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_W)             PORT_CHAR('w') PORT_CHAR('W')

	PORT_START("k18")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_M)             PORT_CHAR('m') PORT_CHAR('M')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_TAB)           PORT_CHAR('\t')

	PORT_START("k19")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_L)             PORT_CHAR('l') PORT_CHAR('L')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_Z)             PORT_CHAR('z') PORT_CHAR('Z')

	PORT_START("k1a")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_COLON)         PORT_CHAR(';') PORT_CHAR(':')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_X)             PORT_CHAR('x') PORT_CHAR('X')

	PORT_START("k1b")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_QUOTE)         PORT_CHAR('\'') PORT_CHAR('"')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_D)             PORT_CHAR('d') PORT_CHAR('D')

	PORT_START("k1c")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_SPACE)         PORT_CHAR(' ')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Left Option") PORT_CODE(KEYCODE_LALT)                 PORT_CHAR(UCHAR_MAMEKEY(LALT))

	PORT_START("k1d")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_COMMA)         PORT_CHAR(',') PORT_CHAR('<')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Alpha Lock") PORT_CODE(KEYCODE_CAPSLOCK) PORT_TOGGLE  PORT_CHAR(UCHAR_MAMEKEY(CAPSLOCK))

	PORT_START("k1e")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_STOP)          PORT_CHAR('.') PORT_CHAR('>')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Shift") PORT_CODE(KEYCODE_LSHIFT) PORT_CODE(KEYCODE_RSHIFT) PORT_CHAR(UCHAR_SHIFT_1) // both Shift keys send $7E

	PORT_START("k1f")
	PORT_BIT(1, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(2, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(4, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_CODE(KEYCODE_O)             PORT_CHAR('o') PORT_CHAR('O')
	PORT_BIT(8, IP_ACTIVE_LOW, IPT_KEYBOARD) PORT_NAME("Command") PORT_CODE(KEYCODE_LCONTROL)                 PORT_CHAR(UCHAR_SHIFT_2)

	// Apple shipped two 512K boards; a lone board goes in slot 1
	// (Lisa Technical Procedures, Mar 1985)
	PORT_START("memboards")
	PORT_CONFNAME(0x03, 0x01, "Memory board, slot 1")
	PORT_CONFSETTING(   0x00, "None")
	PORT_CONFSETTING(   0x01, "512K")
	PORT_CONFSETTING(   0x02, "1M")
	PORT_CONFNAME(0x0c, 0x04, "Memory board, slot 2")
	PORT_CONFSETTING(   0x00, "None")
	PORT_CONFSETTING(   0x04, "512K")
	PORT_CONFSETTING(   0x08, "1M")
INPUT_PORTS_END

// The later machines default to the most the two slots take, 2 MB; the
// original Lisa keeps the shipped 1 MB
static INPUT_PORTS_START( lisa2 )
	PORT_INCLUDE(lisa)

	PORT_MODIFY("memboards")
	PORT_CONFNAME(0x03, 0x02, "Memory board, slot 1")
	PORT_CONFSETTING(   0x00, "None")
	PORT_CONFSETTING(   0x01, "512K")
	PORT_CONFSETTING(   0x02, "1M")
	PORT_CONFNAME(0x0c, 0x08, "Memory board, slot 2")
	PORT_CONFSETTING(   0x00, "None")
	PORT_CONFSETTING(   0x04, "512K")
	PORT_CONFSETTING(   0x08, "1M")
INPUT_PORTS_END

	/* Note we're missing a whole bunch of lisa bootrom revisions; based on http://www.cs.dartmouth.edu/~woz/bootrom.pdf :
	?A?(10/12/82) ?B?(11/19/82) ?C?(1/28/83) D(5/12/83) 3B(9/8/83) E(10/20/83) F(12/21/83) G(2/8/84) and H(2/24/84) are known to exist. Earlier prototypes existed as well. Only F and H are dumped. */
	/* Based on http://www.cs.dartmouth.edu/~woz/bootrom.pdf and other information, at least the following systems existed:
	 * Lisa: two 890K twiggy drives, old MB (slow 500khz-clock parallel port via), old I/O board w/io40 disk ROM, supports profile HDD, all bootrom revs (practically speaking, it only appeared with bootroms A, B, C, D, E or F)
	 * Lisa2 (aka Lisa2/5): one 400K SSDD drive, old MB (slow 500khz-clock parallel port via), old I/O board w/ioa8 disk ROM, supports profile HDD, bootrom revs "3B", E, F, G, H
	 * Lisa2/10: one 400K SSDD drive, new MB (fast 1.25MHz-clock parallel port via), new i/o board w/ioa8 disk rom, internal widget 10mb drive (no profile hdd ports), bootrom revs F, G, H
	 * MacXL: one 400K SSDD drive, new MB (fast 1.25MHz-clock parallel port via), new I/O board w/io88 disk rom, internal widget 10mb drive (no profile hdd ports), bootrom rev 3A, different screen aspect, no serial number in video state rom so lisa office would not run
	 * Sun-remanufactured MacXL: one 800K DSDD drive, new MB (fast 1.25MHz-clock parallel port via), sun-made custom disk rom (3 revisions exist), internal custom 10mb,20mb, or 40mb drive (?no profile hdd ports?), bootrom rev 3A, different screen aspect, no serial number in video state rom so lisa apps would not run
	 */
		/* the old I/O board has a battery pack on it which often leaks and destroys the board, and has a socket for an amd 2915 math co-procesor; the new I/O board lacks the battery pack and the socket for the coprocessor, and integrates some of the function of the old twiggy-to-400k drive convertor board (which all lisa2/5s had) on it, requiring a mod to be done to the old convertor if used with a new I/O board.*/
	/* Twiggy disk format notes: twiggy disks seem to have wide '48tpi' heads, but cram 62.5tpi on the media by closely spacing the tracks! Twiggy media is DSHD-grade (needing strong magnetic field to set due to high data rate, see http://www.folklore.org/StoryView.py?project=Macintosh&story=Hide_Under_This_Desk.txt). The twiggy format is *PROBABLY* GCR encoding similar to apple2 and mac800k. The disks are 5.25" disks with TWO holes for the drive heads on both sides of the media, and the write protect notch in an unusual place (the index hole is in its normal position, though). By using variable motor speed similar to the later apple 3.5" disks, double sided disks, and tight track spacing, 871,424 bytes are stored per disk. see http://www.brouhaha.com/~eric/retrocomputing/lisa/twiggy.html
	The drives were notoriously unreliable and were replaced by a single SSDD Sony-made varialble speed 400k drive in the lisa2, which was also used on the original macintosh. */
	/* which systems used the 341-0193-A parallel interface card rom? */


ROM_START( lisa ) /* with twiggy drives, io40 i/o rom; technically any of the bootroms will work on this. */
	ROM_REGION16_BE(0x4000,"maincpu",0)   /* 68k rom and ram */
	ROM_DEFAULT_BIOS( "revh" )

	ROM_SYSTEM_BIOS( 0, "revh", "LISA Bootrom Rev H (2/24/84)")
	ROMX_LOAD("341-0175-h", 0x000000, 0x2000, CRC(adfd4516) SHA1(97a89ce1218b8aa38f69f92f6f363f435c887914), ROM_SKIP(1) | ROM_BIOS(0)) // 341-0175-H LISA Bootrom Rev H (2/24/84) (High)
	ROMX_LOAD("341-0176-h", 0x000001, 0x2000, CRC(546d6603) SHA1(2a81e4d483f50ae8a2519621daeb7feb440a3e4d), ROM_SKIP(1) | ROM_BIOS(0)) // 341-0176-H LISA Bootrom Rev H (2/24/84) (Low)

	ROM_SYSTEM_BIOS( 1, "revg", "LISA Bootrom Rev G (2/08/84)") // limited test release before release of rom rev H
	ROMX_LOAD("341-0175-g", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(1)) // 341-0175-G LISA Bootrom Rev G (2/08/84) (High)
	ROMX_LOAD("341-0176-g", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(1)) // 341-0176-G LISA Bootrom Rev G (2/08/84) (Low)

	ROM_SYSTEM_BIOS( 2, "revf", "LISA Bootrom Rev F (12/21/83)")
	ROMX_LOAD("341-0175-f", 0x000000, 0x2000, CRC(701b9dab) SHA1(b116e5fada7b9a51f1b6e25757b2814d1b2737a5), ROM_SKIP(1) | ROM_BIOS(2)) // 341-0175-F LISA Bootrom Rev F (12/21/83) (High)
	ROMX_LOAD("341-0176-f", 0x000001, 0x2000, CRC(036010b6) SHA1(ac93e6dbe4ce59396d7d191ee3e3e79a504e518f), ROM_SKIP(1) | ROM_BIOS(2)) // 341-0176-F LISA Bootrom Rev F (12/21/83) (Low)

	ROM_SYSTEM_BIOS( 3, "reve", "LISA Bootrom Rev E (10/20/83)")
	ROMX_LOAD("341-0175-e", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(3)) // 341-0175-E LISA Bootrom Rev E (10/20/83) (High)
	ROMX_LOAD("341-0176-e", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(3)) // 341-0176-E LISA Bootrom Rev E (10/20/83) (Low)

	ROM_SYSTEM_BIOS( 4, "revd", "LISA Bootrom Rev D (5/12/83)")
	ROMX_LOAD("341-0175-d", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(4)) // 341-0175-D LISA Bootrom Rev D (5/12/83) (High)
	ROMX_LOAD("341-0176-d", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(4)) // 341-0176-D LISA Bootrom Rev D (5/12/83) (Low)

	ROM_SYSTEM_BIOS( 5, "revc", "LISA Bootrom Rev C (1/28/83?)")
	ROMX_LOAD("341-0175-c", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(5)) // 341-0175-C LISA Bootrom Rev C (1/28/83) (High)
	ROMX_LOAD("341-0176-c", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(5)) // 341-0176-C LISA Bootrom Rev C (1/28/83) (Low)

	ROM_SYSTEM_BIOS( 6, "revb", "LISA Bootrom Rev B (11/19/82?)")
	ROMX_LOAD("341-0175-b", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(6)) // 341-0175-B LISA Bootrom Rev B (11/19/82?) (High)
	ROMX_LOAD("341-0176-b", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(6)) // 341-0176-B LISA Bootrom Rev B (11/19/82?) (Low)

	ROM_SYSTEM_BIOS( 7, "reva", "LISA Bootrom Rev A (10/12/82?)") // possibly only prototypes
	ROMX_LOAD("341-0175-a", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(7)) // 341-0175-A LISA Bootrom Rev A (10/12/82?) (High)
	ROMX_LOAD("341-0176-a", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(7)) // 341-0176-A LISA Bootrom Rev A (10/12/82?) (Low)

	ROM_REGION( 0x400, "iocop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

	ROM_REGION( 0x400, "kbcop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

	ROM_REGION(0x4000,"profile", 0)     // Profile/5 HDD
	ROM_LOAD("341-0080-b", 0x0000, 0x800, CRC(26df0b8d) SHA1(08f6689afb517e0a2bdaa48433003e62a66ae3c7)) // 341-0080-B z8 MCU piggyback ROM (optional)

	// TODO: the 341-0193-A parallel interface card rom should be loaded here as well for the lisa 1 and 2/5?
ROM_END

ROM_START( lisa2 ) /* internal apple codename was 'pepsi'; has one SSDD 400K drive, ioa8 i/o rom */
	ROM_REGION16_BE(0x4000,"maincpu",0)   /* 68k rom and ram */
	ROM_DEFAULT_BIOS( "revh" )

	ROM_SYSTEM_BIOS( 0, "revh", "LISA Bootrom Rev H (2/24/84)")
	ROMX_LOAD("341-0175-h", 0x000000, 0x2000, CRC(adfd4516) SHA1(97a89ce1218b8aa38f69f92f6f363f435c887914), ROM_SKIP(1) | ROM_BIOS(0)) // 341-0175-H LISA Bootrom Rev H (2/24/84) (High)
	ROMX_LOAD("341-0176-h", 0x000001, 0x2000, CRC(546d6603) SHA1(2a81e4d483f50ae8a2519621daeb7feb440a3e4d), ROM_SKIP(1) | ROM_BIOS(0)) // 341-0176-H LISA Bootrom Rev H (2/24/84) (Low)

	ROM_SYSTEM_BIOS( 1, "revg", "LISA Bootrom Rev G (2/08/84)") // limited test release before release of rom rev H
	ROMX_LOAD("341-0175-g", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(1)) // 341-0175-G LISA Bootrom Rev G (2/08/84) (High)
	ROMX_LOAD("341-0176-g", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(1)) // 341-0176-G LISA Bootrom Rev G (2/08/84) (Low)

	ROM_SYSTEM_BIOS( 2, "revf", "LISA Bootrom Rev F (12/21/83)")
	ROMX_LOAD("341-0175-f", 0x000000, 0x2000, CRC(701b9dab) SHA1(b116e5fada7b9a51f1b6e25757b2814d1b2737a5), ROM_SKIP(1) | ROM_BIOS(2)) // 341-0175-F LISA Bootrom Rev F (12/21/83) (High)
	ROMX_LOAD("341-0176-f", 0x000001, 0x2000, CRC(036010b6) SHA1(ac93e6dbe4ce59396d7d191ee3e3e79a504e518f), ROM_SKIP(1) | ROM_BIOS(2)) // 341-0176-F LISA Bootrom Rev F (12/21/83) (Low)

	ROM_SYSTEM_BIOS( 3, "reve", "LISA Bootrom Rev E (10/20/83)")
	ROMX_LOAD("341-0175-e", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(3)) // 341-0175-E LISA Bootrom Rev E (10/20/83) (High)
	ROMX_LOAD("341-0176-e", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(3)) // 341-0176-E LISA Bootrom Rev E (10/20/83) (Low)

	ROM_SYSTEM_BIOS( 4, "rev3b", "LISA Bootrom Rev 3B (9/8/83)") // Earliest lisa2 rom, prototype.
	ROMX_LOAD("341-0175-3b", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(4)) // ?label? 341-0175-3b LISA Bootrom Rev 3B (9/8/83) (High)
	ROMX_LOAD("341-0176-3b", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(4)) // ?label? 341-0176-3b LISA Bootrom Rev 3B (9/8/83) (Low)

	ROM_REGION( 0x400, "iocop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

	ROM_REGION( 0x400, "kbcop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

	ROM_REGION(0x4000,"profile", 0)     // Profile/5 HDD
	ROM_LOAD("341-0080-b", 0x0000, 0x800, CRC(26df0b8d) SHA1(08f6689afb517e0a2bdaa48433003e62a66ae3c7)) // 341-0080-B z8 MCU piggyback ROM (optional)

	// TODO: the 341-0193-A parallel interface card rom should be loaded here as well for the lisa 1 and 2/5?
ROM_END

ROM_START( lisa210 ) // newer motherboard and I/O board; has io88 I/O ROM, built in widget HDD
	ROM_REGION16_BE(0x204000,"maincpu", 0)  // 68k ROM and RAM
	ROM_DEFAULT_BIOS( "revh" )
	ROM_SYSTEM_BIOS(0, "revh", "LISA Bootrom Rev H (2/24/84)")
	ROMX_LOAD("341-0175-h", 0x000000, 0x2000, CRC(adfd4516) SHA1(97a89ce1218b8aa38f69f92f6f363f435c887914), ROM_SKIP(1) | ROM_BIOS(0)) // 341-0175-H LISA Bootrom Rev H (2/24/84) (High)
	ROMX_LOAD("341-0176-h", 0x000001, 0x2000, CRC(546d6603) SHA1(2a81e4d483f50ae8a2519621daeb7feb440a3e4d), ROM_SKIP(1) | ROM_BIOS(0)) // 341-0176-H LISA Bootrom Rev H (2/24/84) (Low)

	ROM_SYSTEM_BIOS(1, "revg", "LISA Bootrom Rev G (2/08/84)") // limited test release before release of rom rev H
	ROMX_LOAD("341-0175-g", 0x000000, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(1)) // 341-0175-G LISA Bootrom Rev G (2/08/84) (High)
	ROMX_LOAD("341-0176-g", 0x000001, 0x2000, NO_DUMP, ROM_SKIP(1) | ROM_BIOS(1)) // 341-0176-G LISA Bootrom Rev G (2/08/84) (Low)

	ROM_SYSTEM_BIOS(2, "revf", "LISA Bootrom Rev F (12/21/83)")
	ROMX_LOAD("341-0175-f", 0x000000, 0x2000, CRC(701b9dab) SHA1(b116e5fada7b9a51f1b6e25757b2814d1b2737a5), ROM_SKIP(1) | ROM_BIOS(2)) // 341-0175-F LISA Bootrom Rev F (12/21/83) (High)
	ROMX_LOAD("341-0176-f", 0x000001, 0x2000, CRC(036010b6) SHA1(ac93e6dbe4ce59396d7d191ee3e3e79a504e518f), ROM_SKIP(1) | ROM_BIOS(2)) // 341-0176-F LISA Bootrom Rev F (12/21/83) (Low)

	ROM_REGION( 0x400, "iocop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

	ROM_REGION( 0x400, "kbcop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

	ROM_REGION(0x4000,"widget", 0)      // Widget HDD controller
	ROM_LOAD("341-0288-a", 0x0000, 0x0800, CRC(a26ef1c6) SHA1(5aaeb6ff7f7d4f7ce7c70402f75e82533635dda4)) // 341-0288-A z8 MCU piggyback ROM
	ROM_LOAD("341-0289-d", 0x2000, 0x2000, CRC(25e86e95) SHA1(72a346c2074d2256adde491b930023ebdcb5f51a)) // 341-0289-D external rom on widget board

	ROM_REGION(0x100,"gfx1", 0)     // video ROM (includes S/N)
	ROM_LOAD("vidstate.rom", 0x00, 0x100, CRC(75904783) SHA1(3b0023bd90f2ca1be0b099160a566b044856885d))
ROM_END

ROM_START( macxl )
	ROM_REGION16_BE(0x4000,"maincpu", 0)  /* 68k rom and ram */
	ROM_LOAD16_BYTE("341-0347-a", 0x000000, 0x2000, CRC(80add605) SHA1(82215688b778d8c712a8186235f7981e3dc4dd7f)) // 341-0347-A Mac XL '3A' Bootrom Hi (boot3a.hi)
	ROM_LOAD16_BYTE("341-0346-a", 0x000001, 0x2000, CRC(edf5222f) SHA1(b0388ee8dbbc51a2d628473dc29b65ce913fcd76)) // 341-0346-A Mac XL '3A' Bootrom Lo (boot3a.lo)

	ROM_REGION( 0x400, "iocop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

	ROM_REGION( 0x400, "kbcop", 0 )
	ROM_LOAD("341-0064a.u9f", 0x000, 0x400, CRC(e6849910) SHA1(d46e67df75c9e3e773d20542fb9d5b1d2ac0fb9b))

#if 1
	ROM_REGION(0x1000,"fdccpu", 0)      // 6504 RAM and ROM
	ROM_LOAD("341-0281-d", 0x0000, 0x1000, CRC(e343fe74) SHA1(a0e484ead2d2315fca261f39fff2f211ff61b0ef)) // 341-0281-D LISA 2/10 Disk Rom (io88), supports widget on internal port
#else
	ROM_REGION(0x1000,"fdccpu", 0)      // 6504 RAM and ROM
	ROM_LOAD("341-8003-c", 0x0000, 0x1000, CRC(8c67959a) SHA1(aa446b0c4acb4cb6c9d0adfbbea900fb8c04c1e9)) // 341-8003-C Sun Mac XL Disk rom for 800k drives (Rev C, from Goodwill XL) (io88800k)
	// Note: there are two earlier/alternate versions of this ROM as well which are dumped
#endif

	ROM_REGION(0x100,"gfx1", 0)     // video ROM (includes S/N)
	ROM_LOAD("341-0348a_mb7118e.u6c", 0x00, 0x100, CRC(778fc5d9) SHA1(ec2533a6bd9e75d02fa69754fb82c7c28f0366ab))
ROM_END

} // anonymous namespace

/*    YEAR  NAME     PARENT  COMPAT  MACHINE  INPUT  CLASS       INIT          COMPANY           FULLNAME */
COMP( 1983, lisa,    0,      0,      lisa,    lisa,  lisa_state, empty_init,   "Apple Computer", "Lisa",         MACHINE_SUPPORTS_SAVE )
COMP( 1984, lisa2,   0,      0,      lisa2,   lisa2, lisa_state, empty_init,   "Apple Computer", "Lisa2",        MACHINE_SUPPORTS_SAVE )
COMP( 1984, lisa210, lisa2,  0,      lisa210, lisa2, lisa_state, empty_init,   "Apple Computer", "Lisa2/10",     MACHINE_SUPPORTS_SAVE )
COMP( 1985, macxl,   lisa2,  0,      macxl,   lisa2, lisa_state, empty_init,   "Apple Computer", "Macintosh XL", MACHINE_SUPPORTS_SAVE )
