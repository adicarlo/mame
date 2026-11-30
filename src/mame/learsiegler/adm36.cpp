// license:BSD-3-Clause
// copyright-holders:AJR
/************************************************************************************************************

    Lear Siegler ADM 36 Video Display Terminal.

    The detachable keyboard (adm36_kbd.cpp) is controlled serially through the PIO.

************************************************************************************************************/

#include "emu.h"
#include "adm36_kbd.h"
#include "bus/rs232/rs232.h"
#include "cpu/z80/z80.h"
#include "machine/er1400.h"
#include "machine/z80ctc.h"
#include "machine/z80pio.h"
#include "machine/z80sio.h"
#include "video/tms9927.h"

#include "screen.h"

#include "adm36.lh"

#include <algorithm>
#include <iterator>


namespace {

class adm36_state : public driver_device
{
public:
	adm36_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_earom(*this, "earom")
		, m_pio(*this, "pio")
		, m_kbd(*this, "kbd")
		, m_vtac(*this, "vtac")
		, m_screen(*this, "screen")
		, m_chargen(*this, "chargen")
		, m_vram(*this, "vram%u", 0U)
		, m_monitor(*this, "MONITOR")
	{
	}

	void adm36(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	void pio_pa_w(u8 data);
	u8 pio_pb_r();
	void pio_pb_w(u8 data);
	void vsyn_w(int state);
	void hsyn_w(int state);
	void update_rc();
	void u28_w(u8 data);
	void iocs6_w(u8 data);
	void iocs7_w(u8 data);
	void ksi_w(int state);
	void dsr_w(int state);

	void mem_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	required_device<z80_device> m_maincpu;
	required_device<er1400_device> m_earom;
	required_device<z80pio_device> m_pio;
	required_device<adm36_keyboard_device> m_kbd;
	required_device<crt5037_device> m_vtac;
	required_device<screen_device> m_screen;
	required_region_ptr<u8> m_chargen;
	required_shared_ptr_array<u8, 2> m_vram;
	required_ioport m_monitor;

	u8 m_pa = 0;
	u8 m_u28 = 0; // 74LS273 U28 (IOCS5): bit 0 PGSEL, bit 1 FLREV, bit 3 C2, bit 4 C1, bit 6 unused HSYN-side output

	// Row sequencer, schematic sheet 2
	u8 m_u62 = 0; // 74LS273 first stage, loaded by IOCS7: DHT, /DWD, count inhibit, row slot
	u8 m_u61 = 0; // 74LS273 second stage, copies U62 once per HSYN
	u8 m_u48 = 0; // 74LS191 raster line counter (counts up)
	u8 m_u63 = 0; // 74LS191 row length counter (counts down)
	bool m_rclken = true; // U40 74LS113: raster counter enable
	bool m_hsyn = false; // VTAC HSYNC pulse in progress (U63's clock, /HSYN, is low)
	bool m_rc_low = false; // U63 ripple clock output (/RC, wired to the Z80 /NMI) is low
	// Per-scan-line row state as latched at the start of each line: bits 0-4 row slot,
	// bits 5-8 raster line within the character row, bit 9 double-wide, bit 10 double-high,
	// bit 11 valid
	u16 m_line[512] = { };
	bool m_vsyn = false;
	bool m_ksi = false; // PIO port B bit 7: keyboard P47 pin level
	bool m_dsr = false; // PIO port B bit 6: modem DSR
};


u32 adm36_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	// Video output stage, schematic sheet 5: two open-collector gates of U21 (pins 8 and 11) pull
	// the base of PNP Q5 down through different resistors, so "reduced", "normal" and "bold"
	// are three current levels: gate A alone (R18 1K + CR11), gate B alone (R17 680 + CR12),
	// and both together.  The Q5 stage is fed from the BRI filter (PIO A1 pulse width, two
	// 56K/2.2uF poles into a x2.5 amplifier), so the absolute levels follow the SET-UP A
	// brightness setting.  The ratios below come from a model of that stage at the firmware's
	// default brightness (BRI high 57% of the time, emitter node about 5.3 V): the collector
	// level for A : B : A+B is roughly 0.53 : 0.70 : 1.  The model assumes ideal 0.65 V
	// junctions and beta 100 and ignores the monitor's own transfer curve, so the ratios are
	// approximate.
	// The ordering option of a P31 green phosphor tube in place of the standard P4 white
	// (User's Manual, Options) tints the same three levels; the P31 colour is approximate.
	const rgb_t phosphor = BIT(m_monitor->read(), 0) ? rgb_t(0x33, 0xff, 0x33) : rgb_t::white();
	const auto level = [&phosphor] (u8 l) { return rgb_t(phosphor.r() * l / 0xff, phosphor.g() * l / 0xff, phosphor.b() * l / 0xff); };
	const rgb_t DIM = level(0x88);
	const rgb_t NORMAL = level(0xb2);
	const rgb_t BOLD = level(0xff);

	bitmap.fill(rgb_t::black(), cliprect);
	if (m_vtac->screen_reset())
		return 0;

	const rectangle &visarea = screen.visible_area();
	const int cols = visarea.width() / 9;

	rectangle cursor;
	const bool have_cursor = m_vtac->cursor_bounds(cursor);
	// PIO A bit 2 (CRBK) gates the cursor through U54 and bit 3 (FDBK) is the field blink
	// phase seen by U55.  Both are square waves that the firmware generates itself from its
	// 1 kHz tick (see pio_pa_w), not from the video timing.  CRBK high shows the cursor
	// (inferred from the schematic gate structure, and it is high for 75% of the cycle).
	const bool cursor_on = have_cursor && BIT(m_pa, 2);
	const bool cursor_block = !BIT(m_pa, 5); // PIO A5 (CURMD): set for the underline cursor (from SET-UP B)
	const bool fdbk = BIT(m_pa, 3);
	const bool flrev = BIT(m_u28, 1); // U28 Q5 (FLREV): SET-UP B background light, ESC [ ? 5 h
	const int cursor_col = cursor.left() / 9;

	// Every scan line is drawn from the row state that hsyn_w latched for it, the way the
	// hardware does: the row slot and the width/height flags from U61/U62, the raster line
	// from U44.  Nothing here reads the firmware's own row list.
	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		const u16 ls = m_line[y];
		if (!BIT(ls, 11))
			continue;

		// Address translator U49/U50: the slot's two low bits select one of the four 1K
		// RAM chips, the rest count 144-byte row groups within the chip.  The same
		// translation is used for the character (E000) and attribute (F000) RAMs.
		const int slot = ls & 0x1f;
		const offs_t base = (((slot & 3) << 10) + (slot >> 2) * 144) & 0xfff;
		const int r = (ls >> 5) & 15; // raster line within the character row
		const bool double_wide = BIT(ls, 9);
		const bool in_cursor_row = cursor_on && y >= cursor.top() && y <= cursor.bottom();
		u32 *p = &bitmap.pix(y);

		for (int col = 0; col < cols; col += (double_wide ? 2 : 1))
		{
			const u8 c = m_vram[0][(base + col) & 0xfff];
			const u8 a = m_vram[1][(base + col) & 0xfff];

			// Attribute bits 0-3 are active low: the firmware writes 0x0f for plain text
			// and clears bit 0 for underline, bit 1 for reverse, bit 2 for blink and
			// bit 3 for bold; bit 5 set is reduced intensity (all found by sending SGR
			// sequences).  U70 latches them as VD8-VD13 and sheet 5 combines them:
			//   X = VD13 | (!FDBK & !VD10)   reduced, or blink in its off phase
			//   Y = FLREV ^ VD9              0 when the cell is displayed reversed
			//   inverted when X = Y = 0 (U53 OR into U23/U22 2Q)
			//   gate A on when VD11 ^ X ^ Y, gate B on when !(VD11 & (X ^ Y))   (U23, U20, U12, U9)
			// So a reduced cell is never inverted, bold plus reduced is normal intensity,
			// a reversed cell is lit one step lower than the same cell unreversed (plain text
			// reversed is lit at reduced intensity, bold text reversed at normal), and a
			// blinking cell alternates between normal and reduced.  Inferred: the idle level of
			// the cursor term U21 pin 6 (taken as high).
			const bool underline = !BIT(a, 0);
			const bool x_term = BIT(a, 5) || (!fdbk && BIT(a, 2) == 0);
			const bool y_term = flrev != bool(BIT(a, 1));
			const bool w_term = x_term != y_term;
			const bool gate_a = bool(BIT(a, 3)) != w_term;
			const bool gate_b = !(BIT(a, 3) && !w_term);
			const rgb_t fg = (gate_a && gate_b) ? BOLD : gate_b ? NORMAL : DIM;
			const bool reverse = !(x_term || y_term);

			// Character generator address.  R0 is inverted, and in the descender scans
			// (8-9) the two high character bits move down into A1/A2.
			offs_t ca;
			if (r < 8)
				ca = 0x800 | (BIT(~c, 7) << 10) | (BIT(~c, 6) << 9) | ((c & 0x3f) << 3) | (r ^ 1);
			else
				ca = 0x800 | ((c & 0x3f) << 3) | (BIT(~c, 7) << 2) | (BIT(~c, 6) << 1) | BIT(~r, 0);
			const u8 d = m_chargen[ca];

			// Nine dots from U47 (74LS166): the first is H = D7 & D0 (U54), then D7..D1,
			// and the ninth is the shifted-in SER = D1 & D0 latched by U10.  D0 only
			// extends the outer dots, which joins line-drawing characters across cells.
			u16 dots = (d & 0xfe) | (BIT(d, 7) && BIT(d, 0) ? 0x100 : 0) | (BIT(d, 1) && BIT(d, 0) ? 1 : 0);
			if (underline && r == 9)
				dots = 0x1ff; // inferred; the underline path is on sheet 4

			// The cursor inverts the dot stream (U21 pin 6 into U23).  The block covers the
			// cell; the underline mode is limited to scans 8-9 (R3 into U12).
			const bool at_cursor = in_cursor_row && col == cursor_col && (cursor_block || r >= 8);

			const int width = double_wide ? 18 : 9;
			for (int x = 0; x < width; x++)
			{
				const bool on = BIT(dots, 8 - (double_wide ? x / 2 : x)) != (reverse != at_cursor);
				p[col * 9 + x] = on ? fg : rgb_t::black();
			}
		}
	}
	return 0;
}

void adm36_state::machine_start()
{
	m_vsyn = false;
	m_ksi = true; // P47 idles high

	save_item(NAME(m_pa));
	save_item(NAME(m_u28));
	save_item(NAME(m_u62));
	save_item(NAME(m_u61));
	save_item(NAME(m_u48));
	save_item(NAME(m_u63));
	save_item(NAME(m_rclken));
	save_item(NAME(m_hsyn));
	save_item(NAME(m_rc_low));
	save_item(NAME(m_line));
	save_item(NAME(m_vsyn));
	save_item(NAME(m_ksi));
	save_item(NAME(m_dsr));
}

void adm36_state::pio_pa_w(u8 data)
{
	// Port A (schematic sheet 3): bit 0 EADI, 1 BRI (brightness, pulse width), 2 CRBK (cursor
	// blink), 3 FDBK (field blink), 4 BEL, 5 CURMD (underline cursor), 6 COLMD, 7 KSO.  The
	// firmware (V1.70, handler at 0x2581) drives BRI, CRBK and FDBK from its 1 kHz tick: CRBK
	// is high for 36 and low for 12 counts of 20 ticks (0.72 s / 0.24 s), FDBK toggles every
	// 36 counts (0.72 s each phase).
	// COLMD: the firmware sets this bit when it programs 132 columns (172 character times per
	// line, 9 dots each), which only gives a ~15.7 kHz line rate at the 24.3 MHz oscillator;
	// 80 columns use the 14.728 MHz one.  The VTAC runs at the dot clock divided by 9.
	if (BIT(m_pa ^ data, 6))
		m_vtac->set_unscaled_clock((BIT(data, 6) ? 24.3_MHz_XTAL : 14.728_MHz_XTAL).value() / 9);

	m_pa = data;
	m_earom->data_w(BIT(data, 0));

	// KSO: U32 (74LS14) inverts port A bit 7 onto the keyboard cable
	m_kbd->data_in_w(BIT(data, 7) ? 0 : 1);
}

u8 adm36_state::pio_pb_r()
{
	return (m_earom->data_r() ? 0 : 1) | (m_vsyn ? 0x20 : 0) | (m_dsr ? 0x40 : 0) | (m_ksi ? 0x80 : 0);
}

void adm36_state::pio_pb_w(u8 data)
{
	m_earom->clock_w(BIT(data, 4));
	m_earom->c3_w(BIT(data, 3));
	m_earom->c2_w(BIT(data, 2));
	m_earom->c1_w(BIT(data, 1));
}

void adm36_state::vsyn_w(int state)
{
	m_vsyn = bool(state);
	m_pio->pb5_w(state); // port B interrupts are generated from the pin level changes
}

void adm36_state::hsyn_w(int state)
{
	// Row sequencer (schematic sheet 2).  The Z80 NMI handler (0x0066) sends two bytes per
	// text row: byte 0 to IOCS6 and byte 1 to IOCS7 (see iocs6_w/iocs7_w).  HSYN clocks
	// U61/U62's second stage, the raster latch U44, the row length counter U63 and the
	// double-high flip-flop U40.  U17 inverts the VTAC's HSYNC into /HSYN, and U61, U44 and
	// U63 clock on its rising edge, the end of the pulse.  So a row loaded with length N
	// lasts N + 1 lines, which is what makes the firmware's row list add up to the 262 lines
	// the VTAC is programmed for.  (U40 clocks on the falling edge, from U62's pending DHT;
	// that differs from the code below only if IOCS7 lands inside the pulse.)
	// the VTAC also writes 0 whenever it recomputes its timing, so act on changes only
	if (bool(state) == m_hsyn)
		return;
	m_hsyn = bool(state);
	if (state)
	{
		// /HSYN low: U63's clock is low, so /RC can go low and raise the NMI
		update_rc();
		return;
	}

	// HSYN has ended: the next scan line is drawn with whatever the latches hold now (the
	// handler cannot have changed them yet, it runs after the NMI at the start of HSYN)
	int line = m_screen->vpos();
	if (m_screen->hpos() > m_screen->visible_area().right())
		line++;
	line %= std::min<int>(m_screen->height(), std::size(m_line));

	m_u61 = m_u62;
	const bool double_high = BIT(m_u61, 7);
	m_rclken = double_high ? !m_rclken : true; // U40: J = 1, K = DHT
	m_line[line] = (m_u61 & 0x1f) | ((m_u48 & 15) << 5) | (BIT(m_u61, 6) ? 0 : 1 << 9) | (double_high ? 1 << 10 : 0) | (1 << 11);
	if (m_rclken)
		m_u48 = (m_u48 + 1) & 15; // RCLK from sheet 4 (inferred: HSYN gated by U40)

	// U61 output Q3 (descriptor byte 1, bit 5) drives U63's /ENG: while it is set the row
	// length counter stands still.  The firmware sends 0x20 to IOCS7 at reset, so no NMI
	// comes until it has loaded a real row descriptor.
	if (!BIT(m_u61, 5))
		m_u63 = (m_u63 - 1) & 15;
	update_rc(); // clock high again: /RC ends
}

void adm36_state::update_rc()
{
	// U63 (74LS191) /RC is a NAND of the inverted clock, MAX/MIN and the inverted count
	// enable, and MAX/MIN decodes the count outputs directly (TI SDLS072, p. 1 and the p. 4
	// logic diagram).  So in down mode /RC is low while the clock is low, the count is 0
	// and /ENG (U61 Q3) is low, whether the 0 came from counting or from a load.  The Z80
	// takes the NMI on the falling edge.
	const bool rc_low = m_hsyn && (m_u63 == 0) && !BIT(m_u61, 5);
	if (rc_low != m_rc_low)
	{
		m_rc_low = rc_low;
		m_maincpu->set_input_line(INPUT_LINE_NMI, rc_low ? ASSERT_LINE : CLEAR_LINE);
	}
}

void adm36_state::iocs6_w(u8 data)
{
	// Descriptor byte 0.  Low nibble loads the raster counter U48, high nibble loads the row
	// length counter U63 (both 74LS191, load input = /IOCS6), and the same strobe presets U40
	// (the raster counter enable).
	m_u48 = data & 15;
	m_u63 = data >> 4;
	m_rclken = true;
	update_rc(); // the load is asynchronous: a 0 during the HSYN pulse pulls /RC low at once
}

void adm36_state::iocs7_w(u8 data)
{
	// Descriptor byte 1: clocks U62 (74LS273).  bit 7 = DHT, bit 6 = /DWD, bit 5 = inhibit
	// U63, bits 4-0 = row slot
	m_u62 = data;
}

void adm36_state::u28_w(u8 data)
{
	// 74LS273 U28 (clocked by IOCS5), data bits traced on sheet 2: bit 0 PGSEL (to sheet 4),
	// bit 1 FLREV (to sheet 5, whole-screen reverse), bit 3 C2 and bit 4 C1 (to sheet 3A, the
	// modem connector), bit 6 through U25/U51 to J5 pin 5 (HSYN); bits 2, 5 and 7 go nowhere.
	m_u28 = data;
}

void adm36_state::ksi_w(int state)
{
	// U17 (74LS14) inverts the KSI cable wire into port B bit 7
	m_ksi = !state;
	m_pio->pb7_w(m_ksi ? 1 : 0);
}

void adm36_state::dsr_w(int state)
{
	// Modem DSR reaches port B bit 6 (the firmware never reads it)
	m_dsr = bool(state);
	m_pio->pb6_w(state);
}

void adm36_state::mem_map(address_map &map)
{
	map(0x0000, 0x2fff).rom().region("maincpu", 0);
	// U76 (MK4802J-3, 2K) is chosen by a 4K block select: U58/U78 decode A12-A15 into MCS0-MCS5
	// (DP 132772 sheet 2) and sheet 6A feeds MCS5 to U76 alone; A11 goes only to a socket jumper
	// (E4-E9) that 2K parts use, and the 4802 has no A11 pin.  So the RAM repeats at 0x6800.
	// V1.60 puts its stack at 0x7000 (RAM at 0x6800-0x6FFF); this mirror is what lets it run.
	// The mirror's use by the V1.60 board is inferred (jumper position not legible in the drawing).
	map(0x6000, 0x67ff).mirror(0x0800).ram(); // MK4802J-3 (U76)
	map(0xe000, 0xefff).ram().share("vram0"); // 4x MK4118AN-1 (U66-U69)
	map(0xf000, 0xffff).ram().share("vram1"); // 4x MK4118AN-1 (U81-U84)
}

void adm36_state::io_map(address_map &map)
{
	map.global_mask(0xff);
	map(0x00, 0x03).mirror(0x0c).rw("ctc", FUNC(z80ctc_device::read), FUNC(z80ctc_device::write));
	map(0x10, 0x13).mirror(0x0c).rw("sio", FUNC(z80sio_device::cd_ba_r), FUNC(z80sio_device::cd_ba_w));
	map(0x20, 0x23).mirror(0x0c).rw("pio", FUNC(z80pio_device::read), FUNC(z80pio_device::write));
	map(0x40, 0x4f).rw(m_vtac, FUNC(crt5037_device::read), FUNC(crt5037_device::write));
	map(0x50, 0x5f).w(FUNC(adm36_state::u28_w));
	map(0x60, 0x6f).w(FUNC(adm36_state::iocs6_w));
	map(0x70, 0x7f).w(FUNC(adm36_state::iocs7_w));
}


static INPUT_PORTS_START(adm36)
	PORT_START("MONITOR")
	PORT_CONFNAME(0x01, 0x00, "CRT phosphor")
	PORT_CONFSETTING(0x00, "P4 (white)")
	PORT_CONFSETTING(0x01, "P31 (green)")
INPUT_PORTS_END


static const z80_daisy_config daisy_chain[] =
{
	{ "ctc" },
	{ "sio" },
	{ "pio" },
	{ nullptr }
};

void adm36_state::adm36(machine_config &config)
{
	Z80(config, m_maincpu, 14.728_MHz_XTAL / 6);
	m_maincpu->set_addrmap(AS_PROGRAM, &adm36_state::mem_map);
	m_maincpu->set_addrmap(AS_IO, &adm36_state::io_map);
	m_maincpu->set_daisy_config(daisy_chain);

	Z80PIO(config, m_pio, 14.728_MHz_XTAL / 6);
	m_pio->out_int_callback().set_inputline(m_maincpu, INPUT_LINE_IRQ0);
	m_pio->out_pa_callback().set(FUNC(adm36_state::pio_pa_w));
	m_pio->in_pb_callback().set(FUNC(adm36_state::pio_pb_r));
	m_pio->out_pb_callback().set(FUNC(adm36_state::pio_pb_w));

	ER1400(config, m_earom);

	ADM36_KEYBOARD(config, m_kbd);
	m_kbd->data_out_callback().set(FUNC(adm36_state::ksi_w));

	z80ctc_device &ctc(Z80CTC(config, "ctc", 14.728_MHz_XTAL / 6));
	ctc.intr_callback().set_inputline(m_maincpu, INPUT_LINE_IRQ0);
	ctc.set_clk<0>(14.728_MHz_XTAL / 12);
	ctc.set_clk<1>(14.728_MHz_XTAL / 12);
	ctc.set_clk<2>(14.728_MHz_XTAL / 12);
	ctc.set_clk<3>(14.728_MHz_XTAL / 12);
	ctc.zc_callback<0>().set("sio", FUNC(z80sio_device::txca_w));
	ctc.zc_callback<1>().set("sio", FUNC(z80sio_device::rxca_w));
	ctc.zc_callback<2>().set("sio", FUNC(z80sio_device::txcb_w));
	ctc.zc_callback<2>().append("sio", FUNC(z80sio_device::rxcb_w));

	z80sio_device &sio(Z80SIO(config, "sio", 14.728_MHz_XTAL / 6)); // MK3887N
	sio.out_int_callback().set_inputline(m_maincpu, INPUT_LINE_IRQ0);
	sio.out_txda_callback().set("modem", FUNC(rs232_port_device::write_txd));
	sio.out_rtsa_callback().set("modem", FUNC(rs232_port_device::write_rts));
	sio.out_dtra_callback().set("modem", FUNC(rs232_port_device::write_dtr));
	sio.out_txdb_callback().set("printer", FUNC(rs232_port_device::write_txd));
	sio.out_dtrb_callback().set("printer", FUNC(rs232_port_device::write_rts));

	screen_device &screen(SCREEN(config, "screen"));
	screen.set_raw(14.728_MHz_XTAL, 936, 0, 720, 262, 0, 240);
	//screen.set_raw(24.3_MHz_XTAL, 1548, 0, 1188, 262, 0, 240);
	screen.set_screen_update(FUNC(adm36_state::screen_update));

	config.set_default_layout(layout_adm36);

	CRT5037(config, m_vtac, 14.728_MHz_XTAL / 9);
	m_vtac->set_char_width(9);
	m_vtac->set_screen("screen");
	m_vtac->vsyn_callback().set(FUNC(adm36_state::vsyn_w));
	m_vtac->hsyn_callback().set(FUNC(adm36_state::hsyn_w));

	rs232_port_device &modem(RS232_PORT(config, "modem", default_rs232_devices, nullptr)); // RS-232C, RS-422A or 20mA current loop
	modem.rxd_handler().set("sio", FUNC(z80sio_device::rxa_w));
	modem.cts_handler().set("sio", FUNC(z80sio_device::ctsa_w));
	modem.dcd_handler().set("sio", FUNC(z80sio_device::dcda_w));
	modem.dsr_handler().set(FUNC(adm36_state::dsr_w));

	rs232_port_device &printer(RS232_PORT(config, "printer", default_rs232_devices, nullptr));
	printer.rxd_handler().set("sio", FUNC(z80sio_device::rxb_w));
	printer.cts_handler().set("sio", FUNC(z80sio_device::ctsb_w));
	printer.dcd_handler().set("sio", FUNC(z80sio_device::dcdb_w));
}


ROM_START(adm36)
	ROM_REGION(0x3000, "maincpu", ROMREGION_ERASEFF) // V1.60 leaves 0x2800-0x2fff empty
	ROM_DEFAULT_BIOS("v170")
	ROM_SYSTEM_BIOS(0, "v170", "V1.70")
	ROMX_LOAD("u71_136261-012.bin", 0x0000, 0x2000, CRC(f08315c7) SHA1(3943a5fc587e690df81aa9694e6e452673ec5513), ROM_BIOS(0))
	ROMX_LOAD("u72_131671-015.bin", 0x2000, 0x1000, CRC(c397f4e2) SHA1(21513472fe4237bda8448a2ad85496757d4ece12), ROM_BIOS(0))
	// V1.70: U73-U75 are empty sockets
	ROM_SYSTEM_BIOS(1, "v160", "V1.60")
	ROMX_LOAD("u71_v1.60.bin", 0x0000, 0x0800, CRC(367082a7) SHA1(6d1df8115ec88bb349914b951ccfa9d5063529dd), ROM_BIOS(1))
	ROMX_LOAD("u72_v1.60.bin", 0x0800, 0x0800, CRC(d52396b1) SHA1(c30a811f7fa93fb4b001e5525228ac6709740746), ROM_BIOS(1))
	ROMX_LOAD("u73_v1.60.bin", 0x1000, 0x0800, CRC(4e8e3fe4) SHA1(1099ce00e16cad92fc9bf6601f1d43f4a446b970), ROM_BIOS(1))
	ROMX_LOAD("u74_v1.60.bin", 0x1800, 0x0800, CRC(78fd7bf3) SHA1(7a01ce8eab01187b067c440fee8e1433113c93a8), ROM_BIOS(1))
	ROMX_LOAD("u75_v1.60.bin", 0x2000, 0x0800, CRC(1b0098ee) SHA1(84cf87e5f0d70be62c98fc81d93fbb72ec9f0a5b), ROM_BIOS(1))

	ROM_REGION(0x1000, "chargen", 0)
	ROM_LOAD("u56.bin", 0x0000, 0x1000, CRC(70e46897) SHA1(85b4360912fc05243b3b2df29bde5a3def94086b))
ROM_END

} // anonymous namespace


COMP(1981, adm36, 0, 0, adm36, adm36, adm36_state, empty_init, "Lear Siegler", "ADM 36 Video Display Terminal", MACHINE_NOT_WORKING)
