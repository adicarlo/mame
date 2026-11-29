// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

    Lear Siegler ADM 36 detachable keyboard (drawing 132775)

    Sources: ADM 36 Drawing Package DP3361282FD (keyboard schematic, page
    "132775"; main board schematic 132772 sheet 3), Maintenance Manual
    DP3361282F section 4.7, and a disassembly of the keyboard EPROM.

    Matrix: 12 strobes by 8 sense lines.  Strobe s is driven by P14, P15,
    P16, P17, P00 ... P07 in that order; the sense lines are P50-P57 with
    4.7K pull-ups.  The F3870 pins are logically inverted against its
    accumulator, so a strobe the firmware selects (accumulator bit 1) is
    pulled low, and a closed key pulls its sense pin low, which the firmware
    reads back as a 1 bit.  The firmware looks codes up at index
    strobe * 8 + sense bit.

    P10 (SHIFT, two keys in parallel), P11 (CAPS LOCK, an alternate-action
    switch) and P12 (CTRL) are direct inputs with pull-ups, not part of the
    matrix.

    P40-P44 and P46 drive six LEDs with their anodes on +5V (390 ohms), so
    a low pin lights one.  The firmware (and the main firmware's DECLL,
    KAM and LINE/LOCAL handling, checked by running them) uses
    P40-P43 = L1-L4, P44 = KBD LOCKED, P46 = ON LINE.  That matches the
    reference designators CR4-CR7 (P40-P43), CR3 (P44) and CR2 (P46)
    reading CR2...CR7 left to right = the legend order on the user manual's
    keyboard figure (ON LINE, KBD LOCKED, L1-L4); the physical LED order
    is INFERRED from that.  Maintenance Manual 4.7.2 says P40 is ON-LINE
    and P41 KBD LOCKED; the firmware does not do that.  The host word is
    bit 0-3 = L1-L4, bit 4 = ON LINE, bit 6 = KBD LOCKED (bit 5 set marks
    a beep/layout word instead).

    P45 drives the buzzer DS1 through two paralleled 7406 gates, so a high
    pin sounds it.  DS1 is the "BUZZER AUDIO 3KHZ" (part 819079, KBD PCB
    parts list, Maintenance Manual p. 7-5), a self-oscillating transducer
    with a 150 ohm series resistor and a flyback diode (CR1), so it is
    driven by a DC level.  The firmware never toggles P45: it holds the
    pin for a number of 2.235 ms timer ticks (200 x 20 phi cycles) --
    1 tick (key click), 25 ticks (56 ms, short beep), 255 ticks (570 ms,
    long tone) -- and the 3 kHz is the part's own.

    Serial link: P47 goes through a 7406 inverter to the DATA OUT wire; the
    DATA IN wire goes through a 7406 inverter to EXT INT.  Each wire also has
    another inverter on the main board (74LS14 U32 for KSO, U17 for KSI).
    Net effect: EXT INT equals the host PIO port A bit 7, and PIO port B bit
    7 equals the P47 pin.

    The keyboard layout is chosen by the host (SET-UP "Keyboard Type"); the
    firmware holds three tables, each unshifted and shifted: US, German
    QWERTZ (Y and Z swapped) and French AZERTY.  The key names below are the
    US keycaps (checked against the user manual's layout figure).  Positions that are blank in the
    schematic have table entries but no switch, and are not exposed.
    SET-UP (key 1, code D0) and NO SCROLL (key 71, code D1) follow from the
    key numbers and the figure.  Key 11 (code E0) is fitted in the matrix
    but has no keycap in the figure; the main firmware turns E0 into
    ESC O ` (ESC ` in VT52 mode), a sequence the manuals do not list.

***************************************************************************/

#include "emu.h"
#include "adm36_kbd.h"

#include "speaker.h"


DEFINE_DEVICE_TYPE(ADM36_KEYBOARD, adm36_keyboard_device, "adm36_kbd", "Lear Siegler ADM 36 Keyboard")


adm36_keyboard_device::adm36_keyboard_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, ADM36_KEYBOARD, tag, owner, clock)
	, m_mcu(*this, "mcu")
	, m_beep(*this, "beep")
	, m_cols(*this, "COL%u", 0U)
	, m_modifiers(*this, "MODIFIERS")
	, m_led_online(*this, "led_online")
	, m_led_kbdlocked(*this, "led_kbdlocked")
	, m_led_l(*this, "led_l%u", 1U)
	, m_data_out_cb(*this)
	, m_p0(0xff)
	, m_p1(0xff)
	, m_data_out(false)
{
}

void adm36_keyboard_device::device_start()
{
	// every pin is released high until the MCU's reset announces its latches
	// (cleared on reset, so all pins high: no strobe, P47 high, buzzer sounding
	// until the firmware's first OUT to port 4 -- the power-up beep, MM 4.7.2)
	m_p0 = 0xff;
	m_p1 = 0xff;
	m_data_out = false; // P47 high through the inverter

	save_item(NAME(m_p0));
	save_item(NAME(m_p1));
	save_item(NAME(m_data_out));
}

void adm36_keyboard_device::data_in_w(int state)
{
	// U1 (7406) inverts the DATA IN wire into EXT INT
	m_mcu->ext_int_w(state ? 0 : 1);
}

u8 adm36_keyboard_device::p1_r()
{
	// SHIFT, CAPS LOCK and CTRL pull P10-P12 low
	return ~m_modifiers->read() | 0xf8;
}

u8 adm36_keyboard_device::p5_r()
{
	u8 sense = 0;
	for (int s = 0; s < 12; s++)
	{
		// a strobe is selected while its pin is held low
		const bool low = (s < 4) ? !BIT(m_p1, 4 + s) : !BIT(m_p0, s - 4);
		if (low)
			sense |= m_cols[s]->read();
	}
	return ~sense;
}

void adm36_keyboard_device::p0_w(u8 data)
{
	m_p0 = data;
}

void adm36_keyboard_device::p1_w(u8 data)
{
	m_p1 = data;
}

void adm36_keyboard_device::p4_w(u8 data)
{
	// LEDs light when their pins are low
	m_led_l[0] = BIT(data, 0) ? 0 : 1; // P40, CR4
	m_led_l[1] = BIT(data, 1) ? 0 : 1; // P41, CR5
	m_led_l[2] = BIT(data, 2) ? 0 : 1; // P42, CR6
	m_led_l[3] = BIT(data, 3) ? 0 : 1; // P43, CR7
	m_led_kbdlocked = BIT(data, 4) ? 0 : 1; // P44, CR3
	m_led_online = BIT(data, 6) ? 0 : 1; // P46, CR2

	// the buzzer is on while the 7406 is pulling it low, i.e. P45 high
	m_beep->set_state(BIT(data, 5));

	// the 7406 on P47 inverts onto the DATA OUT wire
	const bool wire = !BIT(data, 7);
	if (wire != m_data_out)
	{
		m_data_out = wire;
		m_data_out_cb(wire ? 1 : 0);
	}
}


void adm36_keyboard_device::device_add_mconfig(machine_config &config)
{
	MK38P70(config, m_mcu, 3.579545_MHz_XTAL); // Y1
	m_mcu->read_p1().set(FUNC(adm36_keyboard_device::p1_r));
	m_mcu->read_p5().set(FUNC(adm36_keyboard_device::p5_r));
	m_mcu->write_p0().set(FUNC(adm36_keyboard_device::p0_w));
	m_mcu->write_p1().set(FUNC(adm36_keyboard_device::p1_w));
	m_mcu->write_p4().set(FUNC(adm36_keyboard_device::p4_w));

	SPEAKER(config, "mono").front_center();
	BEEP(config, m_beep, 3000).add_route(ALL_OUTPUTS, "mono", 0.50); // DS1, part 819079 "BUZZER AUDIO 3KHZ"
}


ROM_START(adm36_kbd)
	ROM_REGION(0x800, "mcu", 0) // TMS2516 in the MK38P70 piggyback socket
	ROM_LOAD("u2_kbd_tms2516.bin", 0x000, 0x800, CRC(078f748c) SHA1(7f6dcc255deeead1174f9232127135e3d312c64b))
ROM_END

const tiny_rom_entry *adm36_keyboard_device::device_rom_region() const
{
	return ROM_NAME(adm36_kbd);
}


static INPUT_PORTS_START(adm36_kbd)
	PORT_START("COL0") // P14
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("PF3") PORT_CODE(KEYCODE_F3) // key 9
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 6") PORT_CODE(KEYCODE_6_PAD) // key 50
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad .") PORT_CODE(KEYCODE_DEL_PAD) // key 88
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad ENTER") PORT_CODE(KEYCODE_ENTER_PAD) // key 89
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad ,") PORT_CODE(KEYCODE_PLUS_PAD) // key 51
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad -") PORT_CODE(KEYCODE_MINUS_PAD) // key 31
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("PF4") PORT_CODE(KEYCODE_F4) // key 10
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL1") // P15
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("PF1") PORT_CODE(KEYCODE_F1) // key 7
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 4") PORT_CODE(KEYCODE_4_PAD) // key 48
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 1") PORT_CODE(KEYCODE_1_PAD) // key 68
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 7") PORT_CODE(KEYCODE_7_PAD) // key 28
	PORT_BIT(0x6c, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL2") // P16
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Cursor Left") PORT_CODE(KEYCODE_LEFT) // key 4
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("] }") PORT_CODE(KEYCODE_CLOSEBRACE) PORT_CHAR(']') PORT_CHAR('}') // key 45
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("/ ?") PORT_CODE(KEYCODE_SLASH) PORT_CHAR('/') PORT_CHAR('?') // key 82
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("' \"") PORT_CODE(KEYCODE_QUOTE) PORT_CHAR('\'') PORT_CHAR('"') // key 64
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("RETURN") PORT_CODE(KEYCODE_ENTER) PORT_CHAR(13) // key 65
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("` ~") PORT_CODE(KEYCODE_TILDE) PORT_CHAR('`') PORT_CHAR('~') // key 25
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Cursor Right") PORT_CODE(KEYCODE_RIGHT) // key 5
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL3") // P17
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Cursor Up") PORT_CODE(KEYCODE_UP) // key 2
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("O") PORT_CODE(KEYCODE_O) PORT_CHAR('o') PORT_CHAR('O') // key 42
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Space") PORT_CODE(KEYCODE_SPACE) PORT_CHAR(32) // key 94
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("N") PORT_CODE(KEYCODE_N) PORT_CHAR('n') PORT_CHAR('N') // key 78
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("M") PORT_CODE(KEYCODE_M) PORT_CHAR('m') PORT_CHAR('M') // key 79
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("K") PORT_CODE(KEYCODE_K) PORT_CHAR('k') PORT_CHAR('K') // key 61
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("P") PORT_CODE(KEYCODE_P) PORT_CHAR('p') PORT_CHAR('P') // key 43
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("- _") PORT_CODE(KEYCODE_MINUS) PORT_CHAR('-') PORT_CHAR('_') // key 23
	PORT_START("COL4") // P00
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("1 !") PORT_CODE(KEYCODE_1) PORT_CHAR('1') PORT_CHAR('!') // key 13
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("W") PORT_CODE(KEYCODE_W) PORT_CHAR('w') PORT_CHAR('W') // key 35
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A") PORT_CODE(KEYCODE_A) PORT_CHAR('a') PORT_CHAR('A') // key 54
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Q") PORT_CODE(KEYCODE_Q) PORT_CHAR('q') PORT_CHAR('Q') // key 34
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("3 #") PORT_CODE(KEYCODE_3) PORT_CHAR('3') PORT_CHAR('#') // key 15
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("2 @") PORT_CODE(KEYCODE_2) PORT_CHAR('2') PORT_CHAR('@') // key 14
	PORT_BIT(0x0c, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL5") // P01
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("SET-UP") PORT_CODE(KEYCODE_F12) // key 1
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("NO SCROLL") PORT_CODE(KEYCODE_SCRLOCK) // key 71
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("TAB") PORT_CODE(KEYCODE_TAB) PORT_CHAR(9) // key 33
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Key 11 (code E0)") PORT_CODE(KEYCODE_F11) // key 11
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("ESC") PORT_CODE(KEYCODE_ESC) PORT_CHAR(27) // key 12
	PORT_BIT(0x0e, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL6") // P02
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("6 ^") PORT_CODE(KEYCODE_6) PORT_CHAR('6') PORT_CHAR('^') // key 18
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E") PORT_CODE(KEYCODE_E) PORT_CHAR('e') PORT_CHAR('E') // key 36
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("X") PORT_CODE(KEYCODE_X) PORT_CHAR('x') PORT_CHAR('X') // key 74
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Z") PORT_CODE(KEYCODE_Z) PORT_CHAR('z') PORT_CHAR('Z') // key 73
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("S") PORT_CODE(KEYCODE_S) PORT_CHAR('s') PORT_CHAR('S') // key 55
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("R") PORT_CODE(KEYCODE_R) PORT_CHAR('r') PORT_CHAR('R') // key 37
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("4 $") PORT_CODE(KEYCODE_4) PORT_CHAR('4') PORT_CHAR('$') // key 16
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("5 %") PORT_CODE(KEYCODE_5) PORT_CHAR('5') PORT_CHAR('%') // key 17
	PORT_START("COL7") // P03
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("7 &") PORT_CODE(KEYCODE_7) PORT_CHAR('7') PORT_CHAR('&') // key 19
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Y") PORT_CODE(KEYCODE_Y) PORT_CHAR('y') PORT_CHAR('Y') // key 39
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C") PORT_CODE(KEYCODE_C) PORT_CHAR('c') PORT_CHAR('C') // key 75
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D") PORT_CODE(KEYCODE_D) PORT_CHAR('d') PORT_CHAR('D') // key 56
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F") PORT_CODE(KEYCODE_F) PORT_CHAR('f') PORT_CHAR('F') // key 57
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("T") PORT_CODE(KEYCODE_T) PORT_CHAR('t') PORT_CHAR('T') // key 38
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("U") PORT_CODE(KEYCODE_U) PORT_CHAR('u') PORT_CHAR('U') // key 40
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("8 *") PORT_CODE(KEYCODE_8) PORT_CHAR('8') PORT_CHAR('*') // key 20
	PORT_START("COL8") // P04
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("PF2") PORT_CODE(KEYCODE_F2) // key 8
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 5") PORT_CODE(KEYCODE_5_PAD) // key 49
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 0") PORT_CODE(KEYCODE_0_PAD) // key 87
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 3") PORT_CODE(KEYCODE_3_PAD) // key 70
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 2") PORT_CODE(KEYCODE_2_PAD) // key 69
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 9") PORT_CODE(KEYCODE_9_PAD) // key 30
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 8") PORT_CODE(KEYCODE_8_PAD) // key 29
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL9") // P05
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("DEL") PORT_CODE(KEYCODE_DEL) PORT_CHAR(0x7f) // key 46
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("LINE FEED") PORT_CODE(KEYCODE_END) PORT_CHAR(10) // key 84
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("\\ |") PORT_CODE(KEYCODE_BACKSLASH) PORT_CHAR('\\') PORT_CHAR('|') // key 66
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("BACK SPACE") PORT_CODE(KEYCODE_BACKSPACE) PORT_CHAR(8) // key 26
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("BREAK") PORT_CODE(KEYCODE_PAUSE) // key 27
	PORT_BIT(0x0d, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL10") // P06
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Cursor Down") PORT_CODE(KEYCODE_DOWN) // key 3
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("; :") PORT_CODE(KEYCODE_COLON) PORT_CHAR(';') PORT_CHAR(':') // key 63
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME(". >") PORT_CODE(KEYCODE_STOP) PORT_CHAR('.') PORT_CHAR('>') // key 81
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME(", <") PORT_CODE(KEYCODE_COMMA) PORT_CHAR(',') PORT_CHAR('<') // key 80
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("L") PORT_CODE(KEYCODE_L) PORT_CHAR('l') PORT_CHAR('L') // key 62
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("[ {") PORT_CODE(KEYCODE_OPENBRACE) PORT_CHAR('[') PORT_CHAR('{') // key 44
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("= +") PORT_CODE(KEYCODE_EQUALS) PORT_CHAR('=') PORT_CHAR('+') // key 24
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("COL11") // P07
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("0 )") PORT_CODE(KEYCODE_0) PORT_CHAR('0') PORT_CHAR(')') // key 22
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("J") PORT_CODE(KEYCODE_J) PORT_CHAR('j') PORT_CHAR('J') // key 60
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("V") PORT_CODE(KEYCODE_V) PORT_CHAR('v') PORT_CHAR('V') // key 76
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B") PORT_CODE(KEYCODE_B) PORT_CHAR('b') PORT_CHAR('B') // key 77
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G") PORT_CODE(KEYCODE_G) PORT_CHAR('g') PORT_CHAR('G') // key 58
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("H") PORT_CODE(KEYCODE_H) PORT_CHAR('h') PORT_CHAR('H') // key 59
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("I") PORT_CODE(KEYCODE_I) PORT_CHAR('i') PORT_CHAR('I') // key 41
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("9 (") PORT_CODE(KEYCODE_9) PORT_CHAR('9') PORT_CHAR('(') // key 21

	PORT_START("MODIFIERS") // P10-P12, direct inputs
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("SHIFT") PORT_CODE(KEYCODE_LSHIFT) PORT_CODE(KEYCODE_RSHIFT) PORT_CHAR(UCHAR_SHIFT_1) // keys 72 and 83
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("CAP LOCK") PORT_CODE(KEYCODE_CAPSLOCK) PORT_TOGGLE PORT_CHAR(UCHAR_MAMEKEY(CAPSLOCK)) // key 53, alternate action
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("CTRL") PORT_CODE(KEYCODE_LCONTROL) PORT_CODE(KEYCODE_RCONTROL) PORT_CHAR(UCHAR_SHIFT_2) // key 52
INPUT_PORTS_END

ioport_constructor adm36_keyboard_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(adm36_kbd);
}
