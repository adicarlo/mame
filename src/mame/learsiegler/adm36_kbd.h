// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

    Lear Siegler ADM 36 detachable keyboard (drawing 132775)

    Matrix scanner and indicator driver built around an MK38P70 with an
    external TMS2516 EPROM.  The keyboard talks to the terminal's Z80 PIO
    over two wires, DATA IN (from KSO) and DATA OUT (to KSI).  Both are
    wire levels at the J1 connector; the inverters on the keyboard PCB are
    modelled here, the main board's 74LS14s belong to the host.

***************************************************************************/

#ifndef MAME_LEARSIEGLER_ADM36_KBD_H
#define MAME_LEARSIEGLER_ADM36_KBD_H

#pragma once

#include "cpu/f8/f3870.h"
#include "sound/beep.h"


class adm36_keyboard_device : public device_t
{
public:
	adm36_keyboard_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// DATA OUT: wire level at the connector, to the host's KSI input
	auto data_out_callback() { return m_data_out_cb.bind(); }

	// DATA IN: wire level at the connector, from the host's KSO output
	void data_in_w(int state);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

private:
	u8 p1_r();
	u8 p5_r();
	void p0_w(u8 data);
	void p1_w(u8 data);
	void p4_w(u8 data);

	required_device<mk38p70_device> m_mcu;
	required_device<beep_device> m_beep;
	required_ioport_array<12> m_cols;
	required_ioport m_modifiers;
	output_finder<> m_led_online;
	output_finder<> m_led_kbdlocked;
	output_finder<4> m_led_l;

	devcb_write_line m_data_out_cb;

	u8 m_p0;        // pin levels driven on P00-P07 (low selects a column)
	u8 m_p1;        // pin levels driven on P10-P17 (P14-P17 are strobes)
	bool m_data_out; // DATA OUT wire level
};

DECLARE_DEVICE_TYPE(ADM36_KEYBOARD, adm36_keyboard_device)

#endif // MAME_LEARSIEGLER_ADM36_KBD_H
