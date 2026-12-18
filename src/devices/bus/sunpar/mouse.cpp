// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
    Sun-1 parallel mouse (HLE)

    The manuals at hand don't describe it (its own, 800-0402 "User's Guide
    for the Sun Workstation Mouse Subsystem", isn't available).  What's
    here follows the SunOS pi driver (pi.c 1.4 in SunOS 1.1, the same in
    2.0 and 4.0.3), which reads the mouse's eight lines as the low byte of
    the parallel port, acting only when the byte changes:

    - Bit 0 isn't data: it's the mouse's power, which the 2/120 board
      supplies through jumper J801.  SunOS warns if it reads 0.
    - Bits 1-7 carry a stream of 7-bit values much like the Mouse Systems
      serial protocol: a header, 1000LMR (buttons, 0 = pressed), then an
      X and a Y count, each signed, Y positive for up.

    The driver can't see a byte that repeats the one before it, and takes
    a byte whose top four bits are 1000 as a header, so counts are kept
    to -56..63 (a repeated count is lost, as it would be on the hardware).

    Inferred: the X-then-Y order (the driver takes the byte after the
    header as X and the last one before the next header as Y, so with
    this order a move's last Y reaches SunOS with the next packet), the
    button polarity (that of the Mouse Systems mice, as the driver passes
    the bits on unchanged to code shared with the serial mouse), and the
    pace, one value per 1200 baud character time (8.33 ms).

    The mouse itself, made by Mouse Systems [inferred], isn't dumped.
*/

#include "emu.h"
#include "mouse.h"


namespace {

INPUT_PORTS_START(sun1_mouse)
	PORT_START("BTN")
	PORT_BIT(0xfff8, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x0004, IP_ACTIVE_LOW, IPT_BUTTON1) PORT_CODE(MOUSECODE_BUTTON1)
	PORT_BIT(0x0002, IP_ACTIVE_LOW, IPT_BUTTON2) PORT_CODE(MOUSECODE_BUTTON3)
	PORT_BIT(0x0001, IP_ACTIVE_LOW, IPT_BUTTON3) PORT_CODE(MOUSECODE_BUTTON2)

	PORT_START("X")
	PORT_BIT(0x0fff, 0x00, IPT_MOUSE_X) PORT_SENSITIVITY(50) PORT_KEYDELTA(0)

	PORT_START("Y")
	PORT_BIT(0x0fff, 0x00, IPT_MOUSE_Y) PORT_SENSITIVITY(50) PORT_KEYDELTA(0)
INPUT_PORTS_END


class sun1_mouse_device : public device_t, public device_sun_par_interface
{
public:
	sun1_mouse_device(machine_config const &mconfig, char const *tag, device_t *owner, uint32_t clock)
		: device_t(mconfig, SUN1_MOUSE, tag, owner, clock)
		, device_sun_par_interface(mconfig, *this)
		, m_buttons(*this, "BTN")
		, m_x_axis(*this, "X")
		, m_y_axis(*this, "Y")
		, m_step(nullptr)
	{
	}

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD { return INPUT_PORTS_NAME(sun1_mouse); }

	virtual void device_start() override ATTR_COLD
	{
		m_step = timer_alloc(FUNC(sun1_mouse_device::step), this);

		save_item(NAME(m_x_val));
		save_item(NAME(m_y_val));
		save_item(NAME(m_x_delta));
		save_item(NAME(m_y_delta));
		save_item(NAME(m_btn_sent));
		save_item(NAME(m_phase));
		save_item(NAME(m_out));
	}

	virtual void device_reset() override ATTR_COLD
	{
		m_x_val = m_x_axis->read();
		m_y_val = m_y_axis->read();
		m_x_delta = m_y_delta = 0;
		m_btn_sent = m_buttons->read() & 7;
		m_phase = 0;
		m_out = lines(0x40 | m_btn_sent);
		attotime const char_time = attotime::from_ticks(10, 1200);
		m_step->adjust(char_time, 0, char_time);
	}

	virtual u8 data_r() override { return m_out; }

private:
	// a 7-bit value on lines 1-7; line 0 is the mouse's power
	static u8 lines(u8 value) { return (value << 1) | 1; }

	static u8 take(int32_t &delta)
	{
		int32_t const count = std::clamp<int32_t>(delta, -56, 63);
		delta -= count;
		return count & 0x7f;
	}

	static int16_t wrap(uint16_t now, uint16_t before)
	{
		int16_t d = (now - before) & 0x0fff;
		return (d >= 0x0800) ? (d - 0x1000) : d;
	}

	TIMER_CALLBACK_MEMBER(step)
	{
		uint16_t const x = m_x_axis->read(), y = m_y_axis->read();
		m_x_delta += wrap(x, m_x_val);
		m_y_delta -= wrap(y, m_y_val);
		m_x_val = x;
		m_y_val = y;
		u8 const btn = m_buttons->read() & 7;

		switch (m_phase)
		{
		case 0:
			if (m_x_delta || m_y_delta || (btn != m_btn_sent))
			{
				m_btn_sent = btn;
				m_out = lines(0x40 | btn);
				m_phase = 1;
			}
			break;
		case 1:
			m_out = lines(take(m_x_delta));
			m_phase = 2;
			break;
		case 2:
			m_out = lines(take(m_y_delta));
			m_phase = 0;
			break;
		}
	}

	required_ioport m_buttons, m_x_axis, m_y_axis;
	emu_timer *m_step;
	uint16_t m_x_val = 0, m_y_val = 0;
	int32_t m_x_delta = 0, m_y_delta = 0;
	u8 m_btn_sent = 7, m_phase = 0, m_out = 0xff;
};

} // anonymous namespace


DEFINE_DEVICE_TYPE_PRIVATE(SUN1_MOUSE, device_sun_par_interface, sun1_mouse_device, "sun1mouse", "Sun-1 Mouse (HLE)")
