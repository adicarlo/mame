// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
    Sun-3 SCSI loopback connector

    A DB50 shorting plug for the SCSI connector on the Sun-3/50 and 3/60
    CPU boards, used by the boot PROM's extended SCSI test (x, then si,
    then x).  Each control line is wired to one data line; PROM User's
    Manual 800-1736-10, section 1.5, Table 1-3:

        ACK  - DB7      REQ - DB3
        BSY  - DB6      MSG - DB2
        SEL  - DB5      C/D - DB1
        ATN  - DB4      I/O - DB0
        RST  - DBP

    A short makes each pair one wire: it is asserted while any device on
    the bus asserts either line.  The plug drives each line with what the
    other devices drive on its partner, never its own output, which
    would hold a pair asserted after the device that asserted it lets go.
    The bus reports a change only when the whole line changes, so every
    report recomputes both directions.

    Not wired: RST - DBP.  The emulated bus has no parity line.
*/

#include "emu.h"
#include "sunloop.h"

namespace {

class nscsi_sun_loopback_device : public device_t, public nscsi_device_interface, public nscsi_slot_card_interface
{
public:
	nscsi_sun_loopback_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0)
		: device_t(mconfig, NSCSI_SUN_LOOPBACK, tag, owner, clock)
		, nscsi_device_interface(mconfig, *this)
		, nscsi_slot_card_interface(mconfig, *this, DEVICE_SELF)
	{
	}

protected:
	virtual void device_start() override ATTR_COLD { }
	virtual void device_reset() override ATTR_COLD;

	virtual void scsi_ctrl_changed() override { update(); }
	virtual void scsi_data_changed() override { update(); }

private:
	void update();

	// Table 1-3, control line for each of DB0-DB7
	static constexpr u32 PAIRS[8] = { S_INP, S_CTL, S_MSG, S_REQ, S_ATN, S_SEL, S_BSY, S_ACK };
	static constexpr u32 CTRL_MASK = S_INP | S_CTL | S_MSG | S_REQ | S_ATN | S_SEL | S_BSY | S_ACK;
};

void nscsi_sun_loopback_device::device_reset()
{
	m_scsi_bus->ctrl_wait(m_scsi_refid, CTRL_MASK, S_ALL);
	m_scsi_bus->data_wait(m_scsi_refid, 0xff);
	update();
}

void nscsi_sun_loopback_device::update()
{
	// Each write can call back into update(), so read each side just
	// before driving its partner.
	u32 const others_ctrl = m_scsi_bus->ctrl_others_r(m_scsi_refid);
	u32 out = 0;
	for (int i = 0; i < 8; i++)
		if (others_ctrl & PAIRS[i])
			out |= 1U << i;
	m_scsi_bus->data_w(m_scsi_refid, out);

	u32 const data = m_scsi_bus->data_others_r(m_scsi_refid);
	u32 ctrl = 0;
	for (int i = 0; i < 8; i++)
		if (BIT(data, i))
			ctrl |= PAIRS[i];
	m_scsi_bus->ctrl_w(m_scsi_refid, ctrl, CTRL_MASK);
}

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(NSCSI_SUN_LOOPBACK, device_t, nscsi_sun_loopback_device, "nscsi_sunloop", "Sun-3 SCSI loopback connector")
