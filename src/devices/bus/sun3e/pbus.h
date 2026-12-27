// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-3/E private bus.
 *
 * The Sun-3/E CPU board (3E120, 501-8028) takes its expansion memory and
 * frame buffer boards over a private bus, not VME.  Sun's price list (Dec
 * 1988, p. 78) gives the 4 MB and 12 MB memory boards and the monochrome
 * and color video boards a "Private bus interface to CPU", and the
 * SCSI/Ethernet board a "VMEbus Slave Interface".  The boards answer in the
 * CPU's on-board memory space (type 0, "obmem" to SunOS).
 *
 * Not documented anywhere found (the 3E CPU Hardware Reference Manual,
 * 800-8028, would say): the connector -- inferred to be VME P2 rows A and
 * C, which the SCSI/Ethernet board leaves unused and keeps out of "slots
 * reserved for P2 bus expansion" -- and the number of slots, four here (up
 * to three memory boards, plus video).  The video interrupt is inferred
 * to be a bus line: the CPU board's J800 5-6 "Enable video board interrupt"
 * is separate from its VME interrupt jumpers.
 */
#ifndef MAME_BUS_SUN3E_PBUS_H
#define MAME_BUS_SUN3E_PBUS_H

#pragma once

class device_sun3e_pbus_card_interface;

class sun3e_pbus_slot_device
	: public device_t
	, public device_single_card_slot_interface<device_sun3e_pbus_card_interface>
{
public:
	template <typename T, typename U>
	sun3e_pbus_slot_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock, T &&space_tag, int spacenum, U &&opts, char const *dflt)
		: sun3e_pbus_slot_device(mconfig, tag, owner, clock)
	{
		m_space.set_tag(std::forward<T>(space_tag), spacenum);
		set_options(std::forward<U>(opts), dflt, false);
	}
	sun3e_pbus_slot_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	// an access nothing answers: the CPU board's bus timeout
	auto buserr() { return m_buserr.bind(); }
	// a video board's vertical retrace, to the CPU's level 4 interrupt
	auto vint() { return m_vint.bind(); }

	// where the Sun-3/60's on-board frame buffer addresses start in this
	// machine's memory; the cards' other addresses follow from it
	sun3e_pbus_slot_device &set_video_base(offs_t base) { m_video_base = base; return *this; }

	// card interface
	address_space &space() const { return *m_space; }
	offs_t video_base() const { return m_video_base; }
	void unmap(offs_t start, offs_t end);
	void vint_w(int state) { m_vint(state); }

protected:
	virtual void device_start() override ATTR_COLD;

private:
	u32 timeout_r();
	void timeout_w(u32 data);

	required_address_space m_space;
	offs_t m_video_base;
	devcb_write_line m_buserr;
	devcb_write_line m_vint;
};

class device_sun3e_pbus_card_interface : public device_interface
{
protected:
	device_sun3e_pbus_card_interface(machine_config const &mconfig, device_t &device);

	sun3e_pbus_slot_device &slot() const { return *m_slot; }

private:
	sun3e_pbus_slot_device *const m_slot;
};

DECLARE_DEVICE_TYPE(SUN3E_PBUS_SLOT, sun3e_pbus_slot_device)

#endif // MAME_BUS_SUN3E_PBUS_H
