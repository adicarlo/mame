// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_SUNPAR_SUNPAR_H
#define MAME_BUS_SUNPAR_SUNPAR_H

#pragma once


class device_sun_par_interface;


// One of the two 8-line plugs of the Sun-1 style parallel input port: the
// keyboard on lines 8-15, the mouse on lines 0-7.
class sun_par_port_device : public device_t, public device_single_card_slot_interface<device_sun_par_interface>
{
public:
	template <typename T>
	sun_par_port_device(machine_config const &mconfig, char const *tag, device_t *owner, T &&opts, char const *dflt)
		: sun_par_port_device(mconfig, tag, owner, 0)
	{
		option_reset();
		opts(*this);
		set_default_option(dflt);
		set_fixed(false);
	}
	sun_par_port_device(machine_config const &mconfig, char const *tag, device_t *owner, uint32_t clock = 0);

	// The eight lines as the host reads them; the host's pull-ups make an
	// empty plug read all ones.
	u8 data_r();

	bool present() const { return m_dev != nullptr; }

protected:
	virtual void device_start() override ATTR_COLD;

private:
	device_sun_par_interface *m_dev;
};


class device_sun_par_interface : public device_interface
{
	friend class sun_par_port_device;

protected:
	device_sun_par_interface(machine_config const &mconfig, device_t &device);

	virtual u8 data_r() = 0;
};


DECLARE_DEVICE_TYPE(SUN_PAR_PORT, sun_par_port_device)


void sun_par_keyboards(device_slot_interface &device);
void sun_par_mice(device_slot_interface &device);

#endif // MAME_BUS_SUNPAR_SUNPAR_H
