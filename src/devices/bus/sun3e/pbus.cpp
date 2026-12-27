// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#include "emu.h"
#include "pbus.h"

DEFINE_DEVICE_TYPE(SUN3E_PBUS_SLOT, sun3e_pbus_slot_device, "sun3e_pbus_slot", "Sun-3/E private bus slot")

sun3e_pbus_slot_device::sun3e_pbus_slot_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN3E_PBUS_SLOT, tag, owner, clock)
	, device_single_card_slot_interface<device_sun3e_pbus_card_interface>(mconfig, *this)
	, m_space(*this, finder_base::DUMMY_TAG, -1, 32)
	, m_video_base(0xff000000)
	, m_buserr(*this)
	, m_vint(*this)
{
}

void sun3e_pbus_slot_device::device_start()
{
}

// give a range a card no longer answers back to the bus timeout
void sun3e_pbus_slot_device::unmap(offs_t start, offs_t end)
{
	m_space->install_read_handler(start, end, emu::rw_delegate(*this, FUNC(sun3e_pbus_slot_device::timeout_r)));
	m_space->install_write_handler(start, end, emu::rw_delegate(*this, FUNC(sun3e_pbus_slot_device::timeout_w)));
}

u32 sun3e_pbus_slot_device::timeout_r()
{
	if (!machine().side_effects_disabled())
		m_buserr(1);
	return 0xffffffff;
}

void sun3e_pbus_slot_device::timeout_w(u32 data)
{
	m_buserr(1);
}

device_sun3e_pbus_card_interface::device_sun3e_pbus_card_interface(machine_config const &mconfig, device_t &device)
	: device_interface(device, "sun3e_pbus")
	, m_slot(dynamic_cast<sun3e_pbus_slot_device *>(device.owner()))
{
}
