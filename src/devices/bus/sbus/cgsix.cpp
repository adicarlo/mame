// license:BSD-3-Clause
// copyright-holders:Ryan Holtz
/***************************************************************************

    Sun cgsix-series accelerated 8-bit color video controller

***************************************************************************/

#include "emu.h"
#include "cgsix.h"

DEFINE_DEVICE_TYPE(SBUS_TURBOGX, sbus_turbogx_device, "turbogx", "Sun TurboGX SBus Video")
DEFINE_DEVICE_TYPE(SBUS_TURBOGXP, sbus_turbogxp_device, "turbogxp", "Sun TurboGX+ SBus Video")

//-------------------------------------------------
//  base cgsix device
//-------------------------------------------------

void sbus_cgsix_device::base_map(address_map &map)
{
	map(0x00000000, 0x01ffffff).rw(FUNC(sbus_cgsix_device::unknown_r), FUNC(sbus_cgsix_device::unknown_w));
	map(0x00000000, 0x00007fff).r(FUNC(sbus_cgsix_device::rom_r));
	map(0x00200000, 0x0020000f).m(m_ramdac, FUNC(bt458_device::map)).umask32(0xff000000);
	map(0x00300000, 0x00300fff).m(m_gx, FUNC(sun_gx_device::fhc_map));
	map(0x00301000, 0x00301fff).m(m_gx, FUNC(sun_gx_device::thc_map));
	map(0x00700000, 0x00700fff).m(m_gx, FUNC(sun_gx_device::fbc_map));
	map(0x00701000, 0x00701fff).m(m_gx, FUNC(sun_gx_device::tec_map));
}

sbus_cgsix_device::sbus_cgsix_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, type, tag, owner, clock)
	, device_sbus_card_interface(mconfig, *this)
	, m_rom(*this, "prom")
	, m_screen(*this, "screen")
	, m_ramdac(*this, "ramdac")
	, m_gx(*this, "gx")
{
}

void sbus_cgsix_device::device_start()
{
}

void sbus_cgsix_device::add_gx(machine_config &config, uint32_t vram_size)
{
	SUN_GX(config, m_gx, m_screen, m_ramdac, 0x60, 1, vram_size);
	m_gx->irq().set([this] (int state) { if (state) raise_irq(4); else lower_irq(4); });

	m_screen->set_screen_update(m_gx, FUNC(sun_gx_device::screen_update));
	m_screen->screen_vblank().set(m_gx, FUNC(sun_gx_device::vblank_w));
}

uint32_t sbus_cgsix_device::rom_r(offs_t offset)
{
	return ((uint32_t*)m_rom->base())[offset];
}

uint32_t sbus_cgsix_device::unknown_r(offs_t offset, uint32_t mem_mask)
{
	logerror("%s: unknown_r: %08x & %08x\n", machine().describe_context(), offset << 2, mem_mask);
	return 0;
}

void sbus_cgsix_device::unknown_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	logerror("%s: unknown_w: %08x = %08x & %08x\n", machine().describe_context(), offset << 2, data, mem_mask);
}

//-------------------------------------------------
//  TurboGX implementation
//-------------------------------------------------

void sbus_turbogx_device::mem_map(address_map &map)
{
	base_map(map);
	map(0x00800000, 0x008fffff).rw(m_gx, FUNC(sun_gx_device::vram_r), FUNC(sun_gx_device::vram_w));
}

ROM_START( sbus_turbogx )
	ROM_REGION32_BE(0x8000, "prom", ROMREGION_ERASEFF)
	ROM_LOAD( "sunw,501-2325.bin", 0x0000, 0x8000, CRC(bbdc45f8) SHA1(e4a51d78e199cd57f2fcb9d45b25dfae2bd537e4))
ROM_END

const tiny_rom_entry *sbus_turbogx_device::device_rom_region() const
{
	return ROM_NAME( sbus_turbogx );
}

void sbus_turbogx_device::device_add_mconfig(machine_config &config)
{
	SCREEN(config, m_screen);
	m_screen->set_raw(105.561_MHz_XTAL, 1472, 0, 1152, 943, 0, 900);

	BT458(config, m_ramdac);

	add_gx(config, 0x100000);
}

sbus_turbogx_device::sbus_turbogx_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: sbus_cgsix_device(mconfig, SBUS_TURBOGX, tag, owner, clock)
{
}

void sbus_turbogx_device::install_device()
{
	m_sbus->install_device(m_base, m_base + 0x1ffffff, *this, &sbus_turbogx_device::mem_map);
}

//-------------------------------------------------
//  TurboGX+ implementation
//-------------------------------------------------

void sbus_turbogxp_device::mem_map(address_map &map)
{
	base_map(map);
	map(0x00800000, 0x00bfffff).rw(m_gx, FUNC(sun_gx_device::vram_r), FUNC(sun_gx_device::vram_w));
}

ROM_START( sbus_turbogxp )
	ROM_REGION32_BE(0x8000, "prom", ROMREGION_ERASEFF)
	ROM_LOAD( "sunw,501-2253.bin", 0x0000, 0x8000, CRC(525a58db) SHA1(721fc378d4b952b5cbb271e16bd67bc02439efdc))
ROM_END

const tiny_rom_entry *sbus_turbogxp_device::device_rom_region() const
{
	return ROM_NAME( sbus_turbogxp );
}

void sbus_turbogxp_device::device_add_mconfig(machine_config &config)
{
	SCREEN(config, m_screen);
	m_screen->set_size(1152, 900);
	m_screen->set_visarea(0, 1152-1, 0, 900-1);
	m_screen->set_refresh_hz(72);

	BT467(config, m_ramdac);

	add_gx(config, 0x400000);
}

sbus_turbogxp_device::sbus_turbogxp_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: sbus_cgsix_device(mconfig, SBUS_TURBOGXP, tag, owner, clock)
{
}

void sbus_turbogxp_device::install_device()
{
	m_sbus->install_device(m_base, m_base + 0x1ffffff, *this, &sbus_turbogxp_device::mem_map);
}

