// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-3/60 and 3/80 GX color frame buffer on the P4 connector (cg6, 501-1374,
 * 501-1505 and 501-1532; the Sun-3/60GX and 3/60FGX).  1152x900 at 66 Hz,
 * 8 bits per pixel through a Brooktree Bt458, with the GX graphics
 * accelerator (video/sungx.cpp).
 *
 * Needs boot PROM 3.0 or later to be the console, with EEPROM location
 * 0x1f set to 0x20, and SunOS 4.0.3 (Field Engineer Handbook, December
 * 1990, VID/GRA-37).
 *
 * Layout, from Sun's cg6reg.h as contributed to X11R4 ("P4 offsets"):
 *
 *   ff200000  Bt458 address, color, control and overlay color registers,
 *             one longword each, in the top byte
 *   ff300000  GX configuration register (FHC), whose top byte is the P4
 *             identification: 0x60, accelerated 8-bit color, 1152x900.
 *             The low digit isn't the size code of the other P4 boards
 *             (p4reg.h): the SunOS 4.1.1 driver takes 0 as 1152x900, and
 *             1 as 2308x1800.
 *   ff301000  video timing, retrace interrupt and cursor (THC)
 *   ff380000  EPROM, a byte in the low end of each longword
 *   ff700000  drawing (FBC)
 *   ff701000  transformation (TEC)
 *   ff800000  frame buffer, 1 MB
 *
 * The EPROM holds the boot logo, and no dump is known.  Boot PROM 3.0.1
 * looks for a first byte of 100, the width of the logo; the height, 256
 * colors and the pixels follow.  Without it the PROM draws the plain logo.
 *
 * The raster follows from the timing registers as PROM 3.0.1 loads them
 * for this size, and the pixel clock of Sun's other 1152x900 boards.
 *
 * Inferred: the chip revision, 2, the latest that NetBSD's cgsixreg.h
 * reports having seen on early boards.
 */

#include "emu.h"
#include "cgsix.h"

#include "video/bt45x.h"
#include "video/sungx.h"

#include "screen.h"

namespace {

ROM_START( sun3_p4_cgsix )
	ROM_REGION( 0x4000, "prom", ROMREGION_ERASEFF )
	ROM_LOAD( "501-1532.bin", 0x0000, 0x4000, NO_DUMP )
ROM_END

class sun3_p4_cgsix_device : public device_t, public device_sun3e_pbus_card_interface
{
public:
	sun3_p4_cgsix_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: device_t(mconfig, SUN3_P4_CGSIX, tag, owner, clock)
		, device_sun3e_pbus_card_interface(mconfig, *this)
		, m_prom(*this, "prom")
		, m_screen(*this, "screen")
		, m_ramdac(*this, "ramdac")
		, m_gx(*this, "gx")
	{
	}

protected:
	virtual tiny_rom_entry const *device_rom_region() const override ATTR_COLD
	{
		return ROM_NAME( sun3_p4_cgsix );
	}

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD
	{
		SCREEN(config, m_screen);
		m_screen->set_raw(92.9405_MHz_XTAL, 1504, 0, 1152, 937, 0, 900);
		m_screen->set_screen_update(m_gx, FUNC(sun_gx_device::screen_update));
		m_screen->screen_vblank().set(m_gx, FUNC(sun_gx_device::vblank_w));

		BT458(config, m_ramdac);

		SUN_GX(config, m_gx, m_screen, m_ramdac, 0x60, 2, 0x100000);
		m_gx->irq().set([this] (int state) { slot().vint_w(state); });
	}

	virtual void device_start() override ATTR_COLD
	{
		address_space &space = slot().space();
		offs_t const base = slot().video_base();
		space.install_device(base + 0x200000, base + 0x20000f, static_cast<bt45x_device_base &>(*m_ramdac), &bt45x_device_base::map, 0xff000000);
		space.install_device(base + 0x300000, base + 0x300fff, *m_gx, &sun_gx_device::fhc_map);
		space.install_device(base + 0x301000, base + 0x301fff, *m_gx, &sun_gx_device::thc_map);
		space.install_read_handler(base + 0x380000, base + 0x38ffff, emu::rw_delegate(*this, FUNC(sun3_p4_cgsix_device::prom_r)));
		space.install_device(base + 0x700000, base + 0x700fff, *m_gx, &sun_gx_device::fbc_map);
		space.install_device(base + 0x701000, base + 0x701fff, *m_gx, &sun_gx_device::tec_map);
		space.install_readwrite_handler(base + 0x800000, base + 0x8fffff, emu::rw_delegate(*m_gx, FUNC(sun_gx_device::vram_r)), emu::rw_delegate(*m_gx, FUNC(sun_gx_device::vram_w)));
	}

private:
	u32 prom_r(offs_t offset)
	{
		return 0xffffff00 | m_prom->base()[offset];
	}

	required_memory_region m_prom;
	required_device<screen_device> m_screen;
	required_device<bt458_device> m_ramdac;
	required_device<sun_gx_device> m_gx;
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(SUN3_P4_CGSIX, device_sun3e_pbus_card_interface, sun3_p4_cgsix_device, "sun3_p4_cgsix", "Sun-3 P4 GX Color Frame Buffer (cgsix)")
