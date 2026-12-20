// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * The P4 register of a Sun frame buffer board on the P4 connector (Sun-3/60):
 * one longword at the start of the board's space, 0xff300000 (SunOS
 * sundev/p4reg.h, NetBSD sun3 p4reg.h and fb.c).
 *
 * The top byte identifies the board and its screen size and cannot be
 * written; software tells a P4 board from other hardware by trying.  The
 * low byte is control and status:
 *
 *   0x80  diagnostic            0x08  in vertical retrace (read)
 *   0x40  readback clear        0x04  interrupt pending (write 1 to clear)
 *   0x20  video enable          0x02  interrupt enable
 *   0x10  sync                  0x01  first half of retrace (read), reset (write)
 *
 * Inferred: the retrace interrupt is latched at the start of each retrace
 * and reaches the CPU only while it is enabled here.  The first-half bit
 * reads 0 and the reset bit does nothing.
 */
#ifndef MAME_BUS_SUN3E_P4REG_H
#define MAME_BUS_SUN3E_P4REG_H

#pragma once

class sun3_p4_register
{
public:
	// board types, with the screen size in the low four bits
	static constexpr u8 ID_BW_1600X1280    = 0x00;
	static constexpr u8 ID_BW_1152X900     = 0x01;
	static constexpr u8 ID_COLOR8P1        = 0x41; // 8-bit color with overlay, 1152x900
	static constexpr u8 ID_COLOR24         = 0x45; // 24-bit color with overlay

	explicit sun3_p4_register(u8 id) : m_id(id), m_p4_ctrl(0), m_p4_int(false) { }

	void save(device_t &device)
	{
		device.save_item(NAME(m_p4_ctrl));
		device.save_item(NAME(m_p4_int));
	}

	void reset()
	{
		m_p4_ctrl = 0;
		m_p4_int = false;
	}

	u32 read(bool vblank) const
	{
		return (u32(m_id) << 24) | m_p4_ctrl | (vblank ? VTRACE : 0) | (m_p4_int ? INT : 0);
	}

	void write(u32 data, u32 mem_mask)
	{
		if (!ACCESSING_BITS_0_7)
			return;
		m_p4_ctrl = data & WRITABLE;
		if (data & INT)
			m_p4_int = false;
	}

	// start of a vertical retrace
	void retrace() { m_p4_int = true; }

	bool video() const { return m_p4_ctrl & VIDEO; }
	bool irq() const { return m_p4_int && (m_p4_ctrl & INTEN); }

private:
	static constexpr u8 VIDEO    = 0x20;
	static constexpr u8 VTRACE   = 0x08;
	static constexpr u8 INT      = 0x04;
	static constexpr u8 INTEN    = 0x02;
	static constexpr u8 WRITABLE = 0xf2;

	u8 const m_id;
	u8 m_p4_ctrl;   // the bits that are stored
	bool m_p4_int;  // retrace interrupt pending
};

#endif // MAME_BUS_SUN3E_P4REG_H
