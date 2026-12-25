// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

    Sun-3 Floating Point Accelerator (501-1105)

***************************************************************************/

#ifndef MAME_SUN_SUN3_FPA_H
#define MAME_SUN_SUN3_FPA_H

#pragma once

class sun3_fpa_device : public device_t
{
public:
	sun3_fpa_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// A CPU access to FPA space: offset is the longword within the board's
	// 8K (address bits 12:2), super is true for a supervisor access.  These
	// return false when the board answers with a bus error (FPABERR).
	bool read(offs_t offset, u32 mem_mask, bool super, u32 &data);
	bool write(offs_t offset, u32 data, u32 mem_mask, bool super);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	bool error(u32 bit);
	u64 &reg(unsigned n) { return m_reg[((m_state & 0x1f) << 5) | (n & 0x1f)]; }
	u64 &pointed_reg() { return m_reg[(m_load_ptr >> 2) & 0x7ff]; }
	void clear_pipe();
	bool instruction(offs_t address, u32 data);
	u32 decoded_status(unsigned raw) const;

	u64 m_reg[2048];            // 32 contexts x 32 registers, then the constants
	u32 m_ustore[4096][3];      // microstore bits 71:64, 63:32 and 31:0
	u32 m_map[4096];            // 24 bits each
	u32 m_state;
	u32 m_imask;
	u32 m_load_ptr;
	u32 m_ierr;
	u32 m_mode;
	u32 m_wstatus;
	u32 m_pipe_ins[2];          // active, next
	u32 m_pipe_data[2][2];
};

DECLARE_DEVICE_TYPE(SUN3_FPA, sun3_fpa_device)

#endif // MAME_SUN_SUN3_FPA_H
