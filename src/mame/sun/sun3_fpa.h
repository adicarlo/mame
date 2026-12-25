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
	// the Weitek WTL1165 ALU functions, by F5:1 (WTL1164/1165 data sheet
	// table 4); the precision is F0
	enum alu_op : unsigned
	{
		ALU_SUB = 0, ALU_ABS_SUB = 1, ALU_MAG_SUB = 2, ALU_DIV = 3,
		ALU_NEG = 4, ALU_ADD = 8, ALU_ABS_ADD = 9, ALU_MAG_ADD = 10,
		ALU_PASS = 12, ALU_ABS = 14, ALU_CMP = 16, ALU_CMP_MAG = 18,
		ALU_CMP0 = 20, ALU_FIX = 28, ALU_FLOAT = 29, ALU_CONVERT = 30
	};

	// the two-step forms of the extended and command instructions, on
	// operands x, y and z
	enum pivot : unsigned
	{
		Z_PLUS_XY, Z_MINUS_XY, MINUS_Z_PLUS_XY,
		Z_TIMES_X_PLUS_Y, Z_TIMES_X_MINUS_Y, Z_TIMES_MINUS_X_PLUS_Y
	};
	static constexpr unsigned PIVOT_INNER_YX = 1;
	static constexpr unsigned PIVOT_OUTER_ZA = 2;

	bool error(u32 bit);
	u64 &reg(unsigned n) { return m_reg[((m_state & 0x1f) << 5) | (n & 0x1f)]; }
	u64 &pointed_reg() { return m_reg[(m_load_ptr >> 2) & 0x7ff]; }
	u64 &operand_reg(unsigned field, bool constant, bool dp);
	void clear_pipe();
	u32 pipe_status() const;
	bool pipe_blocked();
	u8 shadow_pending() const;
	bool instruction(offs_t address, u32 data);
	void execute_short(offs_t address, u64 operand);
	void execute_extended(offs_t address1, offs_t address2, u32 data1, u32 data2);
	void execute_command(offs_t address, u32 data);
	bool finish(unsigned raw, bool compare = false);
	bool hangs(unsigned raw) const { return raw > 3 - (m_imask & 1); }
	void unimplemented();
	void set_wstatus(unsigned raw);

	unsigned alu(unsigned op, bool dp, u64 a, u64 b, u64 &r);
	unsigned mul(unsigned sign, bool dp, u64 a, u64 b, u64 &r);
	unsigned pivot_op(pivot kind, bool dp, u64 x, u64 y, u64 z, u64 &r, unsigned order);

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
	bool m_hung;                // the active instruction failed (Weitek error)
	bool m_unimplemented;
	u8 m_halves[2];             // accesses received for the active, next stage
	u8 m_needed[2];             // accesses the instruction in each stage takes
};

DECLARE_DEVICE_TYPE(SUN3_FPA, sun3_fpa_device)

#endif // MAME_SUN_SUN3_FPA_H
