// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

    Sun-3 Floating Point Accelerator (501-1105)

    A private-bus (P2) board for the Sun-3/1xx and 3/2xx: a microcoded
    sequencer around a Weitek WTL1164 multiplier and WTL1165 ALU, with
    a 4K x 72 microstore and a 4K x 24 map loaded by SunOS's
    fpa_download at boot, and a 2K x 64 register RAM holding 32
    contexts of 32 registers and, from 0x400, the constants.  The CPU
    reaches it at virtual 0xE0000000 (the CPU board decodes it and
    bypasses the MMU, see sun3.cpp); it has no interrupts and reports
    every error as a bus error.

    This is a model at the level of the instructions the manual
    describes; the microcode is stored and read back but not run.

    Source: Sun Floating Point Accelerator User's Manual, 800-1378-05
    (UM), printed page numbers.

    Not done yet: the arithmetic instructions, the pipe (accesses
    complete at once, so it never fills or hangs), FPA+.

***************************************************************************/

#include "emu.h"
#include "sun3_fpa.h"

#define VERBOSE 0
#include "logmacro.h"


DEFINE_DEVICE_TYPE(SUN3_FPA, sun3_fpa_device, "sun3_fpa", "Sun-3 Floating Point Accelerator")

namespace {

// control registers, offsets from 0xE0000000 (UM pp.53-60)
enum : offs_t
{
	FPA_STATE       = 0xf10,
	FPA_IMASK       = 0xf14,
	FPA_LOAD_PTR    = 0xf18,
	FPA_IERR        = 0xf1c,
	FPA_PIPE_ACT_INS= 0xf20,
	FPA_PIPE_NXT_INS= 0xf24,
	FPA_PIPE_ACT_D1 = 0xf28,
	FPA_PIPE_ACT_D2 = 0xf2c,
	FPA_PIPE_NXT_D1 = 0xf30,
	FPA_PIPE_NXT_D2 = 0xf34,
	FPA_MODE_S      = 0xf38,
	FPA_WSTATUS_S   = 0xf3c,
	FPA_PIPE_STATUS = 0xf48,
	FPA_HARD_CLEAR  = 0xf80,
	FPA_CLEAR_PIPE  = 0xf84,
	FPA_MODE_C      = 0xfb8,
	FPA_WSTATUS_C   = 0xfbc,
	FPA_LD_RAM      = 0xfc0
};

// STATE (UM p.54): bits 4:0 the context, 6 lets the load pointer reach
// the register RAM, 7 lets LD_RAM reach the microstore and map and stops
// the microcoded instructions.  Bit 5 reads back as bit 7.
constexpr u32 STATE_ACCESS = 0x40;
constexpr u32 STATE_LOAD = 0x80;

// IERR (UM p.53), bits 23:16, the cause of an immediate error
constexpr u32 IERR_NON32 = 1U << 16;
constexpr u32 IERR_PROTECTION = 1U << 17;
constexpr u32 IERR_ILLEGAL_ACCESS = 1U << 18;
constexpr u32 IERR_EXEC_UCODE = 1U << 19;
constexpr u32 IERR_ILLEGAL_CTL = 1U << 23;

// a pipe stage with neither half valid (UM p.55: bits 31 and 15 are 0 for
// a valid half)
constexpr u32 PIPE_EMPTY = 0x80008000;

// PIPE_STATUS (UM p.57) with the pipe clear: bit 16 "stable" only
constexpr u32 PIPE_STATUS_CLEAR = 0x00010000;

// WSTATUS bit 13: the status is valid (0 after power-up and CLEAR_PIPE)
constexpr u32 WSTATUS_VALID = 1U << 13;

} // anonymous namespace


sun3_fpa_device::sun3_fpa_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN3_FPA, tag, owner, clock)
{
}

void sun3_fpa_device::device_start()
{
	std::fill(std::begin(m_reg), std::end(m_reg), 0);
	for (auto &w : m_ustore)
		std::fill(std::begin(w), std::end(w), 0);
	std::fill(std::begin(m_map), std::end(m_map), 0);

	save_item(NAME(m_reg));
	save_item(NAME(m_ustore));
	save_item(NAME(m_map));
	save_item(NAME(m_state));
	save_item(NAME(m_imask));
	save_item(NAME(m_load_ptr));
	save_item(NAME(m_ierr));
	save_item(NAME(m_mode));
	save_item(NAME(m_wstatus));
	save_item(NAME(m_pipe_ins));
	save_item(NAME(m_pipe_data));
}

// The manual gives no reset values (UM p.53); the RAMs keep what they hold.
void sun3_fpa_device::device_reset()
{
	m_state = 0;
	m_imask = 0;
	m_load_ptr = 0;
	m_ierr = 0;
	m_mode = 0;
	m_wstatus = 0;
	clear_pipe();
}

// An immediate error: the access is refused with a bus error and IERR says
// why; nothing else changes (UM p.53).
bool sun3_fpa_device::error(u32 bit)
{
	if (!machine().side_effects_disabled())
	{
		LOG("immediate error, IERR %08x (%s)\n", bit, machine().describe_context());
		m_ierr = bit;
	}
	return false;
}

void sun3_fpa_device::clear_pipe()
{
	m_pipe_ins[0] = m_pipe_ins[1] = PIPE_EMPTY;
	m_pipe_data[0][0] = m_pipe_data[0][1] = m_pipe_data[1][0] = m_pipe_data[1][1] = 0;
	m_wstatus &= ~WSTATUS_VALID;
}

// WSTATUS bits 4:0 from the raw Weitek status, as 68020 condition codes
// for a compare: equal, less, greater, unordered (UM p.56)
u32 sun3_fpa_device::decoded_status(unsigned raw) const
{
	switch (raw)
	{
		case 0x0: return 0x04;
		case 0x1: return 0x19;
		case 0xf: return 0x02;
		default: return 0x00;
	}
}

bool sun3_fpa_device::read(offs_t offset, u32 mem_mask, bool super, u32 &data)
{
	offs_t const address = (offset << 2) & 0x1ffc;
	data = 0;

	if (mem_mask != 0xffffffff)
		return error(IERR_NON32);

	// instructions are write-only
	if ((address < 0xc00) || (address >= 0x1000))
		return error(IERR_ILLEGAL_ACCESS);

	// register RAM, the current context's FPR0-31: ms word, then ls word
	if (address < 0xd00)
	{
		u64 const r = reg(address >> 3);
		data = BIT(address, 2) ? u32(r) : u32(r >> 32);
		return true;
	}

	// shadow RAM, a copy of FPR0-7 (UM p.18)
	if ((address >= 0xe00) && (address < 0xe40))
	{
		u64 const r = reg(address >> 3);
		data = BIT(address, 2) ? u32(r) : u32(r >> 32);
		return true;
	}

	// the register RAM word the load pointer names (UM pp.18-19)
	if ((address == 0xe80) || (address == 0xe84))
	{
		u64 const r = pointed_reg();
		data = BIT(address, 2) ? u32(r) : u32(r >> 32);
		return true;
	}

	switch (address)
	{
		case FPA_STATE:
			data = m_state | (BIT(m_state, 7) << 5);
			return true;

		// bits 3:1 are the board version: 0 for the FPA, 2 for the FPA+
		// (SunOS fpareg.h, fpa_download)
		case FPA_IMASK:
			data = m_imask;
			return true;

		case FPA_LOAD_PTR:
			data = m_load_ptr;
			return true;

		case FPA_IERR:
			data = m_ierr;
			return true;

		case FPA_PIPE_ACT_INS: data = m_pipe_ins[0]; return true;
		case FPA_PIPE_NXT_INS: data = m_pipe_ins[1]; return true;
		case FPA_PIPE_ACT_D1:  data = m_pipe_data[0][0]; return true;
		case FPA_PIPE_ACT_D2:  data = m_pipe_data[0][1]; return true;
		case FPA_PIPE_NXT_D1:  data = m_pipe_data[1][0]; return true;
		case FPA_PIPE_NXT_D2:  data = m_pipe_data[1][1]; return true;

		case FPA_MODE_S:
		case FPA_MODE_C:
			data = m_mode;
			return true;

		case FPA_WSTATUS_S:
		case FPA_WSTATUS_C:
			data = m_wstatus;
			return true;

		case FPA_PIPE_STATUS:
			data = PIPE_STATUS_CLEAR;
			return true;

		case FPA_HARD_CLEAR:
		case FPA_CLEAR_PIPE:
			return error(IERR_ILLEGAL_ACCESS);

		// the microstore or map word the load pointer names: bits 1:0
		// select bits 71:64, 63:32 or 31:0 of the microstore, or the map
		// (SunOS fpareg.h; UM p.55 leaves LD_RAM undescribed)
		case FPA_LD_RAM:
		{
			if (!(m_state & STATE_LOAD))
				return error(IERR_PROTECTION);
			unsigned const a = (m_load_ptr >> 2) & 0xfff;
			unsigned const seg = m_load_ptr & 3;
			data = (seg == 3) ? m_map[a] : m_ustore[a][seg];
			return true;
		}
	}

	if (!machine().side_effects_disabled())
		logerror("read from unknown address %03x (%s)\n", address, machine().describe_context());
	return error((address >= 0xf00) ? IERR_ILLEGAL_CTL : IERR_PROTECTION);
}

bool sun3_fpa_device::write(offs_t offset, u32 data, u32 mem_mask, bool super)
{
	offs_t const address = (offset << 2) & 0x1ffc;

	if (mem_mask != 0xffffffff)
		return error(IERR_NON32);

	if ((address < 0xc00) || (address >= 0x1000))
		return instruction(address, data);

	if (address < 0xd00)
	{
		u64 &r = reg(address >> 3);
		r = BIT(address, 2) ? ((r & 0xffffffff00000000U) | data) : ((r & 0xffffffffU) | (u64(data) << 32));
		return true;
	}

	// writes through the load pointer need the access enable (UM p.53)
	if ((address == 0xe80) || (address == 0xe84))
	{
		if (!(m_state & STATE_ACCESS))
			return error(IERR_PROTECTION);
		u64 &r = pointed_reg();
		r = BIT(address, 2) ? ((r & 0xffffffff00000000U) | data) : ((r & 0xffffffffU) | (u64(data) << 32));
		return true;
	}

	switch (address)
	{
		case FPA_STATE:
			if (!super)
				return error(IERR_PROTECTION);
			m_state = data & 0xdf;
			return true;

		case FPA_IMASK:
			m_imask = data & 1;
			return true;

		case FPA_LOAD_PTR:
			m_load_ptr = data & 0x3fff;
			return true;

		case FPA_IERR:
			m_ierr = data & 0x00ff0000;
			return true;

		// hard clear also clears the command register (UM p.58)
		case FPA_HARD_CLEAR:
			if (!super)
				return error(IERR_PROTECTION);
			clear_pipe();
			return true;

		case FPA_CLEAR_PIPE:
			clear_pipe();
			return true;

		case FPA_LD_RAM:
		{
			if (!(m_state & STATE_LOAD))
				return error(IERR_PROTECTION);
			unsigned const a = (m_load_ptr >> 2) & 0xfff;
			switch (m_load_ptr & 3)
			{
				case 0: m_ustore[a][0] = data & 0xff; break;
				case 1: m_ustore[a][1] = data; break;
				case 2: m_ustore[a][2] = data; break;
				case 3: m_map[a] = data & 0x00ffffff; break;
			}
			return true;
		}

		case FPA_PIPE_ACT_INS:
		case FPA_PIPE_NXT_INS:
		case FPA_PIPE_ACT_D1:
		case FPA_PIPE_ACT_D2:
		case FPA_PIPE_NXT_D1:
		case FPA_PIPE_NXT_D2:
		case FPA_MODE_S:
		case FPA_WSTATUS_S:
		case FPA_PIPE_STATUS:
		case FPA_MODE_C:
		case FPA_WSTATUS_C:
			return error(IERR_ILLEGAL_ACCESS);
	}

	// the shadow RAM is read only
	if ((address >= 0xe00) && (address < 0xe40))
		return error(IERR_ILLEGAL_ACCESS);

	logerror("write %08x to unknown address %03x (%s)\n", data, address, machine().describe_context());
	return error((address >= 0xf00) ? IERR_ILLEGAL_CTL : IERR_PROTECTION);
}

// An instruction: the address is the opcode, the data an operand (UM
// pp.19-26).  Only the ones SunOS's driver and fpa_download issue to set
// the board up are done here.
bool sun3_fpa_device::instruction(offs_t address, u32 data)
{
	// microcoded instructions don't run while the microstore is open
	if (m_state & STATE_LOAD)
		return error(IERR_EXEC_UCODE);

	switch (address)
	{
		// load MODE 3:0 (UM p.25)
		case 0x8d0:
			m_mode = data & 0xf;
			return true;

		// restore WSTATUS from data 11:8; the decoded bits are regenerated
		// and the status is valid (UM p.26)
		case 0x958:
		{
			unsigned const raw = BIT(data, 8, 4);
			m_wstatus = WSTATUS_VALID | (raw << 8) | decoded_status(raw);
			return true;
		}

		// initialize the Weitek modes; refresh the shadow RAM, which here
		// always reads the registers; the RAM checks (UM p.26)
		case 0x978:
		case 0x9c4:
		case 0x9c8:
		case 0x9cc:
			return true;
	}

	logerror("unimplemented instruction %03x data %08x (%s)\n", address, data, machine().describe_context());
	return true;
}
