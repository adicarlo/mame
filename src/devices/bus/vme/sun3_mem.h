// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN3_MEM_H
#define MAME_BUS_VME_SUN3_MEM_H

#pragma once

#include "bus/vme/vme.h"

// A Sun-3 memory board takes a VME slot for its power and its place in the
// card cage, but its memory is on the CPU board's private memory bus on P2,
// not on VME.  The machine tells each board where that bus is.
class vme_sun3_mem_device_base
	: public device_t
	, public device_vme_card_interface
{
public:
	// the CPU's on-board memory (type 0) space
	template <typename T> void set_memory_space(T &&tag, int spacenum) { m_memory.set_tag(std::forward<T>(tag), spacenum); }

	// asserted when the board is addressed where it has nothing to answer with
	auto buserr() { return m_buserr.bind(); }

protected:
	vme_sun3_mem_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned megabytes);

	virtual void device_start() override ATTR_COLD;

	unsigned megabytes() const { return m_megabytes; }
	u32 *ram() { return m_ram.get(); }
	address_space &memory() { return *m_memory; }

	// stop answering at these addresses: accesses time out again
	void unmap(offs_t start, offs_t end);
	void timeout();

private:
	required_address_space m_memory;
	devcb_write_line m_buserr;

	unsigned const m_megabytes;
	std::unique_ptr<u32 []> m_ram;
};

// the 3/2xx ECC boards also have registers in the CPU's device (type 1) space
class vme_sun3_ecc_mem_device_base : public vme_sun3_mem_device_base
{
public:
	template <typename T> void set_device_space(T &&tag, int spacenum) { m_device.set_tag(std::forward<T>(tag), spacenum); }

	// follows the correctable error status bit
	auto ce() { return m_ce_cb.bind(); }

	// asserted when a read meets an uncorrectable error
	auto ue() { return m_ue_cb.bind(); }

	// jumper the boards in a slot as the first, second ... (from 0) in the machine
	static void set_board_number(vme_slot_device &slot, unsigned board) ATTR_COLD;

	DECLARE_INPUT_CHANGED_MEMBER(board_changed);

protected:
	vme_sun3_ecc_mem_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned megabytes);

	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

private:
	u32 reg_r(offs_t offset, u32 mem_mask);
	void reg_w(offs_t offset, u32 data, u32 mem_mask);
	u32 diag_ram_r(offs_t offset);
	void diag_ram_w(offs_t offset, u32 data, u32 mem_mask);

	unsigned type() const;
	offs_t base() const;
	void map_registers();
	void map_memory();
	void install_memory();
	void unmap_memory();

	required_address_space m_device;
	required_ioport m_board;
	devcb_write_line m_ce_cb;
	devcb_write_line m_ue_cb;

	u16 m_enable;       // ECC Memory Enable register
	u32 m_ce;           // Correctable Error register
	u32 m_diag[2];      // ECC chip diagnostic register, 64 bits
	s8 m_reg_board;     // board number the registers answer at, or -1
	bool m_mapped;      // the memory is answering ...
	offs_t m_mapped_at; // ... from here
};

DECLARE_DEVICE_TYPE(VME_SUN3_MEM2, vme_sun3_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN3_MEM4, vme_sun3_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN3_ECC8, vme_sun3_ecc_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN3_ECC16, vme_sun3_ecc_mem_device_base)
DECLARE_DEVICE_TYPE(VME_SUN3_ECC32, vme_sun3_ecc_mem_device_base)

#endif // MAME_BUS_VME_SUN3_MEM_H
