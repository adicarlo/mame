// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_MACHINE_SUN_SC_H
#define MAME_MACHINE_SUN_SC_H

#pragma once

#include "machine/nscsi_bus.h"

// The SCSI side and registers of Sun's "sc" SCSI host adapter, shared by its
// Multibus and VME boards; the bus side (register decode, DMA cycles and the
// interrupt) is the board's.
class sun_sc_device_base
	: public device_t
	, public nscsi_device_interface
{
public:
	virtual void scsi_ctrl_changed() override;

protected:
	sun_sc_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock);

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// the register block, repeating through 2 KB
	void regs_map(address_map &map) ATTR_COLD;

	// the board's bus side: a DMA cycle (false on a bus error) and the
	// interrupt request
	virtual bool dma_read(offs_t addr, u16 mem_mask, u16 &data) = 0;
	virtual bool dma_write(offs_t addr, u16 data, u16 mem_mask) = 0;
	virtual void irq_out(bool state) = 0;

	void bus_reset();

	required_device<nscsi_bus_device> m_scsibus;
	u32 m_addr_mask;    // the DMA address lines the board drives

private:
	u16 data_r(offs_t offset, u16 mem_mask);
	void data_w(offs_t offset, u16 data, u16 mem_mask);
	u16 cmdstat_r(offs_t offset, u16 mem_mask);
	void cmdstat_w(offs_t offset, u16 data, u16 mem_mask);
	u16 icr_r();
	void icr_w(offs_t offset, u16 data, u16 mem_mask);

	void reg_access(bool cmdstat);
	void update();
	void drive_data();
	TIMER_CALLBACK_MEMBER(dma_run);
	void dma_cycle();
	void set_irq(bool irq);

	emu_timer *m_dma_timer;

	u8 m_icr;           // the latched control bits, 5:0
	u32 m_addr;         // DMA address
	u16 m_count;        // DMA count, counting up from -(n+1)
	u16 m_data_out;     // data register, host to SCSI (high byte first)
	u16 m_data_in;      // data register, SCSI to host
	u8 m_cmd_out;       // command/message out byte
	u8 m_stat_in;       // status/message in byte
	u32 m_ctrl;         // SCSI control lines as last seen
	bool m_second;      // second byte of a word in a data phase (ODD)
	bool m_regacc;      // a register access answered this REQ: ACK it
	bool m_xreq;        // the DMA request, as last computed
	bool m_dmareq;      // DMA request flop
	bool m_buserr;      // a DMA cycle timed out or got a bus error
	bool m_overrun;     // the count carried out: further DMA cycles fail
	bool m_irq;         // the interrupt request, as asserted
	bool m_in_update;
	bool m_again;
};

#endif // MAME_MACHINE_SUN_SC_H
