// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_BUS_VME_SUN_SC_H
#define MAME_BUS_VME_SUN_SC_H

#pragma once

#include "bus/vme/vme.h"
#include "bus/nscsi/devices.h"
#include "machine/mm58167.h"
#include "machine/nscsi_bus.h"

class vme_sun_sc_device
	: public device_t
	, public device_vme_card_interface
	, public nscsi_device_interface
{
public:
	vme_sun_sc_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

	virtual void scsi_ctrl_changed() override;

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	void vme_map(address_map &map) ATTR_COLD;

	u16 data_r(offs_t offset, u16 mem_mask);
	void data_w(offs_t offset, u16 data, u16 mem_mask);
	u16 cmdstat_r(offs_t offset, u16 mem_mask);
	void cmdstat_w(offs_t offset, u16 data, u16 mem_mask);
	u16 icr_r();
	void icr_w(offs_t offset, u16 data, u16 mem_mask);
	u16 rtc_r(offs_t offset, u16 mem_mask);
	void rtc_w(offs_t offset, u16 data, u16 mem_mask);

	void reg_access(bool cmdstat);
	void update();
	void drive_data();
	TIMER_CALLBACK_MEMBER(dma_run);
	void dma_cycle();
	void set_irq(bool irq);
	u8 iack_r();

	required_device<nscsi_bus_device> m_scsibus;
	required_device<mm58167_device> m_rtc;
	required_ioport m_config;

	emu_timer *m_dma_timer;

	u8 m_icr;           // the latched control bits, 5:0
	u32 m_addr;         // DMA address, 24 bits
	u16 m_count;        // DMA count, counting up from -(n+1)
	u16 m_data_out;     // data register, host to SCSI (high byte first)
	u16 m_data_in;      // data register, SCSI to host
	u8 m_cmd_out;       // command/message out byte
	u8 m_stat_in;       // status/message in byte
	u8 m_vector;        // VME interrupt vector
	u32 m_ctrl;         // SCSI control lines as last seen
	bool m_second;      // second byte of a word in a data phase (ODD)
	bool m_regacc;      // a register access answered this REQ: ACK it
	bool m_xreq;        // the DMA request, as last computed
	bool m_dmareq;      // DMA request flop
	bool m_buserr;      // a DMA cycle timed out or got /BERR
	bool m_overrun;     // the count carried out: further DMA cycles fail
	bool m_berr;        // /BERR seen during the current DMA cycle
	bool m_irq;         // our VME interrupt, as asserted
	bool m_in_update;
	bool m_again;
	u8 m_level;         // VME interrupt level, from the jumpers
};

DECLARE_DEVICE_TYPE(VME_SUN_SC, vme_sun_sc_device)

#endif // MAME_BUS_VME_SUN_SC_H
