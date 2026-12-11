// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN_SE_H
#define MAME_BUS_VME_SUN_SE_H

#pragma once

#include "bus/vme/vme.h"
#include "bus/nscsi/devices.h"
#include "machine/i82586.h"
#include "machine/ncr5380.h"

class vme_sun_se_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_sun_se_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	void vme_map(address_map &map) ATTR_COLD;
	void edlc_map(address_map &map) ATTR_COLD;

	u16 sbuf_r(offs_t offset);
	void sbuf_w(offs_t offset, u16 data, u16 mem_mask);
	u16 ebuf_r(offs_t offset);
	void ebuf_w(offs_t offset, u16 data, u16 mem_mask);
	u16 edlc_r(offs_t offset);
	void edlc_w(offs_t offset, u16 data, u16 mem_mask);

	u16 csr_r();
	void csr_w(u16 data);
	void count_w(u16 data);
	u16 ecsr_r();
	void ecsr_w(u16 data, u16 mem_mask);

	void sbc_irq_w(int state);
	void sbc_drq_w(int state);
	void edlc_irq_w(int state);
	void update_irq();
	u32 iack_r(offs_t offset);

	void dma_kick();
	TIMER_CALLBACK_MEMBER(dma_run);
	TIMER_CALLBACK_MEMBER(final_dack);

	required_device<nscsi_bus_device> m_scsibus;
	required_device<ncr5380_device> m_sbc;
	required_device<i82586_device> m_edlc;
	required_ioport m_config;

	emu_timer *m_dma_timer;
	emu_timer *m_dack_timer;

	std::unique_ptr<u8[]> m_sbuf;   // SCSI buffer, 64 KB
	std::unique_ptr<u8[]> m_ebuf;   // Ethernet buffer, 128 KB

	u16 m_csr;
	u16 m_addr;                     // SCSI DMA address, an offset in the buffer
	u16 m_count;                    // SCSI DMA count
	u16 m_ecsr;
	u16 m_vec2;                     // vectors, in the low byte
	u16 m_vec3;
	bool m_sbc_irq;
	bool m_sbc_drq;
	bool m_edlc_int;
	bool m_final;                   // a send's count ran out; closing DACK pending
	bool m_ended;                   // the closing DACK is done: idle until a new count
	bool m_irq2;
	bool m_irq3;
};

DECLARE_DEVICE_TYPE(VME_SUN_SE, vme_sun_se_device)

#endif // MAME_BUS_VME_SUN_SE_H
