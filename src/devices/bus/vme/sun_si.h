// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN_SI_H
#define MAME_BUS_VME_SUN_SI_H

#pragma once

#include "bus/vme/vme.h"
#include "bus/nscsi/devices.h"
#include "machine/ncr5380.h"

class vme_sun_si_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_sun_si_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	void vme_map(address_map &map) ATTR_COLD;

	u16 csr_r();
	void csr_w(u16 data);
	void count_w(unsigned half, u16 data);

	void sbc_irq_w(int state);
	void sbc_drq_w(int state);
	void dma_kick();
	TIMER_CALLBACK_MEMBER(dma_run);
	void dma_step();
	bool dma_read(u32 &data, unsigned bytes);
	bool dma_write(u32 data, unsigned bytes);
	void byte_done();
	TIMER_CALLBACK_MEMBER(final_dack);
	void update_irq();
	void set_irq(bool irq);
	template <vme::address_modifier AM> u32 cycle(offs_t a, u32 data, unsigned bytes, bool write);
	u32 cycle(offs_t a, u32 data, unsigned bytes, bool write);
	u8 iack_r();

	required_device<nscsi_bus_device> m_scsibus;
	required_device<ncr5380_device> m_sbc;
	required_ioport m_config;

	emu_timer *m_dack_timer;
	emu_timer *m_dma_timer;

	u16 m_csr;          // the read/write bits, 5:0
	u32 m_addr;         // DMA address, 24 bits
	u32 m_count;        // DMA count, aliased by the FIFO count, 24 bits
	u32 m_pack;         // byte pack register (bprh:bprl)
	u8 m_packed;        // bytes in the pack (LOB on a receive)
	u8 m_taken;         // bytes of the pack already sent (send)
	u16 m_iv_am;        // vector and DMA address modifier
	bool m_sbc_irq;
	bool m_sbc_drq;
	bool m_berr;        // a DMA cycle got /BERR
	bool m_final;       // a send reached its count: closing DACK due
	bool m_irq;         // our VME interrupt, as asserted
	u8 m_level;         // VME interrupt level, from the jumpers
};

DECLARE_DEVICE_TYPE(VME_SUN_SI, vme_sun_si_device)

#endif // MAME_BUS_VME_SUN_SI_H
