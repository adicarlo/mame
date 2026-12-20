// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN_ALM2_H
#define MAME_BUS_VME_SUN_ALM2_H

#pragma once

#include "bus/vme/vme.h"
#include "bus/rs232/rs232.h"
#include "machine/am9517a.h"
#include "machine/z80scc.h"
#include "machine/z8536.h"

class vme_sun_alm2_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_sun_alm2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr unsigned PORTS = 16;
	static constexpr unsigned FIFO_SIZE = 2048;

	void map(address_map &map) ATTR_COLD;

	u16 regs_r(offs_t offset, u16 mem_mask);
	void regs_w(offs_t offset, u16 data, u16 mem_mask);
	u8 reg_r(offs_t a);
	void reg_w(offs_t a, u8 data);
	u16 fifo_r();
	u16 ram_r(offs_t offset);
	void ram_w(offs_t offset, u16 data, u16 mem_mask);

	void board_reset();
	u8 devvector_r();
	void update_irq();
	u8 iack_r();

	void scc_data_w(unsigned port, u8 data);
	void txreq_w(unsigned port, int state);
	void rxreq_w(unsigned port, int state);
	void update_txreq(unsigned port);
	void rx_pull(s32 param);
	void fifo_push(u16 data);
	void update_fifo_flags();
	void eop_w(unsigned chip, int state);
	void dsr_w(unsigned port, int state);

	required_device_array<scc8530_device, 8> m_scc;
	required_device_array<am9517a_device, 6> m_dma;
	required_device<z8536_device> m_cio;
	required_device_array<rs232_port_device, PORTS> m_port;
	required_ioport m_s0201;
	required_ioport m_s0202;
	required_ioport m_jumpers;

	std::unique_ptr<u8[]> m_ram;
	u16 m_fifo[FIFO_SIZE];
	unsigned m_fifo_head;
	unsigned m_fifo_count;
	u8 m_devctl[PORTS];
	u8 m_xbuf[PORTS];
	u8 m_ivec;
	bool m_txreq[PORTS];    // the SCC's /DTR//REQ, asserted
	bool m_rxreq[PORTS];    // the SCC's /W//REQ, asserted
	u8 m_eop;               // the DMA chips' EOP outputs, asserted
	u8 m_dsr;               // DSR of ports 0-3
	bool m_vmeinten;
	bool m_irq;
};

DECLARE_DEVICE_TYPE(VME_SUN_ALM2, vme_sun_alm2_device)

#endif // MAME_BUS_VME_SUN_ALM2_H
