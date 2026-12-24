// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

#ifndef MAME_BUS_VME_SUN_MBADAPT_H
#define MAME_BUS_VME_SUN_MBADAPT_H

#pragma once

#include "vme.h"

#include "bus/multibus/multibus.h"


class vme_sun_mbadapt_device
	: public device_t
	, public device_vme_card_interface
{
public:
	vme_sun_mbadapt_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

	// set up a slot option as one of Sun's board kits
	static void kit_xy451(device_slot_interface::slot_option &option) ATTR_COLD;
	static void kit_xt472(device_slot_interface::slot_option &option) ATTR_COLD;

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	// VME master, adapter slave
	u16 vme_mem_r(offs_t offset, u16 mem_mask);
	void vme_mem_w(offs_t offset, u16 data, u16 mem_mask);
	u16 vme_io_r(offs_t offset, u16 mem_mask);
	void vme_io_w(offs_t offset, u16 data, u16 mem_mask);
	void no_xack(char const *space, u32 addr);

	// Multibus master (card DMA), adapter VME master
	u16 mbus_dma_r(offs_t offset, u16 mem_mask);
	void mbus_dma_w(offs_t offset, u16 data, u16 mem_mask);
	u32 dma_address(u32 addr) const;

	template <unsigned I> void mbus_int_w(int state) { vme_irq_w<I>(state); }
	u8 iack_r();

	required_device<multibus_device> m_bus;
	required_ioport m_sw1;
	required_ioport m_sw2;
	required_ioport m_sw3;
	required_ioport m_sw4;
	required_ioport m_sw5;
	required_ioport m_sw6;
	required_ioport m_sw7;
	required_ioport m_sw8;
	required_ioport m_sw11;
	required_ioport m_sw12;

	memory_access<24, 1, 0, ENDIANNESS_LITTLE>::specific m_mbus_mem;
	memory_access<16, 1, 0, ENDIANNESS_LITTLE>::specific m_mbus_io;

	// latched from the switches when the windows are installed
	bool m_installed;
	u32 m_mem_base;     // first A24 address of the memory window
	u16 m_io_base;      // first A16 address of the I/O window
	u8 m_sw11_value;
	u8 m_vector;

	// cycle in progress, so that the adapter doesn't answer itself
	u32 m_slave_addr;   // Multibus memory address being forwarded from VME
	u32 m_master_addr;  // VME address being forwarded from the Multibus
	bool m_unclaimed;   // no card decoded the forwarded memory address
	bool m_dma_berr;
};

DECLARE_DEVICE_TYPE(VME_SUN_MBADAPT, vme_sun_mbadapt_device)

#endif // MAME_BUS_VME_SUN_MBADAPT_H
