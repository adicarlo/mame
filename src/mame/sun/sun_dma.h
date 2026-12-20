// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

    Sun DMA controller for the 53C90 (ESP) SCSI controller, as on the Sun 3/80

***************************************************************************/

#ifndef MAME_SUN_SUN_DMA_H
#define MAME_SUN_SUN_DMA_H

#pragma once

class sun_dma_device : public device_t
{
public:
	sun_dma_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// interrupt to the CPU
	auto irq_cb() { return m_irq_cb.bind(); }
	// SCSI controller: reset, and its DMA port
	auto scsi_reset_cb() { return m_scsi_reset_cb.bind(); }
	auto scsi_dma_r_cb() { return m_scsi_dma_r_cb.bind(); }
	auto scsi_dma_w_cb() { return m_scsi_dma_w_cb.bind(); }
	// memory, offset is the byte address of a longword; call bus_error() from
	// these when the address doesn't translate
	auto mem_r_cb() { return m_mem_r_cb.bind(); }
	auto mem_w_cb() { return m_mem_w_cb.bind(); }

	void map(address_map &map) ATTR_COLD;

	void scsi_irq_w(int state);
	void scsi_drq_w(int state);
	void bus_error() { m_bus_error = true; }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u32 ctrl_r();
	void ctrl_w(offs_t offset, u32 data, u32 mem_mask);
	u32 addr_r();
	void addr_w(offs_t offset, u32 data, u32 mem_mask);

	void transfer();
	void flush_pack();
	void clear_pack();
	void update_irq();

	devcb_write_line m_irq_cb;
	devcb_write_line m_scsi_reset_cb;
	devcb_read8 m_scsi_dma_r_cb;
	devcb_write8 m_scsi_dma_w_cb;
	devcb_read32 m_mem_r_cb;
	devcb_write32 m_mem_w_cb;

	u32 m_ctrl;         // the bits that are written and read back
	u32 m_addr;
	u32 m_pack;         // bytes from the SCSI controller not yet in memory,
	u32 m_pack_mask;    // in their byte lanes
	bool m_error;
	bool m_scsi_irq;
	bool m_scsi_drq;
	bool m_irq;
	bool m_bus_error;   // set by the memory callbacks
	bool m_busy;        // in transfer()
};

DECLARE_DEVICE_TYPE(SUN_DMA, sun_dma_device)

#endif // MAME_SUN_SUN_DMA_H
