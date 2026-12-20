// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

    Sun DMA controller for the 53C90 (ESP) SCSI controller

    This is the first revision, in the Sun 3/80, with a device ID of 0.  No
    manual for it was found.  The registers are as the 3/80's boot PROM (rev
    3.0.3, feff0c00 on) and NetBSD (sys/arch/sun3/dev/dma.c, dmareg.h) use
    them:

    0   control and status
         0     interrupt pending: the SCSI controller's interrupt
         1     error pending: a memory access failed
         3-2   bytes in the pack register
         4     interrupt enable
         5     flush: drop the packed bytes and the error
         6     drain: write the packed bytes to memory
         7     reset the SCSI controller, for as long as it's set
         8     direction, 1 = SCSI to memory
         9     enable DMA
         10    request pending
         31-28 device ID
    4   address

    The SPARCstation 1 has a later revision, with a byte counter, which
    sun4.cpp emulates by itself.

    There are no registers at 8 and 0xc: Sun's header for SunOS 4.1.1
    (sundev/smreg.h) has only these two, and neither the PROM nor SunOS
    touches the others.  The byte counter and test register in NetBSD's
    header belong to later revisions.  smreg.h gives the 3/80's device ID as
    2, but NetBSD accepts only 0 or 8 on this machine.

    TODO:
    - smreg.h also has the next byte address (bits 12-11) and diagnostic bits
      (29-15), which may belong to later revisions too
    - does reaching the end of a transfer drain the pack register?  Software
      always does it

***************************************************************************/

#include "emu.h"
#include "sun_dma.h"

#define LOG_REGS    (1U << 1)
#define LOG_XFER    (1U << 2)

#define VERBOSE (0)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(SUN_DMA, sun_dma_device, "sun_dma", "Sun SCSI DMA Controller")

namespace {

enum : u32
{
	CTRL_INT_PEND = 0x00000001,
	CTRL_ERR_PEND = 0x00000002,
	CTRL_INT_EN   = 0x00000010,
	CTRL_FLUSH    = 0x00000020,
	CTRL_DRAIN    = 0x00000040,
	CTRL_RESET    = 0x00000080,
	CTRL_WRITE    = 0x00000100,
	CTRL_EN_DMA   = 0x00000200,
	CTRL_REQ_PEND = 0x00000400,

	CTRL_RW       = CTRL_INT_EN | CTRL_RESET | CTRL_WRITE | CTRL_EN_DMA
};

} // anonymous namespace

sun_dma_device::sun_dma_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN_DMA, tag, owner, clock)
	, m_irq_cb(*this)
	, m_scsi_reset_cb(*this)
	, m_scsi_dma_r_cb(*this, 0xff)
	, m_scsi_dma_w_cb(*this)
	, m_mem_r_cb(*this, 0xffffffff)
	, m_mem_w_cb(*this)
	, m_ctrl(0)
	, m_addr(0)
	, m_pack(0)
	, m_pack_mask(0)
	, m_error(false)
	, m_scsi_irq(false)
	, m_scsi_drq(false)
	, m_irq(false)
	, m_bus_error(false)
	, m_busy(false)
{
}

void sun_dma_device::map(address_map &map)
{
	map(0x0, 0x3).rw(FUNC(sun_dma_device::ctrl_r), FUNC(sun_dma_device::ctrl_w));
	map(0x4, 0x7).rw(FUNC(sun_dma_device::addr_r), FUNC(sun_dma_device::addr_w));
}

void sun_dma_device::device_start()
{
	save_item(NAME(m_ctrl));
	save_item(NAME(m_addr));
	save_item(NAME(m_pack));
	save_item(NAME(m_pack_mask));
	save_item(NAME(m_error));
	save_item(NAME(m_scsi_irq));
	save_item(NAME(m_scsi_drq));
	save_item(NAME(m_irq));
}

// m_scsi_irq and m_scsi_drq follow the SCSI controller
void sun_dma_device::device_reset()
{
	m_ctrl = 0;
	m_addr = 0;
	m_error = false;
	clear_pack();
	update_irq();
}

void sun_dma_device::scsi_irq_w(int state)
{
	m_scsi_irq = state;
	update_irq();
}

void sun_dma_device::scsi_drq_w(int state)
{
	m_scsi_drq = state;
	if (state)
		transfer();
}

void sun_dma_device::update_irq()
{
	bool const irq = (m_ctrl & CTRL_INT_EN) && (m_scsi_irq || m_error);
	if (irq != m_irq)
	{
		m_irq = irq;
		m_irq_cb(irq);
	}
}

u32 sun_dma_device::ctrl_r()
{
	return m_ctrl
		| (m_scsi_irq ? CTRL_INT_PEND : 0)
		| (m_error ? CTRL_ERR_PEND : 0)
		| ((BIT(m_pack_mask, 0) + BIT(m_pack_mask, 8) + BIT(m_pack_mask, 16) + BIT(m_pack_mask, 24)) << 2)
		| (m_scsi_drq ? CTRL_REQ_PEND : 0);
}

void sun_dma_device::ctrl_w(offs_t offset, u32 data, u32 mem_mask)
{
	LOGMASKED(LOG_REGS, "%s: control %08x & %08x\n", machine().describe_context(), data, mem_mask);
	u32 const old = m_ctrl;
	m_ctrl = (m_ctrl & ~(mem_mask & CTRL_RW)) | (data & mem_mask & CTRL_RW);
	data &= mem_mask;

	if ((old ^ m_ctrl) & CTRL_RESET)
		m_scsi_reset_cb((m_ctrl & CTRL_RESET) ? ASSERT_LINE : CLEAR_LINE);

	if (data & (CTRL_RESET | CTRL_FLUSH))
	{
		m_error = false;
		clear_pack();
	}
	else if (data & CTRL_DRAIN)
	{
		m_error = false;
		flush_pack();
	}

	update_irq();
	transfer();
}

u32 sun_dma_device::addr_r()
{
	return m_addr;
}

void sun_dma_device::addr_w(offs_t offset, u32 data, u32 mem_mask)
{
	LOGMASKED(LOG_REGS, "%s: address %08x & %08x\n", machine().describe_context(), data, mem_mask);
	COMBINE_DATA(&m_addr);
}

void sun_dma_device::clear_pack()
{
	m_pack = 0;
	m_pack_mask = 0;
}

void sun_dma_device::flush_pack()
{
	if (!m_pack_mask)
		return;

	// the address has moved past the last packed byte
	offs_t const addr = (m_addr - 1) & ~offs_t(3);
	LOGMASKED(LOG_XFER, "write %08x = %08x & %08x\n", addr, m_pack, m_pack_mask);
	m_bus_error = false;
	m_mem_w_cb(addr, m_pack, m_pack_mask);
	clear_pack();
	if (m_bus_error)
	{
		m_error = true;
		update_irq();
	}
}

void sun_dma_device::transfer()
{
	// moving a byte changes the request line
	if (m_busy)
		return;
	m_busy = true;

	while (m_scsi_drq && (m_ctrl & CTRL_EN_DMA) && !(m_ctrl & CTRL_RESET) && !m_error)
	{
		unsigned const shift = (~m_addr & 3) * 8;
		if (m_ctrl & CTRL_WRITE)
		{
			m_pack |= u32(m_scsi_dma_r_cb()) << shift;
			m_pack_mask |= u32(0xff) << shift;
			m_addr++;
			if (!(m_addr & 3))
				flush_pack();
		}
		else
		{
			m_bus_error = false;
			u32 const data = m_mem_r_cb(m_addr & ~offs_t(3), u32(0xff) << shift);
			if (m_bus_error)
			{
				m_error = true;
				update_irq();
				break;
			}
			m_addr++;
			m_scsi_dma_w_cb(u8(data >> shift));
		}
	}

	m_busy = false;
}
