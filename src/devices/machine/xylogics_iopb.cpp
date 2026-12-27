// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    The registers and command chains of the Xylogics 450 and 451 SMD disk
    controllers and the 472 tape controller, which are alike.  This follows
    the 450 User's Manual (166-017-001E, May 1985, "M") and the 472 User's
    Manual (166-018-001G, March 1990, "T").

    Six byte registers, numbered as the manuals do (M p.8, T p.10):

    0  IOPB relocation low
    1  IOPB relocation high
    2  IOPB address low
    3  IOPB address high
    4  CSR: 7 go/busy, 6 error, 5 double error, 4 interrupt pending,
       3 24-bit addressing, 2 attention request, 1 attention ack,
       0 drive ready (M p.9-11, T p.11-13)
    5  read: controller reset; write: update IOPB (M p.11-12)

    A jumper picks how a relocation word and an address word make a memory
    address (M p.6-7, T p.8-9): relocation * 16 + address, 20 bits, or
    relocation * 65536 + address, of which the board drives 24 bits.

    Commands are I/O parameter blocks (IOPBs) the controller fetches from
    memory by DMA, runs, and updates in place; they may be chained.  As
    16-bit words, the even byte low, every IOPB starts with:

    0  command in the low byte (AUD, RELO, CHEN, IEN, command)
    1  completion code | status (ERRS, controller type, DONE)

    Not modelled: the update IOPB register, and the invalid status (A0) the
    472 shows for a moment after a write to the CSR (T p.13).  An attention
    request is acknowledged at the end of an IOPB, and a change the host then
    makes to that IOPB's own chain bit is not seen.
*/

#include "emu.h"
#include "xylogics_iopb.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum csr_mask : u8
{
	CSR_GBSY = 0x80,
	CSR_ERR  = 0x40,
	CSR_DERR = 0x20,
	CSR_IPND = 0x10,
	CSR_ADRM = 0x08,
	CSR_AREQ = 0x04,
	CSR_AACK = 0x02,
	CSR_DRDY = 0x01,
};

// IOPB word 1, low byte; the controller type is in bits 4-2
enum stat1_mask : u16
{
	STAT1_ERRS = 0x0080,
	STAT1_DONE = 0x0001,
};

} // anonymous namespace

xylogics_iopb_device_base::xylogics_iopb_device_base(
		machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock,
		unsigned words, unsigned next, u8 ctype)
	: device_t(mconfig, type, tag, owner, clock)
	, m_addr24(true)
	, m_cur{}
	, m_go_pending(false)
	, m_words(words)
	, m_next(next)
	, m_ctype(ctype)
	, m_start_timer(nullptr)
	, m_finish_timer(nullptr)
	, m_reloc(0)
	, m_addr(0)
	, m_csr(0)
	, m_iopb_reloc(0)
	, m_iopb(0)
	, m_code(0)
	, m_irq(false)
{
	assert(words <= std::size(m_cur));
}

void xylogics_iopb_device_base::device_start()
{
	m_start_timer = timer_alloc(FUNC(xylogics_iopb_device_base::start), this);
	m_finish_timer = timer_alloc(FUNC(xylogics_iopb_device_base::finish), this);

	save_item(NAME(m_addr24));
	save_item(NAME(m_cur));
	save_item(NAME(m_go_pending));
	save_item(NAME(m_reloc));
	save_item(NAME(m_addr));
	save_item(NAME(m_csr));
	save_item(NAME(m_iopb_reloc));
	save_item(NAME(m_iopb));
	save_item(NAME(m_code));
	save_item(NAME(m_irq));
}

void xylogics_iopb_device_base::device_reset()
{
	controller_reset();
}

u32 xylogics_iopb_device_base::physical(u16 reloc, u16 addr) const
{
	if (m_addr24)
		return ((u32(reloc) << 16) | addr) & 0x00ffffff;
	else
		return ((u32(reloc) << 4) + addr) & 0x000fffff;
}

u8 xylogics_iopb_device_base::reg_r(offs_t offset)
{
	switch (offset)
	{
	case 0: return u8(m_reloc);
	case 1: return m_reloc >> 8;
	case 2: return u8(m_addr);
	case 3: return m_addr >> 8;
	case 4: return csr_r();
	case 5:
		if (!machine().side_effects_disabled())
		{
			LOG("controller reset (%s)\n", machine().describe_context());
			controller_reset();
		}
		return 0;
	default: return 0xff;
	}
}

void xylogics_iopb_device_base::reg_w(offs_t offset, u8 data)
{
	switch (offset)
	{
	case 0: m_reloc = (m_reloc & 0xff00) | data; break;
	case 1: m_reloc = (m_reloc & 0x00ff) | (u16(data) << 8); break;
	case 2: m_addr = (m_addr & 0xff00) | data; break;
	case 3: m_addr = (m_addr & 0x00ff) | (u16(data) << 8); break;
	case 4: csr_w(data); break;
	case 5: LOG("update IOPB (ignored)\n"); break;
	}
}

void xylogics_iopb_device_base::controller_reset()
{
	m_start_timer->adjust(attotime::never);
	m_finish_timer->adjust(attotime::never);
	m_csr = 0;
	update_irq();
}

u8 xylogics_iopb_device_base::csr_r()
{
	return m_csr | (m_addr24 ? CSR_ADRM : 0) | (drive_ready() ? CSR_DRDY : 0);
}

void xylogics_iopb_device_base::csr_w(u8 data)
{
	if (data & CSR_IPND)
		m_csr &= ~CSR_IPND;

	if (m_csr & CSR_GBSY)
	{
		// only the attention request and interrupt bits may be written
		// while busy (M p.9)
		if (data & CSR_AREQ)
			m_csr |= CSR_AREQ;
		else if (m_csr & CSR_AREQ)
		{
			// the host has finished with the chain: carry on if it was held
			if (m_csr & CSR_AACK)
				m_start_timer->adjust(attotime::from_usec(10));
			m_csr &= ~(CSR_AREQ | CSR_AACK);
		}
	}
	else
	{
		if (data & CSR_ERR)
			m_csr &= ~(CSR_ERR | CSR_DERR);
		m_csr = (m_csr & ~CSR_AREQ) | (data & CSR_AREQ);

		if (data & CSR_GBSY)
		{
			m_iopb_reloc = m_reloc;
			m_iopb = m_addr;
			LOG("go, IOPB %06x (%s)\n", physical(m_iopb_reloc, m_iopb), machine().describe_context());
			m_csr |= CSR_GBSY;
			m_go_pending = m_csr & CSR_IPND;

			// the controller fetches the IOPB once it has the bus, after
			// this cycle has ended
			m_start_timer->adjust(attotime::from_usec(10));
		}
	}
	update_irq();
}

bool xylogics_iopb_device_base::iopb_store_word(unsigned word)
{
	return dma_write(physical(m_iopb_reloc, m_iopb) + word * 2, m_cur[word]);
}

void xylogics_iopb_device_base::bus_error()
{
	LOG("IOPB bus error at %06x\n", physical(m_iopb_reloc, m_iopb));
	m_csr = (m_csr & ~CSR_GBSY) | CSR_ERR | CSR_DERR | CSR_IPND;
	update_irq();
}

TIMER_CALLBACK_MEMBER(xylogics_iopb_device_base::start)
{
	u32 const a = physical(m_iopb_reloc, m_iopb);
	for (unsigned i = 0; i < m_words; i++)
		if (!dma_read(a + i * 2, m_cur[i]))
		{
			bus_error();
			return;
		}

	execute();
}

void xylogics_iopb_device_base::complete(u8 code, attotime const &delay)
{
	m_code = code;
	m_finish_timer->adjust(delay);
}

TIMER_CALLBACK_MEMBER(xylogics_iopb_device_base::finish)
{
	bool const error = is_error(m_code);
	LOG("IOPB %06x command %04x code %02x\n", physical(m_iopb_reloc, m_iopb), m_cur[0], m_code);

	// the status word goes last: DONE says the rest is there
	m_cur[1] = (u16(m_code) << 8) | (m_ctype << 2) | STAT1_DONE | (error ? STAT1_ERRS : 0);
	if (!iopb_store() || !iopb_store_word(1))
	{
		bus_error();
		return;
	}

	if (!error && (m_cur[0] & COMM_CHEN))
	{
		if ((m_cur[0] & COMM_IEN) && interrupt_each())
			m_csr |= CSR_IPND;
		m_iopb = m_cur[m_next];
		if (m_csr & CSR_AREQ)
			m_csr |= CSR_AACK;      // hold until the host clears AREQ
		else
			m_start_timer->adjust(attotime::from_usec(10));
		update_irq();
		return;
	}

	m_csr &= ~CSR_GBSY;
	if (error)
		m_csr |= CSR_ERR;
	if (m_cur[0] & COMM_IEN)
		m_csr |= CSR_IPND;
	update_irq();
}

void xylogics_iopb_device_base::update_irq()
{
	bool const irq = m_csr & CSR_IPND;
	if (irq == m_irq)
		return;
	m_irq = irq;
	irq_out(irq);
}
