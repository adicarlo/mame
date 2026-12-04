// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun "SCSI-3" VME host adapter (si; 501-1170, 501-1217 -- which is which
    is not confirmed), the 9U VME SCSI board of the Sun-3/1xx and 3/2xx.

    An NCR 5380 behind DMA glue that masters the VMEbus: a 24-bit address
    and a byte count, a byte pack that moves words or longwords, and a
    vectored interrupt.  No register-level Sun document for the board has
    turned up; the programming model here is what NetBSD
    (sys/arch/sun3/dev/si_vme.c, si.c, sireg.h) and Linux
    (drivers/scsi/sun3_scsi.c) drive.  The 3/160 Field Service Manual
    800-1258-05 1.4 describes the older Sun-2 SCSI board's DMA controller
    along the same lines.

    The board decodes 2 KB of A24: its address switches are A23-A16 and
    A15-A11, set for 0x200000, or 0x204000 for a second board (Field
    Engineer Handbook 800-4006-04, SCSI-10); NetBSD tells it from the 4 KB
    Sun-2 "sc" board by +0x801 not answering.  The Sun-3 Configuration Guide
    (Oct 86, table 5-5) gives si0 0x200000 size 0x22.  It is a D32 VME
    device (FEH CPU-36); SunOS still reaches its registers as vme24d16.
    Registers:

    +00-07  5380, a byte each
    +08/0a  DMA address, high/low
    +0c/0e  DMA count, high/low; writing it writes the FIFO count too
    +14     FIFO data (contents on VME undocumented; reads 0 here)
    +16     FIFO count, low; the same counter as the DMA count
    +18     CSR
    +1a/1c  byte pack, high/low: bytes of a receive that didn't make a
            whole word or longword
    +1e     interrupt vector (7:0), DMA address modifier (13:8)
    +20     FIFO count, high

    Inferred, not documented:
    - the register block repeats every 64 bytes through the 2 KB;
    - the count is 24 bits, like the address, so the high word keeps 8:
      SunOS 4.1.1's Sun-2 "sc" probe writes 0x6789 at +0x0c and takes the
      board as an sc if it reads back, which a real si must fail;
    - the count is per SCSI byte: NetBSD takes the residual from it and
      patches the byte pack's LOB bytes in at the end of what it counts;
      on a send the board has fetched one byte past what the target took,
      which NetBSD's "+1 on a partial send" undoes;
    - word mode (BPCON) packs bytes into the low half (bprl, as NetBSD
      reads its leftover), longword mode from bprh down; Linux reads a
      word-mode leftover from bprh instead;
    - DMA runs while DMA_EN is set and the count is non-zero (NetBSD:
      "keep the count zero or it may start early"); there is no FIFO
      latency here, bytes move as the 5380 asks;
    - the interrupt is INTR_EN and DMA_EN and (the 5380's, or a DMA bus
      error); NetBSD: DMA_EN gates the 5380 interrupt;
    - a send whose count runs out pulses the 5380's EOP and gives it the
      closing DACK, as the Sun-3/60's onboard glue does;
    - the vector is released only when its cause is (the 5380 read);
    - the interrupt level is a jumper; the FEH lists none for the board,
      and both drivers default to 2;
    - writing the count with DMA_EN clear starts a fresh transfer and drops
      what the byte pack held: Linux doesn't reset the FIFO between
      transfers on VME, NetBSD does.
    Not modelled: NetBSD's "the VME adapter appears to suppress SBC
    interrupts when the FIFO is not empty or the FIFO count is non-zero",
    DMA_CONFLICT (touching the 5380 while DMA_EN is set) and DMA_IP; no
    driver depends on them for a correct transfer.
*/

#include "emu.h"
#include "sun_si.h"

#include "bus/nscsi/cd.h"
#include "bus/nscsi/hd.h"
#include "bus/nscsi/tape.h"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

namespace {

enum csr_bits : u16
{
	CSR_DMA_CONFLICT = 0x4000,
	CSR_DMA_BUS_ERR  = 0x2000,
	CSR_ID           = 0x1000, // 1 on the VME board (Linux probes for 0x1400)
	CSR_FIFO_FULL    = 0x0800,
	CSR_FIFO_EMPTY   = 0x0400,
	CSR_SBC_IP       = 0x0200,
	CSR_DMA_IP       = 0x0100,
	CSR_LOB          = 0x00c0,
	CSR_BPCON        = 0x0020, // DMA in words, not longwords
	CSR_DMA_EN       = 0x0010,
	CSR_SEND         = 0x0008, // memory to SCSI
	CSR_INTR_EN      = 0x0004,
	CSR_FIFO_RES     = 0x0002, // active low
	CSR_SCSI_RES     = 0x0001, // active low
};

void sun_si_scsi_devices(device_slot_interface &device)
{
	device.option_add("cdrom", NSCSI_CDROM);
	device.option_add("harddisk", NSCSI_HARDDISK);
	device.option_add("tape", NSCSI_TAPE);
	device.set_option_machine_config("cdrom", [] (device_t *device) { downcast<nscsi_cdrom_device &>(*device).set_block_size(512); });
}

INPUT_PORTS_START(sun_si)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x200000 (si0)")
	PORT_CONFSETTING(0x01, "0x204000 (si1)")
	PORT_CONFNAME(0x70, 0x20, "Interrupt level")
	PORT_CONFSETTING(0x10, "1")
	PORT_CONFSETTING(0x20, "2")
	PORT_CONFSETTING(0x30, "3")
	PORT_CONFSETTING(0x40, "4")
	PORT_CONFSETTING(0x50, "5")
	PORT_CONFSETTING(0x60, "6")
	PORT_CONFSETTING(0x70, "7")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(VME_SUN_SI, vme_sun_si_device, "vme_sun_si", "Sun SCSI-3 VME host adapter")

vme_sun_si_device::vme_sun_si_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_SUN_SI, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_scsibus(*this, "scsibus")
	, m_sbc(*this, "sbc")
	, m_config(*this, "CONFIG")
{
}

ioport_constructor vme_sun_si_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun_si);
}

void vme_sun_si_device::device_add_mconfig(machine_config &config)
{
	NSCSI_BUS(config, m_scsibus);
	NSCSI_CONNECTOR(config, "scsibus:0", sun_si_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:1", sun_si_scsi_devices, "harddisk");
	NSCSI_CONNECTOR(config, "scsibus:2", sun_si_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:3", sun_si_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:4", sun_si_scsi_devices, "tape");
	NSCSI_CONNECTOR(config, "scsibus:5", sun_si_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:6", sun_si_scsi_devices, "cdrom");

	NCR5380(config, m_sbc);
	m_scsibus->set_external_device(7, m_sbc);
	m_sbc->irq_handler().set(FUNC(vme_sun_si_device::sbc_irq_w));
	m_sbc->drq_handler().set(FUNC(vme_sun_si_device::sbc_drq_w));

	vme_iack().set(FUNC(vme_sun_si_device::iack_r));
	vme_berr().set([this] (int state) { if (!state) m_berr = true; });
}

void vme_sun_si_device::device_start()
{
	m_dack_timer = timer_alloc(FUNC(vme_sun_si_device::final_dack), this);
	m_dma_timer = timer_alloc(FUNC(vme_sun_si_device::dma_run), this);

	m_csr = 0;
	m_addr = 0;
	m_count = 0;
	m_pack = 0;
	m_packed = 0;
	m_taken = 0;
	m_iv_am = 0;
	m_sbc_irq = false;
	m_sbc_drq = false;
	m_berr = false;
	m_final = false;
	m_irq = false;
	m_level = 2;

	save_item(NAME(m_csr));
	save_item(NAME(m_addr));
	save_item(NAME(m_count));
	save_item(NAME(m_pack));
	save_item(NAME(m_packed));
	save_item(NAME(m_taken));
	save_item(NAME(m_iv_am));
	save_item(NAME(m_sbc_irq));
	save_item(NAME(m_sbc_drq));
	save_item(NAME(m_berr));
	save_item(NAME(m_final));
	save_item(NAME(m_irq));
	save_item(NAME(m_level));
}

void vme_sun_si_device::device_reset()
{
	set_irq(false);

	u32 const config = m_config->read();
	m_level = BIT(config, 4, 3);
	offs_t const base = BIT(config, 0) ? 0x204000 : 0x200000;

	// A24, supervisor and user, data and program
	for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3d, vme::AM_3e })
		vme_space(am).install_device(base, base | 0x7ff, *this, &vme_sun_si_device::vme_map);

	m_csr = 0;
	m_addr = 0;
	m_count = 0;
	m_pack = 0;
	m_packed = 0;
	m_taken = 0;
	m_berr = false;
	m_final = false;
	m_dack_timer->adjust(attotime::never);
	m_dma_timer->adjust(attotime::never);
}

void vme_sun_si_device::vme_map(address_map &map)
{
	map(0x00, 0x07).mirror(0x7c0).rw(m_sbc, FUNC(ncr5380_device::read), FUNC(ncr5380_device::write));
	map(0x08, 0x09).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_addr >> 16; }),
		NAME([this] (u16 data) { m_addr = (m_addr & 0x0000ffff) | (u32(data & 0xff) << 16); }));
	map(0x0a, 0x0b).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_addr; }),
		NAME([this] (u16 data) { m_addr = (m_addr & 0x00ff0000) | data; }));
	map(0x0c, 0x0d).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_count >> 16; }),
		NAME([this] (u16 data) { count_w(1, data); }));
	map(0x0e, 0x0f).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_count; }),
		NAME([this] (u16 data) { count_w(0, data); }));
	map(0x14, 0x15).mirror(0x7c0).lr16(NAME([] () -> u16 { return 0; }));
	map(0x16, 0x17).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_count; }),
		NAME([this] (u16 data) { count_w(0, data); }));
	map(0x18, 0x19).mirror(0x7c0).rw(FUNC(vme_sun_si_device::csr_r), FUNC(vme_sun_si_device::csr_w));
	map(0x1a, 0x1b).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_pack >> 16; }),
		NAME([this] (u16 data) { m_pack = (m_pack & 0x0000ffff) | (u32(data) << 16); }));
	map(0x1c, 0x1d).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_pack; }),
		NAME([this] (u16 data) { m_pack = (m_pack & 0xffff0000) | data; }));
	map(0x1e, 0x1f).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_iv_am; }),
		NAME([this] (u16 data) { m_iv_am = data & 0x3fff; }));
	map(0x20, 0x21).mirror(0x7c0).lrw16(
		NAME([this] () -> u16 { return m_count >> 16; }),
		NAME([this] (u16 data) { count_w(1, data); }));
}

void vme_sun_si_device::count_w(unsigned half, u16 data)
{
	if (half)
		m_count = (m_count & 0x0000ffff) | (u32(data & 0xff) << 16);
	else
		m_count = (m_count & 0xffff0000) | data;
	if (!(m_csr & CSR_DMA_EN))
	{
		m_pack = 0;
		m_packed = 0;
		m_taken = 0;
		m_final = false;
	}
	dma_kick();
}

u16 vme_sun_si_device::csr_r()
{
	return (m_csr & 0x003f) | CSR_ID
		| (((m_csr & CSR_SEND) ? (m_taken == m_packed) : !m_packed) ? CSR_FIFO_EMPTY : 0)
		| (m_sbc_irq ? CSR_SBC_IP : 0)
		| (m_berr ? CSR_DMA_BUS_ERR : 0)
		| (BIT(m_csr, 3) ? 0 : (u16(m_packed & 3) << 6));
}

void vme_sun_si_device::csr_w(u16 data)
{
	LOG("csr_w 0x%04x (%s)\n", data, machine().describe_context());

	// SCSI_RES low resets the 5380 (and the DMA logic)
	if (!(data & CSR_SCSI_RES) && (m_csr & CSR_SCSI_RES))
		m_sbc->reset();

	// FIFO_RES low empties the FIFO and byte pack and clears the bus error
	if (!(data & CSR_FIFO_RES) || !(data & CSR_SCSI_RES))
	{
		m_pack = 0;
		m_packed = 0;
		m_taken = 0;
		m_berr = false;
		m_final = false;
		m_dack_timer->adjust(attotime::never);
	}

	m_csr = data & 0x003f;
	update_irq();
	dma_kick();
}

void vme_sun_si_device::sbc_irq_w(int state)
{
	m_sbc_irq = state;
	update_irq();
}

void vme_sun_si_device::sbc_drq_w(int state)
{
	m_sbc_drq = state;
	dma_kick();
}

void vme_sun_si_device::update_irq()
{
	set_irq((m_csr & CSR_INTR_EN) && (m_csr & CSR_DMA_EN) && (m_sbc_irq || m_berr));
}

void vme_sun_si_device::set_irq(bool irq)
{
	if (irq == m_irq)
		return;
	m_irq = irq;
	switch (m_level)
	{
	case 1: vme_irq_w<1>(!irq); break;
	case 2: vme_irq_w<2>(!irq); break;
	case 3: vme_irq_w<3>(!irq); break;
	case 4: vme_irq_w<4>(!irq); break;
	case 5: vme_irq_w<5>(!irq); break;
	case 6: vme_irq_w<6>(!irq); break;
	case 7: vme_irq_w<7>(!irq); break;
	}
}

u8 vme_sun_si_device::iack_r()
{
	return u8(m_iv_am);
}

// One DMA cycle on the VMEbus, with the address modifier the driver set
// (both drivers use 0x3d); the A24 AMs are decoded, anything else is taken
// as 0x3d.
template <vme::address_modifier AM> u32 vme_sun_si_device::cycle(offs_t a, u32 data, unsigned bytes, bool write)
{
	if (bytes == 4)
	{
		if (write)
			vme_write32<AM>(a >> 2, data, 0xffffffff);
		else
			data = vme_read32<AM>(a >> 2, 0xffffffff);
	}
	else
	{
		if (write)
			vme_write16<AM>(a >> 1, u16(data), 0xffff);
		else
			data = vme_read16<AM>(a >> 1, 0xffff);
	}
	return data;
}

u32 vme_sun_si_device::cycle(offs_t a, u32 data, unsigned bytes, bool write)
{
	switch (BIT(m_iv_am, 8, 6))
	{
	case vme::AM_39: return cycle<vme::AM_39>(a, data, bytes, write);
	case vme::AM_3a: return cycle<vme::AM_3a>(a, data, bytes, write);
	case vme::AM_3b: return cycle<vme::AM_3b>(a, data, bytes, write);
	case vme::AM_3e: return cycle<vme::AM_3e>(a, data, bytes, write);
	case vme::AM_3f: return cycle<vme::AM_3f>(a, data, bytes, write);
	default:         return cycle<vme::AM_3d>(a, data, bytes, write);
	}
}

bool vme_sun_si_device::dma_read(u32 &data, unsigned bytes)
{
	m_berr = false;
	offs_t const a = m_addr & 0x00ffffff;
	data = cycle(a, 0, bytes, false);
	if (m_berr)
	{
		LOG("DMA read bus error at %06x\n", a);
		update_irq();
		return false;
	}
	m_addr = (m_addr + bytes) & 0x00ffffff;
	return true;
}

bool vme_sun_si_device::dma_write(u32 data, unsigned bytes)
{
	m_berr = false;
	offs_t const a = m_addr & 0x00ffffff;
	cycle(a, data, bytes, true);
	if (m_berr)
	{
		LOG("DMA write bus error at %06x\n", a);
		update_irq();
		return false;
	}
	m_addr = (m_addr + bytes) & 0x00ffffff;
	return true;
}

// Serve one 5380 DMA request.
/*
    A register write or a DRQ edge only schedules the next DMA cycle: the
    card masters the bus once the cycle that changed things has ended, as it
    must arbitrate for it.  Stepping inside the access would put the card's
    cycle inside the CPU's own VME cycle, which the host refuses with /BERR
    and charges to the CPU (SunOS 4.1.1 si_sbc_dma_setup setting DMA_EN
    with DRQ already up).
*/
void vme_sun_si_device::dma_kick()
{
	m_dma_timer->adjust(attotime::zero);
}

TIMER_CALLBACK_MEMBER(vme_sun_si_device::dma_run)
{
	dma_step();
}

void vme_sun_si_device::dma_step()
{
	if (!m_sbc_drq || !(m_csr & CSR_DMA_EN) || !m_count || m_berr || m_final)
		return;

	unsigned const width = (m_csr & CSR_BPCON) ? 2 : 4;
	if (m_csr & CSR_SEND)
	{
		// memory to SCSI: fetch a word or longword, hand it over high byte first
		if (m_taken == m_packed)
		{
			u32 data;
			if (!dma_read(data, width))
				return;
			m_pack = data;
			m_packed = width;
			m_taken = 0;
		}
		u8 const data = u8(m_pack >> (8 * (m_packed - 1 - m_taken)));
		m_taken++;
		m_sbc->dma_w(data);
		byte_done();
	}
	else
	{
		// SCSI to memory: pack bytes high first, write each full word or longword
		u8 const data = m_sbc->dma_r();
		unsigned const shift = 8 * (width - 1 - m_packed);
		m_pack = (m_pack & ~(u32(0xff) << shift)) | (u32(data) << shift);
		m_packed++;
		byte_done();
		if (m_packed == width)
		{
			if (dma_write(m_pack, width))
			{
				m_pack = 0;
				m_packed = 0;
			}
		}
	}
}

void vme_sun_si_device::byte_done()
{
	if (m_count && !--m_count && (m_csr & CSR_SEND))
	{
		m_sbc->eop_w(1);
		m_final = true;
		m_dack_timer->adjust(attotime::from_usec(1));
	}
}

// After the last byte of a send the 5380 holds ACK until DACK cycles once
// more (SP-1051 10.5.2); see sun3.cpp scsi_final_dack, the same logic.
TIMER_CALLBACK_MEMBER(vme_sun_si_device::final_dack)
{
	if (!m_final)
		return;

	u32 const ctrl = m_scsibus->ctrl_r();
	if (ctrl & nscsi_device_interface::S_REQ)
	{
		m_dack_timer->adjust(attotime::from_usec(1));
		return;
	}

	m_final = false;
	if (ctrl & nscsi_device_interface::S_ACK)
		m_sbc->dma_w(0);
}
