// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun-3/E SCSI/Ethernet board (S3SE, 501-8027), the only disk and network
    interface of the Sun 3/E.

    A VME slave, 256 KB of A24 (or A32): an NCR 5380 with a 64 KB buffer
    and an Intel 82586 with a 128 KB buffer.  The board never masters the
    bus.  Its SCSI DMA moves bytes between the 5380 and the SCSI buffer; the
    host copies between the buffer and its own memory.  The 82586 sees only
    the Ethernet buffer.  The board has no ID PROM; the Ethernet address
    comes from the CPU's.

    Sources: Sun-3/E SCSI/Ethernet Board Hardware Reference Manual
    800-8027-02 (Jun 88) -- "M p.N" below is its printed page; the 3/E
    PROM (Rev 3.2), which drives the SCSI DMA, polled; NetBSD
    sys/arch/sun3/dev/sebuf.c, si_sebuf.c and if_ie_sebuf.c (polled PIO
    SCSI, its DMA code is #if 0); SunOS 4.1.1 GENERIC (se0 at vme24d16
    0x300000, ie0 at 0x31ff02).

    +00000-0ffff  SCSI buffer
    +10000-10007  5380, a byte each
    +1000a        SCSI DMA address: an offset in the SCSI buffer
    +1000e        SCSI DMA count, counting down per byte
    +1001a        SCSI CSR (16-bit only, M p.19)
    +1001e        SCSI vector (level 2)
    +1ff02        Ethernet CSR
    +1ff12        Ethernet vector (level 3)
    +20000-3ffff  Ethernet buffer

    The levels are fixed; the host loads the vectors (M p.15).  Interrupts
    are released by register access, not by the acknowledge (RORA, M p.31).

    Inferred, not documented:
    - SCSI CSR D10 reads 0: the manual's table has it read 1, but NetBSD's
      probe needs 0 (sebuf_match, mask 0xfcf0); a setting gives the manual's;
    - Ethernet CSR D14 set is on the wire, as on the VME-Multibus ie board
      (sun_ie.cpp): the manual says "loop back, active high", NetBSD and the
      PROM set it for normal running;
    - SCSI DMA runs whenever the count is non-zero and the 5380 asks; the
      interrupt enable gates only the interrupt (the PROM's DMA runs with it
      clear; NetBSD's "DMA enable" comment is from the si board);
    - SCSI reset (CSR D0 low) also clears the DMA address and count;
    - the 82586 address is masked to the buffer's 17 bits: the PROM builds
      its pointers in 0-0x1ffff, NetBSD in 0x20000-0x3ffff, and both work
      only if A17 and up are ignored;
    - the buffers are plain bytes: the host reads 68000 order, the 82586
      the same byte at an even address as D7-D0;
    - the vector registers keep their low byte (the interrupter is D08(O));
    - the rest of the register area answers and ignores;
    - all registers reset to 0.
    Not modelled: A32 addressing, bus cycle timing.
*/

#include "emu.h"
#include "sun_se.h"

#include "bus/nscsi/cd.h"
#include "bus/nscsi/hd.h"
#include "bus/nscsi/tape.h"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

namespace {

enum csr_bits : u16
{
	CSR_D10       = 0x0400, // reads 1 per M p.20; 0 for NetBSD's probe
	CSR_SBC_IP    = 0x0200, // the 5380's interrupt, read only
	CSR_SEND      = 0x0008, // buffer to SCSI
	CSR_INTR_EN   = 0x0004,
	CSR_VCC       = 0x0002, // reads 1
	CSR_SCSI_RES  = 0x0001, // active low
	CSR_RW        = CSR_SEND | CSR_INTR_EN | CSR_SCSI_RES,
};

enum ecsr_bits : u16
{
	ECSR_RESET  = 0x8000,   // holds the 82586 in reset
	ECSR_ONAIR  = 0x4000,   // clear for loopback (see above)
	ECSR_ATTEN  = 0x2000,   // the 82586's channel attention
	ECSR_IENAB  = 0x1000,
	ECSR_INT    = 0x0100,   // the 82586's interrupt, read only
	ECSR_RW     = ECSR_RESET | ECSR_ONAIR | ECSR_ATTEN | ECSR_IENAB,
};

// The same list as sun_si.cpp's, but each device takes time over a
// command.  SunOS 4.1.1's se driver sends the command bytes, then sets DMA
// mode and an impossible phase and waits for the phase-mismatch interrupt,
// which the 5380 raises only on REQ's rising edge (SP-1051 8.5).  A target
// that answers in no time has REQ up before the driver is ready, and the
// command times out.  0.5 ms is a period drive's order (inferred).
void sun_se_scsi_devices(device_slot_interface &device)
{
	device.option_add("cdrom", NSCSI_CDROM);
	device.option_add("harddisk", NSCSI_HARDDISK);
	device.option_add("tape", NSCSI_TAPE);
	device.set_option_machine_config("cdrom", [] (device_t *device)
	{
		downcast<nscsi_cdrom_device &>(*device).set_block_size(512);
		downcast<nscsi_full_device &>(*device).set_command_overhead(attotime::from_usec(500));
	});
	for (char const *const option : { "harddisk", "tape" })
		device.set_option_machine_config(option, [] (device_t *device) { downcast<nscsi_full_device &>(*device).set_command_overhead(attotime::from_usec(500)); });
}

INPUT_PORTS_START(sun_se)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0x300000 (se0)")
	PORT_CONFSETTING(0x01, "0x340000 (se1)")
	PORT_CONFNAME(0x02, 0x00, "SCSI CSR bit 10 reads")
	PORT_CONFSETTING(0x00, "0 (NetBSD)")
	PORT_CONFSETTING(0x02, "1 (manual)")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(VME_SUN_SE, vme_sun_se_device, "vme_sun_se", "Sun-3/E SCSI/Ethernet board")

vme_sun_se_device::vme_sun_se_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_SUN_SE, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_scsibus(*this, "scsibus")
	, m_sbc(*this, "sbc")
	, m_edlc(*this, "edlc")
	, m_config(*this, "CONFIG")
{
}

ioport_constructor vme_sun_se_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sun_se);
}

void vme_sun_se_device::device_add_mconfig(machine_config &config)
{
	NSCSI_BUS(config, m_scsibus);
	NSCSI_CONNECTOR(config, "scsibus:0", sun_se_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:1", sun_se_scsi_devices, "harddisk");
	NSCSI_CONNECTOR(config, "scsibus:2", sun_se_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:3", sun_se_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:4", sun_se_scsi_devices, "tape");
	NSCSI_CONNECTOR(config, "scsibus:5", sun_se_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:6", sun_se_scsi_devices, "cdrom");

	NCR5380(config, m_sbc);
	m_scsibus->set_external_device(7, m_sbc);
	m_sbc->irq_handler().set(FUNC(vme_sun_se_device::sbc_irq_w));
	m_sbc->drq_handler().set(FUNC(vme_sun_se_device::sbc_drq_w));

	// "an 8 MHz square wave for its internal clock" (M p.16)
	I82586(config, m_edlc, 16_MHz_XTAL / 2);
	m_edlc->set_addrmap(0, &vme_sun_se_device::edlc_map);
	m_edlc->out_irq_cb().set(FUNC(vme_sun_se_device::edlc_irq_w));

	vme_iack().set(FUNC(vme_sun_se_device::iack_r));
}

void vme_sun_se_device::device_start()
{
	m_dma_timer = timer_alloc(FUNC(vme_sun_se_device::dma_run), this);
	m_dack_timer = timer_alloc(FUNC(vme_sun_se_device::final_dack), this);

	m_sbuf = std::make_unique<u8[]>(0x10000);
	m_ebuf = std::make_unique<u8[]>(0x20000);

	m_csr = 0;
	m_addr = 0;
	m_count = 0;
	m_ecsr = 0;
	m_vec2 = 0;
	m_vec3 = 0;
	m_sbc_irq = false;
	m_sbc_drq = false;
	m_edlc_int = false;
	m_final = false;
	m_ended = false;
	m_irq2 = false;
	m_irq3 = false;

	save_pointer(NAME(m_sbuf), 0x10000);
	save_pointer(NAME(m_ebuf), 0x20000);
	save_item(NAME(m_csr));
	save_item(NAME(m_addr));
	save_item(NAME(m_count));
	save_item(NAME(m_ecsr));
	save_item(NAME(m_vec2));
	save_item(NAME(m_vec3));
	save_item(NAME(m_sbc_irq));
	save_item(NAME(m_sbc_drq));
	save_item(NAME(m_edlc_int));
	save_item(NAME(m_final));
	save_item(NAME(m_ended));
	save_item(NAME(m_irq2));
	save_item(NAME(m_irq3));
}

void vme_sun_se_device::device_reset()
{
	offs_t const base = BIT(m_config->read(), 0) ? 0x340000 : 0x300000;

	// A24, supervisor and user, data and program
	for (vme::address_modifier am : { vme::AM_39, vme::AM_3a, vme::AM_3d, vme::AM_3e })
		vme_space(am).install_device(base, base | 0x3ffff, *this, &vme_sun_se_device::vme_map);

	m_dma_timer->adjust(attotime::never);
	m_dack_timer->adjust(attotime::never);
	m_final = false;
	m_ended = false;
	m_addr = 0;
	m_count = 0;
	m_vec2 = 0;
	m_vec3 = 0;
	csr_w(0);
	ecsr_w(0, 0xffff);
}

void vme_sun_se_device::vme_map(address_map &map)
{
	map(0x00000, 0x0ffff).rw(FUNC(vme_sun_se_device::sbuf_r), FUNC(vme_sun_se_device::sbuf_w));

	map(0x10000, 0x1ffff).noprw();
	map(0x10000, 0x10007).rw(m_sbc, FUNC(ncr5380_device::read), FUNC(ncr5380_device::write));
	map(0x1000a, 0x1000b).lrw16(
		NAME([this] () -> u16 { return m_addr; }),
		NAME([this] (u16 data) { m_addr = data; dma_kick(); }));
	map(0x1000e, 0x1000f).lrw16(
		NAME([this] () -> u16 { return m_count; }),
		NAME([this] (u16 data) { count_w(data); }));
	map(0x1001a, 0x1001b).rw(FUNC(vme_sun_se_device::csr_r), FUNC(vme_sun_se_device::csr_w));
	map(0x1001e, 0x1001f).lrw16(
		NAME([this] () -> u16 { return m_vec2; }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { COMBINE_DATA(&m_vec2); }));
	map(0x1ff02, 0x1ff03).lrw16(
		NAME([this] () -> u16 { return ecsr_r(); }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { ecsr_w(data, mem_mask); }));
	map(0x1ff12, 0x1ff13).lrw16(
		NAME([this] () -> u16 { return m_vec3; }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { COMBINE_DATA(&m_vec3); }));

	map(0x20000, 0x3ffff).rw(FUNC(vme_sun_se_device::ebuf_r), FUNC(vme_sun_se_device::ebuf_w));
}

void vme_sun_se_device::edlc_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(vme_sun_se_device::edlc_r), FUNC(vme_sun_se_device::edlc_w));
}

// The host sees the buffers in 68000 order.
u16 vme_sun_se_device::sbuf_r(offs_t offset)
{
	offs_t const a = offset << 1;
	return (u16(m_sbuf[a]) << 8) | m_sbuf[a + 1];
}

void vme_sun_se_device::sbuf_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const a = offset << 1;
	if (ACCESSING_BITS_8_15)
		m_sbuf[a] = data >> 8;
	if (ACCESSING_BITS_0_7)
		m_sbuf[a + 1] = data;
}

u16 vme_sun_se_device::ebuf_r(offs_t offset)
{
	offs_t const a = offset << 1;
	return (u16(m_ebuf[a]) << 8) | m_ebuf[a + 1];
}

void vme_sun_se_device::ebuf_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const a = offset << 1;
	if (ACCESSING_BITS_8_15)
		m_ebuf[a] = data >> 8;
	if (ACCESSING_BITS_0_7)
		m_ebuf[a + 1] = data;
}

// The 82586 is little-endian: the byte at the even address is D7-D0.
u16 vme_sun_se_device::edlc_r(offs_t offset)
{
	offs_t const a = (offset << 1) & 0x1ffff;
	return m_ebuf[a] | (u16(m_ebuf[a + 1]) << 8);
}

void vme_sun_se_device::edlc_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const a = (offset << 1) & 0x1ffff;
	if (ACCESSING_BITS_0_7)
		m_ebuf[a] = data;
	if (ACCESSING_BITS_8_15)
		m_ebuf[a + 1] = data >> 8;
}

u16 vme_sun_se_device::csr_r()
{
	return (m_csr & CSR_RW) | CSR_VCC
		| (m_sbc_irq ? CSR_SBC_IP : 0)
		| (BIT(m_config->read(), 1) ? CSR_D10 : 0);
}

void vme_sun_se_device::csr_w(u16 data)
{
	LOG("csr_w 0x%04x (%s)\n", data, machine().describe_context());

	// SCSI_RES low resets the 5380 and the DMA logic
	if (!(data & CSR_SCSI_RES))
	{
		if (m_csr & CSR_SCSI_RES)
			m_sbc->reset();
		m_addr = 0;
		m_count = 0;
		m_final = false;
		m_ended = false;
		m_dack_timer->adjust(attotime::never);
	}

	m_csr = data & CSR_RW;
	update_irq();
	dma_kick();
}

void vme_sun_se_device::count_w(u16 data)
{
	m_count = data;
	m_final = false;
	m_ended = false;
	m_dack_timer->adjust(attotime::never);
	dma_kick();
}

u16 vme_sun_se_device::ecsr_r()
{
	return (m_ecsr & ECSR_RW) | (m_edlc_int ? ECSR_INT : 0);
}

// The PROM sets and clears CA and reset with byte writes to the high byte.
void vme_sun_se_device::ecsr_w(u16 data, u16 mem_mask)
{
	u16 const old = m_ecsr;
	m_ecsr = ((m_ecsr & ~mem_mask) | (data & mem_mask)) & ECSR_RW;
	LOG("ecsr 0x%04x (%s)\n", m_ecsr, machine().describe_context());

	m_edlc->reset_w(BIT(m_ecsr, 15));
	m_edlc->set_loopback(!BIT(m_ecsr, 14));

	// CA follows ATTEN; pass the 0->1 edge only (drivers rewrite the
	// register with ATTEN still set), as sun_ie.cpp does
	if ((m_ecsr & ECSR_ATTEN) && !(old & ECSR_ATTEN))
		m_edlc->ca(1);

	update_irq();
}

void vme_sun_se_device::sbc_irq_w(int state)
{
	m_sbc_irq = state;
	update_irq();
}

void vme_sun_se_device::sbc_drq_w(int state)
{
	m_sbc_drq = state;
	dma_kick();
}

void vme_sun_se_device::edlc_irq_w(int state)
{
	m_edlc_int = state;
	update_irq();
}

void vme_sun_se_device::update_irq()
{
	bool const irq2 = (m_csr & CSR_INTR_EN) && m_sbc_irq;
	if (irq2 != m_irq2)
	{
		m_irq2 = irq2;
		vme_irq_w<2>(!irq2);
	}

	bool const irq3 = (m_ecsr & ECSR_IENAB) && m_edlc_int;
	if (irq3 != m_irq3)
	{
		m_irq3 = irq3;
		vme_irq_w<3>(!irq3);
	}
}

// the acknowledge's level picks the vector
u32 vme_sun_se_device::iack_r(offs_t offset)
{
	return (offset == 3) ? u8(m_vec3) : u8(m_vec2);
}

// A register write or a DRQ edge only schedules the next byte, so a byte
// never moves inside the host access that started it (as sun_si.cpp).
void vme_sun_se_device::dma_kick()
{
	m_dma_timer->adjust(attotime::zero);
}

// Move one byte between the 5380 and the SCSI buffer.  A send whose count
// runs out pulses EOP ("only on a write operation", M p.20); a receive
// ends with the target's phase change.
TIMER_CALLBACK_MEMBER(vme_sun_se_device::dma_run)
{
	if (!m_sbc_drq || !m_count || m_final || m_ended || !(m_csr & CSR_SCSI_RES))
		return;

	if (m_csr & CSR_SEND)
		m_sbc->dma_w(m_sbuf[m_addr++]);
	else
		m_sbuf[m_addr++] = m_sbc->dma_r();

	if (!--m_count && (m_csr & CSR_SEND))
	{
		m_sbc->eop_w(1);
		m_final = true;
		m_dack_timer->adjust(attotime::from_usec(1));
	}
}

// After the last byte of a send the 5380 holds ACK until DACK cycles once
// more (SP-1051 10.5.2), as in sun3.cpp scsi_final_dack and sun_si.cpp.
// That cycle also counts: after a send the count reads 0xffff and the
// address is one past the data ("incremented by 1 more than the actual
// count", M p.21; the PROM adds 1 back).
TIMER_CALLBACK_MEMBER(vme_sun_se_device::final_dack)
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
	m_ended = true;
	if (ctrl & nscsi_device_interface::S_ACK)
		m_sbc->dma_w(0);
	m_addr++;
	m_count--;
}
