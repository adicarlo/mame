// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun SCSI host adapter ("sc"): the part the Multibus board (Sun-2/120,
    2/170) and the VME board (Sun-2/50, 2/160) share.  The boards are in
    bus/multibus/sun_sc.cpp and bus/vme/sun_sc.cpp.

    No SCSI chip: the handshake, byte packing and DMA are discrete logic and
    three PALs.  Sources, all for the Multibus board:
      PM  Sun SCSI Programmers' Manual, scsi.ms 1.6, 83/07/20
      TO  Sun SCSI Theory of Operation, 83/08/12
      AS  Sun-2 SCSI Interface Architectural Specification
      U108 (520-1052) SCSI control PAL, U121 (520-1054) register decode PAL,
      U204 DMA sequencer PAL, and the Multibus board schematic (840405).

    Registers, a 16-byte block (PM p. 8; TO 2.1.1):
      +00  data: a word in word mode, else the high (even) byte alone
      +02  command/status byte, upper lane: command and message-out bytes
           written, status and message-in bytes read
      +04  interface control register (ICR); a write latches 7:0 only
      +08  DMA address 23:16 (write only; the Multibus board drives 19:16)
      +0a  DMA address 15:0 (write only)
      +0c  DMA count: counts up from -(n+1); software takes ~count as the
           residual
    ICR: 0 INT_EN, 1 DMA_EN, 2 WORD_MODE, 3 PAR_EN, 4 RST, 5 SEL latched;
    6 BSY, 7 PAR, 8 I/O, 9 C/D, 10 MSG, 11 REQ, 12 INT_REQ, 13 ODD,
    14 BUS_ERR, 15 PAR_ERR read only (PM pp. 5-8; schematic sheet 1).

    The handshake (U108; TO 2.1.7.4 table): a register access that matches
    the phase -- the data register in a data phase, command/status
    otherwise -- acknowledges the REQ it answers, and ACK drops when the
    target drops REQ.  In word mode the hardware acknowledges the first
    byte in and the second byte out by itself, so one word access or DMA
    cycle moves two bytes.  Input bytes are latched as REQ rises.  The REQ
    bit reads a REQ no access has answered yet, hidden in a data phase while
    DMA is enabled.  The interrupt request is a bus error, or an unanswered
    REQ of any phase but command out, data phases only while DMA is off.
    DMA cycles start on the rising edge of the DMA request (U105), so
    enabling DMA with a data REQ already up starts one, as NetBSD expects.
    When the count has run out the board's strobes are disabled and the next
    cycle times out as a bus error (TO 2.2.3.6), leaving the count at 0
    (byte mode) or 1 (word mode).  RST drives SCSI RST and, while set,
    holds the bus error, DMA request and count overflow cleared.

    Inferred, not documented:
    - the 16 bytes repeat through the board's first 2 KB (only A3-A1 are
      decoded for them);
    - only an access that matches the phase acknowledges, and only while
      REQ is up;
    - the data register's high byte is on the bus whenever it is selected
      (data out, first byte), so it carries the IDs during selection;
    - a byte-mode DMA cycle uses the byte lane its address selects.
    Not modelled: parity (PAR_ERR never sets), bus error timing, the
    contention of a register access with a DMA cycle.
*/

#include "emu.h"
#include "sun_sc.h"

#include "bus/nscsi/devices.h"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

namespace {

enum icr_bits : u16
{
	ICR_INT_EN    = 0x0001,
	ICR_DMA_EN    = 0x0002,
	ICR_WORD_MODE = 0x0004,
	ICR_PAR_EN    = 0x0008,
	ICR_RST       = 0x0010,
	ICR_SEL       = 0x0020,
	ICR_BSY       = 0x0040,
	ICR_PAR       = 0x0080,
	ICR_IO        = 0x0100,
	ICR_CD        = 0x0200,
	ICR_MSG       = 0x0400,
	ICR_REQ       = 0x0800,
	ICR_INT_REQ   = 0x1000,
	ICR_ODD       = 0x2000,
	ICR_BUS_ERR   = 0x4000,
	ICR_PAR_ERR   = 0x8000,
};

} // anonymous namespace

sun_sc_device_base::sun_sc_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, type, tag, owner, clock)
	, nscsi_device_interface(mconfig, *this)
	, m_scsibus(*this, "scsibus")
	, m_addr_mask(0x00ffffff)
{
}

void sun_sc_device_base::device_add_mconfig(machine_config &config)
{
	NSCSI_BUS(config, m_scsibus);
	NSCSI_CONNECTOR(config, "scsibus:0", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:1", sun_scsi_devices, "harddisk");
	NSCSI_CONNECTOR(config, "scsibus:2", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:3", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:4", sun_scsi_devices, "tape");
	NSCSI_CONNECTOR(config, "scsibus:5", sun_scsi_devices, nullptr);
	NSCSI_CONNECTOR(config, "scsibus:6", sun_scsi_devices, "cdrom");
	m_scsibus->set_external_device(7, *this);
}

void sun_sc_device_base::device_start()
{
	m_dma_timer = timer_alloc(FUNC(sun_sc_device_base::dma_run), this);

	m_icr = 0;
	m_addr = 0;
	m_count = 0;
	m_data_out = 0;
	m_data_in = 0;
	m_cmd_out = 0;
	m_stat_in = 0;
	m_ctrl = 0;
	m_second = false;
	m_regacc = false;
	m_xreq = false;
	m_dmareq = false;
	m_buserr = false;
	m_overrun = false;
	m_irq = false;
	m_in_update = false;
	m_again = false;

	save_item(NAME(m_icr));
	save_item(NAME(m_addr));
	save_item(NAME(m_count));
	save_item(NAME(m_data_out));
	save_item(NAME(m_data_in));
	save_item(NAME(m_cmd_out));
	save_item(NAME(m_stat_in));
	save_item(NAME(m_ctrl));
	save_item(NAME(m_second));
	save_item(NAME(m_regacc));
	save_item(NAME(m_xreq));
	save_item(NAME(m_dmareq));
	save_item(NAME(m_buserr));
	save_item(NAME(m_overrun));
	save_item(NAME(m_irq));
}

void sun_sc_device_base::device_reset()
{
	bus_reset();
}

// bus reset clears the ICR latch (schematic sheet 1, U115)
void sun_sc_device_base::bus_reset()
{
	set_irq(false);

	m_icr = 0;
	m_second = false;
	m_regacc = false;
	m_xreq = false;
	m_dmareq = false;
	m_buserr = false;
	m_overrun = false;
	m_dma_timer->adjust(attotime::never);

	m_scsibus->ctrl_wait(m_scsi_refid, S_ALL, S_ALL);
	m_ctrl = m_scsibus->ctrl_r();
	update();
}

void sun_sc_device_base::regs_map(address_map &map)
{
	map(0x000, 0x001).mirror(0x7f0).rw(FUNC(sun_sc_device_base::data_r), FUNC(sun_sc_device_base::data_w));
	map(0x002, 0x003).mirror(0x7f0).rw(FUNC(sun_sc_device_base::cmdstat_r), FUNC(sun_sc_device_base::cmdstat_w));
	map(0x004, 0x005).mirror(0x7f0).rw(FUNC(sun_sc_device_base::icr_r), FUNC(sun_sc_device_base::icr_w));
	map(0x008, 0x009).mirror(0x7f0).lw16(
		NAME([this] (u16 data) { m_addr = (m_addr & 0x0000ffff) | (u32(data & 0xff) << 16); }));
	map(0x00a, 0x00b).mirror(0x7f0).lw16(
		NAME([this] (u16 data) { m_addr = (m_addr & 0x00ff0000) | data; }));
	map(0x00c, 0x00d).mirror(0x7f0).lrw16(
		NAME([this] () -> u16 { return m_count; }),
		NAME([this] (u16 data) { m_count = data; m_overrun = false; }));
}

u16 sun_sc_device_base::data_r(offs_t offset, u16 mem_mask)
{
	u16 const data = m_data_in;
	if (!machine().side_effects_disabled())
		reg_access(false);
	return data;
}

void sun_sc_device_base::data_w(offs_t offset, u16 data, u16 mem_mask)
{
	COMBINE_DATA(&m_data_out);
	reg_access(false);
}

u16 sun_sc_device_base::cmdstat_r(offs_t offset, u16 mem_mask)
{
	u16 const data = (u16(m_stat_in) << 8) | 0xff;
	if (!machine().side_effects_disabled())
		reg_access(true);
	return data;
}

void sun_sc_device_base::cmdstat_w(offs_t offset, u16 data, u16 mem_mask)
{
	// the latch sits on the upper half of the data bus (TO 2.1.5)
	if (ACCESSING_BITS_8_15)
		m_cmd_out = u8(data >> 8);
	reg_access(true);
}

u16 sun_sc_device_base::icr_r()
{
	u32 const ctrl = m_scsibus->ctrl_r();
	bool const req = ctrl & S_REQ;
	bool const cd = ctrl & S_CTL;
	bool const io = ctrl & S_INP;
	bool const msg = ctrl & S_MSG;
	bool const wm = m_icr & ICR_WORD_MODE;
	bool const autoack = wm && !cd && (io != m_second);
	bool const pending = req && !m_regacc && !autoack;
	bool const dma = !cd && (m_icr & ICR_DMA_EN);
	bool const intreq = m_buserr || (pending && !(cd && !io && !msg) && !dma);

	return (m_icr & (ICR_INT_EN | ICR_DMA_EN | ICR_WORD_MODE | ICR_PAR_EN))
		| ((ctrl & S_RST) ? ICR_RST : 0)
		| ((ctrl & S_SEL) ? ICR_SEL : 0)
		| ((ctrl & S_BSY) ? ICR_BSY : 0)
		| (io ? ICR_IO : 0)
		| (cd ? ICR_CD : 0)
		| (msg ? ICR_MSG : 0)
		| ((pending && !dma) ? ICR_REQ : 0)
		| (intreq ? ICR_INT_REQ : 0)
		| (m_second ? ICR_ODD : 0)
		| (m_buserr ? ICR_BUS_ERR : 0);
}

void sun_sc_device_base::icr_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOG("icr_w 0x%04x (%s)\n", data, machine().describe_context());

	// only D7-D0 reach the latch (schematic sheet 1, U115)
	if (!ACCESSING_BITS_0_7)
		return;
	m_icr = data & 0x3f;
	update();
}

// A host access to the data or command/status register: if it is the one
// the phase selects, it answers the REQ (U121 regacc, U108 REGACCL)
void sun_sc_device_base::reg_access(bool cmdstat)
{
	u32 const ctrl = m_scsibus->ctrl_r();
	if ((ctrl & S_REQ) && (bool(ctrl & S_CTL) == cmdstat))
		m_regacc = true;
	update();
}

void sun_sc_device_base::scsi_ctrl_changed()
{
	u32 const ctrl = m_scsibus->ctrl_r();
	u32 const changed = ctrl ^ m_ctrl;

	if ((changed & S_REQ) && !(ctrl & S_REQ))
	{
		// REQ dropped: ACK goes with it, and a data byte is done
		m_regacc = false;
		if (!(m_ctrl & S_CTL) && (m_icr & ICR_WORD_MODE))
			m_second = !m_second;
	}

	m_ctrl = ctrl;

	if ((changed & S_REQ) && (ctrl & S_REQ) && (ctrl & S_INP))
	{
		// latch an input byte as REQ rises (TO 2.1.5)
		drive_data();
		u8 const data = m_scsibus->data_r();
		if (ctrl & S_CTL)
			m_stat_in = data;
		else if (m_second)
			m_data_in = (m_data_in & 0xff00) | data;
		else
			m_data_in = (m_data_in & 0x00ff) | (u16(data) << 8);
	}

	update();
}

void sun_sc_device_base::drive_data()
{
	// U121: the command/status latch in command and message out, the data
	// register's high or low byte in data out, nothing when the target sends
	u8 data = 0;
	if (!(m_ctrl & S_INP))
	{
		if (m_ctrl & S_CTL)
			data = m_cmd_out;
		else
			data = m_second ? u8(m_data_out) : u8(m_data_out >> 8);
	}
	m_scsibus->data_w(m_scsi_refid, data);
}

// Recompute what the PALs drive.  Driving ACK can make the target drop or
// raise REQ at once, which calls back in here; that is run as another pass.
void sun_sc_device_base::update()
{
	if (m_in_update)
	{
		m_again = true;
		return;
	}
	m_in_update = true;

	do
	{
		m_again = false;

		if (m_icr & ICR_RST)
		{
			m_buserr = false;
			m_dmareq = false;
			m_overrun = false;
		}
		if (!(m_icr & ICR_WORD_MODE))
			m_second = false;

		bool const req = m_ctrl & S_REQ;
		bool const cd = m_ctrl & S_CTL;
		bool const io = m_ctrl & S_INP;
		bool const msg = m_ctrl & S_MSG;
		bool const wm = m_icr & ICR_WORD_MODE;
		bool const autoack = wm && !cd && (io != m_second);
		bool const ack = req && (m_regacc || autoack);
		bool const pending = req && !m_regacc && !autoack;
		bool const dma = !cd && (m_icr & ICR_DMA_EN);

		// a DMA request starts a cycle on its rising edge
		bool const xreq = pending && dma;
		if (xreq && !m_xreq && !m_buserr)
		{
			m_dmareq = true;
			m_dma_timer->adjust(attotime::zero);
		}
		m_xreq = xreq;

		drive_data();
		m_scsibus->ctrl_w(m_scsi_refid,
				(ack ? S_ACK : 0) | ((m_icr & ICR_SEL) ? S_SEL : 0) | ((m_icr & ICR_RST) ? S_RST : 0),
				S_ACK | S_SEL | S_RST);

		bool const intreq = m_buserr || (pending && !(cd && !io && !msg) && !dma);
		set_irq((m_icr & ICR_INT_EN) && intreq);
	} while (m_again);

	m_in_update = false;
}

void sun_sc_device_base::set_irq(bool irq)
{
	if (irq == m_irq)
		return;
	m_irq = irq;
	irq_out(irq);
}

/*
    A register write or a REQ edge only schedules the DMA cycle: the board
    masters the bus once the cycle that changed things has ended, as it must
    arbitrate for it (see bus/vme/sun_si.cpp).
*/
TIMER_CALLBACK_MEMBER(sun_sc_device_base::dma_run)
{
	dma_cycle();
}

void sun_sc_device_base::dma_cycle()
{
	if (!m_dmareq)
		return;
	m_dmareq = false;
	if (!(m_icr & ICR_DMA_EN) || m_buserr)
		return;

	bool const wm = m_icr & ICR_WORD_MODE;
	unsigned const n = wm ? 2 : 1;

	// the count has run out: the strobes are off, the cycle times out
	if (m_count == 0xffff || m_overrun)
	{
		LOG("DMA overrun, count %04x\n", m_count);
		m_count += n;
		m_buserr = true;
		update();
		return;
	}

	offs_t const a = m_addr & m_addr_mask;
	u16 const lane = wm ? 0xffff : BIT(a, 0) ? 0x00ff : 0xff00;
	bool ok;
	if (m_ctrl & S_INP)
	{
		// SCSI to memory: the word, or the high byte on its lane
		u16 const data = wm ? m_data_in : ((m_data_in & 0xff00) | (m_data_in >> 8));
		ok = dma_write(a & ~1, data, lane);
	}
	else
	{
		// memory to SCSI: the word, or the byte into the high half
		u16 data = 0xffff;
		ok = dma_read(a & ~1, lane, data);
		if (wm)
			m_data_out = data;
		else
			m_data_out = BIT(a, 0) ? u16(data << 8) : (data & 0xff00);
	}
	if (!ok)
	{
		LOG("DMA bus error at %06x\n", a);
		m_buserr = true;
		update();
		return;
	}

	u16 const count = m_count + n;
	if (count < m_count)
		m_overrun = true;
	m_count = count;
	m_addr = (m_addr + n) & 0x00ffffff;

	// the cycle answers the REQ that asked for it
	if (m_ctrl & S_REQ)
		m_regacc = true;
	update();
}
