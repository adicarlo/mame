// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

  3Com EtherBox

  An external Ethernet controller for the Apple Lisa, on a parallel port
  (usually a port of a dual parallel card): a SEEQ DQ8001 EDLC, three
  2 KB packet buffers (one transmit, two receive), an address PROM, and
  no processor.  The host sees 16 byte registers multiplexed over the
  port's single data path.

  Source: 3Com EtherBox External Reference Specification, Sep 1983
  ("spec" below; page numbers are the printed ones).  Driver: UniPlus
  if_eb.c.

  The port (Appendix A):
  - CMD* low: the data bus carries the SELECTION register, whose low 4
    bits pick the register that later data accesses (CMD* high) reach.
  - DRW high: the EtherBox drives the bus.  Reads are combinational:
    the selected byte is on the bus while DRW is high, and the host
    latches it before or on PSTRB*'s rising edge; that edge then
    advances the buffer pointer.  Writes are taken on PSTRB*'s rising
    edge too.
  - BSY high is the interrupt: a pulse (> 600 ns) for a received packet,
    held for a transmit until Transmit Status is read.  The 6522 sees it
    on CA1, which is edge triggered and cleared by any access to port A,
    so a receive pulse can be lost while the host is talking to the box
    (Apple's 27 May 1983 memo in the spec); this is kept.
  - OCD is grounded in the box.

  Buffers (spec pp 3-5, 15-17): transmit packets are end aligned and
  reached through the Transmit Buffer Pointer; receive packets are
  front aligned behind a two-byte header (status and the end pointer)
  and reached through the Bus Pointer, which the host can only clear.
  The Bus Pointer also addresses the PROM.  A buffer switch per buffer
  gives it to the controller (set, only by the host) or back to the host
  (reset, only by the controller).

  Not modelled: collisions (the emulated wire has none), the external
  loopback plug, the stale receive status of a buffer the controller
  was writing when reset.

  Inferred (spec silent):
  - write-only registers and buffers the controller owns read as $FF;
    the undefined high bits of Transmit Status and the Collision Counter
    read as zero; the SELECTION register reads back in the low 4 bits
  - the receive buffer holds the frame check sequence after the data
  - an EDLC reset clears the receive and transmit commands and stops
    reception, but lets a transmit already on the wire finish
  - frames from the host shorter than the Ethernet minimum are padded,
    as the sender's interface would have on a real wire
  - the PROM's address, date and assembly bytes (no dump)

***************************************************************************/

#include "emu.h"
#include "etherbox.h"

#include "dinetwork.h"

#include "hashing.h"
#include "multibyte.h"

#include <algorithm>
#include <cstring>
#include <iterator>

#define LOG_REG   (1U << 1)
#define LOG_FRAME (1U << 2)

//#define VERBOSE (LOG_GENERAL | LOG_REG | LOG_FRAME)
#include "logmacro.h"

#define LOGREG(...)   LOGMASKED(LOG_REG, __VA_ARGS__)
#define LOGFRAME(...) LOGMASKED(LOG_FRAME, __VA_ARGS__)


namespace {

class etherbox_device : public device_t, public device_applepp_interface, public device_network_interface
{
private:
	enum : u8 {
		REG_XCSR    = 0x7,  // transmit command (W) / status (R)
		REG_XBP_HI  = 0x8,
		REG_XBP_LO  = 0x9,
		REG_PROM    = 0xa,  // PROM (R) / bus pointer clear (W)
		REG_AUX     = 0xb,
		REG_COLL    = 0xc,
		REG_XMTBUF  = 0xd,
		REG_RCVBUFA = 0xe,
		REG_RCVBUFB = 0xf
	};

	enum : u8 {
		AUX_EDLCRES = 0x80,
		AUX_SYSEI   = 0x40,
		AUX_RBBSW   = 0x20,
		AUX_RBASW   = 0x10,
		AUX_XBUFSW  = 0x08,
		AUX_RBBA    = 0x04, // status only
		AUX_XEOFDIS = 0x02,
		AUX_POWINTR = 0x01,

		AUX_XCVR    = 0x80  // status: the integral transceiver is enabled
	};

	enum : u8 {
		XS_READY    = 0x08,
		XS_COLL16   = 0x04,
		XS_COLL     = 0x02,
		XS_UNDER    = 0x01
	};

	// buffer numbers
	enum : int { XMT = 0, RCV_A = 1, RCV_B = 2 };

	static constexpr u32 BUF_SIZE = 2048;
	static constexpr u32 PTR_MASK = BUF_SIZE - 1;
	static constexpr u32 MIN_FRAME = 60;    // without the FCS
	static constexpr u32 MAX_DATA = 2046;   // what a receive buffer keeps

public:
	etherbox_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	virtual void pd_w(u8 data) override;
	virtual void pstrb_w(int level) override;
	virtual void prw_w(int level) override;
	virtual void pcmd_w(int level) override;
	virtual void pres_w(int level) override;

	virtual void send_complete_cb(int result) override;
	virtual int recv_start_cb(u8 *buf, int len) override;
	virtual void recv_complete_cb(int result) override;

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	TIMER_CALLBACK_MEMBER(rx_pulse_end);

	u8 read_reg(u8 reg) const;
	void read_done(u8 reg);
	void write_reg(u8 reg, u8 data);
	void update_bus();
	void update_bsy();
	void controller_reset();
	void edlc_reset();
	void start_transmit();
	bool bsy_level() const;
	bool switch_set(int buf) const;
	int pick_rx_buffer() const;
	bool address_match(const u8 *buf) const;
	void store_frame(int buf, const u8 *frame, u32 len);

	emu_timer *m_rx_pulse_timer;

	u8 m_buf[3][BUF_SIZE];
	u8 m_prom[32];
	u8 m_station[6];

	u8 m_sel;
	u8 m_rxcmd, m_txcmd, m_txstat, m_coll;
	u16 m_xbp, m_bbp;
	u8 m_aux;           // SYSEI, the three switches, XEOFDIS
	bool m_edlc_in_reset;
	bool m_pui, m_rbba, m_tx_int, m_rx_pulse, m_bsy;

	// port lines from the host
	u8 m_host_data;
	u8 m_strb, m_drw, m_cmd, m_cres;

	// frame on the way in (receive) or out (own broadcast looped back)
	u8 m_rx_frame[BUF_SIZE];
	u32 m_rx_len;
	s32 m_rx_target;
	u8 m_tx_frame[BUF_SIZE];
	u32 m_tx_len;
	bool m_tx_underflow;   // no end of frame: nothing went on the wire
};

etherbox_device::etherbox_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	device_t(mconfig, APPLEPP_ETHERBOX, tag, owner, clock),
	device_applepp_interface(mconfig, *this),
	device_network_interface(mconfig, *this, 10)
{
}

void etherbox_device::device_start()
{
	m_rx_pulse_timer = timer_alloc(FUNC(etherbox_device::rx_pulse_end), this);

	// PROM (spec p 5): station address, month and year of manufacture,
	// top assembly dash number and revision, zeroes, then the one's
	// complement of the sum of bytes 00-1E.  3Com's block, 02-60-8C.
	static constexpr u8 address[6] = { 0x02, 0x60, 0x8c, 0x4c, 0x15, 0xa0 };
	std::fill(std::begin(m_prom), std::end(m_prom), 0);
	std::copy(std::begin(address), std::end(address), m_prom);
	m_prom[6] = 9;      // September
	m_prom[7] = 83;     // 1983
	u8 sum = 0;
	for(int i = 0; i != 0x1f; i++)
		sum += m_prom[i];
	m_prom[0x1f] = ~sum;

	// The box has its own supply: everything below is its power-on state,
	// which a Lisa reset leaves alone (CRES* is the host's way to reset it)
	for(auto &b : m_buf)
		std::fill(std::begin(b), std::end(b), 0);
	std::fill(std::begin(m_station), std::end(m_station), 0);
	m_sel = 0;
	m_rxcmd = m_txcmd = m_txstat = m_coll = 0;
	m_xbp = m_bbp = 0;
	m_aux = 0;
	m_edlc_in_reset = false;
	m_pui = true;
	m_rbba = false;
	m_tx_int = false;
	m_rx_pulse = false;
	m_bsy = false;
	m_host_data = 0xff;
	m_strb = m_drw = m_cmd = m_cres = 1;
	m_rx_len = m_tx_len = 0;
	m_tx_underflow = false;
	m_rx_target = -1;

	save_item(NAME(m_buf));
	save_item(NAME(m_station));
	save_item(NAME(m_sel));
	save_item(NAME(m_rxcmd));
	save_item(NAME(m_txcmd));
	save_item(NAME(m_txstat));
	save_item(NAME(m_coll));
	save_item(NAME(m_xbp));
	save_item(NAME(m_bbp));
	save_item(NAME(m_aux));
	save_item(NAME(m_edlc_in_reset));
	save_item(NAME(m_pui));
	save_item(NAME(m_rbba));
	save_item(NAME(m_tx_int));
	save_item(NAME(m_rx_pulse));
	save_item(NAME(m_bsy));
	save_item(NAME(m_host_data));
	save_item(NAME(m_strb));
	save_item(NAME(m_drw));
	save_item(NAME(m_cmd));
	save_item(NAME(m_cres));
	save_item(NAME(m_rx_frame));
	save_item(NAME(m_rx_len));
	save_item(NAME(m_rx_target));
	save_item(NAME(m_tx_frame));
	save_item(NAME(m_tx_len));
	save_item(NAME(m_tx_underflow));
}

void etherbox_device::device_reset()
{
	m_connector->pchk_set(0);   // OCD: grounded in the box
	// the box keeps its state across a Lisa reset, so BSY follows from it
	// (PUI holds it high until the host clears it)
	m_bsy = bsy_level();
	m_connector->pbsy_set(m_bsy);
	update_bus();
}


// The host side of the port

void etherbox_device::pd_w(u8 data)
{
	m_host_data = data;
}

void etherbox_device::prw_w(int level)
{
	m_drw = level;
	update_bus();
}

void etherbox_device::pcmd_w(int level)
{
	m_cmd = level;
	update_bus();
}

void etherbox_device::pstrb_w(int level)
{
	const bool rising = !m_strb && level;
	m_strb = level;
	if(!rising || !m_cres)
		return;

	if(!m_cmd) {
		// CMD* asserted: the SELECTION register
		if(!m_drw) {
			m_sel = m_host_data & 0xf;
			LOGREG("%s: select %x\n", machine().describe_context(), m_sel);
		}
	} else if(m_drw)
		read_done(m_sel);
	else
		write_reg(m_sel, m_host_data);

	update_bus();
}

void etherbox_device::pres_w(int level)
{
	if(m_cres && !level)
		controller_reset();
	m_cres = level;
	update_bus();
}

void etherbox_device::update_bus()
{
	// Driven while DRW asks for it; the card's transceivers decide who sees it
	if(!m_drw)
		return;
	m_connector->pd_set(!m_cmd ? m_sel : read_reg(m_sel));
}

bool etherbox_device::bsy_level() const
{
	// Power-on interrupt is not maskable; the rest need SYSTEM INTERRUPT ENABLE
	return m_pui || ((m_aux & AUX_SYSEI) && (m_tx_int || m_rx_pulse));
}

void etherbox_device::update_bsy()
{
	const bool bsy = bsy_level();
	if(bsy != m_bsy) {
		m_bsy = bsy;
		m_connector->pbsy_set(bsy);
	}
}

TIMER_CALLBACK_MEMBER(etherbox_device::rx_pulse_end)
{
	m_rx_pulse = false;
	update_bsy();
}


// Registers

bool etherbox_device::switch_set(int buf) const
{
	static constexpr u8 bits[3] = { AUX_XBUFSW, AUX_RBASW, AUX_RBBSW };
	return m_aux & bits[buf];
}

u8 etherbox_device::read_reg(u8 reg) const
{
	switch(reg) {
	case REG_XCSR:
		return m_txstat;
	case REG_XBP_HI:
		return m_xbp >> 8;
	case REG_XBP_LO:
		return m_xbp & 0xff;
	case REG_PROM:
		return m_prom[m_bbp & 0x1f];
	case REG_AUX:
		return AUX_XCVR | (m_aux & (AUX_SYSEI | AUX_RBBSW | AUX_RBASW | AUX_XBUFSW | AUX_XEOFDIS))
				| (m_rbba ? AUX_RBBA : 0) | (m_pui ? AUX_POWINTR : 0);
	case REG_COLL:
		return m_coll & 0xf;
	case REG_XMTBUF:
		return switch_set(XMT) ? 0xff : m_buf[XMT][m_xbp];
	case REG_RCVBUFA:
		return switch_set(RCV_A) ? 0xff : m_buf[RCV_A][m_bbp];
	case REG_RCVBUFB:
		return switch_set(RCV_B) ? 0xff : m_buf[RCV_B][m_bbp];
	default:
		// station address and receive command are write-only
		return 0xff;
	}
}

// A read strobe has ended: step the pointer behind the register read
void etherbox_device::read_done(u8 reg)
{
	LOGREG("%s: read %x = %02x\n", machine().describe_context(), reg, read_reg(reg));
	switch(reg) {
	case REG_XCSR:
		// the transmit interrupt holds BSY until the status is read
		m_tx_int = false;
		update_bsy();
		break;
	case REG_PROM:
	case REG_RCVBUFA:
	case REG_RCVBUFB:
		m_bbp = (m_bbp + 1) & PTR_MASK;
		break;
	case REG_XMTBUF:
		m_xbp = (m_xbp + 1) & PTR_MASK;
		break;
	}
}

void etherbox_device::write_reg(u8 reg, u8 data)
{
	LOGREG("%s: write %x = %02x\n", machine().describe_context(), reg, data);
	switch(reg) {
	case 0: case 1: case 2: case 3: case 4: case 5:
		m_station[reg] = data;
		if(reg == 5)
			set_mac(m_station);
		break;
	case 6:
		m_rxcmd = data;
		break;
	case REG_XCSR:
		m_txcmd = data;
		break;
	case REG_XBP_HI:
		m_xbp = ((data & 7) << 8) | (m_xbp & 0xff);
		break;
	case REG_XBP_LO:
		m_xbp = (m_xbp & 0x700) | data;
		break;
	case REG_PROM:
		m_bbp = 0;
		break;
	case REG_AUX: {
		const bool reset = data & AUX_EDLCRES;
		if(reset && !m_edlc_in_reset)
			edlc_reset();
		m_edlc_in_reset = reset;

		// the system can only set the switches (spec p 11)
		const u8 newly = data & (AUX_RBBSW | AUX_RBASW | AUX_XBUFSW) & ~m_aux;
		m_aux = (m_aux & (AUX_RBBSW | AUX_RBASW | AUX_XBUFSW)) | (data & (AUX_SYSEI | AUX_RBBSW | AUX_RBASW | AUX_XBUFSW | AUX_XEOFDIS));
		if(data & AUX_POWINTR)
			m_pui = false;
		if(newly & AUX_XBUFSW)
			start_transmit();
		update_bsy();
		break;
	}
	case REG_COLL:
		m_coll = data;
		break;
	case REG_XMTBUF:
		if(!switch_set(XMT))
			m_buf[XMT][m_xbp] = data;
		m_xbp = (m_xbp + 1) & PTR_MASK;
		break;
	case REG_RCVBUFA:
	case REG_RCVBUFB:
		if(!switch_set(reg - REG_RCVBUFA + RCV_A))
			m_buf[reg - REG_RCVBUFA + RCV_A][m_bbp] = data;
		m_bbp = (m_bbp + 1) & PTR_MASK;
		break;
	}
}

// CRES*: all of the controller's logic
void etherbox_device::controller_reset()
{
	LOG("%s: controller reset\n", machine().describe_context());
	edlc_reset();
	cancel_send();
	m_sel = 0;
	m_xbp = m_bbp = 0;
	m_aux = 0;
	m_txstat = 0;
	m_coll = 0;
	m_rbba = false;
	m_tx_int = false;
	m_rx_pulse = false;
	m_rx_pulse_timer->adjust(attotime::never);
	// the receive buffers' status reads stale (spec p 10)
	m_buf[RCV_A][0] |= 0x80;
	m_buf[RCV_B][0] |= 0x80;
	update_bsy();
}

void etherbox_device::edlc_reset()
{
	m_rxcmd = 0;
	m_txcmd = 0;
	if(m_rx_target >= 0) {
		cancel_receive();
		m_rx_target = -1;
	}
}


// Transmit

void etherbox_device::start_transmit()
{
	// the packet runs from the pointer to the end of the buffer
	m_tx_len = BUF_SIZE - m_xbp;
	std::copy_n(&m_buf[XMT][m_xbp], m_tx_len, m_tx_frame);
	LOGFRAME("transmit %u bytes to %02x:%02x:%02x:%02x:%02x:%02x\n", m_tx_len,
			m_tx_frame[0], m_tx_frame[1], m_tx_frame[2], m_tx_frame[3], m_tx_frame[4], m_tx_frame[5]);

	if(m_aux & AUX_XEOFDIS) {
		// no end of frame: the EDLC underflows and sends no CRC, which
		// every receiver discards
		m_tx_underflow = true;
		send_complete_cb(0);
		return;
	}
	m_tx_underflow = false;
	send(m_tx_frame, m_tx_len);
}

void etherbox_device::send_complete_cb(int result)
{
	const bool underflow = m_tx_underflow;
	m_aux &= ~AUX_XBUFSW;
	if(underflow) {
		m_txstat = XS_UNDER;
		m_coll++;
		m_tx_int = m_txcmd & 0x01;
	} else {
		m_txstat = XS_READY;
		m_tx_int = m_txcmd & 0x08;
	}
	update_bsy();

	// The receiver hears the box's own broadcasts (spec p 5)
	if(!underflow && !m_edlc_in_reset && (m_rxcmd >> 6) && std::all_of(m_tx_frame, m_tx_frame + 6, [] (u8 b) { return b == 0xff; })) {
		const int buf = pick_rx_buffer();
		if(buf >= 0) {
			LOGFRAME("own broadcast to buffer %c\n", 'A' + buf - RCV_A);
			store_frame(buf, m_tx_frame, m_tx_len);
		}
	}
}


// Receive

int etherbox_device::pick_rx_buffer() const
{
	for(int buf = RCV_A; buf <= RCV_B; buf++)
		if(switch_set(buf) && buf != m_rx_target)
			return buf;
	return -1;
}

bool etherbox_device::address_match(const u8 *buf) const
{
	switch(m_rxcmd >> 6) {
	case 1: // promiscuous
		return true;
	case 2: // station and broadcast
		return !memcmp(buf, m_station, 6) || std::all_of(buf, buf + 6, [] (u8 b) { return b == 0xff; });
	case 3: // station, multicast and broadcast
		return !memcmp(buf, m_station, 6) || (buf[0] & 1);
	default:
		return false;
	}
}

int etherbox_device::recv_start_cb(u8 *buf, int len)
{
	if(m_edlc_in_reset || len < 6 || !address_match(buf))
		return 0;
	// good frames are of interest with "good frame" or "any frame"
	if(!(m_rxcmd & 0x30))
		return 0;
	const int target = pick_rx_buffer();
	if(target < 0) {
		LOGFRAME("receive %d bytes: no buffer\n", len);
		return 0;
	}

	m_rx_len = std::min<u32>(len, BUF_SIZE);
	std::copy_n(buf, m_rx_len, m_rx_frame);
	m_rx_target = target;
	return m_rx_len;
}

void etherbox_device::recv_complete_cb(int result)
{
	const int target = m_rx_target;
	m_rx_target = -1;
	if(target >= 0 && switch_set(target)) {
		LOGFRAME("receive %u bytes to buffer %c\n", m_rx_len, 'A' + target - RCV_A);
		store_frame(target, m_rx_frame, m_rx_len);
	}
}

// The EDLC writes the frame and its FCS from byte 2, then the controller
// puts the status and the end pointer in bytes 0-1 and hands the buffer
// back to the host (spec pp 4, 10, 17)
void etherbox_device::store_frame(int buf, const u8 *frame, u32 len)
{
	u8 wire[BUF_SIZE + 4];
	std::copy_n(frame, len, wire);
	if(len < MIN_FRAME) {
		std::fill(wire + len, wire + MIN_FRAME, 0);
		len = MIN_FRAME;
	}
	const u32 fcs = util::crc32_creator::simple(wire, len);
	put_u32le(wire + len, fcs);
	len += 4;

	u8 *const b = m_buf[buf];
	u16 end;
	if(len > MAX_DATA) {
		// the first 2046 bytes are kept and the end pointer reads 1
		std::copy_n(wire, MAX_DATA, b + 2);
		end = 1;
	} else {
		std::copy_n(wire, len, b + 2);
		end = (len + 2) & PTR_MASK;
	}
	b[0] = end >> 8;    // no errors: the host only hears good frames
	b[1] = end & 0xff;

	// Receive B Before A tells the order once both buffers hold a packet
	const int other = buf == RCV_A ? RCV_B : RCV_A;
	if(switch_set(other))
		m_rbba = buf == RCV_B;
	m_aux &= ~(buf == RCV_A ? AUX_RBASW : AUX_RBBSW);

	m_rx_pulse = true;
	update_bsy();
	m_rx_pulse_timer->adjust(attotime::from_usec(1));
}

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(APPLEPP_ETHERBOX, device_applepp_interface, etherbox_device, "applepp_etherbox", "3Com EtherBox")
