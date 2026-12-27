// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Sun 3 Mbit Ethernet board, 1982: the Sun-1's interface to the
    experimental Xerox Ethernet (SunOS 0.4/1.0 "en", the Sun-1 monitor's
    EFTP boot loader, the Stanford V kernel's ether3meg).

    Source: "SUN 3 Mbit Ethernet Board" data sheet and installation manual,
    VLSI Systems/Sun Microsystems 1982; page numbers below are its.  The bit
    numbers there are those of SunOS's if_enreg.h and the V kernel's
    ether3meg.h, with bit 15 the most significant.

    A 3 Mbit packet is an 8-bit destination and an 8-bit source address,
    then 16-bit words, then a 16-bit CRC (p6).  Four word registers in
    Multibus I/O space, on a 256-byte boundary set by switch S505 (p5, p10):

    +0  read   receiver data port: a look-ahead FIFO (p7)
        write  transmitter data port: a word count, then that many words,
               addresses included, CRC not; the board sends the packet when
               the last word is in (p7)
    +2  unused
    +4  read   status: 15 transmitter interrupt, 14 transmitter timeout,
               13 receiver interrupt (both before enable), 12 interrupt (p9)
        write  status, bits 15-8, all ones on reset: 15 INIT, 14 LOOPBACK,
               13 filter data bit (inverted), 12 transmitter interrupt
               enable (inverted), 11 receiver interrupt enable (inverted),
               10-8 interrupt level (inverted) (p9)
    +6  read   the host address switch S507 in bits 7-0; clears the
               transmitter interrupt (p9)
        write  receiver address filter: with INIT set, the filter data bit
               is stored for the address in bits 7-0 (p8)

    The receiver FIFO holds each accepted packet behind a control word:
    11-0 word count, 12 CRC error, 13 collision, 14 overflow, 15 QEMPTY,
    which is all that's read once the queue is empty, however often (p7).
    The data port is a look-ahead latch: the first word read after the
    queue was empty is stale and is thrown away, the next is the control
    word; between queued packets the look-ahead is transparent (p7).  The
    receiver interrupt follows the queue (p7).

    INIT disables the receiver and resets the buffer pointers; LOOPBACK
    connects the transmitter to the receiver and isolates the transceiver
    (p8).  The board also hears its own packets on the cable (p5).

    No host network carries 3 Mbit packets.  This uses ContrAlto's
    encapsulation, so it shares a network with ContrAlto and IFS: a frame of
    type 0xbeef to the broadcast address, from 00:00:aa:01:02 and the 8-bit
    host address, carrying a big-endian word count and then the packet's
    words without its CRC.

    Inferred:
    - The word count of a received packet includes its CRC word, which is
      stored as 0: the V kernel reads count - 1 words and then discards the
      CRC (ether3meg.c).
    - The interrupt flag (bit 12) is after the enables, unlike bits 13 and
      15, which the data sheet marks "before enable".
    - Only A2-A1 are decoded within the 256 bytes: SunOS uses offset 0xa0,
      the V kernel and the monitor offset 0 (if_enreg.h: "only decodes a few
      of the low-order address bits").
    - A packet that doesn't fit in the FIFO is lost, and the next one queued
      carries the overflow bit.
    - Reading the host address also clears the timeout bit.

    Not modelled: collisions and their backoff, which MAME's networks don't
    have, so the timeout bit never sets; the CRC check.
*/

#include "emu.h"
#include "sun3mb.h"

#include "multibyte.h"

#define LOG_REG   (1U << 1)
#define LOG_FRAME (1U << 2)

//#define VERBOSE (LOG_GENERAL | LOG_REG | LOG_FRAME)
#include "logmacro.h"

namespace {

enum rstatus_mask : u16
{
	RS_INTR    = 0x1000,
	RS_RINTR   = 0x2000,
	RS_TIMEOUT = 0x4000,
	RS_TINTR   = 0x8000,
};

enum wstatus_mask : u16
{
	WS_NOT_ILVL   = 0x0700,
	WS_NOT_RIE    = 0x0800,
	WS_NOT_TIE    = 0x1000,
	WS_NOT_FILTER = 0x2000,
	WS_LOOPBACK   = 0x4000,
	WS_INIT       = 0x8000,
};

enum control_mask : u16
{
	CW_COUNT     = 0x0fff,
	CW_CRC_ERROR = 0x1000,
	CW_COLLISION = 0x2000,
	CW_OVERFLOW  = 0x4000,
	CW_QEMPTY    = 0x8000,
};

constexpr unsigned FIFO_WORDS = 2048;   // 4K bytes (p5)
constexpr u16 ETHERTYPE = 0xbeef;

INPUT_PORTS_START(multibus_sun3mb)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x07, 0x01, "Base address (S505)")
	PORT_CONFSETTING(0x00, "0x000")
	PORT_CONFSETTING(0x01, "0x100")
	PORT_CONFSETTING(0x02, "0x200")
	PORT_CONFSETTING(0x03, "0x300")
	PORT_CONFSETTING(0x04, "0x400")
	PORT_CONFSETTING(0x05, "0x500")
	PORT_CONFSETTING(0x06, "0x600")
	PORT_CONFSETTING(0x07, "0x700")

	// the host address; on the real switch an ON is a 0 bit
	PORT_START("S507")
	PORT_DIPNAME(0x01, 0x01, "Host address bit 0") PORT_DIPLOCATION("S507:1")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x01, "1")
	PORT_DIPNAME(0x02, 0x00, "Host address bit 1") PORT_DIPLOCATION("S507:2")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x02, "1")
	PORT_DIPNAME(0x04, 0x00, "Host address bit 2") PORT_DIPLOCATION("S507:3")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x04, "1")
	PORT_DIPNAME(0x08, 0x00, "Host address bit 3") PORT_DIPLOCATION("S507:4")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x08, "1")
	PORT_DIPNAME(0x10, 0x00, "Host address bit 4") PORT_DIPLOCATION("S507:5")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x10, "1")
	PORT_DIPNAME(0x20, 0x00, "Host address bit 5") PORT_DIPLOCATION("S507:6")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x20, "1")
	PORT_DIPNAME(0x40, 0x00, "Host address bit 6") PORT_DIPLOCATION("S507:7")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x40, "1")
	PORT_DIPNAME(0x80, 0x00, "Host address bit 7") PORT_DIPLOCATION("S507:8")
	PORT_DIPSETTING(0x00, "0")
	PORT_DIPSETTING(0x80, "1")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_SUN3MB, multibus_sun3mb_device, "multibus_sun3mb", "Sun 3 Mbit Ethernet")

multibus_sun3mb_device::multibus_sun3mb_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_SUN3MB, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, device_network_interface(mconfig, *this, 3, sizeof(m_frame)) // Mbit/s
	, m_config(*this, "CONFIG")
	, m_switch(*this, "S507")
	, m_installed(false)
	, m_level(8)
{
	// one start bit, and no minimum gap between frames
	m_preamble = 0;
	m_frame_gap = 0;
}

ioport_constructor multibus_sun3mb_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_sun3mb);
}

void multibus_sun3mb_device::device_start()
{
	m_wstatus = 0xff00;
	m_tx_int = false;
	m_tx_timeout = false;
	std::fill(std::begin(m_filter), std::end(m_filter), 0);
	std::fill(std::begin(m_tx), std::end(m_tx), 0);
	m_tx_count = 0;
	m_tx_length = 0;
	m_tx_busy = false;
	m_rx_latch = CW_QEMPTY;
	m_rx_overflow = false;
	std::fill(std::begin(m_frame), std::end(m_frame), 0);

	save_item(NAME(m_level));
	save_item(NAME(m_wstatus));
	save_item(NAME(m_tx_int));
	save_item(NAME(m_tx_timeout));
	save_item(NAME(m_filter));
	save_item(NAME(m_tx));
	save_item(NAME(m_tx_count));
	save_item(NAME(m_tx_length));
	save_item(NAME(m_tx_busy));
	save_item(NAME(m_rx_latch));
	save_item(NAME(m_rx_overflow));
	// the FIFO contents are not saved
}

void multibus_sun3mb_device::device_reset()
{
	if (!m_installed)
	{
		offs_t const base = BIT(m_config->read(), 0, 3) << 8;
		m_bus->space(AS_IO).install_device(base, base | 0xff, *this, &multibus_sun3mb_device::io_map);
		m_installed = true;
	}

	// ContrAlto's MAC for the host address
	u8 const mac[6] = { 0x00, 0x00, 0xaa, 0x01, 0x02, u8(m_switch->read()) };
	set_mac(mac);

	cancel_send();
	m_tx_busy = false;
	m_tx_int = false;
	m_tx_timeout = false;
	status_w(0xff00);
}

void multibus_sun3mb_device::io_map(address_map &map)
{
	map(0x00, 0x01).mirror(0xf8).rw(FUNC(multibus_sun3mb_device::data_r), FUNC(multibus_sun3mb_device::data_w));
	map(0x02, 0x03).mirror(0xf8).noprw();
	map(0x04, 0x05).mirror(0xf8).rw(FUNC(multibus_sun3mb_device::status_r), FUNC(multibus_sun3mb_device::status_w));
	map(0x06, 0x07).mirror(0xf8).rw(FUNC(multibus_sun3mb_device::address_r), FUNC(multibus_sun3mb_device::address_w));
}

u16 multibus_sun3mb_device::data_r()
{
	u16 const data = m_rx_latch;
	if (!machine().side_effects_disabled())
	{
		// the look-ahead latch takes the next word, or QEMPTY once the
		// queue is empty
		if (!m_rx.empty())
		{
			m_rx_latch = m_rx.front();
			m_rx.pop_front();
		}
		else
			m_rx_latch = CW_QEMPTY;
		update_irq();
	}
	return data;
}

void multibus_sun3mb_device::data_w(u16 data)
{
	if (m_wstatus & WS_INIT)
		return;

	if (!m_tx_count)
	{
		// a word count; 0 sends nothing
		m_tx_count = data & CW_COUNT;
		m_tx_length = 0;
		LOGMASKED(LOG_REG, "transmit count %u (%s)\n", m_tx_count, machine().describe_context());
		return;
	}

	if (m_tx_length < std::size(m_tx))
		m_tx[m_tx_length++] = data;
	if (!--m_tx_count)
		transmit();
}

u16 multibus_sun3mb_device::status_r()
{
	bool const rx_int = !m_rx.empty();
	bool const intr =
			(rx_int && !(m_wstatus & WS_NOT_RIE)) ||
			(m_tx_int && !(m_wstatus & WS_NOT_TIE));

	return (m_tx_int ? RS_TINTR : 0)
			| (m_tx_timeout ? RS_TIMEOUT : 0)
			| (rx_int ? RS_RINTR : 0)
			| (intr ? RS_INTR : 0);
}

void multibus_sun3mb_device::status_w(u16 data)
{
	LOGMASKED(LOG_REG, "status 0x%04x (%s)\n", data, machine().describe_context());

	m_wstatus = data & 0xff00;
	if (m_wstatus & WS_INIT)
		init();

	update_irq();
}

u16 multibus_sun3mb_device::address_r()
{
	if (!machine().side_effects_disabled())
	{
		m_tx_int = false;
		m_tx_timeout = false;
		update_irq();
	}
	return m_switch->read();
}

void multibus_sun3mb_device::address_w(u16 data)
{
	if (m_wstatus & WS_INIT)
		m_filter[data & 0xff] = (m_wstatus & WS_NOT_FILTER) ? 0 : 1;
}

void multibus_sun3mb_device::init()
{
	m_rx.clear();
	m_rx_latch = CW_QEMPTY;
	m_rx_overflow = false;
	m_tx_count = 0;
	m_tx_length = 0;
}

void multibus_sun3mb_device::transmit()
{
	unsigned const length = m_tx_length;
	LOGMASKED(LOG_FRAME, "transmit %u words, 0x%04x\n", length, length ? m_tx[0] : 0);

	if (m_wstatus & WS_LOOPBACK)
	{
		// straight to the receiver, nothing on the cable
		receive(m_tx, length);
		m_tx_int = true;
		update_irq();
		return;
	}

	static u8 const broadcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	std::copy_n(broadcast, 6, &m_frame[0]);
	std::copy_n(get_mac().begin(), 6, &m_frame[6]);
	put_u16be(&m_frame[12], ETHERTYPE);
	put_u16be(&m_frame[14], length);
	for (unsigned i = 0; i < length; i++)
		put_u16be(&m_frame[16 + 2 * i], m_tx[i]);

	// pad to the 10 Mbit minimum, the count says how much is real
	unsigned const bytes = std::max(16 + 2 * length, 60U);
	std::fill(&m_frame[16 + 2 * length], &m_frame[bytes], 0);

	m_tx_busy = true;
	send(m_frame, bytes);
}

void multibus_sun3mb_device::send_complete_cb(int result)
{
	m_tx_busy = false;

	// the board hears itself on the cable
	if (m_tx_length)
		receive(m_tx, m_tx_length);

	m_tx_int = true;
	update_irq();
}

int multibus_sun3mb_device::recv_start_cb(u8 *buf, int len)
{
	if (len < 18 || get_u16be(&buf[12]) != ETHERTYPE)
		return 0;

	// not our own, should the host network echo it
	if (std::equal(&buf[6], &buf[12], get_mac().begin()))
		return 0;

	unsigned const words = get_u16be(&buf[14]);
	if (!words || (16 + 2 * words) > unsigned(len) || words > std::size(m_tx))
		return 0;

	u16 packet[2048];
	for (unsigned i = 0; i < words; i++)
		packet[i] = get_u16be(&buf[16 + 2 * i]);

	if (m_wstatus & WS_LOOPBACK)
		return 0;

	receive(packet, words);
	return len;
}

void multibus_sun3mb_device::recv_complete_cb(int result)
{
}

void multibus_sun3mb_device::receive(u16 const *words, unsigned count)
{
	if ((m_wstatus & WS_INIT) || !count)
		return;

	u8 const dest = words[0] >> 8;
	if (!m_filter[dest])
		return;

	// the control word, the packet and its CRC word
	if (m_rx.size() + count + 2 > FIFO_WORDS)
	{
		LOGMASKED(LOG_FRAME, "receive %u words: FIFO full\n", count);
		m_rx_overflow = true;
		return;
	}

	LOGMASKED(LOG_FRAME, "receive %u words, 0x%04x\n", count, words[0]);
	m_rx.push_back((m_rx_overflow ? CW_OVERFLOW : 0) | ((count + 1) & CW_COUNT));
	m_rx.insert(m_rx.end(), words, words + count);
	m_rx.push_back(0);
	m_rx_overflow = false;

	update_irq();
}

void multibus_sun3mb_device::update_irq()
{
	bool const state = status_r() & RS_INTR;
	u8 const level = 7 - BIT(m_wstatus, 8, 3);

	if (level != m_level && m_level < 8)
		int_w(m_level, 1);
	m_level = level;
	int_w(m_level, state ? 0 : 1);
}
