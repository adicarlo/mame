// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    3Com 3C400 Multibus Ethernet ("ME") controller, 1982.  Sun supplied it as
    the Ethernet board of the Sun-2/120 and 2/170 (SunOS "ec").

    Source: Model 3C400 Multibus Ethernet (ME) Controller Reference Manual,
    with the 7/21/82 addendum and chapter 4 as reissued 10/27/82; page numbers
    below are that manual's.

    The board is an 8 KB block of Multibus memory and masters nothing (4-1):

    +0000  MECSR   control and status, repeated through the region (4-9)
    +0002  MEBACK  retransmission backoff, write only, reads as MECSR (4-9)
    +0400  station address PROM, 6 bytes in each 8
    +0600  station address RAM, likewise
    +0800  transmit buffer, 2 KB
    +1000  receive buffer A, 2 KB
    +1800  receive buffer B, 2 KB

    Each buffer, and the address RAM, has a bit in MECSR which software sets to
    hand it to the controller.  The controller clears a buffer's bit when it is
    done with it; host references in between are ignored (4-3 to 4-5).  The
    first word of a buffer is a header: the offset of the first byte to send
    (the frame always ends at the end of the buffer), or the status of the frame
    received and the offset of the first free byte after it.

    The interrupt is a level: it stays up as long as an enabled condition
    holds (4-8).

    The byte-order switch (TRB) is off, as shipped, for a 68000: the high byte
    of a word is at the even address (5-3).  As on the Sun SCSI board, the words
    here carry the 68010's byte order, so the even byte is D15-D8.

    Taken from the SunOS 1.0 driver, where the manual is silent:
    - Writing 0 to an ownership bit leaves it alone: ecintr writes MECSR back
      without the bit of a buffer the controller still holds, and does not set
      it again.
    - The FCS is stored and counted in the received length: ecread subtracts 4
      bytes more than the two headers.

    Inferred:
    - Buffer A is taken first if the controller holds both.
    - A frame that finds no free buffer is lost; there is no status for it.
    - An ignored read is acknowledged and returns ffff.
    - RESET also clears JAM, the address RAM's bit and the interrupt enables
      (4-12 lists only the three buffer bits, 4-3 has the address RAM locked
      "until reset"), and Multibus INIT does the same.
    - Packet filter codes 9 to 15, which are not defined (4-8), act as 8.

    Not modelled: collisions, which MAME's networks don't have, so JAM never
    sets and MEBACK does nothing; the I/O space option; the manual's "except
    while transmitting" for the receiver (4-11), since a frame arriving then
    would have waited on a real cable.
*/

#include "emu.h"
#include "3c400.h"

#include "hashing.h"
#include "multibyte.h"

#define LOG_REG   (1U << 1)
#define LOG_FRAME (1U << 2)

//#define VERBOSE (LOG_GENERAL | LOG_REG | LOG_FRAME)
#include "logmacro.h"

namespace {

enum csr_mask : u16
{
	CSR_BBSW  = 0x8000, // receive buffer B belongs to the controller
	CSR_ABSW  = 0x4000, // receive buffer A belongs to the controller
	CSR_TBSW  = 0x2000, // transmit buffer belongs to the controller
	CSR_JAM   = 0x1000, // collision, cleared by writing 1
	CSR_AMSW  = 0x0800, // address RAM belongs to the controller
	CSR_RBBA  = 0x0400, // state of ABSW when the last frame in B arrived
	CSR_RESET = 0x0100, // reads as 0
	CSR_BINT  = 0x0080, // interrupt enables
	CSR_AINT  = 0x0040,
	CSR_TINT  = 0x0020,
	CSR_JINT  = 0x0010,
	CSR_PA    = 0x000f, // packets to accept

	CSR_OWN   = CSR_BBSW | CSR_ABSW | CSR_TBSW | CSR_AMSW,
	CSR_RW    = CSR_BINT | CSR_AINT | CSR_TINT | CSR_JINT | CSR_PA,
};

enum header_mask : u16
{
	HDR_FCS     = 0x8000, // frame check sequence error
	HDR_NOBROAD = 0x4000, // 0 if the destination is the broadcast address
	HDR_RANGE   = 0x2000, // runt or oversized frame
	HDR_NOMATCH = 0x1000, // 0 if the destination is the station address
	HDR_FRAME   = 0x0800, // alignment error
	HDR_OFFSET  = 0x07ff,
};

enum buffer : unsigned { TX = 0, RX_A = 1, RX_B = 2 };

constexpr u16 OWNER[3] = { CSR_TBSW, CSR_ABSW, CSR_BBSW };

INPUT_PORTS_START(multibus_3c400)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0xe0000 (ec0)")
	PORT_CONFSETTING(0x01, "0xe2000 (ec1)")
	PORT_CONFNAME(0x70, 0x30, "Interrupt")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x10, "INT1")
	PORT_CONFSETTING(0x20, "INT2")
	PORT_CONFSETTING(0x30, "INT3")
	PORT_CONFSETTING(0x40, "INT4")
	PORT_CONFSETTING(0x50, "INT5")
	PORT_CONFSETTING(0x60, "INT6")
	PORT_CONFSETTING(0x70, "INT7")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_3C400, multibus_3c400_device, "multibus_3c400", "3Com 3C400 Multibus Ethernet")

multibus_3c400_device::multibus_3c400_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_3C400, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, device_network_interface(mconfig, *this, 10'000'000 / 8)
	, m_config(*this, "CONFIG")
	, m_installed(false)
	, m_level(3)
{
}

ioport_constructor multibus_3c400_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_3c400);
}

void multibus_3c400_device::device_start()
{
	// 3Com's prefix, the rest made up; a network configuration can replace it
	static u8 const mac[6] = { 0x02, 0x60, 0x8c, 0x00, 0x04, 0x00 };
	set_mac(mac);

	m_csr = 0;
	std::fill(std::begin(m_arom), std::end(m_arom), 0xff);
	std::fill(std::begin(m_aram), std::end(m_aram), 0);
	for (auto &buf : m_buf)
		std::fill(std::begin(buf), std::end(buf), 0);
	std::fill(std::begin(m_frame), std::end(m_frame), 0);
	m_rx_buf = RX_A;
	m_rx_header = 0;

	save_item(NAME(m_level));
	save_item(NAME(m_csr));
	save_item(NAME(m_arom));
	save_item(NAME(m_aram));
	save_item(NAME(m_buf));
	save_item(NAME(m_rx_buf));
	save_item(NAME(m_rx_header));
}

void multibus_3c400_device::device_reset()
{
	int_w(m_level, 1);

	u32 const config = m_config->read();
	m_level = BIT(config, 4, 3);
	if (!m_installed)
	{
		offs_t const base = BIT(config, 0) ? 0xe2000 : 0xe0000;
		m_bus->space(AS_PROGRAM).install_device(base, base | 0x1fff, *this, &multibus_3c400_device::mbus_map);
		m_installed = true;
	}

	std::copy_n(get_mac().begin(), 6, m_arom);

	csr_w(0, CSR_RESET, 0xffff);
}

void multibus_3c400_device::mbus_map(address_map &map)
{
	map(0x0000, 0x03ff).lr16(NAME([this] () { return csr_r(); })).w(FUNC(multibus_3c400_device::csr_w));
	map(0x0400, 0x05ff).r(FUNC(multibus_3c400_device::arom_r)).nopw();
	map(0x0600, 0x07ff).rw(FUNC(multibus_3c400_device::aram_r), FUNC(multibus_3c400_device::aram_w));
	map(0x0800, 0x0fff).rw(FUNC(multibus_3c400_device::buf_r<TX>), FUNC(multibus_3c400_device::buf_w<TX>));
	map(0x1000, 0x17ff).rw(FUNC(multibus_3c400_device::buf_r<RX_A>), FUNC(multibus_3c400_device::buf_w<RX_A>));
	map(0x1800, 0x1fff).rw(FUNC(multibus_3c400_device::buf_r<RX_B>), FUNC(multibus_3c400_device::buf_w<RX_B>));
}

u16 multibus_3c400_device::csr_r()
{
	return m_csr;
}

void multibus_3c400_device::csr_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (BIT(offset, 0))
	{
		LOGMASKED(LOG_REG, "MEBACK 0x%04x (%s)\n", data, machine().describe_context());
		return;
	}

	LOGMASKED(LOG_REG, "MECSR 0x%04x & 0x%04x, was 0x%04x (%s)\n", data, mem_mask, m_csr, machine().describe_context());

	u16 const bits = data & mem_mask;
	if (bits & CSR_RESET)
	{
		cancel_send();
		if (m_csr & (CSR_ABSW | CSR_BBSW))
			cancel_receive();
		m_csr = 0;
	}

	u16 const old = m_csr;
	m_csr = (m_csr & ~(mem_mask & CSR_RW)) | (bits & CSR_RW);
	m_csr &= ~(bits & CSR_JAM);
	if (!(bits & CSR_RESET))
		m_csr |= bits & CSR_OWN;

	if (m_csr & ~old & CSR_TBSW)
		transmit();

	update_irq();
}

u16 multibus_3c400_device::arom_r(offs_t offset)
{
	return get_u16be(&m_arom[(offset & 3) << 1]);
}

u16 multibus_3c400_device::aram_r(offs_t offset)
{
	return (m_csr & CSR_AMSW) ? 0xffff : get_u16be(&m_aram[(offset & 3) << 1]);
}

void multibus_3c400_device::aram_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (m_csr & CSR_AMSW)
		return;

	u8 *const p = &m_aram[(offset & 3) << 1];
	put_u16be(p, (get_u16be(p) & ~mem_mask) | (data & mem_mask));
}

template <unsigned N> u16 multibus_3c400_device::buf_r(offs_t offset)
{
	return (m_csr & OWNER[N]) ? 0xffff : get_u16be(&m_buf[N][offset << 1]);
}

template <unsigned N> void multibus_3c400_device::buf_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (m_csr & OWNER[N])
		return;

	u8 *const p = &m_buf[N][offset << 1];
	put_u16be(p, (get_u16be(p) & ~mem_mask) | (data & mem_mask));
}

void multibus_3c400_device::transmit()
{
	unsigned const start = get_u16be(m_buf[TX]) & HDR_OFFSET;
	unsigned const length = sizeof(m_buf[TX]) - start;

	// the board adds the FCS; padding and the source address are up to software
	std::copy_n(&m_buf[TX][start], length, m_frame);
	put_u32le(&m_frame[length], util::crc32_creator::simple(m_frame, length));

	LOGMASKED(LOG_FRAME, "transmit %u bytes\n", length);
	if (VERBOSE & LOG_FRAME)
		log_bytes(m_frame, length);

	send(m_frame, length + 4, 4);
}

void multibus_3c400_device::send_complete_cb(int result)
{
	m_csr &= ~CSR_TBSW;
	update_irq();
}

int multibus_3c400_device::recv_start_cb(u8 *buf, int len)
{
	static u8 const broadcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

	if (!(m_csr & (CSR_ABSW | CSR_BBSW)) || len < 4)
		return 0;

	bool const broad = (len >= 6) && std::equal(std::begin(broadcast), std::end(broadcast), buf);
	bool const mine = (len >= 6) && (m_csr & CSR_AMSW) && std::equal(buf, buf + 6, m_aram);
	bool const multi = BIT(buf[0], 0);
	bool const range = (len < 64) || (len > 1518);
	bool const fcs = util::crc32_creator::simple(buf, len - 4).m_raw != get_u32le(&buf[len - 4]);

	// three groups of destinations, each with all, no errors, or range errors only
	unsigned const pa = std::min<unsigned>(m_csr & CSR_PA, 8);
	bool accept = false;
	switch (pa / 3)
	{
	case 0: accept = true; break;
	case 1: accept = mine || multi; break;
	case 2: accept = mine || broad; break;
	}
	if ((pa % 3) && fcs)
		accept = false;
	if ((pa % 3) == 1 && range)
		accept = false;
	if (!accept)
		return 0;

	m_rx_buf = (m_csr & CSR_ABSW) ? RX_A : RX_B;

	unsigned const stored = std::min<unsigned>(len, sizeof(m_buf[0]) - 2);
	std::copy_n(buf, stored, &m_buf[m_rx_buf][2]);
	m_rx_header = (fcs ? HDR_FCS : 0)
			| (broad ? 0 : HDR_NOBROAD)
			| (range ? HDR_RANGE : 0)
			| (mine ? 0 : HDR_NOMATCH)
			| ((stored + 2) & HDR_OFFSET);

	LOGMASKED(LOG_FRAME, "receive %d bytes into %c, header 0x%04x\n", len, (m_rx_buf == RX_A) ? 'A' : 'B', m_rx_header);
	if (VERBOSE & LOG_FRAME)
		log_bytes(buf, len);

	return len;
}

void multibus_3c400_device::recv_complete_cb(int result)
{
	put_u16be(m_buf[m_rx_buf], m_rx_header);
	m_csr &= ~OWNER[m_rx_buf];
	if (m_rx_buf == RX_B)
	{
		if (m_csr & CSR_ABSW)
			m_csr |= CSR_RBBA;
		else
			m_csr &= ~CSR_RBBA;
	}
	update_irq();
}

void multibus_3c400_device::update_irq()
{
	bool const state =
			((m_csr & CSR_JINT) && (m_csr & CSR_JAM)) ||
			((m_csr & CSR_TINT) && !(m_csr & CSR_TBSW)) ||
			((m_csr & CSR_AINT) && !(m_csr & CSR_ABSW)) ||
			((m_csr & CSR_BINT) && !(m_csr & CSR_BBSW));

	int_w(m_level, state ? 0 : 1);
}
