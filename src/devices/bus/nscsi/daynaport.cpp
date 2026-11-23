// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
    DaynaPORT SCSI/Link: a SCSI-to-Ethernet adapter for the Macintosh

    An external box on the SCSI bus, answering as a processor device.  The
    host moves whole Ethernet frames with vendor READ(6) and WRITE(6)
    commands; the box keeps received frames in about 6 KB of memory until
    the host polls for them.  Built around a National DP83902A (ST-NIC).

    The command set follows "DaynaPort SCSI/Link: SCSI Command Set" by Roger
    Burrows, revision 1.20 (2005), which was worked out from the SCSI/Link-T
    (DP0801) and SCSI/Link-3 (DP0802) with firmware 1.4a and 2.0f.  It
    covers 03 REQUEST SENSE, 08 READ, 09 RETRIEVE STATISTICS, 0A WRITE,
    0C SET INTERFACE MODE / SET MAC ADDRESS, 0E ENABLE and 12 INQUIRY.
    0D SET MULTICAST is from later notes on the same command set.

    This model behaves as firmware 2.0f: broadcasts are always received
    while the interface is enabled, and SET INTERFACE MODE is accepted but
    has no effect.  (1.4a receives broadcasts only after SET INTERFACE MODE
    04, which Dayna's Macintosh driver never sends.)

    TODO:
    - SET MULTICAST's payload layout (6-byte addresses) is inferred
*/

#include "emu.h"
#include "daynaport.h"

#include "hashing.h"
#include "multibyte.h"

#define LOG_RX      (1U << 1)
#define LOG_TX      (1U << 2)

//#define VERBOSE (LOG_GENERAL | LOG_RX | LOG_TX)
#include "logmacro.h"

#define LOGRX(...)  LOGMASKED(LOG_RX, __VA_ARGS__)
#define LOGTX(...)  LOGMASKED(LOG_TX, __VA_ARGS__)

DEFINE_DEVICE_TYPE(NSCSI_DAYNAPORT, nscsi_daynaport_device, "scsilink", "DaynaPORT SCSI/Link")

namespace {

// vendor commands; the rest are standard
enum : u8 {
	DC_READ             = 0x08,
	DC_RETRIEVE_STATS   = 0x09,
	DC_WRITE            = 0x0a,
	DC_SET_MODE         = 0x0c,
	DC_SET_MULTICAST    = 0x0d,
	DC_ENABLE           = 0x0e
};

// READ header flags
constexpr u32 RX_MORE = 0x00000010;
constexpr u32 RX_DROPPED = 0xffffffff;

constexpr u8 ASC_INVALID_FIELD_IN_PARAMETER_LIST = 0x26;

// READ pauses, from BlueSCSI's emulation (timed by jcs on a SCSI bus
// analyzer): after each frame header, and between chained frames.  The Mac
// driver reads the header and the frame with separate SCSI Manager calls,
// and without the first pause the frame's first byte is lost between them.
constexpr attotime READ_HEADER_PAUSE = attotime::from_usec(75);
constexpr attotime READ_FRAME_PAUSE = attotime::from_usec(300);

} // anonymous namespace

nscsi_daynaport_device::nscsi_daynaport_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: nscsi_full_device(mconfig, NSCSI_DAYNAPORT, tag, owner, clock)
	, device_network_interface(mconfig, *this, 10)
	, m_rx_head(0)
	, m_rx_count(0)
	, m_rx_pages(0)
	, m_dropped(false)
	, m_enabled(false)
	, m_mac_override(false)
{
}

void nscsi_daynaport_device::device_start()
{
	nscsi_full_device::device_start();

	// Dayna's OUI; the driver expects it (a different MAC can be set in the
	// network devices menu)
	static const u8 default_mac[6] = { 0x00, 0x80, 0x19, 0x00, 0x00, 0x01 };
	set_mac(default_mac);

	save_item(NAME(m_rx_buf));
	save_item(NAME(m_rx_len));
	save_item(NAME(m_rx_head));
	save_item(NAME(m_rx_count));
	save_item(NAME(m_rx_pages));
	save_item(NAME(m_dropped));
	save_item(NAME(m_enabled));
	save_item(NAME(m_mac_override));
	save_item(NAME(m_override_mac));
	save_item(NAME(m_mar));
	m_read_timer = timer_alloc(FUNC(nscsi_daynaport_device::read_next), this);

	save_item(NAME(m_read_start));
	save_item(NAME(m_read_size));
	save_item(NAME(m_read_end));
	save_item(NAME(m_read_header));
	save_item(NAME(m_out_command));
	save_item(NAME(m_out_format));
	save_item(NAME(m_out_size));
	save_item(NAME(m_out_header));
	save_item(NAME(m_out_buf));
}

void nscsi_daynaport_device::device_reset()
{
	nscsi_full_device::device_reset();

	std::fill(std::begin(m_mar), std::end(m_mar), 0);
	m_read_timer->adjust(attotime::never);
	m_read_start = m_read_size = m_read_end = 0;
	m_read_header = false;
	m_out_command = 0;
	m_out_format = 0;
	m_out_size = 0;
	m_out_header = false;
	set_enabled(false);
}

void nscsi_daynaport_device::flush_rx()
{
	m_rx_head = 0;
	m_rx_count = 0;
	m_rx_pages = 0;
	m_dropped = false;
}

// Enabling and disabling both empty the receive buffer.  Disabling also
// restores the built-in MAC address.
void nscsi_daynaport_device::set_enabled(bool enabled)
{
	LOG("interface %s\n", enabled ? "enabled" : "disabled");
	m_enabled = enabled;
	flush_rx();
	if (!enabled)
		m_mac_override = false;
}

bool nscsi_daynaport_device::accept(const u8 *dest)
{
	if (std::equal(dest, dest + 6, current_mac()))
		return true;

	static const u8 broadcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	if (std::equal(dest, dest + 6, broadcast))
		return true;

	if (dest[0] & 1)
	{
		u8 const bit = multicast_hash(dest);
		return BIT(m_mar[bit >> 3], bit & 7);
	}

	return false;
}

// the DP8390 family's multicast filter bit: six bits of the address's CRC
u8 nscsi_daynaport_device::multicast_hash(const u8 *address)
{
	return bitswap<6>(~util::crc32_creator::simple(address, 6), 0, 1, 2, 3, 4, 5);
}

// Returning the length holds off the next frame for this one's time on the
// wire, so a burst from the host arrives at 10 Mbit/s rather than at once.
int nscsi_daynaport_device::recv_start_cb(u8 *buf, int len)
{
	if (!m_enabled || len < 14 || !accept(buf))
		return len;

	if (len > RX_SLOT_SIZE || m_rx_pages + rx_pages(len) > RX_PAGES)
	{
		LOGRX("receive buffer full, frame of %d bytes dropped\n", len);
		m_dropped = true;
		return len;
	}

	unsigned const slot = (m_rx_head + m_rx_count) % RX_SLOTS;
	std::copy_n(buf, len, m_rx_buf[slot]);
	m_rx_len[slot] = len;
	m_rx_count++;
	m_rx_pages += rx_pages(len);
	LOGRX("received %d bytes, %d frames buffered\n", len, m_rx_count);
	return len;
}

// 08 00 00 LL LL XX: one frame per command when XX is 80.  With XX c0 more
// frames follow in the same transfer while LLLL still has room for a
// full-size one after them; Dayna's driver asks for exactly one full-size
// frame (LLLL 1524) and keeps only the last of several shorter frames packed
// into it (inferred from the driver and BlueSCSI's emulation, which chains on
// the same rule).  Each frame is preceded by its length (FCS included) and a
// flag word: 10 when another frame follows in this transfer, 0 for the
// last.  With nothing waiting the header alone goes out, length 0, or
// after an overflow length 4000 with flags FFFFFFFF until the host
// disables and re-enables the interface.
void nscsi_daynaport_device::command_read()
{
	unsigned const alloc = get_u16be(&m_scsi_cmdbuf[3]);
	u8 const mode = m_scsi_cmdbuf[5];
	bool const multiple = mode & 0x40;

	// the driver probes with a one-byte READ at startup and expects CHECK
	// CONDITION
	if (alloc < 6)
	{
		LOG("READ alloc %u, check condition\n", alloc);
		scsi_status_complete(SS_CHECK_CONDITION);
		sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		return;
	}

	unsigned pos = 0;
	while (m_rx_count)
	{
		unsigned const len = m_rx_len[m_rx_head];
		if (pos + 6 + len > std::min<unsigned>(alloc, sizeof(m_scsi_cmdbuf)))
			break;

		std::copy_n(m_rx_buf[m_rx_head], len, &m_scsi_cmdbuf[pos + 6]);
		m_rx_head = (m_rx_head + 1) % RX_SLOTS;
		m_rx_count--;
		m_rx_pages -= rx_pages(len);

		// in multiple-frame mode the flag says whether another frame follows
		// in this transfer
		bool more = m_rx_count != 0;
		if (more && multiple)
			more = pos + 6 + len + 6 + RX_SLOT_SIZE <= std::min<unsigned>(alloc, sizeof(m_scsi_cmdbuf));
		put_u16be(&m_scsi_cmdbuf[pos], len);
		put_u32be(&m_scsi_cmdbuf[pos + 2], more ? RX_MORE : 0);
		pos += 6 + len;

		if (!multiple || !more)
			break;
	}

	if (!pos)
	{
		put_u16be(&m_scsi_cmdbuf[0], m_dropped ? 0x4000 : 0);
		put_u32be(&m_scsi_cmdbuf[2], m_dropped ? RX_DROPPED : 0);
		pos = 6;
	}

	LOGRX("READ alloc %u mode %02x: %u bytes\n", alloc, mode, pos);
	m_read_end = pos;
	read_segment(0, 6, true);
}

// Queue one header or frame of the READ reply.  When its last byte has gone
// out, scsi_get_data() starts the pause before the next one, or the status
// follows if there is nothing more.
void nscsi_daynaport_device::read_segment(unsigned start, unsigned size, bool header)
{
	m_read_start = start;
	m_read_size = size;
	m_read_header = header;
	scsi_data_in(SBUF_RX, size);
}

TIMER_CALLBACK_MEMBER(nscsi_daynaport_device::read_next)
{
	unsigned const next = m_read_start + m_read_size;
	if (m_read_header)
		read_segment(next, get_u16be(&m_scsi_cmdbuf[m_read_start]), false);
	else
		read_segment(next, 6, true);
}

u8 nscsi_daynaport_device::scsi_get_data(int id, int pos)
{
	if (id != SBUF_RX)
		return nscsi_full_device::scsi_get_data(id, pos);

	u8 const data = m_scsi_cmdbuf[m_read_start + pos];
	if (pos == m_read_size - 1)
	{
		unsigned const next = m_read_start + m_read_size;
		if (next >= m_read_end)
			scsi_status_complete(SS_GOOD);
		else
			m_read_timer->adjust(m_read_header ? READ_HEADER_PAUSE : READ_FRAME_PAUSE);
	}
	return data;
}

// 0A 00 00 LL LL XX: with XX 00 the data is the bare frame, LLLL bytes.
// With XX 80 it is a chain of PP PP 00 00 headers, each followed by a
// frame of PPPP bytes, ended by a zero-length header (00 00 00 00); LLLL
// is the first frame's length.  Dayna's Macintosh driver chains frames
// this way: a write issued while one is still in its data phase (e.g. by
// a protocol's completion routine) skips selection and appends its header
// and frame, and the zero header follows the last one.
void nscsi_daynaport_device::command_write()
{
	unsigned const len = get_u16be(&m_scsi_cmdbuf[3]);
	u8 const format = m_scsi_cmdbuf[5];

	if ((format != 0x00 && format != 0x80) || !len || len > sizeof(m_out_buf) - 4)
	{
		LOG("WRITE length %u format %02x rejected\n", len, format);
		scsi_status_complete(SS_CHECK_CONDITION);
		sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		return;
	}

	m_out_command = DC_WRITE;
	m_out_format = format;
	if (format == 0x80)
	{
		write_segment(4, true);
	}
	else
	{
		m_out_size = len;
		scsi_data_out(SBUF_OUT, len);
		scsi_status_complete(SS_GOOD);
	}
}

void nscsi_daynaport_device::transmit(u8 *buf, unsigned len)
{
	if (m_enabled)
	{
		LOGTX("transmit %u bytes\n", len);
		send(buf, len);
	}
	else
	{
		LOGTX("WRITE while disabled, frame discarded\n");
	}
}

// format 80: read the next header (into m_out_buf[0..3]) or frame (from m_out_buf[4])
void nscsi_daynaport_device::write_segment(unsigned size, bool header)
{
	m_out_size = size;
	m_out_header = header;
	scsi_data_out(SBUF_OUT, size);
}

void nscsi_daynaport_device::scsi_put_data(int id, int pos, u8 data)
{
	if (id != SBUF_OUT)
		return nscsi_full_device::scsi_put_data(id, pos, data);

	bool const chained = m_out_command == DC_WRITE && m_out_format == 0x80;
	m_out_buf[(chained && !m_out_header) ? 4 + pos : pos] = data;
	if (pos != m_out_size - 1)
		return;
	if (chained)
		write_chain_next();
	else
		data_out_done();
}

void nscsi_daynaport_device::write_chain_next()
{
	if (m_out_header)
	{
		unsigned const len = get_u16be(&m_out_buf[0]);
		if (!len)
		{
			m_out_command = 0;
			scsi_status_complete(SS_GOOD);
		}
		else if (len > sizeof(m_out_buf) - 4)
		{
			LOG("WRITE chained frame length %u rejected\n", len);
			m_out_command = 0;
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, ASC_INVALID_FIELD_IN_PARAMETER_LIST);
		}
		else
		{
			write_segment(len, false);
		}
	}
	else
	{
		transmit(&m_out_buf[4], m_out_size);
		write_segment(4, true);
	}
}

void nscsi_daynaport_device::data_out_done()
{
	switch (m_out_command)
	{
	case DC_WRITE:
		transmit(m_out_buf, m_out_size);
		break;

	case DC_SET_MODE:
		std::copy_n(m_out_buf, 6, m_override_mac);
		m_mac_override = true;
		LOG("MAC address set to %02x:%02x:%02x:%02x:%02x:%02x\n",
				m_override_mac[0], m_override_mac[1], m_override_mac[2],
				m_override_mac[3], m_override_mac[4], m_override_mac[5]);
		break;

	case DC_SET_MULTICAST:
		// the driver sends its whole list each time; addresses are only ever
		// added to the hash filter, as the real unit does (BlueSCSI's notes)
		for (unsigned pos = 0; pos + 6 <= m_out_size; pos += 6)
		{
			u8 const bit = multicast_hash(&m_out_buf[pos]);
			m_mar[bit >> 3] |= 1 << (bit & 7);
			LOG("multicast %02x:%02x:%02x:%02x:%02x:%02x added, hash bit %u\n",
					m_out_buf[pos], m_out_buf[pos + 1], m_out_buf[pos + 2],
					m_out_buf[pos + 3], m_out_buf[pos + 4], m_out_buf[pos + 5], bit);
		}
		break;
	}
	m_out_command = 0;
}

void nscsi_daynaport_device::scsi_command()
{
	if (m_scsi_cmdbuf[0] != DC_READ)
		LOG("command %02x %02x %02x %02x %02x %02x\n", m_scsi_cmdbuf[0], m_scsi_cmdbuf[1], m_scsi_cmdbuf[2], m_scsi_cmdbuf[3], m_scsi_cmdbuf[4], m_scsi_cmdbuf[5]);

	switch (m_scsi_cmdbuf[0])
	{
	case SC_TEST_UNIT_READY:
		scsi_status_complete(SS_GOOD);
		break;

	case SC_REQUEST_SENSE:
		// always 9 bytes, whatever the allocation length
		scsi_data_in(SBUF_SENSE, 9);
		scsi_status_complete(SS_GOOD);
		break;

	case SC_INQUIRY:
	{
		int const lun = get_lun(m_scsi_cmdbuf[1] >> 5);
		int const alloc = m_scsi_cmdbuf[4];
		std::fill_n(m_scsi_cmdbuf, 37, 0);
		// as a firmware 2.0f SCSI/Link-3 answers (bitsavers DP0802_2.0_inq.png): SCSI-1 CCS
		// header, and an additional length of 1e that ends a byte short of the revision's
		// last character; a '0' follows the revision
		m_scsi_cmdbuf[0] = lun ? 0x7f : 0x03; // processor device
		m_scsi_cmdbuf[2] = 0x01;              // SCSI-1
		m_scsi_cmdbuf[4] = 0x1e;              // additional length
		std::copy_n("Dayna   SCSI/Link       2.0f0", 29, &m_scsi_cmdbuf[8]);
		scsi_data_in(SBUF_MAIN, std::min(37, alloc));
		scsi_status_complete(SS_GOOD);
		break;
	}

	case DC_READ:
		command_read();
		break;

	case DC_RETRIEVE_STATS:
	{
		// MAC address, then three counters that real units leave at zero
		unsigned const alloc = get_u16be(&m_scsi_cmdbuf[3]);
		std::fill_n(m_scsi_cmdbuf, 18, 0);
		std::copy_n(current_mac(), 6, m_scsi_cmdbuf);
		scsi_data_in(SBUF_MAIN, std::min(18U, alloc));
		scsi_status_complete(SS_GOOD);
		break;
	}

	case DC_WRITE:
		command_write();
		break;

	case DC_SET_MODE:
		if (m_scsi_cmdbuf[5] == 0x80)
		{
			// 04 asks for broadcasts, which 2.0f always receives; 08 is undocumented
			LOG("set interface mode %02x\n", m_scsi_cmdbuf[4]);
			scsi_status_complete(SS_GOOD);
		}
		else if (m_scsi_cmdbuf[5] == 0x40)
		{
			m_out_command = DC_SET_MODE;
			m_out_size = 6;
			scsi_data_out(SBUF_OUT, 6);
			scsi_status_complete(SS_GOOD);
		}
		else
		{
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		}
		break;

	case DC_SET_MULTICAST:
		// a zero length transfers nothing and is not an error, as for a
		// SCSI parameter list length of zero (inferred: no document covers it)
		if (m_scsi_cmdbuf[4])
		{
			m_out_command = DC_SET_MULTICAST;
			m_out_size = m_scsi_cmdbuf[4];
			scsi_data_out(SBUF_OUT, m_out_size);
		}
		scsi_status_complete(SS_GOOD);
		break;

	case DC_ENABLE:
		set_enabled(m_scsi_cmdbuf[5] & 0x80);
		scsi_status_complete(SS_GOOD);
		break;

	default:
		nscsi_full_device::scsi_command();
		break;
	}
}
