// license:BSD-3-Clause
// copyright-holders:Carl, Miodrag Milanovic

#include "emu.h"
#include "dinetwork.h"

#include "osdepend.h"

#include <algorithm>


device_network_interface::device_network_interface(const machine_config &mconfig, device_t &device, u32 bandwidth, u32 mtu)
	: device_interface(device, "network")
	, m_poll_timer(nullptr)
	, m_send_timer(nullptr)
	, m_recv_timer(nullptr)
{
	// Convert Mbit/s (10 for 10BASE-T: 10,000,000 bit/s) to bytes per second
	m_bandwidth = bandwidth * (1'000'000 / 8);
	m_mtu = mtu;
	// 64-bit preamble and at least 9.6 us between frames, in byte times
	m_preamble = 8;
	m_frame_gap = 12;
	m_intf = -1;
	m_loopback_control = false;
	m_polling = false;
}

device_network_interface::~device_network_interface()
{
}

void device_network_interface::interface_post_start()
{
	m_poll_timer = device().machine().scheduler().timer_alloc(timer_expired_delegate(FUNC(device_network_interface::poll_device), this));
	m_send_timer = device().machine().scheduler().timer_alloc(timer_expired_delegate(FUNC(device_network_interface::send_complete), this));
	m_recv_timer = device().machine().scheduler().timer_alloc(timer_expired_delegate(FUNC(device_network_interface::recv_complete), this));

	m_send_buf = std::make_unique<u8 []>(SEND_BUF_SIZE);

	m_wire_free = attotime::zero;
	m_sent_last = false;

	device().save_item(NAME(m_loopback_control));
	device().save_item(NAME(m_wire_free));
	device().save_pointer(NAME(m_send_buf), SEND_BUF_SIZE);
	device().save_item(NAME(m_send_len));
	device().save_item(NAME(m_sent_last));
}

void device_network_interface::interface_post_load()
{
	if (!m_dev)
		m_poll_timer->reset();
	else if (m_recv_timer->enabled())
		stop_net_device();
	else if (m_poll_timer->remaining().is_never())
		start_net_device(); // saved without a network device
	// otherwise the poll timer carries on from where it was saved
}

int device_network_interface::send(u8 *buf, int len, int fcs)
{
	// TODO: enable this check when other devices implement delayed transmit
	//if (m_send_timer->enabled())
		//throw emu_fatalerror("%s(%s): attempted to transmit while transmit already in progress", device().shortname(), device().tag());

	int result = 0;

	// a frame still on the wire is finished before the next one starts
	if (m_send_len)
		deliver_send();

	// The frame starts once the wire is free: after the frame being sent or
	// received, if there is one, and the gap that follows it.
	attotime const now = device().machine().time();
	bool const wait = m_wire_free > now;
	attotime const duration = (wait ? (m_wire_free - now) : attotime::zero) + wire_time(m_preamble + len);
	m_wire_free = now + duration + wire_time(m_frame_gap);

	if (m_loopback_control)
	{
		// loop data back to receiver
		result = recv_start_cb(buf, len);

		if (result)
		{
			// stop receiving from the network until it completes
			if (m_dev)
				stop_net_device();

			// schedule receive complete callback
			m_recv_timer->adjust(duration, result);
		}
		m_sent_last = false;
	}
	else if (m_dev)
	{
		// Nothing arrives during the frame.  The poll due when a frame that
		// directly follows another one sent is to start stays, so that the
		// network gets its turn on the wire; recv_cb() puts this frame off if
		// it takes it.
		if (!full_duplex() && !m_recv_timer->enabled() && !(wait && m_sent_last))
		{
			stop_net_device();
			start_net_device(wire_delay());
		}
		m_sent_last = true;

		// The far end has the frame only once its last bit is on the wire, so
		// the host gets it when the transmit completes.  A device that sends
		// again before then gets its earlier frame delivered at once (above).
		const int data_len = len - fcs;
		if (data_len > 0 && u32(data_len) <= SEND_BUF_SIZE)
		{
			std::copy_n(buf, data_len, m_send_buf.get());
			m_send_len = data_len;
			result = len;
		}
		else if (m_dev->send(buf, data_len))
			result = len;
	}

	// schedule transmit complete callback
	m_send_timer->adjust(duration, result);

	return result;
}

TIMER_CALLBACK_MEMBER(device_network_interface::poll_device)
{
	m_polling = true;
	m_dev->start();
	m_dev->poll();
	m_polling = false;

	// the network had nothing to send, so the waiting frame has started
	if (!full_duplex() && !m_loopback_control && m_send_timer->enabled() && !m_recv_timer->enabled())
	{
		stop_net_device();
		start_net_device(wire_delay());
	}
}

attotime device_network_interface::wire_time(int bytes) const
{
	return attotime::from_ticks(bytes, m_bandwidth);
}

// Time until the network can send its next frame
attotime device_network_interface::wire_delay() const
{
	if (full_duplex())
		return wire_time(m_frame_gap);

	attotime const now = device().machine().time();
	return (m_wire_free > now) ? (m_wire_free - now) : attotime::zero;
}

void device_network_interface::start_net_device(attotime const &delay)
{
	// Set device polling time to transfer time for one MTU
	const attotime interval = attotime::from_hz(m_bandwidth / m_mtu);
	m_poll_timer->adjust(delay, 0, interval);
}

void device_network_interface::stop_net_device()
{
	m_poll_timer->reset();
	m_dev->stop();
}

int device_network_interface::deliver_send()
{
	int result = 0;
	if (m_dev)
		result = m_dev->send(m_send_buf.get(), m_send_len);
	m_send_len = 0;
	return result;
}

TIMER_CALLBACK_MEMBER(device_network_interface::send_complete)
{
	// send the data (excluding fcs)
	if (m_send_len && !deliver_send())
		param = 0;
	send_complete_cb(param);
}

// Cancel send without delivering a stale completion to a subsequently submitted packet
void device_network_interface::cancel_send()
{
	if (!m_send_timer->enabled())
		return;

	// a frame cut short on the wire reaches nobody
	m_send_timer->enable(false);
	m_send_len = 0;

	// the wire is free again, unless a frame is being received
	bool const receiving = m_recv_timer->enabled();
	m_wire_free = device().machine().time() + wire_time(m_frame_gap);
	if (receiving && !full_duplex())
		m_wire_free += m_recv_timer->remaining();
	if (m_dev && !receiving)
	{
		stop_net_device();
		start_net_device(wire_delay());
	}
}

// Cancel receive and resume polling
void device_network_interface::cancel_receive()
{
	m_recv_timer->enable(false);
	if (m_dev)
		start_net_device(wire_delay());
}

void device_network_interface::recv_cb(u8 *buf, int len)
{
	if (m_recv_timer->enabled())
		throw emu_fatalerror("%s(%s): attempted to receive while receive already in progress", device().shortname(), device().tag());

	// in loopback the device is off the network, and what arrives is lost
	if (m_loopback_control)
		return;

	// process the received data
	int const result = recv_start_cb(buf, len);
	attotime duration = wire_time(m_preamble + len);

	if (!m_polling)
	{
		// the device hears the frame it is sending
		if (m_send_timer->enabled())
			duration = m_send_timer->remaining();
	}
	else if (!full_duplex())
	{
		attotime const busy = duration + wire_time(m_frame_gap);
		if (m_send_timer->enabled())
		{
			// a frame was to be sent now: it goes after this one
			m_send_timer->adjust(m_send_timer->remaining() + busy, m_send_timer->param());
			m_wire_free += busy;
		}
		else
		{
			m_wire_free = device().machine().time() + busy;
		}
		m_sent_last = false;
	}

	if (result)
	{
		// stop receiving more data from the network
		if (m_dev)
			stop_net_device();

		// schedule receive complete callback
		m_recv_timer->adjust(duration, result);
	}
	else if (m_dev && m_polling)
	{
		// a frame the device doesn't take still occupies the wire
		stop_net_device();
		start_net_device(full_duplex() ? (duration + wire_time(m_frame_gap)) : wire_delay());
	}
}

TIMER_CALLBACK_MEMBER(device_network_interface::recv_complete)
{
	recv_complete_cb(param);

	// The device callback may have started another receive (e.g. the echo of
	// a queued external-loopback transmission). Keep polling stopped for it.
	if (m_dev && !m_recv_timer->enabled())
		start_net_device(wire_delay());
}

void device_network_interface::set_mac(const u8 *mac)
{
	std::copy_n(mac, std::size(m_mac), std::begin(m_mac));
}

void device_network_interface::set_interface(int id)
{
	if (m_dev)
		stop_net_device();

	m_dev = device().machine().osd().open_network_device(id, *this);
	if (m_dev)
	{
		start_net_device();
	}
	else
	{
		device().logerror("Network interface %d not found\n", id);
		id = -1;
	}
	m_intf = id;
}

void device_network_interface::set_loopback(bool loopback)
{
	// Polling goes on in loopback and recv_cb() drops the frames.  If it
	// stopped, the host would queue them and the device would get the lot at
	// once when loopback ends.
	m_loopback_control = loopback;
}

void device_network_interface::log_bytes(const u8 *buf, int len)
{
	static char const frame_fmt[] = "%02x %02x %02x %02x %02x %02x %02x %02x\n";

	for (int i = 0; i < len / 8; i++)
	{
		device().logerror(frame_fmt,
				buf[i * 8 + 0], buf[i * 8 + 1], buf[i * 8 + 2], buf[i * 8 + 3],
				buf[i * 8 + 4], buf[i * 8 + 5], buf[i * 8 + 6], buf[i * 8 + 7]);
	}

	if (int const tail = len % 8)
	{
		u8 tmp[8];
		std::copy_n(&buf[len - tail], tail, tmp);
		device().logerror(&frame_fmt[tail * 5],
				tmp[0], tmp[1], tmp[2], tmp[3],
				tmp[4], tmp[5], tmp[6], tmp[7]);
	}
}
