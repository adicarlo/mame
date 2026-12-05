// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Xylogics 753 VMEbus SMD-E disk controller, which Sun sold as the 7053
    for the Sun-3/1xx and 3/2xx (Sun's "xd").

    Follows the 753 User's Manual (166-753-001C1, Aug 1989, "M").  The
    board decodes a 16-byte A16 window and answers on the odd bytes (M
    p.19-24):

    +1, +3, +5, +7  IOPB address, least significant byte first; written:
                    the IOPB to add, read: the completed IOPB
    +9              address modifier of that IOPB (bits 5-0)
    +b  CSR  write: 3 reset, 2 add IOPB, 1 clear RIO, 0 clear register
                    semaphore (each acts when 1)
             read:  7 busy, 6 fatal error, 3 reset active, 2 add pending,
                    1 remove IOPB (a completed IOPB's address is in the
                    registers), 0 register semaphore
    +d  fatal error code

    Commands are 30-byte I/O parameter blocks (IOPBs) in host memory,
    fetched by DMA with the address modifier given, big-endian 16-bit
    words:

    0   ERRS, DONE, CHEN, SGM, command | completion code
    1   drive status | internal status
    2   subfunction | fixed media, unit
    3   interrupt level (bits 2-0) | vector
    4   sector count
    5   cylinder
    6   head | sector
    7   data address modifier | next IOPB address modifier
    8-9   data address
    10-11 next IOPB address
    12  checksum; 13-14 ECC pattern and offset

    The host adds an IOPB by writing its address and setting add IOPB;
    each completed IOPB is handed back by its address in the registers
    and the remove IOPB bit, which the host clears before the next can
    be handed back.  The interrupt level and vector are each IOPB's own,
    and acknowledging the interrupt releases it (M p.90).  Controller,
    drive and format parameters are set by the Write Parameters command
    and read back by Read Parameters; the drive parameters' geometry
    places a sector's image block at (cylinder * heads + head) * sectors
    + sector, so an image in Sun disk-label order is interchangeable with
    a SCSI disk's.

    Inferred:
    - Base 0xee80 and 0xee90 with vectors 0x44 and 0x45 (NetBSD sun3
      GENERIC; 0xee80 is the factory setting, M p.11).
    - Controller parameters returned: type 0x53 (as M p.39 and NetBSD;
      the manual's sample dumps show 0x54), EPROM part number 0x2173,
      release level and revision 0.
    - Drive, controller and format parameters survive a soft reset (NetBSD
      doesn't write them again after one) and start at zero.
    - An absent drive answers every command with code 0x42, drive not
      ready.
    - An image that refuses a write (read-only, no diff) gives code 0x90,
      write protected; one that fails a read, 0x40, hard ECC error.
    - One IOPB runs at a time, each after the previous one has been
      removed.
    - Timing: about 200 us a sector (a Super Eagle class drive, 80
      sectors a track at 3600 rpm), no seek or rotational delay; reset
      takes 1 ms.
    - The extended read and write commands (headers, defect maps,
      verify), scatter/gather, diagnostics and the IOPB checksum are not
      implemented: code 0x14, unimplemented command.
*/

#include "emu.h"
#include "xylogics7053.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum csr_mask : u8
{
	CSR_BUSY = 0x80,
	CSR_FERR = 0x40,
	CSR_RST  = 0x08,
	CSR_AIO  = 0x04,
	CSR_RIO  = 0x02,
};

enum command : u8
{
	CMD_NOP = 0x0,
	CMD_WR  = 0x1,
	CMD_RD  = 0x2,
	CMD_SK  = 0x3,
	CMD_RST = 0x4,
	CMD_WRP = 0x5,
	CMD_RDP = 0x6,
};

enum subfunction : u8
{
	SUB_CTL = 0x00,
	SUB_DRV = 0x80,
	SUB_FMT = 0x81,
	SUB_STX = 0xa0,
};

enum code : u8
{
	ERR_AOK  = 0x00,
	ERR_ICYL = 0x10,
	ERR_IHD  = 0x11,
	ERR_ISEC = 0x12,
	ERR_CZER = 0x13,
	ERR_UIMP = 0x14,
	ERR_HECC = 0x40,    // hard ECC error
	ERR_NRDY = 0x42,
	ERR_VBUS = 0x4b,
	ERR_WPER = 0x90,    // write protected

	FERR_IODM = 0xf1,   // IOPB DMA
	FERR_IOAL = 0xf2,   // IOPB alignment
};

// IOPB word 0, high byte
enum iopb0_mask : u16
{
	IOPB0_ERRS = 0x8000,
	IOPB0_DONE = 0x4000,
	IOPB0_CHEN = 0x2000,
	IOPB0_SGM  = 0x1000,
};

// controller parameter A
enum param_a_mask : u8
{
	PA_AUD = 0x80,
};

// drive status
enum drive_status_mask : u8
{
	DS_ONCL = 0x02,
	DS_DRDY = 0x01,
};

} // anonymous namespace

INPUT_PORTS_START(xylogics7053)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0xee80 (xdc0)")
	PORT_CONFSETTING(0x01, "0xee90 (xdc1)")
INPUT_PORTS_END

DEFINE_DEVICE_TYPE(VME_XYLOGICS7053, vme_xylogics7053_device, "vme_xylogics7053", "Xylogics 753/7053 SMD-E Disk Controller")

vme_xylogics7053_device::vme_xylogics7053_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_XYLOGICS7053, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_disk(*this, "xd%u", 0U)
	, m_config(*this, "CONFIG")
{
}

ioport_constructor vme_xylogics7053_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(xylogics7053);
}

void vme_xylogics7053_device::device_add_mconfig(machine_config &config)
{
	HARDDISK(config, m_disk[0]);
	HARDDISK(config, m_disk[1]);

	vme_iack().set(FUNC(vme_xylogics7053_device::iack_r));
	vme_berr().set([this] (int state) { if (!state) m_berr = true; });
}

void vme_xylogics7053_device::device_start()
{
	m_timer = timer_alloc(FUNC(vme_xylogics7053_device::run), this);
	m_accept_timer = timer_alloc(FUNC(vme_xylogics7053_device::accept), this);
	m_reset_timer = timer_alloc(FUNC(vme_xylogics7053_device::reset_done), this);

	std::fill(std::begin(m_addr_in), std::end(m_addr_in), 0);
	std::fill(std::begin(m_addr_out), std::end(m_addr_out), 0);
	std::fill(std::begin(m_queue_addr), std::end(m_queue_addr), 0);
	std::fill(std::begin(m_queue_am), std::end(m_queue_am), 0);
	std::fill(std::begin(m_cur), std::end(m_cur), 0);
	std::fill(std::begin(m_param), std::end(m_param), 0);
	std::fill(std::begin(m_format), std::end(m_format), 0);
	std::fill(std::begin(m_size), std::end(m_size), drive_size{ 0, 0, 0, 0 });
	m_am_in = m_am_out = 0;
	m_csr = m_ferr = 0;
	m_queue_head = m_queue_count = 0;
	m_running = m_done = false;
	m_iopb = 0;
	m_iopb_am = 0;
	m_code = 0;
	m_berr = false;
	m_irq_level = 0;
	m_vector = 0;

	save_item(NAME(m_addr_in));
	save_item(NAME(m_am_in));
	save_item(NAME(m_addr_out));
	save_item(NAME(m_am_out));
	save_item(NAME(m_csr));
	save_item(NAME(m_ferr));
	save_item(NAME(m_queue_addr));
	save_item(NAME(m_queue_am));
	save_item(NAME(m_queue_head));
	save_item(NAME(m_queue_count));
	save_item(NAME(m_running));
	save_item(NAME(m_done));
	save_item(NAME(m_iopb));
	save_item(NAME(m_iopb_am));
	save_item(NAME(m_cur));
	save_item(NAME(m_code));
	save_item(NAME(m_param));
	save_item(NAME(m_format));
	save_item(STRUCT_MEMBER(m_size, maxcyl));
	save_item(STRUCT_MEMBER(m_size, maxhead));
	save_item(STRUCT_MEMBER(m_size, maxsect));
	save_item(STRUCT_MEMBER(m_size, lastsect));
	save_item(NAME(m_berr));
	save_item(NAME(m_irq_level));
	save_item(NAME(m_vector));
}

void vme_xylogics7053_device::device_reset()
{
	offs_t const base = BIT(m_config->read(), 0) ? 0xee90 : 0xee80;

	// A16, supervisor and user
	for (vme::address_modifier am : { vme::AM_29, vme::AM_2d })
		vme_space(am).install_device(base, base | 0xf, *this, &vme_xylogics7053_device::reg_map);

	// bus INIT clears the parameters; a controller reset doesn't
	std::fill(std::begin(m_param), std::end(m_param), 0);
	std::fill(std::begin(m_format), std::end(m_format), 0);
	std::fill(std::begin(m_size), std::end(m_size), drive_size{ 0, 0, 0, 0 });

	soft_reset();
	m_reset_timer->adjust(attotime::never);
	m_csr = 0;
}

void vme_xylogics7053_device::reg_map(address_map &map)
{
	map(0x0, 0xf).rw(FUNC(vme_xylogics7053_device::reg_r), FUNC(vme_xylogics7053_device::reg_w));
}

u8 vme_xylogics7053_device::reg_r(offs_t offset)
{
	switch (offset)
	{
	case 0x1: case 0x3: case 0x5: case 0x7:
		return m_addr_out[offset >> 1];
	case 0x9:
		return m_am_out;
	case 0xb:
		return m_csr;
	case 0xd:
		return m_ferr;
	default:
		return 0;
	}
}

void vme_xylogics7053_device::reg_w(offs_t offset, u8 data)
{
	switch (offset)
	{
	case 0x1: case 0x3: case 0x5: case 0x7:
		m_addr_in[offset >> 1] = data;
		break;

	case 0x9:
		m_am_in = data & 0x3f;
		break;

	case 0xb:
		if (data & CSR_RST)
		{
			LOG("controller reset (%s)\n", machine().describe_context());
			soft_reset();
			break;
		}
		if ((data & CSR_RIO) && (m_csr & CSR_RIO))
		{
			m_csr &= ~CSR_RIO;
			m_done = false;
			start_next();
		}
		if (data & CSR_AIO)
		{
			u32 const addr = (u32(m_addr_in[3]) << 24) | (u32(m_addr_in[2]) << 16) | (u32(m_addr_in[1]) << 8) | m_addr_in[0];
			LOG("add IOPB %08x AM %02x (%s)\n", addr, m_am_in, machine().describe_context());
			if (queue_push(addr, m_am_in, false))
			{
				// the controller takes the address once this cycle has ended
				m_csr |= CSR_AIO;
				if (!(m_csr & CSR_RST))
					m_accept_timer->adjust(attotime::from_usec(20));
			}
		}
		break;
	}
}

void vme_xylogics7053_device::soft_reset()
{
	m_timer->adjust(attotime::never);
	m_accept_timer->adjust(attotime::never);
	m_queue_head = m_queue_count = 0;
	m_running = m_done = false;
	std::fill(std::begin(m_addr_out), std::end(m_addr_out), 0);
	m_am_out = 0;
	m_ferr = 0;
	set_irq(0);

	// reset is active for a while; IOPBs added meanwhile wait for its end
	m_csr = CSR_RST;
	m_reset_timer->adjust(attotime::from_msec(1));
}

TIMER_CALLBACK_MEMBER(vme_xylogics7053_device::reset_done)
{
	m_csr &= ~CSR_RST;
	if (m_queue_count)
		m_accept_timer->adjust(attotime::from_usec(20));
}

TIMER_CALLBACK_MEMBER(vme_xylogics7053_device::accept)
{
	m_csr &= ~CSR_AIO;
	start_next();
}

bool vme_xylogics7053_device::queue_push(u32 addr, u8 am, bool front)
{
	if (m_queue_count == std::size(m_queue_addr))
	{
		LOG("IOPB queue full, %08x dropped\n", addr);
		return false;
	}
	unsigned const mask = std::size(m_queue_addr) - 1;
	unsigned slot;
	if (front)
		slot = m_queue_head = (m_queue_head - 1) & mask;
	else
		slot = (m_queue_head + m_queue_count) & mask;
	m_queue_addr[slot] = addr;
	m_queue_am[slot] = am;
	m_queue_count++;
	return true;
}

// run the next IOPB, if the last has been removed and none is running
void vme_xylogics7053_device::start_next()
{
	if (m_running || m_done || (m_csr & (CSR_RST | CSR_FERR)))
		return;
	if (!m_queue_count || (m_csr & CSR_AIO))
	{
		if (!m_queue_count)
			m_csr &= ~CSR_BUSY;
		return;
	}

	m_iopb = m_queue_addr[m_queue_head];
	m_iopb_am = m_queue_am[m_queue_head];
	m_queue_head = (m_queue_head + 1) & (std::size(m_queue_addr) - 1);
	m_queue_count--;
	m_running = true;
	m_csr |= CSR_BUSY;
	m_timer->adjust(attotime::from_usec(10), 0);
}

void vme_xylogics7053_device::fatal(u8 code)
{
	LOG("fatal error %02x, IOPB %08x\n", code, m_iopb);
	m_running = false;
	m_ferr = code;
	m_csr = (m_csr & ~CSR_BUSY) | CSR_FERR;
}

template <vme::address_modifier AM>
bool vme_xylogics7053_device::dma_am(u32 a, u16 &data, bool write)
{
	m_berr = false;
	if (write)
		vme_write16<AM>(a >> 1, data, 0xffff);
	else
		data = vme_read16<AM>(a >> 1, 0xffff);
	return !m_berr;
}

bool vme_xylogics7053_device::dma(u8 am, u32 a, u16 &data, bool write)
{
	switch (am)
	{
	// A24
	case 0x39: return dma_am<vme::AM_39>(a & 0x00ffffff, data, write);
	case 0x3a: return dma_am<vme::AM_3a>(a & 0x00ffffff, data, write);
	case 0x3d: return dma_am<vme::AM_3d>(a & 0x00ffffff, data, write);
	case 0x3e: return dma_am<vme::AM_3e>(a & 0x00ffffff, data, write);
	// A32
	case 0x09: return dma_am<vme::AM_09>(a, data, write);
	case 0x0a: return dma_am<vme::AM_0a>(a, data, write);
	case 0x0d: return dma_am<vme::AM_0d>(a, data, write);
	case 0x0e: return dma_am<vme::AM_0e>(a, data, write);
	default:
		LOG("DMA with address modifier %02x not supported\n", am);
		return false;
	}
}

bool vme_xylogics7053_device::iopb_fetch()
{
	for (unsigned i = 0; i < std::size(m_cur); i++)
		if (!dma(m_iopb_am, m_iopb + i * 2, m_cur[i], false))
			return false;
	return true;
}

// write back the status words, and with all the rest of the IOPB (M p.47);
// word 0, holding DONE, last
bool vme_xylogics7053_device::iopb_store(bool all)
{
	for (unsigned i = all ? std::size(m_cur) - 1 : 1; i > 0; i--)
		if (!dma(m_iopb_am, m_iopb + i * 2, m_cur[i], true))
			return false;
	return dma(m_iopb_am, m_iopb, m_cur[0], true);
}

// param 0: fetch and run the IOPB at m_iopb; param 1: complete it
TIMER_CALLBACK_MEMBER(vme_xylogics7053_device::run)
{
	if (!param)
	{
		if (m_iopb & 1)
		{
			fatal(FERR_IOAL);
			return;
		}
		if (!iopb_fetch())
		{
			fatal(FERR_IODM);
			return;
		}

		u32 usec = 50;
		m_code = execute(usec);
		m_timer->adjust(attotime::from_usec(usec), 1);
		return;
	}

	unsigned const unit = m_cur[2] & 7;
	u8 const command = BIT(m_cur[0], 8, 4);
	bool const present = unit < 2 && m_disk[unit]->exists();
	bool const error = m_code != ERR_AOK;

	m_cur[0] = (m_cur[0] & 0x3f00) | IOPB0_DONE | (error ? IOPB0_ERRS : 0) | m_code;
	m_cur[1] = present ? u16(DS_ONCL | DS_DRDY) << 8 : 0;
	bool const all = (m_param[0] & PA_AUD) || error || command == CMD_RDP || command == CMD_SK;
	if (!iopb_store(all))
	{
		fatal(FERR_IODM);
		return;
	}
	LOG("IOPB %08x command %x/%02x unit %u code %02x\n", m_iopb, command, m_cur[2] >> 8, unit, m_code);

	// hand it back
	for (unsigned i = 0; i < 4; i++)
		m_addr_out[i] = u8(m_iopb >> (i * 8));
	m_am_out = m_iopb_am;
	m_csr |= CSR_RIO;
	m_running = false;
	m_done = true;

	u8 const level = m_cur[3] >> 8 & 7;
	if (level)
	{
		m_vector = u8(m_cur[3]);
		set_irq(level);
	}

	// a chained IOPB runs next, once this one has been removed
	if (!error && (m_cur[0] & IOPB0_CHEN))
		queue_push((u32(m_cur[10]) << 16) | m_cur[11], m_cur[7] & 0x3f, true);
}

u8 vme_xylogics7053_device::execute(u32 &usec)
{
	unsigned const unit = m_cur[2] & 7;
	bool const present = unit < 2 && m_disk[unit]->exists();
	u8 const command = BIT(m_cur[0], 8, 4);

	if (m_cur[0] & IOPB0_SGM)
	{
		LOG("scatter/gather not implemented\n");
		return ERR_UIMP;
	}

	switch (command)
	{
	case CMD_NOP:
		return ERR_AOK;

	case CMD_WR:
		return transfer(true, usec);

	case CMD_RD:
		return transfer(false, usec);

	case CMD_SK:
		if (!present)
			return ERR_NRDY;
		if (m_cur[5] > m_size[unit].maxcyl)
			return ERR_ICYL;
		return ERR_AOK;

	case CMD_RST:
		return present ? ERR_AOK : ERR_NRDY;

	case CMD_WRP:
		return parameters(true);

	case CMD_RDP:
		return parameters(false);

	default:
		LOG("unimplemented command %x/%02x\n", command, m_cur[2] >> 8);
		return ERR_UIMP;
	}
}

u8 vme_xylogics7053_device::parameters(bool write)
{
	unsigned const unit = m_cur[2] & 7;

	switch (m_cur[2] >> 8)
	{
	case SUB_CTL:
		// M p.34-39: parameters A, B, C and throttle; release level and
		// "delay"; controller type; EPROM part number; revision
		if (write)
		{
			m_param[0] = m_cur[4] >> 8;
			m_param[1] = u8(m_cur[4]);
			m_param[2] = m_cur[5] >> 8;
			m_param[3] = u8(m_cur[5]);
		}
		else
		{
			m_cur[4] = (u16(m_param[0]) << 8) | m_param[1];
			m_cur[5] = (u16(m_param[2]) << 8) | m_param[3];
			m_cur[6] = 0x0000;
			m_cur[7] = 0x5300 | (m_cur[7] & 0xff);
			m_cur[8] = 0x2173;
			m_cur[9] = 0x0000;
		}
		return ERR_AOK;

	case SUB_DRV:
		// M p.40-42: last head's max sector, head offset, max cylinder,
		// max head and max sector (all zero-based), sectors per track
		if (unit >= 2)
			return ERR_NRDY;
		if (write)
		{
			m_size[unit].lastsect = m_cur[4] >> 8;
			m_size[unit].maxcyl = m_cur[5];
			m_size[unit].maxhead = m_cur[6] >> 8;
			m_size[unit].maxsect = u8(m_cur[6]);
			LOG("unit %u: %u cylinders, %u heads, %u sectors\n", unit,
					m_size[unit].maxcyl + 1, m_size[unit].maxhead + 1, m_size[unit].maxsect + 1);
		}
		else
		{
			m_cur[4] = u16(m_size[unit].lastsect) << 8;
			m_cur[5] = m_size[unit].maxcyl;
			m_cur[6] = (u16(m_size[unit].maxhead) << 8) | m_size[unit].maxsect;
			m_cur[7] = (u16(m_size[unit].maxsect + 1) << 8) | (m_cur[7] & 0xff);
		}
		return ERR_AOK;

	case SUB_FMT:
		// M p.43-46: interleave, fields 1-4, bytes per sector, fields 6-7
		if (write)
		{
			m_format[0] = m_cur[3] & 0xf000;
			std::copy(&m_cur[4], &m_cur[7], &m_format[1]);
			m_format[4] = m_cur[8];
		}
		else
		{
			m_cur[3] = (m_cur[3] & 0x0fff) | m_format[0];
			std::copy(&m_format[1], &m_format[4], &m_cur[4]);
			m_cur[8] = m_format[4];
		}
		return ERR_AOK;

	case SUB_STX:
		// read drive status extended (M p.61): no drive-specific status
		if (write)
			break;
		if (unit >= 2 || !m_disk[unit]->exists())
			return ERR_NRDY;
		m_cur[4] = 0;
		m_cur[5] = 0;
		return ERR_AOK;
	}

	LOG("unimplemented parameter subfunction %02x\n", m_cur[2] >> 8);
	return ERR_UIMP;
}

u8 vme_xylogics7053_device::transfer(bool write, u32 &usec)
{
	unsigned const unit = m_cur[2] & 7;
	if (unit >= 2 || !m_disk[unit]->exists())
		return ERR_NRDY;
	drive_size const &size = m_size[unit];
	harddisk_image_device &disk = *m_disk[unit];
	hard_disk_file::info const &info = disk.get_info();
	u32 const blocks = info.cylinders * info.heads * info.sectors;

	u32 count = m_cur[4];
	unsigned cyl = m_cur[5];
	unsigned head = m_cur[6] >> 8;
	unsigned sect = u8(m_cur[6]);
	u8 const am = m_cur[7] >> 8 & 0x3f;
	u32 a = (u32(m_cur[8]) << 16) | m_cur[9];

	if (!count)
		return ERR_CZER;

	u8 code = ERR_AOK;
	u8 buf[512];
	while (count)
	{
		if (cyl > size.maxcyl)
		{
			code = ERR_ICYL;
			break;
		}
		if (head > size.maxhead)
		{
			code = ERR_IHD;
			break;
		}
		if (sect > size.maxsect)
		{
			code = ERR_ISEC;
			break;
		}
		u32 const lba = (cyl * (size.maxhead + 1) + head) * (size.maxsect + 1) + sect;
		if (lba >= blocks || info.sectorbytes != 512)
		{
			code = ERR_ICYL;
			break;
		}

		if (write)
		{
			for (unsigned i = 0; i < 512; i += 2)
			{
				u16 data;
				if (!dma(am, a + i, data, false))
				{
					code = ERR_VBUS;
					break;
				}
				buf[i] = data >> 8;
				buf[i + 1] = u8(data);
			}
			if (code != ERR_AOK)
				break;
			if (!disk.write(lba, buf))
			{
				code = ERR_WPER;
				break;
			}
		}
		else
		{
			if (!disk.read(lba, buf))
			{
				code = ERR_HECC;
				break;
			}
			for (unsigned i = 0; i < 512; i += 2)
			{
				u16 data = (u16(buf[i]) << 8) | buf[i + 1];
				if (!dma(am, a + i, data, true))
				{
					code = ERR_VBUS;
					break;
				}
			}
			if (code != ERR_AOK)
				break;
		}

		a += 512;
		count--;
		usec += 200;
		if (++sect > size.maxsect)
		{
			sect = 0;
			if (++head > size.maxhead)
			{
				head = 0;
				cyl++;
			}
		}
	}
	if (code != ERR_AOK)
		LOG("%s error %02x at %u/%u/%u, address %08x\n", write ? "write" : "read", code, cyl, head, sect, a);

	// what the write-back gives on an error or with AUD: where the
	// transfer stopped (M p.47)
	m_cur[4] = count;
	m_cur[5] = cyl;
	m_cur[6] = (head << 8) | sect;
	m_cur[8] = a >> 16;
	m_cur[9] = u16(a);
	return code;
}

void vme_xylogics7053_device::set_irq(u8 level)
{
	if (level == m_irq_level)
		return;
	for (u8 l : { m_irq_level, level })
	{
		int const state = l == level ? 0 : 1;
		switch (l)
		{
		case 1: vme_irq_w<1>(state); break;
		case 2: vme_irq_w<2>(state); break;
		case 3: vme_irq_w<3>(state); break;
		case 4: vme_irq_w<4>(state); break;
		case 5: vme_irq_w<5>(state); break;
		case 6: vme_irq_w<6>(state); break;
		case 7: vme_irq_w<7>(state); break;
		}
	}
	m_irq_level = level;
}

// acknowledging the interrupt releases it (M p.90)
u8 vme_xylogics7053_device::iack_r()
{
	if (!machine().side_effects_disabled())
		set_irq(0);
	return m_vector;
}
