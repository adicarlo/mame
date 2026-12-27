// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Interphase SMD 2180 Multibus disk controller, for up to four SMD drives.
    Sun's "ip" in the Sun-1 boot PROMs, UniSoft UNIX and early SunOS.

    From the SMD 2180 User's Guide (rev 2.0, January 1981, "M") and the
    schematic, rev C (sheet numbers below).  An 8X300 runs the board from
    four 82S181 PROMs (sheet 2); they are not dumped, so this models what
    the host sees.

    The host sees four write-mostly I/O ports (M Fig. 1):

    0  write: command, bit 0 GO, bit 1 CLEAR INTERRUPT
       read:  status, bit 0 BUSY, bit 1 DONE (the interrupt), bits 4-7 the
              ready lines of drives 0-3
    1  IOPB address bits 19-16, and BUS (bit 5) for a 16-bit IOPB
    2  IOPB address bits 15-8
    3  IOPB address bits 7-0

    GO makes the board read an 18-byte I/O parameter block (IOPB) from
    memory, in the manual's byte numbering:

    0  command                  9  buffer address bits 7-0; fill byte
    1  status: 81 busy,        10  head
       80 done, 82 error       11  the board's I/O address
    2  error code              12  DMA burst length
    3  unit (one bit of 7-4),  13  link: bit 7 chains another IOPB, then
       cylinder bits 11-8          BUS, REL and address bits 19-16
    4  cylinder bits 7-0       14  next IOPB address bits 15-8
    5  sector                  15  next IOPB address bits 7-0
    6  sector count, 0 = 256   16  segment bits 15-8 (REL)
    7  BUS, REL, buffer        17  segment bits 7-0 (REL)
       address bits 19-16
    8  buffer address bits 15-8

    A Sun CPU puts the even byte of a word on D15-D8, the odd byte to the
    Multibus, so Sun's programs see each pair of ports and of IOPB bytes
    swapped (sundev/ipreg.h, "brain damage due to byte-swapping").

    Commands (M Fig. 4): 81 read, 82 write, 83 verify, 84 format a track,
    85 map a bad track to an alternate, 86 read the switches, 89 restore,
    8a seek, 8b zero sectors, 8f reset.  The board keeps no drive geometry:
    the format comes from the sector-size switches and strap M1, and a
    multi-sector transfer moves on to the next head (strap M3 in) or the
    next cylinder (M3 out) at the end of a track.

    Sun's settings (Sun-1 System Reference Manual 800-0345, section 2.8):
    I/O address 0x40 for the first board and 0x44 for the next (the Rev
    D/E monitor also probes 0x48 and 0x4c); M3 in; INT4 (switch S2-5);
    512-byte sectors, S1-8 on and S1-7 off for a Fujitsu, both on for a
    Lark; at least 64K of Multibus memory.  That gives 34 sectors a track
    on a Fujitsu M2312K or M2284.  UniSoft's kernel takes the interrupt at
    level 4; SunOS 0.4 GENERIC configures level 2.

    The drives are images in Sun memory order, the high byte of each word
    first, so an image is interchangeable with one on a Xylogics or SCSI
    controller; the label's geometry must match the image's.

    Inferred:
    - The ROM sets the 8-bit IOPB flag and the kernels the 16-bit one, with
      the same layout, so the board puts the bytes on the same lanes either
      way.
    - Commands take about 30 us to be seen (M p. SMD-3); a seek 3 ms plus
      30 us a cylinder, a sector 500 us (3600 rpm, 34 sectors).
    - Out-of-range heads give the invalid-track error, like cylinders; a
      sector size that doesn't match the switches gives no address mark.
    - Zero sectors (8b, undocumented) writes zeroes; map (85) changes
      nothing, since an image has no bad tracks.
    - Read switch returns the straps with error status unless all are out
      (M Fig. 10).
    - CLEAR INTERRUPT takes effect at once, not after 30 us.
    - The board decodes only eight I/O address bits (sheet 5); here it
      answers once, below 0x100.

    Not modelled: retries and their counts in the error byte, dual-port
    drives, unit groups above 3, the DMA burst length, and an interrupt at
    power-up.
*/

#include "emu.h"
#include "smd2180.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum status_mask : u8
{
	ST_BUSY = 0x01,
	ST_DONE = 0x02,
};

enum command : u8
{
	CMD_READ    = 0x81,
	CMD_WRITE   = 0x82,
	CMD_VERIFY  = 0x83,
	CMD_FORMAT  = 0x84,
	CMD_MAP     = 0x85,
	CMD_SWITCH  = 0x86,
	CMD_RESTORE = 0x89,
	CMD_SEEK    = 0x8a,
	CMD_ZERO    = 0x8b,
	CMD_RESET   = 0x8f,
};

enum iopb_status : u8
{
	IOPB_OK    = 0x80,
	IOPB_BUSY  = 0x81,
	IOPB_ERROR = 0x82,
};

// M appendix B
enum error : u8
{
	ERR_NONE     = 0x00,
	ERR_NOTREADY = 0x10, // disk not ready
	ERR_ADDRESS  = 0x11, // not exactly one unit select bit
	ERR_COMMAND  = 0x14, // invalid command code
	ERR_TRACK    = 0x15, // invalid track
	ERR_SECTOR   = 0x16, // invalid sector
	ERR_BUS      = 0x18, // bus timeout
	ERR_PROTECT  = 0x1a, // write protected
	ERR_NOMARK   = 0x1c, // no address mark in the header
	ERR_OVERRUN  = 0x20, // surface overrun
};

enum config_mask : u32
{
	CFG_BASE  = 0x0003,
	CFG_INT   = 0x00f0,
	CFG_SCTS0 = 0x0100, // switch S1-7
	CFG_SCTS1 = 0x0200, // switch S1-8
	CFG_M1    = 0x0400, // BASF 6172 format
	CFG_M2    = 0x0800, // dual port
	CFG_M3    = 0x1000, // next head at the end of a track
};

INPUT_PORTS_START(multibus_smd2180)
	PORT_START("CONFIG")
	PORT_CONFNAME(CFG_BASE, 0x00, "I/O address")
	PORT_CONFSETTING(0x00, "0x40 (ipc0)")
	PORT_CONFSETTING(0x01, "0x44 (ipc1)")
	PORT_CONFSETTING(0x02, "0x48 (ipc2)")
	PORT_CONFSETTING(0x03, "0x4c (ipc3)")
	PORT_CONFNAME(CFG_INT, 0x40, "Interrupt")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x10, "INT1")
	PORT_CONFSETTING(0x20, "INT2")
	PORT_CONFSETTING(0x30, "INT3")
	PORT_CONFSETTING(0x40, "INT4")
	PORT_CONFSETTING(0x50, "INT5")
	PORT_CONFSETTING(0x60, "INT6")
	PORT_CONFSETTING(0x70, "INT7")
	PORT_CONFSETTING(0x80, DEF_STR(None))
	PORT_CONFNAME(CFG_SCTS0 | CFG_SCTS1, CFG_SCTS1, "Sector size")
	PORT_CONFSETTING(0x000, "128")
	PORT_CONFSETTING(CFG_SCTS0, "256")
	PORT_CONFSETTING(CFG_SCTS1, "512")
	PORT_CONFSETTING(CFG_SCTS0 | CFG_SCTS1, "512 (CDC Lark)")
	PORT_CONFNAME(CFG_M1, 0x00, "Format (M1)")
	PORT_CONFSETTING(0x00, "SMD, 20160 bytes a track")
	PORT_CONFSETTING(CFG_M1, "BASF 6172, 13440 bytes a track")
	PORT_CONFNAME(CFG_M2, 0x00, "Dual port (M2)")
	PORT_CONFSETTING(0x00, DEF_STR(Off))
	PORT_CONFSETTING(CFG_M2, DEF_STR(On))
	PORT_CONFNAME(CFG_M3, CFG_M3, "At the end of a track (M3)")
	PORT_CONFSETTING(0x00, "Next cylinder")
	PORT_CONFSETTING(CFG_M3, "Next head")
INPUT_PORTS_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_SMD2180, multibus_smd2180_device, "multibus_smd2180", "Interphase SMD 2180 Disk Controller")

multibus_smd2180_device::multibus_smd2180_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_SMD2180, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_disk(*this, "disk%u", 0U)
	, m_config(*this, "CONFIG")
	, m_start_timer(nullptr)
	, m_complete_timer(nullptr)
	, m_installed(false)
	, m_level(8)
	, m_addr{}
	, m_status(0)
	, m_go(false)
	, m_iopb_addr(0)
	, m_iopb{}
	, m_cylinder{}
{
}

void multibus_smd2180_device::device_add_mconfig(machine_config &config)
{
	for (auto &disk : m_disk)
		HARDDISK(config, disk);
}

ioport_constructor multibus_smd2180_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_smd2180);
}

void multibus_smd2180_device::device_start()
{
	m_bus->space(AS_PROGRAM).specific(m_mem);

	m_start_timer = timer_alloc(FUNC(multibus_smd2180_device::start), this);
	m_complete_timer = timer_alloc(FUNC(multibus_smd2180_device::complete), this);

	save_item(NAME(m_level));
	save_item(NAME(m_addr));
	save_item(NAME(m_status));
	save_item(NAME(m_go));
	save_item(NAME(m_iopb_addr));
	save_item(NAME(m_iopb));
	save_item(NAME(m_cylinder));
}

void multibus_smd2180_device::device_reset()
{
	m_start_timer->adjust(attotime::never);
	m_complete_timer->adjust(attotime::never);
	m_go = false;

	// drop the request before the interrupt switch is read again
	m_status = 0;
	interrupt(false);

	u32 const config = m_config->read();
	m_level = BIT(config, 4, 4);
	if (!m_installed)
	{
		offs_t const base = 0x40 + 4 * BIT(config, 0, 2);
		m_bus->space(AS_IO).install_device(base, base | 3, *this, &multibus_smd2180_device::io_map);
		m_installed = true;
	}
}

void multibus_smd2180_device::io_map(address_map &map)
{
	map(0x0, 0x3).rw(FUNC(multibus_smd2180_device::reg_r), FUNC(multibus_smd2180_device::reg_w));
}

u8 multibus_smd2180_device::reg_r(offs_t offset)
{
	if (offset)
		return 0; // the address registers are write-only

	u8 data = m_status;
	for (unsigned unit = 0; unit < 4; unit++)
		if (m_disk[unit]->exists())
			data |= 0x10 << unit;

	return data;
}

void multibus_smd2180_device::reg_w(offs_t offset, u8 data)
{
	if (offset)
	{
		m_addr[offset - 1] = data;
		return;
	}

	LOG("command 0x%02x (%s)\n", data, machine().describe_context());
	if (BIT(data, 1) && (m_status & ST_DONE))
	{
		m_status &= ~ST_DONE;
		interrupt(false);
	}

	// GO while a command runs isn't defined; it's dropped here
	if (BIT(data, 0) && !(m_status & ST_BUSY) && !m_go)
	{
		m_go = true;
		m_start_timer->adjust(attotime::from_usec(30));
	}
}

void multibus_smd2180_device::interrupt(bool state)
{
	if (m_level < 8)
		int_w(m_level, state ? 0 : 1);
}

TIMER_CALLBACK_MEMBER(multibus_smd2180_device::start)
{
	m_go = false;
	m_iopb_addr = (u32(m_addr[0] & 0x0f) << 16) | (u32(m_addr[1]) << 8) | m_addr[2];
	m_status |= ST_BUSY;

	if (!fetch())
	{
		// nowhere to report it
		LOG("IOPB at 0x%05x unreachable\n", m_iopb_addr);
		m_complete_timer->adjust(attotime::from_usec(1000));
		return;
	}

	m_mem.write_byte(m_iopb_addr + 1, IOPB_BUSY);

	u32 usec = 30;
	m_iopb[2] = execute(usec);
	m_complete_timer->adjust(attotime::from_usec(usec));
}

TIMER_CALLBACK_MEMBER(multibus_smd2180_device::complete)
{
	// the error byte, or what read switch returns there: nonzero is an error
	u8 const error = m_iopb[2];
	if (m_status & ST_BUSY)
	{
		m_mem.write_byte(m_iopb_addr + 2, error);
		m_mem.write_byte(m_iopb_addr + 1, error ? IOPB_ERROR : IOPB_OK);

		// a chain goes on to the next IOPB without interrupting, until the
		// last one or an error
		if (BIT(m_iopb[13], 7) && !error)
		{
			u32 next = (u32(m_iopb[14]) << 8) | m_iopb[15];
			if (BIT(m_iopb[13], 4))
				next += ((u32(m_iopb[16]) << 8) | m_iopb[17]) << 4;
			else
				next |= u32(m_iopb[13] & 0x0f) << 16;
			m_iopb_addr = next & 0xfffff;
			if (fetch())
			{
				m_mem.write_byte(m_iopb_addr + 1, IOPB_BUSY);
				u32 usec = 30;
				m_iopb[2] = execute(usec);
				m_complete_timer->adjust(attotime::from_usec(usec));
				return;
			}
			LOG("linked IOPB at 0x%05x unreachable\n", m_iopb_addr);
		}
	}

	m_status = (m_status & ~ST_BUSY) | ST_DONE;
	interrupt(true);
}

bool multibus_smd2180_device::fetch()
{
	for (unsigned i = 0; i < std::size(m_iopb); i++)
	{
		auto const [data, flags] = m_mem.read_byte_flags((m_iopb_addr + i) & 0xfffff);
		if (flags & multibus_device::FLAG_UNMAPPED)
			return false;
		m_iopb[i] = data;
	}
	m_iopb_addr &= 0xfffff;

	LOG("IOPB 0x%05x: %02x unit %02x cyl %u head %u sect %u count %u buf 0x%05x\n",
			m_iopb_addr, m_iopb[0], m_iopb[3] >> 4, ((m_iopb[3] & 0x0f) << 8) | m_iopb[4],
			m_iopb[10], m_iopb[5], m_iopb[6], buffer_address());
	return true;
}

u32 multibus_smd2180_device::buffer_address() const
{
	u32 const a = (u32(m_iopb[8]) << 8) | m_iopb[9];
	if (BIT(m_iopb[7], 4))
		return (a + (((u32(m_iopb[16]) << 8) | m_iopb[17]) << 4)) & 0xfffff;
	else
		return (u32(m_iopb[7] & 0x0f) << 16) | a;
}

u16 multibus_smd2180_device::sector_bytes() const
{
	switch (BIT(m_config->read(), 8, 2))
	{
	case 0: return 128;
	case 1: return 256;
	default: return 512;
	}
}

u8 multibus_smd2180_device::execute(u32 &usec)
{
	u8 const command = m_iopb[0];

	if (command == CMD_RESET)
	{
		usec += 50;
		return ERR_NONE;
	}
	if (command == CMD_SWITCH)
	{
		u32 const config = m_config->read();
		return (BIT(config, 12) << 7) | (BIT(config, 11) << 6) | (BIT(config, 10) << 5) | BIT(config, 8, 2);
	}

	// exactly one unit, and it must be ready
	unsigned unit;
	switch (m_iopb[3] >> 4)
	{
	case 1: unit = 0; break;
	case 2: unit = 1; break;
	case 4: unit = 2; break;
	case 8: unit = 3; break;
	default: return ERR_ADDRESS;
	}
	if (!m_disk[unit]->exists())
		return ERR_NOTREADY;

	unsigned const cyl = ((m_iopb[3] & 0x0f) << 8) | m_iopb[4];
	switch (command)
	{
	case CMD_READ:
	case CMD_WRITE:
	case CMD_VERIFY:
	case CMD_ZERO:
		return transfer(unit, usec);

	case CMD_FORMAT:
		return format(unit, usec);

	case CMD_MAP:
		usec += 17000;
		return ERR_NONE;

	case CMD_RESTORE:
		return seek(unit, 0, usec);

	case CMD_SEEK:
		return seek(unit, cyl, usec);

	default:
		return ERR_COMMAND;
	}
}

u8 multibus_smd2180_device::seek(unsigned unit, unsigned cyl, u32 &usec)
{
	if (cyl >= m_disk[unit]->get_info().cylinders)
		return ERR_TRACK;

	if (cyl != m_cylinder[unit])
	{
		usec += 3000 + 30 * std::abs(int(cyl) - int(m_cylinder[unit]));
		m_cylinder[unit] = cyl;
	}
	return ERR_NONE;
}

u8 multibus_smd2180_device::transfer(unsigned unit, u32 &usec)
{
	harddisk_image_device &disk = *m_disk[unit];
	hard_disk_file::info const &info = disk.get_info();
	u8 const command = m_iopb[0];
	bool const write = command == CMD_WRITE || command == CMD_ZERO;

	unsigned cyl = ((m_iopb[3] & 0x0f) << 8) | m_iopb[4];
	unsigned head = m_iopb[10];
	unsigned sect = m_iopb[5];
	unsigned count = m_iopb[6] ? m_iopb[6] : 256;
	u32 a = buffer_address();
	u16 const bytes = sector_bytes();

	if (u8 const error = seek(unit, cyl, usec))
		return error;
	if (head >= info.heads)
		return ERR_TRACK;
	if (info.sectorbytes != bytes)
		return ERR_NOMARK;
	if (sect >= info.sectors)
		return ERR_SECTOR;

	std::vector<u8> buf(bytes, 0);
	for (;;)
	{
		u32 const lba = (cyl * info.heads + head) * info.sectors + sect;
		if (command == CMD_WRITE)
		{
			// a word's high byte is its even byte on a Sun
			for (unsigned i = 0; i < bytes; i++)
			{
				auto const [data, flags] = m_mem.read_byte_flags(((a + i) ^ 1) & 0xfffff);
				if (flags & multibus_device::FLAG_UNMAPPED)
					return ERR_BUS;
				buf[i] = data;
			}
		}
		// the drive is write protected if the image can't be written; a
		// read-only CHD with a diff file can be
		if (write && !disk.write(lba, buf.data()))
			return ERR_PROTECT;
		else
		{
			disk.read(lba, buf.data());
			if (command == CMD_READ)
				for (unsigned i = 0; i < bytes; i++)
					if (m_mem.write_byte_flags(((a + i) ^ 1) & 0xfffff, buf[i]) & multibus_device::FLAG_UNMAPPED)
						return ERR_BUS;
		}
		usec += 500;
		a += bytes;

		if (!--count)
			break;

		// implied seeks: on to the next head or the next cylinder
		if (++sect == info.sectors)
		{
			sect = 0;
			if (BIT(m_config->read(), 12))
			{
				if (++head == info.heads)
					return ERR_OVERRUN;
			}
			else
			{
				if (cyl + 1 == info.cylinders)
					return ERR_OVERRUN;
				seek(unit, cyl + 1, usec);
				cyl++;
			}
		}
	}

	return ERR_NONE;
}

u8 multibus_smd2180_device::format(unsigned unit, u32 &usec)
{
	harddisk_image_device &disk = *m_disk[unit];
	hard_disk_file::info const &info = disk.get_info();

	unsigned const cyl = ((m_iopb[3] & 0x0f) << 8) | m_iopb[4];
	unsigned const head = m_iopb[10];

	if (u8 const error = seek(unit, cyl, usec))
		return error;
	if (head >= info.heads)
		return ERR_TRACK;
	if (info.sectorbytes != sector_bytes())
		return ERR_NOMARK;
	// the fill byte is where the buffer address's low byte would be
	std::vector<u8> const buf(info.sectorbytes, m_iopb[9]);
	for (unsigned sect = 0; sect < info.sectors; sect++)
		if (!disk.write((cyl * info.heads + head) * info.sectors + sect, buf.data()))
			return ERR_PROTECT;
	usec += 2 * 16667;

	return ERR_NONE;
}
