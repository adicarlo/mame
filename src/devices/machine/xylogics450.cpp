// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Xylogics 450 SMD disk controller: the registers, command processing and
    drives, shared by the Multibus 450 (bus/multibus/xylogics450.cpp) and the
    451 on Sun's VME-Multibus adapter (bus/vme/xylogics451.cpp).  The 451 is a
    later 450 with the same command set; this follows the 450 User's Manual
    (166-017-001E, May 1985, "M").

    Six byte registers, numbered as the manual does (M p.8):

    0  IOPB relocation low
    1  IOPB relocation high
    2  IOPB address low
    3  IOPB address high
    4  CSR: 7 go/busy, 6 error, 5 double error, 4 interrupt pending,
       3 24-bit addressing, 2 attention request, 1 attention ack,
       0 drive ready (M p.9-11)
    5  read: controller reset; write: update IOPB (M p.11-12)

    A jumper picks how a relocation word and an address word make a memory
    address (M p.6-7): relocation * 16 + address, 20 bits, or relocation *
    65536 + address, of which the board drives 24 bits.

    Commands are 24-byte I/O parameter blocks (IOPBs) the controller
    fetches from memory by DMA, 16 bits at a time, runs, and updates in
    place; they may be chained.  As 16-bit words, the even byte low, an IOPB
    is:

    0  interrupt mode | command (AUD, RELO, CHEN, IEN, command)
    1  completion code | status (ERRS, controller type, DONE)
    2  drive (type 7-6, unit 1-0) | throttle (byte mode, interleave)
    3  sector | head
    4  cylinder
    5  sector count; drive status after Read Drive Status
    6  data address bits 15-0
    7  data relocation
    8  subfunction | head offset
    9  next IOPB address bits 15-0 (same relocation)
    10-11 ECC pattern and address

    The drives are images in Sun disk-label order: the label's geometry
    reaches the controller through Set Drive Size, and a sector's image
    block is (cylinder * heads + head) * sectors + sector under it.

    Inferred:
    - Disk data is stored high byte of each word first, which is memory
      order on a Sun (its CPUs put the even byte on D15-D8), so an image is
      interchangeable with a SCSI disk's.  The controller writes a word's
      low byte first, so a real SMD pack probably holds the bytes of each
      word swapped (451 schematic 300-160-400 rev G, sheet 6); only an
      image read off a real pack would show the difference.
    - A transfer that carries out of the 16-bit address word carries into
      the relocation word, and auto-update writes both back.
    - Timing: an Eagle-class drive, 3961 rpm and 46 sectors a track, about
      330 us a sector, no seek or rotational delay.
    - Read Header/Data/ECC, the format commands and the maintenance
      commands are not implemented and return code 0x15 (NetBSD's
      "unimplemented command"; reserved in M p.18).
    - Every drive type matches the format: no header-not-found errors.

    Sun connects at most two drives to a controller (813-2002-09 ch. 1), so
    only units 0 and 1 can be fitted here; the board has four.
*/

#include "emu.h"
#include "xylogics450.h"

#define VERBOSE 0
#include "logmacro.h"

namespace {

enum csr_mask : u8
{
	CSR_GBSY = 0x80,
	CSR_ERR  = 0x40,
	CSR_DERR = 0x20,
	CSR_IPND = 0x10,
	CSR_ADRM = 0x08,
	CSR_AREQ = 0x04,
	CSR_AACK = 0x02,
	CSR_DRDY = 0x01,
};

enum command : u8
{
	CMD_NOP  = 0x0,
	CMD_WR   = 0x1,
	CMD_RD   = 0x2,
	CMD_SK   = 0x5,
	CMD_RST  = 0x6,
	CMD_RDS  = 0x9,
	CMD_SDS  = 0xb,
	CMD_ST   = 0xc,
};

enum code : u8
{
	ERR_AOK  = 0x00,
	ERR_ICYL = 0x07,
	ERR_ISEC = 0x0a,
	ERR_SACK = 0x0e,
	ERR_UIMP = 0x15,
	ERR_DNRY = 0x16,
	ERR_SZER = 0x17,
	ERR_IHED = 0x20,
};

// IOPB word 0, low byte
enum comm_mask : u16
{
	COMM_AUD  = 0x0080,
	COMM_RELO = 0x0040,
	COMM_CHEN = 0x0020,
	COMM_IEN  = 0x0010,
};

// IOPB word 1, low byte
enum stat1_mask : u16
{
	STAT1_ERRS = 0x0080,
	STAT1_CTYP = 0x0004,    // controller type 1: 450
	STAT1_DONE = 0x0001,
};

// the power-up drive sizes, counts minus 1 (M p.59)
xylogics450_device_base::drive_size const default_size[4] =
{
	{ 18,  31,  822 },      // CDC 9766
	{  4,  31,  822 },      // CDC 9762
	{ 19,  45,  841 },      // Fujitsu 2351 Eagle
	{ 254, 127, 2046 },
};

} // anonymous namespace

xylogics450_device_base::xylogics450_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, type, tag, owner, clock)
	, m_addr24(true)
	, m_disk(*this, "xy%u", 0U)
	, m_timer(nullptr)
	, m_reloc(0)
	, m_addr(0)
	, m_csr(0)
	, m_iopb_reloc(0)
	, m_iopb(0)
	, m_code(0)
	, m_irq(false)
{
}

void xylogics450_device_base::device_add_mconfig(machine_config &config)
{
	HARDDISK(config, m_disk[0]);
	HARDDISK(config, m_disk[1]);
}

void xylogics450_device_base::device_start()
{
	m_timer = timer_alloc(FUNC(xylogics450_device_base::iopb_run), this);

	std::fill(std::begin(m_cur), std::end(m_cur), 0);
	std::copy(std::begin(default_size), std::end(default_size), std::begin(m_size));

	save_item(NAME(m_addr24));
	save_item(NAME(m_reloc));
	save_item(NAME(m_addr));
	save_item(NAME(m_csr));
	save_item(NAME(m_iopb_reloc));
	save_item(NAME(m_iopb));
	save_item(NAME(m_cur));
	save_item(NAME(m_code));
	save_item(STRUCT_MEMBER(m_size, maxhead));
	save_item(STRUCT_MEMBER(m_size, maxsect));
	save_item(STRUCT_MEMBER(m_size, maxcyl));
	save_item(NAME(m_irq));
}

void xylogics450_device_base::device_reset()
{
	// bus INIT restores the drive sizes; a controller reset doesn't (M p.58)
	std::copy(std::begin(default_size), std::end(default_size), std::begin(m_size));
	controller_reset();
}

u32 xylogics450_device_base::physical(u16 reloc, u16 addr) const
{
	if (m_addr24)
		return ((u32(reloc) << 16) | addr) & 0x00ffffff;
	else
		return ((u32(reloc) << 4) + addr) & 0x000fffff;
}

u8 xylogics450_device_base::reg_r(offs_t offset)
{
	switch (offset)
	{
	case 0: return u8(m_reloc);
	case 1: return m_reloc >> 8;
	case 2: return u8(m_addr);
	case 3: return m_addr >> 8;
	case 4: return csr_r();
	case 5: return rsetup_r();
	default: return 0xff;
	}
}

void xylogics450_device_base::reg_w(offs_t offset, u8 data)
{
	switch (offset)
	{
	case 0: m_reloc = (m_reloc & 0xff00) | data; break;
	case 1: m_reloc = (m_reloc & 0x00ff) | (u16(data) << 8); break;
	case 2: m_addr = (m_addr & 0xff00) | data; break;
	case 3: m_addr = (m_addr & 0x00ff) | (u16(data) << 8); break;
	case 4: csr_w(data); break;
	case 5: LOG("update IOPB (ignored)\n"); break;
	}
}

void xylogics450_device_base::controller_reset()
{
	m_timer->adjust(attotime::never);
	m_csr = 0;
	update_irq();
}

u8 xylogics450_device_base::rsetup_r()
{
	if (!machine().side_effects_disabled())
	{
		LOG("controller reset (%s)\n", machine().describe_context());
		controller_reset();
	}
	return 0;
}

u8 xylogics450_device_base::csr_r()
{
	bool const ready = m_disk[0]->exists() || m_disk[1]->exists();
	return m_csr | (m_addr24 ? CSR_ADRM : 0) | (ready ? CSR_DRDY : 0);
}

void xylogics450_device_base::csr_w(u8 data)
{
	if (data & CSR_IPND)
		m_csr &= ~CSR_IPND;

	if (m_csr & CSR_GBSY)
	{
		// only the attention request and interrupt bits may be written
		// while busy (M p.9)
		if (data & CSR_AREQ)
			m_csr |= CSR_AREQ;
		else if (m_csr & CSR_AREQ)
		{
			// the host has finished with the chain: carry on
			m_csr &= ~(CSR_AREQ | CSR_AACK);
			if (!m_timer->enabled())
				m_timer->adjust(attotime::from_usec(10), 0);
		}
	}
	else
	{
		if (data & CSR_ERR)
			m_csr &= ~(CSR_ERR | CSR_DERR);
		m_csr = (m_csr & ~CSR_AREQ) | (data & CSR_AREQ);

		if (data & CSR_GBSY)
		{
			m_iopb_reloc = m_reloc;
			m_iopb = m_addr;
			LOG("go, IOPB %06x (%s)\n", physical(m_iopb_reloc, m_iopb), machine().describe_context());
			m_csr |= CSR_GBSY;

			// the controller fetches the IOPB once it has the bus, after
			// this cycle has ended
			m_timer->adjust(attotime::from_usec(10), 0);
		}
	}
	update_irq();
}

bool xylogics450_device_base::iopb_fetch()
{
	u32 const a = physical(m_iopb_reloc, m_iopb);
	for (unsigned i = 0; i < std::size(m_cur); i++)
		if (!dma_read(a + i * 2, m_cur[i]))
			return false;
	return true;
}

// write back the status word, and with AUD the drive address, count and
// data address (M p.12)
bool xylogics450_device_base::iopb_store(bool all)
{
	u32 const a = physical(m_iopb_reloc, m_iopb);
	if (all)
		for (unsigned i = 3; i <= 7; i++)
			if (!dma_write(a + i * 2, m_cur[i]))
				return false;
	return dma_write(a + 2, m_cur[1]);
}

// param 0: fetch and run the IOPB at m_iopb; param 1: complete it
TIMER_CALLBACK_MEMBER(xylogics450_device_base::iopb_run)
{
	if (!param)
	{
		if (!iopb_fetch())
		{
			LOG("IOPB fetch bus error at %06x\n", physical(m_iopb_reloc, m_iopb));
			m_csr = (m_csr & ~CSR_GBSY) | CSR_ERR | CSR_DERR | CSR_IPND;
			update_irq();
			return;
		}

		u32 usec = 50;
		m_code = execute(usec);
		m_timer->adjust(attotime::from_usec(usec), 1);
		return;
	}

	bool const error = m_code != ERR_AOK;
	m_cur[1] = (u16(m_code) << 8) | STAT1_CTYP | STAT1_DONE | (error ? STAT1_ERRS : 0);
	u8 const command = m_cur[0] & 0xf;
	if (!iopb_store((m_cur[0] & COMM_AUD) || command == CMD_RDS))
	{
		LOG("IOPB store bus error at %06x\n", physical(m_iopb_reloc, m_iopb));
		m_csr = (m_csr & ~CSR_GBSY) | CSR_ERR | CSR_DERR | CSR_IPND;
		update_irq();
		return;
	}
	LOG("IOPB %06x command %x code %02x\n", physical(m_iopb_reloc, m_iopb), command, m_code);

	if (!error && (m_cur[0] & COMM_CHEN))
	{
		m_iopb = m_cur[9];
		if (m_csr & CSR_AREQ)
			m_csr |= CSR_AACK;      // hold until the host clears AREQ
		else
			m_timer->adjust(attotime::from_usec(10), 0);
		return;
	}

	m_csr &= ~CSR_GBSY;
	if (error)
		m_csr |= CSR_ERR;
	if (m_cur[0] & COMM_IEN)
		m_csr |= CSR_IPND;
	update_irq();
}

u8 xylogics450_device_base::execute(u32 &usec)
{
	unsigned const unit = BIT(m_cur[2], 8, 2);
	unsigned const dt = BIT(m_cur[2], 14, 2);
	bool const present = unit < 2 && m_disk[unit]->exists();

	switch (m_cur[0] & 0xf)
	{
	case CMD_NOP:
	case CMD_ST:
		return ERR_AOK;

	case CMD_WR:
		return transfer(true, usec);

	case CMD_RD:
		return transfer(false, usec);

	case CMD_SK:
		if (!present)
			return ERR_DNRY;
		if ((m_cur[4] & 0x7ff) > m_size[dt].maxcyl)
			return ERR_ICYL;
		return ERR_AOK;

	case CMD_RST:
		return present ? ERR_AOK : ERR_DNRY;

	case CMD_RDS:
		// M p.50-52: the drive type's sizes, then the drive's status
		// (on cylinder and ready are active low), firmware revision C,
		// 512-byte sectors, sectors per track
		m_cur[3] = (u16(m_size[dt].maxsect) << 8) | m_size[dt].maxhead;
		m_cur[4] = m_size[dt].maxcyl;
		m_cur[5] = 0x0300 | (present ? 0x00 : 0xc0);
		m_cur[6] = 0x0200;
		m_cur[7] = m_size[dt].maxsect + 1;
		return ERR_AOK;

	case CMD_SDS:
		m_size[dt].maxsect = m_cur[3] >> 8;
		m_size[dt].maxhead = u8(m_cur[3]);
		m_size[dt].maxcyl = m_cur[4] & 0x7ff;
		LOG("drive type %u: %u cylinders, %u heads, %u sectors\n", dt,
				m_size[dt].maxcyl + 1, m_size[dt].maxhead + 1, m_size[dt].maxsect + 1);
		return ERR_AOK;

	default:
		LOG("unimplemented command %x\n", m_cur[0] & 0xf);
		return ERR_UIMP;
	}
}

u8 xylogics450_device_base::transfer(bool write, u32 &usec)
{
	unsigned const unit = BIT(m_cur[2], 8, 2);
	drive_size const &size = m_size[BIT(m_cur[2], 14, 2)];
	if (unit >= 2 || !m_disk[unit]->exists())
		return ERR_DNRY;
	harddisk_image_device &disk = *m_disk[unit];
	hard_disk_file::info const &info = disk.get_info();
	u32 const blocks = info.cylinders * info.heads * info.sectors;

	unsigned sect = m_cur[3] >> 8;
	unsigned head = u8(m_cur[3]);
	unsigned cyl = m_cur[4] & 0x7ff;
	u32 count = m_cur[5];
	u16 reloc = (m_cur[0] & COMM_RELO) ? m_cur[7] : 0;
	u32 a = m_cur[6];       // the address word, with the carry in bit 16

	if (!count)
		return ERR_SZER;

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
			code = ERR_IHED;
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

		u32 const p = physical(reloc, a);
		if (write)
		{
			for (unsigned i = 0; i < 512; i += 2)
			{
				u16 data;
				if (!dma_read(p + i, data))
				{
					code = ERR_SACK;
					break;
				}
				buf[i] = data >> 8;
				buf[i + 1] = u8(data);
			}
			if (code != ERR_AOK)
				break;
			disk.write(lba, buf);
		}
		else
		{
			disk.read(lba, buf);
			for (unsigned i = 0; i < 512; i += 2)
				if (!dma_write(p + i, (u16(buf[i]) << 8) | buf[i + 1]))
				{
					code = ERR_SACK;
					break;
				}
			if (code != ERR_AOK)
				break;
		}

		a += 512;
		if (a > 0xffff)
		{
			// carry into the relocation word, which counts 64 KB in 24-bit
			// mode and 16 bytes in 20-bit mode
			reloc += m_addr24 ? 0x0001 : 0x1000;
			a &= 0xffff;
		}
		count--;
		usec += 330;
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
		LOG("%s error %02x at %u/%u/%u, address %06x\n", write ? "write" : "read", code, cyl, head, sect, physical(reloc, a));

	// what AUD writes back: where the transfer stopped
	m_cur[3] = (sect << 8) | head;
	m_cur[4] = (m_cur[4] & ~0x7ff) | (cyl & 0x7ff);
	m_cur[5] = count;
	m_cur[6] = u16(a);
	if (m_cur[0] & COMM_RELO)
		m_cur[7] = reloc;
	return code;
}

void xylogics450_device_base::update_irq()
{
	bool const irq = m_csr & CSR_IPND;
	if (irq == m_irq)
		return;
	m_irq = irq;
	irq_out(irq);
}
