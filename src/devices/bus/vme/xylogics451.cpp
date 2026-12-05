// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Xylogics 451 SMD disk controller on the Sun VME-Multibus adapter, as
    Sun fitted it (501-1166) to the Sun-3/1xx and 3/2xx; the Sun-3/280S's
    standard disk controller.

    The 451 is a Multibus board (Xylogics schematic 300-160-400, rev G,
    1986), a later 450 with the same command set; this
    follows the 450 User's Manual (166-017-001E, May 1985, "M").  The
    adapter has no registers: it maps an A16 window onto the board's
    Multibus I/O space, passes D16 cycles and the board's DMA (24-bit
    addresses) through, and answers interrupt acknowledge with a vector
    from its own switches (VME-Multibus Adapter Board User's Manual
    800-1193-05, Appendix B.1: Xylogics 450, I/O 8 bytes at 0xee40, 24-bit
    DMA, vector 0x48; Sun-3 Customer Maintenance Training, Sep 1988,
    p.2-45, gives one adapter setting for the 450 and 451).  The host
    sees six byte registers, each pair swapped from the manual's Multibus
    numbering by the adapter (M p.8):

    +0  IOPB relocation high (address bits 31-24)
    +1  IOPB relocation low (bits 23-16)
    +2  IOPB address high (bits 15-8)
    +3  IOPB address low (bits 7-0)
    +4  read: controller reset; write: update IOPB (M p.10)
    +5  CSR: 7 go/busy, 6 error, 5 double error, 4 interrupt pending,
        3 24-bit addressing, 2 attention request, 1 attention ack,
        0 drive ready (M p.9-11)

    Commands are 24-byte I/O parameter blocks (IOPBs) the controller
    fetches from memory by DMA (A24, 16 bits at a time), runs, and updates
    in place; they may be chained.  The byte numbering of the IOPB is also
    swapped, so as 16-bit words in VMEbus order an IOPB is:

    0  interrupt mode | command (AUD, RELO, CHEN, IEN, command)
    1  completion code | status (ERRS, controller type, DONE)
    2  drive (type 7-6, unit 1-0) | throttle (byte mode, interleave)
    3  sector | head
    4  cylinder
    5  sector count; drive status after Read Drive Status
    6  data address bits 15-0
    7  data relocation (address bits 31-16)
    8  subfunction | head offset
    9  next IOPB address bits 15-0 (same relocation)
    10-11 ECC pattern and address

    The drives are images in Sun disk-label order: the label's geometry
    reaches the controller through Set Drive Size, and a sector's image
    block is (cylinder * heads + head) * sectors + sector under it.

    Inferred:
    - Vector 0x49 for the second controller at 0xee48 (SunOS 4.1.1 and
      NetBSD GENERIC); only 0x48 is in a Sun document.
    - Disk data in Sun memory byte order, so an image is interchangeable
      with a SCSI disk's.  Through the adapter the 451 sees each VMEbus
      word straight and writes its low byte first, so a real SMD pack
      probably holds the bytes of each word swapped (schematic sheet 6);
      only an image read off a real pack would show the difference.
    - Timing: an Eagle-class drive, 3961 rpm and 46 sectors a track, about
      330 us a sector, no seek or rotational delay.
    - Read Header/Data/ECC, the format commands and the maintenance
      commands are not implemented and return code 0x15 (NetBSD's
      "unimplemented command"; reserved in M p.18).
    - Every drive type matches the format: no header-not-found errors.
*/

#include "emu.h"
#include "xylogics451.h"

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
vme_xylogics451_device::drive_size const default_size[4] =
{
	{ 18,  31,  822 },      // CDC 9766
	{  4,  31,  822 },      // CDC 9762
	{ 19,  45,  841 },      // Fujitsu 2351 Eagle
	{ 254, 127, 2046 },
};

} // anonymous namespace

INPUT_PORTS_START(xylogics451)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Base address")
	PORT_CONFSETTING(0x00, "0xee40 (xyc0)")
	PORT_CONFSETTING(0x01, "0xee48 (xyc1)")
	PORT_CONFNAME(0x0e, 0x04, "Interrupt level")
	PORT_CONFSETTING(0x02, "1")
	PORT_CONFSETTING(0x04, "2")
	PORT_CONFSETTING(0x06, "3")
	PORT_CONFSETTING(0x08, "4")
	PORT_CONFSETTING(0x0a, "5")
	PORT_CONFSETTING(0x0c, "6")
	PORT_CONFSETTING(0x0e, "7")
INPUT_PORTS_END

DEFINE_DEVICE_TYPE(VME_XYLOGICS451, vme_xylogics451_device, "vme_xylogics451", "Xylogics 451 SMD Disk Controller (VME-Multibus)")

vme_xylogics451_device::vme_xylogics451_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VME_XYLOGICS451, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_disk(*this, "xy%u", 0U)
	, m_config(*this, "CONFIG")
{
}

ioport_constructor vme_xylogics451_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(xylogics451);
}

void vme_xylogics451_device::device_add_mconfig(machine_config &config)
{
	HARDDISK(config, m_disk[0]);
	HARDDISK(config, m_disk[1]);

	vme_iack().set(FUNC(vme_xylogics451_device::iack_r));
	vme_berr().set([this] (int state) { if (!state) m_berr = true; });
}

void vme_xylogics451_device::device_start()
{
	m_timer = timer_alloc(FUNC(vme_xylogics451_device::iopb_run), this);

	std::fill(std::begin(m_reloc), std::end(m_reloc), 0);
	std::fill(std::begin(m_addr), std::end(m_addr), 0);
	std::fill(std::begin(m_cur), std::end(m_cur), 0);
	m_csr = 0;
	m_iopb = 0;
	m_code = 0;
	m_berr = false;
	m_irq = false;
	m_level = 2;
	m_vector = 0x48;
	std::copy(std::begin(default_size), std::end(default_size), std::begin(m_size));

	save_item(NAME(m_reloc));
	save_item(NAME(m_addr));
	save_item(NAME(m_cur));
	save_item(NAME(m_csr));
	save_item(NAME(m_iopb));
	save_item(NAME(m_code));
	save_item(STRUCT_MEMBER(m_size, maxhead));
	save_item(STRUCT_MEMBER(m_size, maxsect));
	save_item(STRUCT_MEMBER(m_size, maxcyl));
	save_item(NAME(m_berr));
	save_item(NAME(m_irq));
	save_item(NAME(m_level));
	save_item(NAME(m_vector));
}

void vme_xylogics451_device::device_reset()
{
	u32 const config = m_config->read();
	offs_t const base = BIT(config, 0) ? 0xee48 : 0xee40;
	m_vector = BIT(config, 0) ? 0x49 : 0x48;
	m_level = BIT(config, 1, 3);

	// A16, supervisor and user
	for (vme::address_modifier am : { vme::AM_29, vme::AM_2d })
		vme_space(am).install_device(base, base | 7, *this, &vme_xylogics451_device::reg_map);

	// bus INIT restores the drive sizes; a controller reset doesn't (M p.58)
	std::copy(std::begin(default_size), std::end(default_size), std::begin(m_size));
	controller_reset();
}

void vme_xylogics451_device::reg_map(address_map &map)
{
	map(0x0, 0x1).lrw8(
		NAME([this] (offs_t offset) { return m_reloc[offset]; }),
		NAME([this] (offs_t offset, u8 data) { m_reloc[offset] = data; }));
	map(0x2, 0x3).lrw8(
		NAME([this] (offs_t offset) { return m_addr[offset]; }),
		NAME([this] (offs_t offset, u8 data) { m_addr[offset] = data; }));
	map(0x4, 0x4).r(FUNC(vme_xylogics451_device::rsetup_r)).lw8(
		NAME([this] (u8 data) { LOG("update IOPB (ignored)\n"); }));
	map(0x5, 0x5).rw(FUNC(vme_xylogics451_device::csr_r), FUNC(vme_xylogics451_device::csr_w));
}

void vme_xylogics451_device::controller_reset()
{
	m_timer->adjust(attotime::never);
	m_csr = 0;
	update_irq();
}

u8 vme_xylogics451_device::rsetup_r()
{
	if (!machine().side_effects_disabled())
	{
		LOG("controller reset (%s)\n", machine().describe_context());
		controller_reset();
	}
	return 0;
}

u8 vme_xylogics451_device::csr_r()
{
	bool const ready = m_disk[0]->exists() || m_disk[1]->exists();
	return m_csr | CSR_ADRM | (ready ? CSR_DRDY : 0);
}

void vme_xylogics451_device::csr_w(u8 data)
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
			m_iopb = (u32(m_reloc[0]) << 24) | (u32(m_reloc[1]) << 16) | (u32(m_addr[0]) << 8) | m_addr[1];
			LOG("go, IOPB %08x (%s)\n", m_iopb, machine().describe_context());
			m_csr |= CSR_GBSY;

			// the controller fetches the IOPB once it has the bus, after
			// this cycle has ended
			m_timer->adjust(attotime::from_usec(10), 0);
		}
	}
	update_irq();
}

bool vme_xylogics451_device::dma_read(u32 a, u16 &data)
{
	m_berr = false;
	data = vme_read16<vme::AM_3d>((a & 0x00ffffff) >> 1, 0xffff);
	return !m_berr;
}

bool vme_xylogics451_device::dma_write(u32 a, u16 data)
{
	m_berr = false;
	vme_write16<vme::AM_3d>((a & 0x00ffffff) >> 1, data, 0xffff);
	return !m_berr;
}

bool vme_xylogics451_device::iopb_fetch()
{
	for (unsigned i = 0; i < std::size(m_cur); i++)
		if (!dma_read(m_iopb + i * 2, m_cur[i]))
			return false;
	return true;
}

// write back the status word, and with AUD the drive address, count and
// data address (M p.12)
bool vme_xylogics451_device::iopb_store(bool all)
{
	if (all)
		for (unsigned i = 3; i <= 7; i++)
			if (!dma_write(m_iopb + i * 2, m_cur[i]))
				return false;
	return dma_write(m_iopb + 2, m_cur[1]);
}

// param 0: fetch and run the IOPB at m_iopb; param 1: complete it
TIMER_CALLBACK_MEMBER(vme_xylogics451_device::iopb_run)
{
	if (!param)
	{
		if (!iopb_fetch())
		{
			LOG("IOPB fetch bus error at %06x\n", m_iopb & 0xffffff);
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
		LOG("IOPB store bus error at %06x\n", m_iopb & 0xffffff);
		m_csr = (m_csr & ~CSR_GBSY) | CSR_ERR | CSR_DERR | CSR_IPND;
		update_irq();
		return;
	}
	LOG("IOPB %06x command %x code %02x\n", m_iopb & 0xffffff, command, m_code);

	if (!error && (m_cur[0] & COMM_CHEN))
	{
		m_iopb = (m_iopb & 0xffff0000) | m_cur[9];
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

u8 vme_xylogics451_device::execute(u32 &usec)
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

u8 vme_xylogics451_device::transfer(bool write, u32 &usec)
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
	u32 a = (m_cur[0] & COMM_RELO) ? ((u32(m_cur[7]) << 16) | m_cur[6]) : m_cur[6];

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

		if (write)
		{
			for (unsigned i = 0; i < 512; i += 2)
			{
				u16 data;
				if (!dma_read(a + i, data))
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
				if (!dma_write(a + i, (u16(buf[i]) << 8) | buf[i + 1]))
				{
					code = ERR_SACK;
					break;
				}
			if (code != ERR_AOK)
				break;
		}

		a += 512;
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
		LOG("%s error %02x at %u/%u/%u, address %06x\n", write ? "write" : "read", code, cyl, head, sect, a & 0xffffff);

	// what AUD writes back: where the transfer stopped
	m_cur[3] = (sect << 8) | head;
	m_cur[4] = (m_cur[4] & ~0x7ff) | (cyl & 0x7ff);
	m_cur[5] = count;
	m_cur[6] = u16(a);
	if (m_cur[0] & COMM_RELO)
		m_cur[7] = a >> 16;
	return code;
}

void vme_xylogics451_device::update_irq()
{
	bool const irq = m_csr & CSR_IPND;
	if (irq == m_irq)
		return;
	m_irq = irq;
	switch (m_level)
	{
	case 1: vme_irq_w<1>(!irq); break;
	case 2: vme_irq_w<2>(!irq); break;
	case 3: vme_irq_w<3>(!irq); break;
	case 4: vme_irq_w<4>(!irq); break;
	case 5: vme_irq_w<5>(!irq); break;
	case 6: vme_irq_w<6>(!irq); break;
	case 7: vme_irq_w<7>(!irq); break;
	}
}

u8 vme_xylogics451_device::iack_r()
{
	return m_vector;
}
