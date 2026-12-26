// license:BSD-3-Clause
// copyright-holders:Olivier Galibert
#include "emu.h"
#include "bus/nscsi/hd.h"
#include "imagedev/harddriv.h"

#include "multibyte.h"

#include <algorithm>
#include <cmath>

#define LOG_COMMAND     (1U << 1)
#define LOG_DATA        (1U << 2)
#define LOG_UNSUPPORTED (1U << 3)

//#define VERBOSE 3

#include "logmacro.h"

DEFINE_DEVICE_TYPE(NSCSI_HARDDISK, nscsi_harddisk_device, "scsi_harddisk", "SCSI Hard Disk")

nscsi_harddisk_device::nscsi_harddisk_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	nscsi_harddisk_device(mconfig, NSCSI_HARDDISK, tag, owner, clock)
{
}

nscsi_harddisk_device::nscsi_harddisk_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock) :
	nscsi_full_device(mconfig, type, tag, owner, clock), image(*this, "image"), lba(0), cur_lba(0), blocks(0), bytes_per_sector(0), m_format_header{}, m_primary_format(DEFECT_BFI)
{
	m_default_model_name =
		" SEAGATE"
		"          ST225N"
		"1.00";
}

void nscsi_harddisk_device::set_default_model_name(const std::string_view &model)
{
	m_default_model_name = model;
}

void nscsi_harddisk_device::device_start()
{
	nscsi_full_device::device_start();
	save_item(NAME(block));
	save_item(NAME(lba));
	save_item(NAME(cur_lba));
	save_item(NAME(blocks));
	save_item(NAME(bytes_per_sector));
	save_item(NAME(m_format_header));
	m_defect_buf.resize(0xffff);
	save_item(NAME(m_defect_buf));
}

void nscsi_harddisk_device::device_reset()
{
	nscsi_full_device::device_reset();
	if(!image->exists()) {
		m_scsi_id = -1;
		bytes_per_sector = 0;
	} else {
		const auto &hdinfo = image->get_info();
		bytes_per_sector = hdinfo.sectorbytes;
		image->get_inquiry_data(m_inquiry_data);
		load_defect_data();
	}
	cur_lba = -1;
	m_last_cylinder = -1;
}

void nscsi_harddisk_device::set_seek_timing(uint32_t track_us, uint32_t average_us, uint32_t full_us, uint32_t rpm, uint8_t interleave)
{
	m_seek_track_us = track_us;
	m_seek_range_us = (full_us > track_us) ? (full_us - track_us) : 0;
	m_rpm           = rpm ? rpm : 3600;
	m_interleave    = interleave ? interleave : 1;
	// Fit seek(d) = track + range * (d/ncyl)^exp so an average-length seek
	// (~1/3 of full stroke) costs average_us.
	const double num = double(average_us) - double(track_us);
	const double den = double(full_us)    - double(track_us);
	m_seek_exp = (num > 0.0 && den > 0.0) ? std::log(num / den) / std::log(1.0 / 3.0) : 1.0;
	m_seek_model = true;
}

// Cylinder-aware seek delay for the block at lba.  A real drive seeks only when
// the target cylinder changes; sequential I/O on one cylinder pays only
// rotational latency, scaled by the format interleave.  Tracks the head cylinder
// across commands so sustained reads on one cylinder are not billed a seek each.
// The exponent fitted in set_seek_timing() captures a controller's "burst mode"
// multi-cylinder seek -- faster than naive track-to-track stepping over a long
// seek, but still cheap for short ones.
attotime nscsi_harddisk_device::seek_time(uint32_t lba)
{
	uint32_t spt = 1, spc = 1, ncyl = 1;
	if (image->exists())
	{
		const auto &info = image->get_info();
		spt  = info.sectors ? info.sectors : 1;          // sectors per track
		spc  = info.heads * spt;  if (!spc)  spc = 1;    // sectors per cylinder
		ncyl = info.cylinders ? info.cylinders : 1;
	}
	const int target = int(lba / spc);
	const int dist = (m_last_cylinder < 0) ? int(ncyl)
		: (target > m_last_cylinder ? target - m_last_cylinder
					  : m_last_cylinder - target);
	m_last_cylinder = target;

	const uint32_t rev_us = 60u * 1000000u / m_rpm;   // one revolution
	uint32_t us;
	if (dist == 0)
		// Same cylinder: consecutive logical sectors arrive after the interleave
		// gap (interleave revolutions to read one track of spt sectors).
		us = (rev_us * m_interleave) / spt;
	else
		// Cylinder change: ~half a revolution rotational latency + a distance-
		// scaled seek between the track-to-track and full-stroke times.
		us = rev_us / 2 + m_seek_track_us
			+ uint32_t(double(m_seek_range_us) * std::pow(double(dist) / double(ncyl), m_seek_exp));
	return attotime::from_usec(us);
}

// Command execution delay: the controller's command decode time, plus, once a
// driver calls set_seek_timing(), a cylinder-aware seek for the generic SCSI
// READ/WRITE/SEEK opcodes (6- and 10-byte).  Subclasses with their own command
// set override this and call seek_time() for the relevant opcodes.
attotime nscsi_harddisk_device::scsi_data_command_delay()
{
	attotime const decode = scsi_command_decode_time();
	if (!m_seek_model)
		return decode;

	switch (m_scsi_cmdbuf[0])
	{
	case 0x08: // READ (6)
	case 0x0a: // WRITE (6)
	case 0x0b: // SEEK (6)
		return decode + seek_time(get_u24be(&m_scsi_cmdbuf[1]) & 0x1fffff);

	case 0x28: // READ (10)
	case 0x2a: // WRITE (10)
	case 0x2b: // SEEK (10)
		return decode + seek_time(get_u32be(&m_scsi_cmdbuf[2]));

	default:
		return decode;
	}
}

void nscsi_harddisk_device::device_add_mconfig(machine_config &config)
{
	HARDDISK(config, image).set_interface("scsi_hdd,hdd");
}

uint8_t nscsi_harddisk_device::scsi_get_data(int id, int pos)
{
	uint8_t data = 0;
	if(id == BUF_DEFECT_LIST)
	{
		data = m_defect_buf[pos];
	}
	else if(id != 2)
	{
		data = nscsi_full_device::scsi_get_data(id, pos);
	} else {
		int clba = lba + pos / bytes_per_sector;
		if(clba != cur_lba) {
			cur_lba = clba;
			if(!image->read(cur_lba, block)) {
				LOG("HD READ ERROR !\n");
				memset(block, 0, sizeof(block));
			}
		}
		data = block[pos % bytes_per_sector];
	}
	LOGMASKED(LOG_DATA, "nscsi_hd: scsi_get_data, id:%d pos:%d data:%02x %c\n", id, pos, data, data >= 0x20 && data < 0x7f ? (char)data : ' ');
	return data;
}

void nscsi_harddisk_device::scsi_put_data(int id, int pos, uint8_t data)
{
	LOGMASKED(LOG_DATA, "nscsi_hd: scsi_put_data, id:%d pos:%d data:%02x %c\n", id, pos, data, data >= 0x20 && data < 0x7f ? (char)data : ' ');
	if(id == BUF_DEFECT_HEADER) {
		m_format_header[pos] = data;
		if(pos == sizeof(m_format_header) - 1) {
			const uint16_t length = get_u16be(&m_format_header[2]);
			if(length)
				scsi_data_out(BUF_DEFECT_LIST, length);
			else
				defect_list_received();
		}
		return;
	}
	if(id == BUF_DEFECT_LIST) {
		m_defect_buf[pos] = data;
		if(pos == get_u16be(&m_format_header[2]) - 1)
			defect_list_received();
		return;
	}
	if(id != 2) {
		nscsi_full_device::scsi_put_data(id, pos, data);
		return;
	}

	int offset = pos % bytes_per_sector;
	block[offset] = data;
	cur_lba = lba + pos / bytes_per_sector;
	if(offset == bytes_per_sector-1) {
		if(!image->write(cur_lba, block))
			LOG("HD WRITE ERROR !\n");
	}
}

// The image keeps a defect list as the drive's reply to READ DEFECT DATA (10):
// a header, then eight bytes for each defect.
bool nscsi_harddisk_device::parse_defect_data(const std::vector<uint8_t> &data, defect_list &list, uint8_t &format) const
{
	const size_t size = data.size();
	if(size < 4 || (size - 4) % 8 || get_u16be(&data[2]) != size - 4)
		return false;
	const uint8_t f = data[1] & 0x07;
	if(f != DEFECT_BFI && f != DEFECT_SECTOR)
		return false;

	format = f;
	for(size_t i = 4; i < size; i += 8)
		list.push_back(get_u64be(&data[i]));
	std::sort(list.begin(), list.end());
	return true;
}

void nscsi_harddisk_device::load_defect_data()
{
	std::vector<uint8_t> data;
	m_primary_defects.clear();
	if(!image->get_defect_data(data) && !parse_defect_data(data, m_primary_defects, m_primary_format))
		logerror("the image's factory defect list is malformed, ignored\n");

	uint8_t format = DEFECT_BFI;
	m_grown_defects.clear();
	if(!image->get_grown_defect_data(data) && !parse_defect_data(data, m_grown_defects, format))
		logerror("the image's grown defect list is malformed, ignored\n");
	for(uint64_t &defect : m_grown_defects)
		defect = convert_defect(defect, format, DEFECT_BFI);
}

// The image doesn't say where the sectors lie on a track.  This takes them as
// following each other from the index without gaps, which a real drive's don't.
uint64_t nscsi_harddisk_device::convert_defect(uint64_t defect, uint8_t from, uint8_t to) const
{
	const uint64_t position = defect & 0xffffffff;
	if(from == to || position == 0xffffffff) // all ones is the whole track
		return defect;

	const auto &info = image->get_info();
	const uint64_t converted = (to == DEFECT_SECTOR)
			? std::min<uint64_t>(position / info.sectorbytes, info.sectors - 1)
			: std::min<uint64_t>(position * info.sectorbytes, 0xfffffffe);
	return (defect & ~uint64_t(0xffffffff)) | converted;
}

// Add the defects the initiator sent to a grown list.  False if they can't be
// taken; the initiator has been told why.
bool nscsi_harddisk_device::add_defects(defect_list &grown, uint8_t format, uint32_t length)
{
	const uint32_t size = (format == DEFECT_BLOCK) ? 4 : 8;
	if(length && ((format != DEFECT_BLOCK && format != DEFECT_BFI && format != DEFECT_SECTOR) || length % size)) {
		report_bad_pl_field();
		return false;
	}

	const auto &info = image->get_info();
	const uint32_t total = info.cylinders * info.heads * info.sectors;
	for(uint32_t i = 0; i < length; i += size) {
		uint64_t defect;
		if(format == DEFECT_BLOCK) {
			const uint32_t address = get_u32be(&m_defect_buf[i]);
			if(address >= total) {
				report_condition(SK_ILLEGAL_REQUEST, SKC_LOGICAL_BLOCK_ADDRESS_OUT_OF_RANGE);
				return false;
			}
			const uint32_t track = address / info.sectors;
			defect = (uint64_t(track / info.heads) << 40) | (uint64_t(track % info.heads) << 32) | (address % info.sectors);
			defect = convert_defect(defect, DEFECT_SECTOR, DEFECT_BFI);
		} else {
			// an initiator may send back what it read from the factory
			// list; that isn't part of the grown one
			defect = get_u64be(&m_defect_buf[i]);
			if(std::binary_search(m_primary_defects.begin(), m_primary_defects.end(), convert_defect(defect, format, m_primary_format)))
				continue;
			defect = convert_defect(defect, format, DEFECT_BFI);
		}
		grown.push_back(defect);
	}
	std::sort(grown.begin(), grown.end());
	grown.erase(std::unique(grown.begin(), grown.end()), grown.end());

	// both lists together must fit READ DEFECT DATA's 16-bit length
	if(m_primary_defects.size() + grown.size() > 0xffff / 8) {
		report_condition(SK_MEDIUM_ERROR, SKC_NO_DEFECT_SPARE_LOCATION_AVAILABLE);
		return false;
	}
	return true;
}

void nscsi_harddisk_device::save_grown_defects(defect_list &&grown)
{
	if(grown == m_grown_defects)
		return;
	m_grown_defects = std::move(grown);

	std::vector<uint8_t> data(4 + m_grown_defects.size() * 8);
	data[1] = 0x08 | DEFECT_BFI;
	put_u16be(&data[2], m_grown_defects.size() * 8);
	for(size_t i = 0; i < m_grown_defects.size(); i++)
		put_u64be(&data[4 + i * 8], m_grown_defects[i]);
	if(image->set_grown_defect_data(data))
		logerror("the image can't keep the grown defect list, it lasts until the next reset\n");
}

// The parameter list of FORMAT UNIT or REASSIGN BLOCKS is in, or there is none
void nscsi_harddisk_device::defect_list_received()
{
	if(m_scsi_cmdbuf[0] == SC_REASSIGN_BLOCKS) {
		// The blocks stay where they are in the image and keep their data
		defect_list grown = m_grown_defects;
		if(add_defects(grown, DEFECT_BLOCK, get_u16be(&m_format_header[2]))) {
			save_grown_defects(std::move(grown));
			scsi_status_complete(SS_GOOD);
		}
		return;
	}

	// The grown list is kept only with FmtData set and CmpLst clear
	const uint8_t options = m_scsi_cmdbuf[1];
	defect_list grown;
	if((options & 0x18) == 0x10)
		grown = m_grown_defects;
	if((options & 0x10) && !add_defects(grown, options & 0x07, get_u16be(&m_format_header[2])))
		return;
	save_grown_defects(std::move(grown));
	format_unit();
	scsi_status_complete(SS_GOOD);
}

// What the blocks hold after a format is up to the drive; here it is zeros.
void nscsi_harddisk_device::format_unit()
{
	const auto &info = image->get_info();
	const std::vector<uint8_t> zeros(info.sectorbytes, 0);
	const uint32_t total = info.cylinders * info.heads * info.sectors;
	for(uint32_t i = 0; i < total; i++) {
		if(!image->write(i, zeros.data())) {
			LOG("HD WRITE ERROR !\n");
			break;
		}
	}
}

void nscsi_harddisk_device::scsi_command()
{
	if(m_scsi_cmdbuf[0] != SC_READ_6) {
		LOGMASKED(LOG_COMMAND, "%02x %02x %02x %02x %02x %02x\n",
			m_scsi_cmdbuf[0], m_scsi_cmdbuf[1], m_scsi_cmdbuf[2],
			m_scsi_cmdbuf[3], m_scsi_cmdbuf[4], m_scsi_cmdbuf[5]);
	}

	switch(m_scsi_cmdbuf[0]) {
	case SC_TEST_UNIT_READY:
		LOG("command TEST UNIT READY\n");
		if(!get_lun(m_scsi_cmdbuf[1] >> 5))
			scsi_status_complete(SS_GOOD);
		else
			bad_lun();
		break;

	case SC_READ_6:
		// required for firmware version 1.6 on the ICD AdSCSI Zorro card
		if (get_lun(m_scsi_cmdbuf[1] >> 5)) {
			LOG("command READ aborted, bad LUN\n");
			bad_lun();
			break;
		}
		lba = get_u24be(&m_scsi_cmdbuf[1]) & 0x1fffff;
		blocks = m_scsi_cmdbuf[4];
		if(!blocks)
			blocks = 256;

		LOG("command READ start=%08x blocks=%04x\n", lba, blocks);

		if(image->read(lba, block)) {
			scsi_data_in(2, blocks*bytes_per_sector);
			scsi_status_complete(SS_GOOD);
		} else {
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		}
		break;

	case SC_WRITE_6:
		lba = get_u24be(&m_scsi_cmdbuf[1]) & 0x1fffff;
		blocks = m_scsi_cmdbuf[4];
		if(!blocks)
			blocks = 256;

		LOG("command WRITE start=%08x blocks=%04x\n", lba, blocks);

		if(image->write(lba, block)) {
			scsi_data_out(2, blocks*bytes_per_sector);
			scsi_status_complete(SS_GOOD);
		} else {
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		}
		break;

	case SC_INQUIRY: {
		int lun = get_lun(m_scsi_cmdbuf[1] >> 5);
		LOG("command INQUIRY lun=%d EVPD=%d page=%d alloc=%02x link=%02x\n",
			lun, m_scsi_cmdbuf[1] & 1, m_scsi_cmdbuf[2], m_scsi_cmdbuf[4], m_scsi_cmdbuf[5]);

		if(m_scsi_cmdbuf[1] & 1) {
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
			break;
		}

		int page = m_scsi_cmdbuf[2];
		int size = m_scsi_cmdbuf[4];
		switch(page) {
		case 0:
			std::fill_n(m_scsi_cmdbuf, 148, 0);

			// vendor and product information must be padded with spaces
			std::fill_n(&m_scsi_cmdbuf[8], 28, 0x20);

			// From Seagate SCSI Commands Reference Manual (http://www.seagate.com/staticfiles/support/disc/manuals/scsi/100293068a.pdf), page 73:
			// If the SCSI target device is not capable of supporting a peripheral device connected to this logical unit, the
			// device server shall set these fields to 7Fh (i.e., PERIPHERAL QUALIFIER field set to 011b and PERIPHERAL DEVICE
			// TYPE set to 1Fh).
			if (lun != 0)
				m_scsi_cmdbuf[0] = 0x7f;
			else
				m_scsi_cmdbuf[0] = 0x00; // device is direct-access (e.g. hard disk)
			m_scsi_cmdbuf[1] = 0x00; // media is not removable
			m_scsi_cmdbuf[2] = 0x05; // device complies with SPC-3 standard
			m_scsi_cmdbuf[3] = 0x01; // response data format = CCS
			m_scsi_cmdbuf[4] = 52;   // additional length
			if(m_inquiry_data.empty()) {
				LOG("IDNT tag not found in chd metadata, using default inquiry data\n");

				// Apple HD SC setup utility needs to see this
				memset(m_scsi_cmdbuf+8, ' ', 28);
				int len = m_default_model_name.size();
				if(len > 28)
					len = 28;
				memcpy(m_scsi_cmdbuf+8, m_default_model_name.data(), len);
				m_scsi_cmdbuf[36] = 0x00; // # of extents high
				m_scsi_cmdbuf[37] = 0x08; // # of extents low
				m_scsi_cmdbuf[38] = 0x00; // group 0 commands 0-1f
				m_scsi_cmdbuf[39] = 0x99; // commands 0,3,4,7
				m_scsi_cmdbuf[40] = 0xa0; // commands 8, a
				m_scsi_cmdbuf[41] = 0x27; // commands 12,15,16,17
				m_scsi_cmdbuf[42] = 0x34; // commands 1a,1b,1d
				m_scsi_cmdbuf[43] = 0x01; // group 1 commands 20-3f
				m_scsi_cmdbuf[44] = 0x04;
				m_scsi_cmdbuf[45] = 0xa0;
				m_scsi_cmdbuf[46] = 0x01;
				m_scsi_cmdbuf[47] = 0x18;
				m_scsi_cmdbuf[48] = 0x07; // group 7 commands e0-ff
				m_scsi_cmdbuf[49] = 0x00;
				m_scsi_cmdbuf[50] = 0xa0; // commands 8, a
				m_scsi_cmdbuf[51] = 0x00;
				m_scsi_cmdbuf[52] = 0x00;
				m_scsi_cmdbuf[53] = 0xff; // end of list
			}
			else
				std::copy_n(m_inquiry_data.begin(), std::min(m_inquiry_data.size(), size_t(48)), &m_scsi_cmdbuf[8]);

			// the additional length (byte 4) makes the data 57 bytes long:
			// send all of it when asked, as a short transfer leaves an
			// initiator that trusts the length waiting for the last byte
			if(size > 57)
				size = 57;
			scsi_data_in(0, size);
			break;
		}
		scsi_status_complete(SS_GOOD);
		break;
	}

	case SC_MODE_SENSE_6: {
		int lun = get_lun(m_scsi_cmdbuf[1] >> 5);
		LOG("command MODE SENSE 6 lun=%d page=%02x alloc=%02x link=%02x\n",
			lun, m_scsi_cmdbuf[2] & 0x3f, m_scsi_cmdbuf[4], m_scsi_cmdbuf[5]);
		if(lun) {
			bad_lun();
			return;
		}

		int page = m_scsi_cmdbuf[2] & 0x3f;
		int size = m_scsi_cmdbuf[4];
		int pos = 1;
		m_scsi_cmdbuf[pos++] = 0x00; // medium type
		m_scsi_cmdbuf[pos++] = 0x00; // WP, cache

		const auto &info = image->get_info();
		uint32_t dsize = info.cylinders * info.heads * info.sectors - 1;
		m_scsi_cmdbuf[pos++] = 0x08; // Block descriptor length
		m_scsi_cmdbuf[pos++] = 0x00;
		put_u24be(&m_scsi_cmdbuf[pos], dsize);
		pos += 3;
		m_scsi_cmdbuf[pos++] = 0x00;
		put_u24be(&m_scsi_cmdbuf[pos], info.sectorbytes);
		pos += 3;

		int pmax = page == 0x3f ? 0x3e : page;
		int pmin = page == 0x3f ? 0x00 : page;

		bool fail = false;
		for(int p=pmax; p >= pmin; p--) {
			switch(p) {
			case 0x00: // Unit attention parameters page (weird)
				m_scsi_cmdbuf[pos++] = 0x80; // PS, page id
				m_scsi_cmdbuf[pos++] = 0x02; // Page length
				m_scsi_cmdbuf[pos++] = 0x00; // Meh
				m_scsi_cmdbuf[pos++] = 0x00; // Double meh
				break;

			case 0x01: // read-write error recovery page
				m_scsi_cmdbuf[pos++] = 0x01; // !PS, page id
				m_scsi_cmdbuf[pos++] = 0x0a; // page length
				m_scsi_cmdbuf[pos++] = 0x26; // various bits
				m_scsi_cmdbuf[pos++] = 0; // read retry count
				m_scsi_cmdbuf[pos++] = 0; // correction span
				m_scsi_cmdbuf[pos++] = 0; // head offset count
				m_scsi_cmdbuf[pos++] = 0; // data strobe offset count
				m_scsi_cmdbuf[pos++] = 0; // reserved
				m_scsi_cmdbuf[pos++] = 0; // write retry count
				m_scsi_cmdbuf[pos++] = 0; // reserved
				m_scsi_cmdbuf[pos++] = 0; // recovery time limit (msb)
				m_scsi_cmdbuf[pos++] = 0; // recovery time limit (lsb)
				break;

			case 0x02: // disconnect-reconnect page
				m_scsi_cmdbuf[pos++] = 0x02; // !PS, page id
				m_scsi_cmdbuf[pos++] = 0x0e; // page length
				m_scsi_cmdbuf[pos++] = 0; // buffer full ratio
				m_scsi_cmdbuf[pos++] = 0; // buffer empty ratio
				m_scsi_cmdbuf[pos++] = 0; // bus inactivity limit (msb)
				m_scsi_cmdbuf[pos++] = 0; // bus inactivity limit (lsb)
				m_scsi_cmdbuf[pos++] = 0; // disconnect time limit (msb)
				m_scsi_cmdbuf[pos++] = 0; // disconnect time limit (lsb)
				m_scsi_cmdbuf[pos++] = 0; // connect time limit (msb)
				m_scsi_cmdbuf[pos++] = 0; // connect time limit (lsb)
				m_scsi_cmdbuf[pos++] = 0; // maximum burst size (msb)
				m_scsi_cmdbuf[pos++] = 0; // maximum burst size (lsb)
				m_scsi_cmdbuf[pos++] = 0; // reserved
				m_scsi_cmdbuf[pos++] = 0; // reserved
				m_scsi_cmdbuf[pos++] = 0; // reserved
				m_scsi_cmdbuf[pos++] = 0; // reserved
				break;

			case 0x03:  { // Format parameters page
				m_scsi_cmdbuf[pos++] = 0x83; // PS, page id
				m_scsi_cmdbuf[pos++] = 0x16; // Page length
				put_u16be(&m_scsi_cmdbuf[pos], info.cylinders * info.heads); // Track/zone
				pos += 2;
				m_scsi_cmdbuf[pos++] = 0x00; // Alt sect/zone
				m_scsi_cmdbuf[pos++] = 0x00; // Alt sect/zone
				m_scsi_cmdbuf[pos++] = 0x00; // Alt track/zone
				m_scsi_cmdbuf[pos++] = 0x00; // Alt track/zone
				m_scsi_cmdbuf[pos++] = 0x00; // Alt track/volume
				m_scsi_cmdbuf[pos++] = 0x00; // Alt track/volume
				put_u16be(&m_scsi_cmdbuf[pos], info.sectors); // Sectors/track
				pos += 2;
				put_u16be(&m_scsi_cmdbuf[pos], info.sectorbytes); // Bytes/sector
				pos += 2;
				m_scsi_cmdbuf[pos++] = 0x00; // Interleave
				m_scsi_cmdbuf[pos++] = 0x00; // Interleave
				m_scsi_cmdbuf[pos++] = 0x00; // Track skew
				m_scsi_cmdbuf[pos++] = 0x00; // Track skew
				m_scsi_cmdbuf[pos++] = 0x00; // Cylinder skew
				m_scsi_cmdbuf[pos++] = 0x00; // Cylinder skew
				m_scsi_cmdbuf[pos++] = 0x00; // Sectoring type
				m_scsi_cmdbuf[pos++] = 0x00; // Reserved
				m_scsi_cmdbuf[pos++] = 0x00; // Reserved
				m_scsi_cmdbuf[pos++] = 0x00; // Reserved
				break;
			}

			case 0x04: { // Rigid drive geometry page
				m_scsi_cmdbuf[pos++] = 0x84; // PS, page id
				m_scsi_cmdbuf[pos++] = 0x16; // Page length
				put_u24be(&m_scsi_cmdbuf[pos], info.cylinders); // Cylinders
				pos += 3;
				m_scsi_cmdbuf[pos++] = info.heads;              // Heads
				m_scsi_cmdbuf[pos++] = 0x00;                    // Starting cylinder - write precomp
				m_scsi_cmdbuf[pos++] = 0x00;                    // Starting cylinder - write precomp
				m_scsi_cmdbuf[pos++] = 0x00;                    // Starting cylinder - write precomp
				m_scsi_cmdbuf[pos++] = 0x00;                    // Starting cylinder - reduced write current
				m_scsi_cmdbuf[pos++] = 0x00;                    // Starting cylinder - reduced write current
				m_scsi_cmdbuf[pos++] = 0x00;                    // Starting cylinder - reduced write current
				m_scsi_cmdbuf[pos++] = 0x00;                    // Drive step rate
				m_scsi_cmdbuf[pos++] = 0x00;                    // Drive step rate
				m_scsi_cmdbuf[pos++] = 0x00;                    // Landing zone cylinder
				m_scsi_cmdbuf[pos++] = 0x00;                    // Landing zone cylinder
				m_scsi_cmdbuf[pos++] = 0x00;                    // Landing zone cylinder
				m_scsi_cmdbuf[pos++] = 0x00;                    // RPL
				m_scsi_cmdbuf[pos++] = 0x00;                    // Rotational offset
				m_scsi_cmdbuf[pos++] = 0x00;                    // Reserved
				put_u16be(&m_scsi_cmdbuf[pos], 10000);          // Medium rotation rate
				pos += 2;
				m_scsi_cmdbuf[pos++] = 0x00;                    // Reserved
				m_scsi_cmdbuf[pos++] = 0x00;                    // Reserved
				break;
			}

			case 0x08: // caching page
				m_scsi_cmdbuf[pos++] = 0x08; // !PS, page id
				m_scsi_cmdbuf[pos++] = 0x0a; // page length
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				m_scsi_cmdbuf[pos++] = 0;
				break;

			case 0x30: { // Apple firmware ID page
				m_scsi_cmdbuf[pos++] = 0xb0; // cPS, page id
				m_scsi_cmdbuf[pos++] = 0x16; // Page length
				m_scsi_cmdbuf[pos++] = 'A';
				m_scsi_cmdbuf[pos++] = 'P';
				m_scsi_cmdbuf[pos++] = 'P';
				m_scsi_cmdbuf[pos++] = 'L';
				m_scsi_cmdbuf[pos++] = 'E';
				m_scsi_cmdbuf[pos++] = ' ';
				m_scsi_cmdbuf[pos++] = 'C';
				m_scsi_cmdbuf[pos++] = 'O';
				m_scsi_cmdbuf[pos++] = 'M';
				m_scsi_cmdbuf[pos++] = 'P';
				m_scsi_cmdbuf[pos++] = 'U';
				m_scsi_cmdbuf[pos++] = 'T';
				m_scsi_cmdbuf[pos++] = 'E';
				m_scsi_cmdbuf[pos++] = 'R';
				m_scsi_cmdbuf[pos++] = ',';
				m_scsi_cmdbuf[pos++] = ' ';
				m_scsi_cmdbuf[pos++] = 'I';
				m_scsi_cmdbuf[pos++] = 'N';
				m_scsi_cmdbuf[pos++] = 'C';
				m_scsi_cmdbuf[pos++] = ' ';
				m_scsi_cmdbuf[pos++] = ' ';
				m_scsi_cmdbuf[pos++] = ' ';
				break;
			}

			case 0x38: // cache control page (vendor-specific)
				m_scsi_cmdbuf[pos++] = 0x38; // !PS, page id
				m_scsi_cmdbuf[pos++] = 0x0e; // page length
				std::fill_n(&m_scsi_cmdbuf[pos], 14, 0);
				pos += 14;
				break;

			default:
				if (page != 0x3f) {
					LOG("mode sense page %02x unhandled\n", page);
					fail = true;
				}
				break;
			}
		}

		if (!fail) {
			m_scsi_cmdbuf[0] = pos - 1;
			if (pos > size)
				pos = size;

			scsi_data_in(0, pos);
			scsi_status_complete(SS_GOOD);
		} else {
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		}
		break;
	}

	case SC_START_STOP_UNIT:
		LOG("command %s UNIT\n", (m_scsi_cmdbuf[4] & 0x1) ? "START" : "STOP");
		scsi_status_complete(SS_GOOD);
		break;

	case SC_RECEIVE_DIAGNOSTIC_RESULTS: {
		LOG("command RECEIVE DIAGNOSTIC RESULTS\n");
		int size = get_u16be(&m_scsi_cmdbuf[3]);
		int pos = 0;
		m_scsi_cmdbuf[pos++] = 0;
		m_scsi_cmdbuf[pos++] = 6;
		m_scsi_cmdbuf[pos++] = 0; // ROM is OK
		m_scsi_cmdbuf[pos++] = 0; // RAM is OK
		m_scsi_cmdbuf[pos++] = 0; // Data buffer is OK
		m_scsi_cmdbuf[pos++] = 0; // Interface is OK
		m_scsi_cmdbuf[pos++] = 0;
		if(size > pos)
			size = pos;
		scsi_data_in(0, size);
		scsi_status_complete(SS_GOOD);
		break;
	}

	case SC_SEND_DIAGNOSTIC: {
		LOG("command SEND DIAGNOSTIC\n");
		int size = get_u16be(&m_scsi_cmdbuf[3]);
		if(m_scsi_cmdbuf[1] & 4) {
			// Self-test
			scsi_status_complete(SS_GOOD);
			break;
		}
		int pos = 0;
		m_scsi_cmdbuf[pos++] = 0;
		m_scsi_cmdbuf[pos++] = 6;
		m_scsi_cmdbuf[pos++] = 0; // ROM is OK
		m_scsi_cmdbuf[pos++] = 0; // RAM is OK
		m_scsi_cmdbuf[pos++] = 0; // Data buffer is OK
		m_scsi_cmdbuf[pos++] = 0; // Interface is OK
		m_scsi_cmdbuf[pos++] = 0;
		m_scsi_cmdbuf[pos++] = 0;
		if(size > pos)
			size = pos;
		scsi_data_in(0, size);
		scsi_status_complete(SS_GOOD);
		break;
	}

	case SC_SYNCHRONIZE_CACHE:
		LOG("command SYNCHRONIZE CACHE (10)\n");
		scsi_status_complete(SS_GOOD);
		break;

	case SC_READ_CAPACITY: {
		LOG("command READ CAPACITY\n");

		const auto &info = image->get_info();
		uint32_t size = info.cylinders * info.heads * info.sectors - 1;

		put_u32be(&m_scsi_cmdbuf[0], size);
		put_u32be(&m_scsi_cmdbuf[4], info.sectorbytes);

		scsi_data_in(0, 8);
		scsi_status_complete(SS_GOOD);
		break;
	}

	case SC_READ_DEFECT_DATA_10: {
		LOG("command READ DEFECT DATA:%s%s format %d\n",
				(m_scsi_cmdbuf[2] & 0x10) ? " P-LIST" : "",
				(m_scsi_cmdbuf[2] & 0x08) ? " G-LIST" : "",
				m_scsi_cmdbuf[2] & 0x07);
		if(get_lun(m_scsi_cmdbuf[1] >> 5)) {
			bad_lun();
			break;
		}

		// P is the factory's list and G the grown one; both come merged.
		// Without entries the header announces an empty list.  With neither
		// asked for, the header comes alone with the full length.
		const uint16_t length = get_u16be(&m_scsi_cmdbuf[7]);
		const uint8_t lists = m_scsi_cmdbuf[2] & 0x18;
		uint8_t format = m_scsi_cmdbuf[2] & 0x07;

		defect_list list;
		if(lists != 0x08)
			list = m_primary_defects;

		// the factory list is sent in the format the image has it in, with
		// a warning if that isn't the one asked for
		bool as_asked = format == DEFECT_BFI || format == DEFECT_SECTOR;
		if(!list.empty() && format != m_primary_format) {
			format = m_primary_format;
			as_asked = false;
		} else if(!as_asked)
			format = DEFECT_SECTOR;

		if(lists != 0x10)
			for(uint64_t defect : m_grown_defects)
				list.push_back(convert_defect(defect, DEFECT_BFI, format));
		std::sort(list.begin(), list.end());
		list.erase(std::unique(list.begin(), list.end()), list.end());
		for(size_t i = 0; i < list.size(); i++)
			put_u64be(&m_defect_buf[i * 8], list[i]);

		const int total = list.size() * 8;
		m_scsi_cmdbuf[0] = 0;
		m_scsi_cmdbuf[1] = lists | format;
		put_u16be(&m_scsi_cmdbuf[2], total);
		if(length)
			scsi_data_in(SBUF_MAIN, std::min<int>(length, 4));
		if(length > 4 && lists && total)
			scsi_data_in(BUF_DEFECT_LIST, std::min<int>(length - 4, total));

		if(as_asked)
			scsi_status_complete(SS_GOOD);
		else
			report_condition(SK_RECOVERED_ERROR, SKC_DEFECT_LIST_NOT_FOUND);
		break;
	}

	case SC_READ_10:
		lba = get_u32be(&m_scsi_cmdbuf[2]);
		blocks = get_u16be(&m_scsi_cmdbuf[7]);

		LOG("command READ EXTENDED start=%08x blocks=%04x\n",lba, blocks);

		if(image->read(lba, block)) {
			scsi_data_in(2, blocks*bytes_per_sector);
			scsi_status_complete(SS_GOOD);
		}
		else
		{
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		}
		break;

	case SC_WRITE_10:
		lba = get_u32be(&m_scsi_cmdbuf[2]);
		blocks = get_u16be(&m_scsi_cmdbuf[7]);

		LOG("command WRITE EXTENDED start=%08x blocks=%04x\n", lba, blocks);

		if(image->write(lba, block)) {
			scsi_data_out(2, blocks*bytes_per_sector);
			scsi_status_complete(SS_GOOD);
		}
		else
		{
			scsi_status_complete(SS_CHECK_CONDITION);
			sense(false, SK_ILLEGAL_REQUEST, SK_ASC_INVALID_FIELD_IN_CDB);
		}
		break;

	case SC_FORMAT_UNIT:
		LOG("command FORMAT UNIT:%s%s%s%s%s\n",
				(m_scsi_cmdbuf[1] & 0x80) ? " FMT-PINFO" : "",
				(m_scsi_cmdbuf[1] & 0x40) ? " RTO_REQ" : "",
				(m_scsi_cmdbuf[1] & 0x20) ? " LONG-LIST" : "",
				(m_scsi_cmdbuf[1] & 0x10) ? " FMTDATA" : "",
				(m_scsi_cmdbuf[1] & 0x08) ? " CMPLIST" : "");
		if(get_lun(m_scsi_cmdbuf[1] >> 5)) {
			bad_lun();
			break;
		}
		if(m_scsi_cmdbuf[1] & 0x10) {
			// FmtData: the initiator sends a defect list header, then the
			// list it announces; scsi_put_data() continues from there
			scsi_data_out(BUF_DEFECT_HEADER, sizeof(m_format_header));
		} else
			defect_list_received();
		break;

	case SC_REASSIGN_BLOCKS:
		LOG("command REASSIGN BLOCKS\n");
		if(get_lun(m_scsi_cmdbuf[1] >> 5))
			bad_lun();
		else
			scsi_data_out(BUF_DEFECT_HEADER, sizeof(m_format_header));
		break;

	case SC_MODE_SELECT_6:
		LOG("command MODE SELECT 6 length %d\n", m_scsi_cmdbuf[4]);

		// accept mode select parameter data
		if(m_scsi_cmdbuf[4])
			scsi_data_out(2, m_scsi_cmdbuf[4]);

		scsi_status_complete(SS_GOOD);
		break;

	case SC_VERIFY_10:
		LOG("command VERIFY BytChk %d\n", !!(m_scsi_cmdbuf[1] & 0x02));
		if (!(m_scsi_cmdbuf[1] & 0x02))
			scsi_status_complete(SS_GOOD);
		else
			scsi_unknown_command();
		break;

	default:
		LOGMASKED(LOG_UNSUPPORTED, "command %02x ***UNKNOWN***\n", m_scsi_cmdbuf[0]);
		// Parent may handle this
		nscsi_full_device::scsi_command();
		break;
	}
}
