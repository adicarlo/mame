// license:BSD-3-Clause
// copyright-holders:Mietek Bak

#include "emu.h"

#include "simh_tape_image.h"

// #define VERBOSE         LOG_GENERAL
// #define LOG_OUTPUT_FUNC osd_printf_info
#include "logmacro.h"

DEFINE_DEVICE_TYPE(SIMH_TAPE_IMAGE, simh_tape_image_device, "simh_tape_image", "SIMH tape image");

//////////////////////////////////////////////////////////////////////////////

// construction

simh_tape_image_device::simh_tape_image_device(const machine_config &config, device_type type, const char *tag, device_t *owner, u32 clock)
	: microtape_image_device(config, type, tag, owner, clock)
	, m_file()
	, m_interface(nullptr)
	, m_capacity_cb(*this)
	, m_saved_pos(0)
{
}

simh_tape_image_device::simh_tape_image_device(const machine_config &config, const char *tag, device_t *owner, u32 clock)
	: simh_tape_image_device(config, SIMH_TAPE_IMAGE, tag, owner, clock)
{
}

//////////////////////////////////////////////////////////////////////////////

// device_image_interface implementation

std::pair<std::error_condition, std::string> simh_tape_image_device::call_load()
{
	LOG("simh_tape_image_device::call_load filename=%s\n", filename());
	try {
		m_file.reset(new simh_tape_file(image_core_file(), length(), tape_capacity(length()), is_readonly()));
	}
	catch (std::exception &e) { // error: loading tape failed
		return std::make_pair(image_error::INTERNAL, std::string(e.what()));
	}
	return std::make_pair(std::error_condition(), std::string());
}

std::pair<std::error_condition, std::string> simh_tape_image_device::call_create(int format_type, util::option_resolution *format_options)
{
	LOG("simh_tape_image_device::call_create filename=%s format_type=%d\n", filename(), format_type);
	try {
		m_file.reset(new simh_tape_file(image_core_file(), 0, tape_capacity(0), is_readonly(), true));
	}
	catch (std::exception &e) { // error: creating tape failed
		return std::make_pair(image_error::INTERNAL, std::string(e.what()));
	}
	return std::make_pair(std::error_condition(), std::string());
}

u64 simh_tape_image_device::tape_capacity(u64 image_size) const
{
	// The image format has no place for the length of the tape, and the length of the image file is only how much of
	// the tape has been recorded.  What tape it is on is for the drive to say; without that, the tape is taken to be
	// full.
	return m_capacity_cb.isnull() ? image_size : m_capacity_cb(image_size);
}

void simh_tape_image_device::call_unload()
{
	LOG("simh_tape_image_device::call_unload\n");
	m_file.reset();
}

//////////////////////////////////////////////////////////////////////////////

// device_t implementation

void simh_tape_image_device::device_config_complete()
{
	LOG("simh_tape_image_device::device_config_complete\n");
	add_format(image_brief_type_name(), image_type_name(), file_extensions(), ""); // TODO: not sure these strings are correct
}

void simh_tape_image_device::device_start()
{
	LOG("simh_tape_image_device::device_start\n");
	m_capacity_cb.resolve();
	save_item(NAME(m_saved_pos));
}

void simh_tape_image_device::device_stop()
{
	LOG("simh_tape_image_device::device_stop\n");
}

void simh_tape_image_device::device_pre_save()
{
	m_saved_pos = m_file ? m_file->get_pos() : 0;
}

void simh_tape_image_device::device_post_load()
{
	// the tape image file itself isn't part of the state; put the tape back where it was
	if (m_file)
		m_file->set_pos(m_saved_pos);
}

//////////////////////////////////////////////////////////////////////////////
