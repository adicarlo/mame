// license:BSD-3-Clause
// copyright-holders:Mietek Bak

#ifndef MAME_IMAGEDEV_SIMH_TAPE_IMAGE_H
#define MAME_IMAGEDEV_SIMH_TAPE_IMAGE_H

#pragma once

#include "magtape.h"

#include "util/simh_tape_file.h"

DECLARE_DEVICE_TYPE(SIMH_TAPE_IMAGE, simh_tape_image_device);

//////////////////////////////////////////////////////////////////////////////

class simh_tape_image_device : public microtape_image_device
{
public:
	// construction
	simh_tape_image_device(const machine_config &config, const char *tag, device_t *owner, u32 clock = 0);

	// device_image_interface implementation
	virtual const char *image_interface() const noexcept override { return m_interface; }
	virtual const char *file_extensions() const noexcept override { return "tap"; }
	virtual const char *image_type_name() const noexcept override { return "tape"; }
	virtual const char *image_brief_type_name() const noexcept override { return "tap"; }
	virtual std::pair<std::error_condition, std::string> call_load() override;
	virtual std::pair<std::error_condition, std::string> call_create(int format_type, util::option_resolution *format_options) override;
	virtual void call_unload() override;

	// miscellaneous
	void set_interface(const char *interface) { m_interface = interface; }

	// The drive says how long the tape is: it is given the length of the image (how much is recorded) and returns the
	// capacity of the cartridge or reel that would be on, in the same units (bytes of image file).
	typedef device_delegate<u64 (u64 image_size)> capacity_delegate;
	template <typename... T> void set_capacity_callback(T &&... args) { m_capacity_cb.set(std::forward<T>(args)...); }
	simh_tape_file *get_file() const { return m_file.get(); }

protected:
	// construction
	simh_tape_image_device(const machine_config &config, device_type type, const char *tag, device_t *owner, u32 clock);

	// device_t implementation
	virtual void device_config_complete() override;
	virtual void device_start() override ATTR_COLD;
	virtual void device_stop() override ATTR_COLD;
	virtual void device_pre_save() override;
	virtual void device_post_load() override;

	// state
	std::unique_ptr<simh_tape_file> m_file; // tape image file
	u64 tape_capacity(u64 image_size) const;

	const char *m_interface; // image interface
	capacity_delegate m_capacity_cb; // asks the drive for the length of the tape
	u64 m_saved_pos; // tape position, as of the last save state
};

//////////////////////////////////////////////////////////////////////////////

#endif // MAME_IMAGEDEV_SIMH_TAPE_IMAGE_H
