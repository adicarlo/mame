// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/*
 * Sun-2 memory expansion boards (Sun's "2051") for the VME Sun-2s.  The
 * CPU board carries 1, 2 or 4 MB; one of these in slot 2 adds up to 4 MB
 * more, 8 MB being all a Sun-2 addresses.
 *
 *         2/50      2/130, 2/160
 *   0 MB  501-1079
 *   1 MB  501-1020  501-1070
 *   2 MB  501-1046  501-1096
 *   3 MB  501-1067  501-1071
 *   4 MB  501-1047  501-1097
 *
 * (Cardcage Slot Assignments and Backplane Configuration Procedures,
 * revision A, 29 September 1988, tables 4-1 and 4-3 and their notes.)
 *
 * The board takes a VME slot, with connectors P1 (VME), P2 and P3, but its
 * memory is not on VME: the CPU board's memory bus runs across P2 and the
 * CPU board makes the RAS, CAS, write and parity signals for both boards
 * (Sun-2/50 Engineering Manual, 3.12.1 and 3.15.2).  So nothing here
 * answers on the bus; the machine reads megabytes() and treats the memory
 * as its own.
 *
 * The board also has connectors for a second, smaller board mounted on it
 * ("piggy-backed"), which is how a two-slot 2/50 gets a VME peripheral at
 * all: the Sun VME SCSI controller (501-1045) or the Sky floating point
 * processor (370-1029).  The piggy-backed board is an ordinary VME device
 * using the memory board's P1 connector.  Sun sold the 0 MB board with
 * each already fitted (501-1147 with SCSI, 501-1148 with the Sky board),
 * and either goes on any of the 2/50's others too.  The 2/130 and 2/160
 * boards have no connectors for it (Field Engineer Handbook 800-4006-04,
 * MEM-8); the machine takes its options away.
 *
 * Not modelled: the Sky board; the jumpers that say which megabytes the
 * board answers for (J2200, J2201; the machine places it after the CPU
 * board's memory) and that pass the VME bus grant and interrupt
 * acknowledge chains (J2100).
 */

#include "emu.h"
#include "sun2_mem.h"

#include "sun_sc.h"


static void sun2_piggyback_cards(device_slot_interface &device)
{
	device.option_add("sun_sc", VME_SUN_SC);
}


sun2_piggyback_slot_device::sun2_piggyback_slot_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN2_PIGGYBACK_SLOT, tag, owner, clock)
	, device_single_card_slot_interface<device_vme_card_interface>(mconfig, *this)
{
}

// the bus is the one the memory board's own slot is on
void sun2_piggyback_slot_device::device_config_complete()
{
	device_vme_card_interface *const card = get_card_device();
	device_t *const slot = owner() ? owner()->owner() : nullptr;
	vme_bus_device *const bus = slot ? dynamic_cast<vme_bus_device *>(slot->owner()) : nullptr;
	if (card && bus)
		card->set_bus(*bus);
}


vme_sun2_mem_device_base::vme_sun2_mem_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned megabytes)
	: device_t(mconfig, type, tag, owner, clock)
	, device_vme_card_interface(mconfig, *this)
	, m_megabytes(megabytes)
{
}

void vme_sun2_mem_device_base::device_add_mconfig(machine_config &config)
{
	SUN2_PIGGYBACK_SLOT(config, "piggy", sun2_piggyback_cards, nullptr);
}


namespace {

class vme_sun2_mem0_device : public vme_sun2_mem_device_base
{
public:
	vme_sun2_mem0_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun2_mem_device_base(mconfig, VME_SUN2_MEM0, tag, owner, clock, 0)
	{
	}
};

class vme_sun2_mem1_device : public vme_sun2_mem_device_base
{
public:
	vme_sun2_mem1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun2_mem_device_base(mconfig, VME_SUN2_MEM1, tag, owner, clock, 1)
	{
	}
};

class vme_sun2_mem2_device : public vme_sun2_mem_device_base
{
public:
	vme_sun2_mem2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun2_mem_device_base(mconfig, VME_SUN2_MEM2, tag, owner, clock, 2)
	{
	}
};

class vme_sun2_mem3_device : public vme_sun2_mem_device_base
{
public:
	vme_sun2_mem3_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun2_mem_device_base(mconfig, VME_SUN2_MEM3, tag, owner, clock, 3)
	{
	}
};

class vme_sun2_mem4_device : public vme_sun2_mem_device_base
{
public:
	vme_sun2_mem4_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: vme_sun2_mem_device_base(mconfig, VME_SUN2_MEM4, tag, owner, clock, 4)
	{
	}
};

} // anonymous namespace

DEFINE_DEVICE_TYPE(SUN2_PIGGYBACK_SLOT, sun2_piggyback_slot_device, "sun2_piggyback", "Sun-2 memory expansion board piggy-back position")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN2_MEM0, vme_sun2_mem_device_base, vme_sun2_mem0_device, "vme_sun2_mem0", "Sun-2 Memory Expansion, 0 MB (501-1079)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN2_MEM1, vme_sun2_mem_device_base, vme_sun2_mem1_device, "vme_sun2_mem1", "Sun-2 Memory Expansion, 1 MB (501-1020, 501-1070)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN2_MEM2, vme_sun2_mem_device_base, vme_sun2_mem2_device, "vme_sun2_mem2", "Sun-2 Memory Expansion, 2 MB (501-1046, 501-1096)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN2_MEM3, vme_sun2_mem_device_base, vme_sun2_mem3_device, "vme_sun2_mem3", "Sun-2 Memory Expansion, 3 MB (501-1067, 501-1071)")
DEFINE_DEVICE_TYPE_PRIVATE(VME_SUN2_MEM4, vme_sun2_mem_device_base, vme_sun2_mem4_device, "vme_sun2_mem4", "Sun-2 Memory Expansion, 4 MB (501-1047, 501-1097)")
