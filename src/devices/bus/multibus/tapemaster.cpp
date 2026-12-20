// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo

/*
    Ciprico (earlier Computer Products Corporation) Tapemaster half-inch tape
    controller, Multibus.  Sun's 370-0167, "tm" in the Sun kernel and "mt" in
    the boot PROMs.

    From the Tapemaster Product Specification 21010011 (July 1983, "S") and
    the schematic, rev C-1 (sheet numbers below).

    An 8089 I/O processor runs the board from 8K of EPROM and 16K of RAM.
    The host sees two write-only I/O addresses: the even one is the 8089's
    channel attention, the odd one resets the board.  Everything else goes
    through control blocks in memory.  A command code is the address of its
    routine in the jump table at the start of the EPROM.

    The first channel attention after a reset makes the 8089 read six bytes
    from FFFF6.  Until it has, the board puts its jumpers on A19-A4 instead
    of the 8089's address (sheet 1).

    8089 local space (sheet 3):

    0000-3fff  EPROM, 8K
    4000-7fff  read registers, even bytes
               0 status 1: the drive's status lines
               2 status 2: board status
               4 status 3: drive pulses, captured; DRQ; diagnostic jumper
               6 FIFO
               8 byte counter, inverted, 16 bits
    8000-bfff  write registers
               0 byte counter, 16 bits
               2 tape command
               4 tape function and address
               6 clear status and FIFO
               8 data control
               a A23-A20
               c set last word
               e clear last word
    c000-ffff  RAM

    The FIFO is 64 bytes deep.  DRQ is "a byte to read" on a read and "room
    for a byte" otherwise; the external terminate input is any of the four
    errors in status 2.

    Sun's settings: startup address 0x1106 (TM_SCPADDR in sundev/tmreg.h) and
    I/O address 0xa0.

    Inferred:
    - The length of the tape time-out (its capacitor has no value on the
      schematic).
    - With the bus time-out jumper out, as it left the factory, a memory
      cycle nobody answers hangs the board.  Here it reads FFFF and goes on.
    - The board decodes only eight I/O address bits unless jumpered for 16;
      here it answers once, below 0x100.

    Not modelled: parity on the drive cable, bus lock, and a second drive.
*/

#include "emu.h"
#include "tapemaster.h"

#define LOG_REG   (1U << 1)
#define LOG_HOST  (1U << 2)

#define VERBOSE 0
#include "logmacro.h"

namespace {

INPUT_PORTS_START(multibus_tapemaster)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "I/O address")
	PORT_CONFSETTING(0x00, "0xa0 (tm0)")
	PORT_CONFSETTING(0x01, "0xa2 (tm1)")
	PORT_CONFNAME(0x02, 0x00, "Startup address")
	PORT_CONFSETTING(0x00, "0x01106 (Sun)")
	PORT_CONFSETTING(0x02, "0x0fff6 (factory)")
	PORT_CONFNAME(0x04, 0x00, "Bus time-out (jumper 57-58)")
	PORT_CONFSETTING(0x00, DEF_STR(Off))
	PORT_CONFSETTING(0x04, DEF_STR(On))
	PORT_CONFNAME(0x08, 0x00, "Diagnostics (jumper 59-60)")
	PORT_CONFSETTING(0x00, DEF_STR(Off))
	PORT_CONFSETTING(0x08, DEF_STR(On))
	PORT_CONFNAME(0x70, 0x30, "Interrupt")
	PORT_CONFSETTING(0x00, "INT0")
	PORT_CONFSETTING(0x10, "INT1")
	PORT_CONFSETTING(0x20, "INT2")
	PORT_CONFSETTING(0x30, "INT3")
	PORT_CONFSETTING(0x40, "INT4")
	PORT_CONFSETTING(0x50, "INT5")
	PORT_CONFSETTING(0x60, "INT6")
	PORT_CONFSETTING(0x70, "INT7")
INPUT_PORTS_END

ROM_START(multibus_tapemaster)
	ROM_REGION16_LE(0x2000, "prom", 0)
	ROM_LOAD16_BYTE("tapemaster_even.bin", 0x0000, 0x1000, CRC(2b71e02e) SHA1(c929063061010bb896713a4d9d8c049e57cc5703))
	ROM_LOAD16_BYTE("tapemaster_odd.bin",  0x0001, 0x1000, CRC(f9327ba0) SHA1(683514e090d31d94c28d854c26dab7071476d358))
ROM_END

} // anonymous namespace

DEFINE_DEVICE_TYPE(MULTIBUS_TAPEMASTER, multibus_tapemaster_device, "multibus_tapemaster", "Ciprico Tapemaster Tape Controller")

multibus_tapemaster_device::multibus_tapemaster_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MULTIBUS_TAPEMASTER, tag, owner, clock)
	, device_multibus_interface(mconfig, *this)
	, m_iop(*this, "iop")
	, m_tape(*this, "tape")
	, m_config(*this, "CONFIG")
	, m_attention_timer(nullptr)
	, m_reset_timer(nullptr)
	, m_tape_timer(nullptr)
	, m_installed(false)
	, m_level(3)
	, m_scp(0x01106)
	, m_startup(true)
	, m_page(0)
	, m_fifo{}
	, m_fifo_head(0)
	, m_fifo_count(0)
	, m_counter(0)
	, m_last_word(false)
	, m_command(0)
	, m_function(0)
	, m_data_control(0)
	, m_capture(0)
	, m_memory_timeout(false)
	, m_tape_timeout(false)
	, m_read_overflow(false)
	, m_write_underflow(false)
	, m_tape_trigger(false)
{
}

tiny_rom_entry const *multibus_tapemaster_device::device_rom_region() const
{
	return ROM_NAME(multibus_tapemaster);
}

ioport_constructor multibus_tapemaster_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(multibus_tapemaster);
}

void multibus_tapemaster_device::device_add_mconfig(machine_config &config)
{
	I8089(config, m_iop, XTAL(15'000'000) / 3);
	m_iop->set_data_width(16);
	m_iop->set_addrmap(AS_PROGRAM, &multibus_tapemaster_device::iop_mem_map);
	m_iop->set_addrmap(AS_IO, &multibus_tapemaster_device::iop_io_map);
	m_iop->sintr1().set(FUNC(multibus_tapemaster_device::int_out));

	PERTEC_TAPE(config, m_tape);
	m_tape->read_strobe().set(FUNC(multibus_tapemaster_device::tape_read_strobe));
	m_tape->write_strobe().set(FUNC(multibus_tapemaster_device::tape_write_strobe));
	m_tape->last_word().set(FUNC(multibus_tapemaster_device::tape_last_word));
	m_tape->filemark().set([this] (int state) { if (state) m_capture |= 0x01; });
	m_tape->hard_error().set([this] (int state) { if (state) m_capture |= 0x08; });
}

void multibus_tapemaster_device::iop_mem_map(address_map &map)
{
	map(0x00000, 0xfffff).rw(FUNC(multibus_tapemaster_device::mem_r), FUNC(multibus_tapemaster_device::mem_w));
}

void multibus_tapemaster_device::iop_io_map(address_map &map)
{
	map(0x0000, 0x1fff).mirror(0x2000).rom().region("prom", 0);
	map(0x4000, 0x400f).mirror(0x3ff0).rw(FUNC(multibus_tapemaster_device::reg_r), FUNC(multibus_tapemaster_device::fifo_w));
	map(0x8000, 0x800f).mirror(0x3ff0).w(FUNC(multibus_tapemaster_device::reg_w));
	map(0xc000, 0xffff).ram();
}

void multibus_tapemaster_device::device_start()
{
	m_bus->space(AS_PROGRAM).specific(m_mem);

	m_attention_timer = timer_alloc(FUNC(multibus_tapemaster_device::attention), this);
	m_reset_timer = timer_alloc(FUNC(multibus_tapemaster_device::software_reset), this);
	m_tape_timer = timer_alloc(FUNC(multibus_tapemaster_device::tape_timeout), this);

	save_item(NAME(m_level));
	save_item(NAME(m_scp));
	save_item(NAME(m_startup));
	save_item(NAME(m_page));
	save_item(NAME(m_fifo));
	save_item(NAME(m_fifo_head));
	save_item(NAME(m_fifo_count));
	save_item(NAME(m_counter));
	save_item(NAME(m_last_word));
	save_item(NAME(m_command));
	save_item(NAME(m_function));
	save_item(NAME(m_data_control));
	save_item(NAME(m_capture));
	save_item(NAME(m_memory_timeout));
	save_item(NAME(m_tape_timeout));
	save_item(NAME(m_read_overflow));
	save_item(NAME(m_write_underflow));
	save_item(NAME(m_tape_trigger));
}

void multibus_tapemaster_device::device_reset()
{
	// drop the request before the interrupt jumper is read again
	int_out(0);

	u32 const config = m_config->read();
	m_scp = BIT(config, 1) ? 0x0fff6 : 0x01106;
	m_level = BIT(config, 4, 3);
	if (!m_installed)
	{
		offs_t const base = BIT(config, 0) ? 0xa2 : 0xa0;
		address_space &io = m_bus->space(AS_IO);
		io.install_write_handler(base, base + 1, emu::rw_delegate(*this, FUNC(multibus_tapemaster_device::channel_attention_w)), 0x00ff);
		io.install_write_handler(base, base + 1, emu::rw_delegate(*this, FUNC(multibus_tapemaster_device::software_reset_w)), 0xff00);
		m_installed = true;
	}

	board_reset();
}

// what RESIN/ clears, apart from the 8089
void multibus_tapemaster_device::board_reset()
{
	m_startup = true;
	m_page = 0;
	command_w(0);
	data_control_w(0);
}

void multibus_tapemaster_device::int_out(int state)
{
	int_w(m_level, state ? 0 : 1);
}

/*
    Host side.  Both go through timers so that a reset and the attention
    after it reach the 8089 in order.
*/

void multibus_tapemaster_device::channel_attention_w(u8 data)
{
	LOGMASKED(LOG_HOST, "channel attention\n");
	m_attention_timer->adjust(attotime::zero);
}

void multibus_tapemaster_device::software_reset_w(u8 data)
{
	LOGMASKED(LOG_HOST, "software reset\n");
	m_attention_timer->adjust(attotime::never);
	m_reset_timer->adjust(attotime::zero);
}

TIMER_CALLBACK_MEMBER(multibus_tapemaster_device::attention)
{
	m_iop->ca_w(1);
	m_iop->ca_w(0);
}

TIMER_CALLBACK_MEMBER(multibus_tapemaster_device::software_reset)
{
	m_iop->reset();
	int_out(0);
	board_reset();
}

/*
    The 8089's system space is the Multibus.
*/

void multibus_tapemaster_device::no_acknowledge(offs_t address)
{
	logerror("no acknowledge from memory at %06x\n", address);
	if (BIT(m_config->read(), 2))
	{
		m_memory_timeout = true;
		update_lines();
	}
}

u16 multibus_tapemaster_device::mem_r(offs_t offset, u16 mem_mask)
{
	if (machine().side_effects_disabled())
		return 0xffff;

	offs_t address = offset << 1;
	if (m_startup)
	{
		address = (m_scp & 0xffff0) | (address & 0x0000f);
		if ((address & 0x0000e) == 0x0000a)
			m_startup = false;
	}
	address |= offs_t(m_page) << 20;

	auto const [data, flags] = m_mem.read_word_flags(address, mem_mask);
	if (flags & multibus_device::FLAG_UNMAPPED)
	{
		no_acknowledge(address);
		return 0xffff;
	}
	return data;
}

void multibus_tapemaster_device::mem_w(offs_t offset, u16 data, u16 mem_mask)
{
	offs_t const address = (offs_t(m_page) << 20) | (offset << 1);
	if (m_mem.write_word_flags(address, data, mem_mask) & multibus_device::FLAG_UNMAPPED)
		no_acknowledge(address);
}

/*
    Registers
*/

u16 multibus_tapemaster_device::reg_r(offs_t offset, u16 mem_mask)
{
	// the decoder for these wants A0 low (U27)
	if (!ACCESSING_BITS_0_7)
		return 0xffff;

	u8 data = 0xff;
	switch (offset)
	{
	case 0: // status 1 (U25)
		data = 0;
		if (selected())
		{
			data |= m_tape->write_protect_r() ? 0x40 : 0;
			data |= m_tape->ready_r() ? 0x20 : 0;
			data |= m_tape->rewinding_r() ? 0x10 : 0;
			data |= m_tape->online_r() ? 0x08 : 0;
			data |= m_tape->load_point_r() ? 0x04 : 0;
			data |= m_tape->formatter_busy_r() ? 0x02 : 0;
			data |= m_tape->data_busy_r() ? 0x01 : 0;
		}
		break;

	case 1: // status 2 (U17)
		data = (m_data_control & DC_INITIALIZED) ? 0x80 : 0;
		data |= m_tape_timeout ? 0x20 : 0;
		data |= m_memory_timeout ? 0x10 : 0;
		data |= m_read_overflow ? 0x08 : 0;
		data |= m_write_underflow ? 0x04 : 0;
		data |= m_last_word ? 0x02 : 0;
		data |= (m_tape_timeout || m_memory_timeout || m_read_overflow || m_write_underflow) ? 0x01 : 0;
		break;

	case 2: // status 3 (U26)
		if (!machine().side_effects_disabled() && selected() && m_tape->end_of_tape_r())
			m_capture |= 0x02;
		data = 0x30 | m_capture;
		data |= BIT(m_config->read(), 3) ? 0 : 0x80;
		data |= (m_data_control & DC_READ) ? (m_fifo_count ? 0x40 : 0) : (m_fifo_count < FIFO_SIZE ? 0x40 : 0);
		break;

	case 3:
		if (m_data_control & DC_READ)
		{
			if (machine().side_effects_disabled())
				data = m_fifo[m_fifo_head];
			else
				data = fifo_pop();
		}
		break;

	case 4: // an inverting buffer
		return ~m_counter;
	}

	return 0xff00 | data;
}

// the FIFO strobe doesn't look at the direction of the cycle
void multibus_tapemaster_device::fifo_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (offset == 3 && ACCESSING_BITS_0_7 && !(m_data_control & DC_READ))
		fifo_push(data);
}

void multibus_tapemaster_device::reg_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (offset)
		LOGMASKED(LOG_REG, "write register %x = %04x\n", offset << 1, data & mem_mask);

	switch (offset)
	{
	case 0:
		COMBINE_DATA(&m_counter);
		break;

	case 1:
		command_w(data & 0x3f);
		break;

	case 2:
		m_function = data;
		break;

	case 3:
		clear_status();
		break;

	case 4:
		data_control_w(data & 0x3f);
		break;

	case 5:
		m_page = data & 0x0f;
		break;

	case 6:
		m_last_word = true;
		break;

	case 7:
		m_last_word = false;
		break;
	}
}

void multibus_tapemaster_device::command_w(u8 data)
{
	u8 const rising = data & ~m_command;
	u8 const falling = m_command & ~data;
	m_command = data;

	m_tape->enable_w((data & TC_FORMATTER) ? 1 : 0);
	if (selected())
	{
		if (rising & TC_REWIND)
			m_tape->rewind();
		if (rising & TC_UNLOAD)
			m_tape->unload();
		if (falling & TC_GO)
			m_tape->go(m_function & 0x1f);
	}
	update_lines();
}

void multibus_tapemaster_device::data_control_w(u8 data)
{
	m_data_control = data;
	m_tape_timeout = false;
	if (!(data & DC_TIMEOUT_EN))
		m_tape_timer->adjust(attotime::never);
	if (!(data & DC_READ))
		m_read_overflow = false;
	if (!(data & DC_WRITE))
		m_write_underflow = false;
	update_lines();
}

void multibus_tapemaster_device::clear_status()
{
	m_capture = 0;
	m_memory_timeout = false;
	m_fifo_head = 0;
	m_fifo_count = 0;
	update_lines();
}

/*
    FIFO, byte counter and the lines to the 8089
*/

void multibus_tapemaster_device::fifo_push(u8 data)
{
	if (m_fifo_count < FIFO_SIZE)
	{
		m_fifo[(m_fifo_head + m_fifo_count) % FIFO_SIZE] = data;
		m_fifo_count++;
	}
	update_lines();
}

u8 multibus_tapemaster_device::fifo_pop()
{
	u8 const data = m_fifo[m_fifo_head];
	if (m_fifo_count)
	{
		m_fifo_head = (m_fifo_head + 1) % FIFO_SIZE;
		m_fifo_count--;
	}
	update_lines();
	return data;
}

void multibus_tapemaster_device::count_byte()
{
	// the borrow out of the top stage sets last word (sheet 6)
	if (m_counter-- == 0)
		m_last_word = true;
}

void multibus_tapemaster_device::update_lines()
{
	bool const drq = (m_data_control & DC_READ) ? (m_fifo_count != 0) : (m_fifo_count < FIFO_SIZE);

	// DRQ or the initiate command going active starts the tape time-out over
	bool const trigger = drq || (m_command & TC_GO);
	if (trigger && !m_tape_trigger && (m_data_control & DC_TIMEOUT_EN))
		m_tape_timer->adjust(attotime::from_msec(4));
	m_tape_trigger = trigger;

	m_iop->drq1_w(drq ? 1 : 0);
	m_iop->ext1_w((m_tape_timeout || m_memory_timeout || m_read_overflow || m_write_underflow) ? 1 : 0);
}

TIMER_CALLBACK_MEMBER(multibus_tapemaster_device::tape_timeout)
{
	m_tape_timeout = true;
	update_lines();
}

/*
    Drive
*/

void multibus_tapemaster_device::tape_read_strobe(u8 data)
{
	if (!(m_data_control & DC_READ))
		return;

	count_byte();
	if (m_fifo_count == FIFO_SIZE)
		m_read_overflow = true;
	fifo_push(data);
}

u8 multibus_tapemaster_device::tape_write_strobe()
{
	if (!(m_data_control & DC_WRITE))
		return 0;

	count_byte();
	if (!m_fifo_count)
		m_write_underflow = true;
	return fifo_pop();
}

int multibus_tapemaster_device::tape_last_word() const
{
	return (m_last_word && (m_data_control & DC_LAST_WORD_EN)) ? 1 : 0;
}
