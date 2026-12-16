// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
#ifndef MAME_MACHINE_XYLOGICS_IOPB_H
#define MAME_MACHINE_XYLOGICS_IOPB_H

#pragma once

// What the Xylogics Multibus controllers have in common: six byte registers
// and chains of commands in memory.  The commands are the controller's, the
// bus side (register decode, DMA cycles and the interrupt) is the board's.
class xylogics_iopb_device_base : public device_t
{
protected:
	// IOPB word 0, low byte
	enum comm_mask : u16
	{
		COMM_AUD  = 0x0080,
		COMM_RELO = 0x0040,
		COMM_CHEN = 0x0020,
		COMM_IEN  = 0x0010
	};

	xylogics_iopb_device_base(
			machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock,
			unsigned words, unsigned next, u8 ctype);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// the six registers, in the manuals' (Multibus) numbering
	u8 reg_r(offs_t offset);
	void reg_w(offs_t offset, u8 data);

	// the board's bus side: a DMA cycle (false on a bus error) and the
	// interrupt request
	virtual bool dma_read(u32 a, u16 &data, u16 mem_mask = 0xffff) = 0;
	virtual bool dma_write(u32 a, u16 data, u16 mem_mask = 0xffff) = 0;
	virtual void irq_out(bool state) = 0;

	// run the command in m_cur, and call complete() now or later
	virtual void execute() = 0;
	void complete(u8 code, attotime const &delay = attotime::zero);

	virtual bool drive_ready() = 0;                         // for the CSR
	virtual bool is_error(u8 code) const { return code; }   // ends the chain
	virtual bool interrupt_each() const { return false; }   // at every IOPB of a chain
	virtual void controller_reset();

	// write back the IOPB except for the status word
	virtual bool iopb_store() = 0;
	bool iopb_store_word(unsigned word);

	u32 physical(u16 reloc, u16 addr) const;

	bool m_addr24;          // the addressing jumper: 24-bit, else 20-bit
	u16 m_cur[12];          // the IOPB being run
	bool m_go_pending;      // GO came with an interrupt still pending

private:
	u8 csr_r();
	void csr_w(u8 data);
	TIMER_CALLBACK_MEMBER(start);
	TIMER_CALLBACK_MEMBER(finish);
	void bus_error();
	void update_irq();

	unsigned const m_words; // IOPB length
	unsigned const m_next;  // which word has the next one's address
	u8 const m_ctype;

	emu_timer *m_start_timer;
	emu_timer *m_finish_timer;

	u16 m_reloc;            // the IOPB address registers
	u16 m_addr;
	u8 m_csr;
	u16 m_iopb_reloc;       // address of the IOPB being run
	u16 m_iopb;
	u8 m_code;              // its completion code
	bool m_irq;
};

#endif // MAME_MACHINE_XYLOGICS_IOPB_H
