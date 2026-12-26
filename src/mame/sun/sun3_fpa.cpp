// license:BSD-3-Clause
// copyright-holders:Adam Di Carlo
/***************************************************************************

    Sun-3 Floating Point Accelerator (501-1105)

    A private-bus (P2) board for the Sun-3/1xx and 3/2xx: a microcoded
    sequencer around a Weitek WTL1164 multiplier and WTL1165 ALU, with
    a 4K x 72 microstore and a 4K x 24 map loaded by SunOS's
    fpa_download at boot, and a 2K x 64 register RAM holding 32
    contexts of 32 registers and, from 0x400, the constants.  The CPU
    reaches it at virtual 0xE0000000 (the CPU board decodes it and
    bypasses the MMU, see sun3.cpp); it has no interrupts and reports
    every error as a bus error.

    This is a model at the level of the instructions the manual
    describes; the microcode is stored and read back but not run.  An
    instruction is done as soon as its last access arrives, so the pipe
    only ever holds an instruction waiting for its second access, or
    one that failed (a Weitek error hangs the pipe with the instruction
    still in it) and the one accepted behind it.

    Sources: Sun Floating Point Accelerator User's Manual, 800-1378-05
    (UM); Weitek WTL1164/WTL1165 data sheet, July 1986 (DS).  Printed
    page numbers.

    The transcendentals aren't documented; they follow the results
    fpaversion expects, bit for bit (see fpa_math).

    Not done yet: FPA+.

***************************************************************************/

#include "emu.h"
#include "sun3_fpa.h"

#include "softfloat3/source/include/softfloat.h"

#define LOG_UNIMPL  (1U << 1)
#define LOG_HANG    (1U << 2)

#define VERBOSE (LOG_UNIMPL)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(SUN3_FPA, sun3_fpa_device, "sun3_fpa", "Sun-3 Floating Point Accelerator")

namespace {

// control registers, offsets from 0xE0000000 (UM pp.53-60)
enum : offs_t
{
	FPA_STATE       = 0xf10,
	FPA_IMASK       = 0xf14,
	FPA_LOAD_PTR    = 0xf18,
	FPA_IERR        = 0xf1c,
	FPA_PIPE_ACT_INS= 0xf20,
	FPA_PIPE_NXT_INS= 0xf24,
	FPA_PIPE_ACT_D1 = 0xf28,
	FPA_PIPE_ACT_D2 = 0xf2c,
	FPA_PIPE_NXT_D1 = 0xf30,
	FPA_PIPE_NXT_D2 = 0xf34,
	FPA_MODE_S      = 0xf38,
	FPA_WSTATUS_S   = 0xf3c,
	FPA_PIPE_STATUS = 0xf48,
	FPA_PIPE_STATUS_S = 0xf68,
	FPA_READ_REG    = 0xf60,
	FPA_REG_UST_ADDR= 0xf64,
	FPA_WLWF        = 0xf6c,
	FPA_HARD_CLEAR  = 0xf80,
	FPA_CLEAR_PIPE  = 0xf84,
	FPA_MODE_C      = 0xfb8,
	FPA_WSTATUS_C   = 0xfbc,
	FPA_LD_RAM      = 0xfc0
};

// STATE (UM p.54): bits 4:0 the context, 6 lets the load pointer reach
// the register RAM, 7 lets LD_RAM reach the microstore and map and stops
// the microcoded instructions.  Bit 5 reads back as bit 7.
constexpr u32 STATE_ACCESS = 0x40;
constexpr u32 STATE_LOAD = 0x80;

// IERR (UM p.53), bits 23:16, the cause of an immediate error
constexpr u32 IERR_NON32 = 1U << 16;
constexpr u32 IERR_PROTECTION = 1U << 17;
constexpr u32 IERR_ILLEGAL_ACCESS = 1U << 18;
constexpr u32 IERR_EXEC_UCODE = 1U << 19;
constexpr u32 IERR_ILLEGAL_SEQ = 1U << 20;
constexpr u32 IERR_HUNG_PIPE = 1U << 21;
constexpr u32 IERR_RETRY = 1U << 22;
constexpr u32 IERR_ILLEGAL_CTL = 1U << 23;

// PIPE_x_INS (UM p.55): bits 28:18 and 12:2 hold address bits 12:2 of the
// first and second access; bits 31 and 15 are 0 for a valid half
constexpr u32 PIPE_EMPTY = 0x80008000;

// PIPE_STATUS (UM p.57), bits 23:16
constexpr u32 PIPE_STABLE = 1U << 16;
constexpr u32 PIPE_HUNG = 1U << 17;
constexpr u32 PIPE_WAIT_PIPE = 1U << 18;
constexpr u32 PIPE_WAIT_UCODE = 1U << 19;
constexpr u32 PIPE_ACT_V1 = 1U << 20;

// WSTATUS (UM p.56): 15 no Weitek error (0 = error), 14 unimplemented
// instruction, 13 valid (0 after power-up and CLEAR_PIPE), 11:8 the raw
// Weitek status, 4:0 the status decoded as 68020 condition codes
constexpr u32 WSTATUS_NO_ERROR = 1U << 15;
constexpr u32 WSTATUS_UNIMPL = 1U << 14;
constexpr u32 WSTATUS_VALID = 1U << 13;

// Weitek status codes, S3:0 (DS p.15)
enum : unsigned
{
	ST_ZERO = 0x0,          // or compare: equal
	ST_INF = 0x1,           // or compare: less
	ST_FINITE = 0x2,        // or compare: greater
	ST_INEXACT = 0x3,
	ST_OVERFLOW = 0x5,
	ST_UNDERFLOW = 0x6,     // exact, the result is denormal
	ST_UNDERFLOW_INEXACT = 0x7,
	ST_A_DENORMAL = 0x8,
	ST_B_DENORMAL = 0x9,
	ST_AB_DENORMAL = 0xa,
	ST_DIVIDE_BY_ZERO = 0xb,
	ST_A_NAN = 0xc,
	ST_B_NAN = 0xd,
	ST_AB_NAN = 0xe,
	ST_INVALID = 0xf,       // or compare: unordered
	ST_UNDEFINED = 0x10     // not a Weitek code: a function the chips don't have
};

// IEEE operands, single precision in the low 32 bits
u64 sign_bit(bool dp) { return dp ? 0x8000000000000000U : 0x80000000U; }
u64 magnitude(bool dp, u64 v) { return v & (sign_bit(dp) - 1); }
u64 exp_bits(bool dp) { return dp ? 0x7ff0000000000000U : 0x7f800000U; }
bool is_nan(bool dp, u64 v) { return magnitude(dp, v) > exp_bits(dp); }
bool is_inf(bool dp, u64 v) { return magnitude(dp, v) == exp_bits(dp); }
bool is_zero(bool dp, u64 v) { return magnitude(dp, v) == 0; }
bool is_denormal(bool dp, u64 v) { return !(v & exp_bits(dp)) && !is_zero(dp, v); }
u64 negate(bool dp, u64 v) { return v ^ sign_bit(dp); }

u64 f_add(bool dp, u64 a, u64 b) { return dp ? f64_add(float64_t{ a }, float64_t{ b }).v : f32_add(float32_t{ u32(a) }, float32_t{ u32(b) }).v; }
u64 f_sub(bool dp, u64 a, u64 b) { return dp ? f64_sub(float64_t{ a }, float64_t{ b }).v : f32_sub(float32_t{ u32(a) }, float32_t{ u32(b) }).v; }
u64 f_mul(bool dp, u64 a, u64 b) { return dp ? f64_mul(float64_t{ a }, float64_t{ b }).v : f32_mul(float32_t{ u32(a) }, float32_t{ u32(b) }).v; }
u64 f_div(bool dp, u64 a, u64 b) { return dp ? f64_div(float64_t{ a }, float64_t{ b }).v : f32_div(float32_t{ u32(a) }, float32_t{ u32(b) }).v; }
bool f_eq(bool dp, u64 a, u64 b) { return dp ? f64_eq(float64_t{ a }, float64_t{ b }) : f32_eq(float32_t{ u32(a) }, float32_t{ u32(b) }); }
bool f_lt(bool dp, u64 a, u64 b) { return dp ? f64_lt_quiet(float64_t{ a }, float64_t{ b }) : f32_lt_quiet(float32_t{ u32(a) }, float32_t{ u32(b) }); }

// the status of an arithmetic result from softfloat's flags (DS p.15;
// tininess is judged after rounding, DS p.31, as softfloat does by default)
unsigned result_status(bool dp, u64 r)
{
	u8 const flags = softfloat_exceptionFlags;
	if (flags & softfloat_flag_invalid)
		return ST_INVALID;
	if (flags & softfloat_flag_infinite)
		return ST_DIVIDE_BY_ZERO;
	if (flags & softfloat_flag_overflow)
		return ST_OVERFLOW;
	if (flags & softfloat_flag_underflow)
		return ST_UNDERFLOW_INEXACT;
	if (is_denormal(dp, r))
		return ST_UNDERFLOW;
	if (flags & softfloat_flag_inexact)
		return ST_INEXACT;
	return is_zero(dp, r) ? ST_ZERO : is_inf(dp, r) ? ST_INF : ST_FINITE;
}

// MODE 3:2 (DS p.12): nearest, toward zero, toward +inf, toward -inf
uint_fast8_t rounding(u32 mode)
{
	static uint_fast8_t const modes[4] = { softfloat_round_near_even, softfloat_round_minMag, softfloat_round_max, softfloat_round_min };
	return modes[BIT(mode, 2, 2)];
}

// sets softfloat's rounding for one operation and clears its flags,
// putting the rounding mode back afterwards for softfloat's other users
class softfloat_scope
{
public:
	softfloat_scope(uint_fast8_t mode) : m_saved(softfloat_roundingMode)
	{
		softfloat_roundingMode = mode;
		softfloat_exceptionFlags = 0;
	}
	~softfloat_scope() { softfloat_roundingMode = m_saved; }

private:
	uint_fast8_t m_saved;
};

// registers hold a single precision value in their ms word (UM p.18)
u64 get(u64 r, bool dp) { return dp ? r : (r >> 32); }
void put(u64 &r, bool dp, u64 v) { r = dp ? v : ((r & 0xffffffffU) | (v << 32)); }

bool is_compare(unsigned op) { return (op == 16) || (op == 18) || (op == 20); }

// The microcoded functions (sin, cos, atan, exp, exp-1, ln, ln(1+x), sqrt)
// in the operand precision, from the coefficients SunOS loads into the
// constant RAM (fpa_constants).  The manual gives no algorithms; these are
// the 4.3BSD libm evaluations, fitted step by step to fpaversion's result
// vectors, which it checks bit for bit and which aren't all correctly
// rounded (double sin(2^19 pi), for one, shows a two-part pi/2) [inf].
// Single precision does some steps in double, where the vectors need it
// [inf].  Rounding is to nearest throughout [inf].  A result is a status
// (0 zero, 2 exact, 3 inexact, 4 a bad argument: the destination is left
// alone) and a value.
class fpa_math
{
public:
	struct result { unsigned status; u64 value; };

	static constexpr unsigned BAD = 4;

	fpa_math(u64 const *ram, bool dp) : m_ram(ram), m_dp(dp) { }

	result sin(u64 x) { return trig(x, false); }
	result cos(u64 x) { return trig(x, true); }

	// sine and cosine of one argument; the status is 0 for x = 0, else 3
	// (fpaversion: sincos(0) is 0, not cos(0)'s 2)
	unsigned sincos(u64 x, u64 &s, u64 &c)
	{
		if (trig_bad(x))
			return BAD;
		sincos_parts(x, s, c);
		return is_zero(m_dp, x) ? ST_ZERO : ST_INEXACT;
	}

	result atan(u64 x);
	result exp(u64 x);
	result exp1(u64 x);
	result ln(u64 x);
	result ln1(u64 x);
	result sqrt(u64 x);

private:
	// operations in the operand precision
	u64 add(u64 a, u64 b) const { return f_add(m_dp, a, b); }
	u64 sub(u64 a, u64 b) const { return f_sub(m_dp, a, b); }
	u64 mul(u64 a, u64 b) const { return f_mul(m_dp, a, b); }
	u64 div(u64 a, u64 b) const { return f_div(m_dp, a, b); }
	bool lt(u64 a, u64 b) const { return f_lt(m_dp, a, b); }
	bool le(u64 a, u64 b) const { return m_dp ? f64_le_quiet(float64_t{ a }, float64_t{ b }) : f32_le_quiet(float32_t{ u32(a) }, float32_t{ u32(b) }); }
	u64 abs(u64 a) const { return magnitude(m_dp, a); }
	s32 to_int(u64 a) const { return m_dp ? f64_to_i32(float64_t{ a }, softfloat_round_near_even, false) : f32_to_i32(float32_t{ u32(a) }, softfloat_round_near_even, false); }
	u64 from_int(s32 n) const { return m_dp ? i32_to_f64(n).v : i32_to_f32(n).v; }
	u64 to_dp(u64 a) const { return m_dp ? a : f32_to_f64(float32_t{ u32(a) }).v; }
	u64 from_dp(u64 a) const { return m_dp ? a : f64_to_f32(float64_t{ a }).v; }
	int exponent(u64 a) const { return m_dp ? int(BIT(a, 52, 11)) - 1023 : int(BIT(a, 23, 8)) - 127; }
	u64 pow2(int n) const { return m_dp ? u64(n + 1023) << 52 : u64(n + 127) << 23; }

	// double precision, whatever the operands
	static u64 dadd(u64 a, u64 b) { return f64_add(float64_t{ a }, float64_t{ b }).v; }
	static u64 dsub(u64 a, u64 b) { return f64_sub(float64_t{ a }, float64_t{ b }).v; }
	static u64 dmul(u64 a, u64 b) { return f64_mul(float64_t{ a }, float64_t{ b }).v; }
	static u64 dpow2(int n) { return u64(n + 1023) << 52; }
	static constexpr u64 DONE = 0x3ff0000000000000U;
	static constexpr u64 DHALF = 0x3fe0000000000000U;

	// constant RAM: k(sp, dp) is the entry for this precision, the single
	// precision one in its ms word; ks() a single precision entry used in
	// either precision; kd() a double precision entry
	u64 k(offs_t sp, offs_t dp) const { return get(m_ram[m_dp ? dp : sp], m_dp); }
	u64 ks(offs_t a) const { u64 const v = m_ram[a] >> 32; return m_dp ? f32_to_f64(float32_t{ u32(v) }).v : v; }
	u64 kd(offs_t a) const { return m_ram[a]; }
	u64 one() const { return k(0x40e, 0x60e); }
	u64 half() const { return k(0x40f, 0x60f); }
	u64 mone() const { return k(0x410, 0x610); }
	u64 two() const { return k(0x411, 0x611); }
	u64 loge2a() const { return k(0x5ad, 0x7ad); }
	u64 loge2b() const { return k(0x5ac, 0x7ac); }

	// c[0] + x*(c[1] + x*(...)), the coefficients from consecutive entries
	u64 horner(offs_t sp, offs_t dp, unsigned n, u64 x) const
	{
		offs_t const base = m_dp ? dp : sp;
		u64 r = get(m_ram[base + n - 1], m_dp);
		for (int i = n - 2; i >= 0; i--)
			r = add(mul(r, x), get(m_ram[base + i], m_dp));
		return r;
	}
	u64 horner(offs_t sp, offs_t dp, unsigned nsp, unsigned ndp, u64 x) const { return horner(sp, dp, m_dp ? ndp : nsp, x); }

	// zero results are 0, f(0) = 1 is 2 (exact), the rest 3
	result done(u64 r, u64 x) const
	{
		return { is_zero(m_dp, r) ? ST_ZERO : is_zero(m_dp, x) ? ST_FINITE : ST_INEXACT, r };
	}

	bool trig_bad(u64 x) const { return !le(abs(x), k(0x59d, 0x792)); }
	result trig(u64 x, bool cosine);
	void sincos_parts(u64 x, u64 &s, u64 &c);
	u64 sin_kernel(u64 f) const;
	u64 cos_kernel(u64 f) const;
	void exp_parts(u64 x, s32 &n, u64 &r, u64 &tail) const;
	bool exp_bad(u64 x) const { return !le(abs(x), k(0x5ae, 0x7a3)); }
	bool ln_bad_high(u64 x) const { return !le(x, k(0x58e, 0x78e)); }
	void log_tail(u64 f, u64 &st, u64 &hf) const;
	result log_finish(s32 n, u64 f, u64 const *c) const;

	u64 const *m_ram;
	bool m_dp;
};

// sin and cos: x = n pi/2 + f, always in double with a two-part pi/2, also
// for single precision (single sin(2^19 pi) needs it) [inf]
void fpa_math::sincos_parts(u64 x, u64 &s, u64 &c)
{
	u64 const xd = to_dp(x);
	s32 const n = f64_to_i32(float64_t{ dmul(xd, kd(0x78f)) }, softfloat_round_near_even, false);
	u64 const nd = i32_to_f64(n).v;
	u64 f = dsub(xd, dmul(nd, kd(0x7c9)));
	f = dsub(f, dmul(nd, kd(0x7c8)));

	u64 const sk = sin_kernel(f);
	u64 const ck = cos_kernel(f);
	switch (n & 3)
	{
		case 0: s = sk; c = ck; break;
		case 1: s = ck; c = negate(m_dp, sk); break;
		case 2: s = negate(m_dp, sk); c = negate(m_dp, ck); break;
		case 3: s = negate(m_dp, ck); c = sk; break;
	}
}

fpa_math::result fpa_math::trig(u64 x, bool cosine)
{
	if (trig_bad(x))
		return { BAD, 0 };
	u64 s, c;
	sincos_parts(x, s, c);
	return done(cosine ? c : s, x);
}

// f + f*(g*S(g)), g = f*f; f is the double reduced argument.  Single
// precision evaluates the kernel in single and makes the last add in double
// (single sin(32)) [inf].
u64 fpa_math::sin_kernel(u64 f) const
{
	u64 const r = from_dp(f);
	u64 const g = mul(r, r);
	u64 const t = mul(g, horner(0x500, 0x700, 3, 6, g));
	if (m_dp)
		return dadd(f, dmul(f, t));
	return from_dp(dadd(f, to_dp(mul(r, t))));
}

// 1 - (g/2 - g*g*C(g)), or from costhresh on 1/2 - ((g/2 - 1/2) - g*g*C(g))
u64 fpa_math::cos_kernel(u64 f) const
{
	u64 const r = from_dp(f);
	u64 const g = mul(r, r);
	u64 const q = mul(mul(g, g), horner(0x508, 0x708, 3, 6, g));
	u64 const z = mul(g, half());
	if (!lt(z, k(0x59c, 0x791)))
		return sub(half(), sub(sub(z, half()), q));
	return sub(one(), sub(z, q));
}

// 4.3BSD atan2(x, 1): the argument range picks atan(1/2), atan(1),
// atan(3/2) or pi/2 as a two-part base, with breakpoints 7/16, 11/16,
// 19/16 and 39/16 and the small and big limits stored in single precision
fpa_math::result fpa_math::atan(u64 x)
{
	if (is_nan(m_dp, x))
		return { BAD, 0 };
	u64 const t = abs(x);
	if (lt(t, ks(m_dp ? 0x53b : 0x54f)))
		return done(x, x);

	u64 hi = 0, lo = 0, u;
	if (lt(t, ks(0x437)))
	{
		if (lt(t, ks(0x434)))
			u = t;
		else if (lt(t, ks(0x435)))
		{
			hi = k(0x54d, 0x74d);
			lo = k(0x54c, 0x74c);
			u = div(sub(add(t, t), one()), add(two(), t));
		}
		else if (lt(t, ks(0x436)))
		{
			hi = k(0x543, 0x743);
			lo = k(0x542, 0x742);
			u = div(sub(t, one()), add(one(), t));
		}
		else
		{
			hi = k(0x549, 0x749);
			lo = k(0x548, 0x748);
			u64 const z = sub(t, one());
			u64 const y = add(add(t, t), t);
			u = div(sub(add(z, z), one()), add(two(), y));
		}
	}
	else
	{
		hi = k(0x53f, 0x73f);
		lo = k(0x53e, 0x73e);
		u = le(t, ks(m_dp ? 0x53a : 0x54e)) ? div(mone(), t) : 0;
	}

	u64 z = mul(u, u);
	z = mul(u, mul(z, horner(0x516, 0x716, 9, 11, z)));
	z = sub(lo, z);
	z = add(z, u);
	z = add(z, hi);
	return done((x & sign_bit(m_dp)) ? negate(m_dp, z) : z, x);
}

// x = n ln2 + r + c with a two-part ln2, then expm1(r + c) = r + tail with
// tail = r*(r*S(r)/T(r)) + c (a rational form whose S and T are the
// exps/expt coefficients with an implied leading -1 and 1)
void fpa_math::exp_parts(u64 x, s32 &n, u64 &r, u64 &tail) const
{
	n = to_int(mul(x, k(0x428, 0x628)));
	u64 const nf = from_int(n);
	u64 const hi = sub(x, mul(nf, loge2a()));
	u64 const lo = mul(nf, loge2b());
	r = sub(hi, lo);
	u64 const c = sub(sub(hi, r), lo);

	unsigned const ns = m_dp ? 4 : 2;
	offs_t const sb = m_dp ? 0x721 : 0x521;
	offs_t const tb = m_dp ? 0x725 : 0x523;
	u64 s = mone();
	for (int i = ns - 1; i >= 0; i--)
		s = add(mul(s, r), get(m_ram[sb + i], m_dp));
	u64 t = one();
	for (int i = ns; i >= 0; i--)
		t = add(mul(t, r), get(m_ram[tb + i], m_dp));
	tail = add(mul(r, mul(r, div(s, t))), c);
}

// 2^n (1 + r + tail), the last add and the scaling in double [inf]
fpa_math::result fpa_math::exp(u64 x)
{
	if (exp_bad(x))
		return { BAD, 0 };
	s32 n;
	u64 r, tail;
	exp_parts(x, n, r, tail);
	u64 const e = dadd(to_dp(r), to_dp(tail));
	return done(from_dp(dmul(dadd(DONE, e), dpow2(n))), x);
}

// 2^n (1 + e) - 1 in double, after 4.3BSD expm1 [inf: n < -53 and the
// order of operations aren't decided by any vector]
fpa_math::result fpa_math::exp1(u64 x)
{
	if (exp_bad(x))
		return { BAD, 0 };
	if (is_zero(m_dp, x))
		return { ST_ZERO, x };
	s32 n;
	u64 r, tail;
	exp_parts(x, n, r, tail);
	u64 const e = dadd(to_dp(r), to_dp(tail));
	u64 y;
	if (n == 0)
		y = e;
	else if (n == 1)
	{
		y = dadd(DHALF, e);
		y = dadd(y, y);
	}
	else if ((n >= -53) && (n <= 53))
		y = dmul(dadd(dsub(DONE, dpow2(-n)), e), dpow2(n));
	else if (n > 53)
		y = dmul(dadd(dsub(e, dpow2(-n)), DONE), dpow2(n));
	else
		y = dsub(dmul(dadd(DONE, e), dpow2(n)), DONE);
	return done(from_dp(y), x);
}

// ln(1 + f) = f - (hf - s*(hf + R)), s = f/(2 + f), hf = f*f/2,
// R = s*s*L(s*s) (4.3BSD log__L)
void fpa_math::log_tail(u64 f, u64 &st, u64 &hf) const
{
	u64 const s = div(f, add(two(), f));
	hf = mul(mul(f, f), half());
	u64 const z = mul(s, s);
	u64 const r = mul(z, horner(0x52a, 0x72a, 3, 7, z));
	st = mul(s, add(hf, r));
}

// n ln2 + ln(1 + f), c the rounding error carried in f (ln(1+x) only)
fpa_math::result fpa_math::log_finish(s32 n, u64 f, u64 const *c) const
{
	u64 st, hf;
	log_tail(f, st, hf);
	u64 const nf = from_int(n);
	u64 z;
	if (c)
	{
		z = add(*c, sub(mul(nf, loge2b()), mul(*c, f)));
		z = add(z, st);
	}
	else
		z = add(mul(nf, loge2b()), st);
	u64 const y = add(f, sub(z, hf));
	return done(add(mul(nf, loge2a()), y), one());
}

// x = 2^n m, m in [sqrt2/2, sqrt2); denormals and below are bad arguments
fpa_math::result fpa_math::ln(u64 x)
{
	if (ln_bad_high(x) || !le(k(0x403, 0x603), x))
		return { BAD, 0 };
	s32 n = exponent(x);
	u64 m = mul(x, pow2(-n));
	if (!lt(m, k(0x40c, 0x60c)))
	{
		n++;
		m = mul(m, half());
	}
	return log_finish(n, sub(m, one()), nullptr);
}

// 4.3BSD log1p: 1 + x = 2^n (z + t) with f = z + t and its rounding error c
fpa_math::result fpa_math::ln1(u64 x)
{
	if (ln_bad_high(x) || !lt(mone(), x))
		return { BAD, 0 };
	if (is_zero(m_dp, x))
		return { ST_ZERO, x };
	s32 n = exponent(add(one(), x));
	u64 z = mul(x, pow2(-n));
	u64 t = pow2(-n);
	if (!lt(add(z, t), k(0x40c, 0x60c)))
	{
		n++;
		z = mul(z, half());
		t = mul(t, half());
	}
	t = sub(t, one());
	u64 const f = add(z, t);
	u64 const c = add(sub(t, f), z);
	return log_finish(n, f, &c);
}

// not a Weitek function; correctly rounded fits the FPA+ vectors, the
// plain FPA's tables don't test it [inf].  Negative, NaN and infinite
// arguments are refused [inf].
fpa_math::result fpa_math::sqrt(u64 x)
{
	if ((x & sign_bit(m_dp)) ? !is_zero(m_dp, x) : (is_nan(m_dp, x) || is_inf(m_dp, x)))
		return { BAD, 0 };
	if (is_zero(m_dp, x))
		return { ST_ZERO, x };
	softfloat_exceptionFlags = 0;
	u64 const r = m_dp ? f64_sqrt(float64_t{ x }).v : f32_sqrt(float32_t{ u32(x) }).v;
	return { (softfloat_exceptionFlags & softfloat_flag_inexact) ? ST_INEXACT : ST_FINITE, r };
}

} // anonymous namespace


sun3_fpa_device::sun3_fpa_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SUN3_FPA, tag, owner, clock)
{
}

void sun3_fpa_device::device_start()
{
	std::fill(std::begin(m_reg), std::end(m_reg), 0);
	for (auto &w : m_ustore)
		std::fill(std::begin(w), std::end(w), 0);
	std::fill(std::begin(m_map), std::end(m_map), 0);

	save_item(NAME(m_reg));
	save_item(NAME(m_ustore));
	save_item(NAME(m_map));
	save_item(NAME(m_state));
	save_item(NAME(m_imask));
	save_item(NAME(m_load_ptr));
	save_item(NAME(m_ierr));
	save_item(NAME(m_mode));
	save_item(NAME(m_wstatus));
	save_item(NAME(m_pipe_ins));
	save_item(NAME(m_pipe_data));
	save_item(NAME(m_hung));
	save_item(NAME(m_halves));
	save_item(NAME(m_needed));
}

// The manual gives no reset values (UM p.53); the RAMs keep what they hold.
void sun3_fpa_device::device_reset()
{
	m_state = 0;
	m_imask = 0;
	m_load_ptr = 0;
	m_ierr = 0;
	m_mode = 0;
	m_wstatus = 0;
	clear_pipe();
}

// An immediate error: the access is refused with a bus error and IERR says
// why; nothing else changes (UM p.53).
bool sun3_fpa_device::error(u32 bit)
{
	if (!machine().side_effects_disabled())
	{
		LOG("immediate error, IERR %08x (%s)\n", bit, machine().describe_context());
		m_ierr = bit;
	}
	return false;
}

// CLEAR_PIPE: drops the instructions in the pipe, and "the Weitek status is
// cleared" (UM p.59), the error indicator with it (p.12).  SunOS 3.2's
// fpaversion reads the status after a clear and expects no error code there.
void sun3_fpa_device::clear_pipe()
{
	for (int s = 0; s < 2; s++)
	{
		m_pipe_ins[s] = PIPE_EMPTY;
		m_pipe_data[s][0] = m_pipe_data[s][1] = 0;
		m_halves[s] = m_needed[s] = 0;
	}
	m_hung = false;
	m_wstatus = WSTATUS_NO_ERROR;
}

u32 sun3_fpa_device::pipe_status() const
{
	// with no timing the pipe is always clear, hung or waiting for a
	// second access: stable
	u32 status = PIPE_STABLE;
	if (m_hung)
		status |= PIPE_HUNG;
	int const s = m_hung ? 1 : 0;
	if (m_halves[s] && (m_halves[s] < m_needed[s]))
		status |= PIPE_WAIT_PIPE | (s ? 0 : PIPE_WAIT_UCODE);
	// the valid bits of the stages' halves, 1 = valid here [inf: an idle
	// pipe must read 0x01 in bits 23:16, fpareg.h FPA_PIPE_CLEAR]
	for (int i = 0; i < 2; i++)
		for (int h = 0; h < 2; h++)
			if (m_halves[i] > h)
				status |= PIPE_ACT_V1 << (i * 2 + h);
	return status;
}

// Accesses that wait for the pipe to clear: refused with a bus error when
// it is hung (UM p.53), and when it waits for a second access, which they
// would wait out until the 256th retry [inf].
bool sun3_fpa_device::pipe_blocked()
{
	if (m_hung)
		return !error(IERR_HUNG_PIPE);
	if (m_halves[0])
		return !error(IERR_RETRY);
	return false;
}

// The shadow registers the instructions in the pipe will write, a bit each;
// one that updates several registers holds all of them (UM p.18).  An
// extended instruction names its destination in the second access, so until
// then it holds none [inf].  An unimplemented instruction holds all of them
// (sundiag's fpatest reads E00 after 95C) [inf].
u8 sun3_fpa_device::shadow_pending() const
{
	if (m_hung && (m_wstatus & WSTATUS_UNIMPL))
		return 0xff;

	u8 pending = 0;
	for (int s = 0; s < 2; s++)
	{
		if (!m_halves[s])
			continue;

		offs_t const address = (m_pipe_ins[s] >> 16) & 0x1ffc;
		unsigned dest;
		if (address < 0x800)
		{
			// the last three are compares
			if (BIT(address, 7, 4) >= 0xd)
				continue;
			dest = BIT(address, 3, 4);
		}
		else if (address < 0xc00)
		{
			unsigned const op = BIT(address, 3, 6);
			if (BIT(address, 9))
			{
				if (!BIT(address, 3) && is_compare(BIT(address, 4, 5)))
					continue;
			}
			else if ((op >= 0x30) && (op <= 0x36))
			{
				// sincos, the block moves and the transposes
				pending = 0xff;
				continue;
			}
			else if (op >= 0x1a)
				continue;
			dest = BIT(m_pipe_data[s][0], 0, 5);
		}
		else
		{
			if (m_halves[s] < 2)
				continue;
			dest = BIT(m_pipe_ins[s], 3, 4);
		}
		if (dest < 8)
			pending |= 1 << dest;
	}
	return pending;
}

void sun3_fpa_device::set_wstatus(unsigned raw)
{
	static u8 const decoded[16] = { 0x04, 0x19, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02 };
	m_wstatus = WSTATUS_VALID | (raw << 8) | decoded[raw];
	if (!hangs(raw))
		m_wstatus |= WSTATUS_NO_ERROR;
}

// The end of an instruction: the Weitek status is posted, and an error
// (any status past exact, or past inexact when IMASK bit 0 is set) hangs the
// pipe with the instruction in it and leaves its destination alone.  A
// compare hangs when it is unordered (fpaversion expects it).  Returns
// true when a result is to be written: never for a compare.
bool sun3_fpa_device::finish(unsigned raw, bool compare)
{
	if (raw == ST_UNDEFINED)
	{
		unimplemented();
		return false;
	}
	set_wstatus(raw);
	if (hangs(raw))
	{
		LOGMASKED(LOG_HANG, "hung, status %x, instruction %08x %08x %08x\n", raw, m_pipe_ins[0], m_pipe_data[0][0], m_pipe_data[0][1]);
		m_hung = true;
		return false;
	}
	return !compare;
}

// an instruction the board doesn't have: WSTATUS bit 14, and the pipe
// hangs (UM p.56) [inf]
void sun3_fpa_device::unimplemented()
{
	LOGMASKED(LOG_UNIMPL, "unimplemented instruction %08x %08x %08x (%s)\n", m_pipe_ins[0], m_pipe_data[0][0], m_pipe_data[0][1], machine().describe_context());
	m_wstatus = WSTATUS_VALID | WSTATUS_UNIMPL | (m_wstatus & 0x0f1f);
	m_hung = true;
}

bool sun3_fpa_device::read(offs_t offset, u32 mem_mask, bool super, u32 &data)
{
	offs_t const address = (offset << 2) & 0x1ffc;
	data = 0;

	if (mem_mask != 0xffffffff)
		return error(IERR_NON32);

	// instructions are write-only
	if ((address < 0xc00) || (address >= 0x1000))
		return error(IERR_ILLEGAL_ACCESS);

	// register RAM, the current context's FPR0-31: ms word, then ls word
	if (address < 0xd00)
	{
		if (pipe_blocked())
			return false;
		u64 const r = reg(address >> 3);
		data = BIT(address, 2) ? u32(r) : u32(r >> 32);
		return true;
	}

	// shadow RAM, a copy of FPR0-7: read at once unless an instruction in
	// the pipe is going to write the register (UM p.18)
	if ((address >= 0xe00) && (address < 0xe40))
	{
		if (BIT(shadow_pending(), BIT(address, 3, 3)) && pipe_blocked())
			return false;
		u64 const r = reg(address >> 3);
		data = BIT(address, 2) ? u32(r) : u32(r >> 32);
		return true;
	}

	// the register RAM word the load pointer names (UM pp.18-19); E88/E8C
	// read it through the recovery register, which here holds the same
	// data [inf]
	if ((address >= 0xe80) && (address < 0xe90))
	{
		if (pipe_blocked())
			return false;
		u64 const r = pointed_reg();
		data = BIT(address, 2) ? u32(r) : u32(r >> 32);
		return true;
	}

	switch (address)
	{
		case FPA_STATE:
			data = m_state | (BIT(m_state, 7) << 5);
			return true;

		// bits 3:1 are the board version: 0 for the FPA, 2 for the FPA+
		// (SunOS fpareg.h, fpa_download)
		case FPA_IMASK:
			data = m_imask;
			return true;

		case FPA_LOAD_PTR:
			data = m_load_ptr;
			return true;

		case FPA_IERR:
			data = m_ierr;
			return true;

		case FPA_PIPE_ACT_INS: data = m_pipe_ins[0]; return true;
		case FPA_PIPE_NXT_INS: data = m_pipe_ins[1]; return true;
		case FPA_PIPE_ACT_D1:  data = m_pipe_data[0][0]; return true;
		case FPA_PIPE_ACT_D2:  data = m_pipe_data[0][1]; return true;
		case FPA_PIPE_NXT_D1:  data = m_pipe_data[1][0]; return true;
		case FPA_PIPE_NXT_D2:  data = m_pipe_data[1][1]; return true;

		case FPA_MODE_S:
			data = m_mode;
			return true;

		case FPA_WSTATUS_S:
			data = m_wstatus;
			return true;

		// these wait for the pipe to clear
		case FPA_MODE_C:
		case FPA_WSTATUS_C:
			if (pipe_blocked())
				return false;
			data = (address == FPA_MODE_C) ? m_mode : m_wstatus;
			return true;

		// immediate and stable addresses: with no timing the pipe is always
		// stable (fparel reads F68; UM p.60 prints the stable address
		// garbled) [inf]
		case FPA_PIPE_STATUS:
		case FPA_PIPE_STATUS_S:
			data = pipe_status();
			return true;

		// the microcode's read latch, its register RAM and microstore
		// addresses, and the L and F bits sent to the Weitek chips (UM
		// pp.57-59): diagnostic, and with no microcode here, 0 [inf]
		case FPA_READ_REG:
		case FPA_REG_UST_ADDR:
		case FPA_WLWF:
			data = 0;
			return true;

		case FPA_HARD_CLEAR:
		case FPA_CLEAR_PIPE:
			return error(IERR_ILLEGAL_ACCESS);

		// the microstore or map word the load pointer names: bits 1:0
		// select bits 71:64, 63:32 or 31:0 of the microstore, or the map
		// (SunOS fpareg.h; UM p.55 leaves LD_RAM undescribed)
		case FPA_LD_RAM:
		{
			if (!(m_state & STATE_LOAD))
				return error(IERR_PROTECTION);
			if (pipe_blocked())
				return false;
			unsigned const a = (m_load_ptr >> 2) & 0xfff;
			unsigned const seg = m_load_ptr & 3;
			data = (seg == 3) ? m_map[a] : m_ustore[a][seg];
			return true;
		}
	}

	if (!machine().side_effects_disabled())
		logerror("read from unknown address %03x (%s)\n", address, machine().describe_context());
	return error((address >= 0xf00) ? IERR_ILLEGAL_CTL : IERR_PROTECTION);
}

bool sun3_fpa_device::write(offs_t offset, u32 data, u32 mem_mask, bool super)
{
	offs_t const address = (offset << 2) & 0x1ffc;

	if (mem_mask != 0xffffffff)
		return error(IERR_NON32);

	if ((address < 0xc00) || (address >= 0x1000))
		return instruction(address, data);

	if (address < 0xd00)
	{
		if (pipe_blocked())
			return false;
		u64 &r = reg(address >> 3);
		r = BIT(address, 2) ? ((r & 0xffffffff00000000U) | data) : ((r & 0xffffffffU) | (u64(data) << 32));
		return true;
	}

	// writes through the load pointer need the access enable (UM p.53)
	if ((address >= 0xe80) && (address < 0xe90))
	{
		if (!(m_state & STATE_ACCESS))
			return error(IERR_PROTECTION);
		if (pipe_blocked())
			return false;
		u64 &r = pointed_reg();
		r = BIT(address, 2) ? ((r & 0xffffffff00000000U) | data) : ((r & 0xffffffffU) | (u64(data) << 32));
		return true;
	}

	switch (address)
	{
		case FPA_STATE:
			if (!super)
				return error(IERR_PROTECTION);
			if (pipe_blocked())
				return false;
			m_state = data & 0xdf;
			return true;

		case FPA_IMASK:
			if (pipe_blocked())
				return false;
			m_imask = data & 1;
			return true;

		case FPA_LOAD_PTR:
			if (pipe_blocked())
				return false;
			// bits 15:14 are kept too (fparel reads them back) [inf]
			m_load_ptr = data & 0xffff;
			return true;

		case FPA_IERR:
			m_ierr = data & 0x00ff0000;
			return true;

		// hard clear also clears the command register (UM p.58)
		case FPA_HARD_CLEAR:
			if (!super)
				return error(IERR_PROTECTION);
			clear_pipe();
			return true;

		case FPA_CLEAR_PIPE:
			clear_pipe();
			return true;

		case FPA_LD_RAM:
		{
			if (!(m_state & STATE_LOAD))
				return error(IERR_PROTECTION);
			if (pipe_blocked())
				return false;
			unsigned const a = (m_load_ptr >> 2) & 0xfff;
			switch (m_load_ptr & 3)
			{
				case 0: m_ustore[a][0] = data & 0xff; break;
				case 1: m_ustore[a][1] = data; break;
				case 2: m_ustore[a][2] = data; break;
				case 3: m_map[a] = data & 0x00ffffff; break;
			}
			return true;
		}

		case FPA_PIPE_ACT_INS:
		case FPA_PIPE_NXT_INS:
		case FPA_PIPE_ACT_D1:
		case FPA_PIPE_ACT_D2:
		case FPA_PIPE_NXT_D1:
		case FPA_PIPE_NXT_D2:
		case FPA_MODE_S:
		case FPA_WSTATUS_S:
		case FPA_PIPE_STATUS:
		case FPA_PIPE_STATUS_S:
		case FPA_READ_REG:
		case FPA_REG_UST_ADDR:
		case FPA_WLWF:
		case FPA_MODE_C:
		case FPA_WSTATUS_C:
			return error(IERR_ILLEGAL_ACCESS);
	}

	// the shadow RAM is read only
	if ((address >= 0xe00) && (address < 0xe40))
		return error(IERR_ILLEGAL_ACCESS);

	logerror("write %08x to unknown address %03x (%s)\n", data, address, machine().describe_context());
	return error((address >= 0xf00) ? IERR_ILLEGAL_CTL : IERR_PROTECTION);
}

// An access to an instruction address (UM pp.19-26): the address is the
// opcode, the data an operand.  Double precision short instructions and
// extended instructions take two accesses, the second at 0x1000-0x17ff or
// 0x1800-0x1fff; the rest one.  Behind a hung instruction the pipe takes
// one more instruction, which waits there; one after that is refused
// (UM p.10).
bool sun3_fpa_device::instruction(offs_t address, u32 data)
{
	if (machine().side_effects_disabled())
		return true;

	// microcoded instructions don't run while the microstore is open
	if (m_state & STATE_LOAD)
		return error(IERR_EXEC_UCODE);

	int const s = m_hung ? 1 : 0;
	if (m_halves[s] && (m_halves[s] < m_needed[s]))
	{
		// the second access: 10 after a double short, 11 after an extended
		offs_t const first = (m_pipe_ins[s] >> 16) & 0x1ffc;
		if ((address >> 11) != (BIT(first, 12) ? 3U : 2U))
			return error(IERR_ILLEGAL_SEQ);
		m_pipe_ins[s] = (m_pipe_ins[s] & ~0x9ffcU) | (address & 0x1ffc);
		m_pipe_data[s][1] = data;
		m_halves[s] = 2;
	}
	else
	{
		if (m_halves[s])
			return error(IERR_HUNG_PIPE);
		m_pipe_ins[s] = (m_pipe_ins[s] & ~0x9ffc0000U) | (address << 16);
		m_pipe_data[s][0] = data;
		m_halves[s] = 1;
		m_needed[s] = ((address >= 0x1000) || ((address < 0x800) && BIT(address, 2))) ? 2 : 1;
	}

	if (m_hung || (m_halves[0] < m_needed[0]))
		return true;

	offs_t const a1 = (m_pipe_ins[0] >> 16) & 0x1ffc;
	if (a1 < 0x800)
	{
		bool const dp = BIT(a1, 2);
		execute_short(a1, dp ? ((u64(m_pipe_data[0][0]) << 32) | m_pipe_data[0][1]) : m_pipe_data[0][0]);
	}
	else if (a1 < 0xc00)
		execute_command(a1, m_pipe_data[0][0]);
	else
		execute_extended(a1, m_pipe_ins[0] & 0x1ffc, m_pipe_data[0][0], m_pipe_data[0][1]);

	if (!m_hung)
	{
		m_pipe_ins[0] = PIPE_EMPTY;
		m_pipe_data[0][0] = m_pipe_data[0][1] = 0;
		m_halves[0] = m_needed[0] = 0;
	}
	return true;
}

// The Weitek ALU (DS pp.11-12, table 4), op = F5:1 and dp = F0; single
// precision operands in the low 32 bits.  Fix gives an integer, float
// takes one; convert (F 60/61) goes from double to single for F0 = 0 and
// single to double for F0 = 1.  A is the only operand of unary functions.
unsigned sun3_fpa_device::alu(unsigned op, bool dp, u64 a, u64 b, u64 &r)
{
	bool const unary = !((op <= ALU_DIV) || ((op >= ALU_ADD) && (op <= ALU_MAG_ADD)) || (op == ALU_CMP) || (op == ALU_CMP_MAG));
	bool const sdp = (op == ALU_CONVERT) ? !dp : dp;

	// FAST mode: denormal operands are taken as zero (DS p.12)
	if (BIT(m_mode, 0) && (op != ALU_FLOAT))
	{
		if (is_denormal(sdp, a))
			a &= sign_bit(sdp);
		if (is_denormal(sdp, b))
			b &= sign_bit(sdp);
	}

	// NaN operands: any NaN gives a NaN status (DS p.31), and compares
	// unordered (DS p.30)
	if (op != ALU_FLOAT)
	{
		bool const an = is_nan(sdp, a);
		bool const bn = !unary && is_nan(sdp, b);
		if (is_compare(op) && (an || bn))
			return ST_INVALID;
		if (an && bn)
			return ST_AB_NAN;
		if (an)
			return ST_A_NAN;
		if (bn)
			return ST_B_NAN;
	}

	softfloat_scope sf(rounding(m_mode));

	switch (op)
	{
		case ALU_SUB:     r = f_sub(dp, a, b); break;
		case ALU_ABS_SUB: r = magnitude(dp, f_sub(dp, a, b)); break;
		case ALU_MAG_SUB: r = f_sub(dp, magnitude(dp, a), magnitude(dp, b)); break;
		case ALU_ADD:     r = f_add(dp, a, b); break;
		case ALU_ABS_ADD: r = magnitude(dp, f_add(dp, a, b)); break;
		case ALU_MAG_ADD: r = f_add(dp, magnitude(dp, a), magnitude(dp, b)); break;

		// these are -A + 0, A + 0 and |A| + 0, so that -(+0) is +0 when
		// rounding to nearest and a denormal operand underflows (DS p.33)
		case ALU_NEG:     r = f_add(dp, negate(dp, a), 0); break;
		case ALU_PASS:    r = f_add(dp, a, 0); break;
		case ALU_ABS:     r = f_add(dp, magnitude(dp, a), 0); break;

		// denormal operands: x / denormal is a B denormal, denormal / 0 a
		// divide by zero, otherwise an A denormal (DS p.36, table 10)
		case ALU_DIV:
			if (is_denormal(dp, b))
				return is_denormal(dp, a) ? ST_AB_DENORMAL : ST_B_DENORMAL;
			if (is_denormal(dp, a))
				return is_zero(dp, b) ? ST_DIVIDE_BY_ZERO : ST_A_DENORMAL;
			r = f_div(dp, a, b);
			break;

		// compares: 0 equal, 1 A less than B, 2 greater (DS p.15); zeros
		// are equal
		case ALU_CMP:
		case ALU_CMP_MAG:
		case ALU_CMP0:
		{
			if (op == ALU_CMP_MAG)
			{
				a = magnitude(dp, a);
				b = magnitude(dp, b);
			}
			else if (op == ALU_CMP0)
				b = 0;
			return f_eq(dp, a, b) ? ST_ZERO : f_lt(dp, a, b) ? ST_INF : ST_FINITE;
		}

		// fix rounds toward zero when MODE bit 1 is set, otherwise as
		// MODE 3:2 says; out of range is an overflow (DS pp.40-41)
		case ALU_FIX:
		{
			uint_fast8_t const mode = BIT(m_mode, 1) ? softfloat_round_minMag : rounding(m_mode);
			r = u32(dp ? f64_to_i32(float64_t{ a }, mode, true) : f32_to_i32(float32_t{ u32(a) }, mode, true));
			if (softfloat_exceptionFlags & softfloat_flag_invalid)
				return ST_OVERFLOW;
			if (is_zero(dp, a))
				return ST_ZERO;
			return (softfloat_exceptionFlags & softfloat_flag_inexact) ? ST_INEXACT : ST_FINITE;
		}

		case ALU_FLOAT:
			r = dp ? i32_to_f64(s32(u32(a))).v : i32_to_f32(s32(u32(a))).v;
			if (!u32(a))
				return ST_ZERO;
			return (softfloat_exceptionFlags & softfloat_flag_inexact) ? ST_INEXACT : ST_FINITE;

		// single to double is exact, a denormal is normalised (DS p.37)
		case ALU_CONVERT:
			if (dp)
			{
				r = f32_to_f64(float32_t{ u32(a) }).v;
				return is_zero(true, r) ? ST_ZERO : is_inf(true, r) ? ST_INF : ST_FINITE;
			}
			r = f64_to_f32(float64_t{ a }).v;
			return result_status(false, r);

		default:
			return ST_UNDEFINED;
	}

	return result_status(dp, r);
}

// The Weitek multiplier (DS p.10, table 3): sign = F5:3, bit 0 |A|, bit 1
// |B|, bit 2 negate.  The negation goes on an operand so that the directed
// roundings see the negated product.
unsigned sun3_fpa_device::mul(unsigned sign, bool dp, u64 a, u64 b, u64 &r)
{
	if (BIT(m_mode, 0))
	{
		if (is_denormal(dp, a))
			a &= sign_bit(dp);
		if (is_denormal(dp, b))
			b &= sign_bit(dp);
	}

	bool const an = is_nan(dp, a);
	bool const bn = is_nan(dp, b);
	if (an && bn)
		return ST_AB_NAN;
	if (an)
		return ST_A_NAN;
	if (bn)
		return ST_B_NAN;

	// a denormal operand is an error unless the other is zero or infinite
	// (DS p.35, table 8)
	bool const ad = is_denormal(dp, a);
	bool const bd = is_denormal(dp, b);
	if (ad && bd)
		return ST_AB_DENORMAL;
	if (ad && !is_zero(dp, b) && !is_inf(dp, b))
		return ST_A_DENORMAL;
	if (bd && !is_zero(dp, a) && !is_inf(dp, a))
		return ST_B_DENORMAL;

	if (BIT(sign, 0))
		a = magnitude(dp, a);
	if (BIT(sign, 1))
		b = magnitude(dp, b);
	if (BIT(sign, 2))
		a = negate(dp, a);

	softfloat_scope sf(rounding(m_mode));
	r = f_mul(dp, a, b);
	return result_status(dp, r);
}

// The two-step forms, each step rounded (the chips have no fused
// multiply-add, DS p.13); the status is the failing step's, or the last
// (UM p.56).  Which input the microcode hands the Weitek chips as A differs
// between instructions; order says, as fpaversion's NaN status vectors show
// it: PIVOT_INNER_YX makes y the A of the inner multiply or add (a
// subtract keeps its order), PIVOT_OUTER_ZA makes z the A of the outer
// multiply.  The outer add or subtract always takes z first.
unsigned sun3_fpa_device::pivot_op(pivot kind, bool dp, u64 x, u64 y, u64 z, u64 &r, unsigned order)
{
	bool const yx = order & PIVOT_INNER_YX;
	u64 t;
	unsigned raw;
	switch (kind)
	{
		case Z_PLUS_XY:
		case Z_MINUS_XY:
		case MINUS_Z_PLUS_XY:
			raw = yx ? mul(0, dp, y, x, t) : mul(0, dp, x, y, t);
			if (hangs(raw))
				return raw;
			if (kind == Z_PLUS_XY)
				return alu(ALU_ADD, dp, z, t, r);
			if (kind == Z_MINUS_XY)
				return alu(ALU_SUB, dp, z, t, r);
			return alu(ALU_SUB, dp, t, z, r);

		default:
			if (kind == Z_TIMES_X_PLUS_Y)
				raw = yx ? alu(ALU_ADD, dp, y, x, t) : alu(ALU_ADD, dp, x, y, t);
			else if (kind == Z_TIMES_X_MINUS_Y)
				raw = alu(ALU_SUB, dp, x, y, t);
			else
				raw = alu(ALU_SUB, dp, y, x, t);
			if (hangs(raw))
				return raw;
			return (order & PIVOT_OUTER_ZA) ? mul(0, dp, z, t, r) : mul(0, dp, t, z, r);
	}
}

// Short instructions (UM pp.20-21): address bits 10:7 the op, 6:3 reg1
// (FPR0-15), 2 the precision.  Which operand is the Weitek A follows
// fpaversion's NaN status vectors.
void sun3_fpa_device::execute_short(offs_t address, u64 operand)
{
	bool const dp = BIT(address, 2);
	u64 &dest = reg(BIT(address, 3, 4));
	u64 const r1 = get(dest, dp);
	u64 r = 0;
	unsigned raw;
	bool rdp = dp;
	bool compare = false;

	switch (BIT(address, 7, 4))
	{
		case 0x0: return;
		case 0x1: raw = alu(ALU_NEG, dp, operand, 0, r); break;
		case 0x2: raw = alu(ALU_ABS, dp, operand, 0, r); break;
		case 0x3: raw = alu(ALU_FLOAT, dp, dp ? (operand >> 32) : operand, 0, r); break;
		case 0x4: raw = alu(ALU_FIX, dp, operand, 0, r); rdp = false; break;
		case 0x5: raw = alu(ALU_CONVERT, !dp, operand, 0, r); rdp = !dp; break;
		case 0x6: raw = mul(0, dp, operand, operand, r); break;
		case 0x7: raw = alu(ALU_ADD, dp, r1, operand, r); break;
		case 0x8: raw = alu(ALU_SUB, dp, r1, operand, r); break;
		case 0x9: raw = mul(0, dp, operand, r1, r); break;
		case 0xa: raw = alu(ALU_DIV, dp, r1, operand, r); break;
		case 0xb: raw = alu(ALU_SUB, dp, operand, r1, r); break;
		case 0xc: raw = alu(ALU_DIV, dp, operand, r1, r); break;
		case 0xd: raw = alu(ALU_CMP0, dp, operand, 0, r); compare = true; break;
		case 0xe: raw = alu(ALU_CMP, dp, r1, operand, r); compare = true; break;
		default:  raw = alu(ALU_CMP_MAG, dp, r1, operand, r); compare = true; break;
	}

	if (finish(raw, compare))
		put(dest, rdp, r);
}

// Extended instructions (UM pp.22-23): first access bits 11:7 the op, 6:3
// reg2, 2 the precision; second access bits 10:7 reg3, 6:3 reg1.  In
// single precision the operand is the first access's data; ops 0-5, single
// only, take two, operand1 first.  The operand orders are fpaversion's
// (the outer steps of d+(3*2) and d*(3+2): no vector, [inf]).
void sun3_fpa_device::execute_extended(offs_t address1, offs_t address2, u32 data1, u32 data2)
{
	bool const dp = BIT(address1, 2);
	unsigned const op = BIT(address1, 7, 5);
	u64 const r2 = get(reg(BIT(address1, 3, 4)), dp);
	u64 const r3 = get(reg(BIT(address2, 7, 4)), dp);
	u64 &dest = reg(BIT(address2, 3, 4));
	u64 const operand = dp ? ((u64(data1) << 32) | data2) : data1;
	u64 r = 0;
	unsigned raw;

	if ((op <= 0x05) && dp)
	{
		unimplemented();
		return;
	}

	switch (op)
	{
		case 0x00: raw = pivot_op(Z_PLUS_XY, false, r2, data1, data2, r, PIVOT_INNER_YX | PIVOT_OUTER_ZA); break;
		case 0x01: raw = pivot_op(Z_MINUS_XY, false, r2, data1, data2, r, PIVOT_INNER_YX | PIVOT_OUTER_ZA); break;
		case 0x02: raw = pivot_op(MINUS_Z_PLUS_XY, false, r2, data1, data2, r, PIVOT_INNER_YX | PIVOT_OUTER_ZA); break;
		case 0x03: raw = pivot_op(Z_TIMES_X_PLUS_Y, false, r2, data1, data2, r, PIVOT_INNER_YX | PIVOT_OUTER_ZA); break;
		case 0x04: raw = pivot_op(Z_TIMES_X_MINUS_Y, false, r2, data1, data2, r, PIVOT_INNER_YX | PIVOT_OUTER_ZA); break;
		case 0x05: raw = pivot_op(Z_TIMES_MINUS_X_PLUS_Y, false, r2, data1, data2, r, PIVOT_INNER_YX | PIVOT_OUTER_ZA); break;
		case 0x06: raw = alu(ALU_ADD, dp, r2, operand, r); break;
		case 0x07: raw = alu(ALU_SUB, dp, r2, operand, r); break;
		case 0x08: raw = dp ? mul(0, dp, r2, operand, r) : mul(0, dp, operand, r2, r); break;
		case 0x09: raw = alu(ALU_DIV, dp, r2, operand, r); break;
		case 0x0a: raw = alu(ALU_SUB, dp, operand, r2, r); break;
		case 0x0b: raw = alu(ALU_DIV, dp, operand, r2, r); break;
		case 0x10: raw = pivot_op(Z_PLUS_XY, dp, r2, operand, r3, r, dp ? 0 : PIVOT_INNER_YX); break;
		case 0x11: raw = pivot_op(Z_MINUS_XY, dp, r2, operand, r3, r, dp ? 0 : PIVOT_INNER_YX); break;
		case 0x12: raw = pivot_op(MINUS_Z_PLUS_XY, dp, r2, operand, r3, r, dp ? 0 : PIVOT_INNER_YX); break;
		case 0x13: raw = pivot_op(Z_TIMES_X_PLUS_Y, dp, r2, operand, r3, r, 0); break;
		case 0x14: raw = pivot_op(Z_TIMES_X_MINUS_Y, dp, r2, operand, r3, r, 0); break;
		case 0x15: raw = pivot_op(Z_TIMES_MINUS_X_PLUS_Y, dp, r2, operand, r3, r, 0); break;
		case 0x16: raw = pivot_op(Z_PLUS_XY, dp, r3, r2, operand, r, PIVOT_INNER_YX); break;
		case 0x17: raw = pivot_op(Z_MINUS_XY, dp, r3, r2, operand, r, PIVOT_INNER_YX); break;
		case 0x18: raw = pivot_op(MINUS_Z_PLUS_XY, dp, r3, r2, operand, r, PIVOT_INNER_YX); break;
		case 0x19: raw = pivot_op(Z_TIMES_X_PLUS_Y, dp, r3, r2, operand, r, 0); break;
		case 0x1a: raw = pivot_op(Z_TIMES_X_MINUS_Y, dp, r3, r2, operand, r, 0); break;
		default:
			unimplemented();
			return;
	}

	if (finish(raw))
		put(dest, dp, r);
}

// A command register operand (UM p.23): with C clear an FPR of the context
// (the field's low 5 bits), with it set the constant RAM entry the field
// names, single precision constants from 0x400, double from 0x600 [inf:
// fpa_constants' layout].
u64 &sun3_fpa_device::operand_reg(unsigned field, bool constant, bool dp)
{
	if (constant)
		return m_reg[(dp ? 0x600 : 0x400) + (field & 0x1ff)];
	return reg(field);
}

// Command register instructions (UM pp.24-26): address bit 9 W, 8:3 the op,
// 2 the precision; the data holds reg1 (4:0), reg2 (14:6, constant if bit
// 15), reg3 (24:16, constant if bit 25) and reg4 (30:26).  W = 1 hands the
// address bits to the Weitek chips directly: reg1 = reg2 op reg3.
void sun3_fpa_device::execute_command(offs_t address, u32 data)
{
	bool const dp = BIT(address, 2);
	unsigned const op = BIT(address, 3, 6);
	unsigned const n1 = BIT(data, 0, 5);
	unsigned const n2 = BIT(data, 6, 9);
	unsigned const n3 = BIT(data, 16, 9);
	unsigned const n4 = BIT(data, 26, 5);
	bool const c2 = BIT(data, 15);
	bool const c3 = BIT(data, 25);
	u64 r = 0;

	if (BIT(address, 9))
	{
		// F = address bits 8:4 then 2 (UM p.24); bit 3 picks the multiplier
		unsigned const f = (BIT(address, 4, 5) << 1) | BIT(address, 2);
		bool const fdp = BIT(f, 0);
		unsigned raw;
		bool rdp = fdp;
		bool compare = false;
		if (BIT(address, 3))
		{
			// the wrapped-operand functions (F1, F2) aren't modelled
			if (BIT(f, 1, 2))
			{
				unimplemented();
				return;
			}
			raw = mul(BIT(f, 3, 3), fdp, get(operand_reg(n2, c2, fdp), fdp), get(operand_reg(n3, c3, fdp), fdp), r);
		}
		else
		{
			unsigned const aop = f >> 1;
			bool const sdp = (aop == ALU_CONVERT) ? !fdp : (aop == ALU_FLOAT) ? false : fdp;
			if (aop == ALU_FIX)
				rdp = false;
			compare = is_compare(aop);
			raw = alu(aop, fdp, get(operand_reg(n2, c2, sdp), sdp), get(operand_reg(n3, c3, sdp), sdp), r);
		}
		if (finish(raw, compare))
			put(reg(n1), rdp, r);
		return;
	}

	switch (op)
	{
		// reg1 = reg2; register moves don't go through the Weitek chips and
		// leave WSTATUS alone [inf]
		case 0x10:
			put(reg(n1), dp, get(operand_reg(n2, c2, dp), dp));
			return;

		// reg1 = reg3 + reg2 * reg4 and the like
		case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16:
		{
			u64 const x = get(operand_reg(n2, c2, dp), dp);
			u64 const y = get(reg(n4), dp);
			u64 const z = get(operand_reg(n3, c3, dp), dp);
			if (finish(pivot_op(pivot(op - 0x11), dp, x, y, z, r, PIVOT_OUTER_ZA)))
				put(reg(n1), dp, r);
			return;
		}

		// load MODE 3:0 (UM p.25)
		case 0x1a:
			m_mode = data & 0xf;
			return;

		// P = 0: restore WSTATUS from data 11:8, the decoded bits
		// regenerated; an error status doesn't hang the pipe (fparel
		// writes all sixteen without a clear) [inf].
		// P = 1: the unimplemented-instruction trap (UM p.26)
		case 0x2b:
			if (dp)
				unimplemented();
			else
				set_wstatus(BIT(data, 8, 4));
			return;

		// initialize the Weitek modes: timing only (DS pp.13-14)
		case 0x2f:
			if (dp)
				break;
			return;

		// move 4, 9 or 16 consecutive registers from reg2 to reg1
		case 0x31: case 0x32: case 0x33:
		{
			unsigned const count = (op == 0x31) ? 4 : (op == 0x32) ? 9 : 16;
			for (unsigned i = 0; i < count; i++)
				put(reg(n1 + i), dp, get(operand_reg(n2 + i, c2, dp), dp));
			return;
		}

		// transpose the 2x2, 3x3 or 4x4 matrix in the registers from reg1
		case 0x34: case 0x35: case 0x36:
		{
			unsigned const n = op - 0x34 + 2;
			for (unsigned i = 0; i < n; i++)
				for (unsigned j = i + 1; j < n; j++)
				{
					u64 &a = reg(n1 + i * n + j);
					u64 &b = reg(n1 + j * n + i);
					u64 const t = get(a, dp);
					put(a, dp, get(b, dp));
					put(b, dp, t);
				}
			return;
		}

		// refresh the shadow RAM, which here always reads the registers
		case 0x38:
			if (!dp)
				break;
			return;

		// RAM checks
		case 0x39:
			return;

		// reg1 = f(reg2): sin, cos, atan, exp-1, ln(1+x), exp, ln, sqrt
		case 0x00: case 0x01: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07: case 0x08:
		{
			softfloat_scope const scope(softfloat_round_near_even);
			fpa_math m(m_reg, dp);
			u64 const x = get(operand_reg(n2, c2, dp), dp);
			fpa_math::result res;
			switch (op)
			{
				case 0x00: res = m.sin(x); break;
				case 0x01: res = m.cos(x); break;
				case 0x03: res = m.atan(x); break;
				case 0x04: res = m.exp1(x); break;
				case 0x05: res = m.ln1(x); break;
				case 0x06: res = m.exp(x); break;
				case 0x07: res = m.ln(x); break;
				default: res = m.sqrt(x); break;
			}
			if (finish(res.status))
				put(reg(n1), dp, res.value);
			return;
		}

		// reg1 = sin(reg2), reg4 = cos(reg2)
		case 0x30:
		{
			softfloat_scope const scope(softfloat_round_near_even);
			fpa_math m(m_reg, dp);
			u64 s = 0, c = 0;
			if (finish(m.sincos(get(operand_reg(n2, c2, dp), dp), s, c)))
			{
				put(reg(n1), dp, s);
				put(reg(n4), dp, c);
			}
			return;
		}

		// reg1 = the dot product of the 2, 3 or 4 element vectors from reg2
		// and reg3: Weitek multiplies and adds, left to right, the status
		// from all of them [inf: fpaversion only checks exact results]
		case 0x17: case 0x18: case 0x19:
		{
			softfloat_scope const scope(rounding(m_mode));
			unsigned const count = op - 0x17 + 2;
			for (unsigned i = 0; i < count; i++)
			{
				u64 const p = f_mul(dp, get(operand_reg(n2 + i, c2, dp), dp), get(operand_reg(n3 + i, c3, dp), dp));
				r = i ? f_add(dp, r, p) : p;
			}
			if (finish(result_status(dp, r)))
				put(reg(n1), dp, r);
			return;
		}
	}

	unimplemented();
}
