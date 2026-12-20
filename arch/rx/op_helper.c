/*
 * Renesas RX instruction interpreter.
 *
 * The interpreter and translator share this decoder. The translator uses the
 * side-effect-free mode to fetch one instruction before generating TCG.
 */

#include <stdint.h>

#include "cpu.h"
#include "helper.h"
#include "arch_callbacks.h"
#include "callbacks.h"

#include "softmmu_exec.h"

static __thread void *rx_helper_retaddr;

typedef struct {
    const RXInsn *insn;
    CPUState *env;
    uint32_t pc;
    uint32_t off;
} RXReader;

static uint8_t rx_next8(RXReader *r)
{
    tlib_assert(r->off < r->insn->fetched_length);
    return r->insn->bytes[r->off++];
}

static uint16_t rx_next16(RXReader *r)
{
    return rx_next8(r) | ((uint16_t)rx_next8(r) << 8);
}

static uint32_t rx_next32(RXReader *r)
{
    return rx_next8(r) | ((uint32_t)rx_next8(r) << 8) |
           ((uint32_t)rx_next8(r) << 16) | ((uint32_t)rx_next8(r) << 24);
}

/* A host callback may write PSW between accesses made by one instruction.
 * Use the dispatch mode throughout execution, as the TCG path does. */
static bool rx_instruction_user_mode(CPUState *env)
{
    return (env->interpreter_mode & PSW_PM) != 0;
}

static uint32_t *rx_instruction_sp(CPUState *env)
{
    return (env->interpreter_mode & PSW_U) ? &env->usp : &env->isp;
}

static uint32_t rx_get_r(CPUState *env, int n)
{
    return (n == 0) ? *rx_instruction_sp(env) : env->regs[n];
}

static void rx_set_r(CPUState *env, int n, uint32_t value)
{
    if(n == 0) {
        *rx_instruction_sp(env) = value;
    } else {
        env->regs[n] = value;
    }
}

/* Accesses performed inside helper code need the return address of the
 * generated block: the softmmu slow path stores it in the TLB entry so that a
 * fault can be retried. GETPC() inside a helper sub-function would return an
 * address outside the TCG buffer, so the helper entry point captures it once
 * and the accessors below use the explicit-retaddr variants. */
static inline uint8_t rx_ldub(CPUState *env, uint32_t addr)
{
    if(rx_instruction_user_mode(env)) {
        return ldub_user_inner(addr, rx_helper_retaddr);
    }
    return ldub_kernel_inner(addr, rx_helper_retaddr);
}

static inline uint16_t rx_lduw(CPUState *env, uint32_t addr)
{
    if(rx_instruction_user_mode(env)) {
        return lduw_user_inner(addr, rx_helper_retaddr);
    }
    return lduw_kernel_inner(addr, rx_helper_retaddr);
}

static inline uint32_t rx_ldl(CPUState *env, uint32_t addr)
{
    if(rx_instruction_user_mode(env)) {
        return ldl_user_inner(addr, rx_helper_retaddr);
    }
    return ldl_kernel_inner(addr, rx_helper_retaddr);
}

static uint32_t rx_software_interrupt(CPUState *env, uint32_t vector, uint32_t return_pc, uint32_t id)
{
    uint32_t old_psw = env->psw;
    uint32_t handler;

    stl_kernel_inner(env->isp - 4, old_psw, rx_helper_retaddr);
    stl_kernel_inner(env->isp - 8, return_pc, rx_helper_retaddr);
    handler = ldl_kernel_inner(env->intb + vector * 4, rx_helper_retaddr);
    env->isp -= 8;
    env->psw = old_psw & ~(PSW_I | PSW_U | PSW_PM);
    env->pc = handler;
    env->exception_index = -1;
    env->wfi = 0;
    /* The begin hook observes the completed entry state (PC, PSW, ISP). */
    rx_interrupt_begin(env, id);
    return handler;
}

static inline void rx_stb(CPUState *env, uint32_t addr, uint8_t value)
{
    if(rx_instruction_user_mode(env)) {
        stb_user_inner(addr, value, rx_helper_retaddr);
    } else {
        stb_kernel_inner(addr, value, rx_helper_retaddr);
    }
}

static inline void rx_stw(CPUState *env, uint32_t addr, uint16_t value)
{
    if(rx_instruction_user_mode(env)) {
        stw_user_inner(addr, value, rx_helper_retaddr);
    } else {
        stw_kernel_inner(addr, value, rx_helper_retaddr);
    }
}

static inline void rx_stl(CPUState *env, uint32_t addr, uint32_t value)
{
    if(rx_instruction_user_mode(env)) {
        stl_user_inner(addr, value, rx_helper_retaddr);
    } else {
        stl_kernel_inner(addr, value, rx_helper_retaddr);
    }
}

static uint32_t rx_read_mem(CPUState *env, int ex, uint32_t addr, int size, int is_signed)
{
    if(!ex) {
        return 0;
    }

    switch(size) {
        case 1: {
            uint8_t v = rx_ldub(env, addr);
            return is_signed ? (uint32_t)(int32_t)(int8_t)v : v;
        }
        case 2: {
            uint16_t v = rx_lduw(env, addr);
            return is_signed ? (uint32_t)(int32_t)(int16_t)v : v;
        }
        default:
            return rx_ldl(env, addr);
    }
}

static void rx_write_mem(CPUState *env, int ex, uint32_t addr, int size, uint32_t value)
{
    if(!ex) {
        return;
    }

    switch(size) {
        case 1:
            rx_stb(env, addr, (uint8_t)value);
            break;
        case 2:
            rx_stw(env, addr, (uint16_t)value);
            break;
        default:
            rx_stl(env, addr, value);
            break;
    }
}

static void rx_write_mem_checked(CPUState *env, uint32_t addr, int size, uint32_t value)
{
    TranslationBlock *tb = env->current_tb;
    int mmu_idx = cpu_mmu_index(env);

    rx_write_mem(env, 1, addr, size, value);
    if(tb != NULL) {
        uint32_t flags = helper_rx_store_check(env, tb, addr, size, mmu_idx);
        if(flags >= 2) {
            helper_rx_store_flush(env);
        }
    }
}

static uint32_t rx_apply_size(uint32_t value, int size, int is_signed)
{
    switch(size) {
        case 1:
            return is_signed ? (uint32_t)(int32_t)(int8_t)value : (value & 0xffu);
        case 2:
            return is_signed ? (uint32_t)(int32_t)(int16_t)value : (value & 0xffffu);
        default:
            return value;
    }
}

/* ------------------------------------------------------------------------- */
/* PSW helpers                                                               */
/* ------------------------------------------------------------------------- */

static const uint32_t rx_b2_mask[5] = { 0, 0xff, 0xffff, 0xffffff, 0xffffffffu };
static const uint32_t rx_b2_sign[5] = { 0, 0x80, 0x8000, 0x800000, 0x80000000u };
static const int64_t rx_b2_max[5] = { 0, 0x7f, 0x7fff, 0x7fffff, 0x7fffffff };
static const int64_t rx_b2_min[5] = { 0, -128, -32768, -8388608, INT32_MIN };

static void rx_set_sz(CPUState *env, int ex, int64_t v, int b)
{
    uint32_t f = 0;
    if(((uint64_t)v & rx_b2_mask[b]) == 0) {
        f |= PSW_ZERO;
    }
    if(((uint64_t)v & rx_b2_sign[b]) != 0) {
        f |= PSW_SIGN;
    }
    if(ex) {
        env->psw = (env->psw & ~(PSW_ZERO | PSW_SIGN)) | f;
    }
}

static void rx_set_oszc(CPUState *env, int ex, int64_t v, int b, int c)
{
    uint32_t f = 0;
    if(c) {
        f |= PSW_CARRY;
    }
    if(((uint64_t)v & rx_b2_mask[b]) == 0) {
        f |= PSW_ZERO;
    }
    if(((uint64_t)v & rx_b2_sign[b]) != 0) {
        f |= PSW_SIGN;
    }
    if(v > rx_b2_max[b] || v < rx_b2_min[b]) {
        f |= PSW_OVERFLOW;
    }
    if(ex) {
        env->psw = (env->psw & ~(PSW_CARRY | PSW_ZERO | PSW_SIGN | PSW_OVERFLOW)) | f;
    }
}

static void rx_set_szc(CPUState *env, int ex, int64_t v, int b, int c)
{
    uint32_t f = 0;
    if(c) {
        f |= PSW_CARRY;
    }
    if(((uint64_t)v & rx_b2_mask[b]) == 0) {
        f |= PSW_ZERO;
    }
    if(((uint64_t)v & rx_b2_sign[b]) != 0) {
        f |= PSW_SIGN;
    }
    if(ex) {
        env->psw = (env->psw & ~(PSW_CARRY | PSW_ZERO | PSW_SIGN)) | f;
    }
}

static void rx_set_osz(CPUState *env, int ex, int64_t v, int b)
{
    uint32_t f = 0;
    if(((uint64_t)v & rx_b2_mask[b]) == 0) {
        f |= PSW_ZERO;
    }
    if(((uint64_t)v & rx_b2_sign[b]) != 0) {
        f |= PSW_SIGN;
    }
    if(v > rx_b2_max[b] || v < rx_b2_min[b]) {
        f |= PSW_OVERFLOW;
    }
    if(ex) {
        env->psw = (env->psw & ~(PSW_ZERO | PSW_SIGN | PSW_OVERFLOW)) | f;
    }
}

static void rx_set_zc(CPUState *env, int ex, int z, int c)
{
    if(ex) {
        env->psw = (env->psw & ~(PSW_CARRY | PSW_ZERO)) | (c ? PSW_CARRY : 0) | (z ? PSW_ZERO : 0);
    }
}

static int rx_condition_true(CPUState *env, int cond)
{
    int c = (env->psw & PSW_CARRY) != 0;
    int z = (env->psw & PSW_ZERO) != 0;
    int s = (env->psw & PSW_SIGN) != 0;
    int o = (env->psw & PSW_OVERFLOW) != 0;

    switch(cond & 15) {
        case 0: return z;
        case 1: return !z;
        case 2: return c;
        case 3: return !c;
        case 4: return c && !z;
        case 5: return !(c && !z);
        case 6: return !s;
        case 7: return s;
        case 8: return !(s ^ o);
        case 9: return s ^ o;
        case 10: return !((s ^ o) || z);
        case 11: return (s ^ o) || z;
        case 12: return o;
        case 13: return !o;
        case 14: return 1;
        default: return 0;
    }
}

static uint32_t rx_do_add(CPUState *env, int ex, uint32_t dst, uint32_t src, int cin)
{
    uint64_t ll = (uint64_t)dst + src + (cin ? 1u : 0u);
    int64_t sll = (int64_t)(int32_t)dst + (int32_t)src + (cin ? 1 : 0);
    rx_set_oszc(env, ex, sll, 4, ll > 0xffffffffu);
    return (uint32_t)ll;
}

static uint32_t rx_do_sub(CPUState *env, int ex, uint32_t dst, uint32_t src, int borrow_in)
{
    uint64_t ll = (uint64_t)dst - src - (borrow_in ? 1u : 0u);
    int64_t sll = (int64_t)(int32_t)dst - (int32_t)src - (borrow_in ? 1 : 0);
    rx_set_oszc(env, ex, sll, 4, (int64_t)ll >= 0);
    return (uint32_t)ll;
}

static void rx_do_div(CPUState *env, int ex, int rd, uint32_t src, int is_signed)
{
    uint32_t dst = rx_get_r(env, rd);

    if(is_signed) {
        int32_t s = (int32_t)src;
        int32_t d = (int32_t)dst;
        if(s == 0 || (s == -1 && d == INT32_MIN)) {
            if(ex) {
                env->psw |= PSW_OVERFLOW;
            }
            return;
        }
        if(ex) {
            env->psw &= ~PSW_OVERFLOW;
            rx_set_r(env, rd, (uint32_t)(d / s));
        }
    } else {
        if(src == 0) {
            if(ex) {
                env->psw |= PSW_OVERFLOW;
            }
            return;
        }
        if(ex) {
            env->psw &= ~PSW_OVERFLOW;
            rx_set_r(env, rd, dst / src);
        }
    }
}

static void rx_do_shift(CPUState *env, int ex, int kind, int count, int src_reg, int dst_reg)
{
    uint32_t src = rx_get_r(env, src_reg);
    int64_t val = (kind == 0) ? (int64_t)(uint64_t)src : (int64_t)(int32_t)src;
    int carry = 0;

    for(int i = 0; i < count; i++) {
        carry = (kind == 2) ? ((val & 0x80000000LL) != 0) : ((val & 1LL) != 0);
        if(kind == 2) {
            /* Multiply rather than shifting a negative value.  The 64-bit
             * value keeps the sign information used by the O flag check. */
            val *= 2;
        } else if(kind == 1) {
            val >>= 1;
        } else {
            val = (int64_t)((uint64_t)val >> 1);
        }
    }

    if(kind == 2) {
        rx_set_oszc(env, ex, val, 4, carry);
    } else {
        if(kind == 1 && ex) {
            env->psw &= ~PSW_OVERFLOW;
        }
        rx_set_szc(env, ex, val, 4, carry);
    }
    if(ex) {
        rx_set_r(env, dst_reg, (uint32_t)val);
    }
}

#define FPSW_CV          (1u << 2)
#define FPSW_CO          (1u << 3)
#define FPSW_CZ          (1u << 4)
#define FPSW_CU          (1u << 5)
#define FPSW_CX          (1u << 6)
#define FPSW_CE          (1u << 7)
#define FPSW_CAUSE_MASK  (FPSW_CV | FPSW_CO | FPSW_CZ | FPSW_CU | FPSW_CX | FPSW_CE)
#define FPSW_DN          (1u << 8)
#define FPSW_EO          (1u << 11)
#define FPSW_EU          (1u << 13)
#define FPSW_ENABLE_MASK 0x7c00u

void helper_rx_write_fpsw(CPUState *env, target_ulong value)
{
    uint32_t causes = env->fpsw & value & FPSW_CAUSE_MASK;
    env->fpsw = rx_fpsw_normalize((value & ~FPSW_CAUSE_MASK) | causes);
}

static bool rx_float_nan(uint32_t value)
{
    return (value & 0x7fffffffu) > 0x7f800000u;
}

static bool rx_float_snan(uint32_t value)
{
    return rx_float_nan(value) && !(value & 0x00400000u);
}

static bool rx_float_denormal(uint32_t value)
{
    uint32_t magnitude = value & 0x7fffffffu;
    return magnitude && magnitude < 0x00800000u;
}

static void rx_fpu_finish(CPUState *env, unsigned cause, void *retaddr)
{
    uint32_t enabled = (env->fpsw & FPSW_ENABLE_MASK) >> 8;
    uint32_t sticky = (cause & enabled) || (cause & FPSW_CE) ? 0 : (cause & ~enabled & 0x7cu) << 24;
    env->fpsw = rx_fpsw_normalize((env->fpsw & ~FPSW_CAUSE_MASK) | cause | sticky);
    if((cause & enabled) || (cause & FPSW_CE)) {
        if(retaddr) {
            /* The active TB remains available if an MMIO callback flushed the cache. */
            cpu_restore_state_and_restore_instructions_count(env, env->current_tb, (uintptr_t)retaddr, true);
        }
        env->exception_index = EXCP_RX_FLOATING_POINT;
        cpu_loop_exit(env);
    }
}

static uint32_t rx_fpu_at(CPUState *env, int op, uint32_t dst, uint32_t src, void *retaddr)
{
    static const int rounding[] = {
        float_round_nearest_even, float_round_to_zero, float_round_up, float_round_down
    };
    float_status status = { 0 };
    bool binary = op <= RX_FPU_DIV;
    bool conversion = op == RX_FPU_ITOF || op == RX_FPU_UTOF;
    uint32_t result = 0, cause = 0;
    int flags;

    set_float_rounding_mode(rounding[env->fpsw & 3], &status);
    set_float_detect_tininess(float_tininess_before_rounding, &status);
    if(!conversion) {
        bool snan = rx_float_snan(src) || (binary && rx_float_snan(dst));
        bool nan = rx_float_nan(src) || (binary && rx_float_nan(dst));
        if(snan || (nan && op >= RX_FPU_FTOI && op != RX_FPU_SQRT)) {
            cause = FPSW_CV;
        }
        if(!nan && (rx_float_denormal(src) || (binary && rx_float_denormal(dst)))) {
            if(!(env->fpsw & FPSW_DN)) {
                rx_fpu_finish(env, FPSW_CE, retaddr);
            }
            if(rx_float_denormal(src)) src &= 0x80000000u;
            if(binary && rx_float_denormal(dst)) dst &= 0x80000000u;
        }
        if(nan && (op == RX_FPU_SUB || op == RX_FPU_ADD || op == RX_FPU_MUL ||
                   op == RX_FPU_DIV || op == RX_FPU_SQRT)) {
            if(binary && rx_float_snan(dst)) result = dst;
            else if(rx_float_snan(src)) result = src;
            else if(binary && rx_float_nan(dst)) result = dst;
            else result = src;
            result |= 0x00400000u;
            rx_fpu_finish(env, cause, retaddr);
            rx_set_sz(env, 1, result, 4);
            return result;
        }
    }

    switch(op) {
        case RX_FPU_SUB: result = float32_sub(dst, src, &status); break;
        case RX_FPU_ADD: result = float32_add(dst, src, &status); break;
        case RX_FPU_MUL: result = float32_mul(dst, src, &status); break;
        case RX_FPU_DIV: result = float32_div(dst, src, &status); break;
        case RX_FPU_SQRT: result = float32_sqrt(src, &status); break;
        case RX_FPU_ITOF: result = int32_to_float32((int32_t)src, &status); break;
        case RX_FPU_UTOF: result = uint32_to_float32(src, &status); break;
        case RX_FPU_FTOI: result = float32_to_int32_round_to_zero(src, &status); break;
        case RX_FPU_FTOU:
            if((src & 0x80000000u) && (src & 0x7fffffffu)) {
                cause |= FPSW_CV;
            } else {
                result = float32_to_uint32_round_to_zero(src, &status);
            }
            break;
        case RX_FPU_ROUND: result = float32_to_int32(src, &status); break;
        default: abort();
    }
    flags = get_float_exception_flags(&status);
    if(flags & float_flag_invalid) cause |= FPSW_CV;
    if(cause & FPSW_CV) flags &= ~float_flag_inexact;
    if(flags & float_flag_overflow) cause |= FPSW_CO;
    if(flags & float_flag_divbyzero) cause |= FPSW_CZ;
    if((flags & float_flag_underflow) || (!conversion && op <= RX_FPU_DIV && rx_float_denormal(result))) {
        cause |= FPSW_CU;
        flags &= ~float_flag_inexact;
        if(!(env->fpsw & FPSW_DN) && !(env->fpsw & FPSW_EU)) {
            rx_fpu_finish(env, cause | FPSW_CE, retaddr);
        }
        result &= 0x80000000u;
    }
    if((flags & float_flag_overflow) && (env->fpsw & FPSW_EO)) flags &= ~float_flag_inexact;
    if(flags & float_flag_inexact) cause |= FPSW_CX;
    if(cause & FPSW_CV) {
        if(op == RX_FPU_FTOI || op == RX_FPU_ROUND) result = (src >> 31) ? 0x80000000u : 0x7fffffffu;
        else if(op == RX_FPU_FTOU) {
            /* NaN saturates by sign; positive overflow depends on DN. */
            if(src & 0x80000000u) result = 0;
            else if(rx_float_nan(src)) result = 0xffffffffu;
            else result = (env->fpsw & FPSW_DN) ? 0xffffffffu : 0x7fffffffu;
        } else result = 0x7fffffffu;
    }
    rx_fpu_finish(env, cause, retaddr);
    if(op == RX_FPU_FTOI || op == RX_FPU_FTOU || op == RX_FPU_ROUND) {
        rx_set_sz(env, 1, result, 4);
    } else {
        env->psw &= ~(PSW_ZERO | PSW_SIGN);
        if(!(result & 0x7fffffffu)) env->psw |= PSW_ZERO;
        if(result & 0x80000000u) env->psw |= PSW_SIGN;
    }
    return result;
}

target_ulong helper_rx_fpu(CPUState *env, target_ulong op, target_ulong dst, target_ulong src)
{
    return rx_fpu_at(env, op, dst, src, GETPC_INTERNAL());
}

static uint32_t rx_fpu(CPUState *env, int op, uint32_t dst, uint32_t src)
{
    return rx_fpu_at(env, op, dst, src, NULL);
}

static void rx_do_fcmp(CPUState *env, uint32_t a, uint32_t b, void *retaddr)
{
    float_status status = { 0 };
    int relation;
    if(!rx_float_nan(a) && !rx_float_nan(b)) {
        if(rx_float_denormal(a) || rx_float_denormal(b)) {
            if(!(env->fpsw & FPSW_DN)) rx_fpu_finish(env, FPSW_CE, retaddr);
            if(rx_float_denormal(a)) a &= 0x80000000u;
            if(rx_float_denormal(b)) b &= 0x80000000u;
        }
    }
    relation = float32_compare_quiet(a, b, &status);
    rx_fpu_finish(env, get_float_exception_flags(&status) & float_flag_invalid ? FPSW_CV : 0, retaddr);
    env->psw &= ~(PSW_ZERO | PSW_SIGN | PSW_OVERFLOW);
    if(relation == float_relation_equal) env->psw |= PSW_ZERO;
    if(relation == float_relation_less) env->psw |= PSW_SIGN;
    if(relation == float_relation_unordered) env->psw |= PSW_OVERFLOW;
}

void helper_rx_fcmp(CPUState *env, target_ulong dst, target_ulong src)
{
    rx_do_fcmp(env, dst, src, GETPC_INTERNAL());
}

/* ------------------------------------------------------------------------- */
/* Stack, control registers                                                  */
/* ------------------------------------------------------------------------- */

static void rx_push(CPUState *env, int ex, uint32_t value)
{
    uint32_t sp;

    if(!ex) {
        return;
    }
    sp = rx_get_r(env, 0) - 4;
    rx_set_r(env, 0, sp);
    rx_stl(env, sp, value);
}

static void rx_push_sized(CPUState *env, int ex, uint32_t value, int size)
{
    uint32_t sp;

    if(!ex) {
        return;
    }
    sp = rx_get_r(env, 0) - 4;
    rx_set_r(env, 0, sp);
    rx_stl(env, sp, value & rx_b2_mask[size]);
}

static uint32_t rx_pop(CPUState *env, int ex)
{
    uint32_t sp, value;

    if(!ex) {
        return 0;
    }
    sp = rx_get_r(env, 0);
    value = rx_ldl(env, sp);
    rx_set_r(env, 0, sp + 4);
    return value;
}

static int rx_get_control_register(CPUState *env, int cr, uint32_t *value)
{
    switch(cr & 0xf) {
        case 0x0: *value = env->psw; return 1;
        case 0x1: *value = env->pc; return 1;
        case 0x2: *value = env->usp; return 1;
        case 0x3: *value = env->fpsw; return 1;
        case 0x4: *value = env->cpen; return 1;
        case 0x8: *value = env->bpsw; return 1;
        case 0x9: *value = env->bpc; return 1;
        case 0xa: *value = env->isp; return 1;
        case 0xb: *value = env->fintv; return 1;
        case 0xc: *value = env->intb; return 1;
        case 0xd: *value = env->extb; return 1;
        default: *value = 0; return 0;
    }
}

static int rx_set_control_register(CPUState *env, int cr, uint32_t value)
{
    bool user = rx_instruction_user_mode(env);

    switch(cr & 0xf) {
        case 0x0: {
            uint32_t pm = env->psw & PSW_PM;
            value &= ~PSW_PM;
            value |= pm;
            if(user) {
                /* Writes to PM, I, U and IPL are ignored in user mode. */
                value &= ~(PSW_I | PSW_U | PSW_IPL_MASK);
                value |= env->psw & (PSW_I | PSW_U | PSW_IPL_MASK);
            }
            env->psw = value;
            return 1;
        }
        case 0x1: env->pc = value; return 1;
        case 0x2: env->usp = value; return 1;
        case 0x3: helper_rx_write_fpsw(env, value); return 1;
        case 0x4: env->cpen = value; return 1;
        case 0x8: if(!user) env->bpsw = value; return 1;
        case 0x9: if(!user) env->bpc = value; return 1;
        case 0xa: if(!user) env->isp = value; return 1;
        case 0xb: if(!user) env->fintv = value; return 1;
        case 0xc: if(!user) env->intb = value; return 1;
        case 0xd: if(!user) env->extb = value; return 1;
        default: return 0;
    }
}

/* ------------------------------------------------------------------------- */
/* Accumulator / RXv3 helpers                                                */
/* ------------------------------------------------------------------------- */

static inline __int128 rx_sext72(__int128 value)
{
    const unsigned __int128 mask = ((unsigned __int128)1 << 72) - 1;
    unsigned __int128 bits = (unsigned __int128)value & mask;
    return (__int128)bits - ((bits & ((unsigned __int128)1 << 71)) ? ((__int128)1 << 72) : 0);
}

static __int128 *rx_acc_ptr(CPUState *env, int select)
{
    return select ? &env->acc1 : &env->acc0;
}

static void rx_set_acc(CPUState *env, int select, __int128 value)
{
    *rx_acc_ptr(env, select) = rx_sext72(value);
}

static __int128 rx_get_acc(CPUState *env, int select)
{
    return *rx_acc_ptr(env, select);
}

static inline void rx_dsp_mul(CPUState *env, int mode, int form, int select,
                              uint32_t src1, uint32_t src2)
{
    int64_t lo1 = (int16_t)src1, lo2 = (int16_t)src2;
    int64_t hi1 = (int16_t)(src1 >> 16), hi2 = (int16_t)(src2 >> 16);
    __int128 product;
    switch(form) {
        case 0: product = (__int128)(hi1 * hi2) * 65536; break;
        case 1: product = (__int128)(lo1 * lo2) * 65536; break;
        case 2: product = (__int128)(lo1 * hi2) * 65536; break;
        default: product = (__int128)(int32_t)src1 * (int32_t)src2; break;
    }
    if(mode == RX_DSP_SUB) product = rx_get_acc(env, select) - product;
    else if(mode == RX_DSP_ADD) product += rx_get_acc(env, select);
    rx_set_acc(env, select, product);
}

static inline void rx_dsp_mvtac(CPUState *env, int select, int selector, uint32_t src)
{
    __int128 value = rx_get_acc(env, select);
    switch(selector) {
        case 0: /* MVTACHI: bits 63-32, guard bits follow the sign of src */
            value = (value & (__int128)0xffffffff) |
                    ((__int128)(int32_t)src * ((__int128)1 << 32));
            break;
        case 1: /* MVTACLO: bits 31-0 */
            value = (value & ~(__int128)0xffffffff) | (__int128)src;
            break;
        default: /* MVTACGU: bits 71-64 in the 72-bit accumulator */
            value = (value & (((__int128)1 << 64) - 1)) | ((__int128)(src & 0xff) << 64);
            break;
    }
    rx_set_acc(env, select, value);
}

static inline void rx_dsp_rac(CPUState *env, int select, int shift, int wide, int round_down)
{
    __int128 value = rx_sext72(rx_get_acc(env, select) * (1 << shift));
    __int128 mask = ~(((__int128)1 << 32) - 1);
    __int128 limit = wide ? (__int128)0x007fffffff00000000LL : (__int128)0x00007fff00000000LL;
    __int128 minimum = -limit - ((__int128)1 << 32);
    if(!round_down) value += (__int128)1 << 31;
    if(value > limit) value = limit;
    else if(value < minimum) value = minimum;
    else value &= mask;
    rx_set_acc(env, select, value);
}

static inline uint32_t rx_dsp_mvfac(CPUState *env, int select, int selector, int shift)
{
    __int128 value = rx_sext72(rx_get_acc(env, select) * (1 << shift));
    switch(selector) {
        case 0: return (uint32_t)(value >> 32);
        case 1: return (uint32_t)value;
        case 2: return (uint32_t)(value >> 16);
        default: return (uint32_t)(value >> 64);
    }
}

void helper_rx_dsp_mul(CPUState *env, target_ulong mode, target_ulong form, target_ulong select,
                       target_ulong src1, target_ulong src2)
{
    rx_dsp_mul(env, mode, form, select, src1, src2);
}

void helper_rx_dsp_mvtac(CPUState *env, target_ulong select, target_ulong selector, target_ulong src)
{
    rx_dsp_mvtac(env, select, selector, src);
}

void helper_rx_dsp_rac(CPUState *env, target_ulong select, target_ulong shift, target_ulong wide,
                       target_ulong round_down)
{
    rx_dsp_rac(env, select, shift, wide, round_down);
}

target_ulong helper_rx_dsp_mvfac(CPUState *env, target_ulong select, target_ulong selector, target_ulong shift)
{
    return rx_dsp_mvfac(env, select, selector, shift);
}

/* ------------------------------------------------------------------------- */
/* String instructions                                                       */
/* ------------------------------------------------------------------------- */

static void rx_do_scmpu(CPUState *env, int ex)
{
    uint32_t r1, r2, count;
    uint32_t uma = 0, umb = 0;

    if(!ex) {
        return;
    }
    r1 = rx_get_r(env, 1);
    r2 = rx_get_r(env, 2);
    count = rx_get_r(env, 3);
    if(count == 0) {
        return;
    }

    while(count != 0) {
        uma = rx_ldub(env, r1++);
        umb = rx_ldub(env, r2++);
        count--;
        if(uma != umb || uma == 0) {
            break;
        }
    }
    rx_set_r(env, 1, r1);
    rx_set_r(env, 2, r2);
    rx_set_r(env, 3, count);
    if(uma == umb) {
        rx_set_zc(env, ex, 1, 1);
    } else {
        rx_set_zc(env, ex, 0, uma >= umb);
    }
}

static void rx_do_smovu(CPUState *env, int ex)
{
    uint32_t r1, r2, count;

    if(!ex) {
        return;
    }
    r1 = rx_get_r(env, 1);
    r2 = rx_get_r(env, 2);
    count = rx_get_r(env, 3);

    while(count != 0) {
        uint8_t b = rx_ldub(env, r2++);
        rx_write_mem_checked(env, r1++, 1, b);
        count--;
        if(b == 0) {
            break;
        }
    }
    rx_set_r(env, 1, r1);
    rx_set_r(env, 2, r2);
    rx_set_r(env, 3, count);
}

static void rx_do_smovb(CPUState *env, int ex)
{
    uint32_t r1, r2, count;

    if(!ex) {
        return;
    }
    r1 = rx_get_r(env, 1);
    r2 = rx_get_r(env, 2);
    count = rx_get_r(env, 3);

    while(count != 0) {
        uint8_t b = rx_ldub(env, r2--);
        rx_write_mem_checked(env, r1--, 1, b);
        count--;
    }
    rx_set_r(env, 1, r1);
    rx_set_r(env, 2, r2);
    rx_set_r(env, 3, count);
}

static void rx_do_smovf(CPUState *env, int ex)
{
    uint32_t r1, r2, count;

    if(!ex) {
        return;
    }
    r1 = rx_get_r(env, 1);
    r2 = rx_get_r(env, 2);
    count = rx_get_r(env, 3);

    while(count != 0) {
        uint8_t b = rx_ldub(env, r2++);
        rx_write_mem_checked(env, r1++, 1, b);
        count--;
    }
    rx_set_r(env, 1, r1);
    rx_set_r(env, 2, r2);
    rx_set_r(env, 3, count);
}

static void rx_do_sstr(CPUState *env, int ex, int sz)
{
    uint32_t r1, r2, count;
    int size = 1 << sz;

    if(!ex) {
        return;
    }
    r1 = rx_get_r(env, 1);
    r2 = rx_get_r(env, 2);
    count = rx_get_r(env, 3);

    while(count != 0) {
        rx_write_mem_checked(env, r1, size, r2);
        r1 += (uint32_t)size;
        count--;
    }
    rx_set_r(env, 1, r1);
    rx_set_r(env, 3, count);
}

static void rx_do_suntil(CPUState *env, int ex, int sz, int while_not_equal)
{
    uint32_t r1, count, uma, umb = 0;
    int size = 1 << sz;

    if(!ex) {
        return;
    }
    r1 = rx_get_r(env, 1);
    count = rx_get_r(env, 3);
    if(count == 0) {
        return;
    }
    uma = rx_get_r(env, 2);

    while(count != 0) {
        count--;
        umb = rx_read_mem(env, ex, r1, size, 0);
        r1 += (uint32_t)size;
        if(while_not_equal ? (umb != uma) : (umb == uma)) {
            break;
        }
    }
    rx_set_r(env, 1, r1);
    rx_set_r(env, 3, count);
    if(uma == umb) {
        rx_set_zc(env, ex, 1, 1);
    } else {
        rx_set_zc(env, ex, 0, umb >= uma);
    }
}

static void rx_do_rmpa(CPUState *env, int ex, int sz)
{
    uint32_t r1, r2, count, r4, r5, r6;
    __int128 acc;
    int size = 1 << sz;

    if(!ex) {
        return;
    }
    r1 = rx_get_r(env, 1);
    r2 = rx_get_r(env, 2);
    count = rx_get_r(env, 3);
    if(count == 0) {
        return;
    }
    /* Build the 80-bit accumulator without shifting a negative value. */
    acc = (__int128)(int16_t)rx_get_r(env, 6) * ((__int128)1 << 64)
        + ((__int128)rx_get_r(env, 5) << 32)
        + (__int128)rx_get_r(env, 4);

    while(count != 0) {
        int32_t ma = (int32_t)rx_read_mem(env, ex, r1, size, 1);
        int32_t mb = (int32_t)rx_read_mem(env, ex, r2, size, 1);

        r1 += (uint32_t)size;
        r2 += (uint32_t)size;
        acc += (int64_t)ma * (int64_t)mb;
        count--;
    }

    r4 = (uint32_t)acc;
    r5 = (uint32_t)(acc >> 32);
    r6 = (uint32_t)(acc >> 64) & 0xffffu;
    if(r6 & 0x00008000u) {
        r6 |= 0xffff0000u;
    }

    rx_set_r(env, 1, r1);
    rx_set_r(env, 2, r2);
    rx_set_r(env, 3, count);
    rx_set_r(env, 4, r4);
    rx_set_r(env, 5, r5);
    rx_set_r(env, 6, r6);

    uint32_t f = (r6 & 0x80000000u) ? PSW_SIGN : 0;
    if(acc > INT64_MAX || acc < INT64_MIN) {
        f |= PSW_OVERFLOW;
    }
    env->psw = (env->psw & ~(PSW_SIGN | PSW_OVERFLOW)) | f;
}

static void rx_do_satr(CPUState *env, int ex)
{
    if(!ex) {
        return;
    }
    if((env->psw & PSW_OVERFLOW) && !(env->psw & PSW_SIGN)) {
        rx_set_r(env, 6, 0);
        rx_set_r(env, 5, 0x7fffffffu);
        rx_set_r(env, 4, 0xffffffffu);
    } else if((env->psw & PSW_OVERFLOW) && (env->psw & PSW_SIGN)) {
        rx_set_r(env, 6, 0xffffffffu);
        rx_set_r(env, 5, 0x80000000u);
        rx_set_r(env, 4, 0);
    }
}

static void rx_do_save(CPUState *env, int bank)
{
    int i;

    bank &= 0xf;
    for(i = 1; i <= 15; i++) {
        env->banks[bank].regs[i - 1] = rx_get_r(env, i);
    }
    env->banks[bank].usp = env->usp;
    env->banks[bank].fpsw = env->fpsw;
    env->banks[bank].acc0 = env->acc0;
    env->banks[bank].acc1 = env->acc1;
    env->banks[bank].valid = true;
}

static int rx_do_restore(CPUState *env, int bank)
{
    int i;

    bank &= 0xf;
    if(!env->banks[bank].valid) {
        return 0;
    }
    for(i = 1; i <= 15; i++) {
        rx_set_r(env, i, env->banks[bank].regs[i - 1]);
    }
    env->usp = env->banks[bank].usp;
    env->fpsw = env->banks[bank].fpsw;
    env->acc0 = env->banks[bank].acc0;
    env->acc1 = env->banks[bank].acc1;
    return 1;
}

/* ------------------------------------------------------------------------- */
/* Decoder                                                                   */
/* ------------------------------------------------------------------------- */

static int64_t rx_read_imm(RXReader *r, int im)
{
    switch(im) {
        case 0:
            return (int32_t)rx_next32(r);
        case 1:
            return (int8_t)rx_next8(r);
        case 2:
            return (int16_t)rx_next16(r);
        default: {
            uint32_t v = (uint32_t)rx_next8(r) | ((uint32_t)rx_next8(r) << 8) | ((uint32_t)rx_next8(r) << 16);
            return (int32_t)(v << 8) >> 8;
        }
    }
}

static uint32_t rx_disp_address(RXReader *r, int type, int reg, int size)
{
    switch(type) {
        case 0:
            return rx_get_r(r->env, reg);
        case 1:
            return rx_get_r(r->env, reg) + (uint32_t)((uint32_t)rx_next8(r) * (uint32_t)size);
        case 2:
            return rx_get_r(r->env, reg) + (uint32_t)((uint32_t)rx_next16(r) * (uint32_t)size);
        default:
            return 0;
    }
}

static uint32_t rx_disp_load(RXReader *r, int ex, int type, int reg, int size, int is_signed)
{
    if(type == 3) {
        return rx_apply_size(rx_get_r(r->env, reg), size, is_signed);
    }
    return rx_read_mem(r->env, ex, rx_disp_address(r, type, reg, size), size, is_signed);
}

static void rx_disp_store(RXReader *r, int ex, int type, int reg, int size, uint32_t value, int is_signed)
{
    uint32_t v = rx_apply_size(value, size, is_signed);

    if(type == 3) {
        if(ex) {
            rx_set_r(r->env, reg, v);
        }
        return;
    }
    rx_write_mem(r->env, ex, rx_disp_address(r, type, reg, size), size, v);
}

static int rx_memex_size(int mx)
{
    return (mx == 2) ? 4 : ((mx == 0) ? 1 : 2);
}

static int rx_memex_signed(int mx)
{
    return mx != 3;
}

typedef struct {
    RXInsn *insn;
    uint32_t pc;
    void *retaddr;
    bool faulting_fetch;
    bool fetch_error;
    uint32_t fault_address;
} RXFetch;

static uint8_t rx_fetch8(RXFetch *f)
{
    uint32_t address = f->pc + f->insn->fetched_length;
    uint8_t value = 0;
    int error = 0;

    tlib_assert(f->insn->fetched_length < RX_DECODE_BUFFER_SIZE);
    if(f->fetch_error) {
        return 0;
    }
    if(f->faulting_fetch) {
        value = ldub_code_inner(address, f->retaddr);
    } else {
        value = ldub_err_code(address, &error);
        if(error != 0) {
            f->fetch_error = true;
            f->fault_address = address;
            return 0;
        }
    }
    f->insn->bytes[f->insn->fetched_length++] = value;
    return value;
}

static uint16_t rx_fetch16(RXFetch *f)
{
    return rx_fetch8(f) | (uint16_t)rx_fetch8(f) << 8;
}

static void rx_fetch_imm(RXFetch *f, int im)
{
    static const uint8_t lengths[] = { 4, 1, 2, 3 };
    for(int i = 0; i < lengths[im]; i++) {
        (void)rx_fetch8(f);
    }
}

static void rx_fetch_disp(RXFetch *f, int type)
{
    if(type == 1) {
        (void)rx_fetch8(f);
    } else if(type == 2) {
        (void)rx_fetch16(f);
    }
}

static bool rx_control_register_valid(int cr)
{
    switch(cr & 15) {
        case 0: case 1: case 2: case 3: case 4:
        case 8: case 9: case 10: case 11: case 12: case 13:
            return true;
        default:
            return false;
    }
}

static int rx_decode_insn_inner(CPUState *env, uint32_t pc, RXInsn *insn,
                                uint32_t *fault_address, void *retaddr)
{
    RXFetch f = {
        .insn = insn,
        .pc = pc,
        .retaddr = retaddr,
        .faulting_fetch = retaddr != NULL,
    };
    int result = -1;
    uint8_t b0;

    *insn = (RXInsn) { .pc = pc };
    b0 = rx_fetch8(&f);

    if(b0 >= 0x40 && b0 <= 0x5f) {
        int ss = b0 & 3;
        (void)rx_fetch8(&f);
        rx_fetch_disp(&f, ss);
        result = (int)insn->fetched_length;
        goto done;
    }

    if(b0 >= 0x80 && b0 <= 0xbf) {
        (void)rx_fetch8(&f);
        result = 2;
        goto done;
    }

    if(b0 >= 0xc0 && b0 <= 0xef) {
        int sz = (b0 >> 4) & 3;
        int sd = (b0 >> 2) & 3;
        int ss = b0 & 3;

        (void)rx_fetch8(&f);
        if(sz != 3) {
            if(!(ss == 3 && sd != 3)) {
                rx_fetch_disp(&f, ss);
            }
            if(sd != 3) {
                rx_fetch_disp(&f, sd);
            }
            result = (int)insn->fetched_length;
        }
        goto done;
    }

    switch(b0) {
        case 0x00:
        case 0x02:
        case 0x03:
        case 0x08: case 0x09: case 0x0a: case 0x0b:
        case 0x0c: case 0x0d: case 0x0e: case 0x0f:
        case 0x10: case 0x11: case 0x12: case 0x13:
        case 0x14: case 0x15: case 0x16: case 0x17:
        case 0x18: case 0x19: case 0x1a: case 0x1b:
        case 0x1c: case 0x1d: case 0x1e: case 0x1f:
            result = 1;
            break;
        case 0x04:
        case 0x05:
            rx_fetch_imm(&f, 3);
            result = 4;
            break;
        case 0x20: case 0x21: case 0x22: case 0x23:
        case 0x24: case 0x25: case 0x26: case 0x27:
        case 0x28: case 0x29: case 0x2a: case 0x2b:
        case 0x2c: case 0x2d: case 0x2e: case 0x2f:
        case 0x67:
        case 0x68: case 0x69: case 0x6a: case 0x6b:
        case 0x6c: case 0x6d:
            (void)rx_fetch8(&f);
            result = 2;
            break;
        case 0x38: case 0x39: case 0x3a: case 0x3b:
            (void)rx_fetch16(&f);
            result = 3;
            break;
        case 0x3c: case 0x3d: case 0x3e:
            (void)rx_fetch8(&f);
            (void)rx_fetch8(&f);
            result = 3;
            break;
        case 0x3f: {
            uint8_t b1 = rx_fetch8(&f);
            (void)rx_fetch8(&f);
            if((b1 >> 4) != 0) {
                result = 3;
            }
            break;
        }
        case 0x06: {
            uint8_t b1 = rx_fetch8(&f);
            int grp = (b1 >> 4) & 3;
            int op = (b1 >> 2) & 3;
            int ss = b1 & 3;

            if(grp == 2) {
                uint8_t op2 = rx_fetch8(&f);
                (void)rx_fetch8(&f);
                rx_fetch_disp(&f, ss);
                switch(op2) {
                    case 0x00: case 0x02: case 0x04: case 0x05:
                    case 0x06: case 0x07: case 0x08: case 0x09:
                    case 0x0c: case 0x0d: case 0x10: case 0x11:
                    case 0x15:
                        result = (int)insn->fetched_length;
                        break;
                    default:
                        break;
                }
            } else if(grp != 3) {
                (void)rx_fetch8(&f);
                rx_fetch_disp(&f, ss);
                if(grp == 0 || op < 2) {
                    result = (int)insn->fetched_length;
                }
            }
            break;
        }
        case 0x60: case 0x61: case 0x62: case 0x63:
        case 0x64: case 0x65: case 0x66:
            (void)rx_fetch8(&f);
            result = 2;
            break;
        case 0x6e: case 0x6f: {
            uint8_t b1 = rx_fetch8(&f);
            int first = b1 >> 4;
            int last = b1 & 15;
            if(first != 0 && last != 0 && first < last) {
                result = 2;
            }
            break;
        }
        case 0x78: case 0x79: case 0x7a: case 0x7b:
        case 0x7c: case 0x7d:
            (void)rx_fetch8(&f);
            result = 2;
            break;
        case 0x7e: {
            uint8_t b1 = rx_fetch8(&f);
            int hi = b1 >> 4;
            if((hi != 6 && hi != 7) &&
               (hi < 0xc || rx_control_register_valid(b1 & 15))) {
                result = 2;
            }
            break;
        }
        case 0x70: case 0x71: case 0x72: case 0x73:
            (void)rx_fetch8(&f);
            rx_fetch_imm(&f, b0 & 3);
            result = (int)insn->fetched_length;
            break;
        case 0x74: case 0x75: case 0x76: case 0x77: {
            uint8_t b1 = rx_fetch8(&f);
            int opsel = b1 >> 4;

            if(b0 == 0x75 && opsel >= 4 && opsel <= 7) {
                (void)rx_fetch8(&f);
                result = 3;
            } else if(opsel <= 3) {
                rx_fetch_imm(&f, b0 & 3);
                result = (int)insn->fetched_length;
            }
            break;
        }
        case 0x7f: {
            uint8_t b1 = rx_fetch8(&f);
            int hi = b1 & 0xf0;

            if(hi == 0x00 || hi == 0x10 || hi == 0x40 || hi == 0x50 ||
               hi == 0xa0 || hi == 0xb0) {
                result = 2;
            } else {
                switch(b1) {
                    case 0x83: case 0x87: case 0x8b: case 0x8f:
                    case 0x93: case 0x94: case 0x95: case 0x96:
                        result = 2;
                        break;
                    default:
                        if((b1 & 0xfc) == 0x80 || (b1 & 0xfc) == 0x84 ||
                           (b1 & 0xfc) == 0x88 || (b1 & 0xfc) == 0x8c) {
                            result = 2;
                        }
                        break;
                }
            }
            break;
        }
        case 0xf0: case 0xf1: case 0xf2: case 0xf3:
        case 0xf4: case 0xf5: case 0xf6: case 0xf7: {
            int sd = b0 & 3;
            uint8_t b1 = rx_fetch8(&f);

            if(b0 >= 0xf4 && b0 <= 0xf6 &&
               (b1 & 15) >= 8 && (b1 & 15) <= 10) {
                rx_fetch_disp(&f, sd);
                result = (int)insn->fetched_length;
            } else if(sd != 3) {
                rx_fetch_disp(&f, sd);
                result = (int)insn->fetched_length;
            }
            break;
        }
        case 0xf8: case 0xf9: case 0xfa: case 0xfb: {
            int sd = b0 & 3;
            uint8_t b1 = rx_fetch8(&f);
            int im = (b1 >> 2) & 3;
            int sz = b1 & 3;

            if(sz != 3) {
                if(sd != 3) {
                    rx_fetch_disp(&f, sd);
                }
                rx_fetch_imm(&f, im);
                result = (int)insn->fetched_length;
            }
            break;
        }
        case 0xfc: {
            uint8_t b1 = rx_fetch8(&f);
            (void)rx_fetch8(&f);

            if((b1 & 0xf0) == 0x60) {
                rx_fetch_disp(&f, b1 & 3);
                result = (int)insn->fetched_length;
            } else if((b1 & 0xfc) == 0x40) {
                rx_fetch_disp(&f, b1 & 3);
                result = (int)insn->fetched_length;
            } else if((b1 & 0xf0) == 0xd0) {
                if(((b1 >> 2) & 3) != 3) {
                    rx_fetch_disp(&f, b1 & 3);
                    result = (int)insn->fetched_length;
                }
            } else if(b1 == 0x5a || b1 == 0x5e) {
                if(env->is_v3) {
                    (void)rx_fetch16(&f);
                    result = 5;
                }
            } else if(b1 >= 0x80 && b1 <= 0xa7) {
                int fop = b1 >> 2;
                rx_fetch_disp(&f, b1 & 3);
                switch(fop) {
                    case 0x20: case 0x21: case 0x22:
                    case 0x23: case 0x24: case 0x25:
                    case 0x26: case 0x28: case 0x29:
                        result = (int)insn->fetched_length;
                        break;
                    default:
                        break;
                }
            } else {
                int alu_op = b1 >> 2;
                int alu_sd = b1 & 3;

                if(alu_sd != 3 &&
                   (alu_op == 12 || alu_op == 13 || alu_op == 17 || alu_op == 21)) {
                    rx_fetch_disp(&f, alu_sd);
                    result = (int)insn->fetched_length;
                } else if(b1 >= 0xe0) {
                    rx_fetch_disp(&f, b1 & 3);
                    result = (int)insn->fetched_length;
                } else {
                    switch(b1) {
                        case 0x07: case 0x0f: case 0x3b:
                        case 0x03: case 0x0b:
                        case 0x13: case 0x17: case 0x1b: case 0x1f:
                        case 0x23: case 0x27: case 0x33: case 0x37:
                        case 0x47: case 0x4b: case 0x4f: case 0x57:
                            result = 3;
                            break;
                        default:
                            break;
                    }
                }
            }
            break;
        }
        case 0xfd: {
            uint8_t b1 = rx_fetch8(&f);

            if(b1 <= 0x0f || b1 == 0x17 || b1 == 0x18 || b1 == 0x19 ||
               b1 == 0x1e || b1 == 0x1f || (b1 >= 0x44 && b1 <= 0x4f)) {
                uint8_t b2 = rx_fetch8(&f);
                int selector = (b2 >> 4) & 7;
                if(!(b1 == 0x17 && selector != 0 && selector != 1 && selector != 3) &&
                   !(b1 >= 0x44 && (b1 & 7) < 4)) {
                    result = 3;
                }
            } else if((b1 >= 0x20 && b1 <= 0x2f) ||
                      b1 == 0x38 || b1 == 0x39 ||
                      b1 == 0x3c || b1 == 0x3d) {
                (void)rx_fetch8(&f);
                if((b1 >= 0x20 && b1 <= 0x22) ||
                   (b1 >= 0x24 && b1 <= 0x2a) ||
                   (b1 >= 0x2c && b1 <= 0x2f) ||
                   b1 == 0x38 || b1 == 0x39 ||
                   b1 == 0x3c || b1 == 0x3d) {
                    result = 3;
                }
            } else if(b1 >= 0x6c && b1 <= 0x6f) {
                (void)rx_fetch8(&f);
                result = 3;
            } else if(b1 == 0x72) {
                uint8_t b2 = rx_fetch8(&f);
                (void)rx_fetch16(&f);
                (void)rx_fetch16(&f);
                if((b2 >> 4) <= 4) {
                    result = 7;
                }
            } else if(b1 == 0x76) {
                if(env->is_v3) {
                    uint8_t b2 = rx_fetch8(&f);
                    int sub = b2 >> 4;
                    if(sub >= 0xc && sub <= 0xf) {
                        if(!f.faulting_fetch || !rx_instruction_user_mode(env)) {
                            (void)rx_fetch8(&f);
                        }
                        result = 4;
                    }
                }
            } else if(b1 >= 0xe0) {
                (void)rx_fetch8(&f);
                result = 3;
            } else if((b1 & 0xf0) == 0x70) {
                int im = (b1 >> 2) & 3;
                uint8_t b2 = rx_fetch8(&f);
                if((b1 & 3) == 3) {
                    rx_fetch_imm(&f, im);
                    if(rx_control_register_valid(b2 & 15)) {
                        result = (int)insn->fetched_length;
                    }
                } else if((b1 & 3) == 0) {
                    rx_fetch_imm(&f, im);
                    switch(b2 >> 4) {
                        case 2: case 4: case 5: case 6: case 7:
                        case 8: case 9: case 12: case 13: case 14: case 15:
                            result = (int)insn->fetched_length;
                            break;
                        default:
                            break;
                    }
                }
            } else {
                switch(b1) {
                    case 0x60: case 0x61: case 0x62:
                    case 0x64: case 0x65: case 0x66: case 0x67:
                        (void)rx_fetch8(&f);
                        result = 3;
                        break;
                    case 0x68: case 0x69:
                        (void)rx_fetch8(&f);
                        if(rx_control_register_valid(insn->bytes[2] & 15)) {
                            result = 3;
                        }
                        break;
                    case 0x6a: case 0x6b:
                        (void)rx_fetch8(&f);
                        if(rx_control_register_valid(insn->bytes[2] >> 4)) {
                            result = 3;
                        }
                        break;
                    default:
                        if((b1 & 0xe0) == 0x80 || (b1 & 0xe0) == 0xa0 ||
                           (b1 & 0xe0) == 0xc0 || (b1 & 0xe0) == 0xe0) {
                            uint8_t b2 = rx_fetch8(&f);
                            if((b1 & 0xe0) != 0xe0 || (b2 & 0xf0) == 0xf0) {
                                result = 3;
                            }
                        }
                        break;
                }
            }
            break;
        }
        case 0xfe: {
            uint8_t b1 = rx_fetch8(&f);
            (void)rx_fetch8(&f);
            if(((b1 >> 4) & 3) != 3 && (b1 >> 6) != 2) {
                result = 3;
            }
            break;
        }
        case 0xff: {
            uint8_t b1 = rx_fetch8(&f);
            (void)rx_fetch8(&f);
            switch(b1 >> 4) {
                case 0: case 2: case 3: case 4: case 5: case 6:
                case 8: case 10: case 11:
                    result = 3;
                    break;
                default:
                    break;
            }
            break;
        }
        default:
            break;
    }

done:
    if(f.fetch_error) {
        if(fault_address != NULL) {
            *fault_address = f.fault_address;
        }
        return 0;
    }

    insn->valid = result > 0;
    insn->length = insn->valid ? (uint32_t)result : 1;
    insn->opcode_length = insn->fetched_length;
    tlib_assert(insn->opcode_length <= sizeof(insn->opcode));
    if(!f.faulting_fetch) {
        for(uint32_t i = 0; i < insn->opcode_length; i++) {
            insn->opcode |= (uint64_t)insn->bytes[i] << (i * 8);
        }
    }
    return (int)insn->length;
}

/* Privileged instruction exception, raised in user mode (PSW.PM = 1). The
 * saved PC is the faulting instruction itself (instruction canceling type). */
static void rx_raise_privileged(CPUState *env)
{
    env->exception_index = EXCP_RX_PRIVILEGED_INSTRUCTION;
    cpu_loop_exit(env);
}

static int rx_execute(CPUState *env, uint32_t pc, int ex, const RXInsn *insn)
{
    RXReader r = {
        .insn = insn,
        .env = env,
        .pc = pc,
    };
    uint8_t b0 = rx_next8(&r);
    uint32_t jump = 0;
    int has_jump = 0;
    int result = 0;
    static const int dsp3_map[8] = { 8, 9, 10, 3, 4, 5, 6, 7 };

#define GETR(n) rx_get_r(env, (n))
#define SETR(n, v)                 \
    do {                           \
        if(ex) {                   \
            rx_set_r(env, (n), (v)); \
        }                          \
    } while(0)
#define SET_JUMP(v) \
    do {            \
        jump = (v); \
        has_jump = 1; \
    } while(0)

    /* 0x40-0x5F: register/memory (unsigned byte) ALU group. */
    if(b0 >= 0x40 && b0 <= 0x5f) {
        uint8_t b1 = rx_next8(&r);
        int rsrc = (b1 >> 4) & 0xf;
        int rdst = b1 & 0xf;
        int ooo = (b0 >> 2) & 7;
        int ss = b0 & 3;

        if(ooo >= 6) {
            int size = (ooo == 6) ? 1 : 2;
            rx_disp_store(&r, ex, 3, rdst, size, rx_disp_load(&r, ex, ss, rsrc, size, 0), 0);
        } else {
            int size = (ss == 3) ? 4 : 1;
            uint32_t src = rx_disp_load(&r, ex, ss, rsrc, size, ss == 3);
            uint32_t dst = GETR(rdst);
            switch(ooo) {
                case 0: SETR(rdst, rx_do_sub(env, ex, dst, src, 0)); break;
                case 1: rx_do_sub(env, ex, dst, src, 0); break;
                case 2: SETR(rdst, rx_do_add(env, ex, dst, src, 0)); break;
                case 3: SETR(rdst, dst * src); break;
                case 4: {
                    uint32_t v = dst & src;
                    SETR(rdst, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
                default: {
                    uint32_t v = dst | src;
                    SETR(rdst, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
            }
        }
        result = (int)r.off;
        goto done;
    }

    /* 0x80-0xBF: MOV/MOVU with a 5-bit scaled displacement. */
    if(b0 >= 0x80 && b0 <= 0xbf) {
        uint8_t b1 = rx_next8(&r);
        int size_kind = (b0 >> 4) & 7;
        int n = ((b0 & 7) << 2) | ((b1 >> 6) & 2) | ((b1 >> 3) & 1);
        int base_reg = (b1 >> 4) & 7;
        int reg = b1 & 7;
        int movu = (size_kind == 3);
        int size = movu ? (((b0 & 8) != 0) ? 2 : 1) : (1 << size_kind);
        int load = movu || ((b0 & 8) != 0);
        uint32_t addr = GETR(base_reg) + (uint32_t)(n * size);

        if(load) {
            rx_disp_store(&r, ex, 3, reg, size, rx_read_mem(env, ex, addr, size, !movu), !movu);
        } else {
            rx_write_mem(env, ex, addr, size, rx_disp_load(&r, ex, 3, reg, size, 1));
        }
        result = (int)r.off;
        goto done;
    }

    /* 0xC0-0xEF: MOV group. */
    if(b0 >= 0xc0 && b0 <= 0xef) {
        int sz = (b0 >> 4) & 3;
        int sd = (b0 >> 2) & 3;
        int ss = b0 & 3;
        uint8_t b1 = rx_next8(&r);
        int rsrc = (b1 >> 4) & 0xf;
        int rdst = b1 & 0xf;

        if(sz == 3) {
            result = -1;
            goto done;
        }

        int size = 1 << sz;
        if(ss == 3 && sd != 3) {
            rx_disp_store(&r, ex, sd, rsrc, size, GETR(rdst), 1);
        } else {
            rx_disp_store(&r, ex, sd, rdst, size, rx_disp_load(&r, ex, ss, rsrc, size, 1), 1);
        }
        result = (int)r.off;
        goto done;
    }

    switch(b0) {
        case 0x00: { /* BRK */
            if(!ex) {
                break;
            }
            SET_JUMP(rx_software_interrupt(env, 0, pc + 1, RX_HOOK_BRK));
            break;
        }

        case 0x02: /* RTS */
            SET_JUMP(rx_pop(env, ex));
            break;

        case 0x03: /* NOP */
            break;

        case 0x04: /* BRA.A */
            SET_JUMP(pc + (uint32_t)rx_read_imm(&r, 3));
            break;

        case 0x05: { /* BSR.A */
            uint32_t target = pc + (uint32_t)rx_read_imm(&r, 3);
            rx_push(env, ex, pc + r.off);
            SET_JUMP(target);
            break;
        }

        case 0x08: case 0x09: case 0x0a: case 0x0b:
        case 0x0c: case 0x0d: case 0x0e: case 0x0f: /* BRA.S */
            SET_JUMP(pc + dsp3_map[b0 & 7]);
            break;

        case 0x10: case 0x11: case 0x12: case 0x13:
        case 0x14: case 0x15: case 0x16: case 0x17: /* BEQ.S */
        case 0x18: case 0x19: case 0x1a: case 0x1b:
        case 0x1c: case 0x1d: case 0x1e: case 0x1f: /* BNE.S */
            if(rx_condition_true(env, (b0 >> 3) & 1)) {
                SET_JUMP(pc + dsp3_map[b0 & 7]);
            }
            break;

        case 0x20: case 0x21: case 0x22: case 0x23:
        case 0x24: case 0x25: case 0x26: case 0x27:
        case 0x28: case 0x29: case 0x2a: case 0x2b:
        case 0x2c: case 0x2d: case 0x2e: case 0x2f: { /* B<cond>.B */
            int cond = b0 & 0xf;
            int8_t disp = (int8_t)rx_next8(&r);
            if(rx_condition_true(env, cond)) {
                SET_JUMP(pc + (uint32_t)disp);
            }
            break;
        }

        case 0x38: /* BRA.W */
            SET_JUMP(pc + (uint32_t)(int16_t)rx_next16(&r));
            break;

        case 0x39: { /* BSR.W */
            int16_t disp = (int16_t)rx_next16(&r);
            rx_push(env, ex, pc + r.off);
            SET_JUMP(pc + (uint32_t)disp);
            break;
        }

        case 0x3a: { /* BEQ.W */
            int16_t disp = (int16_t)rx_next16(&r);
            if(rx_condition_true(env, 0)) {
                SET_JUMP(pc + (uint32_t)disp);
            }
            break;
        }

        case 0x3b: { /* BNE.W */
            int16_t disp = (int16_t)rx_next16(&r);
            if(rx_condition_true(env, 1)) {
                SET_JUMP(pc + (uint32_t)disp);
            }
            break;
        }

        case 0x3c: case 0x3d: case 0x3e: { /* MOV #imm8, dsp5[Rn] */
            int size = 1 << (b0 - 0x3c);
            uint8_t b1 = rx_next8(&r);
            int d = (b1 >> 7) & 1;
            int dst = (b1 >> 4) & 7;
            int sppp = b1 & 0xf;
            uint32_t disp = (uint32_t)(((d << 4) | sppp) * size);
            uint8_t imm = rx_next8(&r);
            rx_write_mem(env, ex, GETR(dst) + disp, size, imm);
            break;
        }

        case 0x3f: { /* RTSD */
            uint8_t b1 = rx_next8(&r);
            int first = b1 >> 4;
            int last = b1 & 0xf;
            uint32_t disp = (uint32_t)(rx_next8(&r) * 4);
            int count;
            int i;
            if(first == 0) {
                result = -1;
                goto done;
            }
            count = last - first + 1;
            if(ex) {
                rx_set_r(env, 0, rx_get_r(env, 0) + disp - (uint32_t)count * 4u);
                for(i = first; i <= last; i++) {
                    rx_set_r(env, i, rx_pop(env, ex));
                }
                SET_JUMP(rx_pop(env, ex));
            }
            break;
        }

        case 0x01: /* DBT */
        case 0x07:
            result = -1;
            goto done;

        case 0x06: { /* MEMEX group */
            uint8_t b1 = rx_next8(&r);
            int mx = (b1 >> 6) & 3;
            int grp = (b1 >> 4) & 3;
            int op = (b1 >> 2) & 3;
            int ss = b1 & 3;

            if(grp == 2) {
                uint8_t op2 = rx_next8(&r);
                uint8_t b3 = rx_next8(&r);
                int rsrc = (b3 >> 4) & 0xf;
                int rdst = b3 & 0xf;
                int msize = rx_memex_size(mx);
                int msigned = rx_memex_signed(mx);
                uint32_t maddr = 0;
                uint32_t src;
                uint32_t dst = GETR(rdst);

                if(ss == 3) {
                    src = rx_apply_size(GETR(rsrc), msize, msigned);
                } else {
                    maddr = rx_disp_address(&r, ss, rsrc, msize);
                    src = rx_read_mem(env, ex, maddr, msize, msigned);
                }

                switch(op2) {
                    case 0x00:
                        SETR(rdst, rx_do_sub(env, ex, dst, src, !(env->psw & PSW_CARRY)));
                        break;
                    case 0x02:
                        SETR(rdst, rx_do_add(env, ex, dst, src, (env->psw & PSW_CARRY) != 0));
                        break;
                    case 0x04: /* max */
                        SETR(rdst, ((int32_t)dst > (int32_t)src) ? dst : src);
                        break;
                    case 0x05: /* min */
                        SETR(rdst, ((int32_t)dst < (int32_t)src) ? dst : src);
                        break;
                    case 0x06: { /* emul */
                        int64_t p = (int64_t)(int32_t)dst * (int64_t)(int32_t)src;
                        SETR(rdst, (uint32_t)p);
                        SETR((rdst + 1) & 0xf, (uint32_t)((uint64_t)p >> 32));
                        break;
                    }
                    case 0x07: { /* emulu */
                        uint64_t p = (uint64_t)dst * (uint64_t)src;
                        SETR(rdst, (uint32_t)p);
                        SETR((rdst + 1) & 0xf, (uint32_t)(p >> 32));
                        break;
                    }
                    case 0x08:
                        rx_do_div(env, ex, rdst, src, 1);
                        break;
                    case 0x09:
                        rx_do_div(env, ex, rdst, src, 0);
                        break;
                    case 0x0c: {
                        uint32_t v = dst & src;
                        rx_set_sz(env, ex, v, 4);
                        break;
                    }
                    case 0x0d: {
                        uint32_t v = dst ^ src;
                        SETR(rdst, v);
                        rx_set_sz(env, ex, v, 4);
                        break;
                    }
                    case 0x10: { /* xchg */
                        if(ss == 3) {
                            SETR(rsrc, dst);
                            SETR(rdst, src);
                        } else {
                            rx_write_mem(env, ex, maddr, msize, dst);
                            SETR(rdst, src);
                        }
                        break;
                    }
                    case 0x11:
                        SETR(rdst, rx_fpu(env, RX_FPU_ITOF, 0, src));
                        break;
                    case 0x15:
                        SETR(rdst, rx_fpu(env, RX_FPU_UTOF, 0, src));
                        break;
                    default:
                        result = -1;
                        goto done;
                }
                break;
            }

            if(grp == 3) {
                result = -1;
                goto done;
            }

            {
                uint8_t b2 = rx_next8(&r);
                int rs = (b2 >> 4) & 0xf;
                int rd = b2 & 0xf;
                uint32_t mv = rx_disp_load(&r, ex, ss, rs, rx_memex_size(mx), rx_memex_signed(mx));
                uint32_t dv = GETR(rd);

                if(grp == 0) {
                    switch(op) {
                        case 0: SETR(rd, rx_do_sub(env, ex, dv, mv, 0)); break;
                        case 1: rx_do_sub(env, ex, dv, mv, 0); break;
                        case 2: SETR(rd, rx_do_add(env, ex, dv, mv, 0)); break;
                        default: SETR(rd, dv * mv); break;
                    }
                } else {
                    if(op == 0) {
                        uint32_t v = dv & mv;
                        SETR(rd, v);
                        rx_set_sz(env, ex, v, 4);
                    } else if(op == 1) {
                        uint32_t v = dv | mv;
                        SETR(rd, v);
                        rx_set_sz(env, ex, v, 4);
                    } else {
                        result = -1;
                        goto done;
                    }
                }
            }
            break;
        }

        case 0x60: case 0x61: case 0x62: case 0x63:
        case 0x64: case 0x65: case 0x66: { /* ALU/MOV #imm4 */
            uint8_t b1 = rx_next8(&r);
            uint32_t imm = b1 >> 4;
            int rd = b1 & 0xf;
            uint32_t dst = GETR(rd);

            switch(b0) {
                case 0x60: SETR(rd, rx_do_sub(env, ex, dst, imm, 0)); break;
                case 0x61: rx_do_sub(env, ex, dst, imm, 0); break;
                case 0x62: SETR(rd, rx_do_add(env, ex, dst, imm, 0)); break;
                case 0x63: SETR(rd, dst * imm); break;
                case 0x64: {
                    uint32_t v = dst & imm;
                    SETR(rd, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
                case 0x65: {
                    uint32_t v = dst | imm;
                    SETR(rd, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
                default:
                    SETR(rd, imm);
                    break;
            }
            break;
        }

        case 0x67: { /* RTSD without register list */
            uint32_t disp = (uint32_t)(rx_next8(&r) * 4);
            if(ex) {
                rx_set_r(env, 0, rx_get_r(env, 0) + disp);
                SET_JUMP(rx_pop(env, ex));
            }
            break;
        }

        case 0x68: case 0x69: case 0x6a: case 0x6b:
        case 0x6c: case 0x6d: { /* SHLR/SHAR/SHLL #imm5, Rn */
            uint8_t b1 = rx_next8(&r);
            int count = ((b0 & 1) << 4) | ((b1 >> 4) & 0xf);
            int rd = b1 & 0xf;
            rx_do_shift(env, ex, (b0 - 0x68) / 2, count, rd, rd);
            break;
        }

        case 0x6e: { /* PUSHM */
            uint8_t b1 = rx_next8(&r);
            int first = (b1 >> 4) & 0xf;
            int last = b1 & 0xf;
            if(first == 0 || last == 0 || first >= last) {
                result = -1;
                goto done;
            }
            for(int i = last; i >= first; i--) {
                rx_push(env, ex, GETR(i));
            }
            break;
        }

        case 0x6f: { /* POPM */
            uint8_t b1 = rx_next8(&r);
            int first = (b1 >> 4) & 0xf;
            int last = b1 & 0xf;
            if(first == 0 || last == 0 || first >= last) {
                result = -1;
                goto done;
            }
            for(int i = first; i <= last; i++) {
                SETR(i, rx_pop(env, ex));
            }
            break;
        }

        case 0x70: case 0x71: case 0x72: case 0x73: { /* ADD #imm, Rsrc, Rdst */
            uint8_t b1 = rx_next8(&r);
            uint32_t imm = (uint32_t)rx_read_imm(&r, b0 & 3);
            SETR(b1 & 0xf, rx_do_add(env, ex, GETR((b1 >> 4) & 0xf), imm, 0));
            break;
        }

        case 0x74: case 0x75: case 0x76: case 0x77: { /* CMP/MUL/AND/OR #imm, Rn */
            uint8_t b1 = rx_next8(&r);
            int opsel = (b1 >> 4) & 0xf;
            int rd = b1 & 0xf;

            if(b0 == 0x75 && (opsel == 0x4 || opsel == 0x5)) {
                uint32_t imm8 = rx_next8(&r);
                if(opsel == 0x4) {
                    SETR(rd, imm8);
                } else {
                    rx_do_sub(env, ex, GETR(rd), imm8, 0);
                }
                break;
            }

            if(b0 == 0x75 && opsel == 0x6) { /* INT #imm8 */
                uint32_t vector = rx_next8(&r);
                if(!ex) {
                    break;
                }
                SET_JUMP(rx_software_interrupt(env, vector, pc + r.off, RX_HOOK_INT_BASE + vector));
                break;
            }

            if(b0 == 0x75 && opsel == 0x7) { /* MVTIPL */
                uint32_t ipl = rx_next8(&r);
                if(ex) {
                    if(rx_instruction_user_mode(env)) {
                        rx_raise_privileged(env);
                    }
                    env->psw = (env->psw & ~PSW_IPL_MASK) | ((ipl & 0xf) << PSW_IPL_SHIFT);
                }
                break;
            }

            if(opsel > 3) {
                result = -1;
                goto done;
            }

            {
                uint32_t imm = (uint32_t)rx_read_imm(&r, b0 & 3);
                uint32_t dst = GETR(rd);
                switch(opsel) {
                    case 0: rx_do_sub(env, ex, dst, imm, 0); break;
                    case 1: SETR(rd, dst * imm); break;
                    case 2: {
                        uint32_t v = dst & imm;
                        SETR(rd, v);
                        rx_set_sz(env, ex, v, 4);
                        break;
                    }
                    default: {
                        uint32_t v = dst | imm;
                        SETR(rd, v);
                        rx_set_sz(env, ex, v, 4);
                        break;
                    }
                }
            }
            break;
        }

        case 0x78: case 0x79: case 0x7a: case 0x7b:
        case 0x7c: case 0x7d: { /* BSET/BCLR/BTST #bit, Rn */
            uint8_t b1 = rx_next8(&r);
            int bit = ((b0 & 1) << 4) | ((b1 >> 4) & 0xf);
            int rd = b1 & 0xf;
            uint32_t val = GETR(rd);

            switch(b0 & 0xfe) {
                case 0x78:
                    SETR(rd, val | (1u << bit));
                    break;
                case 0x7a:
                    SETR(rd, val & ~(1u << bit));
                    break;
                default: {
                    uint32_t umb = val & (1u << bit);
                    rx_set_zc(env, ex, umb == 0, umb != 0);
                    break;
                }
            }
            break;
        }

        case 0x7e: { /* unary / push / pop / CR push/pop */
            uint8_t b1 = rx_next8(&r);
            int hi = (b1 >> 4) & 0xf;
            int lo = b1 & 0xf;

            switch(hi) {
                case 0x0: {
                    uint32_t v = ~GETR(lo);
                    SETR(lo, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
                case 0x1:
                    SETR(lo, rx_do_sub(env, ex, 0, GETR(lo), 0));
                    break;
                case 0x2: { /* abs */
                    int64_t sll = (int32_t)GETR(lo);
                    if(sll < 0) {
                        sll = -sll;
                    }
                    SETR(lo, (uint32_t)sll);
                    rx_set_osz(env, ex, sll, 4);
                    break;
                }
                case 0x3: /* sat */
                    if((env->psw & PSW_OVERFLOW) && (env->psw & PSW_SIGN)) {
                        SETR(lo, 0x7fffffffu);
                    } else if((env->psw & PSW_OVERFLOW) && !(env->psw & PSW_SIGN)) {
                        SETR(lo, 0x80000000u);
                    }
                    break;
                case 0x4: { /* shlr */
                    uint32_t v = GETR(lo);
                    uint32_t c = v & 1;
                    v = (v >> 1) | ((env->psw & PSW_CARRY) ? 0x80000000u : 0);
                    rx_set_szc(env, ex, v, 4, c != 0);
                    SETR(lo, v);
                    break;
                }
                case 0x5: { /* shll */
                    uint32_t v = GETR(lo);
                    uint32_t c = v & 0x80000000u;
                    v = (v << 1) | ((env->psw & PSW_CARRY) ? 1u : 0);
                    rx_set_szc(env, ex, v, 4, c != 0);
                    SETR(lo, v);
                    break;
                }
                case 0x6:
                case 0x7:
                    result = -1;
                    goto done;
                case 0x8:
                case 0x9:
                case 0xa: { /* push.b/w/l */
                    int psize = 1 << (hi - 8);
                    rx_push_sized(env, ex, rx_disp_load(&r, ex, 3, lo, psize, 1), psize);
                    break;
                }
                case 0xb: /* pop.l */
                    SETR(lo, rx_pop(env, ex));
                    break;
                case 0xc:
                case 0xd: { /* pushc */
                    int cr = ((b1 >> 4) & 1) * 16 + lo;
                    uint32_t v;
                    if(!rx_get_control_register(env, cr, &v) && !ex) {
                        v = 0;
                    }
                    rx_push(env, ex, v);
                    break;
                }
                default: { /* popc */
                    int cr = ((b1 >> 4) & 1) * 16 + lo;
                    uint32_t v = rx_pop(env, ex);
                    if(ex && !rx_set_control_register(env, cr, v)) {
                        result = -1;
                        goto done;
                    }
                    break;
                }
            }
            break;
        }

        case 0x7f: {
            uint8_t b1 = rx_next8(&r);
            int hi = b1 & 0xf0;

            if(hi == 0x00) {
                SET_JUMP(GETR(b1 & 0xf));
                break;
            }
            if(hi == 0x10) {
                rx_push(env, ex, pc + r.off);
                SET_JUMP(GETR(b1 & 0xf));
                break;
            }
            if(hi == 0x40 || hi == 0x50) {
                if(hi == 0x50) {
                    /* The branch base is the instruction address; only the
                     * saved return address is PC + instruction length. */
                    rx_push(env, ex, pc + r.off);
                }
                SET_JUMP(pc + GETR(b1 & 0xf));
                break;
            }
            if((b1 & 0xf0) == 0xa0) {
                uint32_t bit = rx_psw_flag_bit(b1);
                if(ex && !(rx_instruction_user_mode(env) && (bit & (PSW_I | PSW_U)))) {
                    env->psw |= bit;
                }
                break;
            }
            if((b1 & 0xf0) == 0xb0) {
                uint32_t bit = rx_psw_flag_bit(b1);
                if(ex && !(rx_instruction_user_mode(env) && (bit & (PSW_I | PSW_U)))) {
                    env->psw &= ~bit;
                }
                break;
            }

            switch(b1) {
                case 0x83: rx_do_scmpu(env, ex); break;
                case 0x87: rx_do_smovu(env, ex); break;
                case 0x8b: rx_do_smovb(env, ex); break;
                case 0x8f: rx_do_smovf(env, ex); break;
                case 0x93: rx_do_satr(env, ex); break;
                case 0x94: /* RTFI */
                    if(ex) {
                        if(rx_instruction_user_mode(env)) {
                            rx_raise_privileged(env);
                        }
                        env->psw = env->bpsw;
                        if(env->psw & PSW_PM) {
                            env->psw |= PSW_U;
                        }
                        env->link_flag = false;
                        rx_interrupt_return(env);
                        SET_JUMP(env->bpc);
                    }
                    break;
                case 0x95: /* RTE */
                    if(ex) {
                        uint32_t new_pc;
                        uint32_t new_psw;
                        if(rx_instruction_user_mode(env)) {
                            rx_raise_privileged(env);
                        }
                        new_pc = rx_pop(env, ex);
                        new_psw = rx_pop(env, ex);
                        env->psw = new_psw;
                        if(env->psw & PSW_PM) {
                            env->psw |= PSW_U;
                        }
                        env->link_flag = false;
                        rx_interrupt_return(env);
                        SET_JUMP(new_pc);
                    }
                    break;
                case 0x96: /* WAIT */
                    if(ex) {
                        if(rx_instruction_user_mode(env)) {
                            rx_raise_privileged(env);
                        }
                        /* The manual makes WAIT enable interrupts before the
                         * CPU stops, so a pending request can wake it. */
                        env->psw |= PSW_I;
                        env->wfi = true;
                        /* cpu_loop_exit skips the common PC update, but a
                         * wake-up must resume after WAIT, not at it. */
                        env->pc = pc + r.off;
                        env->exception_index = EXCP_WFI;
                        cpu_loop_exit(env);
                    }
                    break;
                default:
                    if((b1 & 0xfc) == 0x80) {
                        rx_do_suntil(env, ex, b1 & 3, 0);
                    } else if((b1 & 0xfc) == 0x84) {
                        rx_do_suntil(env, ex, b1 & 3, 1);
                    } else if((b1 & 0xfc) == 0x88) {
                        rx_do_sstr(env, ex, b1 & 3);
                    } else if((b1 & 0xfc) == 0x8c) {
                        rx_do_rmpa(env, ex, b1 & 3);
                    } else {
                        result = -1;
                        goto done;
                    }
                    break;
            }
            break;
        }

        case 0xf0: case 0xf1: case 0xf2: case 0xf3:
        case 0xf4: case 0xf5: case 0xf6: case 0xf7: { /* bit ops on memory */
            uint8_t b1 = rx_next8(&r);
            int bit = b1 & 7;
            int rdst = (b1 >> 4) & 0xf;
            int sd = b0 & 3;

            if(b0 >= 0xf4 && b0 <= 0xf6 && (b1 & 0xf) >= 0x8 && (b1 & 0xf) <= 0xa) {
                int psize = 1 << ((b1 & 0xf) - 8);
                int base_reg = (b1 >> 4) & 0xf;
                uint32_t address = rx_disp_address(&r, sd, base_reg, psize);
                rx_push_sized(env, ex, rx_read_mem(env, ex, address, psize, 0), psize);
                break;
            }

            if(sd == 3) {
                result = -1;
                goto done;
            }

            {
                uint32_t address = rx_disp_address(&r, sd, rdst, 1);
                uint32_t val = rx_read_mem(env, ex, address, 1, 0);
                if(b0 < 0xf4) {
                    int set = ((b1 >> 3) & 1) == 0;
                    uint32_t v = set ? (val | (1u << bit)) : (val & ~(1u << bit));
                    rx_write_mem(env, ex, address, 1, v);
                } else {
                    uint32_t umb = val & (1u << bit);
                    rx_set_zc(env, ex, umb == 0, umb != 0);
                }
            }
            break;
        }

        case 0xf8: case 0xf9: case 0xfa: case 0xfb: { /* MOV #imm, <dst> */
            int sd = b0 & 3;
            uint8_t b1 = rx_next8(&r);
            int rdst = (b1 >> 4) & 0xf;
            int im = (b1 >> 2) & 3;
            int sz = b1 & 3;
            int size;
            uint32_t addr = 0;
            uint32_t raw;
            int imm_bits;
            int zero_extend;
            uint32_t value;

            if(sz == 3) {
                result = -1;
                goto done;
            }
            size = 1 << sz;
            if(sd != 3) {
                addr = rx_disp_address(&r, sd, rdst, size);
            }

            switch(im) {
                case 0: raw = rx_next32(&r); break;
                case 1: raw = rx_next8(&r); break;
                case 2: raw = rx_next16(&r); break;
                default: raw = (uint32_t)rx_next8(&r) | ((uint32_t)rx_next8(&r) << 8) | ((uint32_t)rx_next8(&r) << 16); break;
            }

            imm_bits = (im == 0) ? 32 : ((im == 1) ? 8 : ((im == 2) ? 16 : 24));
            zero_extend = (im == 1 && sz == 0) || (im == 2 && sz == 1) || (im == 0 && sz == 2);
            value = zero_extend ? raw : (uint32_t)((int32_t)(raw << (32 - imm_bits)) >> (32 - imm_bits));

            if(sd == 3) {
                SETR(rdst, rx_apply_size(value, size, 1));
            } else {
                rx_write_mem(env, ex, addr, size, value);
            }
            break;
        }

        case 0xfc: {
            uint8_t b1 = rx_next8(&r);
            uint8_t b2 = rx_next8(&r);

            /* BSET/BCLR/BTST/BNOT Rsrc, <dst> (register bit index). */
            if((b1 & 0xf0) == 0x60) {
                int bit_op = (b1 >> 2) & 3;
                int sd = b1 & 3;
                int bdst = (b2 >> 4) & 0xf;
                int bsrc = b2 & 0xf;
                int size = (sd == 3) ? 4 : 1;
                int bit = (int)GETR(bsrc) & ((sd == 3) ? 0x1f : 0x07);
                uint32_t address = 0;
                uint32_t val;

                if(sd == 3) {
                    val = GETR(bdst);
                } else {
                    address = rx_disp_address(&r, sd, bdst, size);
                    val = rx_read_mem(env, ex, address, size, 0);
                }

                if(bit_op == 2) {
                    uint32_t umb = val & (1u << bit);
                    rx_set_zc(env, ex, umb == 0, umb != 0);
                } else {
                    if(bit_op == 0) {
                        val |= 1u << bit;
                    } else if(bit_op == 1) {
                        val &= ~(1u << bit);
                    } else {
                        val ^= 1u << bit;
                    }
                    if(sd == 3) {
                        SETR(bdst, val);
                    } else {
                        rx_write_mem(env, ex, address, size, val);
                    }
                }
                break;
            }

            /* XCHG Rsrc, Rdst */
            if((b1 & 0xfc) == 0x40) {
                int ss = b1 & 3;
                int xsrc = (b2 >> 4) & 0xf;
                int xdst = b2 & 0xf;
                if(ss == 3) {
                    uint32_t tmp = GETR(xdst);
                    SETR(xdst, GETR(xsrc));
                    SETR(xsrc, tmp);
                } else {
                    uint32_t address = rx_disp_address(&r, ss, xsrc, 1);
                    uint32_t mem = rx_read_mem(env, ex, address, 1, 0);
                    rx_write_mem(env, ex, address, 1, GETR(xdst));
                    SETR(xdst, mem);
                }
                break;
            }

            /* SC<cond>.sz */
            if((b1 & 0xf0) == 0xd0) {
                int sz = (b1 >> 2) & 3;
                int sd = b1 & 3;
                int cond = b2 & 0xf;
                if(sz == 3) {
                    result = -1;
                    goto done;
                }
                rx_disp_store(&r, ex, sd, (b2 >> 4) & 0xf, 1 << sz, rx_condition_true(env, cond) ? 1 : 0, 0);
                break;
            }

            /* BFMOV/BFMOVZ (RXv3) */
            if(b1 == 0x5a || b1 == 0x5e) {
                uint16_t field;
                int slsb, dlsb, width;
                int bsrc, bdst;
                uint32_t mask, extracted, destination_mask, original;

                if(!env->is_v3) {
                    result = -1;
                    goto done;
                }
                field = rx_next16(&r);
                dlsb = (field >> 5) & 31;
                slsb = (dlsb - (field & 31)) & 31;
                width = ((field >> 10) & 31) - dlsb;
                if(width <= 0) {
                    width += 32;
                }
                bsrc = (b2 >> 4) & 0xf;
                bdst = b2 & 0xf;
                mask = (width >= 32) ? 0xffffffffu : ((1u << width) - 1u);
                extracted = (GETR(bsrc) >> slsb) & mask;
                destination_mask = mask << dlsb;
                original = (b1 == 0x5a) ? 0 : GETR(bdst);
                SETR(bdst, (original & ~destination_mask) | ((extracted << dlsb) & destination_mask));
                break;
            }

            /* Single-precision FPU register/memory operations. */
            if(b1 >= 0x80 && b1 <= 0xa7) {
                int fop = b1 >> 2;
                int fsd = b1 & 3;
                int fsrc_reg = (b2 >> 4) & 0xf;
                int fdst_reg = b2 & 0xf;
                uint32_t fsrc = (fsd == 3) ? GETR(fsrc_reg)
                                           : rx_read_mem(env, ex, rx_disp_address(&r, fsd, fsrc_reg, 4), 4, 0);
                uint32_t fdst = GETR(fdst_reg);

                switch(fop) {
                    case 0x20: SETR(fdst_reg, rx_fpu(env, RX_FPU_SUB, fdst, fsrc)); break;
                    case 0x21: if(ex) rx_do_fcmp(env, fdst, fsrc, NULL); break;
                    case 0x22: case 0x23: case 0x24: SETR(fdst_reg, rx_fpu(env, fop - 0x20, fdst, fsrc)); break;
                    case 0x25: case 0x26: case 0x28: case 0x29:
                        SETR(fdst_reg, rx_fpu(env, fop - 0x20, fdst, fsrc)); break;
                    default:
                        result = -1;
                        goto done;
                }
                break;
            }

            /* ALU operations with an unsigned-byte memory operand. */
            {
                int alu_op = b1 >> 2;
                int alu_sd = b1 & 3;
                if(alu_sd != 3 &&
                   (alu_op == 12 || alu_op == 13 || alu_op == 17 || alu_op == 21)) {
                    int asrc = (b2 >> 4) & 0xf;
                    int adst = b2 & 0xf;
                    uint32_t address = rx_disp_address(&r, alu_sd, asrc, 1);
                    uint32_t value = rx_read_mem(env, ex, address, 1, 0);
                    uint32_t dst = GETR(adst);

                    switch(alu_op) {
                        case 12:
                            rx_set_sz(env, ex, dst & value, 4);
                            break;
                        case 13: {
                            uint32_t v = dst ^ value;
                            SETR(adst, v);
                            rx_set_sz(env, ex, v, 4);
                            break;
                        }
                        case 17:
                            SETR(adst, rx_fpu(env, RX_FPU_ITOF, 0, value));
                            break;
                        default:
                            SETR(adst, rx_fpu(env, RX_FPU_UTOF, 0, value));
                            break;
                    }
                    break;
                }
            }

            /* BMCnd/BNOT with immediate bit index. */
            if(b1 >= 0xe0) {
                int bmc_sd = b1 & 3;
                int bmc_bit = (b1 >> 2) & 7;
                int bmc_cond = b2 & 0xf;
                int bmc_dst = (b2 >> 4) & 0xf;
                uint32_t bmc_address = 0;
                uint32_t bmc_value;

                if(bmc_sd == 3) {
                    bmc_value = GETR(bmc_dst);
                } else {
                    bmc_address = rx_disp_address(&r, bmc_sd, bmc_dst, 1);
                    bmc_value = rx_read_mem(env, ex, bmc_address, 1, 0);
                }

                if(bmc_cond == 15) {
                    bmc_value ^= 1u << bmc_bit;
                } else if(rx_condition_true(env, bmc_cond)) {
                    bmc_value |= 1u << bmc_bit;
                } else {
                    bmc_value &= ~(1u << bmc_bit);
                }

                if(bmc_sd == 3) {
                    SETR(bmc_dst, bmc_value);
                } else {
                    rx_write_mem(env, ex, bmc_address, 1, bmc_value);
                }
                break;
            }

            {
                int rsrc = (b2 >> 4) & 0xf;
                int rdst = b2 & 0xf;
                switch(b1) {
                    case 0x03:
                        SETR(rdst, rx_do_sub(env, ex, GETR(rdst), GETR(rsrc), !(env->psw & PSW_CARRY)));
                        break;
                    case 0x07:
                        SETR(rdst, rx_do_sub(env, ex, 0, GETR(rsrc), 0));
                        break;
                    case 0x0b:
                        SETR(rdst, rx_do_add(env, ex, GETR(rdst), GETR(rsrc), (env->psw & PSW_CARRY) != 0));
                        break;
                    case 0x0f: {
                        int64_t sll = (int32_t)GETR(rsrc);
                        if(sll < 0) {
                            sll = -sll;
                        }
                        SETR(rdst, (uint32_t)sll);
                        rx_set_osz(env, ex, sll, 4);
                        break;
                    }
                    case 0x13:
                        SETR(rdst, ((int32_t)GETR(rdst) > (int32_t)GETR(rsrc)) ? GETR(rdst) : GETR(rsrc));
                        break;
                    case 0x17:
                        SETR(rdst, ((int32_t)GETR(rdst) < (int32_t)GETR(rsrc)) ? GETR(rdst) : GETR(rsrc));
                        break;
                    case 0x1b: {
                        int64_t p = (int64_t)(int32_t)GETR(rdst) * (int64_t)(int32_t)GETR(rsrc);
                        SETR(rdst, (uint32_t)p);
                        SETR((rdst + 1) & 0xf, (uint32_t)((uint64_t)p >> 32));
                        break;
                    }
                    case 0x1f: {
                        uint64_t p = (uint64_t)GETR(rdst) * (uint64_t)GETR(rsrc);
                        SETR(rdst, (uint32_t)p);
                        SETR((rdst + 1) & 0xf, (uint32_t)(p >> 32));
                        break;
                    }
                    case 0x23:
                        rx_do_div(env, ex, rdst, GETR(rsrc), 1);
                        break;
                    case 0x27:
                        rx_do_div(env, ex, rdst, GETR(rsrc), 0);
                        break;
                    case 0x33: {
                        uint32_t v = GETR(rdst) & GETR(rsrc);
                        rx_set_sz(env, ex, v, 4);
                        break;
                    }
                    case 0x37: {
                        uint32_t v = GETR(rdst) ^ GETR(rsrc);
                        SETR(rdst, v);
                        rx_set_sz(env, ex, v, 4);
                        break;
                    }
                    case 0x3b: {
                        uint32_t v = ~GETR(rsrc);
                        SETR(rdst, v);
                        rx_set_sz(env, ex, v, 4);
                        break;
                    }
                    case 0x47:
                        SETR(rdst, rx_fpu(env, RX_FPU_ITOF, 0, GETR(rsrc)));
                        break;
                    case 0x4b:
                        if(rx_condition_true(env, 0)) {
                            SETR(rdst, GETR(rsrc));
                        }
                        break;
                    case 0x4f:
                        if(rx_condition_true(env, 1)) {
                            SETR(rdst, GETR(rsrc));
                        }
                        break;
                    case 0x57:
                        SETR(rdst, rx_fpu(env, RX_FPU_UTOF, 0, GETR(rsrc)));
                        break;
                    default:
                        result = -1;
                        goto done;
                }
            }
            break;
        }

        case 0xfd: {
            uint8_t b1 = rx_next8(&r);

            if(b1 <= 0x0f || b1 == 0x17 || b1 == 0x18 || b1 == 0x19 || b1 == 0x1e || b1 == 0x1f ||
               (b1 >= 0x44 && b1 <= 0x4f)) {
                uint8_t b2 = rx_next8(&r);
                int selector = (b2 >> 4) & 7;
                if((b1 == 0x17 && selector != 0 && selector != 1 && selector != 3) ||
                   (b1 >= 0x44 && (b1 & 7) < 4)) {
                    result = -1;
                    goto done;
                }
                if(ex) {
                    if(b1 <= 0x0f || b1 >= 0x44) {
                        int mode = b1 >= 0x44 ? RX_DSP_SUB : (b1 & 4) ? RX_DSP_ADD : RX_DSP_SET;
                        rx_dsp_mul(env, mode, b1 & 3, (b1 >> 3) & 1, GETR(b2 >> 4), GETR(b2 & 15));
                    } else if(b1 == 0x17) {
                        rx_dsp_mvtac(env, b2 >> 7, selector, GETR(b2 & 15));
                    } else if(b1 == 0x18 || b1 == 0x19) {
                        rx_dsp_rac(env, b2 >> 7, (b2 & 0x10) ? 2 : 1, b1 == 0x19, (b2 & 0x40) != 0);
                    } else {
                        uint32_t value = rx_dsp_mvfac(env, b2 >> 7, selector & 3,
                                                     b1 == 0x1e ? 2 : (b2 >> 6) & 1);
                        SETR(b2 & 15, value);
                    }
                }
                break;
            }

            /* Post-increment / pre-decrement moves, MOVCO/MOVLI. */
            if((b1 >= 0x20 && b1 <= 0x2f) || b1 == 0x38 || b1 == 0x39 || b1 == 0x3c || b1 == 0x3d) {
                uint8_t b2 = rx_next8(&r);
                int base_reg = (b2 >> 4) & 0xf;
                int data_reg = b2 & 0xf;

                if(b1 >= 0x28 && b1 <= 0x2a) {
                    int size = 1 << (b1 - 0x28);
                    uint32_t address = GETR(base_reg);
                    SETR(data_reg, rx_read_mem(env, ex, address, size, 1));
                    SETR(base_reg, address + (uint32_t)size);
                } else if(b1 >= 0x2c && b1 <= 0x2e) {
                    int size = 1 << (b1 - 0x2c);
                    uint32_t address = GETR(base_reg) - (uint32_t)size;
                    SETR(base_reg, address);
                    SETR(data_reg, rx_read_mem(env, ex, address, size, 1));
                } else if(b1 == 0x2f) {
                    SETR(data_reg, rx_read_mem(env, ex, GETR(base_reg), 4, 0));
                    if(ex) {
                        env->link_flag = true;
                    }
                } else if(b1 >= 0x38 && b1 <= 0x39) {
                    int size = 1 << (b1 - 0x38);
                    uint32_t address = GETR(base_reg);
                    SETR(data_reg, rx_read_mem(env, ex, address, size, 0));
                    SETR(base_reg, address + (uint32_t)size);
                } else if(b1 == 0x3c || b1 == 0x3d) {
                    int size = 1 << (b1 - 0x3c);
                    uint32_t address = GETR(base_reg) - (uint32_t)size;
                    SETR(base_reg, address);
                    SETR(data_reg, rx_read_mem(env, ex, address, size, 0));
                } else if(b1 >= 0x20 && b1 <= 0x22) {
                    int size = 1 << (b1 - 0x20);
                    uint32_t address = GETR(base_reg);
                    rx_write_mem(env, ex, address, size, GETR(data_reg));
                    SETR(base_reg, address + (uint32_t)size);
                } else if(b1 >= 0x24 && b1 <= 0x26) {
                    int size = 1 << (b1 - 0x24);
                    uint32_t address = GETR(base_reg) - (uint32_t)size;
                    SETR(base_reg, address);
                    rx_write_mem(env, ex, address, size, GETR(data_reg));
                } else if(b1 == 0x27) { /* MOVCO */
                    if(ex) {
                        if(env->link_flag) {
                            rx_stl(env, GETR(base_reg), GETR(data_reg));
                            rx_set_r(env, data_reg, 0);
                        } else {
                            rx_set_r(env, data_reg, 1);
                        }
                        env->link_flag = false;
                    }
                } else {
                    result = -1;
                    goto done;
                }
                break;
            }

            /* ROTR/ROTL #imm, Rn */
            if(b1 >= 0x6c && b1 <= 0x6f) {
                uint8_t b2 = rx_next8(&r);
                int count = ((b1 & 1) << 4) | ((b2 >> 4) & 0xf);
                int rd = b2 & 0xf;
                uint32_t v = GETR(rd);
                int carry;
                for(int i = 0; i < count; i++) {
                    if(b1 & 2) {
                        v = (v << 1) | (v >> 31);
                    } else {
                        v = (v >> 1) | (v << 31);
                    }
                }
                /* The output bit is the destination bit after the rotation,
                 * including a rotation amount of zero. */
                carry = (b1 & 2) ? ((v & 1) != 0) : ((v >> 31) != 0);
                rx_set_szc(env, ex, v, 4, carry);
                SETR(rd, v);
                break;
            }

            if(b1 == 0x72) { /* Floating-point operation #imm32, Rn */
                uint8_t b2 = rx_next8(&r);
                uint32_t imm = rx_next32(&r);
                int rd = b2 & 0xf;
                uint32_t dst = GETR(rd);
                switch(b2 >> 4) {
                    case 0: SETR(rd, rx_fpu(env, RX_FPU_SUB, dst, imm)); break;
                    case 1: if(ex) rx_do_fcmp(env, dst, imm, NULL); break;
                    case 2: case 3: case 4: SETR(rd, rx_fpu(env, b2 >> 4, dst, imm)); break;
                    default: result = -1; goto done;
                }
                break;
            }

            if(b1 == 0x76) { /* SAVE/RSTR */
                uint8_t b2;
                int sub;
                if(!env->is_v3) {
                    result = -1;
                    goto done;
                }
                b2 = rx_next8(&r);
                sub = (b2 >> 4) & 0xf;
                /* SAVE and RSTR are privileged instructions in RXv3. */
                if(ex && rx_instruction_user_mode(env)) {
                    rx_raise_privileged(env);
                }
                if(sub == 0xc || sub == 0xd) {
                    int bank = (int)GETR(b2 & 0xf);
                    (void)rx_next8(&r);
                    if(ex) {
                        if(sub == 0xc) {
                            rx_do_save(env, bank);
                        } else if(!rx_do_restore(env, bank)) {
                            result = -1;
                            goto done;
                        }
                    }
                } else if(sub == 0xe || sub == 0xf) {
                    int bank = (int)rx_next8(&r);
                    if(ex) {
                        if(sub == 0xe) {
                            rx_do_save(env, bank);
                        } else if(!rx_do_restore(env, bank)) {
                            result = -1;
                            goto done;
                        }
                    }
                } else {
                    result = -1;
                    goto done;
                }
                break;
            }

            /* BMCnd/BNOT #imm:5, Rn */
            if(b1 >= 0xe0) {
                uint8_t b2 = rx_next8(&r);
                int bit = b1 & 0x1f;
                int cond = (b2 >> 4) & 0xf;
                int rd = b2 & 0xf;
                uint32_t value = GETR(rd);

                if(cond == 15) {
                    value ^= 1u << bit;
                } else if(rx_condition_true(env, cond)) {
                    value |= 1u << bit;
                } else {
                    value &= ~(1u << bit);
                }
                SETR(rd, value);
                break;
            }

            /* Immediate ALU / STZ / STNZ / MVTC #imm, CR */
            if((b1 & 0xf0) == 0x70) {
                int im = (b1 >> 2) & 3;
                uint8_t b2 = rx_next8(&r);

                if((b1 & 3) == 3) { /* MVTC #imm, CR */
                    int cr = ((b2 >> 4) & 1) * 16 + (b2 & 0xf);
                    uint32_t v = (uint32_t)rx_read_imm(&r, im);
                    if(ex && !rx_set_control_register(env, cr, v)) {
                        result = -1;
                        goto done;
                    }
                    break;
                }
                if((b1 & 3) != 0) {
                    result = -1;
                    goto done;
                }

                {
                    int opn = (b2 >> 4) & 0xf;
                    int rd = b2 & 0xf;
                    uint32_t imm = (uint32_t)rx_read_imm(&r, im);
                    uint32_t dst = GETR(rd);

                    switch(opn) {
                        case 0x2:
                            SETR(rd, rx_do_add(env, ex, dst, imm, (env->psw & PSW_CARRY) != 0));
                            break;
                        case 0x4:
                            SETR(rd, ((int32_t)dst > (int32_t)imm) ? dst : imm);
                            break;
                        case 0x5:
                            SETR(rd, ((int32_t)dst < (int32_t)imm) ? dst : imm);
                            break;
                        case 0x6: {
                            int64_t p = (int64_t)(int32_t)dst * (int64_t)(int32_t)imm;
                            SETR(rd, (uint32_t)p);
                            SETR((rd + 1) & 0xf, (uint32_t)((uint64_t)p >> 32));
                            break;
                        }
                        case 0x7: {
                            uint64_t p = (uint64_t)dst * (uint64_t)imm;
                            SETR(rd, (uint32_t)p);
                            SETR((rd + 1) & 0xf, (uint32_t)(p >> 32));
                            break;
                        }
                        case 0x8:
                            rx_do_div(env, ex, rd, imm, 1);
                            break;
                        case 0x9:
                            rx_do_div(env, ex, rd, imm, 0);
                            break;
                        case 0xc: {
                            uint32_t v = dst & imm;
                            rx_set_sz(env, ex, v, 4);
                            break;
                        }
                        case 0xd: {
                            uint32_t v = dst ^ imm;
                            SETR(rd, v);
                            rx_set_sz(env, ex, v, 4);
                            break;
                        }
                        case 0xe:
                            if(rx_condition_true(env, 0)) {
                                SETR(rd, imm);
                            }
                            break;
                        case 0xf:
                            if(rx_condition_true(env, 1)) {
                                SETR(rd, imm);
                            }
                            break;
                        default:
                            result = -1;
                            goto done;
                    }
                }
                break;
            }

            switch(b1) {
                case 0x60: case 0x61: case 0x62: { /* SHLR/SHAR/SHLL Rs, Rd */
                    uint8_t b2 = rx_next8(&r);
                    rx_do_shift(env, ex, b1 - 0x60, (int)(GETR((b2 >> 4) & 0xf) & 31), b2 & 0xf, b2 & 0xf);
                    break;
                }
                case 0x64: { /* ROTR Rs, Rd */
                    uint8_t b2 = rx_next8(&r);
                    int count = (int)GETR((b2 >> 4) & 0xf) & 31;
                    int rd = b2 & 0xf;
                    uint32_t v = GETR(rd);
                    int c;
                    for(int i = 0; i < count; i++) {
                        v = (v >> 1) | (v << 31);
                    }
                    c = (v >> 31) != 0;
                    rx_set_szc(env, ex, v, 4, c);
                    SETR(rd, v);
                    break;
                }
                case 0x65: { /* REVW */
                    uint8_t b2 = rx_next8(&r);
                    uint32_t v = GETR((b2 >> 4) & 0xf);
                    SETR(b2 & 0xf, ((v >> 8) & 0x00ff00ffu) | ((v << 8) & 0xff00ff00u));
                    break;
                }
                case 0x66: { /* ROTL Rs, Rd */
                    uint8_t b2 = rx_next8(&r);
                    int count = (int)GETR((b2 >> 4) & 0xf) & 31;
                    int rd = b2 & 0xf;
                    uint32_t v = GETR(rd);
                    int c;
                    for(int i = 0; i < count; i++) {
                        v = (v << 1) | (v >> 31);
                    }
                    c = (v & 1) != 0;
                    rx_set_szc(env, ex, v, 4, c);
                    SETR(rd, v);
                    break;
                }
                case 0x67: { /* REVL */
                    uint8_t b2 = rx_next8(&r);
                    uint32_t v = GETR((b2 >> 4) & 0xf);
                    SETR(b2 & 0xf, ((v >> 24) & 0xffu) | ((v >> 8) & 0xff00u) | ((v << 8) & 0xff0000u) |
                                        ((v << 24) & 0xff000000u));
                    break;
                }
                case 0x68: case 0x69: { /* MVTC Rsrc, CR */
                    uint8_t b2 = rx_next8(&r);
                    int rsrc = (b2 >> 4) & 0xf;
                    int cr = ((b1 & 1) * 16) + (b2 & 0xf);
                    if(ex && !rx_set_control_register(env, cr, GETR(rsrc))) {
                        result = -1;
                        goto done;
                    }
                    break;
                }
                case 0x6a: case 0x6b: { /* MVFC CR, Rdst */
                    uint8_t b2 = rx_next8(&r);
                    int rdst = b2 & 0xf;
                    int cr = ((b1 & 1) * 16) + ((b2 >> 4) & 0xf);
                    uint32_t v;
                    if(!rx_get_control_register(env, cr, &v)) {
                        result = -1;
                        goto done;
                    }
                    SETR(rdst, v);
                    break;
                }
                default:
                    if((b1 & 0xe0) == 0x80) { /* SHLR #imm, Rsrc, Rdst */
                        int count = ((b1 >> 4) & 1) * 16 + (b1 & 0xf);
                        uint8_t b2 = rx_next8(&r);
                        rx_do_shift(env, ex, 0, count, (b2 >> 4) & 0xf, b2 & 0xf);
                    } else if((b1 & 0xe0) == 0xa0) { /* SHAR #imm */
                        int count = ((b1 >> 4) & 1) * 16 + (b1 & 0xf);
                        uint8_t b2 = rx_next8(&r);
                        rx_do_shift(env, ex, 1, count, (b2 >> 4) & 0xf, b2 & 0xf);
                    } else if((b1 & 0xe0) == 0xc0) { /* SHLL #imm */
                        int count = ((b1 >> 4) & 1) * 16 + (b1 & 0xf);
                        uint8_t b2 = rx_next8(&r);
                        rx_do_shift(env, ex, 2, count, (b2 >> 4) & 0xf, b2 & 0xf);
                    } else if((b1 & 0xe0) == 0xe0) { /* BN0T #imm, Rn */
                        uint8_t b2 = rx_next8(&r);
                        if((b2 & 0xf0) != 0xf0) {
                            result = -1;
                            goto done;
                        }
                        SETR(b2 & 0xf, GETR(b2 & 0xf) ^ (1u << (b1 & 0x1f)));
                    } else {
                        result = -1;
                        goto done;
                    }
                    break;
            }
            break;
        }

        case 0xfe: { /* Indexed register-indirect MOV/MOVU */
            uint8_t b1 = rx_next8(&r);
            uint8_t b2 = rx_next8(&r);
            int mode = (b1 >> 6) & 3;
            int sz = (b1 >> 4) & 3;
            int isrc = b1 & 0xf;
            int bsrc = (b2 >> 4) & 0xf;
            int rdst = b2 & 0xf;
            int size;
            uint32_t addr;

            if(sz == 3) {
                result = -1;
                goto done;
            }
            size = 1 << sz;
            addr = GETR(isrc) * (uint32_t)size + GETR(bsrc);

            if(mode == 1) {
                SETR(rdst, rx_read_mem(env, ex, addr, size, 1));
            } else if(mode == 3) {
                SETR(rdst, rx_read_mem(env, ex, addr, size, 0));
            } else if(mode == 0) {
                rx_write_mem(env, ex, addr, size, GETR(rdst));
            } else {
                result = -1;
                goto done;
            }
            break;
        }

        case 0xff: { /* Three-register ALU */
            uint8_t b1 = rx_next8(&r);
            uint8_t b2 = rx_next8(&r);
            int op = (b1 >> 4) & 0xf;
            int rdst = b1 & 0xf;
            int srca = (b2 >> 4) & 0xf;
            int srcb = b2 & 0xf;
            uint32_t a = GETR(srca);
            uint32_t b = GETR(srcb);

            switch(op) {
                case 0x0: SETR(rdst, rx_do_sub(env, ex, b, a, 0)); break;
                case 0x2: SETR(rdst, rx_do_add(env, ex, b, a, 0)); break;
                case 0x3: SETR(rdst, b * a); break;
                case 0x4: {
                    uint32_t v = b & a;
                    SETR(rdst, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
                case 0x5: {
                    uint32_t v = b | a;
                    SETR(rdst, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
                case 0x6: {
                    uint32_t v = b ^ a;
                    SETR(rdst, v);
                    rx_set_sz(env, ex, v, 4);
                    break;
                }
                case 0x8: case 0xa: case 0xb: SETR(rdst, rx_fpu(env, op - 8, b, a)); break;
                default:
                    result = -1;
                    goto done;
            }
            break;
        }

        default:
            result = -1;
            goto done;
    }

    result = (int)r.off;

done:
    if(ex && result >= 0) {
        env->pc = has_jump ? jump : (pc + r.off);
    }
    return result;

#undef GETR
#undef SETR
#undef SET_JUMP
}

int rx_decode_insn(CPUState *env, uint32_t pc, RXInsn *insn, uint32_t *fault_address)
{
    return rx_decode_insn_inner(env, pc, insn, fault_address, NULL);
}

void helper_rx_exec(CPUState *env, target_ulong pc)
{
    RXInsn insn;
    int result;

    rx_helper_retaddr = GETPC_INTERNAL();
    env->interpreter_mode = env->psw & (PSW_U | PSW_PM);
    (void)rx_decode_insn_inner(env, pc, &insn, NULL, rx_helper_retaddr);
    if(!insn.valid) {
        env->exception_index = EXCP_RX_ILLEGAL_INSTRUCTION;
        cpu_loop_exit(env);
    }
    result = rx_execute(env, pc, 1, &insn);
    if(result < 0) {
        env->exception_index = EXCP_RX_ILLEGAL_INSTRUCTION;
        cpu_loop_exit(env);
    }
}

void helper_rx_debug(CPUState *env)
{
    env->exception_index = EXCP_DEBUG;
    cpu_loop_exit(env);
}

void HELPER(rx_exception)(CPUState *env, uint32_t exception)
{
    env->exception_index = exception;
    cpu_loop_exit(env);
}

void HELPER(rx_fetch_fault)(CPUState *env, target_ulong pc, target_ulong address)
{
    rx_helper_retaddr = GETPC_INTERNAL();
    env->pc = pc;
    (void)ldub_code_inner(address, rx_helper_retaddr);
    /* The block still contains the fetch-fault helper, so discard it to
     * translate the newly fetched instruction on the next lookup. */
    tb_phys_invalidate(env->current_tb, -1);
    cpu_loop_exit(env);
}

void HELPER(rx_profiler_sp)(CPUState *env, target_ulong pc)
{
    uint32_t stack_pointer = rx_get_active_sp(env);

    if(!env->profiler_sp_valid) {
        env->profiler_sp = stack_pointer;
        env->profiler_sp_valid = true;
    } else if(env->profiler_sp != stack_pointer) {
        tlib_profiler_announce_stack_pointer_change(pc, env->profiler_sp, stack_pointer,
                                                    env->instructions_count_total_value);
        env->profiler_sp = stack_pointer;
    }
}

target_ulong HELPER(rx_movli)(CPUState *env, target_ulong address)
{
    rx_helper_retaddr = GETPC_INTERNAL();
    env->interpreter_mode = env->psw & (PSW_U | PSW_PM);
    uint32_t value = rx_ldl(env, address);

    env->link_flag = true;
    return value;
}

target_ulong HELPER(rx_movco)(CPUState *env, target_ulong address, target_ulong value)
{
    rx_helper_retaddr = GETPC_INTERNAL();
    env->interpreter_mode = env->psw & (PSW_U | PSW_PM);
    if(!env->link_flag) {
        env->link_flag = false;
        return 1;
    }

    rx_write_mem_checked(env, address, 4, value);
    env->link_flag = false;
    return 0;
}

void HELPER(rx_bank)(CPUState *env, uint32_t operation, uint32_t bank)
{
    rx_helper_retaddr = GETPC_INTERNAL();
    env->interpreter_mode = env->psw & (PSW_U | PSW_PM);
    if(rx_instruction_user_mode(env)) {
        env->exception_index = EXCP_RX_PRIVILEGED_INSTRUCTION;
        cpu_loop_exit(env);
    }

    if(operation == 0) {
        rx_do_save(env, bank);
    } else if(!rx_do_restore(env, bank)) {
        env->exception_index = EXCP_RX_ILLEGAL_INSTRUCTION;
        cpu_loop_exit(env);
    }
}

void HELPER(rx_complex)(CPUState *env, uint32_t operation, uint32_t argument)
{
    rx_helper_retaddr = GETPC_INTERNAL();
    env->interpreter_mode = env->psw & (PSW_U | PSW_PM);

    switch(operation) {
        case RX_COMPLEX_BRK:
            env->pc = rx_software_interrupt(env, 0, env->pc + 1, RX_HOOK_BRK);
            break;
        case RX_COMPLEX_INT:
            env->pc = rx_software_interrupt(env, argument, env->pc + 3, RX_HOOK_INT_BASE + argument);
            break;
        case RX_COMPLEX_MVTIPL:
            if(rx_instruction_user_mode(env)) {
                env->exception_index = EXCP_RX_PRIVILEGED_INSTRUCTION;
                cpu_loop_exit(env);
            }
            env->psw = (env->psw & ~PSW_IPL_MASK) | ((argument & 15) << PSW_IPL_SHIFT);
            break;
        case RX_COMPLEX_SCMPU:
            rx_do_scmpu(env, 1);
            break;
        case RX_COMPLEX_SMOVU:
            rx_do_smovu(env, 1);
            break;
        case RX_COMPLEX_SMOVB:
            rx_do_smovb(env, 1);
            break;
        case RX_COMPLEX_SMOVF:
            rx_do_smovf(env, 1);
            break;
        case RX_COMPLEX_SUNTIL:
        case RX_COMPLEX_SWHILE:
            rx_do_suntil(env, 1, argument, operation == RX_COMPLEX_SWHILE);
            break;
        case RX_COMPLEX_SSTR:
            rx_do_sstr(env, 1, argument);
            break;
        case RX_COMPLEX_RMPA:
            rx_do_rmpa(env, 1, argument);
            break;
        case RX_COMPLEX_RTFI:
            if(rx_instruction_user_mode(env)) {
                env->exception_index = EXCP_RX_PRIVILEGED_INSTRUCTION;
                cpu_loop_exit(env);
            }
            env->psw = env->bpsw;
            if(env->psw & PSW_PM) {
                env->psw |= PSW_U;
            }
            env->link_flag = false;
            rx_interrupt_return(env);
            env->pc = env->bpc;
            cpu_loop_exit(env);
            break;
        case RX_COMPLEX_RTE: {
            if(rx_instruction_user_mode(env)) {
                env->exception_index = EXCP_RX_PRIVILEGED_INSTRUCTION;
                cpu_loop_exit(env);
            }
            uint32_t new_pc = rx_pop(env, 1);
            uint32_t new_psw = rx_pop(env, 1);
            env->psw = new_psw;
            if(env->psw & PSW_PM) {
                env->psw |= PSW_U;
            }
            env->link_flag = false;
            rx_interrupt_return(env);
            env->pc = new_pc;
            cpu_loop_exit(env);
            break;
        }
        case RX_COMPLEX_WAIT:
            if(rx_instruction_user_mode(env)) {
                env->exception_index = EXCP_RX_PRIVILEGED_INSTRUCTION;
                cpu_loop_exit(env);
            }
            env->psw |= PSW_I;
            env->wfi = true;
            env->pc += 2;
            env->exception_index = EXCP_WFI;
            cpu_loop_exit(env);
            break;
        default:
            tlib_abortf("Invalid RX complex operation %u", operation);
    }
}

/* Called by the generic softmmu layer. RX has a flat, identity mapped address
 * space, so filling a TLB entry never fails. */
int arch_tlb_fill(CPUState *env1, target_ulong addr, int access_type, int mmu_idx, void *retaddr, int no_page_fault,
                  int access_width, target_phys_addr_t *paddr)
{
    CPUState *saved_env = env;
    int ret;

    (void)access_width;
    (void)retaddr;
    env = env1;
    ret = cpu_handle_mmu_fault(env, addr, access_type, mmu_idx, no_page_fault, paddr);
    env = saved_env;
    return ret;
}

void arch_raise_mmu_fault_exception(CPUState *env, int errcode, int access_type, target_ulong address, void *retaddr)
{
    (void)errcode;
    (void)access_type;
    (void)address;
    (void)retaddr;
    /* Identity mapping: no MMU fault can be raised. */
    env->exception_index = EXCP_RX_ILLEGAL_INSTRUCTION;
    cpu_loop_exit(env);
}
