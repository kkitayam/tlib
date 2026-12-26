/*
 * Renesas RX structural decoder and TCG helper implementations.
 */

#include <stdint.h>

#include "cpu.h"
#include "helper.h"
#include "arch_callbacks.h"
#include "callbacks.h"

#include "softmmu_exec.h"

static __thread void *rx_helper_retaddr;
/* Mode captured at helper entry. A host callback may change PSW between
 * accesses made by one instruction, so keep the dispatch mode throughout
 * the helper, as the TB does. */
static __thread uint32_t rx_helper_mode;

static bool rx_instruction_user_mode(void)
{
    return (rx_helper_mode & PSW_PM) != 0;
}

static uint32_t *rx_instruction_sp(CPUState *env)
{
    return (rx_helper_mode & PSW_U) ? &env->usp : &env->isp;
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
    if(rx_instruction_user_mode()) {
        return ldub_user_inner(addr, rx_helper_retaddr);
    }
    return ldub_kernel_inner(addr, rx_helper_retaddr);
}

static inline uint16_t rx_lduw(CPUState *env, uint32_t addr)
{
    if(rx_instruction_user_mode()) {
        return lduw_user_inner(addr, rx_helper_retaddr);
    }
    return lduw_kernel_inner(addr, rx_helper_retaddr);
}

static inline uint32_t rx_ldl(CPUState *env, uint32_t addr)
{
    if(rx_instruction_user_mode()) {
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
    if(rx_instruction_user_mode()) {
        stb_user_inner(addr, value, rx_helper_retaddr);
    } else {
        stb_kernel_inner(addr, value, rx_helper_retaddr);
    }
}

static inline void rx_stw(CPUState *env, uint32_t addr, uint16_t value)
{
    if(rx_instruction_user_mode()) {
        stw_user_inner(addr, value, rx_helper_retaddr);
    } else {
        stw_kernel_inner(addr, value, rx_helper_retaddr);
    }
}

static inline void rx_stl(CPUState *env, uint32_t addr, uint32_t value)
{
    if(rx_instruction_user_mode()) {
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
    int mmu_idx = (rx_helper_mode & PSW_PM) ? MMU_USER_IDX : MMU_KERNEL_IDX;

    rx_write_mem(env, 1, addr, size, value);
    if(tb != NULL) {
        uint32_t flags = helper_rx_store_check(env, tb, addr, size, mmu_idx);
        if(flags >= 2) {
            helper_rx_store_flush(env);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* PSW helpers                                                               */
/* ------------------------------------------------------------------------- */

static const uint32_t rx_b2_mask[5] = { 0, 0xff, 0xffff, 0xffffff, 0xffffffffu };
static const uint32_t rx_b2_sign[5] = { 0, 0x80, 0x8000, 0x800000, 0x80000000u };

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

static void rx_set_zc(CPUState *env, int ex, int z, int c)
{
    if(ex) {
        env->psw = (env->psw & ~(PSW_CARRY | PSW_ZERO)) | (c ? PSW_CARRY : 0) | (z ? PSW_ZERO : 0);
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

typedef struct {
    RXInsn *insn;
    uint32_t pc;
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
    value = ldub_err_code(address, &error);
    if(error != 0) {
        f->fetch_error = true;
        f->fault_address = address;
        return 0;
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
                                uint32_t *fault_address, bool user_mode)
{
    RXFetch f = {
        .insn = insn,
        .pc = pc,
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
                        if(user_mode) {
                            insn->privilege_exception = true;
                        } else {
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
    for(uint32_t i = 0; i < insn->opcode_length; i++) {
        insn->opcode |= (uint64_t)insn->bytes[i] << (i * 8);
    }
    return (int)insn->length;
}

int rx_decode_insn(CPUState *env, uint32_t pc, RXInsn *insn, uint32_t *fault_address, bool user_mode)
{
    return rx_decode_insn_inner(env, pc, insn, fault_address, user_mode);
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
    rx_helper_mode = env->psw & (PSW_U | PSW_PM);
    uint32_t value = rx_ldl(env, address);

    env->link_flag = true;
    return value;
}

target_ulong HELPER(rx_movco)(CPUState *env, target_ulong address, target_ulong value)
{
    rx_helper_retaddr = GETPC_INTERNAL();
    rx_helper_mode = env->psw & (PSW_U | PSW_PM);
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
    rx_helper_mode = env->psw & (PSW_U | PSW_PM);
    if(rx_instruction_user_mode()) {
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
    rx_helper_mode = env->psw & (PSW_U | PSW_PM);

    switch(operation) {
        case RX_COMPLEX_BRK:
            env->pc = rx_software_interrupt(env, 0, env->pc + 1, RX_HOOK_BRK);
            break;
        case RX_COMPLEX_INT:
            env->pc = rx_software_interrupt(env, argument, env->pc + 3, RX_HOOK_INT_BASE + argument);
            break;
        case RX_COMPLEX_MVTIPL:
            if(rx_instruction_user_mode()) {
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
            if(rx_instruction_user_mode()) {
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
            if(rx_instruction_user_mode()) {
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
            if(rx_instruction_user_mode()) {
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
