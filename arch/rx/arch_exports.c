#include "arch_exports.h"
#include "cpu.h"
#include "unwind.h"

#define RX_EXPORT_GETTER(name, type, expression) \
    type name(void) { return (expression); } \
    EXC_INT_0(type, name)
#define RX_EXPORT_SETTER(name, type, statement) \
    void name(type value) { statement; } \
    EXC_VOID_1(name, type, value)
#define RX_EXPORT_VOID0(name, statement) \
    void name(void) { statement; } \
    EXC_VOID_0(name)

RX_EXPORT_GETTER(tlib_rx_get_acc0, uint64_t, rx_get_acc0(cpu))
RX_EXPORT_GETTER(tlib_rx_get_acc1, uint64_t, rx_get_acc1(cpu))
RX_EXPORT_SETTER(tlib_rx_set_acc0, uint64_t, rx_set_acc0(cpu, value))
RX_EXPORT_SETTER(tlib_rx_set_acc1, uint64_t, rx_set_acc1(cpu, value))
RX_EXPORT_GETTER(tlib_rx_get_acc0_high, uint32_t, rx_get_acc0_high(cpu))
RX_EXPORT_GETTER(tlib_rx_get_acc1_high, uint32_t, rx_get_acc1_high(cpu))
RX_EXPORT_SETTER(tlib_rx_set_acc0_high, uint32_t, rx_set_acc0_high(cpu, value))
RX_EXPORT_SETTER(tlib_rx_set_acc1_high, uint32_t, rx_set_acc1_high(cpu, value))
RX_EXPORT_GETTER(tlib_rx_get_extb, uint32_t, rx_get_extb(cpu))
RX_EXPORT_SETTER(tlib_rx_set_extb, uint32_t, rx_set_extb(cpu, value))

void tlib_rx_set_interrupt(uint32_t vector, uint32_t level, uint32_t fast, uint64_t generation)
{
    if(vector >= RX_INTERRUPT_VECTORS || level == 0 || level > 15 || fast > 1) {
        tlib_abortf("RX: invalid interrupt candidate: vector=%u level=%u fast=%u", vector, level, fast);
        return;
    }
    rx_set_interrupt(cpu, vector, level, fast != 0, generation);
}

EXC_VOID_4(tlib_rx_set_interrupt, uint32_t, vector, uint32_t, level, uint32_t, fast, uint64_t, generation)


RX_EXPORT_SETTER(tlib_rx_set_interrupt_acknowledge_callback,
                 rx_acknowledge_callback_t,
                 tlib_rx_set_acknowledge_callback(value))
RX_EXPORT_VOID0(tlib_rx_clear_interrupt, rx_clear_interrupt(cpu))
RX_EXPORT_SETTER(tlib_rx_set_nmi_pending, uint32_t,
                 rx_set_nmi_pending(cpu, value != 0))

void tlib_set_single_step(uint32_t enabled)
{
    bool new_value = enabled != 0;
    if(cpu->singlestep_enabled != new_value) {
        cpu->singlestep_enabled = new_value;
        tb_flush(cpu);
    }
}

EXC_VOID_1(tlib_set_single_step, uint32_t, enabled)

void tlib_rx_set_force_interpreter(uint32_t enabled)
{
    bool new_value = enabled != 0;
    if(cpu->force_interpreter != new_value) {
        cpu->force_interpreter = new_value;
        tb_flush(cpu);
    }
}

EXC_VOID_1(tlib_rx_set_force_interpreter, uint32_t, enabled)


RX_EXPORT_VOID0(tlib_rx_reset_store_stats, rx_store_stats_reset())
RX_EXPORT_GETTER(tlib_rx_get_store_checks, uint64_t, rx_store_stats_checks())
RX_EXPORT_GETTER(tlib_rx_get_store_mmio_fast, uint64_t, rx_store_stats_mmio_fast())
RX_EXPORT_GETTER(tlib_rx_get_store_range_invalidations, uint64_t,
                 rx_store_stats_range_invalidations())
RX_EXPORT_GETTER(tlib_rx_get_store_full_flushes, uint64_t,
                 rx_store_stats_full_flushes())

#undef RX_EXPORT_GETTER
#undef RX_EXPORT_SETTER
#undef RX_EXPORT_VOID0
