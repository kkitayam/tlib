/*
 * Shared RX instruction-field decoding and condition definitions.
 *
 * Keep encoding interpretation here so the TCG and interpreter backends do
 * not independently define the same instruction fields.
 */
#ifndef RX_DECODE_H
#define RX_DECODE_H

#include <stdbool.h>
#include <stdint.h>

/* The low PSW nibble is C:Z:S:O, with C in bit zero. */
static const uint16_t rx_condition_masks[16] = {
    0xcccc, 0x3333, 0xaaaa, 0x5555,
    0x2222, 0xdddd, 0x0f0f, 0xf0f0,
    0xf00f, 0x0ff0, 0x3003, 0xcffc,
    0xff00, 0x00ff, 0xffff, 0x0000
};

static inline uint16_t rx_condition_mask(unsigned condition)
{
    return rx_condition_masks[condition & 15];
}

static inline bool rx_condition_true_bits(uint32_t psw, unsigned condition)
{
    return (rx_condition_mask(condition) >> (psw & 15)) & 1u;
}

static inline uint32_t rx_sign_extend(uint32_t value, unsigned bytes)
{
    unsigned bits;

    if(bytes >= 4) {
        return value;
    }
    bits = bytes * 8;
    value &= (1u << bits) - 1u;
    return (value ^ (1u << (bits - 1))) - (1u << (bits - 1));
}

static inline unsigned rx_memex_size(unsigned mx)
{
    return (mx == 2) ? 4 : ((mx == 0) ? 1 : 2);
}

static inline bool rx_memex_signed(unsigned mx)
{
    return mx != 3;
}

static inline unsigned rx_branch_short_displacement(unsigned encoded)
{
    static const uint8_t displacement[8] = { 8, 9, 10, 3, 4, 5, 6, 7 };
    return displacement[encoded & 7];
}

typedef struct {
    uint8_t source_reg;
    uint8_t destination_reg;
    uint8_t operation;
    uint8_t source_mode;
} RXAluGroupFields;

static inline RXAluGroupFields rx_decode_alu_group_fields(uint8_t opcode,
                                                           uint8_t operands)
{
    RXAluGroupFields fields = {
        .source_reg = operands >> 4,
        .destination_reg = operands & 15,
        .operation = (opcode >> 2) & 7,
        .source_mode = opcode & 3
    };
    return fields;
}

typedef struct {
    uint8_t base_reg;
    uint8_t reg;
    uint8_t size;
    uint8_t displacement;
    bool movu;
    bool load;
} RXScaledMovFields;

static inline RXScaledMovFields rx_decode_scaled_mov_fields(uint8_t opcode,
                                                              uint8_t operands)
{
    unsigned size_kind = (opcode >> 4) & 7;
    RXScaledMovFields fields = {
        .base_reg = (operands >> 4) & 7,
        .reg = operands & 7,
        .size = size_kind == 3 ? ((opcode & 8) ? 2 : 1) : (1u << size_kind),
        .displacement = ((opcode & 7) << 2) |
                        ((operands >> 6) & 2) | ((operands >> 3) & 1),
        .movu = size_kind == 3,
        .load = size_kind == 3 || (opcode & 8) != 0
    };
    return fields;
}

typedef struct {
    uint8_t source_reg;
    uint8_t destination_reg;
    uint8_t size;
    uint8_t source_mode;
    uint8_t destination_mode;
    bool valid;
} RXMovGroupFields;

static inline RXMovGroupFields rx_decode_mov_group_fields(uint8_t opcode,
                                                           uint8_t operands)
{
    unsigned size_kind = (opcode >> 4) & 3;
    RXMovGroupFields fields = {
        .source_reg = operands >> 4,
        .destination_reg = operands & 15,
        .size = 1u << size_kind,
        .source_mode = opcode & 3,
        .destination_mode = (opcode >> 2) & 3,
        .valid = size_kind != 3
    };
    return fields;
}

#endif /* RX_DECODE_H */
