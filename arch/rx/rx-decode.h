/*
 * Shared RX instruction-field decoders used by the TCG and interpreter paths.
 */
#ifndef RX_DECODE_H
#define RX_DECODE_H

#include <stdbool.h>
#include <stdint.h>

/* PSW condition truth table. The low nibble is C:Z:S:O, with C in bit 0. */
static const uint16_t rx_condition_masks[16] = {
    0xcccc, 0x3333, 0xaaaa, 0x5555, 0x2222, 0xdddd, 0x0f0f, 0xf0f0,
    0xf00f, 0x0ff0, 0x3003, 0xcffc, 0xff00, 0x00ff, 0xffff, 0x0000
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
    if(bytes >= 4) return value;
    bits = bytes * 8;
    value &= (1u << bits) - 1u;
    return (value ^ (1u << (bits - 1))) - (1u << (bits - 1));
}


typedef enum {
    RX_BIT_SET,
    RX_BIT_CLEAR,
    RX_BIT_TEST,
    RX_BIT_TOGGLE,
    RX_BIT_CONDITIONAL
} RXBitOperation;

typedef enum {
    RX_SIZE_EXTEND_NONE,
    RX_SIZE_EXTEND_SIGN8,
    RX_SIZE_EXTEND_ZERO8,
    RX_SIZE_EXTEND_SIGN16,
    RX_SIZE_EXTEND_ZERO16
} RXSizeExtension;

static inline RXSizeExtension rx_size_extension_kind(unsigned size, bool is_signed)
{
    if(size == 1) return is_signed ? RX_SIZE_EXTEND_SIGN8 : RX_SIZE_EXTEND_ZERO8;
    if(size == 2) return is_signed ? RX_SIZE_EXTEND_SIGN16 : RX_SIZE_EXTEND_ZERO16;
    return RX_SIZE_EXTEND_NONE;
}

static inline uint32_t rx_scale_displacement(uint32_t encoded, unsigned size)
{
    return encoded * size;
}

static inline unsigned rx_memex_size(unsigned mx)
{
    return mx == 2 ? 4 : mx == 0 ? 1 : 2;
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
    uint8_t group, operation, source_mode, size;
    bool is_signed;
} RXMemexFields;

static inline RXMemexFields rx_decode_memex_fields(uint8_t opcode)
{
    unsigned mx = (opcode >> 6) & 3;
    return (RXMemexFields) {
        .group = (opcode >> 4) & 3, .operation = (opcode >> 2) & 3,
        .source_mode = opcode & 3, .size = rx_memex_size(mx),
        .is_signed = rx_memex_signed(mx)
    };
}

static inline bool rx_memex_extended_opcode_valid(uint8_t opcode)
{
    switch(opcode) {
        case 0x00: case 0x02: case 0x04: case 0x05:
        case 0x06: case 0x07: case 0x08: case 0x09:
        case 0x0c: case 0x0d: case 0x10: case 0x11: case 0x15:
            return true;
        default:
            return false;
    }
}

typedef struct {
    uint8_t source_reg, destination_reg, operation, source_mode;
} RXAluGroupFields;

static inline RXAluGroupFields rx_decode_alu_group_fields(uint8_t opcode, uint8_t operands)
{
    return (RXAluGroupFields) {
        .source_reg = operands >> 4, .destination_reg = operands & 15,
        .operation = (opcode >> 2) & 7, .source_mode = opcode & 3
    };
}

typedef struct {
    uint8_t base_reg, reg, size, displacement;
    bool movu, load;
} RXScaledMovFields;

static inline RXScaledMovFields rx_decode_scaled_mov_fields(uint8_t opcode, uint8_t operands)
{
    unsigned size_kind = (opcode >> 4) & 7;
    return (RXScaledMovFields) {
        .base_reg = (operands >> 4) & 7, .reg = operands & 7,
        .size = size_kind == 3 ? ((opcode & 8) ? 2 : 1) : (1u << size_kind),
        .displacement = ((opcode & 7) << 2) | ((operands >> 6) & 2) | ((operands >> 3) & 1),
        .movu = size_kind == 3, .load = size_kind == 3 || (opcode & 8) != 0
    };
}

typedef struct {
    uint8_t source_reg, destination_reg, size, source_mode, destination_mode;
    bool valid;
} RXMovGroupFields;

static inline RXMovGroupFields rx_decode_mov_group_fields(uint8_t opcode, uint8_t operands)
{
    unsigned size_kind = (opcode >> 4) & 3;
    return (RXMovGroupFields) {
        .source_reg = operands >> 4, .destination_reg = operands & 15,
        .size = 1u << size_kind, .source_mode = opcode & 3,
        .destination_mode = (opcode >> 2) & 3, .valid = size_kind != 3
    };
}

typedef enum {
    RX_FC_REGISTER_BIT, RX_FC_XCHG, RX_FC_SC, RX_FC_BFMOV,
    RX_FC_FPU, RX_FC_ALU_MEMORY, RX_FC_BMC, RX_FC_OTHER
} RXFCOpcodeClass;

static inline RXFCOpcodeClass rx_classify_fc_opcode(uint8_t opcode)
{
    unsigned alu_op = opcode >> 2;
    if((opcode & 0xf0) == 0x60) return RX_FC_REGISTER_BIT;
    if((opcode & 0xfc) == 0x40) return RX_FC_XCHG;
    if((opcode & 0xf0) == 0xd0) return RX_FC_SC;
    if(opcode == 0x5a || opcode == 0x5e) return RX_FC_BFMOV;
    if(opcode >= 0x80 && opcode <= 0xa7) return RX_FC_FPU;
    if((opcode & 3) != 3 &&
       (alu_op == 12 || alu_op == 13 || alu_op == 17 || alu_op == 21)) {
        return RX_FC_ALU_MEMORY;
    }
    if(opcode >= 0xe0) return RX_FC_BMC;
    return RX_FC_OTHER;
}

typedef enum {
    RX_FD_DSP, RX_FD_AUTO_MOVE, RX_FD_ROTATE_IMMEDIATE,
    RX_FD_FPU_IMMEDIATE, RX_FD_SAVE_RESTORE, RX_FD_BMC,
    RX_FD_IMMEDIATE_GROUP, RX_FD_SHIFT_IMMEDIATE, RX_FD_OTHER
} RXFDOpcodeClass;

static inline RXFDOpcodeClass rx_classify_fd_opcode(uint8_t opcode)
{
    if(opcode <= 0x0f || opcode == 0x17 || opcode == 0x18 ||
       opcode == 0x19 || opcode == 0x1e || opcode == 0x1f ||
       (opcode >= 0x44 && opcode <= 0x4f)) return RX_FD_DSP;
    if((opcode >= 0x20 && opcode <= 0x2f) || opcode == 0x38 ||
       opcode == 0x39 || opcode == 0x3c || opcode == 0x3d) return RX_FD_AUTO_MOVE;
    if(opcode >= 0x6c && opcode <= 0x6f) return RX_FD_ROTATE_IMMEDIATE;
    if(opcode == 0x72) return RX_FD_FPU_IMMEDIATE;
    if(opcode == 0x76) return RX_FD_SAVE_RESTORE;
    if(opcode >= 0xe0) return RX_FD_BMC;
    if((opcode & 0xf0) == 0x70) return RX_FD_IMMEDIATE_GROUP;
    if((opcode & 0xe0) == 0x80 || (opcode & 0xe0) == 0xa0 ||
       (opcode & 0xe0) == 0xc0) return RX_FD_SHIFT_IMMEDIATE;
    return RX_FD_OTHER;
}

typedef struct { uint8_t mode, size_code, index_reg, base_reg, data_reg; } RXIndexedMovFields;

static inline RXIndexedMovFields rx_decode_indexed_mov_fields(uint8_t first, uint8_t second)
{
    return (RXIndexedMovFields) {
        .mode = first >> 6, .size_code = (first >> 4) & 3,
        .index_reg = first & 15, .base_reg = second >> 4, .data_reg = second & 15
    };
}

typedef struct { uint8_t operation, destination_reg, source_a, source_b; } RXThreeRegFields;

static inline RXThreeRegFields rx_decode_three_reg_fields(uint8_t first, uint8_t second)
{
    return (RXThreeRegFields) {
        .operation = first >> 4, .destination_reg = first & 15,
        .source_a = second >> 4, .source_b = second & 15
    };
}

typedef struct {
    uint8_t destination_mode, destination_reg, immediate_kind, size_code, size;
    bool valid, zero_extend;
} RXMovImmediateFields;

static inline RXMovImmediateFields rx_decode_mov_immediate_fields(uint8_t opcode, uint8_t operands)
{
    unsigned immediate_kind = (operands >> 2) & 3, size_code = operands & 3;
    return (RXMovImmediateFields) {
        .destination_mode = opcode & 3, .destination_reg = operands >> 4,
        .immediate_kind = immediate_kind, .size_code = size_code, .size = 1u << size_code,
        .valid = size_code != 3,
        .zero_extend = (immediate_kind == 1 && size_code == 0) ||
                       (immediate_kind == 2 && size_code == 1) ||
                       (immediate_kind == 0 && size_code == 2)
    };
}

typedef struct {
    uint8_t bit_index, destination_reg, displacement_mode, push_size;
    bool is_test, clear, push_alias;
} RXMemoryBitFields;

static inline RXMemoryBitFields rx_decode_memory_bit_fields(uint8_t opcode, uint8_t operands)
{
    unsigned operand_low = operands & 15;
    bool push_alias = opcode >= 0xf4 && opcode <= 0xf6 &&
                      operand_low >= 8 && operand_low <= 10;
    return (RXMemoryBitFields) {
        .bit_index = operands & 7, .destination_reg = operands >> 4,
        .displacement_mode = opcode & 3,
        .push_size = push_alias ? 1u << (operand_low - 8) : 0,
        .is_test = opcode >= 0xf4, .clear = (operands & 8) != 0,
        .push_alias = push_alias
    };
}

typedef struct {
    uint8_t operation, source_mode, source_reg, destination_reg, condition, bit_index, size_code;
} RXFCFields;

static inline RXFCFields rx_decode_fc_fields(uint8_t opcode, uint8_t operands)
{
    return (RXFCFields) {
        .operation = opcode >> 2, .source_mode = opcode & 3,
        .source_reg = operands >> 4, .destination_reg = operands & 15,
        .condition = operands & 15, .bit_index = (opcode >> 2) & 7,
        .size_code = (opcode >> 2) & 3
    };
}

static inline unsigned rx_immediate_size(unsigned kind)
{
    static const uint8_t sizes[4] = { 4, 1, 2, 3 };
    return sizes[kind & 3];
}

typedef enum { RX_AUTO_MOVE_INVALID, RX_AUTO_MOVE_NORMAL,
               RX_AUTO_MOVE_LINK_LOAD, RX_AUTO_MOVE_LINK_STORE } RXAutoMoveKind;

typedef struct {
    RXAutoMoveKind kind;
    uint8_t size;
    bool load, predecrement, sign_extend;
} RXAutoMoveFields;

static inline RXAutoMoveFields rx_decode_auto_move_fields(uint8_t opcode)
{
    static const RXAutoMoveFields fields[32] = {
        [0x00] = { RX_AUTO_MOVE_NORMAL, 1, false, false, false },
        [0x01] = { RX_AUTO_MOVE_NORMAL, 2, false, false, false },
        [0x02] = { RX_AUTO_MOVE_NORMAL, 4, false, false, false },
        [0x04] = { RX_AUTO_MOVE_NORMAL, 1, false, true, false },
        [0x05] = { RX_AUTO_MOVE_NORMAL, 2, false, true, false },
        [0x06] = { RX_AUTO_MOVE_NORMAL, 4, false, true, false },
        [0x07] = { RX_AUTO_MOVE_LINK_STORE, 4, false, false, false },
        [0x08] = { RX_AUTO_MOVE_NORMAL, 1, true, false, true },
        [0x09] = { RX_AUTO_MOVE_NORMAL, 2, true, false, true },
        [0x0a] = { RX_AUTO_MOVE_NORMAL, 4, true, false, true },
        [0x0f] = { RX_AUTO_MOVE_LINK_LOAD, 4, true, false, false },
        [0x0c] = { RX_AUTO_MOVE_NORMAL, 1, true, true, true },
        [0x0d] = { RX_AUTO_MOVE_NORMAL, 2, true, true, true },
        [0x0e] = { RX_AUTO_MOVE_NORMAL, 4, true, true, true },
        [0x18] = { RX_AUTO_MOVE_NORMAL, 1, true, false, false },
        [0x19] = { RX_AUTO_MOVE_NORMAL, 2, true, false, false },
        [0x1c] = { RX_AUTO_MOVE_NORMAL, 1, true, true, false },
        [0x1d] = { RX_AUTO_MOVE_NORMAL, 2, true, true, false }
    };
    return opcode >= 0x20 && opcode <= 0x3f ? fields[opcode - 0x20] :
                                               (RXAutoMoveFields){ .kind = RX_AUTO_MOVE_INVALID };
}

typedef struct { uint8_t group, reg; } RXUnaryFields;

static inline RXUnaryFields rx_decode_unary_fields(uint8_t operand)
{
    return (RXUnaryFields) { .group = operand >> 4, .reg = operand & 15 };
}

typedef struct { uint8_t count, destination_reg; bool left; } RXRotateImmediateFields;

static inline RXRotateImmediateFields rx_decode_rotate_immediate_fields(uint8_t opcode,
                                                                          uint8_t operands)
{
    return (RXRotateImmediateFields) {
        .count = ((opcode & 1) << 4) | (operands >> 4),
        .destination_reg = operands & 15, .left = (opcode & 2) != 0
    };
}

typedef struct { uint8_t operation, destination_reg; } RXFpuImmediateFields;

static inline RXFpuImmediateFields rx_decode_fpu_immediate_fields(uint8_t operands)
{
    return (RXFpuImmediateFields) { .operation = operands >> 4,
                                    .destination_reg = operands & 15 };
}

typedef struct { uint8_t bit_index, condition, destination_reg; } RXBmcFields;

static inline RXBmcFields rx_decode_bmc_fields(uint8_t opcode, uint8_t operands)
{
    return (RXBmcFields) { .bit_index = opcode & 0x1f,
                           .condition = operands >> 4,
                           .destination_reg = operands & 15 };
}

typedef struct { uint8_t kind, count, source_reg, destination_reg; } RXShiftImmediateFields;

static inline RXShiftImmediateFields rx_decode_shift_immediate_fields(uint8_t opcode,
                                                                       uint8_t operands)
{
    return (RXShiftImmediateFields) {
        .kind = (opcode - 0x80) >> 5,
        .count = ((opcode >> 4) & 1) * 16 + (opcode & 15),
        .source_reg = operands >> 4, .destination_reg = operands & 15
    };
}


typedef enum {
    RX_7F_REGISTER_BRANCH,
    RX_7F_FLAG,
    RX_7F_SATR,
    RX_7F_STRING
} RX7FOpcodeClass;

static inline RX7FOpcodeClass rx_classify_7f_opcode(uint8_t opcode)
{
    unsigned high = opcode & 0xf0;

    if(high == 0x00 || high == 0x10 || high == 0x40 || high == 0x50) {
        return RX_7F_REGISTER_BRANCH;
    }
    if((opcode & 0xe0) == 0xa0) {
        return RX_7F_FLAG;
    }
    if(opcode == 0x93) {
        return RX_7F_SATR;
    }
    return RX_7F_STRING;
}

typedef enum {
    RX_BRANCH_DISP_LONG, RX_BRANCH_DISP_SHORT, RX_BRANCH_DISP_BYTE, RX_BRANCH_DISP_WORD
} RXBranchDisplacementKind;

static inline RXBranchDisplacementKind rx_branch_displacement_kind(uint8_t opcode)
{
    if(opcode == 0x04 || opcode == 0x05) return RX_BRANCH_DISP_LONG;
    if(opcode >= 0x08 && opcode <= 0x1f) return RX_BRANCH_DISP_SHORT;
    if(opcode >= 0x20 && opcode <= 0x2f) return RX_BRANCH_DISP_BYTE;
    return RX_BRANCH_DISP_WORD;
}

static inline bool rx_is_branch_opcode(uint8_t opcode)
{
    return opcode == 0x04 || opcode == 0x05 ||
           (opcode >= 0x08 && opcode <= 0x2f) ||
           (opcode >= 0x38 && opcode <= 0x3b);
}

typedef enum {
    RX_PRIMARY_OTHER,
    RX_PRIMARY_ALU_GROUP,
    RX_PRIMARY_SCALED_MOV,
    RX_PRIMARY_MOV_GROUP,
    RX_PRIMARY_BRANCH
} RXPrimaryOpcodeClass;

static inline RXPrimaryOpcodeClass rx_classify_primary_opcode(uint8_t opcode)
{
    if(opcode >= 0x40 && opcode <= 0x5f) return RX_PRIMARY_ALU_GROUP;
    if(opcode >= 0x80 && opcode <= 0xbf) return RX_PRIMARY_SCALED_MOV;
    if(opcode >= 0xc0 && opcode <= 0xef) return RX_PRIMARY_MOV_GROUP;
    if(rx_is_branch_opcode(opcode)) return RX_PRIMARY_BRANCH;
    return RX_PRIMARY_OTHER;
}

static inline bool rx_branch_is_subroutine(uint8_t opcode)
{
    return opcode == 0x05 || opcode == 0x39;
}

static inline unsigned rx_branch_condition(uint8_t opcode)
{
    if(opcode >= 0x10 && opcode <= 0x17) return 0;
    if(opcode >= 0x18 && opcode <= 0x1f) return 1;
    if(opcode >= 0x20 && opcode <= 0x2f) return opcode & 15;
    if(opcode == 0x3a) return 0;
    if(opcode == 0x3b) return 1;
    return 14;
}

#endif /* RX_DECODE_H */
