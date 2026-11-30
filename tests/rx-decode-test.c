#include <stdio.h>
#include "rx-decode.h"

#define CHECK(expr) do { \
    if(!(expr)) { \
        fprintf(stderr, "RX decode test failed at line %d: %s\n", __LINE__, #expr); \
        return 1; \
    } \
} while(0)

static bool reference_condition(uint32_t psw, unsigned condition)
{
    bool c = (psw & 1u) != 0;
    bool z = (psw & 2u) != 0;
    bool s = (psw & 4u) != 0;
    bool o = (psw & 8u) != 0;

    switch(condition & 15) {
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
        case 14: return true;
        default: return false;
    }
}

static int test_conditions(void)
{
    for(unsigned psw = 0; psw < 16; psw++) {
        for(unsigned condition = 0; condition < 16; condition++) {
            CHECK(rx_condition_true_bits(psw, condition) ==
                  reference_condition(psw, condition));
        }
    }
    return 0;
}

static int test_immediates(void)
{
    CHECK(rx_sign_extend(0x80, 1) == 0xffffff80u);
    CHECK(rx_sign_extend(0xff, 1) == 0xffffffffu);
    CHECK(rx_sign_extend(0x8000, 2) == 0xffff8000u);
    CHECK(rx_sign_extend(0xffff, 2) == 0xffffffffu);
    CHECK(rx_sign_extend(0x800000, 3) == 0xff800000u);
    CHECK(rx_sign_extend(0xffffff, 3) == 0xffffffffu);
    CHECK(rx_sign_extend(0x80000000u, 4) == 0x80000000u);
    CHECK(rx_immediate_size(0) == 4);
    CHECK(rx_immediate_size(1) == 1);
    CHECK(rx_immediate_size(2) == 2);
    CHECK(rx_immediate_size(3) == 3);

    for(unsigned opcode = 0xf8; opcode <= 0xfb; opcode++) {
        for(unsigned operand = 0; operand < 256; operand++) {
            RXMovImmediateFields f = rx_decode_mov_immediate_fields(
                (uint8_t)opcode, (uint8_t)operand);
            unsigned im = (operand >> 2) & 3;
            unsigned size = operand & 3;
            bool zero_extend = (im == 1 && size == 0) ||
                               (im == 2 && size == 1) ||
                               (im == 0 && size == 2);
            CHECK(f.destination_mode == (opcode & 3));
            CHECK(f.destination_reg == (operand >> 4));
            CHECK(f.immediate_kind == im);
            CHECK(f.size_code == size);
            CHECK(f.size == (1u << size));
            CHECK(f.valid == (size != 3));
            CHECK(f.zero_extend == zero_extend);
        }
    }
    return 0;
}

static int test_memory_bit_fields(void)
{
    for(unsigned opcode = 0xf0; opcode <= 0xf7; opcode++) {
        for(unsigned operand = 0; operand < 256; operand++) {
            RXMemoryBitFields f = rx_decode_memory_bit_fields(
                (uint8_t)opcode, (uint8_t)operand);
            unsigned low = operand & 15;
            bool push = opcode >= 0xf4 && opcode <= 0xf6 &&
                        low >= 8 && low <= 10;
            CHECK(f.bit_index == (operand & 7));
            CHECK(f.destination_reg == (operand >> 4));
            CHECK(f.displacement_mode == (opcode & 3));
            CHECK(f.is_test == (opcode >= 0xf4));
            CHECK(f.clear == ((operand & 8) != 0));
            CHECK(f.push_alias == push);
            CHECK(f.push_size == (push ? (1u << (low - 8)) : 0));
        }
    }
    return 0;
}

static int test_fc_fields(void)
{
    for(unsigned opcode = 0; opcode < 256; opcode++) {
        for(unsigned operand = 0; operand < 256; operand++) {
            RXFCFields f = rx_decode_fc_fields((uint8_t)opcode, (uint8_t)operand);
            CHECK(f.operation == (opcode >> 2));
            CHECK(f.source_mode == (opcode & 3));
            CHECK(f.source_reg == (operand >> 4));
            CHECK(f.destination_reg == (operand & 15));
            CHECK(f.condition == (operand & 15));
            CHECK(f.bit_index == ((opcode >> 2) & 7));
            CHECK(f.size_code == ((opcode >> 2) & 3));
        }
    }
    CHECK(rx_classify_fc_opcode(0x60) == RX_FC_REGISTER_BIT);
    CHECK(rx_classify_fc_opcode(0x40) == RX_FC_XCHG);
    CHECK(rx_classify_fc_opcode(0xd0) == RX_FC_SC);
    CHECK(rx_classify_fc_opcode(0x5a) == RX_FC_BFMOV);
    CHECK(rx_classify_fc_opcode(0x80) == RX_FC_FPU);
    CHECK(rx_classify_fc_opcode(0x30) == RX_FC_ALU_MEMORY);
    CHECK(rx_classify_fc_opcode(0x3f) == RX_FC_OTHER);
    return 0;
}

static int test_auto_move_fields(void)
{
    struct Expected {
        uint8_t opcode;
        RXAutoMoveKind kind;
        uint8_t size;
        bool load;
        bool predecrement;
        bool sign_extend;
    };
    static const struct Expected expected[] = {
        { 0x20, RX_AUTO_MOVE_NORMAL, 1, false, false, false },
        { 0x21, RX_AUTO_MOVE_NORMAL, 2, false, false, false },
        { 0x22, RX_AUTO_MOVE_NORMAL, 4, false, false, false },
        { 0x24, RX_AUTO_MOVE_NORMAL, 1, false, true, false },
        { 0x25, RX_AUTO_MOVE_NORMAL, 2, false, true, false },
        { 0x26, RX_AUTO_MOVE_NORMAL, 4, false, true, false },
        { 0x28, RX_AUTO_MOVE_NORMAL, 1, true, false, true },
        { 0x29, RX_AUTO_MOVE_NORMAL, 2, true, false, true },
        { 0x2a, RX_AUTO_MOVE_NORMAL, 4, true, false, true },
        { 0x2c, RX_AUTO_MOVE_NORMAL, 1, true, true, true },
        { 0x2d, RX_AUTO_MOVE_NORMAL, 2, true, true, true },
        { 0x2e, RX_AUTO_MOVE_NORMAL, 4, true, true, true },
        { 0x38, RX_AUTO_MOVE_NORMAL, 1, true, false, false },
        { 0x39, RX_AUTO_MOVE_NORMAL, 2, true, false, false },
        { 0x3c, RX_AUTO_MOVE_NORMAL, 1, true, true, false },
        { 0x3d, RX_AUTO_MOVE_NORMAL, 2, true, true, false },
        { 0x2f, RX_AUTO_MOVE_LINK_LOAD, 4, true, false, false },
        { 0x27, RX_AUTO_MOVE_LINK_STORE, 4, false, false, false },
    };

    for(unsigned i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        RXAutoMoveFields f = rx_decode_auto_move_fields(expected[i].opcode);
        CHECK(f.kind == expected[i].kind);
        CHECK(f.size == expected[i].size);
        CHECK(f.load == expected[i].load);
        CHECK(f.predecrement == expected[i].predecrement);
        CHECK(f.sign_extend == expected[i].sign_extend);
    }
    CHECK(rx_decode_auto_move_fields(0x23).kind == RX_AUTO_MOVE_INVALID);
    CHECK(rx_decode_auto_move_fields(0x2b).kind == RX_AUTO_MOVE_INVALID);
    CHECK(rx_classify_fd_opcode(0x23) == RX_FD_AUTO_MOVE);
    CHECK(rx_classify_fd_opcode(0x2b) == RX_FD_AUTO_MOVE);
    return 0;
}

static int test_shift_immediate_fields(void)
{
    for(unsigned opcode = 0x80; opcode <= 0xdf; opcode++) {
        for(unsigned operands = 0; operands < 256; operands++) {
            RXShiftImmediateFields fields =
                rx_decode_shift_immediate_fields((uint8_t)opcode, (uint8_t)operands);
            CHECK(fields.kind == ((opcode - 0x80) >> 5));
            CHECK(fields.count == (((opcode >> 4) & 1) * 16 + (opcode & 15)));
            CHECK(fields.source_reg == (operands >> 4));
            CHECK(fields.destination_reg == (operands & 15));
            CHECK(rx_classify_fd_opcode((uint8_t)opcode) == RX_FD_SHIFT_IMMEDIATE);
        }
    }
    return 0;
}

static int test_extended_fd_fields(void)
{
    for(unsigned opcode = 0x6c; opcode <= 0x6f; opcode++) {
        for(unsigned operands = 0; operands < 256; operands++) {
            RXRotateImmediateFields f =
                rx_decode_rotate_immediate_fields((uint8_t)opcode, (uint8_t)operands);
            CHECK(f.count == (((opcode & 1) << 4) | (operands >> 4)));
            CHECK(f.destination_reg == (operands & 15));
            CHECK(f.left == ((opcode & 2) != 0));
        }
    }
    for(unsigned operands = 0; operands < 256; operands++) {
        RXFpuImmediateFields f = rx_decode_fpu_immediate_fields((uint8_t)operands);
        CHECK(f.operation == (operands >> 4));
        CHECK(f.destination_reg == (operands & 15));
    }
    for(unsigned opcode = 0xe0; opcode <= 0xff; opcode++) {
        for(unsigned operands = 0; operands < 256; operands++) {
            RXBmcFields f = rx_decode_bmc_fields((uint8_t)opcode, (uint8_t)operands);
            CHECK(f.bit_index == (opcode & 0x1f));
            CHECK(f.condition == (operands >> 4));
            CHECK(f.destination_reg == (operands & 15));
        }
    }
    return 0;
}





static int test_bit_operation_fields(void)
{
    CHECK(RX_BIT_SET == 0);
    CHECK(RX_BIT_CLEAR == 1);
    CHECK(RX_BIT_TEST == 2);
    CHECK(RX_BIT_TOGGLE == 3);
    CHECK(RX_BIT_CONDITIONAL == 4);
    for(unsigned bit = 0; bit < 32; bit++) {
        uint32_t mask = 1u << bit;
        CHECK((mask & (1u << bit)) != 0);
        CHECK((mask & ~(1u << bit)) == 0);
    }
    return 0;
}

static int test_scaled_displacements(void)
{
    static const uint32_t encodings[] = {
        0, 1, 2, 3, 0x7f, 0x80, 0xff, 0x100, 0x7fff, 0x8000,
        0xffff, 0x10000, 0x7fffffff, 0x80000000u, 0xffffffffu
    };
    static const unsigned sizes[] = { 1, 2, 4 };

    for(unsigned i = 0; i < sizeof(encodings) / sizeof(encodings[0]); i++) {
        for(unsigned j = 0; j < sizeof(sizes) / sizeof(sizes[0]); j++) {
            uint32_t expected = encodings[i] * sizes[j];
            CHECK(rx_scale_displacement(encodings[i], sizes[j]) == expected);
        }
    }

    for(uint32_t encoded = 0; encoded <= 0xffffu; encoded++) {
        CHECK(rx_scale_displacement(encoded, 1) == encoded);
        CHECK(rx_scale_displacement(encoded, 2) == encoded * 2u);
        CHECK(rx_scale_displacement(encoded, 4) == encoded * 4u);
    }
    return 0;
}

static int test_size_extension_kind(void)
{
    for(unsigned size = 0; size <= 8; size++) {
        RXSizeExtension signed_kind = rx_size_extension_kind(size, true);
        RXSizeExtension unsigned_kind = rx_size_extension_kind(size, false);
        RXSizeExtension expected_signed = size == 1 ? RX_SIZE_EXTEND_SIGN8 :
                                          size == 2 ? RX_SIZE_EXTEND_SIGN16 :
                                          RX_SIZE_EXTEND_NONE;
        RXSizeExtension expected_unsigned = size == 1 ? RX_SIZE_EXTEND_ZERO8 :
                                            size == 2 ? RX_SIZE_EXTEND_ZERO16 :
                                            RX_SIZE_EXTEND_NONE;
        CHECK(signed_kind == expected_signed);
        CHECK(unsigned_kind == expected_unsigned);
    }
    return 0;
}

static int test_memex_fields(void)
{
    for(unsigned opcode = 0; opcode < 256; opcode++) {
        RXMemexFields f = rx_decode_memex_fields((uint8_t)opcode);
        unsigned mx = (opcode >> 6) & 3;
        CHECK(f.group == ((opcode >> 4) & 3));
        CHECK(f.operation == ((opcode >> 2) & 3));
        CHECK(f.source_mode == (opcode & 3));
        CHECK(f.size == rx_memex_size(mx));
        CHECK(f.is_signed == rx_memex_signed(mx));
    }

    for(unsigned opcode = 0; opcode < 256; opcode++) {
        bool expected = opcode == 0x00 || opcode == 0x02 ||
                        opcode == 0x04 || opcode == 0x05 ||
                        opcode == 0x06 || opcode == 0x07 ||
                        opcode == 0x08 || opcode == 0x09 ||
                        opcode == 0x0c || opcode == 0x0d ||
                        opcode == 0x10 || opcode == 0x11 ||
                        opcode == 0x15;
        CHECK(rx_memex_extended_opcode_valid((uint8_t)opcode) == expected);
    }
    return 0;
}



static int test_primary_opcode_classification(void)
{
    for(unsigned opcode = 0; opcode < 256; opcode++) {
        RXPrimaryOpcodeClass expected = RX_PRIMARY_OTHER;
        if(opcode >= 0x40 && opcode <= 0x5f) {
            expected = RX_PRIMARY_ALU_GROUP;
        } else if(opcode >= 0x80 && opcode <= 0xbf) {
            expected = RX_PRIMARY_SCALED_MOV;
        } else if(opcode >= 0xc0 && opcode <= 0xef) {
            expected = RX_PRIMARY_MOV_GROUP;
        } else if(rx_is_branch_opcode((uint8_t)opcode)) {
            expected = RX_PRIMARY_BRANCH;
        }
        CHECK(rx_classify_primary_opcode((uint8_t)opcode) == expected);
    }
    return 0;
}

static int test_7f_opcode_classification(void)
{
    for(unsigned opcode = 0; opcode < 256; opcode++) {
        unsigned high = opcode & 0xf0;
        RX7FOpcodeClass expected;
        if(high == 0x00 || high == 0x10 || high == 0x40 || high == 0x50) {
            expected = RX_7F_REGISTER_BRANCH;
        } else if((opcode & 0xe0) == 0xa0) {
            expected = RX_7F_FLAG;
        } else if(opcode == 0x93) {
            expected = RX_7F_SATR;
        } else {
            expected = RX_7F_STRING;
        }
        CHECK(rx_classify_7f_opcode((uint8_t)opcode) == expected);
    }
    return 0;
}

static int test_branches(void)
{
    for(unsigned opcode = 0; opcode < 256; opcode++) {
        bool expected = opcode == 0x04 || opcode == 0x05 ||
                        (opcode >= 0x08 && opcode <= 0x2f) ||
                        (opcode >= 0x38 && opcode <= 0x3b);
        CHECK(rx_is_branch_opcode((uint8_t)opcode) == expected);
    }
    CHECK(rx_branch_displacement_kind(0x04) == RX_BRANCH_DISP_LONG);
    CHECK(rx_branch_displacement_kind(0x05) == RX_BRANCH_DISP_LONG);
    for(unsigned opcode = 0x08; opcode <= 0x1f; opcode++) {
        CHECK(rx_branch_displacement_kind((uint8_t)opcode) == RX_BRANCH_DISP_SHORT);
    }
    for(unsigned opcode = 0x20; opcode <= 0x2f; opcode++) {
        CHECK(rx_branch_displacement_kind((uint8_t)opcode) == RX_BRANCH_DISP_BYTE);
    }
    for(unsigned opcode = 0x38; opcode <= 0x3b; opcode++) {
        CHECK(rx_branch_displacement_kind((uint8_t)opcode) == RX_BRANCH_DISP_WORD);
    }
    CHECK(rx_branch_is_subroutine(0x05));
    CHECK(rx_branch_is_subroutine(0x39));
    CHECK(!rx_branch_is_subroutine(0x04));
    CHECK(!rx_branch_is_subroutine(0x38));
    return 0;
}

int main(void)
{
    if(test_conditions() || test_immediates() || test_memory_bit_fields() ||
       test_fc_fields() || test_auto_move_fields() ||
       test_shift_immediate_fields() || test_extended_fd_fields() ||
       test_primary_opcode_classification() || test_7f_opcode_classification() ||
       test_bit_operation_fields() ||
       test_scaled_displacements() || test_size_extension_kind() ||
       test_memex_fields() || test_branches()) {
        return 1;
    }
    puts("RX shared decoder tests passed");
    return 0;
}
