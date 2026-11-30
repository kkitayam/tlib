/*
 * Shared 32-bit integer ALU operation template.
 *
 * Include once per backend after defining:
 *   RX_ALU_VALUE_TYPE, RX_ALU_CONTEXT_TYPE, RX_ALU_FUNCTION,
 *   RX_ALU_INIT, RX_ALU_SUB, RX_ALU_ADD, RX_ALU_MUL,
 *   RX_ALU_AND, RX_ALU_OR, RX_ALU_XOR, RX_ALU_NOT, RX_ALU_ABS, RX_ALU_SAT.
 *
 * The macros select compile-time backend operations. No runtime dispatch or
 * indirect calls are introduced by sharing these semantics.
 */
#ifndef RX_ALU_VALUE_TYPE
#error "RX_ALU_VALUE_TYPE must be defined"
#endif
#ifndef RX_ALU_CONTEXT_TYPE
#error "RX_ALU_CONTEXT_TYPE must be defined"
#endif
#ifndef RX_ALU_FUNCTION
#error "RX_ALU_FUNCTION must be defined"
#endif

static RX_ALU_VALUE_TYPE RX_ALU_FUNCTION(RX_ALU_CONTEXT_TYPE context,
                                         int ex, int op,
                                         RX_ALU_VALUE_TYPE dst,
                                         RX_ALU_VALUE_TYPE src)
{
    RX_ALU_VALUE_TYPE result = RX_ALU_INIT();

    (void)context;
    (void)ex;
    switch(op) {
        case 0:
        case 1:
            RX_ALU_SUB(result, dst, src);
            break;
        case 2:
            RX_ALU_ADD(result, dst, src);
            break;
        case 3:
            RX_ALU_MUL(result, dst, src);
            break;
        case 4:
            RX_ALU_AND(result, dst, src);
            break;
        case 5:
            RX_ALU_OR(result, dst, src);
            break;
        case 6:
            RX_ALU_XOR(result, dst, src);
            break;
        case 7:
            RX_ALU_NOT(result, dst, src);
            break;
        case 8:
            RX_ALU_ABS(result, dst, src);
            break;
        case 9:
            RX_ALU_SAT(result, dst, src);
            break;
        default:
            break;
    }
    return result;
}
