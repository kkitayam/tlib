/*
 * Shared RX extended integer-result operations.
 *
 * Backends provide value temporaries, register access, arithmetic lowering,
 * and PSW flag updates. The same operation selection is used by both paths.
 */
static inline void RX_EXT_FUNCTION(RX_EXT_CONTEXT_TYPE context, int ex,
                                   int operation, int reg, RX_EXT_VALUE_TYPE src)
{
    RX_EXT_VALUE_TYPE dst = RX_EXT_TEMP();
    RX_EXT_VALUE_TYPE result = RX_EXT_TEMP();

    (void)context;
    (void)ex;
    RX_EXT_READ_REG(context, reg, dst);
    switch(operation) {
        case 4:
            RX_EXT_MAX(result, dst, src);
            RX_EXT_WRITE_REG(context, reg, result);
            break;
        case 5:
            RX_EXT_MIN(result, dst, src);
            RX_EXT_WRITE_REG(context, reg, result);
            break;
        case 6: {
            RX_EXT_VALUE_TYPE high = RX_EXT_TEMP();

            RX_EXT_MUL_SIGNED(result, high, dst, src);
            RX_EXT_WRITE_REG(context, reg, result);
            RX_EXT_WRITE_REG(context, (reg + 1) & 15, high);
            RX_EXT_FREE(high);
            break;
        }
        case 7: {
            RX_EXT_VALUE_TYPE high = RX_EXT_TEMP();

            RX_EXT_MUL_UNSIGNED(result, high, dst, src);
            RX_EXT_WRITE_REG(context, reg, result);
            RX_EXT_WRITE_REG(context, (reg + 1) & 15, high);
            RX_EXT_FREE(high);
            break;
        }
        case 12:
            RX_EXT_AND(result, dst, src);
            RX_EXT_UPDATE_SZ(context, ex, result);
            break;
        case 13:
            RX_EXT_XOR(result, dst, src);
            RX_EXT_UPDATE_SZ(context, ex, result);
            RX_EXT_WRITE_REG(context, reg, result);
            break;
        case 14:
            RX_EXT_CONDITIONAL_MOVE(result, context, ex, 0, src, dst);
            RX_EXT_WRITE_REG(context, reg, result);
            break;
        case 15:
            RX_EXT_CONDITIONAL_MOVE(result, context, ex, 1, src, dst);
            RX_EXT_WRITE_REG(context, reg, result);
            break;
        case 16:
            RX_EXT_AND(result, dst, src);
            RX_EXT_UPDATE_SZ(context, ex, result);
            RX_EXT_WRITE_REG(context, reg, result);
            break;
        default:
            break;
    }
    RX_EXT_FREE(result);
    RX_EXT_FREE(dst);
}
