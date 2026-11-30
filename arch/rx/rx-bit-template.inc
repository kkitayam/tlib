/*
 * Shared RX bit-operation semantics.
 *
 * Backends provide value mutation and PSW update primitives. The operation
 * selection, including the condition-15 toggle rule, is common.
 */
static RX_BIT_VALUE_TYPE RX_BIT_FUNCTION(RX_BIT_CONTEXT_TYPE context, int ex,
                                         RXBitOperation operation,
                                         RX_BIT_VALUE_TYPE value,
                                         RX_BIT_MASK_TYPE mask,
                                         unsigned condition)
{
    (void)context;
    (void)ex;
    switch(operation) {
        case RX_BIT_SET:
            RX_BIT_SET_VALUE(value, mask);
            break;
        case RX_BIT_CLEAR:
            RX_BIT_CLEAR_VALUE(value, mask);
            break;
        case RX_BIT_TEST:
            RX_BIT_TEST_VALUE(context, ex, value, mask);
            break;
        case RX_BIT_TOGGLE:
            RX_BIT_TOGGLE_VALUE(value, mask);
            break;
        case RX_BIT_CONDITIONAL:
            if(condition == 15) {
                RX_BIT_TOGGLE_VALUE(value, mask);
            } else {
                RX_BIT_CONDITIONAL_VALUE(context, value, mask, condition);
            }
            break;
        default:
            break;
    }
    return value;
}
