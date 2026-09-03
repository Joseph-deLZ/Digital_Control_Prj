#include "16b_register_prbs.h"


uint8_t *_16b_register_prbs(
    int sequence_length, //
    int m                //
) {
    /*
    ...
    */

    if (sequence_length <= 0 || m <= 0)
        return NULL; /* obs: qualquer função que invoque 'PRBS()' deve liberar 'y' com 'free(y);' */

    uint8_t *y;
    y = malloc(sequence_length * sizeof (uint8_t)); // 1 byte per sample: `y[i]` only ever holds 0 or 1

    if (y == NULL) {
        return NULL; /* obs: qualquer função que invoque 'PRBS()' deve liberar 'y' com 'free(y);' */
    }

    for (int i = 0; i < sequence_length; i++)
        y[i] = 0;


    uint16_t x = 0b0111101101001110; // instantiate 16-bit shift register var

    int j = 1; // shift value valid for 16b register

    for (int i = 0; i < sequence_length/m; i++) {

        int lower_idx = m * i,
            upper_idx = m * (i + 1) - 1,
            x_lsb     = x & 1,
            x_2nd_lsb = x & 2;
        unsigned int xor_result;
        
        for (int _ = lower_idx; _ <= upper_idx; _++)
            y[_] = (uint8_t)x_lsb; // least significant bit of `x`

        x_2nd_lsb >>= 1;
        xor_result = x_lsb ^ x_2nd_lsb;
        xor_result <<= 15;

        x >>= 1;
        x += xor_result;
    }

    return y;
}
