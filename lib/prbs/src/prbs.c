// !!! CÓDIGO IMCOMPLETO !!!

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h> // para teste


double *PRBS(
    int sequence_length, // `N` :
    int register_length, // `b` : must be 8, 16 or 32
    int m        //
) {
    /*
    ...
    */

    double *y;
    y = malloc(sequence_length * sizeof (double));

    if (y == NULL) {
        printf("ERROR: não foi possível alocar memória para o sinal PRBS!\n");
        return NULL; /* obs: qualquer função que invoque 'PRBS()'
                             deve liberar 'y' com 'free(y);' */
    }

    int i = 0;

    for (i = 0; i < sequence_length; i++) {
        y[i] = 0.0;
        printf("%f\n", y[i]);
    }

    /* FIXME: trecho abaixo
    
    // instantiate 'bit_num'-bit shift register var:
    switch (register_length) {
        case 8:
        uint8_t x;
        break;
        case 16:
        uint16_t x;
        // ex: pro caso de b = 16:
        x = 31566;  // x = 0111 1011 0100 1110
        break;
        case 32:
        uint32_t x;
        break;
    }
    */
    

    int j = 1; // shift value
    /* for most cases the XOR of the last bit is with the
       one before the last. The exceptions are */
    //switch (register_length) {
    //    case 5:
    //        j = 2;
    //        break;
    //    case 7:
    //        j = 3;
    //        break;
    //    case 9:
    //        j = 4;
    //        break;
    //    case 10:
    //        j = 3;
    //        break;
    //    case 11:
    //        j = 2;
    //        break;
    //}

    return y; /* obs: qualquer função que invoque 'PRBS()'
                      deve liberar 'y' com 'free(y);' */
}