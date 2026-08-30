#include "16b_register_prbs.h"

// para testes:
void printBinary(int num) {
    for (int i = sizeof(int) * 8 - 1; i >= 0; i--) {
        printf("%d", (num >> i) & 1);
    }
    printf("\n");
}


double *_16b_register_prbs(
    int sequence_length, // `N` :
    //int register_length, // `b` :
    int m                //
) {
    /*
    ...
    */

    if (m == 0) {
        printf("ERROR: 'm' deve ser valor inteiro, positivo e não nulo!\n");
        return NULL;
    }else if (sequence_length == 0) {
        printf("ERROR: 'sequence_length' deve ser valor inteiro, positivo e não nulo!\n");
        return NULL;
    }else if (sequence_length < 0 || m < 0) {
        printf("ERROR: argumentos 'sequence_length' e 'm' devem ser ambos positivos!\n");
        return NULL;
    }

    double *y;
    y = malloc(sequence_length * sizeof (double)); // talvez: mudar para array de uint16_t

    if (y == NULL) {
        printf("ERROR: não foi possível alocar memória para o sinal PRBS!\n");
        return NULL; /* obs: qualquer função que invoque 'PRBS()'
                             deve liberar 'y' com 'free(y);' -- TODO: verificar o que ocorre pros casos em que é retornado NULL e free() é invocado para a variávei de retorno; i.e. free(NULL)  */
    }

    for (int i = 0; i < sequence_length; i++)
        y[i] = 0.0;


    // instantiate 16-bit shift register var
    uint16_t x = 31566;  // x = 0111 1011 0100 1110
    int j = 1; // shift value valid for 16b register

    for (int i = 0, last_idx = sequence_length/m ; i < last_idx; i++) { // TODO: conferir otimização: " , last_idx = sequence_length/m ; i < last_idx;"

        int lower_idx = m * i,
            upper_idx = m * (i + 1) - 1,
            x_lsb     = x & 1,
            x_2nd_lsb = x & 2;
        unsigned int xor_result;

        printf("i = %d: ", i); // teste
        printBinary(x);
        //printf("  | x_lsb = %d  | x_2nd_lsb = %d  | ", x_lsb, x_2nd_lsb); // teste


        
        for (int _ = lower_idx; _ <= upper_idx; _++) {
            y[_] = x_lsb; // least significant bit of `x`
            // TODO: verificar se linha acima precisa de type casting
        }

        x_2nd_lsb = x_2nd_lsb / 2; // 1 logical right shift
        // TODO: verificar se o bit mais significativo vai ser sempre 0 após o shift acima
        //printf("x_2nd_lsb(after shift) = %d  | ", x_2nd_lsb); // teste


        xor_result = x_lsb ^ x_2nd_lsb;
        //printf("x[15](= %d) xor x[14](= %d) => %d  | ", x_lsb, x_2nd_lsb, xor_result); // teste

        xor_result = xor_result << 15;
        //printf("xor_result << 16 = ", xor_result); // teste
        //printBinary(xor_result);
        //printf("\n");

        x = x >> 1;
        x += xor_result;
    }

    return y;
}
