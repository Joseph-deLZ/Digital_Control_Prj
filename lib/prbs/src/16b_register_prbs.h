#ifndef _16B_REGISTER_PRBS
#define _16B_REGISTER_PRBS

#include <stdio.h>  // TODO: remover para versão final
#include <stdlib.h>
#include <stdint.h> // para teste

//#define REGISTER_LENGTH  16 // bits

double *_16b_register_prbs(int sequence_length, int m);
void printBinary(int num); // para teste

#endif // _16B_REGISTER_PRBS