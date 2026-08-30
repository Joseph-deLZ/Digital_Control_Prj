#include <unity.h>
#include "16b_register_prbs.h"

#define SAMPLE_TIME   1 // [s]
#define PRBS_DURATION 8 * 3600 // 8 hrs duration, in seconds


void setUp(void) {
    // set stuff up here
}

void tearDown(void) {
    // clean stuff up here
}

void test_prbs_init() {
    int seq_len = PRBS_DURATION/SAMPLE_TIME, // [s]!? << TODO: verificar
        m = 60; // TODO: verificar se apresenta dimensão
    
    double *y;
    y = _16b_register_prbs(seq_len, m); // TODO:
    // verificar se eu não deveria passar `y` como entrada para
    // `_16b_register_prbs()`: instanciar `double *y;`, invocar `malloc()` e
    // invocar `free()` no escopo de uma mesma função

    TEST_ASSERT_NOT_NULL(y);
    
    //for (int i = 0; i < seq_len; i++) {
    //    printf("y[%d] = %f\n", i, y[i]);
    //}

    free(y);
}

int main( int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_prbs_init);
    UNITY_END();
}
