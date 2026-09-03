#include <unity.h>
#include "16b_register_prbs.h"
#include <stdio.h>

#define SAMPLE_TIME   1 // [s]
#define PRBS_DURATION (8 * 3600) // 8 hrs duration, in seconds
#define PRBS_M        60 // TODO: verificar se apresenta dimensão
#define PRBS_LENGTH   (PRBS_DURATION / SAMPLE_TIME) // [s]!? << TODO: verificar


void setUp(void) {
    // set stuff up here
}

void tearDown(void) {
    // clean stuff up here
}


void test_prbs_alloc() {
    uint8_t *y = _16b_register_prbs(PRBS_LENGTH, PRBS_M); // TODO:
    // verificar se eu não deveria passar `y` como entrada para
    // `_16b_register_prbs()`: instanciar `uint8_t *y;`, invocar `malloc()` e
    // invocar `free()` no escopo de uma mesma função

    TEST_ASSERT_NOT_NULL(y);
    free(y);
}

static void check_prbs_rejects(int sequence_length, int m) {
    /* `TEST_ASSERT_*` aborts via longjmp, so nothing after this
       line runs; there is deliberately no `free()`, as the pointer is NULL
       whenever control reaches the end of the function. */
    TEST_ASSERT_NULL(_16b_register_prbs(sequence_length, m));
}

void test_prbs_fails_4_zero_m() { check_prbs_rejects(PRBS_LENGTH, 0); }

void test_prbs_fails_4_zero_length() { check_prbs_rejects(0, PRBS_M); }

void test_prbs_fails_4_negative_m() { check_prbs_rejects(PRBS_LENGTH, -1); }

void test_prbs_fails_4_negative_length() { check_prbs_rejects(-1, PRBS_M); }

void test_prbs_fails_4_both_arguments_negative() { check_prbs_rejects(-1, -1); }

#ifdef GEN_PRBS_DUMP_FILE // macro defined for the compilation command via `build_flags` in platformio.ini

/* `pio test` executes the binary in a working dir set to the PlatformIO prj
   root (`test/cli.py`: `with fs.cd(project_dir)`), regardless of the machine
   or dir from which it is run. Therefore, this relative path always resolves
   to the location alongside this file. */
#define PRBS_DATA_PATH "test/test_prbs/prbs_data.txt"

static void dump_prbs_waveform(const uint8_t *y, int sequence_length) {
    FILE *fp = fopen(PRBS_DATA_PATH, "w");

    if (fp == NULL) {
        printf("ERROR: couldn't open '" PRBS_DATA_PATH "' for writing!\n");
        return;
    }

    for (int i = 0; i < sequence_length; i++) {
        fprintf(fp, "%d\n", y[i]); // `y[i]` is promoted to `int` by the default argument promotions
    }

    fclose(fp);
}
#endif


int main( int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_prbs_alloc);
    RUN_TEST(test_prbs_fails_4_zero_m);
    RUN_TEST(test_prbs_fails_4_zero_length);
    RUN_TEST(test_prbs_fails_4_negative_m);
    RUN_TEST(test_prbs_fails_4_negative_length);
    RUN_TEST(test_prbs_fails_4_both_arguments_negative);
    UNITY_END();

    #ifdef GEN_PRBS_DUMP_FILE // macro defined for the compilation command via `build_flags` in platformio.ini
        uint8_t *y = _16b_register_prbs(PRBS_LENGTH, PRBS_M);

        if (y != NULL) {
            dump_prbs_waveform(y, PRBS_LENGTH);
            free(y);
        } else {
            printf("ERROR: dump aborted!\n");
        }
    #endif

}
