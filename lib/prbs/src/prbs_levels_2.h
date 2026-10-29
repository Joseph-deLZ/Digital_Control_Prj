// copy of prbs_levels.h with a 5x longer clock period -- do not edit by hand
// u = idinput(31500, 'PRBS', [0 1/500], [11580 16300]), saved as u(1:500:end)

#ifndef PRBS_LEVELS_2_H
#define PRBS_LEVELS_2_H

#include <stdint.h>

#define PRBS_HOLD_SAMPLES 500 // each level is held for this many samples
#define PRBS_LEVEL_COUNT  63 // PRBS_LEVEL_COUNT * PRBS_HOLD_SAMPLES = 31500 samples
#define PRBS_LOW_LEVEL    11580 // D-
#define PRBS_HIGH_LEVEL   16300 // D+

static const uint16_t prbs_levels[PRBS_LEVEL_COUNT] = {
    11580, 11580, 11580, 11580, 11580, 11580, 16300, 11580, 16300, 11580, 16300, 11580, 11580, 16300, 16300,
    11580, 11580, 16300, 11580, 11580, 11580, 16300, 11580, 11580, 16300, 11580, 16300, 16300, 11580, 16300,
    16300, 11580, 11580, 11580, 16300, 16300, 16300, 11580, 16300, 11580, 11580, 11580, 11580, 16300, 16300,
    11580, 16300, 11580, 16300, 16300, 16300, 11580, 11580, 16300, 16300, 16300, 16300, 11580, 16300, 16300,
    16300, 16300, 16300,
};

#endif // PRBS_LEVELS_2_H
