#ifndef MOVING_SLOPE_H
#define MOVING_SLOPE_H

/*
    Sliding window over the last `length` samples of a signal, and the least squares slope of that
    window: a plateau has settled once the slope stays under some threshold.
    The window doesn't own its storage, so each caller sizes it for its own sample rate.
*/

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float *samples; // `length` samples, provided by the caller
    int    length;
    int    next;    // where the next sample goes; with the window full, also the oldest one
    bool   full;
} moving_slope_t;

void  moving_slope_init(moving_slope_t *w, float *samples, int length); // an empty window over `samples`
void  moving_slope_clear(moving_slope_t *w);                            // empties it again, keeping the storage
void  moving_slope_add(moving_slope_t *w, float x);
float moving_slope_per_sample(const moving_slope_t *w);                 // 0 until the window is full

#ifdef __cplusplus
}
#endif

#endif // MOVING_SLOPE_H
