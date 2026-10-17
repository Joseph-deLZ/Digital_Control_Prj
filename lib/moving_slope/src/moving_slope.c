#include "moving_slope.h"

void moving_slope_init(moving_slope_t *w, float *samples, int length)
{
    w->samples = samples;
    w->length  = length;
    moving_slope_clear(w);
}

void moving_slope_clear(moving_slope_t *w)
{
    w->next = 0;
    w->full = false;
}

void moving_slope_add(moving_slope_t *w, float x)
{
    w->samples[w->next] = x;
    w->next = (w->next + 1) % w->length;
    if (w->next == 0)
        w->full = true; // the window wrapped, so it holds `length` samples from here on
}

/* the only thing that knows how the ring is ordered; k == 0 is the oldest sample in a full window */
static float nth_oldest(const moving_slope_t *w, int k)
{
    return w->samples[(w->next + k) % w->length];
}

/* --- least squares slope of a full window, per sample. The samples are equally spaced, so the sum of
       the squared deviations of the sample index has the closed form n*(n^2 - 1)/12.
       Single precision on purpose: the esp32 has no hardware `double`. For the window this project
       uses (180 samples of T - Ta, in °C) the partial sums reach ~1e5, where the float epsilon is
       ~0.008, so 180 roundings leave an error of ~0.1 against a numerator of ~486 at a 0.06 °C/min
       threshold -- 0.02%, against sensor noise thousands of times larger */
float moving_slope_per_sample(const moving_slope_t *w)
{
    if (!w->full)
        return 0.0f; // not enough history yet to tell a slope from noise

    const float n      = (float)w->length;
    const float mean_k = (n - 1.0f) / 2.0f;
    float       num    = 0.0f;
    for (int k = 0; k < w->length; k++)
        num += ((float)k - mean_k) * nth_oldest(w, k);

    return num / (n * (n * n - 1.0f) / 12.0f);
}
