// In place of Klipper's stepcompress.c and pyhelper.c for klipper-check: the
// step compressor only records each step (direction, clock), with the clock
// computed as stepcompress_append() computes it.
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

struct stepcompress {
    int sdir;
    double freq;
    size_t n, cap;
    uint64_t *clock;
    uint8_t *dir;
};

struct stepcompress *rec_alloc(double freq)
{
    struct stepcompress *sc = calloc(1, sizeof(*sc));
    sc->freq = freq;
    return sc;
}

size_t rec_take(struct stepcompress *sc, uint64_t *clock, uint8_t *dir, size_t max)
{
    size_t n = sc->n < max ? sc->n : max;
    for (size_t i = 0; i < n; i++) {
        clock[i] = sc->clock[i];
        dir[i] = sc->dir[i];
    }
    sc->n = 0;
    return n;
}

int stepcompress_append(struct stepcompress *sc, int sdir, double print_time, double step_time)
{
    if (sc->n == sc->cap) {
        sc->cap = sc->cap ? 2 * sc->cap : 4096;
        sc->clock = realloc(sc->clock, sc->cap * sizeof(*sc->clock));
        sc->dir = realloc(sc->dir, sc->cap);
    }
    sc->clock[sc->n] = (uint64_t)((print_time + step_time) * sc->freq);
    sc->dir[sc->n++] = sdir;
    sc->sdir = sdir;
    return 0;
}

int stepcompress_commit(struct stepcompress *sc)
{
    return 0;
}

int stepcompress_get_step_dir(struct stepcompress *sc)
{
    return sc->sdir;
}

void errorf(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    vfprintf(stderr, fmt, args);
    va_end(args);
    fputc('\n', stderr);
}
