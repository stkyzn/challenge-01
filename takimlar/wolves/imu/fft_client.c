// fft_client.c -- see fft_client.h

#include "fft_client.h"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define A53_TIMING_RUNS 50u
#define PI_D 3.14159265358979323846

_Static_assert(sizeof(fft_request_t) == 264, "fft_request_t layout must match the C7x side");
_Static_assert(sizeof(fft_reply_t) == 272, "fft_reply_t layout must match the C7x side");
_Static_assert((FFT_N & (FFT_N - 1u)) == 0u, "FFT_N must be a power of two");

static double now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec / 1e3;
}

// Iterative radix-2 complex FFT, imaginary input zero. Deliberately plain C:
// it is what the A53 would run without an accelerator.
void fft_reference(const float* x, float* amplitude)
{
    static float cos_tab[FFT_N / 2u], sin_tab[FFT_N / 2u];
    static int tables_ready = 0;
    float re[FFT_N], im[FFT_N];

    if (!tables_ready)
    {
        for (uint32_t k = 0; k < FFT_N / 2u; k++)
        {
            cos_tab[k] = (float)cos(2.0 * PI_D * (double)k / (double)FFT_N);
            sin_tab[k] = (float)sin(2.0 * PI_D * (double)k / (double)FFT_N);
        }
        tables_ready = 1;
    }

    // Bit-reversed copy.
    uint32_t bits = 0;
    while ((1u << bits) < FFT_N)
    {
        bits++;
    }
    for (uint32_t i = 0; i < FFT_N; i++)
    {
        uint32_t r = 0;
        for (uint32_t b = 0; b < bits; b++)
        {
            r |= ((i >> b) & 1u) << (bits - 1u - b);
        }
        re[r] = x[i];
        im[r] = 0.0f;
    }

    // Butterflies.
    for (uint32_t len = 2; len <= FFT_N; len <<= 1)
    {
        const uint32_t half = len / 2u;
        const uint32_t step = FFT_N / len;
        for (uint32_t start = 0; start < FFT_N; start += len)
        {
            for (uint32_t j = 0; j < half; j++)
            {
                const float wr = cos_tab[j * step];
                const float wi = -sin_tab[j * step];
                const uint32_t a = start + j;
                const uint32_t b = a + half;
                const float tr = re[b] * wr - im[b] * wi;
                const float ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }

    for (uint32_t k = 0; k < FFT_BINS; k++)
    {
        const float scale = (k == 0) ? (1.0f / (float)FFT_N) : (2.0f / (float)FFT_N);
        amplitude[k] = sqrtf(re[k] * re[k] + im[k] * im[k]) * scale;
    }
}

int fft_client_open(fft_client_t* c, const char* dev_path)
{
    memset(c, 0, sizeof(*c));
    c->fd = open(dev_path, O_RDWR);
    return (c->fd < 0) ? -errno : 0;
}

void fft_client_close(fft_client_t* c)
{
    if (c->fd >= 0)
    {
        close(c->fd);
        c->fd = -1;
    }
}

int fft_client_push(fft_client_t* c, float sample, float dt, fft_result_t* out)
{
    c->window[c->head] = sample;
    c->dt[c->head] = dt;
    c->head = (c->head + 1u) % FFT_N;
    if (c->filled < FFT_N)
    {
        c->filled++;
    }
    c->since_last++;

    if (c->filled < FFT_N || c->since_last < FFT_HOP)
    {
        return 0;
    }
    c->since_last = 0;

    // Oldest -> newest, mean removed (drops gravity / DC so the small
    // vibrations are not dwarfed by bin 0), converted to integer milli-units.
    float ordered[FFT_N];
    float mean = 0.0f, dt_sum = 0.0f;
    for (uint32_t i = 0; i < FFT_N; i++)
    {
        const uint32_t idx = (c->head + i) % FFT_N;
        ordered[i] = c->window[idx];
        mean += ordered[i];
        dt_sum += c->dt[idx];
    }
    mean /= (float)FFT_N;

    fft_request_t req;
    float as_sent[FFT_N];  // exactly what the C7x will see, for the reference
    req.magic = FFT_REQ_MAGIC;
    req.seq = ++c->seq;
    for (uint32_t i = 0; i < FFT_N; i++)
    {
        float v = (ordered[i] - mean) * 1000.0f;
        if (v > 32767.0f)
        {
            v = 32767.0f;
        }
        else if (v < -32768.0f)
        {
            v = -32768.0f;
        }
        req.samples[i] = (int16_t)lrintf(v);
        as_sent[i] = (float)req.samples[i];
    }

    // --- C7x ---
    fft_reply_t rep;
    const double t0 = now_us();
    if (write(c->fd, &req, sizeof(req)) != (ssize_t)sizeof(req))
    {
        return -EIO;
    }
    const ssize_t n = read(c->fd, &rep, sizeof(rep));
    const double t1 = now_us();
    if (n < 0)
    {
        return -errno;
    }
    if (n != (ssize_t)sizeof(rep) || rep.magic != FFT_REP_MAGIC || rep.seq != req.seq)
    {
        // Most likely the C7x is running firmware without the FFT service
        // and simply echoed (or prefixed) our bytes.
        return -EPROTO;
    }

    // --- A53 reference: correctness check and timing ---
    float ref[FFT_BINS];
    const double t2 = now_us();
    for (uint32_t r = 0; r < A53_TIMING_RUNS; r++)
    {
        fft_reference(as_sent, ref);
    }
    const double t3 = now_us();

    float peak = 1e-6f, err = 0.0f;
    for (uint32_t k = 0; k < FFT_BINS; k++)
    {
        if (ref[k] > peak)
        {
            peak = ref[k];
        }
        const float d = fabsf(ref[k] - rep.amplitude[k]);
        if (d > err)
        {
            err = d;
        }
    }

    out->seq = rep.seq;
    out->status = rep.status;
    out->sample_rate_hz = (dt_sum > 0.0f) ? (float)FFT_N / dt_sum : 0.0f;
    memcpy(out->amplitude, rep.amplitude, sizeof(out->amplitude));
    out->c7x_kernel_ns = rep.kernel_ns;
    out->roundtrip_us = t1 - t0;
    out->a53_ns = (t3 - t2) * 1000.0 / (double)A53_TIMING_RUNS;
    out->max_error_pct = 100.0f * err / peak;
    return 1;
}
