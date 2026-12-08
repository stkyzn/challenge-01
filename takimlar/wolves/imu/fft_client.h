// fft_client.h -- Linux side of the C7x FFT service.
//
// Collects samples into a sliding window, sends each full window to the C7x
// over RPMsg (/dev/rpmsgN) and returns the spectrum it gets back. The same
// window is also transformed on the A53 with a plain C FFT, which serves two
// purposes: it checks that the C7x answer is right, and it gives an A53 timing
// to compare the accelerator against.

#ifndef FFT_CLIENT_H_
#define FFT_CLIENT_H_

#include "fft_protocol.h"
#include <stdint.h>

#define FFT_HOP 32u  // new spectrum every FFT_HOP samples (windows overlap by N - HOP)

typedef struct
{
    int fd;
    float window[FFT_N];  // ring buffer of samples
    float dt[FFT_N];      // time step of each sample, for the real sample rate
    uint32_t head;        // next write position
    uint32_t filled;      // samples stored so far (saturates at FFT_N)
    uint32_t since_last;  // samples since the last FFT
    uint32_t seq;
} fft_client_t;

typedef struct
{
    uint32_t seq;
    int32_t status;              // C7x status, 0 = OK
    float sample_rate_hz;        // measured over the window
    float amplitude[FFT_BINS];   // from the C7x, input units (milli-g)
    uint32_t c7x_kernel_ns;      // C7x time for one FFTLIB call (its own benchmark)
    double roundtrip_us;         // Linux write -> C7x -> Linux read
    double a53_ns;               // A53 time for one plain-C FFT of the same window
    float max_error_pct;         // C7x vs A53 result, % of the largest amplitude
} fft_result_t;

// Opens the RPMsg device. Returns 0 or -errno.
int fft_client_open(fft_client_t* c, const char* dev_path);
void fft_client_close(fft_client_t* c);

// Adds one sample. Returns 1 and fills *out when a new spectrum was computed,
// 0 when more samples are needed, or a negative errno on a communication error.
int fft_client_push(fft_client_t* c, float sample, float dt, fft_result_t* out);

// Plain C reference: single-sided amplitude spectrum of FFT_N real samples,
// scaled the same way as the C7x (|X0|/N, 2|Xk|/N). Exposed for testing.
void fft_reference(const float* x, float* amplitude);

#endif // FFT_CLIENT_H_
