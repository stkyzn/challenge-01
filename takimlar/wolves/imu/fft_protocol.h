/*
 * fft_protocol.h -- message format between Linux (A53) and the C7x FFT service.
 *
 * Shared by:
 *   mcu/ipc_rpmsg_echo_linux/ipc_rpmsg_echo_linux.c   (C7x side)
 *   imu-udp/main.c                                    (Linux side)
 * Keep both copies identical.
 *
 * Both CPUs are little-endian and the structs contain only 4-byte and 2-byte
 * fields laid out without padding, so they can be sent as raw bytes.
 * An RPMsg payload is at most 496 bytes; both messages fit in one.
 */
#ifndef FFT_PROTOCOL_H_
#define FFT_PROTOCOL_H_

#include <stdint.h>

#define FFT_N         128u            /* FFT size: samples per request          */
#define FFT_BINS      (FFT_N / 2u)    /* amplitude bins returned: 0 .. N/2-1    */

#define FFT_REQ_MAGIC 0x51544646u     /* "FFTQ" little-endian: request          */
#define FFT_REP_MAGIC 0x52544646u     /* "FFTR" little-endian: reply            */

/* Linux -> C7x: one window of samples (any unit; imu-udp sends milli-g). */
typedef struct
{
    uint32_t magic;                   /* FFT_REQ_MAGIC                          */
    uint32_t seq;                     /* echoed back in the reply               */
    int16_t  samples[FFT_N];
} fft_request_t;                      /* 8 + 256 = 264 bytes                    */

/* C7x -> Linux: single-sided amplitude spectrum. */
typedef struct
{
    uint32_t magic;                   /* FFT_REP_MAGIC                          */
    uint32_t seq;                     /* copied from the request                */
    uint32_t kernel_ns;               /* C7x time for one FFTLIB kernel call    */
    int32_t  status;                  /* 0 = OK, otherwise FFTLIB error code    */
    float    amplitude[FFT_BINS];     /* same unit as the input samples         */
} fft_reply_t;                        /* 16 + 256 = 272 bytes                   */

#endif /* FFT_PROTOCOL_H_ */
