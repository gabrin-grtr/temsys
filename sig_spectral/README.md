# `sig_spectral`

## Summary

Provides a Goertzel single-tone detector and a static radix-2 real FFT.

## Storage

* Goertzel: `sig_spectral_goertzel_t`
* Real FFT: `sig_spectral_rfft_t` and `SIG_SPECTRAL_RFFT_BUFFER_SIZE(n)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `target_freq_hz` | Hz | `[0, sample_rate_hz / 2)` | required |
| `sample_rate_hz` | Hz | `> 0` | required |
| `block_size` | samples | `> 0` | required |
| `n` | samples | power of 2, `>= 4` | required |

## Constraints

* Goertzel results are available only after a full block completes.
* `sig_spectral_rfft_peak_freq` excludes the DC bin at index 0.

## Core Functions

* Goertzel: `sig_spectral_goertzel_init`, `sig_spectral_goertzel_reset`, `sig_spectral_goertzel_push`, `sig_spectral_goertzel_get_power`, `sig_spectral_goertzel_get_magnitude`
* Real FFT: `sig_spectral_rfft_init`, `sig_spectral_rfft_compute`, `sig_spectral_rfft_peak_freq`

## Minimal Example

```c
#include "sig_spectral.h"

sig_spectral_goertzel_t g;
bool ready = false;
if (sig_spectral_goertzel_init(&g, 50.0f, 1000.0f, 100u) == TEMSYS_OK) {
    sig_spectral_goertzel_push(&g, 1.0f, &ready);
}
```
