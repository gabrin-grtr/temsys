# `sig_spectral`

Goertzel single-tone detector and static radix-2 real FFT.

## Specifications

* **Goertzel storage:** `sig_spectral_goertzel_t`
* **FFT storage:** `sig_spectral_rfft_t` and `SIG_SPECTRAL_RFFT_BUFFER_SIZE(n)` elements of type `temsys_real_t`
* **FFT length:** power of 2, at least 4
* **Safety:** non-finite checks honor `TEMSYS_ENABLE_SAFETY_CHECKS`

## Core API

* `sig_spectral_goertzel_init`, `sig_spectral_goertzel_reset`, `sig_spectral_goertzel_push`: accumulate samples over a block of length `block_size`
* `sig_spectral_goertzel_get_power` and `sig_spectral_goertzel_get_magnitude`: read result after a block completes
* `sig_spectral_rfft_init`: bind work buffer and optional Hann window
* `sig_spectral_rfft_compute`: compute single-sided magnitude spectrum of length `n / 2 + 1`
* `sig_spectral_rfft_peak_freq`: locate dominant peak bin excluding DC
