# VQF-C: A Lightweight Implementation of VQF for Embedded Devices

**VQF-C** is a C language implementation of the full [VQF](https://github.com/dlaidig/vqf), with credit to the original project's author for their pioneering work. This project aims to bring the full capabilities of VQF to embedded devices such as Cortex-M4F and RISC-V MCUs, with minimal overhead.

## Key Highlights
- **Full Version VQF Functionality**: The implementation retains the full feature set of the original [VQF full version](https://github.com/dlaidig/vqf/blob/main/vqf/cpp/vqf.cpp).
- **Easy Integration**: The code is structured to be easily integrated into existing C environments for embedded MCUs/chips.

## Usage
To use VQF-C in your embedded application, include the headers and utilize the provided functions.

```c
#include "vqf.h"

int main() {
    // Initialize VQF-C and perform operations
    vqf_real_t gyr[3];
    vqf_real_t acc[3];
    vqf_real_t mag[3];

    vqf_real_t quat6D[4];
    vqf_real_t quat9D[4];

    vqf_real_t gyrTs = 0.000250;
    vqf_real_t accTs = 0.001;
    vqf_real_t magTs = 5.0;
    initVqf(gyrTs, accTs, magTs);

    while (1) {
        // Update VQF-C with new sensor data
        if (newGyrData) updateGyr(gyr);
        if (newAccData) updateAcc(acc);
        if (newMagData) updateMag(mag);

        if (newGyrData || newAccData) {
            quat6D = getQuat6D();
        }

        if (newMagData) {
            quat9D = getQuat9D();
        }
    }

    return 0;
}
```

## Bounded-oscillation rest detection

Define `VQF_BOUNDED_OSCILLATION_REST` and set `VQF_OSCILLATION_DWELL_S` to
a positive integer in seconds for both the library and its callers. The gyro
and accelerometer each run two filters at their own sample rate: the ordinary
rest filter uses `restFilterTau` and the oscillation filter uses 12 seconds.
Both use compensated `vqf_real_t` integrators for level and velocity.

The same option applies these integrators to the 14 channels that share
`tauAcc`: inertial acceleration (3), the rotation matrix (9) and the first
two components of rotated bias (2). The last 11 update even at rest when
rest bias estimation is enabled. Toggling motion bias estimation restarts
their running mean without restarting the acceleration filter. `setTauAcc`
preserves each bank's startup sums or adapts its running state. Switching
to bypass (`tauAcc < accTs/2`) drains the two previous delays before passing
samples through unchanged.

Without this option, ordinary rest and `tauAcc` filters use direct form.
Compile without fast-math and reinitialize saved state from builds with a
different filter layout, even if `sizeof(vqf_state_t)` is unchanged.

While the oscillation profile is active, 24 seconds of quiet yaw trend arm
the slow-turn detector. A sustained trend in one direction for 4 seconds
holds the gravity-axis component of the rest bias observation at its prior
reference. The other two components continue to track bias. The hold ends
after 5 seconds near the reference, after 90 seconds, or on profile exit.
Very slow turns can still look like bias drift.

The exact switches below apply to the original arithmetic paths. They do
not make the compensated filters bit-identical to direct-form filters.

## Optional exact arithmetic for mixed precision

On targets that emulate double precision, three switches can reduce the cost of
the filter while retaining its double-precision history and coefficients. Define
any combination when compiling `src/vqf.c`. All three are off by default and
have no effect in `VQF_SINGLE_PRECISION` builds.

| Switch | Operations replaced |
| --- | --- |
| `VQF_EXACT_LP` | Three feed-forward products per steady-state Butterworth step |
| `VQF_EXACT_MEAN` | Divisions by the shared sample count during filter initialization |
| `VQF_EXACT_INV` | Nine divisions by the determinant in the 3×3 inverse |

For example, to enable all three with GCC or Clang, use

```sh
cc -std=c11 -O2 -fno-fast-math -ffp-contract=off \
   -DVQF_EXACT_LP -DVQF_EXACT_MEAN -DVQF_EXACT_INV -c src/vqf.c
```

The comparison is with the same mixed-precision build and parameters under
IEEE 754 binary32/binary64, matching integer and float byte order, round to
nearest with ties to even, gradual underflow, and no excess precision or
contraction. Keep these settings for both builds. The code checks the type
widths and rejects fast-math, but the caller must ensure the floating-point
environment. Exception flags and NaN payloads are outside the guarantee.

The low-pass path checks for symmetric coefficients before reusing a rounded
product. The division paths share a reciprocal estimate and check each candidate
against an integer bound that accounts for both roundings in `(float)(a / d)`.
If a check fails, the original expression runs. Check code size, stack and
worst-case latency on your target, especially when enabling the inverse.

### Verification

Run `tests/exact/run.sh` with a C11 compiler and a POSIX dynamic loader.
It compares full state and outputs after each operation, tests each switch
combination and stresses the arithmetic directly. The bounded build also
checks the 14 channels against direct-form outputs across `tauAcc` changes
and bypass transitions. Set `CC` and `CFLAGS` to select a compiler and
optimization level.

The [Lean proof](tests/exact/lean/Exact.lean) models the significand arithmetic,
the division guard, and equality of state traces for a shared deterministic
caller. The correspondence to C, compiler behavior and floating-point environment
are assumptions. Lean is only needed to check the proof. With Lean and Lake
available through elan, run

```sh
cd tests/exact/lean
lake exe cache get Mathlib.Tactic.Linarith Mathlib.Tactic.Ring
lake env lean Exact.lean
```

## TODO

- Integrate CMSIS-DSP library functions for mathematics and filtering to replace current implementations, aiming to achieve better runtime performance.

## License
VQF-C is open source and available under the [MIT License](https://opensource.org/license/mit). This means that you can use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the software. The full terms of the license are detailed in the [LICENSE](/LICENSE) file.

For a quick overview, here are some key points about the [MIT License](https://opensource.org/license/mit):

- **Free to use**: You can use VQF-C in your projects without any cost.
- **Permissive**: You can modify the source code and distribute your modified versions.
- **No Warranty**: The software is provided "as is" without any warranties.
- **Requiring preservation of copyright and license notices**: You must include the copyright notice and a pointer to where the MIT License can be found in any substantial portions of the software.

For the full legal text, see the [LICENSE](/LICENSE) file.
