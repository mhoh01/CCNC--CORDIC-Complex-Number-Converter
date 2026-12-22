## How it works

This project implements an iterative, fixed-point **4-bit Cartesian-to-Polar converter** using the circular **CORDIC** algorithm in vectoring mode. Given a complex number $x + jy$ as signed 4-bit two's-complement coordinates, it computes the polar magnitude $r$ and angle $\theta$ using only shifts, additions, and subtractions. No multipliers or lookup tables are used for the full input space.

To fit comfortably inside a single `1×1` TinyTapeout tile (~61 flip-flops total), the design uses a **single-stage iterative architecture** that reuses one shared 15-bit signed barrel shifter and adder/subtractor stage across all rotation and gain-scaling steps.

### Pin Mapping

| Pin | Signal | Direction | Description |
| :--- | :--- | :--- | :--- |
| `ui_in[3:0]` | `x_in` | Input | Signed 4-bit two's complement real part (`int4`: `-8` to `+7`) |
| `ui_in[7:4]` | `y_in` | Input | Signed 4-bit two's complement imaginary part (`int4`: `-8` to `+7`) |
| `uo_out[3:0]` | `r_out` | Output | Unsigned 4-bit radius (`uint4`: `0` to `11`, saturated at `15`) |
| `uo_out[7:4]` | `angle_out` | Output | Unsigned 4-bit angle (`uint4`: `0` to `15`, where $\theta = \text{angle} \cdot \frac{2\pi}{16}$, i.e., $22.5^\circ$ per LSB; fixed to `0` at `(0, 0)`) |
| `uio_in[0]` | `valid_in` | Input | High (`1`) for 1 clock cycle to latch a new input when `ready = 1` |
| `uio_out[1]` | `valid_out` | Output | Pulses high (`1`) for 1 clock cycle when `r_out` and `angle_out` are ready |
| `uio_out[2]` | `ready` | Output | High (`1`) when idle (`ST_IDLE`) and ready to accept a new input (`0` while busy) |
| `uio_in[7:1]` | Unused | Input | Ignored internally (`uio_oe = 8'b0000_0110`) |
| `uio_out[7:3]`, `uio_out[0]` | Unused | Output | Tied to `0` (`uio_oe = 8'b0000_0110`) |
| `rst_n` | Reset | Input | Synchronous, active-low reset (returns FSM to `ST_IDLE` with `ready = 1`, clears `uo_out` and `valid_out`) |

### Internal Arithmetic (Q9 Fixed-Point)

- **Data format:** Inputs are sign-extended to 15-bit signed (`signed [14:0]`) and shifted left by 9 bits (`scale = 512`, **Q9** format) before negation or rotation. Sign-extending first ensures `-8` negates safely to `+4096` without overflow.
- **Angle representation:** A full circle ($2\pi$) is mapped to `16` output counts, so $\pi = 8$ (`4096` in Q9). The 9 precomputed rotation angles $\alpha_i = \text{round}\!\left(\frac{\arctan(2^{-i})}{2\pi} \cdot 16 \cdot 512\right)$ are:
  `1024, 605, 319, 162, 81, 41, 20, 10, 5` (for `i = 0..8`).
- **CORDIC gain compensation:** After 9 rotations, $x$ is scaled up by $A_9 = \prod_{i=0}^{8} \sqrt{1 + 2^{-2i}} \approx 1.64676$. To cancel this gain without a multiplier, the inverse factor $K = 1/A_9 \approx 0.60725$ is quantized to 8 fractional bits as `k_fixed = 155` (`0b10011011`, i.e., $155/256 \approx 0.60547 = 2^{-1} + 2^{-4} + 2^{-5} + 2^{-7} + 2^{-8}$). Rather than adding a separate accumulator register, `y` is cleared to `0` after the last rotation and reused to accumulate these 5 shifted copies of `x`.
- **Rounding & saturation:** Before outputting, `256` (`0.5` in Q9) is added to both the accumulated radius and `z`, followed by an arithmetic right-shift by 9 (`>>> 9`). `r_out` is saturated to `[0, 15]` and `angle_out` takes the lower 4 bits (`mod 16`), except at `(0, 0)` where `angle_out` is forced to `0`.

### Operation & Timing (15-Cycle Latency)

The internal FSM cycles through three states (`ST_IDLE` → `ST_ITER` → `ST_SCALE` → `ST_IDLE`):

1. **`ST_IDLE` (1 cycle, `ready = 1`):** When `valid_in = 1`, `(x_in, y_in)` are latched, scaled to Q9, and checked internally for zero (`is_zero <= (x_in == 0) && (y_in == 0)`). If `x < 0` (2nd/3rd quadrant), both `x` and `y` are negated and `z` is initialized to `4096` ($\pi$), reducing the vector to $[-90^\circ, +90^\circ]$ where circular CORDIC converges. Otherwise `z = 0`.
2. **`ST_ITER` (9 cycles, `step = 0..8`, `ready = 0`):** Rotates the vector toward the positive x-axis (`y -> 0`). If `y >= 0`, it computes `x + (y >>> step)`, `y - (x >>> step)`, `z + alpha_step`; otherwise it flips the signs. On `step = 8`, `y` is cleared to `0` for reuse.
3. **`ST_SCALE` (5 cycles, `step = 0..4`, `ready = 0`):** Accumulates `x >>> 1`, `x >>> 4`, `x >>> 5`, `x >>> 7`, and `x >>> 8` into `y`. On the final cycle (`step = 4`), it rounds, saturates/masks the outputs (forcing `angle_out = 0` when `is_zero = 1`), pulses `valid_out = 1` for 1 clock cycle, and returns to `ST_IDLE` (`ready = 1`).

- **Latency & throughput:** Exactly **15 clock cycles** from the rising edge that latches `valid_in = 1` to the rising edge where `valid_out = 1` pulses high. Because `ready` returns to `1` on that same completion edge, a new input can be submitted immediately on the very next clock cycle (1 sample per 15 clock cycles max).
- **Ready & busy handling:** `ready` is a combinational output (`state == ST_IDLE`, zero extra flip-flops): it is `1` immediately after reset, `0` during all 14 busy cycles, and `1` again when `valid_out` pulses high. While `ready = 0`, any premature `valid_in = 1` pulses and changes on `ui_in` are ignored without corrupting the active calculation or `is_zero`.
- **Output hold:** Between completions, `uo_out` holds the previous result until the next conversion finishes or `rst_n` goes low.
- **Origin edge case `(0, 0)`:** Mathematically the angle is undefined at the origin. Rather than letting the rotations sum to `4` (`90°`), the hardware internally latches `is_zero` and outputs `r_out = 0` and `angle_out = 0` (matching `math.atan2(0, 0)`).

### Example Inputs

| `(x, y)` | `ui_in` (`{y, x}`) | Expected `(r, angle)` | `uo_out` (`{angle, r}`) | Note |
| :--- | :--- | :--- | :--- | :--- |
| `(0, 0)` | `0x00` | `(0, 0)` | `0x00` | Origin: `angle_out` forced to `0` internally |
| `(3, 4)` | `0x43` | `(5, 2)` | `0x25` | $\sqrt{3^2+4^2}=5$, $\text{atan2}(4,3) \approx 53.1^\circ \rightarrow 2 \times 22.5^\circ = 45^\circ$ |
| `(-8, -8)` | `0x88` | `(11, 10)` | `0xAB` | Largest magnitude: $\sqrt{128} \approx 11.31 \rightarrow 11$, $225^\circ = 10 \times 22.5^\circ$ |

## How to test

The design is verified with a **cocotb** testbench using a black-box comparison against a 64-bit floating-point **gold-standard Python model**:

- `r_gold = round(math.hypot(x, y))`
- `angle_gold = round((math.atan2(y, x) / (2 * math.pi)) * 16) & 0xF`

Angle error is measured using circular wrap-around distance modulo 16 (e.g., distance between `15` and `1` is `2`). Because `(0, 0)` explicitly returns `angle_out = 0` (matching `math.atan2(0, 0)`), **all 256 radii and all 256 angles** are asserted with no exceptions. Every test checks `uio_oe == 8'b0000_0110`, verifies `ready` (`uio_out[2]`) and `valid_out` (`uio_out[1]`) on every cycle, checks that unused `uio_out` bits (`[7:3]` and `[0]`) remain `0`, injects random noise on unused `uio_in[7:1]` pins, and enforces **`0 LSB` maximum error** against the golden model.

### Test Coverage

1. **`test_01_reset_and_idle_behavior`:** Confirms synchronous active-low reset clears `uo_out` and `valid_out`, sets `ready = 1`, and configures `uio_oe = 8'b0000_0110`. Drives 60 idle cycles (`valid_in = 0`) with random `(x, y)` garbage (including `(0, 0)`) and verifies `ready` stays `1` with zero spurious `valid_out` pulses.
2. **`test_02_algorithm_exhaustive_all_256`:** Runs every signed `int4` `(x, y)` pair in `[-8, 7] × [-8, 7]` in shuffled order. Checks all 256 radii and all 256 angles (including `(0, 0) -> (0, 0)`) against the floating-point gold standard and validates `ready`/`valid_out` timing on every cycle.
3. **`test_03_sequential_multi_value_streams`:** Verifies continuous multi-value operation without resetting between phases: a max-rate stream (1 new input every 15 cycles) with sharp quadrant-to-quadrant jumps, `(0, 0)`, and random bursts, variable extra idle gaps (`0, 1, 2, 5, 15, 23` cycles), and a random mix of valid (~65%) and skipped invalid slots, validating `ready` and `valid_out` throughout.
4. **`test_04_misinputs_too_fast_and_random`:** Tests robustness against timing violations: injects premature conflicting `valid_in = 1` pulses at every busy cycle offset (`1..14`), conflicting `(0, 0)` vs. non-zero misinputs to protect internal `is_zero`, random too-fast bursts inside conversion windows, and `valid_in` stuck high for 60 consecutive cycles with changing `(x, y)`. Confirms active calculations and `is_zero` remain uncorrupted and requests are accepted only when `ready = 1`.
5. **`test_05_reset_mid_calculation`:** Launches `(0, 0)` and aborts mid-flight during `ST_ITER` (cycle 5) to confirm internal `is_zero` is cleared on reset, then repeats with `(7, -7)` aborted in `ST_SCALE` (cycle 12). Verifies `uo_out` and `valid_out` clear immediately, `ready` returns to `1` right away with no phantom pulses over 20 idle cycles, and subsequent `(0, 0)` and `(-6, 5)` conversions complete accurately.