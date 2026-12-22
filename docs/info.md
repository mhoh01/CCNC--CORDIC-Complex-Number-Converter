## How it works

This project implements an iterative, fixed-point **4-bit Cartesian-to-Polar converter** using the circular **CORDIC** algorithm in vectoring mode. Given a complex number `x + jy` as signed 4-bit two's-complement coordinates, it computes polar magnitude `r` and angle using only shifts, additions, and subtractions—no multipliers or full input lookup tables.

To fit comfortably inside a single `1×1` TinyTapeout tile (~61 flip-flops total), the design uses a **single-stage iterative architecture** that reuses one shared 15-bit signed barrel shifter and adder/subtractor stage across all rotation and gain-scaling steps.

### Pin Mapping

| Pin | Signal | Function |
| :--- | :--- | :--- |
| `ui_in[3:0]` | `x_in` | Real part, `int4` (`-8..+7`) |
| `ui_in[7:4]` | `y_in` | Imag. part, `int4` (`-8..+7`) |
| `uo_out[3:0]` | `r_out` | Radius, `uint4` (`0..11`, sat. `15`) |
| `uo_out[7:4]` | `angle_out` | Angle, `uint4` (`0..15`, `22.5°/LSB`) |
| `uio_in[0]` | `valid_in` | Start pulse (`1` cyc when `ready=1`) |
| `uio_out[1]` | `valid_out` | Done pulse (`1` cyc on completion) |
| `uio_out[2]` | `ready` | `1` when idle, `0` while busy |
| `uio_in[7:1]` | Unused | Ignored inputs |
| `uio_out[7:3],[0]` | Unused | Tied to `0` |

- **Direction & reset:** `uio_oe = 8'b0000_0110`. `rst_n` is synchronous, active-low: it returns the FSM to `ST_IDLE` (`ready = 1`) and clears `uo_out` and `valid_out`.
- **Angle scaling:** `angle = angle_out × 2π / 16` (`22.5°` per LSB); fixed to `0` at `(0, 0)`.

### Internal Arithmetic (Q9 Fixed-Point)

- **Data format:** Inputs are sign-extended to `signed [14:0]` and shifted left by 9 bits (`scale = 512`, Q9) before negation or rotation. Sign-extending first ensures `-8` negates safely to `+4096` without overflow.
- **Rotation angles (`i = 0..8`):** One full circle (`2π`) maps to `16` output counts, so `π = 8` (`4096` in Q9). Precomputed values for `round(atan(2^-i) / (2π) × 16 × 512)`:
  `1024, 605, 319, 162, 81, 41, 20, 10, 5`
- **Gain compensation:** After 9 rotations, `x` is scaled up by `A9 ≈ 1.64676` (`prod sqrt(1 + 2^-2i)` for `i = 0..8`). The inverse factor `K = 1/A9 ≈ 0.60725` is quantized to 8 fractional bits as `k_fixed = 155` (`0b10011011`):
  `155 / 256 ≈ 0.60547 = 2^-1 + 2^-4 + 2^-5 + 2^-7 + 2^-8`
  After rotation, `y` is cleared to `0` and reused as the accumulator for these 5 shifted copies of `x`.
- **Rounding & saturation:** Adds `256` (`0.5` in Q9) to both radius and `z`, then applies an arithmetic right-shift by 9 (`>>> 9`). `r_out` saturates to `[0, 15]`; `angle_out` takes the lower 4 bits (`mod 16`), except at `(0, 0)` where it is forced to `0`.

### Operation & Timing

```text
ST_IDLE (1 cyc) -> ST_ITER (9 cyc) -> ST_SCALE (5 cyc)
  ready = 1          ready = 0          ready = 0
  Total latency: 15 clock cycles (max 1 sample / 15 cyc)
```

1. **`ST_IDLE` (1 cycle, `ready = 1`):** When `valid_in = 1`, latches and scales `(x_in, y_in)` to Q9 and sets `is_zero <= (x_in == 0) && (y_in == 0)`. If `x < 0` (2nd/3rd quadrant), both `x` and `y` are negated and `z = 4096` (`π`), reducing the vector to `[-90°, +90°]`. Otherwise `z = 0`.
2. **`ST_ITER` (9 cycles, `step = 0..8`, `ready = 0`):** Rotates toward the positive x-axis (`y → 0`). If `y >= 0`, computes `x + (y >>> step)`, `y - (x >>> step)`, `z + alpha_step`; otherwise flips the signs. On `step = 8`, `y` is cleared to `0` for reuse.
3. **`ST_SCALE` (5 cycles, `step = 0..4`, `ready = 0`):** Accumulates `x >>> 1`, `4`, `5`, `7`, and `8` into `y`. On `step = 4`, rounds and saturates/masks outputs (forcing `angle_out = 0` when `is_zero = 1`), pulses `valid_out = 1` for 1 cycle, and returns to `ST_IDLE` (`ready = 1`).

- **Handshake:** `ready` is combinational (`state == ST_IDLE`, zero extra flip-flops). It goes high on the same clock edge as `valid_out`, so a new input can be submitted on the very next cycle.
- **Busy handling:** While `ready = 0` (14 cycles), premature `valid_in = 1` pulses and `ui_in` changes are ignored without corrupting the active calculation or `is_zero`.
- **Output hold:** Between completions, `uo_out` holds the previous result until the next conversion finishes or `rst_n` goes low.
- **Origin `(0, 0)`:** Instead of letting rotations accumulate to `4` (`90°`), `is_zero` forces `r_out = 0` and `angle_out = 0`, matching `math.atan2(0, 0)`.

### Example Inputs

| `(x, y)` | `ui_in` | `(r, angle)` | `uo_out` |
| :--- | :--- | :--- | :--- |
| `(0, 0)` | `0x00` | `(0, 0)` | `0x00` |
| `(3, 4)` | `0x43` | `(5, 2)` | `0x25` |
| `(-8, -8)` | `0x88` | `(11, 10)` | `0xAB` |

- `(0, 0)`: Origin—`angle_out` forced to `0` internally.
- `(3, 4)`: `sqrt(3² + 4²) = 5`, `atan2(4, 3) ≈ 53.1° → 2 × 22.5° = 45°`.
- `(-8, -8)`: Largest magnitude—`sqrt(128) ≈ 11.31 → 11`, `225° = 10 × 22.5°`.

## How to test

The design is verified with a **cocotb** testbench using a black-box comparison against a 64-bit floating-point Python gold-standard model:

```python
r_gold = round(math.hypot(x, y))
angle_rad = math.atan2(y, x)
angle_gold = round((angle_rad / (2 * math.pi)) * 16) & 0xF
```

Angle error uses circular wrap-around distance modulo 16 (e.g., distance between `15` and `1` is `2`). Because `(0, 0)` returns `angle_out = 0`, **all 256 radii and all 256 angles** are asserted with no exceptions. Every test checks `uio_oe == 8'b0000_0110`, verifies `ready` (`uio_out[2]`) and single-cycle `valid_out` (`uio_out[1]`) every cycle, confirms unused `uio_out` bits remain `0`, drives noise or bit patterns on `uio_in[7:1]`, and enforces **`0 LSB` maximum error**.

### Test Coverage

1. **Reset & idle** (`test_01_reset_and_idle_behavior`): Confirms synchronous active-low reset clears `uo_out` and `valid_out`, sets `ready = 1`, and configures `uio_oe`. Drives 60 idle cycles (`valid_in = 0`) with random `(x, y)` garbage (incl. `(0, 0)`) and verifies zero spurious `valid_out` pulses.
2. **Exhaustive all 256** (`test_02_algorithm_exhaustive_all_256`): Runs every signed `int4` `(x, y)` pair in `[-8, 7] × [-8, 7]` in shuffled order. Checks all 256 radii, all 256 angles (incl. `(0, 0) → (0, 0)`), and `ready`/`valid_out` timing every cycle.
3. **Sequential streams** (`test_03_sequential_multi_value_streams`): Tests continuous multi-value operation without resetting: a max-rate stream (1 input / 15 cycles) with extreme quadrant jumps, `(0, 0)`, and random bursts; variable extra idle gaps (`0, 1, 2, 5, 15, 23` cycles); and a random mix of valid (~65%) and skipped slots.
4. **Misinputs & timing** (`test_04_misinputs_too_fast_and_random`): Injects premature `valid_in = 1` pulses at every busy offset (`1..14`), conflicting `(0, 0)` vs. non-zero misinputs to protect `is_zero`, random too-fast bursts, and `valid_in` stuck high for 60 consecutive cycles. Confirms active calculations remain uncorrupted and inputs are accepted only when `ready = 1`.
5. **Mid-calculation reset** (`test_05_reset_mid_calculation`): Launches `(0, 0)` and aborts in `ST_ITER` (cycle 5), then `(7, -7)` aborted in `ST_SCALE` (cycle 12). Verifies immediate clear, `ready = 1`, zero phantom pulses over 20 idle cycles, and accurate recovery on `(0, 0)` and `(-6, 5)`.
6. **Hardcoded corners** (`test_06_hardcoded_corners_and_sign_extension`): Checks 36 hand-verified `(r, angle)` vectors independently of the golden model—origin, all 4 axes, `(-8, -8)` sign extension, Pythagorean triples, `15 ↔ 0` wrap-around, and tight rounding points like `(5, ±1)` and `(6, ±1)`.
7. **Symmetry invariants** (`test_07_quadrant_and_axis_symmetry`): Verifies algebraic properties purely across all 256 DUT outputs—range (`0 ≤ r ≤ 11`, `r = 0` iff `(0, 0)`), 4-quadrant reflections and `x ↔ y` swap on `[-7..7]`, asymmetric `-8` `+90°` rotation and reflections, and exact cardinal axes.
8. **Output hold & glitch-free** (`test_08_output_hold_and_no_glitch`): Confirms `uo_out` holds its previous byte across 25 idle garbage cycles and all 14 busy cycles of the next conversion, changing strictly on the `valid_out = 1` completion edge.
9. **Closed-loop handshake** (`test_09_closed_loop_ready_valid_handshake`): Acts as a reactive `valid/ready` master without hardcoded latency waits, relaunching immediately after `valid_out = 1` on repeated corners (`(-8, -8)`, `(0, 0)`, `(7, -8)`, `(5, -1)`) and 80 random samples, while poisoning edge 14 every 3rd sample.
10. **Pulse widths & unused pins** (`test_10_valid_in_pulse_widths_and_unused_pins`): Sweeps continuous `valid_in = 1` durations (`1, 2, 3, 7, 14, 15, 16, 29, 30, 31` cycles) around off-by-one latency boundaries and tests static/alternating patterns (`0x00, 0x7F, 0x55, 0x2A`) on `uio_in[7:1]`.
11. **Reset edge cases** (`test_11_reset_edge_cases`): Tests 1-cycle resets in `ST_IDLE` (clearing held `0xAB`), `ST_ITER` (`step = 0, 4, 8`), and `ST_SCALE` (`step = 0, 3, 4` completion edge) with `valid_in = 1` active, a 20-cycle reset with `valid_in = 1`, immediate post-reset launch, and back-to-back reset/launch torture.
12. **2000-cycle soak** (`test_12_long_soak_randomized_protocol`): Deterministic soak across 4 `valid_in` traffic regimes (burst, sparse, toggle, stuck-high) with corner-weighted inputs and random 1–3-cycle resets. Checks pins, single-cycle `valid_out` width, `ready` timing, `uo_out` hold stability, and `0 LSB` golden accuracy every cycle.