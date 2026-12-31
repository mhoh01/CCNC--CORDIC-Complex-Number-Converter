![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)
## How it works

Iterative, fixed-point **4-bit Cartesian-to-Polar converter** (`ccnc_4bit`) using circular **CORDIC** in vectoring mode. Converts signed 4-bit two's-complement coordinates `x + jy` into polar magnitude `r` and angle using only shifts, adds, and subtracts—no multipliers or full input LUTs.

### Pin Mapping

| Wrapper Pin | `ccnc_4bit` Port | Function |
| :--- | :--- | :--- |
| `ui_in[3:0]` | `x_i[3:0]` | Real part, `int4` (`-8..+7`) |
| `ui_in[7:4]` | `y_i[3:0]` | Imag. part, `int4` (`-8..+7`) |
| `uo_out[3:0]` | `r_o[3:0]` | Radius, `uint4` (`0..11`, sat. `15`) |
| `uo_out[7:4]` | `angle_o[3:0]` | Angle, `uint4` (`0..15`, `22.5°/LSB`) |
| `uio_in[0]` | `valid_i` | Start pulse (`1` cyc when `ready_o = 1`) |
| `uio_out[1]` | `valid_o` | Done pulse (`1` cyc on completion) |
| `uio_out[2]` | `ready_o` | Registered `1` when idle, `0` while busy |
| `uio_in[7:1]` | — | Ignored inputs |
| `uio_out[7:3],[0]` | — | Tied to `0` |

- **Direction & reset:** `uio_oe = 8'b0000_0110`. `rst_ni` (`rst_n`) is synchronous, active-low: returns FSM to `Ready` (`ready_o = 1`) and clears `x_q, y_q, z_q, r_o, angle_o, valid_o`.
- **Scaling:** `angle = angle_o × 2π / 16` (`22.5°/LSB`); forced to `0` at `(0, 0)`.

### Internal Arithmetic (Q9 Fixed-Point)

- **Format:** Inputs are sign-extended to `signed [14:0]` and shifted left by 9 (`scale = 512`, Q9) before negation, so `-8` negates cleanly to `+4096`.
- **Rotation angles (`Cordic_0..8`):** `round(atan(2^-i) / (2π) × 16 × 512)` with `π = 8` (`4096` in Q9):
  `1024, 605, 319, 162, 81, 41, 20, 10, 5` (last step folds rounding; see below).
- **Gain compensation:** 9 iterations scale `x` by `A9 ≈ 1.64676`. `K = 1/A9 ≈ 0.60725` is approximated by `155 / 256 ≈ 0.60547` (`0b10011011 = 2^-1 + 2^-4 + 2^-5 + 2^-7 + 2^-8`), accumulated in `y_q` using right-shifts `1, 4, 5, 7, 8`.
- **Folded rounding & zero check:** `Cordic_8` pre-loads `y_d = 15'sd256` (`+0.5` in Q9) and folds `+256` into `a` (`-251` when `y_q < 0`, `261` otherwise, yielding `±5 + 256`). No `is_zero` FF is used—`Scale_4` forces `angle_d = 0` when `x_q == 0` (which occurs strictly at `(0, 0)`).
- **Saturation & wrap (`Scale_4`):** `r_d` clamps `y_d > 7680` to `15`, `< 0` to `0`, else `y_d[12:9]`. `angle_d` takes `z_q[12:9]` (`mod 16`) when `x_q != 0`.

### Operation & Timing

```text
Ready (valid_i=1) -> Cordic_0..8 (9 cyc) -> Scale_0..4 (5 cyc) -> Ready (valid_o=1)
   ready_o = 1            ready_o = 0            ready_o = 0        ready_o = 1
End-to-end latency: 15 cyc (1 capture + 14 compute) | Throughput: 1 sample / 15 cyc
```

1. **`Ready` (`state = 9`, `ready_o = 1`):** On `valid_i = 1`, latches Q9 `(x_i, y_i)` and clears `ready_o`. If `x_i < 0`, negates both and sets `z_d = 4096` (`π`) to fold into `[-90°, +90°]`; else `z_d = 0`.
2. **`Cordic_0..8` (`state = 0..8`, `ready_o = 0`):** Shift index equals `state_q` directly (`>>> state_q`), needing no step counter. If `y_q >= 0`, computes `x + (y >>> state_q)`, `y - (x >>> state_q)`, `z + a`; else flips signs. `Cordic_8` initializes `y_d = 256` and folds `+256` into `a`.
3. **`Scale_0..4` (`state = 10..14`, `ready_o = 0`):** Accumulates `x_q >>> scale_factor` (`1, 4, 5, 7, 8`) into `y_q`. `Scale_4` clamps/rounds `r_d`, masks `angle_d` (`0` if `x_q == 0`), registers `valid_o = 1` and `ready_o = 1` for 1 cycle, and returns to `Ready`.

- **Handshake & hold:** `ready_o` and `valid_o` are registered (`ready_q`, `valid_q`). While `ready_o = 0` (14 cycles), `valid_i` and inputs are ignored. Outputs hold until the next `Scale_4` completion or reset. Illegal state `15` defaults to `Ready` (`ready_q = 0` for that recovery cycle, then `1`).

### Example Inputs

| `(x, y)` | `ui_in` | `(r, angle)` | `uo_out` |
| :--- | :--- | :--- | :--- |
| `(0, 0)` | `0x00` | `(0, 0)` | `0x00` |
| `(3, 4)` | `0x43` | `(5, 2)` | `0x25` |
| `(-8, -8)` | `0x88` | `(11, 10)` | `0xAB` |

## How to test

Verified with **cocotb** against a 64-bit Python golden model (`r_gold = round(math.hypot(x, y))`, `angle_gold = round(math.atan2(y, x) / (2π) * 16) & 0xF`, circular mod-16 error). Every test enforces **`0 LSB` max error** across all 256 pairs (including `(0, 0) → (0, 0)`), `uio_oe == 8'b0000_0110`, unused `uio_out == 0`, exact `ready_o`/1-cycle `valid_o` timing, and `uio_in[7:1]` noise tolerance.

- **01 Reset & idle:** Synchronous reset state + 60 idle cycles with garbage inputs, zero spurious pulses.
- **02 Exhaustive 256:** All `[-8, 7] × [-8, 7]` pairs shuffled; `0` error on every `(r, angle)`.
- **03 Sequential streams:** Back-to-back max-rate (1/15 cyc), variable idle gaps (`0..23`), random skipped slots.
- **04 Misinputs & timing:** Premature `valid_i` at busy offsets `1..14`, `(0, 0)` vs. non-zero corruption checks protecting `x_q == 0`, stuck-high `valid_i` (60 cyc).
- **05 Mid-calc reset:** Aborts in `Cordic` (cyc 5) and `Scale` (cyc 12), verifies clear, no phantom pulses, clean recovery.
- **06 Hardcoded corners:** 36 hand-checked vectors (axes, `(-8, -8)`, Pythagorean triples, `15 ↔ 0` wrap, `(5, ±1)`, `(6, ±1)`).
- **07 Symmetry invariants:** Range (`0 ≤ r ≤ 11`, `r = 0` iff `(0, 0)`), reflections, `x ↔ y` swap, `-8` rotation, cardinal axes.
- **08 Output hold:** Confirms `uo_out` stays constant across 25 idle + 14 busy cycles, updating only on `valid_o = 1`.
- **09 Closed-loop handshake:** Reactive `valid/ready` master on repeated corners + 80 random samples with edge-14 poisoning.
- **10 Pulse widths & unused pins:** `valid_i` widths `1..31` cycles; `uio_in[7:1]` patterns `0x00, 0x7F, 0x55, 0x2A`.
- **11 Reset edge cases:** 1-cycle resets in `Ready`, `Cordic_0/4/8`, `Scale_0/3/4` with `valid_i = 1`, 20-cycle reset, immediate launch.
- **12 2000-cycle soak:** Burst, sparse, toggle, and stuck-high traffic with corner weighting and random 1–3-cycle resets.

*(Exact `ccnc_4bit` RTL behavior cross-checked in Python across all 256 pairs: 0 mismatches, `x_q == 0` strictly at `(0, 0)`, max `r_o = 11`, internal ranges `x_q ∈ [0, 9540]`, `y_q ∈ [-4096, 6031]`, `z_q ∈ [-2110, 6235]`.)*

## Synthesis & Post-Layout Results

Physical implementation, STA, and power metrics (45-pin wrapped design, `design__io = 45`), synthesized with **`"SYNTH_STRATEGY": "AREA 1"`**.

### Area, Cells & Routing

| Metric | Value |
| :--- | :--- |
| Die size / area | `202.08 × 154.98 µm` (`31,318.4 µm²`) |
| Core area | `28,941.5 µm²` |
| Stdcell area / utilization | `14,357.3 µm²` (`49.61%`) |
| Total instances | `2,903` (`1,161` stdcells + `1,742` fill cells) |
| Stdcell breakdown | `888` comb., `57` seq., `153` timing-repair buf. (`61` hold, `0` setup), `37` inv., `17` clk buf., `7` clk inv., `2` buf. |
| Nets / wirelength / vias | `1,175` nets (`1,173` routed, `2` special), `31,680 µm` (max `350.44 µm`), `7,204` single-cut vias |

### Timing & Power

| Corner | `fmax` | Throughput (`fmax / 15`) | Setup WS | Hold WS | Skew (Setup / Hold) | Setup / Hold Vio |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `nom_slow_1p08V_125C` | `115.38 MHz` | `7.69 MS/s` | `7.33 ns` | `0.64 ns` | `0.279 / -0.354 ns` | `0 / 0` |
| `nom_typ_1p20V_25C` | `178.43 MHz` | `11.90 MS/s` | `10.40 ns` | `0.30 ns` | `0.272 / -0.321 ns` | `0 / 0` |
| `nom_fast_1p32V_m40C` | `265.09 MHz` | `17.67 MS/s` | `11.25 ns` | `0.11 ns` | `0.269 / -0.302 ns` | `0 / 0` |

- **Power:** `1.681 mW` total — `0.904 mW` internal (`53.8%`), `0.775 mW` switching (`46.1%`), `0.983 µW` leakage (`0.06%`).
