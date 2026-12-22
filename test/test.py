# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

"""
Cocotb Verification Suite for `tt_um_ccnc` (4-Bit Cartesian-to-Polar Converter)
===============================================================================

1. HARDWARE SPECIFICATION
-------------------------
Module under test:
  tt_um_ccnc wrapping the iterative `ccnc_4bit` module.

Pin mapping:
  - clk          : System clock (simulated at 10 us period / 100 kHz).
  - rst_n        : Synchronous, active-low reset. When low on a rising edge,
                   internal state returns to IDLE (ready = 1), valid_out = 0,
                   and uo_out clears to 0.
  - ena          : Always 1 when powered.
  - ui_in[3:0]   : x_in  — signed 4-bit two's complement (int4: -8 .. +7).
  - ui_in[7:4]   : y_in  — signed 4-bit two's complement (int4: -8 .. +7).
  - uo_out[3:0]  : r_out — unsigned 4-bit radius (uint4: 0 .. 11, max 15).
  - uo_out[7:4]  : angle_out — unsigned 4-bit angle (uint4: 0 .. 15, where 2*pi = 16).
  - uio_in[0]    : valid_in  (input,  uio_oe[0] = 0).
  - uio_out[1]   : valid_out (output, uio_oe[1] = 1).
  - uio_out[2]   : ready     (output, uio_oe[2] = 1).
  - uio_in[7:1]  : Unused inputs (driven with random noise/patterns during tests).
  - uio_out[7:3],
    uio_out[0]   : Unused outputs (must always remain 0).
  - uio_oe       : Constant 8'b0000_0110 (uio[2] and uio[1] configured as outputs).

Timing & handshake protocol (iterative FSM):
  - Conversion latency : LATENCY = 15 clock cycles total
                         (1 cycle load/quadrant reduction + 9 rotation iterations
                          + 5 gain-scaling cycles).
  - Minimum interval   : 1 new input every 15 clock cycles.
  - Ready behavior     : `ready` is combinational (state == ST_IDLE):
                         1 immediately after reset, 0 during the 14 busy edges,
                         and 1 again on the same completion edge where `valid_out`
                         pulses high (so a new input can be sent on the next edge).
  - Acceptance rule    : `valid_in == 1` is sampled ONLY when `ready == 1` (IDLE).
  - Busy behavior      : While a conversion is running (ready == 0, 14 busy edges),
                         any `valid_in == 1` pulse and any changes on ui_in MUST
                         be ignored without corrupting the active calculation.
  - Output behavior    : `valid_out` pulses high for exactly 1 clock cycle when
                         the conversion completes (edge 14, i.e. 15th rising edge).
                         Between completions, uo_out holds its previous value.

Mathematical golden standard & acceptance criteria:
  - Radius : r_gold = round(sqrt(x^2 + y^2)), range [0, 11] for int4 inputs.
  - Angle  : angle_gold = round(atan2(y, x) / (2*pi) * 16) mod 16, range [0, 15].
  - Origin : For (x, y) = (0, 0), hardware internally detects the origin and
             forces r_out = 0 and angle_out = 0 (matching math.atan2(0, 0)).
             All 256 radii and all 256 angles are checked with no exception.
  - Error  : Tested strictly against the 64-bit floating-point golden standard
             with circular wrap-around distance for angle (e.g., dist(15, 1) = 2).
             Maximum permitted error: MAX_ALLOWED_GOLDEN_ERR = 0 LSB.

2. TEST OVERVIEW
----------------
  - test_01_reset_and_idle_behavior:
      Reset clears uo_out/valid_out, sets ready=1 and uio_oe; staying invalid
      with random garbage inputs (incl. (0,0)) keeps ready=1 and valid_out=0.
  - test_02_algorithm_exhaustive_all_256:
      Algorithm accuracy test over every single int4 (x, y) pair (256 total,
      shuffled), checking radius (256/256), angle (256/256 incl. origin fix),
      and ready/valid_out timing on every cycle.
  - test_03_sequential_multi_value_streams:
      Multi-value sequencing without resets: (a) max-rate stream every 15 cycles
      including extreme quadrant jumps and (0,0), (b) variable idle gaps, and
      (c) random mix of valid/invalid slots — checking ready/valid_out.
  - test_04_misinputs_too_fast_and_random:
      Misinput robustness without resets: (a) premature valid_in=1 at every
      busy offset 1..14, (b) origin/non-zero conflicting misinputs to confirm
      internal is_zero cannot be corrupted, (c) random too-fast bursts, and
      (d) valid_in held high continuously for 60 cycles with changing (x, y).
  - test_05_reset_mid_calculation:
      Synchronous reset asserted mid-flight during ST_ITER (launching (0,0) to
      confirm is_zero does not leak) and ST_SCALE, verifying immediate clear,
      ready=1, zero phantom pulses, and clean recovery on (0,0) and (-6,5).
  - test_06_hardcoded_corners_and_sign_extension:
      Independent hardcoded expected (r, angle) checks (no golden function) for
      origin, cardinal axes, (-8,-8) sign-extension, Pythagorean triples,
      15<->0 wrap-around, and tight rounding boundaries like (5, +-1)/(6, +-1).
  - test_07_quadrant_and_axis_symmetry:
      Collects all 256 DUT outputs and verifies mathematical symmetries directly
      on the hardware: quadrant reflections, x<->y swap, asymmetric -8 +90 deg
      rotation ((-8, y) vs (-y, -8)), axis angles, and range/zero invariants.
  - test_08_output_hold_and_no_glitch:
      Confirms uo_out strictly holds its previous result across idle garbage
      cycles, unused uio_in toggles, AND all 14 busy cycles of the next sample,
      updating strictly on the completion edge when valid_out=1.
  - test_09_closed_loop_ready_valid_handshake:
      Acts as a reactive valid/ready master (no hardcoded latency assumption):
      launches immediately whenever ready==1, repeats identical edge-case pairs,
      and tries to poison edge 14 (just before ready rises) to verify rejection.
  - test_10_valid_in_pulse_widths_and_unused_pins:
      Sweeps valid_in high durations around off-by-one boundaries (1, 2, 3, 7,
      14, 15, 16, 29, 30, 31 cycles) with changing data, plus extreme static and
      alternating patterns on unused uio_in[7:1] (0x00, 0x7F, 0x55, 0x2A).
  - test_11_reset_edge_cases:
      1-cycle resets in ST_IDLE (clearing held 0xAB), ST_ITER (step 0/4/8), and
      ST_SCALE (step 0/3/4 exact completion edge) with valid_in=1 active during
      reset; long 20-cycle reset with valid_in=1; immediate launch on the first
      active cycle after reset release; and back-to-back abort/relaunch resets.
  - test_12_long_soak_randomized_protocol:
      2000-cycle deterministic soak mixing burst, sparse, toggle, and stuck-high
      valid_in regimes with corner-weighted inputs and random 1..3-cycle resets,
      checking all pin, hold, pulse-width, ready/valid_out, and golden invariants.
"""

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

# =============================================================================
# Specification Constants
# =============================================================================
LATENCY = 15                          # Total cycles from accepted valid_in to valid_out pulse
EXPECTED_UIO_OE = 0b0000_0110         # uio[2]=ready (out), uio[1]=valid_out (out); rest=in
EXPECTED_UIO_OUT_RESET = 0b0000_0100  # ready=1, valid_out=0, unused=0 after reset
UNUSED_UIO_OUT_MASK = 0b1111_1001     # uio_out[7:3] and uio_out[0] must remain 0
MAX_ALLOWED_GOLDEN_ERR = 0            # Maximum allowed error vs floating-point golden (in LSB)


# =============================================================================
# Gold Standard Reference Model
# =============================================================================
def golden_cartesian_to_polar(x_in: int, y_in: int) -> tuple[int, int]:
    """
    64-bit floating-point gold standard:
      int4 (x, y) in [-8, 7] -> (uint4 radius in [0, 11], uint4 angle in [0, 15]).
      For (0, 0), math.atan2(0.0, 0.0) returns 0.0 -> (0, 0).
    """
    r_uint4 = int(round(math.hypot(float(x_in), float(y_in))))
    angle_rad = math.atan2(float(y_in), float(x_in))
    angle_uint4 = int(round((angle_rad / (2.0 * math.pi)) * 16.0)) & 0xF
    return r_uint4, angle_uint4


def circular_angle_diff(a: int, b: int) -> int:
    """Shortest modular distance between two uint4 angles (mod 16)."""
    diff = abs(a - b) & 0xF
    return min(diff, 16 - diff)


# =============================================================================
# Pin Packing & Stream Construction Helpers
# =============================================================================
def pack_ui_in(x: int, y: int) -> int:
    """Pack signed int4 values into ui_in: ui_in[3:0] = x, ui_in[7:4] = y."""
    return ((y & 0xF) << 4) | (x & 0xF)


def pack_uio_in(
    valid_in: bool,
    rng: random.Random,
    unused_bits: int | None = None,
) -> int:
    """Place valid_in on uio_in[0] and drive noise (or explicit pattern) on uio_in[7:1]."""
    noise = rng.randint(0, 0x7F) if unused_bits is None else (unused_bits & 0x7F)
    return (noise << 1) | int(valid_in)


def make_spaced_stream(
    samples: list[tuple[bool, int, int]],
    period: int,
    rng: random.Random,
) -> list[tuple[bool, int, int]]:
    """
    Emit one (valid_in, x, y) entry every `period` cycles and fill the remaining
    `period - 1` cycles with invalid garbage (valid_in=0, random x/y).
    """
    stream = []
    for v_in, x_in, y_in in samples:
        stream.append((v_in, x_in, y_in))
        for _ in range(period - 1):
            stream.append((False, rng.randint(-8, 7), rng.randint(-8, 7)))
    return stream


def check_interface_pins(dut, label: str, cycle: int) -> tuple[int, int, int, int]:
    """Check uio_oe and unused uio_out bits; return (r_out, angle_out, valid_out, ready)."""
    uio_oe = int(dut.uio_oe.value)
    uio_out = int(dut.uio_out.value)
    uo_out = int(dut.uo_out.value)

    assert uio_oe == EXPECTED_UIO_OE, (
        f"[{label}] cycle {cycle}: uio_oe={uio_oe:#010b}, expected {EXPECTED_UIO_OE:#010b}"
    )
    assert (uio_out & UNUSED_UIO_OUT_MASK) == 0, (
        f"[{label}] cycle {cycle}: unused uio_out bits non-zero: {uio_out:#010b}"
    )

    r_out = uo_out & 0xF
    angle_out = (uo_out >> 4) & 0xF
    valid_out = (uio_out >> 1) & 0x1
    ready = (uio_out >> 2) & 0x1
    return r_out, angle_out, valid_out, ready


async def start_clock_and_reset(dut):
    """Start the 100 kHz test clock, apply synchronous active-low reset, and check reset state."""
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)

    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await ReadOnly()

    assert int(dut.uio_oe.value) == EXPECTED_UIO_OE, (
        f"Unexpected uio_oe after reset: {int(dut.uio_oe.value):#010b}"
    )
    assert int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET, (
        f"Expected uio_out={EXPECTED_UIO_OUT_RESET:#010b} (ready=1, valid_out=0) after reset, "
        f"got {int(dut.uio_out.value):#010b}"
    )
    assert int(dut.uo_out.value) == 0, (
        f"Expected uo_out=0 after reset, got {int(dut.uo_out.value):#04x}"
    )


async def run_and_check_stream(
    dut,
    stream: list[tuple[bool, int, int]],
    label: str,
    rng: random.Random,
    max_allowed_err: int = MAX_ALLOWED_GOLDEN_ERR,
) -> dict:
    """
    Drive one (valid_in, x, y) entry per clock cycle and verify strictly against
    the timing specification and the floating-point gold standard:
      1. Drives inputs on FallingEdge and samples on RisingEdge + ReadOnly.
      2. Checks pin directions and unused output bits on every cycle.
      3. Tracks IDLE/BUSY timing (ready=0 while busy, ready=1 on IDLE & valid_out)
         and ensures valid_out is strictly a single-cycle pulse.
      4. Compares ALL completed (r_out, angle_out) pairs — including (0, 0) -> (0, 0) —
         against golden_cartesian_to_polar.
    """
    flush = [(False, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(LATENCY)]
    full_stream = list(stream) + flush

    busy_remaining = 0  # 0 = module is IDLE (ready == 1) and accepts valid_in=1
    in_flight = None
    prev_valid_out = 0

    valid_checked = 0
    invalid_checked = 0
    ignored_busy = 0

    exact_r_matches = 0
    exact_a_matches = 0
    sum_r_err = 0
    sum_a_err = 0
    max_r_err = 0
    max_a_err = 0
    worst_r = None
    worst_a = None

    for cycle, (v_in, x_in, y_in) in enumerate(full_stream):
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(x_in, y_in)
        dut.uio_in.value = pack_uio_in(v_in, rng)

        await RisingEdge(dut.clk)
        await ReadOnly()

        exp_valid = False
        exp_x = 0
        exp_y = 0
        if busy_remaining == 0:
            if v_in:
                in_flight = (x_in, y_in)
                busy_remaining = LATENCY - 1
        else:
            if v_in:
                ignored_busy += 1
            busy_remaining -= 1
            if busy_remaining == 0:
                exp_valid = True
                exp_x, exp_y = in_flight
                in_flight = None

        exp_ready = int(busy_remaining == 0)

        r_out, angle_out, valid_out, ready = check_interface_pins(dut, label, cycle)

        assert not (prev_valid_out and valid_out), (
            f"[{label}] cycle {cycle}: valid_out stayed high for >1 consecutive cycle"
        )
        prev_valid_out = valid_out

        assert valid_out == int(exp_valid), (
            f"[{label}] cycle {cycle}: valid_out={valid_out}, expected {int(exp_valid)} "
            f"(in-flight={in_flight}, completed=({exp_x}, {exp_y}))"
        )
        assert ready == exp_ready, (
            f"[{label}] cycle {cycle}: ready={ready}, expected {exp_ready} "
            f"(busy_remaining={busy_remaining}, in-flight={in_flight})"
        )

        if not exp_valid:
            invalid_checked += 1
            continue

        valid_checked += 1

        # Verify both radius and angle (including (0, 0) -> (0, 0)) vs gold standard
        gold_r, gold_a = golden_cartesian_to_polar(exp_x, exp_y)

        r_err = abs(gold_r - r_out)
        sum_r_err += r_err
        if r_err == 0:
            exact_r_matches += 1
        if r_err > max_r_err:
            max_r_err = r_err
            worst_r = (exp_x, exp_y, gold_r, r_out)
        assert r_err <= max_allowed_err, (
            f"[{label}] cycle {cycle}: radius error {r_err} > {max_allowed_err} LSB "
            f"for (x={exp_x}, y={exp_y}): got={r_out}, gold={gold_r}"
        )

        a_err = circular_angle_diff(gold_a, angle_out)
        sum_a_err += a_err
        if a_err == 0:
            exact_a_matches += 1
        if a_err > max_a_err:
            max_a_err = a_err
            worst_a = (exp_x, exp_y, gold_a, angle_out)
        assert a_err <= max_allowed_err, (
            f"[{label}] cycle {cycle}: angle error {a_err} > {max_allowed_err} LSB "
            f"for (x={exp_x}, y={exp_y}): got={angle_out}, gold={gold_a}"
        )

    r_pct = (exact_r_matches / valid_checked * 100) if valid_checked else 0.0
    r_mean = (sum_r_err / valid_checked) if valid_checked else 0.0
    a_pct = (exact_a_matches / valid_checked * 100) if valid_checked else 0.0
    a_mean = (sum_a_err / valid_checked) if valid_checked else 0.0

    dut._log.info(
        f"[{label}] PASSED | valid={valid_checked}, idle_cycles={invalid_checked}, "
        f"ignored_busy={ignored_busy} | "
        f"r exact={exact_r_matches}/{valid_checked} ({r_pct:.1f}%), "
        f"mean={r_mean:.4f} LSB, max={max_r_err} LSB, worst={worst_r} | "
        f"angle exact={exact_a_matches}/{valid_checked} ({a_pct:.1f}%), "
        f"mean={a_mean:.4f} LSB, max={max_a_err} LSB, worst={worst_a}"
    )

    return {
        "valid_checked": valid_checked,
        "ignored_busy": ignored_busy,
        "max_r_err": max_r_err,
        "max_a_err": max_a_err,
    }


async def convert_one_with_checks(
    dut,
    x: int,
    y: int,
    rng: random.Random,
    label: str,
    prev_uo_out: int | None = None,
    unused_pattern: int | None = None,
    poison_edge_14: bool = False,
) -> tuple[int, int, int]:
    """
    Perform a single closed-loop conversion (no hardcoded wait before checking
    valid_out): launches when ready==1, optionally verifies uo_out holds
    `prev_uo_out` across all busy cycles, optionally drives a conflicting
    valid_in=1 on edge 14 (before ready rises), and returns (r_out, angle_out, cycles).
    """
    await FallingEdge(dut.clk)
    dut.ui_in.value = pack_ui_in(x, y)
    dut.uio_in.value = pack_uio_in(True, rng, unused_pattern)

    await RisingEdge(dut.clk)
    await ReadOnly()

    r_out, angle_out, valid_out, ready = check_interface_pins(dut, label, 0)
    assert valid_out == 0 and ready == 0, (
        f"[{label}] (x={x}, y={y}): expected busy immediately after launch, "
        f"got valid_out={valid_out}, ready={ready}"
    )
    if prev_uo_out is not None:
        assert int(dut.uo_out.value) == prev_uo_out, (
            f"[{label}] cycle 0: uo_out glitched from {prev_uo_out:#04x} to "
            f"{int(dut.uo_out.value):#04x} on launch"
        )

    for cycle in range(1, LATENCY + 5):
        is_edge_14 = poison_edge_14 and (cycle == LATENCY - 1)
        await FallingEdge(dut.clk)
        if is_edge_14:
            # Opposite corner with valid_in=1 right before valid_out/ready rises
            dut.ui_in.value = pack_ui_in(-8 if x >= 0 else 7, -8 if y >= 0 else 7)
            dut.uio_in.value = pack_uio_in(True, rng, unused_pattern)
        else:
            dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
            dut.uio_in.value = pack_uio_in(False, rng, unused_pattern)

        await RisingEdge(dut.clk)
        await ReadOnly()

        r_out, angle_out, valid_out, ready = check_interface_pins(dut, label, cycle)
        if valid_out == 1:
            assert ready == 1, (
                f"[{label}] (x={x}, y={y}): ready must be 1 on valid_out edge (cycle {cycle})"
            )
            return r_out, angle_out, cycle + 1

        assert ready == 0, (
            f"[{label}] (x={x}, y={y}): ready went high prematurely on busy cycle {cycle}"
        )
        if prev_uo_out is not None:
            assert int(dut.uo_out.value) == prev_uo_out, (
                f"[{label}] busy cycle {cycle}: uo_out glitched from {prev_uo_out:#04x} to "
                f"{int(dut.uo_out.value):#04x}"
            )

    raise AssertionError(f"[{label}] timeout waiting for valid_out on (x={x}, y={y})")


# =============================================================================
# Test Cases
# =============================================================================
@cocotb.test()
async def test_01_reset_and_idle_behavior(dut):
    """
    What this tests:
      - Synchronous active-low reset clears uo_out/valid_out, sets ready=1
        and uio_oe = 8'b0000_0110.
      - Holding valid_in=0 for 60 cycles while driving random (x, y) garbage (incl.
        (0,0)) keeps ready=1 and never asserts valid_out.
    """
    rng = random.Random(101)
    await start_clock_and_reset(dut)

    for cycle in range(60):
        x_val, y_val = (0, 0) if cycle == 10 else (rng.randint(-8, 7), rng.randint(-8, 7))
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(x_val, y_val)
        dut.uio_in.value = pack_uio_in(False, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()

        _, _, valid_out, ready = check_interface_pins(dut, "idle_only", cycle)
        assert valid_out == 0, f"Spurious valid_out=1 during idle-only cycle {cycle}"
        assert ready == 1, f"Expected ready=1 during idle-only cycle {cycle}, got {ready}"

    dut._log.info(
        "[idle_only] PASSED | 60 garbage idle cycles kept ready=1 with 0 spurious outputs"
    )


@cocotb.test()
async def test_02_algorithm_exhaustive_all_256(dut):
    """
    What this tests (algorithm accuracy & origin fix):
      - Converts every single signed int4 (x, y) combination in [-8..7] x [-8..7]
        (all 256 possible inputs, in shuffled order).
      - Asserts exact match (0 LSB error) against the floating-point gold standard
        for ALL 256 radii and ALL 256 angles — including (0, 0) -> (0, 0).
      - Verifies ready/valid_out timing on every cycle.
    """
    rng = random.Random(202)
    await start_clock_and_reset(dut)

    all_pairs = [(True, x, y) for x in range(-8, 8) for y in range(-8, 8)]
    rng.shuffle(all_pairs)

    stream = make_spaced_stream(all_pairs, LATENCY, rng)
    stats = await run_and_check_stream(dut, stream, "exhaustive_all_256", rng)

    assert stats["valid_checked"] == 256
    assert stats["ignored_busy"] == 0


@cocotb.test()
async def test_03_sequential_multi_value_streams(dut):
    """
    What this tests (multiple values processed back-to-back & with varied timing):
      Runs three sequential phases continuously without resetting between them:
        (a) Max-rate stream: one new input every 15 cycles (zero idle headroom)
            stepping through extreme quadrant-to-quadrant jumps, (0, 0), and random values.
        (b) Variable idle gaps: random extra idle delays (0, 1, 2, 5, 15, 23 cycles)
            carrying garbage values between consecutive valid inputs.
        (c) Mixed valid/invalid slots: ~65% valid and ~35% skipped slots — checking
            ready and valid_out on every cycle.
    """
    rng = random.Random(303)
    await start_clock_and_reset(dut)

    extreme_jumps = [
        (True, -8, -8),
        (True, 7, 7),
        (True, -8, 7),
        (True, 7, -8),
        (True, -8, 0),
        (True, 0, -8),
        (True, 7, 0),
        (True, 0, 7),
        (True, 0, 0),
        (True, -1, -1),
        (True, 0, 0),
        (True, 1, 0),
        (True, -1, 0),
    ]
    random_burst = [(True, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(48)]
    stream = make_spaced_stream(extreme_jumps + random_burst, LATENCY, rng)
    expected_valid = len(extreme_jumps) + len(random_burst)

    gap_choices = (0, 1, 2, 5, 15, 23)
    for _ in range(40):
        extra_gap = rng.choice(gap_choices)
        for _ in range(extra_gap):
            stream.append((False, rng.randint(-8, 7), rng.randint(-8, 7)))
        sample = (True, rng.randint(-8, 7), rng.randint(-8, 7))
        stream.extend(make_spaced_stream([sample], LATENCY, rng))
        expected_valid += 1

    mixed_slots = [
        (rng.random() < 0.65, rng.randint(-8, 7), rng.randint(-8, 7))
        for _ in range(60)
    ]
    stream.extend(make_spaced_stream(mixed_slots, LATENCY, rng))
    expected_valid += sum(1 for v, _, _ in mixed_slots if v)

    stats = await run_and_check_stream(dut, stream, "sequential_multi_value", rng)
    assert stats["valid_checked"] == expected_valid
    assert stats["ignored_busy"] == 0


@cocotb.test()
async def test_04_misinputs_too_fast_and_random(dut):
    """
    What this tests (misinputs — too fast & randomly timed):
      Verifies the FSM ignores premature valid_in=1 pulses and changing garbage
      data while busy (ready=0), without losing or corrupting the active conversion
      or its internal is_zero flag:
        (a) Systematic busy-offset sweep: conflicting valid_in=1 at EVERY offset 1..14.
        (b) Origin conflict sweep: premature (0,0) during (3,4) and (3,4) during (0,0)
            at offsets 1, 7, and 14.
        (c) Random too-fast bursts inside 20 consecutive conversion windows.
        (d) Continuous / stuck-high valid_in=1 for 60 cycles (accepts only 0, 15, 30, 45).
        (e) Clean recovery sample immediately afterward.
    """
    rng = random.Random(404)
    await start_clock_and_reset(dut)

    stream = []
    expected_valid = 0
    expected_ignored = 0

    # (a) One premature conflicting misinput at every single busy cycle offset 1..14
    for offset in range(1, LATENCY):
        slot = make_spaced_stream([(True, 3, 4)], LATENCY, rng)
        slot[offset] = (True, -8, -8)
        stream.extend(slot)
        expected_valid += 1
        expected_ignored += 1

    # (b) Origin vs non-zero premature misinputs to protect internal is_zero
    for orig, bad in [((0, 0), (3, 4)), ((3, 4), (0, 0))]:
        for offset in (1, 7, 14):
            slot = make_spaced_stream([(True, orig[0], orig[1])], LATENCY, rng)
            slot[offset] = (True, bad[0], bad[1])
            stream.extend(slot)
            expected_valid += 1
            expected_ignored += 1

    # (c) Random too-fast bursts inside 20 consecutive conversion windows
    for _ in range(20):
        slot = make_spaced_stream(
            [(True, rng.randint(-8, 7), rng.randint(-8, 7))], LATENCY, rng
        )
        for busy_idx in range(1, LATENCY):
            if rng.random() < 0.45:
                slot[busy_idx] = (True, rng.randint(-8, 7), rng.randint(-8, 7))
                expected_ignored += 1
        stream.extend(slot)
        expected_valid += 1

    # (d) Continuous valid_in=1 held high for 60 cycles (4 x 15-cycle periods)
    for _ in range(4 * LATENCY):
        stream.append((True, rng.randint(-8, 7), rng.randint(-8, 7)))
    expected_valid += 4
    expected_ignored += 4 * (LATENCY - 1)

    # (e) Clean recovery sample immediately after stuck-high burst
    stream.extend(make_spaced_stream([(True, -7, 6)], LATENCY, rng))
    expected_valid += 1

    stats = await run_and_check_stream(dut, stream, "misinputs_too_fast", rng)
    assert stats["valid_checked"] == expected_valid
    assert stats["ignored_busy"] == expected_ignored


@cocotb.test()
async def test_05_reset_mid_calculation(dut):
    """
    What this tests (abort & recovery via synchronous reset):
      - Launches (0, 0) and aborts in ST_ITER (cycle 5) to confirm internal
        is_zero is cleared cleanly on reset.
      - Repeats with (7, -7) aborted in ST_SCALE (cycle 12).
      - Confirms clean recovery with (0, 0) followed by (-6, 5) — verifying exact
        golden output (0, 0) and then (-6, 5).
    """
    rng = random.Random(505)
    await start_clock_and_reset(dut)

    for phase, abort_cycle, sample in [
        ("abort_origin_in_ST_ITER", 5, (0, 0)),
        ("abort_in_ST_SCALE", 12, (7, -7)),
    ]:
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(sample[0], sample[1])
        dut.uio_in.value = pack_uio_in(True, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()
        _, _, valid_out, ready = check_interface_pins(dut, phase, 0)
        assert valid_out == 0 and ready == 0, (
            f"[{phase}] expected busy (ready=0, valid_out=0) after launch, "
            f"got ready={ready}, valid_out={valid_out}"
        )

        for _ in range(abort_cycle - 1):
            await FallingEdge(dut.clk)
            dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
            dut.uio_in.value = pack_uio_in(False, rng)
            await RisingEdge(dut.clk)

        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        dut.uio_in.value = pack_uio_in(False, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()

        assert int(dut.uo_out.value) == 0, f"[{phase}] uo_out not cleared on mid-flight reset"
        assert int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET, (
            f"[{phase}] expected uio_out={EXPECTED_UIO_OUT_RESET:#010b} "
            f"(ready=1, valid_out=0) on mid-flight reset, "
            f"got {int(dut.uio_out.value):#010b}"
        )

        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        for idle_cyc in range(20):
            await FallingEdge(dut.clk) if idle_cyc > 0 else RisingEdge(dut.clk)
            if idle_cyc == 0:
                await ReadOnly()
                _, _, valid_out, ready = check_interface_pins(dut, phase, idle_cyc)
                assert valid_out == 0, f"[{phase}] phantom valid_out immediately after reset"
                assert ready == 1, f"[{phase}] expected ready=1 immediately after reset"
                continue
            dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
            dut.uio_in.value = pack_uio_in(False, rng)
            await RisingEdge(dut.clk)
            await ReadOnly()
            _, _, valid_out, ready = check_interface_pins(dut, phase, idle_cyc)
            assert valid_out == 0, f"[{phase}] phantom valid_out on post-reset cycle {idle_cyc}"
            assert ready == 1, f"[{phase}] expected ready=1 on post-reset cycle {idle_cyc}"

    recovery_stream = make_spaced_stream([(True, 0, 0), (True, -6, 5)], LATENCY, rng)
    stats = await run_and_check_stream(
        dut, recovery_stream, "post_reset_recovery", rng
    )
    assert stats["valid_checked"] == 2


@cocotb.test()
async def test_06_hardcoded_corners_and_sign_extension(dut):
    """
    What this tests (independent hardcoded ground truth):
      Checks fixed, hand-verified (r, angle) values without calling
      golden_cartesian_to_polar — catching pin-packing, endianness, or golden-model
      bugs directly. Covers origin, all 4 cardinal axes, (-8) two's-complement
      sign-extension extremes, Pythagorean triples, 15<->0 wrap-around, and tight
      rounding thresholds like (5, +-1) vs (6, +-1).
    """
    rng = random.Random(606)
    await start_clock_and_reset(dut)

    hardcoded_vectors = {
        # Origin
        (0, 0):   (0, 0),
        # Cardinal axes (unit and full-scale int4 extremes)
        (1, 0):   (1, 0),
        (7, 0):   (7, 0),
        (0, 1):   (1, 4),
        (0, 7):   (7, 4),
        (-1, 0):  (1, 8),
        (-8, 0):  (8, 8),
        (0, -1):  (1, 12),
        (0, -8):  (8, 12),
        # Diagonals & asymmetric two's-complement corners (-(-8) overflow check)
        (1, 1):   (1, 2),
        (-1, 1):  (1, 6),
        (-1, -1): (1, 10),
        (1, -1):  (1, 14),
        (2, 2):   (3, 2),
        (-2, -2): (3, 10),
        (7, 7):   (10, 2),
        (-8, 7):  (11, 6),
        (-8, -8): (11, 10),
        (7, -8):  (11, 14),
        # Pythagorean triples across all quadrants
        (3, 4):   (5, 2),
        (-3, 4):  (5, 6),
        (-3, -4): (5, 10),
        (3, -4):  (5, 14),
        (4, 3):   (5, 2),
        # Tight angle rounding & 15 <-> 0 wrap-around boundary points
        (5, 1):   (5, 1),
        (5, -1):  (5, 15),
        (6, 1):   (6, 0),
        (6, -1):  (6, 0),
        (-5, 1):  (5, 7),
        (-5, -1): (5, 9),
        (-8, 1):  (8, 8),
        (-8, -1): (8, 8),
        (1, 5):   (5, 3),
        (-1, 5):  (5, 5),
        (1, -5):  (5, 13),
        (-1, -5): (5, 11),
    }

    for (x, y), (exp_r, exp_a) in hardcoded_vectors.items():
        r_out, a_out, cycles = await convert_one_with_checks(
            dut, x, y, rng, "hardcoded_corners"
        )
        assert cycles == LATENCY, f"Expected {LATENCY} cycles for ({x}, {y}), got {cycles}"
        assert (r_out, a_out) == (exp_r, exp_a), (
            f"[hardcoded_corners] ({x}, {y}): got uo_out={((a_out << 4) | r_out):#04x} "
            f"(r={r_out}, a={a_out}), expected uo_out={((exp_a << 4) | exp_r):#04x} "
            f"(r={exp_r}, a={exp_a})"
        )

    dut._log.info(
        f"[hardcoded_corners] PASSED | {len(hardcoded_vectors)}/{len(hardcoded_vectors)} "
        f"hand-verified byte-exact vectors"
    )


@cocotb.test()
async def test_07_quadrant_and_axis_symmetry(dut):
    """
    What this tests (self-consistency & mathematical symmetries):
      Converts all 256 int4 (x, y) pairs in shuffled order and checks invariants
      purely across DUT outputs:
        - Radius range 0..11, angle range 0..15, and (r == 0) iff (x, y) == (0, 0).
        - For x, y in [-7..7]: quadrant reflection symmetry for r and angle,
          plus x<->y swap symmetry (a(y, x) == (4 - a(x, y)) mod 16).
        - Asymmetric -8 row/column: +90 deg CCW rotation ((-8, y) -> (-y, -8))
          and axis reflections along x = -8 and y = -8.
        - Monotonic radius & exact cardinal angles along all 4 axes.
    """
    rng = random.Random(707)
    await start_clock_and_reset(dut)

    all_pairs = [(x, y) for x in range(-8, 8) for y in range(-8, 8)]
    rng.shuffle(all_pairs)

    results = {}
    for x, y in all_pairs:
        r_out, a_out, cycles = await convert_one_with_checks(
            dut, x, y, rng, "symmetry"
        )
        assert cycles == LATENCY
        results[(x, y)] = (r_out, a_out)

    # 1. Range & strict zero-radius invariants across all 256 pairs
    for (x, y), (r, a) in results.items():
        assert 0 <= r <= 11, f"Radius out of int4 polar range for ({x}, {y}): r={r}"
        assert 0 <= a <= 15, f"Angle out of uint4 range for ({x}, {y}): a={a}"
        assert (r == 0) == (x == 0 and y == 0), (
            f"Zero-radius invariant violated at ({x}, {y}): r={r}"
        )

    # 2. Full 4-quadrant & x<->y swap symmetry over [-7..7] x [-7..7]
    for x in range(-7, 8):
        for y in range(-7, 8):
            r, a = results[(x, y)]
            assert results[(-x, y)][0] == r, f"r(-x,y) mismatch at ({x}, {y})"
            assert results[(x, -y)][0] == r, f"r(x,-y) mismatch at ({x}, {y})"
            assert results[(-x, -y)][0] == r, f"r(-x,-y) mismatch at ({x}, {y})"
            assert results[(y, x)][0] == r, f"r(y,x) mismatch at ({x}, {y})"
            if x == 0 and y == 0:
                continue
            assert results[(-x, y)][1] == (8 - a) & 0xF, f"a(-x,y) mismatch at ({x}, {y})"
            assert results[(x, -y)][1] == (-a) & 0xF, f"a(x,-y) mismatch at ({x}, {y})"
            assert results[(-x, -y)][1] == (a + 8) & 0xF, f"a(-x,-y) mismatch at ({x}, {y})"
            assert results[(y, x)][1] == (4 - a) & 0xF, f"a(y,x) mismatch at ({x}, {y})"

    # 3. Asymmetric -8 boundary symmetries (+90 deg rotation & reflections)
    for k in range(-7, 8):
        r_negx, a_negx = results[(-8, k)]
        r_negy, a_negy = results[(-k, -8)]
        assert r_negx == r_negy, f"r(-8, {k}) != r({-k}, -8)"
        assert a_negy == (a_negx + 4) & 0xF, f"a({-k}, -8) != a(-8, {k}) + 4 mod 16"

        assert results[(-8, -k)] == (r_negx, (-a_negx) & 0xF), (
            f"Reflection failed on x=-8 for k={k}"
        )
        r_xk, a_xk = results[(k, -8)]
        assert results[(-k, -8)] == (r_xk, (8 - a_xk) & 0xF), (
            f"Reflection failed on y=-8 for k={k}"
        )

    # 4. Exact cardinal axes
    for k in range(1, 8):
        assert results[(k, 0)] == (k, 0)
        assert results[(0, k)] == (k, 4)
        assert results[(-k, 0)] == (k, 8)
        assert results[(0, -k)] == (k, 12)
    assert results[(-8, 0)] == (8, 8)
    assert results[(0, -8)] == (8, 12)

    dut._log.info(
        "[symmetry] PASSED | All range, zero, 4-quadrant, swap, -8 rotation, and axis invariants hold"
    )


@cocotb.test()
async def test_08_output_hold_and_no_glitch(dut):
    """
    What this tests (output stability / no internal state leakage):
      - After each conversion completes, uo_out MUST hold the exact result byte
        across 25 idle cycles carrying random garbage (incl. (0,0) and (-8,-8))
        and extreme patterns on unused uio_in[7:1].
      - When the next conversion runs, uo_out MUST continue holding the PREVIOUS
        result across all 14 busy cycles (never exposing intermediate x/y/z),
        changing strictly on the single completion edge where valid_out == 1.
    """
    rng = random.Random(808)
    await start_clock_and_reset(dut)

    sequence = [(-8, -8), (0, 0), (7, -8), (3, 4), (5, -1), (0, -8), (-8, 0)]
    unused_patterns = (0x00, 0x7F, 0x55, 0x2A)
    held_uo_out = 0

    for idx, (x, y) in enumerate(sequence):
        r_out, a_out, cycles = await convert_one_with_checks(
            dut,
            x,
            y,
            rng,
            f"hold_seq_{idx}",
            prev_uo_out=held_uo_out,
        )
        assert cycles == LATENCY
        gold_r, gold_a = golden_cartesian_to_polar(x, y)
        assert (r_out, a_out) == (gold_r, gold_a)
        held_uo_out = (a_out << 4) | r_out

        # Hold idle for 25 cycles hammering ui_in and uio_in[7:1]
        for idle_cyc in range(25):
            if idle_cyc == 5:
                gx, gy = 0, 0
            elif idle_cyc == 10:
                gx, gy = -8, -8
            else:
                gx, gy = rng.randint(-8, 7), rng.randint(-8, 7)

            await FallingEdge(dut.clk)
            dut.ui_in.value = pack_ui_in(gx, gy)
            dut.uio_in.value = pack_uio_in(False, rng, unused_patterns[idle_cyc % 4])

            await RisingEdge(dut.clk)
            await ReadOnly()
            _, _, valid_out, ready = check_interface_pins(dut, "hold_idle", idle_cyc)
            assert valid_out == 0 and ready == 1
            assert int(dut.uo_out.value) == held_uo_out, (
                f"[hold_idle] sample ({x}, {y}) idle cycle {idle_cyc}: "
                f"uo_out changed from {held_uo_out:#04x} to {int(dut.uo_out.value):#04x}"
            )

    dut._log.info(
        f"[output_hold] PASSED | uo_out held glitch-free across all idle and busy cycles "
        f"for {len(sequence)} transitions"
    )


@cocotb.test()
async def test_09_closed_loop_ready_valid_handshake(dut):
    """
    What this tests (reactive valid/ready controller with zero idle bubbles):
      - Drives valid_in=1 purely based on ready==1 from the previous ReadOnly phase
        (never assumes fixed timing), immediately relaunching on the very next edge
        after valid_out==1.
      - Repeats identical back-to-back values ((-8,-8) x4, (0,0) x4, (7,-8) x4,
        (5,-1) x4) followed by 80 random samples.
      - On every 3rd sample, poisons edge 14 (the rising edge right before ready
        transitions 0 -> 1) with valid_in=1 and conflicting data to confirm edge 14
        is still ignored and edge 15 accepts the real next sample.
    """
    rng = random.Random(909)
    await start_clock_and_reset(dut)

    samples = (
        [(-8, -8)] * 4
        + [(0, 0)] * 4
        + [(7, -8)] * 4
        + [(5, -1)] * 4
        + [(rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(80)]
    )

    prev_uo_out = 0
    for idx, (x, y) in enumerate(samples):
        poison = (idx % 3 == 0)
        r_out, a_out, cycles = await convert_one_with_checks(
            dut,
            x,
            y,
            rng,
            f"handshake_{idx}",
            prev_uo_out=prev_uo_out,
            poison_edge_14=poison,
        )
        assert cycles == LATENCY, (
            f"[handshake] sample {idx} ({x}, {y}): expected {LATENCY} cycles, got {cycles}"
        )
        gold_r, gold_a = golden_cartesian_to_polar(x, y)
        assert (r_out, a_out) == (gold_r, gold_a), (
            f"[handshake] sample {idx} ({x}, {y}): got ({r_out}, {a_out}), "
            f"expected ({gold_r}, {gold_a})"
        )
        prev_uo_out = (a_out << 4) | r_out

    dut._log.info(
        f"[closed_loop_handshake] PASSED | {len(samples)} zero-bubble valid/ready conversions "
        f"(with edge-14 poisoning every 3rd sample)"
    )


@cocotb.test()
async def test_10_valid_in_pulse_widths_and_unused_pins(dut):
    """
    What this tests (valid_in pulse-width boundaries & unused uio_in extremes):
      - Drives continuous valid_in=1 pulses of lengths (1, 2, 3, 7, 14, 15, 16,
        29, 30, 31) cycles with changing (x, y) every cycle to catch off-by-one
        acceptance bugs around LATENCY (15) and 2*LATENCY (30).
      - Exercises static/alternating patterns (0x00, 0x7F, 0x55, 0x2A) on all
        unused uio_in[7:1] pins across acceptance, busy, and completion edges.
    """
    rng = random.Random(1010)
    await start_clock_and_reset(dut)

    # 1. Pulse-width sweep (each run ends flushed back in ST_IDLE)
    pulse_lengths = (1, 2, 3, 7, 14, 15, 16, 29, 30, 31)
    for plen in pulse_lengths:
        pulse_stream = [
            (True, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(plen)
        ]
        # Force distinct values right on the boundary edges (0, 14, 15, 29, 30)
        for idx, pair in ((0, (3, 4)), (14, (-8, -8)), (15, (0, 0)), (29, (7, 7)), (30, (-7, 6))):
            if idx < plen:
                pulse_stream[idx] = (True, pair[0], pair[1])

        expected_valid = (plen + LATENCY - 1) // LATENCY
        expected_ignored = plen - expected_valid
        stats = await run_and_check_stream(
            dut, pulse_stream, f"pulse_len_{plen}", rng
        )
        assert stats["valid_checked"] == expected_valid, (
            f"[pulse_len_{plen}] accepted {stats['valid_checked']}, expected {expected_valid}"
        )
        assert stats["ignored_busy"] == expected_ignored, (
            f"[pulse_len_{plen}] ignored {stats['ignored_busy']}, expected {expected_ignored}"
        )

    # 2. Extreme static & alternating bit patterns on unused uio_in[7:1]
    unused_patterns = (0x00, 0x7F, 0x55, 0x2A)
    for pat in unused_patterns:
        for x, y in [(3, 4), (-8, -8), (0, 0), (5, -1)]:
            r_out, a_out, cycles = await convert_one_with_checks(
                dut, x, y, rng, f"unused_pat_{pat:#04x}", unused_pattern=pat
            )
            assert cycles == LATENCY
            assert (r_out, a_out) == golden_cartesian_to_polar(x, y)

    dut._log.info(
        f"[pulse_widths_and_unused] PASSED | pulse lengths={pulse_lengths} "
        f"and unused patterns={[hex(p) for p in unused_patterns]}"
    )


@cocotb.test()
async def test_11_reset_edge_cases(dut):
    """
    What this tests (exhaustive synchronous reset edge cases):
      1. 1-cycle reset in ST_IDLE while non-zero output 0xAB is held (with valid_in=1).
      2. 1-cycle reset at critical FSM edges: ST_ITER step 0 (edge 1), step 4 (edge 5),
         step 8 ST_ITER->ST_SCALE boundary (edge 9), ST_SCALE step 0 (edge 10),
         step 3 (edge 13), and step 4 exact completion edge (edge 14) — all while
         driving valid_in=1 simultaneously with rst_n=0.
      3. Long 20-cycle reset with valid_in=1 held high and changing (x, y).
      4. Immediate launch on the exact first active rising edge after reset release.
      5. Back-to-back abort-and-relaunch reset torture (0 -> 1(valid) -> 0 -> 1(valid)).
    """
    rng = random.Random(1111)
    await start_clock_and_reset(dut)

    async def assert_clean_post_reset(label: str, idle_cycles: int = 20):
        for cyc in range(idle_cycles):
            await FallingEdge(dut.clk)
            dut.rst_n.value = 1
            dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
            dut.uio_in.value = pack_uio_in(False, rng)
            await RisingEdge(dut.clk)
            await ReadOnly()
            _, _, valid_out, ready = check_interface_pins(dut, label, cyc)
            assert valid_out == 0, f"[{label}] phantom valid_out on idle cycle {cyc}"
            assert ready == 1, f"[{label}] expected ready=1 on idle cycle {cyc}"
            assert int(dut.uo_out.value) == 0, (
                f"[{label}] uo_out non-zero ({int(dut.uo_out.value):#04x}) on idle cycle {cyc}"
            )

    # 1. Reset in ST_IDLE clearing held non-zero result (0xAB from (-8, -8))
    r_out, a_out, _ = await convert_one_with_checks(dut, -8, -8, rng, "setup_idle_reset")
    assert ((a_out << 4) | r_out) == 0xAB
    await FallingEdge(dut.clk)
    dut.rst_n.value = 0
    dut.ui_in.value = pack_ui_in(3, 4)
    dut.uio_in.value = pack_uio_in(True, rng)
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET
    await assert_clean_post_reset("rst_in_ST_IDLE")

    # 2. 1-cycle resets at every critical FSM boundary (with valid_in=1 during reset)
    abort_points = [
        ("ST_ITER_step0", 1, (-8, -8)),
        ("ST_ITER_step4", 5, (0, 0)),
        ("ST_ITER_to_SCALE_edge", 9, (7, -8)),
        ("ST_SCALE_step0", 10, (3, 4)),
        ("ST_SCALE_step3", 13, (0, 0)),
        ("ST_SCALE_completion_edge", 14, (-8, 7)),
    ]
    for name, abort_edge, sample in abort_points:
        await FallingEdge(dut.clk)
        dut.rst_n.value = 1
        dut.ui_in.value = pack_ui_in(sample[0], sample[1])
        dut.uio_in.value = pack_uio_in(True, rng)
        await RisingEdge(dut.clk)

        for _ in range(1, abort_edge):
            await FallingEdge(dut.clk)
            dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
            dut.uio_in.value = pack_uio_in(False, rng)
            await RisingEdge(dut.clk)

        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        dut.ui_in.value = pack_ui_in(5, -1)
        dut.uio_in.value = pack_uio_in(True, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.uo_out.value) == 0, f"[{name}] uo_out not cleared on reset"
        assert int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET, (
            f"[{name}] expected uio_out={EXPECTED_UIO_OUT_RESET:#010b} on reset, "
            f"got {int(dut.uio_out.value):#010b}"
        )
        await assert_clean_post_reset(name)

    # 3. Long 20-cycle reset with valid_in=1 held high and changing (x, y)
    for _ in range(20):
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
        dut.uio_in.value = pack_uio_in(True, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.uo_out.value) == 0
        assert int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET

    # 4. Immediate acceptance on the very first active edge after reset release
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    dut.ui_in.value = pack_ui_in(-8, -8)
    dut.uio_in.value = pack_uio_in(True, rng)
    await RisingEdge(dut.clk)
    await ReadOnly()
    _, _, valid_out, ready = check_interface_pins(dut, "immediate_post_rst", 0)
    assert valid_out == 0 and ready == 0, "Expected immediate acceptance after reset release"
    for cyc in range(1, LATENCY):
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
        dut.uio_in.value = pack_uio_in(False, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()
        r_out, a_out, valid_out, ready = check_interface_pins(dut, "immediate_post_rst", cyc)
        if cyc < LATENCY - 1:
            assert valid_out == 0 and ready == 0
        else:
            assert valid_out == 1 and ready == 1
            assert (r_out, a_out) == (11, 10)

    # 5. Back-to-back reset/launch/reset/launch torture
    await FallingEdge(dut.clk)
    dut.rst_n.value = 0
    dut.uio_in.value = pack_uio_in(False, rng)
    await RisingEdge(dut.clk)

    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    dut.ui_in.value = pack_ui_in(0, 0)
    dut.uio_in.value = pack_uio_in(True, rng)
    await RisingEdge(dut.clk)
    await ReadOnly()
    _, _, valid_out, ready = check_interface_pins(dut, "b2b_rst_launch1", 0)
    assert valid_out == 0 and ready == 0

    await FallingEdge(dut.clk)
    dut.rst_n.value = 0
    dut.ui_in.value = pack_ui_in(7, -7)
    dut.uio_in.value = pack_uio_in(True, rng)
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(dut.uo_out.value) == 0 and int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET

    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    dut.ui_in.value = pack_ui_in(3, 4)
    dut.uio_in.value = pack_uio_in(True, rng)
    await RisingEdge(dut.clk)
    await ReadOnly()
    _, _, valid_out, ready = check_interface_pins(dut, "b2b_rst_launch2", 0)
    assert valid_out == 0 and ready == 0
    for cyc in range(1, LATENCY):
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
        dut.uio_in.value = pack_uio_in(False, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()
        r_out, a_out, valid_out, ready = check_interface_pins(dut, "b2b_rst_launch2", cyc)
        if cyc < LATENCY - 1:
            assert valid_out == 0 and ready == 0
        else:
            assert valid_out == 1 and ready == 1
            assert (r_out, a_out) == (5, 2)

    dut._log.info(
        "[reset_edge_cases] PASSED | ST_IDLE, all 6 FSM boundaries, long reset, "
        "immediate launch, and back-to-back reset torture"
    )


@cocotb.test()
async def test_12_long_soak_randomized_protocol(dut):
    """
    What this tests (2000-cycle deterministic protocol soak):
      Cycles through 4 valid_in traffic regimes (burst p=0.85, sparse p=0.12,
      alternating toggle, and stuck-high) with corner-weighted int4 inputs, random
      noise on uio_in[7:1], and random 1..3-cycle synchronous resets (~2.5%/cycle).
      Verifies pin directions, unused outputs, single-cycle valid_out width, ready
      timing, uo_out hold stability, and 0 LSB golden accuracy on every cycle.
    """
    rng = random.Random(1212)
    await start_clock_and_reset(dut)

    corner_coords = (-8, -7, -1, 0, 1, 7)
    busy_remaining = 0
    in_flight = None
    held_uo_out = 0
    prev_valid_out = 0
    rst_hold = 0

    valid_completed = 0
    ignored_busy = 0
    resets_injected = 0
    resets_while_busy = 0
    resets_while_idle = 0

    for cycle in range(2000):
        regime = (cycle // 250) % 4
        if rst_hold > 0:
            rst_n = 0
            rst_hold -= 1
        elif rng.random() < 0.025:
            rst_n = 0
            rst_hold = rng.randint(0, 2)  # Total reset pulse: 1..3 cycles
            resets_injected += 1
            if busy_remaining > 0:
                resets_while_busy += 1
            else:
                resets_while_idle += 1
        else:
            rst_n = 1

        if regime == 0:
            v_in = rng.random() < 0.85
        elif regime == 1:
            v_in = rng.random() < 0.12
        elif regime == 2:
            v_in = (cycle % 2) == 0
        else:
            v_in = True

        if rng.random() < 0.5:
            x_in = rng.choice(corner_coords)
            y_in = rng.choice(corner_coords)
        else:
            x_in = rng.randint(-8, 7)
            y_in = rng.randint(-8, 7)

        await FallingEdge(dut.clk)
        dut.rst_n.value = rst_n
        dut.ui_in.value = pack_ui_in(x_in, y_in)
        dut.uio_in.value = pack_uio_in(v_in, rng)

        await RisingEdge(dut.clk)
        await ReadOnly()

        r_out, a_out, valid_out, ready = check_interface_pins(dut, "soak", cycle)

        if rst_n == 0:
            busy_remaining = 0
            in_flight = None
            held_uo_out = 0
            prev_valid_out = 0
            assert int(dut.uo_out.value) == 0, f"[soak] cycle {cycle}: uo_out != 0 during reset"
            assert int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET, (
                f"[soak] cycle {cycle}: uio_out != reset value during reset"
            )
            continue

        exp_valid = False
        exp_x, exp_y = 0, 0
        if busy_remaining == 0:
            if v_in:
                in_flight = (x_in, y_in)
                busy_remaining = LATENCY - 1
        else:
            if v_in:
                ignored_busy += 1
            busy_remaining -= 1
            if busy_remaining == 0:
                exp_valid = True
                exp_x, exp_y = in_flight
                in_flight = None

        exp_ready = int(busy_remaining == 0)
        assert not (prev_valid_out and valid_out), (
            f"[soak] cycle {cycle}: valid_out high for >1 consecutive cycle"
        )
        prev_valid_out = valid_out
        assert valid_out == int(exp_valid), (
            f"[soak] cycle {cycle}: valid_out={valid_out}, expected {int(exp_valid)}"
        )
        assert ready == exp_ready, (
            f"[soak] cycle {cycle}: ready={ready}, expected {exp_ready}"
        )

        if exp_valid:
            gold_r, gold_a = golden_cartesian_to_polar(exp_x, exp_y)
            assert abs(gold_r - r_out) <= MAX_ALLOWED_GOLDEN_ERR, (
                f"[soak] cycle {cycle}: radius mismatch for ({exp_x}, {exp_y}): "
                f"got={r_out}, gold={gold_r}"
            )
            assert circular_angle_diff(gold_a, a_out) <= MAX_ALLOWED_GOLDEN_ERR, (
                f"[soak] cycle {cycle}: angle mismatch for ({exp_x}, {exp_y}): "
                f"got={a_out}, gold={gold_a}"
            )
            held_uo_out = (a_out << 4) | r_out
            valid_completed += 1
        else:
            assert int(dut.uo_out.value) == held_uo_out, (
                f"[soak] cycle {cycle}: uo_out glitched from {held_uo_out:#04x} to "
                f"{int(dut.uo_out.value):#04x}"
            )

    assert valid_completed > 40, f"Expected substantial completed samples, got {valid_completed}"
    assert resets_while_busy > 0, "Expected at least one mid-calculation reset in soak"
    dut._log.info(
        f"[soak] PASSED | 2000 cycles, valid_completed={valid_completed}, "
        f"ignored_busy={ignored_busy}, resets={resets_injected} "
        f"(busy={resets_while_busy}, idle={resets_while_idle})"
    )