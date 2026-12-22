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
  - uio_in[7:1]  : Unused inputs (driven with random noise during tests).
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


def pack_uio_in(valid_in: bool, rng: random.Random) -> int:
    """Place valid_in on uio_in[0] and inject random noise on unused uio_in[7:1]."""
    unused_noise = rng.randint(0, 0x7F)
    return (unused_noise << 1) | int(valid_in)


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
      3. Tracks IDLE/BUSY timing (ready=0 while busy, ready=1 on IDLE & valid_out).
      4. Compares ALL completed (r_out, angle_out) pairs — including (0, 0) -> (0, 0) —
         against golden_cartesian_to_polar.
    """
    flush = [(False, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(LATENCY)]
    full_stream = list(stream) + flush

    busy_remaining = 0  # 0 = module is IDLE (ready == 1) and accepts valid_in=1
    in_flight = None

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