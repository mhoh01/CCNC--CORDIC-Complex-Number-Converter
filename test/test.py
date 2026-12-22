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
                         Between completions, uo_out may hold its previous value.

Mathematical golden standard & acceptance criteria:
  - Radius : r_gold = round(sqrt(x^2 + y^2)), range [0, 11] for int4 inputs.
  - Angle  : angle_gold = round(atan2(y, x) / (2*pi) * 16) mod 16, range [0, 15].
  - Origin : For (x, y) = (0, 0), radius MUST be 0; angle is mathematically
             undefined and excluded from angle assertions.
  - Error  : Tested strictly against the 64-bit floating-point golden standard
             with circular wrap-around distance for angle (e.g., dist(15, 1) = 2).
             Maximum permitted error: MAX_ALLOWED_GOLDEN_ERR = 0 LSB.

2. TEST OVERVIEW
----------------
  - test_01_reset_and_idle_behavior:
      Reset clears uo_out/valid_out, sets ready=1 and uio_oe; staying invalid
      with random garbage inputs keeps ready=1 and never asserts valid_out.
  - test_02_algorithm_exhaustive_all_256:
      Algorithm accuracy test over every single int4 (x, y) pair (256 total,
      shuffled), checking radius (256/256), angle (255/255) vs golden, and
      valid_out/ready timing on every cycle.
  - test_03_sequential_multi_value_streams:
      Multi-value sequencing without resets: (a) max-rate stream every 15 cycles
      including extreme quadrant jumps, (b) variable idle gaps between samples,
      and (c) random mix of valid and invalid slots — verifying ready/valid_out
      handshake on every cycle.
  - test_04_misinputs_too_fast_and_random:
      Misinput robustness without resets: (a) premature valid_in=1 at every
      busy offset 1..14 (including cycles 12 and 14), (b) random too-fast bursts
      inside conversion windows, and (c) valid_in held continuously high for
      60 cycles with changing (x, y) inputs while ready=0 between acceptances.
  - test_05_reset_mid_calculation:
      Synchronous reset asserted mid-flight during both ST_ITER and ST_SCALE
      clears uo_out/valid_out, restores ready=1 immediately, suppresses phantom
      valid_out pulses, and recovers cleanly.
"""

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

# =============================================================================
# Specification Constants
# =============================================================================
LATENCY = 15                    # Total cycles from accepted valid_in to valid_out pulse
EXPECTED_UIO_OE = 0b0000_0110   # uio[2]=ready (out), uio[1]=valid_out (out); rest=in
EXPECTED_UIO_OUT_RESET = 0b0000_0100  # ready=1, valid_out=0, unused=0 after reset
UNUSED_UIO_OUT_MASK = 0b1111_1001     # uio_out[7:3] and uio_out[0] must remain 0
MAX_ALLOWED_GOLDEN_ERR = 0      # Maximum allowed error vs floating-point golden (in LSB)


# =============================================================================
# Gold Standard Reference Model
# =============================================================================
def golden_cartesian_to_polar(x_in: int, y_in: int) -> tuple[int, int]:
    """
    64-bit floating-point gold standard:
      int4 (x, y) in [-8, 7] -> (uint4 radius in [0, 11], uint4 angle in [0, 15]).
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
    """Check uio_oe and unused uio_out bits, then return (r_out, angle_out, valid_out, ready)."""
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
      1. Drives inputs on FallingEdge and samples on RisingEdge + ReadOnly to avoid races.
      2. Checks pin directions and unused output bits on every cycle.
      3. Tracks only the externally specified IDLE/BUSY timing (no internal CORDIC math):
         - Accepts valid_in=1 when ready==1 (idle); ignores valid_in=1 while ready==0.
         - Checks ready is 0 on all 14 busy edges and 1 again on the valid_out edge.
         - Asserts valid_out pulses high on exactly the LATENCY-th edge after acceptance.
      4. Compares completed (r_out, angle_out) against golden_cartesian_to_polar
         (angle excluded at (0, 0) where it is mathematically undefined).
    """
    # Append LATENCY invalid cycles to ensure the last accepted input finishes cleanly
    flush = [(False, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(LATENCY)]
    full_stream = list(stream) + flush

    busy_remaining = 0  # 0 = module is IDLE (ready == 1) and accepts valid_in=1
    in_flight = None

    valid_checked = 0
    invalid_checked = 0
    ignored_busy = 0
    angle_checked = 0

    exact_r_matches = 0
    exact_a_matches = 0
    sum_r_err = 0
    sum_a_err = 0
    max_r_err = 0
    max_a_err = 0
    worst_r = None
    worst_a = None

    for cycle, (v_in, x_in, y_in) in enumerate(full_stream):
        # Drive inputs half a cycle before the capturing rising edge
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(x_in, y_in)
        dut.uio_in.value = pack_uio_in(v_in, rng)

        # Sample settled outputs right after the rising edge
        await RisingEdge(dut.clk)
        await ReadOnly()

        # Advance external timing model (spec: accept only when idle, pulse after LATENCY edges)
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

        # Verify valid_out timing (must be 1 exactly on completion edge, 0 otherwise)
        assert valid_out == int(exp_valid), (
            f"[{label}] cycle {cycle}: valid_out={valid_out}, expected {int(exp_valid)} "
            f"(in-flight={in_flight}, completed=({exp_x}, {exp_y}))"
        )

        # Verify ready timing (1 when IDLE including the valid_out edge, 0 while BUSY)
        assert ready == exp_ready, (
            f"[{label}] cycle {cycle}: ready={ready}, expected {exp_ready} "
            f"(busy_remaining={busy_remaining}, in-flight={in_flight})"
        )

        if not exp_valid:
            invalid_checked += 1
            continue

        valid_checked += 1

        # Verify result against 64-bit floating-point gold standard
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

        if not (exp_x == 0 and exp_y == 0):
            angle_checked += 1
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
    a_pct = (exact_a_matches / angle_checked * 100) if angle_checked else 0.0
    a_mean = (sum_a_err / angle_checked) if angle_checked else 0.0

    dut._log.info(
        f"[{label}] PASSED | valid={valid_checked}, idle_cycles={invalid_checked}, "
        f"ignored_busy={ignored_busy} | "
        f"r exact={exact_r_matches}/{valid_checked} ({r_pct:.1f}%), "
        f"mean={r_mean:.4f} LSB, max={max_r_err} LSB, worst={worst_r} | "
        f"angle exact={exact_a_matches}/{angle_checked} ({a_pct:.1f}%), "
        f"mean={a_mean:.4f} LSB, max={max_a_err} LSB, worst={worst_a}"
    )

    return {
        "valid_checked": valid_checked,
        "ignored_busy": ignored_busy,
        "angle_checked": angle_checked,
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
      - Synchronous active-low reset clears uo_out/valid_out, sets ready=1 and uio_oe.
      - Holding valid_in=0 for 60 cycles while driving random (x, y) garbage on
        ui_in and random noise on unused uio_in[7:1] keeps ready=1 and never
        asserts valid_out.
    """
    rng = random.Random(101)
    await start_clock_and_reset(dut)

    for cycle in range(60):
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
        dut.uio_in.value = pack_uio_in(False, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()

        _, _, valid_out, ready = check_interface_pins(dut, "idle_only", cycle)
        assert valid_out == 0, f"Spurious valid_out=1 during idle-only cycle {cycle}"
        assert ready == 1, f"Expected ready=1 during idle-only cycle {cycle}, got {ready}"

    dut._log.info("[idle_only] PASSED | 60 garbage idle cycles kept ready=1 with 0 spurious outputs")


@cocotb.test()
async def test_02_algorithm_exhaustive_all_256(dut):
    """
    What this tests (algorithm accuracy):
      - Converts every single signed int4 (x, y) combination in [-8..7] x [-8..7]
        (all 256 possible inputs, in shuffled order so adjacent values jump across
        quadrants, magnitudes, and edge cases like (0,0), axes, and (-8,-8)).
      - Asserts exact match (0 LSB error) against the floating-point gold standard
        for all 256 radii and all 255 non-zero angles, plus ready/valid_out timing.
    """
    rng = random.Random(202)
    await start_clock_and_reset(dut)

    all_pairs = [(True, x, y) for x in range(-8, 8) for y in range(-8, 8)]
    rng.shuffle(all_pairs)

    stream = make_spaced_stream(all_pairs, LATENCY, rng)
    stats = await run_and_check_stream(dut, stream, "exhaustive_all_256", rng)

    assert stats["valid_checked"] == 256
    assert stats["angle_checked"] == 255
    assert stats["ignored_busy"] == 0


@cocotb.test()
async def test_03_sequential_multi_value_streams(dut):
    """
    What this tests (multiple values processed back-to-back & with varied timing):
      Runs three sequential phases continuously without resetting between them:
        (a) Max-rate stream: one new input every 15 cycles (zero idle headroom)
            stepping through extreme quadrant-to-quadrant jumps and random values.
        (b) Variable idle gaps: random extra idle delays (0, 1, 2, 5, 15, 23 cycles)
            carrying garbage values between consecutive valid inputs.
        (c) Mixed valid/invalid slots: ~65% valid and ~35% skipped slots to verify
            repeated idle-to-busy-to-idle transitions and ready/valid_out handshake.
    """
    rng = random.Random(303)
    await start_clock_and_reset(dut)

    # (a) Max-rate stream (exact 15-cycle period) with sharp quadrant jumps + random burst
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
        (True, 1, 0),
        (True, -1, 0),
    ]
    random_burst = [(True, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(48)]
    stream = make_spaced_stream(extreme_jumps + random_burst, LATENCY, rng)
    expected_valid = len(extreme_jumps) + len(random_burst)

    # (b) Variable idle gaps between valid samples
    gap_choices = (0, 1, 2, 5, 15, 23)
    for _ in range(40):
        extra_gap = rng.choice(gap_choices)
        for _ in range(extra_gap):
            stream.append((False, rng.randint(-8, 7), rng.randint(-8, 7)))
        sample = (True, rng.randint(-8, 7), rng.randint(-8, 7))
        stream.extend(make_spaced_stream([sample], LATENCY, rng))
        expected_valid += 1

    # (c) Random mix of valid (~65%) and skipped invalid (~35%) slots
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
      data while busy (ready=0), without losing or corrupting the active conversion:
        (a) Systematic busy-offset sweep: injects one conflicting valid_in=1
            misinput at EVERY busy cycle offset 1..14 (covers ST_ITER, ST_SCALE,
            cycle 12, and cycle 14 right before valid_out).
        (b) Random too-fast bursts: injects multiple random valid_in=1 pulses at
            random offsets within 20 conversion windows.
        (c) Continuous / stuck-high valid_in=1 for 60 cycles with new random (x, y)
            every cycle: must accept only on idle cycles (0, 15, 30, 45) and ignore
            all 56 busy cycles in between.
        (d) Clean recovery: submits a final normal sample right afterward.
    """
    rng = random.Random(404)
    await start_clock_and_reset(dut)

    stream = []
    expected_valid = 0
    expected_ignored = 0

    # (a) One premature conflicting misinput at every single busy cycle offset 1..14
    for offset in range(1, LATENCY):
        orig = (3, 4)
        bad = (-8, -8)  # Distinct golden (r, angle) so any overwrite fails loudly
        slot = make_spaced_stream([(True, orig[0], orig[1])], LATENCY, rng)
        slot[offset] = (True, bad[0], bad[1])
        stream.extend(slot)
        expected_valid += 1
        expected_ignored += 1

    # (b) Random too-fast bursts inside 20 consecutive conversion windows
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

    # (c) Continuous valid_in=1 held high for 60 cycles (4 x 15-cycle periods)
    for _ in range(4 * LATENCY):
        stream.append((True, rng.randint(-8, 7), rng.randint(-8, 7)))
    expected_valid += 4
    expected_ignored += 4 * (LATENCY - 1)

    # (d) Clean recovery sample immediately after stuck-high burst
    stream.extend(make_spaced_stream([(True, -7, 6)], LATENCY, rng))
    expected_valid += 1

    stats = await run_and_check_stream(dut, stream, "misinputs_too_fast", rng)
    assert stats["valid_checked"] == expected_valid
    assert stats["ignored_busy"] == expected_ignored


@cocotb.test()
async def test_05_reset_mid_calculation(dut):
    """
    What this tests (abort & recovery via synchronous reset):
      - Starts a valid conversion, confirms ready drops to 0, and asserts rst_n=0
        mid-calculation during ST_ITER (cycle 5). Verifies uo_out/valid_out clear,
        ready returns to 1 immediately, and 20 subsequent idle cycles keep ready=1
        with zero phantom valid_out pulses.
      - Repeats during ST_SCALE (cycle 12).
      - Runs a fresh valid conversion afterward and verifies exact golden output.
    """
    rng = random.Random(505)
    await start_clock_and_reset(dut)

    for phase, abort_cycle, sample in [
        ("abort_in_ST_ITER", 5, (-8, -8)),
        ("abort_in_ST_SCALE", 12, (7, -7)),
    ]:
        # Launch valid conversion (edge 0) and confirm ready drops to 0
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

        # Let FSM advance into the target phase
        for _ in range(abort_cycle - 1):
            await FallingEdge(dut.clk)
            dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
            dut.uio_in.value = pack_uio_in(False, rng)
            await RisingEdge(dut.clk)

        # Assert synchronous active-low reset mid-calculation
        await FallingEdge(dut.clk)
        dut.rst_n.value = 0
        dut.uio_in.value = pack_uio_in(False, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()

        assert int(dut.uo_out.value) == 0, f"[{phase}] uo_out not cleared on mid-flight reset"
        assert int(dut.uio_out.value) == EXPECTED_UIO_OUT_RESET, (
            f"[{phase}] expected uio_out={EXPECTED_UIO_OUT_RESET:#010b} (ready=1, valid_out=0) "
            f"on mid-flight reset, got {int(dut.uio_out.value):#010b}"
        )

        # Release reset and ensure ready stays 1 with no phantom valid_out for 20 idle cycles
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

    # Confirm clean normal operation after mid-flight resets
    stats = await run_and_check_stream(
        dut, [(True, -6, 5)], "post_reset_recovery", rng
    )
    assert stats["valid_checked"] == 1