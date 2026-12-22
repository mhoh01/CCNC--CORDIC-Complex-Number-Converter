# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

# Iterative ccnc_4bit: 1 (load) + 9 (iterations) + 5 (K-scaling) = 15 cycles.
# Set both to 12 only if simulating the 12-stage pipelined version instead.
LATENCY = 15
SAMPLE_PERIOD = 15

ANGLE_LUT = (1024, 605, 319, 162, 81, 41, 20, 10, 5)
EXPECTED_UIO_OE = 0b0000_0010  # uio[1] = valid_out (output), rest = input


# =============================================================================
# Reference models
# =============================================================================
def golden_cartesian_to_polar(x_in: int, y_in: int) -> tuple[int, int]:
    """Floating-point golden reference: int4 (-8..7) -> (uint4 r, uint4 angle)."""
    r_uint4 = int(round(math.hypot(float(x_in), float(y_in))))
    angle_rad = math.atan2(float(y_in), float(x_in))
    angle_uint4 = int(round((angle_rad / (2.0 * math.pi)) * 16.0)) & 0xF
    return r_uint4, angle_uint4


def cordic_4bit_ref(x_in: int, y_in: int) -> tuple[int, int]:
    """Bit-exact Python model of ccnc_4bit (Q9, 9 iter, k_fixed=155)."""
    x = int(x_in) << 9
    y = int(y_in) << 9
    z = 0

    if x < 0:
        x = -x
        y = -y
        z = 4096

    for i, alpha in enumerate(ANGLE_LUT):
        x_shift = x >> i
        y_shift = y >> i
        if y >= 0:
            x = x + y_shift
            y = y - x_shift
            z = z + alpha
        else:
            x = x - y_shift
            y = y + x_shift
            z = z - alpha

    r_internal = (x >> 1) + (x >> 4) + (x >> 5) + (x >> 7) + (x >> 8)
    r = (r_internal + 256) >> 9
    if r > 15:
        r = 15
    elif r < 0:
        r = 0

    angle = ((z + 256) >> 9) & 0xF
    return r, angle


def circular_angle_diff(a: int, b: int) -> int:
    """Shortest distance between two uint4 angles (mod 16)."""
    diff = abs(a - b) & 0xF
    return min(diff, 16 - diff)


# =============================================================================
# Pin packing / stream helpers
# =============================================================================
def pack_ui_in(x: int, y: int) -> int:
    """ui_in[3:0] = signed int4 x, ui_in[7:4] = signed int4 y."""
    return ((y & 0xF) << 4) | (x & 0xF)


def pack_uio_in(valid_in: bool, rng: random.Random) -> int:
    """uio_in[0] = valid_in; inject random noise on unused bits uio_in[7:1]."""
    unused_noise = rng.randint(0, 0x7F)
    return (unused_noise << 1) | int(valid_in)


def make_spaced_stream(
    samples: list[tuple[bool, int, int]],
    period: int,
    rng: random.Random,
) -> list[tuple[bool, int, int]]:
    """
    Emit one (valid_in, x, y) entry every `period` cycles and fill the
    remaining `period - 1` cycles with invalid garbage (valid_in=0).
    """
    stream = []
    for v_in, x_in, y_in in samples:
        stream.append((v_in, x_in, y_in))
        for _ in range(period - 1):
            stream.append((False, rng.randint(-8, 7), rng.randint(-8, 7)))
    return stream


async def reset_dut(dut):
    """Apply synchronous active-low reset and verify cleared outputs."""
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
    assert int(dut.uio_out.value) == 0, (
        f"Expected uio_out=0 after reset, got {int(dut.uio_out.value):#010b}"
    )
    assert int(dut.uo_out.value) == 0, (
        f"Expected uo_out=0 after reset, got {int(dut.uo_out.value):#04x}"
    )


async def run_and_check_stream(
    dut,
    stream: list[tuple[bool, int, int]],
    label: str,
    rng: random.Random,
    max_allowed_golden_err: int = 0,
):
    """
    Drive one (valid_in, x, y) entry per clock cycle against the iterative FSM:
      - uio_oe and unused uio_out bits checked on every cycle
      - valid_in accepted only when idle; ignored while busy
      - valid_out checked to pulse for 1 cycle exactly LATENCY cycles after acceptance
      - bit-exact r_out/angle_out check against cordic_4bit_ref
      - error statistics against golden_cartesian_to_polar (angle ignored at (0, 0))
    """
    flush = [(False, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(LATENCY)]
    full_stream = list(stream) + flush

    # Mirrors iterative FSM state: busy == 0 means ST_IDLE
    busy_cycles = 0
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
        # Drive inputs cleanly half a cycle before the capturing rising edge
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(x_in, y_in)
        dut.uio_in.value = pack_uio_in(v_in, rng)

        # Sample outputs after all non-blocking updates at the rising edge settle
        await RisingEdge(dut.clk)
        await ReadOnly()

        # Advance reference FSM model for this rising edge
        exp_valid = False
        exp_x = 0
        exp_y = 0
        if busy_cycles == 0:
            if v_in:
                in_flight = (x_in, y_in)
                busy_cycles = LATENCY - 1
        else:
            if v_in:
                ignored_busy += 1
            busy_cycles -= 1
            if busy_cycles == 0:
                exp_valid = True
                exp_x, exp_y = in_flight
                in_flight = None

        uio_oe = int(dut.uio_oe.value)
        uio_out = int(dut.uio_out.value)
        uo_out = int(dut.uo_out.value)

        r_out = uo_out & 0xF
        angle_out = (uo_out >> 4) & 0xF
        valid_out = (uio_out >> 1) & 0x1

        # 1. Interface checks
        assert uio_oe == EXPECTED_UIO_OE, (
            f"[{label}] cycle {cycle}: uio_oe={uio_oe:#010b}, expected {EXPECTED_UIO_OE:#010b}"
        )
        assert (uio_out & 0xFD) == 0, (
            f"[{label}] cycle {cycle}: unused uio_out bits non-zero: {uio_out:#010b}"
        )

        # 2. Iterative timing / valid_out check
        assert valid_out == int(exp_valid), (
            f"[{label}] cycle {cycle}: valid_out={valid_out}, expected {int(exp_valid)} "
            f"(for input x={exp_x}, y={exp_y})"
        )

        if not exp_valid:
            invalid_checked += 1
            continue

        valid_checked += 1

        # 3. Bit-exact check vs fixed-point CORDIC hardware model
        ref_r, ref_a = cordic_4bit_ref(exp_x, exp_y)
        assert (r_out, angle_out) == (ref_r, ref_a), (
            f"[{label}] cycle {cycle}: CORDIC mismatch for (x={exp_x}, y={exp_y}): "
            f"got (r={r_out}, a={angle_out}), expected (r={ref_r}, a={ref_a})"
        )

        # 4. Accuracy check vs floating-point golden standard
        gold_r, gold_a = golden_cartesian_to_polar(exp_x, exp_y)
        r_err = abs(gold_r - r_out)
        sum_r_err += r_err
        if r_err == 0:
            exact_r_matches += 1
        if r_err > max_r_err:
            max_r_err = r_err
            worst_r = (exp_x, exp_y, gold_r, r_out)
        assert r_err <= max_allowed_golden_err, (
            f"[{label}] cycle {cycle}: radius error {r_err} > {max_allowed_golden_err} "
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
            assert a_err <= max_allowed_golden_err, (
                f"[{label}] cycle {cycle}: angle error {a_err} > {max_allowed_golden_err} "
                f"for (x={exp_x}, y={exp_y}): got={angle_out}, gold={gold_a}"
            )

    r_pct = (exact_r_matches / valid_checked * 100) if valid_checked else 0.0
    r_mean = (sum_r_err / valid_checked) if valid_checked else 0.0
    a_pct = (exact_a_matches / angle_checked * 100) if angle_checked else 0.0
    a_mean = (sum_a_err / angle_checked) if angle_checked else 0.0

    dut._log.info(
        f"[{label}] PASSED | valid={valid_checked}, invalid={invalid_checked}, "
        f"ignored_busy={ignored_busy} | "
        f"r exact={exact_r_matches}/{valid_checked} ({r_pct:.1f}%), "
        f"mean={r_mean:.4f} LSB, max={max_r_err} LSB, worst={worst_r} | "
        f"angle exact={exact_a_matches}/{angle_checked} ({a_pct:.1f}%), "
        f"mean={a_mean:.4f} LSB, max={max_a_err} LSB, worst={worst_a}"
    )


# =============================================================================
# Cocotb tests
# =============================================================================
@cocotb.test()
async def test_random_with_invalid_inputs(dut):
    """Random mix of valid and invalid slots, spaced by SAMPLE_PERIOD cycles."""
    rng = random.Random(42)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    await reset_dut(dut)

    # Random slots (~65% valid, ~35% invalid carrying random garbage)
    slots = [
        (rng.random() < 0.65, rng.randint(-8, 7), rng.randint(-8, 7))
        for _ in range(120)
    ]
    stream = make_spaced_stream(slots, SAMPLE_PERIOD, rng)

    # Add isolated edge-case valid pulses surrounded by invalid cycles
    for x, y in [(-8, -8), (7, 7), (-8, 0), (0, -8), (0, 0), (3, 4)]:
        stream.extend([(False, rng.randint(-8, 7), rng.randint(-8, 7))] * 5)
        stream.extend(make_spaced_stream([(True, x, y)], SAMPLE_PERIOD, rng))

    await run_and_check_stream(dut, stream, "random_with_invalid", rng)


@cocotb.test()
async def test_fast_back_to_back_stream(dut):
    """All 256 int4 pairs, extreme jumps, and random burst: 1 input every SAMPLE_PERIOD cycles."""
    rng = random.Random(123)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    await reset_dut(dut)

    # Every single (x, y) combination in shuffled order
    all_pairs = [(True, x, y) for x in range(-8, 8) for y in range(-8, 8)]
    rng.shuffle(all_pairs)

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
    ]
    random_burst = [(True, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(64)]

    stream = make_spaced_stream(
        all_pairs + extreme_jumps + random_burst, SAMPLE_PERIOD, rng
    )
    await run_and_check_stream(dut, stream, "spaced_all_pairs", rng)


@cocotb.test()
async def test_busy_ignores_early_valid_in(dut):
    """Spurious valid_in=1 pulses while busy (including cycle 12) must be ignored."""
    rng = random.Random(77)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    await reset_dut(dut)

    stream = make_spaced_stream([(True, 3, 4)], SAMPLE_PERIOD, rng)
    # Inject valid_in=1 during ST_ITER and ST_SCALE (cycles 1, 5, 9, 12, 14)
    for busy_idx in (1, 5, 9, 12, 14):
        stream[busy_idx] = (True, -8, -8)

    # Follow with a normal sample to verify clean recovery on cycle 15
    stream.extend(make_spaced_stream([(True, -7, 6)], SAMPLE_PERIOD, rng))

    await run_and_check_stream(dut, stream, "busy_ignores_early_valid", rng)


@cocotb.test()
async def test_invalid_only_does_not_trigger_output(dut):
    """Continuous invalid garbage inputs must never assert valid_out."""
    rng = random.Random(999)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    await reset_dut(dut)

    for cycle in range(60):
        await FallingEdge(dut.clk)
        dut.ui_in.value = pack_ui_in(rng.randint(-8, 7), rng.randint(-8, 7))
        dut.uio_in.value = pack_uio_in(False, rng)
        await RisingEdge(dut.clk)
        await ReadOnly()

        valid_out = (int(dut.uio_out.value) >> 1) & 0x1
        assert valid_out == 0, f"Spurious valid_out=1 during invalid-only cycle {cycle}"