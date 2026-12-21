# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import math
import random
from collections import deque

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

LATENCY = 12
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
    """Bit-exact Python model of cordic_4bit_pipelined (Q9, 9 iter, k_fixed=155)."""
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
# Pin packing / driving helpers
# =============================================================================
def pack_ui_in(x: int, y: int) -> int:
    """ui_in[3:0] = signed int4 x, ui_in[7:4] = signed int4 y."""
    return ((y & 0xF) << 4) | (x & 0xF)


def pack_uio_in(valid_in: bool, rng: random.Random) -> int:
    """uio_in[0] = valid_in; inject random noise on unused bits uio_in[7:1]."""
    unused_noise = rng.randint(0, 0x7F)
    return (unused_noise << 1) | int(valid_in)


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
    max_allowed_golden_err: int = 1,
):
    """
    Drive one (valid_in, x, y) entry per clock cycle, flush the pipeline, and check:
      - uio_oe and unused uio_out bits on every cycle
      - exact 12-cycle delay of valid_out (both valid=1 and invalid=0 bubbles)
      - bit-exact r_out/angle_out against cordic_4bit_ref
      - error statistics against golden_cartesian_to_polar (angle ignored at (0, 0))
    """
    # 11 preloaded invalid slots -> sample driven on cycle 0 exits on cycle 11
    pipe = deque([(False, 0, 0)] * (LATENCY - 1))
    flush = [(False, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(LATENCY)]
    full_stream = list(stream) + flush

    valid_checked = 0
    invalid_checked = 0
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

        pipe.append((v_in, x_in, y_in))
        exp_valid, exp_x, exp_y = pipe.popleft()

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

        # 2. Pipeline timing / valid_out check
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

    dut._log.info(
        f"[{label}] PASSED | valid={valid_checked}, invalid={invalid_checked} | "
        f"r exact={exact_r_matches}/{valid_checked} ({exact_r_matches / valid_checked * 100:.1f}%), "
        f"mean={sum_r_err / valid_checked:.4f} LSB, max={max_r_err} LSB, worst={worst_r} | "
        f"angle exact={exact_a_matches}/{angle_checked} ({exact_a_matches / angle_checked * 100:.1f}%), "
        f"mean={sum_a_err / angle_checked:.4f} LSB, max={max_a_err} LSB, worst={worst_a}"
    )


# =============================================================================
# Cocotb tests
# =============================================================================
@cocotb.test()
async def test_random_with_invalid_inputs(dut):
    """Random mix of valid samples and invalid garbage cycles (valid_in=0)."""
    rng = random.Random(42)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    await reset_dut(dut)

    # Random stream (~65% valid, ~35% invalid carrying random (x, y) garbage)
    stream = [
        (rng.random() < 0.65, rng.randint(-8, 7), rng.randint(-8, 7))
        for _ in range(500)
    ]

    # Add isolated single-cycle valid pulses surrounded by invalid cycles
    for x, y in [(-8, -8), (7, 7), (-8, 0), (0, -8), (0, 0), (3, 4)]:
        stream.extend([(False, rng.randint(-8, 7), rng.randint(-8, 7))] * 3)
        stream.append((True, x, y))
        stream.extend([(False, rng.randint(-8, 7), rng.randint(-8, 7))] * 3)

    await run_and_check_stream(dut, stream, "random_with_invalid", rng)


@cocotb.test()
async def test_fast_back_to_back_stream(dut):
    """Zero-gap back-to-back stream: 1 new input per clock across all 256 int4 pairs."""
    rng = random.Random(123)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    await reset_dut(dut)

    # Every single (x, y) combination in shuffled order, back-to-back
    all_pairs = [(True, x, y) for x in range(-8, 8) for y in range(-8, 8)]
    rng.shuffle(all_pairs)

    # Follow directly with sharp quadrant-to-quadrant jumps + random burst (no gaps)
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
    random_burst = [(True, rng.randint(-8, 7), rng.randint(-8, 7)) for _ in range(256)]

    # Run back-to-back with no reset between phases to test full 1-sample/clock throughput
    await run_and_check_stream(
        dut, all_pairs + extreme_jumps + random_burst, "fast_back_to_back", rng
    )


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