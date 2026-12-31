# The AC79's calculating hardware

Besides the FPU, the AC79 (AC791N, WL82) has an instruction for sine, exp, log and square root, and four engines
that work beside the CPU: FFT, vectors, an EQ and a resampler. This page says how to drive them, what they cost and
when they pay.

All of it was run and timed on an FM-1 (2026-12-22 and 23, 360 MHz, code and data in SRAM). The registers come from
JieLi's AC79 SDK (Apache-2.0): `WL82.h`, `csfr.h`, `src.h`,
`jl_fft.c`, `fftvec_math_drv.h`, and `cpu.a`'s `math_fast_function`, `eq.c`, `eq_design.c` and `src.c`.

| | Data | Runs beside the CPU | Pays for |
| --- | --- | --- | --- |
| `copex` | float | no, it is an instruction | any sine, exp, log, tan or square root |
| FFT | int32 | yes | spectra, sounds of few partials, long convolutions |
| Vectors | int32 | yes | mixing buses that are already integers |
| EQ | float | yes | filters in a row whose settings hold for a block |
| Resampler | int16 | yes | a clean change of a stream's rate |

A block below is 256 frames at 44.1 kHz: about 2,090,000 cycles on each core.

## copex: sine, exp, log, square root

`chip/fm1_copex.h` has the macros. The instruction takes and returns a 64-bit register pair: x in the low word, 0 in
the high one.

| Mode | Result | Range |
| --- | --- | --- |
| 16 | low cos(pi x), high sin(pi x) | any phase; keep it within a turn, as a float holds less of the fraction as it grows |
| 22 | low exp(x) | -32 to 32, below 32 itself |
| 23 | low ln(x) | 2^-65 to 2^63 |
| 24 | low sqrt(x) / 1.20749711 | every normal x > 0 |

It does more: atan2 and length, sinh and cosh, atanh, and fixed-point versions. Julius Vitkauskas's
[COPEX.md](https://github.com/jvitkauskas/pi32v2-isa/blob/main/docs/COPEX.md) has every mode, its number format, range and
accuracy. His LLVM toolchain has them in C since `pi32v2-23.1.8-5`: inline functions in `pi32v2_copex.h`, and `sinf`, `expf`
and the rest done with `copex` under `-ffast-math`
([TOOLCHAIN.md](https://github.com/jvitkauskas/pi32v2-isa/blob/main/docs/TOOLCHAIN.md#fast-math)). That does not reach code built with
`-ffreestanding` or with maths functions of its own, as fm1-base's `fastmath.h`: those call `copex` themselves.
Versions before that one warn at every `copex` that its results are unpredictable; that is true of modes 15 and 31 alone.

Cycles a sample in a loop, without the loop's own 14, against polynomials in C (fm1-base's `fastmath.h`):

| | Polynomial | `copex` alone | `copex` with the range handled |
| --- | --- | --- | --- |
| sine (cosine comes with it) | 34 | 16 | 16 |
| exp | 59 | 16 | 36 |
| 2^x | 39 | not timed | 31 |
| log (ln alone, log2 with the range) | 52 | 16 | 32 |
| tan (sine / cosine) | 65 | 20 | 22 |
| square root | 32 | 18 | 21 |

- **Range**: for exp, split x into a whole power of two and a rest, take the rest through `copex` and add the power to
  the exponent bits.
- **Accuracy**: exp 2.3e-7 and square root 8e-8 of the value; sine, cosine and ln within 2e-7 absolute; length 1.1e-7 of
  the value; angle 7e-8 half turns.
- **Results close to 0**: the errors of sine and ln are absolute, so the smaller the result, the larger they are beside it:
  ln is 2e-5 of its value off at 1.008, 2e-3 at 1.0001.
- **No NaN, no infinity**: exp(NaN) is 1 and ln(-2) is ln(2). Check first, as for a log or a square root of 0 or less.
- **Interrupts and the second core**: the main loop, the audio interrupt and the second core used it at once for
  about 220,000 runs with no wrong result.
- **Not bit for bit**: a host build computes slightly different values, so a test that compares samples needs a tolerance.

In LOOM-8 (SD build, six songs) `copex` took the mean load from 40.5 to 39.6 % and left 10 KB of flash and 800 bytes
of RAM free. The load changed little because that code already did most of its maths once a chunk, not once a sample.

## The FFT and vector engine

One set of registers serves both, for both cores: one job at a time.

| Register | Address | |
| --- | --- | --- |
| CON | 0x1EE0400 | start: `1 << 8 \| 1 << 6 \| vector << 3 \| 1`; bit 7 set when done; bit 6 clears it |
| CADR | 0x1EE0404 | the job's description in RAM (aligned to 16 in our tests) |
| CONST | 0x1EE0408 | the vector jobs' constant |

Write the description, `csync` and `ssync`, then CADR, sync again, CON. Bound the wait for bit 7.

### FFT

The description is 4 words: the configuration, the input's address, the output's, 0. The configuration is
`last << 28 | n << 16 | l << 8 | s << 4 | inverse << 2 | real << 1 | in place`, with these values from the SDK's tables:

| n | Complex forward: last, l, s | Complex inverse | Real forward | Real inverse | Complex cycles | Real cycles |
| --- | --- | --- | --- | --- | --- | --- |
| 64 | 2, 6, 2 | 3, 6, 0 | 3, 5, 1 | 3, 5, 0 | 1,035 | 795 |
| 128 | 2, 7, 2 | 4, 7, 1 | 3, 6, 2 | 4, 6, 0 | 2,535 | 1,365 |
| 256 | 2, 8, 3 | 3, 8, 0 | 3, 7, 3 | 3, 7, 0 | 4,770 | 3,195 |
| 512 | 2, 9, 3 | 4, 9, 1 | 3, 8, 3 | 4, 8, 0 | 11,940 | 6,060 |
| 1024 | 2, 10, 4 | 3, 10, 0 | 3, 9, 4 | 3, 9, 0 | 23,205 | 14,520 |
| 2048 | 2, 11, 4 | 4, 11, 1 | 3, 10, 4 | 4, 10, 0 | not timed | 28,350 |

- The cycles include the start and the wait. The CPU itself spends about 45 to start one.
- Data are int32. A complex value is its real part, then its imaginary part. A real transform's spectrum is n / 2 + 1 of them,
  so its buffer needs n + 2 words.
- The real forward transform multiplies by n / 2, the inverse by 2 / n. Forward and back gives the input.
- Keep the forward output under about 2^28. Larger ones came out wrong.
- The error is the rounding to whole numbers, so use the range: a signal of a few thousand loses more to rounding than one
  of a few million.

### Vectors

The description is 8 words: the operation, x, y, z (addresses), `q << 24 | 1 << 12 | n`, 0, 0, 0. All int32:

| Operation | Word |
| --- | --- |
| z = x + y | 0xA80 |
| z = x y >> q | 0xA81 |
| z = z + (x y >> q) | 0x8A81 |
| z = x c >> q | 0x24A83 |
| z = x + (y c >> q) | 0x20A81 |

Cycles a sample, the start and the wait included:

| n | x c | x + y c | x + y, x y | z + x y |
| --- | --- | --- | --- | --- |
| 16 | 11.3 | 14.1 | 13.1 | 15.9 |
| 64 | 4.2 | 6.3 | 6.3 | 8.4 |
| 256 | 2.6 | 4.6 | 4.6 | 6.6 |
| 1024 | 2.1 | 4.2 | 4.2 | 6.1 |

The CPU mixes one float buffer into another with a gain at 10.6 cycles a sample (a loop of eight at a turn). Converting
between float and int32 costs about 14 a sample each way, more than the engine saves. So it pays only for data that
are integers all along.

## The EQ

Biquads in a row, on a mono float stream. We ran 1 to 20 of them; the output matched the CPU's.

| Register | Address | |
| --- | --- | --- |
| CON0 | 0x1E000 | `(sections - 1) << 16 \| 0xA0` (float in and out, one channel); start with `\| 1 << 30 \| 3`; bit 31 set when done; bit 30 clears it |
| CON1 | 0x1E004 | `4 n << 16 \| 4 n` |
| CON2 | 0x1E008 | 0 |
| CON3 | 0x1E00C | `4 << 16 \| 4` (the bytes from a sample to the next) |
| in, out | 0x1E010, 0x1E014 | addresses |
| length | 0x1E018 | n - 1 |
| sections | 0x1E800 | 8 words each: b0, -a2, b2 / b0, -a1, b1 / b0, then 3 of state |

- It is slower than the CPU: about 40 cycles a section a sample, against 30. It pays because the CPU is free meanwhile.
- Starting it costs the CPU about 110 cycles and 145 a section. Moving one stream's state out and another's in costs
  about 480 a section.
- Its settings hold for a whole run, so it does not suit a filter that moves within a block.

## The resampler

A 24-point filter over int16 samples, 1 to 8 channels, for any ratio of two 16-bit numbers. Its sound is good and it leaves
the CPU alone, but it is slow: about 1,080 cycles for each sample it puts out.

| Register | Address | |
| --- | --- | --- |
| CON0 | 0x14300 | bits 0-2 channels - 1; bit 3 start; bit 6 clears done; bit 7 done; bits 8-24 the phase; bits 26-30 the place in the history |
| CON1 | 0x14304 | output rate << 16 \| input rate |
| CON2 | 0x14308 | input steps: from channel to channel << 16 \| from sample to sample |
| CON3 | 0x1430C | output steps, the same way |
| IDAT_ADR, IDAT_LEN | 0x14310, 0x14314 | input address and frames |
| ODAT_ADR, ODAT_LEN | 0x14318, 0x1431C | output address and frames |
| FLTB_ADR | 0x14320 | the history: **24 int16 a channel**, at an even address |

`chip/fm1_src.h` does the following (start, done, end).

To run it: CON0 = 0; FLTB_ADR; CON0 = the phase, the place and the channels; the other registers; then CON0 with bit 6, then with
bits 6 and 3. Wait for bit 7. Its interrupt is 58; we left it off.

**Wait for bit 7 before you write CON0 = 0 for the next run.** Writing 0 does not stop a run that is still going: it then
writes far past the end of its history and corrupts other memory. (Reported by another FM-1 firmware's author; we have not
tried it.)

- **History**: 8 channels write 192 int16. JieLi's `src_fltb_t` has room for 48, enough for 2 channels.
- **Steps** count in int16. Interleaved data have `1 << 16 | channels`. One channel with a sample step of 2 reads one side of
  a stereo buffer.
- **Streams**: when it is done, IDAT_LEN and ODAT_LEN hold the frames left over, and CON0 the phase and the place. Keep those
  two and the history, and put them back for the next run: six runs of 128 gave exactly what one of 768 did. So several
  streams can take turns. Start a new stream with all three at 0.
- **Rates** are only a ratio: 320 and 441 do for 32000 and 44100. The phase counts up to the output rate, so keep that one
  and change the input rate to move the pitch. A glide in steps of 32 samples followed the ideal one within 0.2 %.
- **Delay**: about 12 input samples.

| Output, 44.1 kHz | Cycles a sample a channel | Of a block's time |
| --- | --- | --- |
| 1 channel | 1,080 | 13 % |
| 2 channels | 875 | 21 % |
| 4 channels | 770 | 38 % |
| 8 channels | 718 | 70 % |

The time goes with the output: with 5.5 to 48 kHz in and 44.1 out, a sample cost the same within 5 %. The CPU spends about 150
cycles to start it, and a loop over SRAM ran as fast beside it.

A sine through it, f as a part of the input rate:

| | f = 0.01 to 0.2 | 0.3 | 0.4 | 0.45 |
| --- | --- | --- | --- | --- |
| Level | 0 dB | -0.05 dB | -0.1 dB | -0.25 dB |
| Everything else, 32 to 44.1 kHz | -60 dB | -52 dB | -47 dB | -44 dB |

- **It does not filter for a lower rate**: from 44.1 to 22.05 kHz, a tone above 11 kHz came through at full level as an
  alias. Low-pass the input first.
- **Full scale**: a peak past the int16 range is held at its limit; it does not wrap.

On the CPU, linear interpolation of int16 took 23 cycles a sample and a 4-point curve 62. So the resampler saves at
most some 60 cycles a sample, for 7 mono streams at 44.1 kHz a block, and less if its int16 then has to become float (14).
It suits one or two streams that need a clean change of rate, such as USB or Bluetooth audio, more than the voices of a sampler.

## Beside the CPU

With an engine at work, a loop on the CPU reading SRAM took 0 to 2 % longer. With the EQ at work, a loop of float
arithmetic took 7 % longer.

## When they pay

- Changing polynomials for `copex` is the simple gain: smaller code everywhere, and faster where the maths runs once a sample.
- The engines pay for work that comes in whole blocks and can wait: start one, do something else, collect the result.
- **Spectral synthesis**: adding a partial to a spectrum took 150 cycles a block, against 5,000 for a sine from a table. With
  a transform of 14,520 this suits sounds of few partials. A band-limited saw costs 6,500 a block on the CPU, as much
  as 43 partials, so a low saw is cheaper on the CPU.
