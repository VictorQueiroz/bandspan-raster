# First and repeated glyph draws

The comparison runs the same five Crimson Text glyphs through each WASM build. The original comparison binary is identified by the baseline SHA-256 in the [raw benchmark samples](../website/benchmark.json). The benchmark alternates both build order and renderer order within each size. Timings include clearing the destination and drawing. A first-draw batch reopens the face before drawing five distinct glyphs. Font loading, character lookup and presentation are outside the measured interval. The host also ran other workloads, so use the paired results when comparing builds.

## First draw

The Bandspan path prepares and subdivides the outline, clips it into 16-row bands, resolves polygon union and accumulates coverage. FreeType's reference path uses its unhinted normal grayscale renderer. Instrumenting the original WASM immediately before clipping, union, edge accumulation and row writing attributed approximately 42% of first-draw time at 32 px and 40% at 92 px to adding subjects and executing polygon union. At 92 px, rectangular clipping accounted for another 21%. These are elapsed stage estimates including instrumentation overhead. The band teardown and setup for the next band are charged to the preceding row-writing interval.

The single-threaded WASM build now recycles temporary output points, active edges and output records in bounded pools. Ordinary allocation handles overflow. The clipper reuses working storage across bands, clearing subjects before the next union. When the scaled numerator fits in 64 bits, the fixed-point slope uses one truncating integer division with the same sign and saturation as the existing quotient/remainder calculation. Edge ordering, sample positions and the coverage formula are preserved.

## Repeated draw

Of the five glyphs at 92 px, only Q (glyph 162) entered outline preparation on every repeated draw. The other four reused their mask after admission. The 4 KiB mask-size ceiling prevented the Q from being cached. The limit is now 16 KiB per slot, with 256 slots and allocation on demand. The maximum retained alpha payload per face increases from 1 MiB to 4 MiB. The key, clipping checks and compositing rule are the same.

## Verification

The old and new reactors produced identical output in 52,080 mask comparisons, spanning the full specimen slider, all glyph IDs at five sizes, cache admission and hits, overlapping glyphs and clipped placements. Inputs were Crimson Text Regular, a synthetic gradient version of Crimson Text, a synthetic named-outline fixture, and Reem Kufi Ink. The native regression suite passed all five tests. This checks equality to the previous Bandspan renderer on these inputs.

To reproduce with a saved baseline binary, build the current WASM reactor, then run:

```sh
node tools/verify-renderer-pixels.mjs baseline.wasm build/wasm/contour.wasm
node tools/benchmark-site.mjs build/wasm/contour.wasm website/benchmark.json baseline.wasm
```

The pixel checker accepts a third argument for a different TTF or OTF font. The benchmark JSON includes both hashes, all samples, runtime and CPU.
