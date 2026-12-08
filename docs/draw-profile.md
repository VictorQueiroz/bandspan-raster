# First and repeated glyph draws

The comparison runs the same five Crimson Text glyphs through each WASM build. The original comparison binary is identified by the baseline SHA-256 in the [first optimization measurements](https://github.com/VictorQueiroz/bandspan-raster/blob/dd1fca7879185e047b85bc9bef3ca8d6021c26ab/website/benchmark.json). The benchmark alternates both build order and renderer order within each size. Timings include clearing the destination and drawing. A first-draw batch reopens the face before drawing five distinct glyphs. Font loading, character lookup and presentation are outside the measured interval. The host also ran other workloads, so use the paired results when comparing builds.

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

## Tracing the remaining polygon work

The next trace used the production binary from commit `dd1fca7` as the timing and pixel baseline. A separate instrumented build timed entry and exit of four Clipper2 functions. Five fresh glyph draws per pass were repeated for 180 measured passes per size after 20 warm-up passes. These percentages describe the old first-draw path and include probe overhead. The uninstrumented before/after benchmark uses its own alternating-build protocol.

| Size | Add subject paths | Execute union sweep | Build output rings | Rectangular clipping |
|---|---:|---:|---:|---:|
| 13 px | 4.3% | 31.7% | 15.5% | 1.7% |
| 32 px | 2.6% | 26.2% | 16.9% | 14.5% |
| 64 px | 2.7% | 23.1% | 13.1% | 17.1% |
| 92 px | 2.3% | 21.9% | 11.8% | 17.0% |

Across the five glyphs, all 252, 309, 433 and 500 scan intervals eligible for intersection sorting at the respective sizes already had nondecreasing projected edge coordinates. Sorting only emits an event for a strict inversion. The sweep now calculates the original projected coordinates first and builds the sorting list only if it finds an inversion. Tied edges keep their stable order.

For rectangular clipping, both endpoints sometimes project strictly inside a horizontal clip edge. In that case their heights determine whether they cross it. Endpoint touches and collinear segments retain their prior handling. Proper crossings still use the original fused intersection coordinates. This shortcut applied to 50 of 80 rectangle-edge intersection calls at 32 px, 110 of 175 at 64 px and 145 of 231 at 92 px. The 13 px samples made no such calls.

Output-ring cleanup can also avoid emulated wide products when the four factors share a 32-bit shift. For a strict segment intersection on this grid, coordinates of magnitude at most 2^57 reduce to at most 2^25. Differences, products and determinants fit exactly in both binary64 and signed 64-bit arithmetic after removing the common scale. Inclusive tests, fractional intersections and larger coordinates retain the existing predicate.

The byte replay covered 52,080 masks and 1,191,626,304 coverage bytes. A separate differential check used [2,048 deterministic polygon sets](../tools/emit-band-polygons.cpp), including crossings, ties, near-boundary coordinates and off-grid inputs. It compared the ordered vertices returned by rectangular clipping and by union with collinear preservation both enabled and disabled. Both builds emitted the same 2,418,240 bytes. The intersection regression also compared 20,480 generated strict predicates with the fused reference formula.

## Where FreeType saves time on a first draw

The stage trace used the production renderer at `2f55ded`. Each size and renderer ran for 100 warm-up faces followed by 700 measured faces, drawing the same five distinct glyphs per face. The table shows mean elapsed microseconds per glyph between instrumentation callbacks. Bandspan scan includes band clipping, polygon union, coverage accumulation and writing the mask. FreeType render times the normal grayscale renderer. Copy includes placing its bitmap on the destination surface. Face opening is outside the timers.

| Size | Bandspan prepare | Bandspan scan | FreeType load | FreeType render | FreeType copy |
|---|---:|---:|---:|---:|---:|
| 13 px | 3.84 | 7.16 | 0.78 | 1.08 | 0.11 |
| 32 px | 2.97 | 10.38 | 0.73 | 1.82 | 0.33 |
| 64 px | 3.58 | 18.06 | 0.73 | 2.96 | 1.06 |
| 92 px | 3.81 | 24.01 | 0.73 | 3.98 | 2.11 |

FreeType's grayscale renderer integrates coverage into cells. Bandspan builds and clips polygon rings, resolves nonzero winding, then integrates the resulting directed edges. Dropping union and reversing the clipped rings passed the five-letter slider check, but the full-font replay caught a changed mask for Crimson Text glyph 21 at 13 px, at origin (4.583333333333333, 13.375). That experiment establishes why agreement on the benchmark letters alone is insufficient to qualify a faster path.

The released optimization removes temporary storage from two places. The single-threaded WebAssembly reactor recycles C++ allocations up to 8 KiB in ten size classes, with 160 KiB of reserved linear memory per instance. Exhausted classes and large allocations use the system allocator. The grayscale font path counts nonhorizontal edges and extends the ink bounds during subdivision. This avoids storing and rereading a second edge list. Color filling retains its directed edges. TrueType contours reserve space from their decoded point counts. The synthetic bounds test covers horizontal-only geometry, fractional coordinates, curves and contour closure.

The [paired measurements](../website/benchmark.json) contain all four sizes, individual samples and both binary hashes. These uninstrumented medians are the release numbers.

## Why glyph 21 needs polygon union

The witness is Crimson Text Regular glyph ID 21, drawn at 13 px into a 26 × 26 A8 surface with x = 13/3 + 0.25 and baseline = 13.375. Both paths start with the same three clipped rings (51, 8 and 20 vertices). Nonzero union produces two boundary rings (67 and 7 vertices). Two new intersections near glyph-local (7.10054, 0.01397) and (7.79611, 0.00558) delimit an interior overlap. Reversing the three input rings leaves the original edges crossing inside that pixel.

| At canvas (11, 13) | Signed area accumulator | Magnitude shifted right by 4 | Final A8 |
|---|---:|---:|---:|
| Nonzero union | −3,890 | 243 | 243 |
| Reversed input rings | −4,143 | 258 | 255 |

These values come from replaying the captured directed edges through the same row accumulator. The overcount is 253 area units before the 8-bit clamp. The other 675 pixels match. The [WASM replay](../tools/verify-renderer-pixels.mjs) pins the exact font hash, the crossing pixel and the SHA-256 of the entire mask. It fails on the union-bypass binary. The [native regression](../tests/bounded-coverage.cpp) checks the same nonzero-winding requirement with overlapping synthetic rectangles and an independently constructed outer boundary.

The optimized sweep keeps the union. When a scan interval has already projected its edges and no intersections moved them, it reuses their x positions. Short minima lists use stable insertion sort. Temporary clip nodes have inline storage for the first 64 nodes and a deque for overflow. Ring cleanup can retain a collinear midpoint whenever a coordinate lies strictly between its neighbors and collinear preservation is enabled. Unequal low 64-bit products also establish non-collinearity without computing the high halves.

In the area integrator, same-column and adjacent-column spans use their endpoint widths. They need the reciprocal slope only for the existing near-vertical classification. When the absolute horizontal delta is greater than the absolute vertical delta divided by 2^18, the reciprocal scaled by 4096 is below 2^30, safely inside the sentinel. Other edges still take the original classification, and a span covering more than two columns computes its reciprocal on first use. The font decoder also expands short TrueType point-flag runs in local storage.

The release check compared all 52,080 masks (1,191,626,304 coverage bytes) to the previous deployed WASM. Every byte matched. The separate 2,048-case polygon replay emitted identical ordered clipping and union vertices (2,418,240 bytes). Timing samples for the five specimen glyphs at all four sizes are in the [benchmark report](../website/benchmark.json).

## First-draw union sweep and row writes

On the deployed `e5b988a` build, union was the largest timed stage at every specimen size. The stage probe drew five distinct glyphs on each fresh face, with 20 warm-up passes followed by 180 measured passes. The union interval covers adding the clipped subjects, running the nonzero sweep, constructing its output and releasing its temporary nodes. The row interval covers integrating the signed deltas, compositing and writing A8. Instrumentation affects these percentages. The release benchmark below uses the uninstrumented binaries.

| Size | Outline preparation | Union | Edge accumulation | Row writes |
|---|---:|---:|---:|---:|
| 13 px | 26.9% | 49.4% | 13.3% | 2.7% |
| 32 px | 20.4% | 35.9% | 20.9% | 5.1% |
| 64 px | 13.4% | 37.0% | 15.1% | 14.0% |
| 92 px | 11.1% | 33.6% | 14.5% | 20.9% |

The sweep stores up to 16 distinct pending event heights in ascending order, taking the largest next. Overflow transfers all heights to the original priority queue. Each clipper owns storage for its first 128 output points. It can reclaim those points together after copying the output paths. Larger sweeps retain individually allocated overflow points. Cleanup also counts vertices on its existing traversal so output vectors can reserve space. The sweep still resolves crossings and winding before coverage integration.

For outlines spanning multiple bands, the renderer computes each contour's bounds once. It passes contained contours through and constructs the rectangle clipper on the first crossing. A repeated start uses temporary storage only when the closure rule calls for it. The row writer integrates four consecutive deltas in their original order and copies the four resulting bytes directly when all four destination bytes are zero. Existing ink uses the selected compositing rule. The optimized stage probe still attributed 35–40% of the draw to union across the four sizes.

The crowded-band native regression draws 64 contours across a clipped surface with a mixture of transparent and partially opaque pixels. It checks both source-over and maximum compositing against full-surface checksums captured on the previous renderer. The polygon replay also compares ordered vertices for 2,048 deterministic cases. The release pixel check compares 52,080 masks against the previous production WASM, including an independent golden check on the entire Crimson Text glyph 21 mask.

The [release benchmark](../website/benchmark.json) retains all samples from three series of 41 rounds. The middle series reverses size order. Each round alternates the renderer order, and build order alternates independently. Timings vary with host activity, so compare the two builds within each size. The table on the site shows the pooled medians.

## Where the closed union spends time

A V8 CPU profile of a symbolized build of the previous release (`4d0ffb5`) reopened the face before each five-glyph batch, for 130,000 first draws equally divided among the four specimen sizes. At a 100 µs sampling interval, 4,735 of the 12,648 samples under the draw function had a union execution frame on their stack. Of those union samples, 781 (16.5%) landed in scanline insertion, 371 (7.8%) in segment intersection tests, and 290 (6.1%) in fused multiply-add. Another 2,081 (44.0%) landed in the optimized execution frame itself, which includes inlined work. The profile cannot assign that entire share to a single source operation.

The closed-union sweep now picks the larger of the next sorted local minimum and the highest active edge top. It collects surviving tops on the existing traversal and records replacements when bounds advance. Horizontals drain before the next event. This removes repeated insertion into the sorted pending-height list while retaining the order of distinct event heights.

Ring cleanup checks for adjacent self-intersections during the traversal that counts surviving vertices. A deletion restarts that check. A clean ring of four or more vertices can then be copied directly in its original traversal order. Rings that need repair still go through the split routine. On the exact integer grid, disjoint projections rule out a strict segment crossing. For off-grid crossings, a floating-point error bound permits early decisions away from endpoints. The original fused calculation resolves ambiguous cases. The predicate regression includes near-endpoint and off-grid segments as well as exact grid crossings.

In the follow-up symbolized profile, scanline insertion accounted for 158 of 10,126 union samples (1.6%, previously 16.5%). The largest individually resolved costs were segment intersection (9.7%), active-edge updates (6.5%), and left/right join checks (7.9% together). These shares describe the samples in each profile. The separate [paired release benchmark](../website/benchmark.json) measured first-draw time reductions of 6.5%, 9.0%, 6.4%, and 6.3% at 13, 32, 64, and 92 px. The two production builds emitted identical masks across 52,080 comparisons and identical ordered vertices in all 2,048 polygon replays.

## Segment intersection checks on first draw

Counters in the WebAssembly union recorded strict segment predicate calls during a fresh-face batch of the five benchmark glyphs. At 13 px, every one of the 275 calls had four exactly representable grid endpoints and disjoint segment projections. The larger sizes included intersections with the clipping band at off-grid coordinates. The same direction test applies at each size.

| Size | Previous predicate calls | New predicate calls | Off-grid calls rejected by the product-sign test |
|---|---:|---:|---:|
| 13 px | 275 | 11 | 0 |
| 32 px | 474 | 119 | 86 |
| 64 px | 684 | 274 | 222 |
| 92 px | 748 | 327 | 271 |

Cleanup tracks the strict horizontal and vertical directions of consecutive edges. If three edges in a row advance in the same direction along one axis, the first and third have disjoint intervals on that axis. A sliding four-vertex check establishes that all coordinates are multiples of 2³² in the range [−2⁵⁷, 2⁵⁷). In this domain the scaled determinant arithmetic is exact. Removing a vertex restarts the window from its new neighbors. Runs that turn back, contain repeated coordinates on both axes, or leave the exact grid retain the general crossing test.

For off-grid segments, the denominator and each parameter numerator of a strict interior crossing must have the same sign. When two rounded products differ, their ordering certifies the sign of their fused difference. Opposite signs therefore reject a crossing early. Tied products can conceal a small residual and pass through to the existing precision checks. The synthetic regression follows a diagonal through a reversal and an off-grid crossing and checks the ordered output with both collinear policies.

The counters measure branch frequency. The independently timed [benchmark](../website/benchmark.json) measures the entire first draw, including outline preparation, clipping, the rest of the union sweep and coverage accumulation.

A separate CPU profile sampled 100,000 first draws at 13 px on the optimized build. Of 10,022 samples under the draw call, 3,422 included union execution. Only 19 landed in the general segment predicate (0.6% of union samples). Advancing active edges accounted for 376 of those union samples (11.0%) and left/right join checks for 334 (9.8%). Another 2,149 landed in the execution frame that contains inlined code. Instrumenting that frame by operation would distinguish the larger remaining costs.

## Active edges and neighboring joins

The five-glyph first-draw workload reached the following branches on the previous build. A bound advances when the sweep reaches the next vertex on an active edge. The distance column counts right-side checks for which the old code evaluated the perpendicular distance. The last column counts those same candidates whose endpoints fail the exact collinearity condition.

| Size | Bound advances | Left / right join checks | Right-side distances | Distances avoidable by collinearity |
|---|---:|---:|---:|---:|
| 13 px | 233 | 250 / 250 | 153 | 146 |
| 32 px | 309 | 321 / 341 | 200 | 191 |
| 64 px | 455 | 459 / 499 | 300 | 295 |
| 92 px | 531 | 530 / 581 | 358 | 348 |

None of the specimen candidates joined. During a closed union, advancing a nonhorizontal edge now records its next height directly. An edge without an output ring can skip both neighbor probes. A same-position check compares projected x first. A distance-based check tests exact collinearity before the floating-point distance calculation. Closed inputs also avoid following the two pointers to the open-path flags. The two directions retain their squared-distance thresholds (0.25 left and 0.35 right), the same winding operations, and the original order when stitching output rings. After a successful left join the right probe reads the updated edge state.

The synthetic join regression covers two contours that share a sloped boundary. On the original sweep, the aligned shape and its reflection each executed three successful joins, with the left/right counts reversed. Offsetting one endpoint by a single coordinate unit exercises the change from the shared boundary to an open notch. The regression checks the ordered vertices for all six combinations.

The four-size release benchmark alternated this build with the previous production WASM for 123 measured rounds per size. The median elapsed first-draw time decreased by 4.9%, 8.6%, 2.8%, and 3.8%, respectively. Host contention was high during these measurements.

To check the earlier 2.2% slowdown at 64 px, a separate experiment rotated three binaries through all six execution orders. Each timed sample drew five distinct glyphs on each of 20 fresh faces, excluding face opening. Over 246 rounds, simultaneous median thread CPU times were 52.73 µs for the pre-intersection build (d546cd6), 52.00 µs for the intersection build (2d315c6), and 51.87 µs for the join build. Median elapsed times were 66.18, 65.29, and 66.55 µs. An earlier 123-round elapsed-only rotation also found the intersection build faster than its predecessor, but the join build slower than the intersection build. The historical 64 px slowdown did not repeat. The join build used slightly less CPU at that size, while the sign of its elapsed-time change depended on the run.

## Inlined union work at 13 px

On the previous production WASM (28849b1), the most expensive measured union operation was visiting active edges at the top of a scanbeam. It took an estimated **10.46 µs per five-glyph batch**. Projecting the edges and checking for intersections took **5.09 µs**, horizontal processing **4.27 µs**, and inserting local minima **2.71 µs**. The probe timed each region directly for 1,800 batches after 200 warm-up batches. An empty pair of timing calls in the same loop cost 39 ns on average. The estimates subtract this cost per invocation. The release benchmark uses an uninstrumented binary.

Replaying the five glyphs' clipped input rings produced 252 intervals. In 206, exactly one active edge reached an intermediate vertex. Another 15 reached a local minimum with no active edge ending, and 31 had coincident endings. None inverted the projected edge order. The old loop first projected every edge and then walked the active list again to locate the endings. The closed-union projection now also records the ending edge, whether more than one ended, and the highest surviving top. Once all neighbors have their projected x, the sweep can advance a single intermediate vertex directly. A reversal still goes through intersection sorting. A maximum or simultaneous endings still use the full top-of-scanbeam traversal. A synthetic regression exercises both crossings of a vertical edge and checks the ordered rings.

### Low-load timing and the 64 px check

The release and its predecessor ran on the same Linux Core i5-12400T, pinned to logical CPU 2 using Node v26.13.1. The other 11 logical CPUs averaged 99.79% idle during the four-size benchmark and stayed above 99.54% idle in every one-second sample. This is a new host for the published timings. Each before/after pair was measured there. The benchmark file records both WASM hashes, timings, and host load. [Benchmark data](../website/benchmark.json)

At 64 px, the release run went from 20.07 to 19.83 µs. Three additional fresh processes each rotated the pre-join, previous production, and candidate binaries through all six execution orders for 246 rounds. Previous/candidate median elapsed times were 20.33/19.90, 20.35/19.93, and 20.42/20.09 µs. The earlier elapsed-time slowdown did not recur on this host. Thread CPU medians were essentially tied. The pixel replay covered 52,080 masks and 1,191,626,304 bytes against production, including the independent glyph 21 golden. The polygon replay also matched every ordered vertex in 2,048 cases.
