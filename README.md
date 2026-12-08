# Bandspan Raster

Bandspan Raster converts lines and Bézier outlines into antialiased, row-major 8-bit coverage masks. It clips contours into horizontal bands, resolves their filled spans with nonzero winding, and accumulates partial pixel coverage. The optional font adapter handles outline preparation, color layers, SVG gradients, and overlapping glyphs. Both gradient painters use a generated 16 × 16 ordered threshold tile by default.

[Try the live glyph specimen](https://projects.bandspan-raster.victorqueiroz.dev/)

## Use from C++23

Place the checkout under `vendor/bandspan-raster`, add it to your CMake build, and link the outline library.

```cmake
add_subdirectory(vendor/bandspan-raster)
target_link_libraries(my_app PRIVATE contour_scan)
target_compile_features(my_app PRIVATE cxx_std_23)
```

Include `contour_scan.hpp` and call `contour_scan::rasterizeOutline` with an output surface, path commands and a baseline. The [working example](examples/consumer/main.cpp) writes a grayscale PGM. Enable `CONTOUR_SCAN_BUILD_FONT_ADAPTER` to build the font adapter and use `Font` from `font.hpp`.

## Build and check

```sh
cmake -S . -B build/native -DCMAKE_BUILD_TYPE=Release -DCONTOUR_SCAN_BUILD_FONT_ADAPTER=ON
cmake --build build/native --parallel
ctest --test-dir build/native --output-on-failure
node tools/verify-ranks.mjs
```

For WebAssembly, set `WASI_SDK_PATH` to an LLVM WASI SDK installation.

```sh
cmake -S . -B build/wasm -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$WASI_SDK_PATH/share/cmake/wasi-sdk.cmake" \
  -DWASI_SDK_PREFIX="$WASI_SDK_PATH" -DCONTOUR_SCAN_BUILD_FONT_ADAPTER=ON \
  -DCONTOUR_SCAN_BUILD_COMPARISONS=OFF
cmake --build build/wasm --target contour
```

The resulting `build/wasm/contour.wasm` is a WASI reactor. The [export definitions](renderer/reactor.cpp) describe the font input, drawing surface and configuration ABI. In C++, callers may supply their own 256 thresholds through `RasterizationOptions::gradientDither`. The [generator](tools/rank-spectrum.mjs) and verification script reproduce every default rank from seed 42.

Parts of the font adapter use the FreeType Project. Polygon clipping uses Clipper2, and SVG parsing uses NanoSVG. The optional comparison module uses msdfgen and stb. Distribution notices are in [licenses](licenses/).

Build the website from the compiled reactor with `tools/build-website.sh` and serve `build/website/` over HTTP. The bundled Crimson Text specimen is distributed under the license in `website/FONT-LICENSE.txt`.

The specimen compares both draw paths at the same glyph origin and size. Its highlighted view marks every unequal 8-bit coverage value, including a one-level difference. The reference uses FreeType normal grayscale rendering with hinting disabled. Run `node tools/benchmark-site.mjs` before rebuilding the website to refresh the measured draw timings.
