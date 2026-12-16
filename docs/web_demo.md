# Browser demo and WebAssembly test run

The library is compiled to WebAssembly in two ways by
`.github/workflows/pages.yml` (job `webassembly`), on every push and pull
request.

## Test suite under Node

- Every CTest test (17) is built with Emscripten and run under Node:
  - unit tests;
  - synthetic examples;
  - the header-only build of every public header.
- Build settings:
  - pthreads with `PROXY_TO_PTHREAD`, so the thread-count equality tests run with real threads;
  - native Wasm exceptions;
  - `NODERAWFS` for the I/O tests.
- A failing test fails the job, and the result is written into the published
  page's `build-info.json`.
- This run found a solver issue that native builds had not hit: see the
  2-cycle note in [registration_variants.md](registration_variants.md).

Local run (Emscripten 4.0.10, Eigen headers from the system):

```bash
emcmake cmake -S . -B build-wasm -DCMAKE_BUILD_TYPE=Release -DEigen3_DIR=/usr/share/eigen3/cmake -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH "-DCMAKE_CXX_FLAGS=-pthread -fwasm-exceptions" "-DCMAKE_EXE_LINKER_FLAGS=-pthread -fwasm-exceptions -sPROXY_TO_PTHREAD -sALLOW_MEMORY_GROWTH -sNODERAWFS -sSTACK_SIZE=8MB -sDEFAULT_PTHREAD_STACK_SIZE=4MB -sEXIT_RUNTIME -Wno-pthreads-mem-growth"
```

```bash
cmake --build build-wasm && ctest --test-dir build-wasm --output-on-failure
```

## Browser demo (GitHub Pages)

`web/demo.cpp` (embind) and `web/static/` make a single-threaded page. It needs
no cross-origin isolation, so it works on GitHub Pages. Everything runs locally
in the browser; files are never uploaded.

- **Target:** the synthetic walls-and-cylinder scene of the tests, or any PLY/PCD
  file, read by the library's own readers. It has an optional voxel filter.
- **Source:** either derived from the target by a known motion (rotation about
  the target centroid, translation, Gaussian noise, random subset), or a second
  loaded scan.
- **Methods:** point-to-point ICP, point-to-plane ICP, GICP, VGICP and NDT. The
  maximum distance, voxel size or resolution, searched voxels and iteration cap
  are adjustable.
- **Verify all methods:** runs all five methods. Each one passes when its
  rotation and translation errors against the known motion are within the
  thresholds. With the default motion (5°, 0.3 m) on the synthetic scene:
  - point-to-plane ICP, GICP, VGICP and NDT pass;
  - point-to-point ICP stops 0.11 m off, as a local method can.
- **3D view:** target, source before and source after registration (three.js
  0.160.0 from jsDelivr).
- **Header:** the ApexCloud version, the commit, the Emscripten version and the
  WebAssembly test-suite result of the build that produced the page.

Timings on the page are single-threaded WebAssembly in the viewer's browser and
are not comparable with the native benchmarks.

Local build of the page:

```bash
emcmake cmake -S web -B build-web -DCMAKE_BUILD_TYPE=Release -DEigen3_DIR=/usr/share/eigen3/cmake -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH
```

```bash
cmake --build build-web && mkdir -p site && cp web/static/* build-web/apexcloud_web.js build-web/apexcloud_web.wasm site/ && python3 -m http.server -d site 8000
```

Publishing: the `deploy` job runs on `main` only. GitHub Pages must be set to
deploy from GitHub Actions (repository Settings → Pages → Source).
