# Strict-aliasing regression checks

The CPU audit configuration retains optimization and enables strict aliasing on
both the library and the synthetic tests. The default compiler contract is
unchanged. This mode is experimental: a passing build is not a claim that every
Embree CPU path, compiler extension, or callback overlay is alias-safe.

Configure and run without tutorials or external models:

```sh
cmake -S . -B build/strict -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DEMBREE_STRICT_ALIASING=ON -DBUILD_TESTING=ON \
  -DEMBREE_TUTORIALS=OFF -DEMBREE_TASKING_SYSTEM=INTERNAL \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build/strict --parallel 8
ctest --test-dir build/strict -R '^embree_test_' --output-on-failure
```

Select GCC with `-DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++` in a separate
build directory. Full-feature GCC audit builds currently fail on genuine
remaining subdivision warnings in `kernels/subdiv/gregory_patch_dense.h`
(`Vec3ff`/`Vec3fa` array overlays) and `kernels/subdiv/subdivpatch1base.h`
(`PatchHalfEdge`/`Vec3fa` storage overlays). Explicitly configuring
`-DEMBREE_GEOMETRY_SUBDIVISION=OFF` excludes those paths, but GCC still diagnoses
public/internal ray overlays in the packet scalar fallbacks in
`kernels/common/rtcore.cpp`. The complete library is therefore not yet a passing
GCC warning-as-error target. The independently buildable `embree_test_bits`
target provides a passing diagnostic gate for the repaired scalar, stack and
math slice. Audit mode does not automatically disable geometry or suppress any
of these diagnostics. A passing full-feature Clang build does not establish that
these overlays are valid. Build and run just the diagnostic slice with:

```sh
cmake --build build/strict --target embree_test_bits
ctest --test-dir build/strict -R '^embree_test_bits$' --output-on-failure
```

GCC audit builds use `-O3 -fstrict-aliasing
-Wstrict-aliasing=3 -Werror=strict-aliasing`. GCC's diagnostic misses violations,
including some casts through reference parameters and API/callback boundaries.
Clang audit builds use `-O3 -fstrict-aliasing`; Clang documents
`-Wstrict-aliasing` as a compatibility flag with **no effect**, so it is not
presented as a warning gate. Check `compile_commands.json` for the actual flags,
particularly downstream options that might override strict aliasing. The audit
configuration rejects inherited `-fno-strict-aliasing` and unsupported fast-math
flags rather than allowing a misleading successful test.

`embree_test_bits` exercises scalar and native-vector bit representations,
including signed zero, subnormals, infinities and quiet-NaN payloads. It checks
stack distance round trips, node/distance extraction, typed moves/sorts, layout,
and bounding-box/matrix transposes. The repair does not copy the object
representation of non-trivial SIMD wrapper classes.

`embree_test_aliasing` uses only generated triangles. It checks scalar and
4/8/16-wide intersection and occlusion, partial masks, filter rejection,
negative-infinity occlusion, robust/dynamic scene flags, world-space query
identity, callback order, radius shrinking and packet copyback, and uniform and
nonuniform instances. It requires triangle, instance, filter and ray-packet
support. Tests remain active in Release builds (they do not use `assert`).

## Limits

Unrepaired CPU assumptions remain, notably public/internal ray and hit overlays,
filter/user-geometry callback packet views, incompatible intersector dispatch
function-pointer types, the intersection/occlusion argument overlay, and SIMD
wrapper union/reference views. GCC warnings do not diagnose all of these.
Forwarding, other geometry types, all ISA implementations, SYCL, and all supported
compilers need separate validation. Do not remove the default no-strict-aliasing
compiler flags on the strength of this tested slice. Dispatch/downcast reports
in upstream issue #635 and LTO/ODR reports in #481 are separate UB categories,
not proof supplied by this warning gate.
