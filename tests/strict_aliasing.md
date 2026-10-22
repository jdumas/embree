# Strict-aliasing regression checks

The CPU audit configuration retains optimization and enables strict aliasing on
both the library and synthetic tests. The default compiler contract and geometry
features are unchanged. This experimental mode is not a claim that every Embree
CPU path, compiler extension, or callback overlay is alias-safe.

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
build directory. Full-feature GCC16 audit builds and these tests pass on the
tested ARM64 configuration. GCC audit builds use `-O3 -fstrict-aliasing
-Wstrict-aliasing=3 -Werror=strict-aliasing`. Its diagnostic misses violations,
including some casts through reference parameters and API/callback boundaries.
Clang audit builds use `-O3 -fstrict-aliasing`; Clang documents
`-Wstrict-aliasing` as a compatibility flag with **no effect**, so it is not
presented as a warning gate. Check `compile_commands.json` for actual flags,
particularly downstream options overriding strict aliasing. The audit
configuration rejects inherited `-fno-strict-aliasing` and unsupported fast-math
flags rather than allowing a misleading successful test.

`embree_test_bits` exercises scalar/native-vector bit representations, signed
zero, subnormals, infinities and NaN payloads, stack distance round trips,
node/distance extraction, typed moves/sorts, layout and transposes. The repair
does not copy object representations of non-trivial SIMD wrapper classes.

`embree_test_aliasing` uses generated triangles and optional user geometry. It
checks scalar and 4/8/16-wide intersection/occlusion, partial and empty masks,
misses, filter rejection, negative-infinity occlusion, robust/dynamic scenes,
callback mutations, shrinking point-query radii, and one-level uniform and
nonuniform instances. Occlusion uses genuine standalone ray-only packets with
adjacent canaries and exact-sized aligned heap allocations, not spare hit storage.
Miss tests initialize only the documented hit input. Callback tests check every
ray member and every configured instance/instance-array output level. Testing
multiple output levels does not constitute nested-instance traversal coverage.

Force all packet APIs through the scalar fallback by explicitly configuring
`-DEMBREE_RAY_PACKETS=OFF`; the tests do not require native packet support. A
separate `-DEMBREE_MAX_INSTANCE_LEVEL_COUNT=3` lane checks non-default output
array extents. With Clang, `-DEMBREE_ADDRESS_SANITIZER=ON` checks bounds of the
exact-sized ray allocations. ASan is not an aliasing detector. Serialize feature
configuration changes: upstream generates some ignored headers in the source
checkout, shared by all build trees. Restore the intended full-feature
configuration before returning to other build trees.

`embree_test_subdiv_aliasing` compares ordinary and dense Gregory evaluation,
normals, first/second derivatives, vector and masked forms at corners, edges and
interior points. It exercises every private patch payload alternative,
reconstruction, edge/subPatch initialization in both orders, and synthetic public
motion-blurred subdivision geometry with rebuilds. Release checks remain active
without `assert`.

The dense matrix remains a genuine `Vec3ff` owner, including fourth-component
metadata. An inline typed position view supplies evaluator values without an
incompatible matrix lvalue or a temporary 16-element matrix. Private patch
payloads use raw storage and actual placement-constructed alternatives. Copy/move
are explicitly deleted; alternatives must have trivial destruction, so arena
release and whole-patch reconstruction do not need destructor bookkeeping.
Changing alternatives explicitly ends the previous payload lifetime. Serialized
EVAL metadata accesses only each initialized field, not neighboring bytes.

## Limits

Unrepaired CPU assumptions remain: native public/internal ray and hit overlays,
filter/user-geometry callback packet views, incompatible intersector dispatch
function-pointer types, the intersection/occlusion argument overlay, and SIMD
union/reference views. GCC warnings do not diagnose all of these. Forwarding,
nested instances, other geometry/ISA/platform paths and full SYCL compilation
need separate validation. The bbox fix uses the existing device-visible typed
value conversion, but a CPU representation check is not SYCL runtime coverage.
Do not remove default no-strict-aliasing flags on the strength of this tested
slice. Dispatch/downcast reports in upstream #635 and LTO/ODR reports in #481
are separate UB categories, not proof supplied by this warning gate.
