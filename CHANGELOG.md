# Significant changes per release

## 2.5.0

### Breaking changes

*  Remove the deprecated qv, qvs, and qvv names: the types, the functions, matrix_from_qv, matrix_from_qvs, matrix_from_qvv, the `_arg` types, related_types::qv, related_types::qvs, related_types::qvv, and the headers rtm/qvf.h, rtm/qvd.h, rtm/qvsf.h, rtm/qvsd.h, rtm/qvvf.h, and rtm/qvvd.h. Use the vq, vqs, and vqv names
*  rtm/matrix3x4f.h and rtm/matrix3x4d.h do not include rtm/qvsf.h and rtm/qvsd.h. They include rtm/vqsf.h and rtm/vqsd.h
*  Remove the workarounds for VS2015 and VS2017 compiler bugs. With MSVC, RTM needs VS2019 or later and shows a warning message for an older version

### Changes in behavior

*  `vqs_slerp` interpolates the scale with eerp instead of lerp, to match `vqv_slerp` and `vqm_slerp`. If the two scales have a different sign or if one scale is zero, it uses lerp for the scale. `vqs_lerp` does not change
*  The default threshold of `vector_normalize`, `vector_normalize2`, `vector_normalize3`, `matrix_inverse`, `vqs_inverse`, `vqm_inverse`, `vqv_inverse_mul_point3`, `vqv_mul_inverse`, `vqv_inverse_mul`, and `vqv_inverse` is the smallest normal value (`std::numeric_limits<T>::min()`) and not 1.0E-8. The new value prevents a division by zero and by a denormal value. Thus a very short vector, a matrix with a small determinant, and a small scale can give a result where previous versions gave the fallback. To keep the previous behavior, give 1.0E-8 as the threshold
*  The fallback overloads of `vector_normalize`, `vector_normalize2`, `vector_normalize3`, and `matrix_inverse` use the fallback when the value is equal to the threshold, as `vqs_inverse` and the `vqv` functions do. Thus a threshold of zero gives an exact test for zero
*  The threshold of `vector_normalize`, `vector_normalize2`, and `vector_normalize3` applies to the squared length, as in previous versions. The previous comments said that it applies to the length
*  The documentation gives the quaternion basis: the Hamilton rule, the bivector basis (e32, e13, e21), and the rotation direction. The behavior does not change. The previous comments said that [xyz] is the real part and [w] is the imaginary part. [w] is the scalar (real) part
*  The comments of `quat_from_euler` give the correct axes: the pitch is around -Y and the roll is around -X. The previous comments said +Y and +X. The behavior does not change
*  On ARM64, the float64 results of `scalar_exp` and `vector_exp` can differ by 2 ulp from the other code paths. The 2.4.0 notes said that only the last bit can differ. The behavior does not change
*  The documentation explains floating point contraction (docs/api_conventions.md). With GCC, the headers do not disable contraction: GCC uses `-ffp-contract=fast` by default in C++ and merges the operations of the inlined functions, and a pragma with other optimization options stops GCC from inlining the functions. To get the same results on all the targets with GCC, compile with `-ffp-contract=off`
*  `vector_min`, `vector_max`, `scalar_min`, and `scalar_max` give the same result on all the code paths: `rhs < lhs ? rhs : lhs` for the minimum and `lhs < rhs ? rhs : lhs` for the maximum, as `std::min` and `std::max`. When the inputs are equal (for example +0.0 and -0.0) or when one of them is NaN, the result is `lhs`. Previously, SSE2 returned `rhs` and NEON returned NaN. On NEON, the minimum and the maximum use a compare and a select (two instructions) instead of one instruction
*  `vector_clamp` and `scalar_clamp` compute `min(max(input, min_value), max_value)` on all the code paths: when the input is NaN, the result is NaN. Previously, `vector_clamp` computed `min(max_value, max(min_value, input))` and the result depended on the code path
*  `vector_get_min_component` and `vector_get_max_component` compare the components in the same order on all the code paths: `min(min(x, z), min(y, w))`. The result for NaN and for +0.0 and -0.0 does not depend on the code path
*  `vector_sign(-0.0)` returns 1.0 and `vector_sign(NaN)` returns -1.0 on all the code paths, as the documentation says (`input >= 0.0 ? 1.0 : -1.0`). Previously, SSE2 and WASM copied the sign bit and returned -1.0 for -0.0

### Deprecations

*  Deprecate `vqv_inverse`: a VQV transform cannot hold the inverse of a non-uniform scale, thus the result is incorrect for a point and for a multiplication. Use `vqv_inverse_mul_point3`, `vqv_mul_inverse`, or `vqv_inverse_mul`. To be removed in 2.6
*  Deprecate `vqv_mul_no_scale`, `vqv_mul_point3_no_scale`, `vqv_inverse_no_scale`, `vqv_lerp_no_scale`, and `vqv_slerp_no_scale`: to ignore the scale, use a VQ transform and `vq_mul`, `vq_mul_point3`, `vq_inverse`, `vq_lerp`, or `vq_slerp`. To be removed in 2.6
*  Deprecate `vqs_mul_no_scale`, `vqs_mul_point3_no_scale`, `vqs_inverse_no_scale`, `vqs_lerp_no_scale`, and `vqs_slerp_no_scale`: to ignore the scale, use a VQ transform and `vq_mul`, `vq_mul_point3`, `vq_inverse`, `vq_lerp`, or `vq_slerp`. To be removed in 2.6

### New features

*  Add x64 and x86 FMA support (`RTM_FMA_INTRINSICS`): detect FMA from `__FMA__` (GCC and Clang) or `RTM_COMPILER_MSVC` with `__AVX2__` (MSVC), and use FMA instructions in `vector_mul_add`, `vector_neg_mul_sub`, `scalar_mul_add`, `scalar_neg_mul_sub`, `quat_lerp`, `vector_exp`, `vector_log`, and the float32 trigonometric polynomials. `scalar_neg_mul_sub(float, ...)` and `scalar_neg_mul_sub(double, ...)` are no longer `constexpr`
*  Add `vqv_inverse_mul_point3(point, vqv)`: it multiplies a point with the inverse of a VQV transform. The result is exact, also with a non-uniform scale
*  Add `vqv_mul_inverse(lhs, rhs)`: it computes lhs * inverse(rhs). When the scales are positive, `vqv_mul(vqv_mul_inverse(lhs, rhs), rhs)` is equal to lhs
*  Add `vqv_inverse_mul(lhs, rhs)`: it computes inverse(lhs) * rhs. When the scales are positive, `vqv_mul(lhs, vqv_inverse_mul(lhs, rhs))` is equal to rhs. The result does not change when the origin of the world moves
*  The three functions compute the inverse when they need it and do not store it. An overload of each function takes a fallback scale and a threshold
*  Add Linux ARMv7 cross compilation to `make.py` with GCC and Clang, `qemu-arm` runs the unit tests
*  Add MinGW-w64 to `make.py` with `-compiler mingw`: the GCC or Clang of the MinGW environment in the `PATH` compiles the code, with the Ninja generator. CI builds and tests MinGW-w64 GCC (x86, x64) and Clang (x64) in MSYS2
*  CI builds the unit tests for Android (ARMv7, ARM64) with the NDK for each pull request. CI does not run them: the runner has no Android device
*  Add `vector_pack_half(input, output)` and `vector_unpack_half(input)` in rtm/packing/vector4f.h: they convert between a `vector4f` and four half-precision (IEEE 754 binary16) values. The pack rounds to the nearest value, ties to even. They use F16C on x64 and x86 when it is enabled, the NEON conversions on ARM64, and integer SIMD code on SSE2 and WASM
*  With `-avx2`, `make.py` also enables F16C (`-mf16c`) on GCC and Clang
*  Add unit tests that measure the error of `scalar_exp`, `scalar_log`, `vector_exp`, and `vector_log` in ulp: 1 ulp for float32 and 2 ulp for float64. The tests compile the scalar code path in the same executable and compare each result of the SIMD code path with it. The tests also check that `quat_normalize_deterministic` gives the same result on all the code paths
*  The same unit tests measure the error of the scalar and vector `sqrt`, `reciprocal`, and `sqrt_reciprocal` (0, 0, and 1 ulp), and of the float32 `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, and `atan2`. The float32 trigonometric functions use polynomial approximations with an absolute error: below 1.0, the tests measure the error in units of epsilon. The largest errors are 2 (`sin`), 3 (`cos`, `asin`, `acos`), 5 (`atan`, `atan2`), and 25 (`tan`). The tests use the range [-2pi, 2pi] for `sin` and `cos`, and [-1.5, 1.5] for `tan`
*  The same unit tests measure the vector functions `vector_dot`, `vector_dot3`, `vector_dot2`, `vector_length*`, `vector_length_squared*`, `vector_length_reciprocal*`, `vector_normalize*`, `vector_distance3`, `vector_cross3`, `vector_mul_add`, `vector_neg_mul_sub`, and `vector_lerp`, and the quaternion functions `quat_mul`, `quat_mul_vector3`, `quat_normalize`, `quat_dot`, `quat_length*`, `quat_lerp`, `quat_slerp`, `quat_from_euler`, `quat_get_angle`, `quat_rotation_log`, `quat_rotation_exp`, `quat_from_matrix`, `quat_ensure_positive_w`, and `quat_from_positive_w`, for float32 and float64. When the terms of a function cancel (for example a dot product), the tests measure the error in ulp of the sum of the absolute values of the terms. The largest errors are between 1 and 4.5 of these units. The tests also compare the `_as_scalar` variants and the scalar functions with the vector functions, and check that `vector_sincos` and `scalar_sincos` give the same results as the sin and cos functions
*  Add unit tests that check that about 70 vector, scalar, and mask functions give the same bits on all the code paths: the arithmetic, the rounding, the comparisons, the `all`/`any` functions, the mask functions, `select`, the loads and the stores, and the component functions. The inputs include NaN, infinity, +0.0 and -0.0, denormal values, and halves
*  Add unit tests that compare the matrix and transform functions with the scalar code path: `matrix_mul`, `matrix_mul_vector3`, `matrix_mul_point3`, `matrix_mul_vector`, `matrix_transpose`, `matrix_inverse`, and `matrix_determinant` for the 3x3, 3x4, and 4x4 matrices, and `vq_mul`, `vq_mul_point3`, `vq_inverse`, `vqs_mul`, `vqs_mul_point3`, `vqs_inverse`, `vqv_mul`, `vqv_mul_point3`, `vqv_mul_inverse`, `vqv_inverse_mul`, and `vqv_inverse_mul_point3`. The transposes give the same bits on all the code paths. The other functions differ by at most 9 ulp of the size of their terms

### Fixes

*  Work around an MSVC optimizer bug (VS2019, VS2022, and VS2026 up to 18.2) in the float32 `vector_load1`, `vector_load2`, and `vector_load3`: when the code also loaded 16 bytes from the same address, MSVC replaced `_mm_load_ss` and `_mm_load_sd` with that load, and the [yzw], [zw], or [w] components were not zero. With MSVC before VS2026 18.6, these functions now use an integer load and `_mm_loadl_pd` into a zero vector
*  Fix float32 `vector_acos(-0.0)` with SSE2 and WASM: the result was -pi/2 and is now pi/2
*  Fix `quat_ensure_positive_w` without SIMD when [w] is -0.0: the function now tests the sign bit of [w] as the SSE2, WASM, and NEON code paths do. The previous code returned the input, and the SIMD code paths returned the negated input
*  Disable floating point contraction in the headers with Clang. `float_control(precise, on)` does not disable it: Clang merged a multiply and an add into one FMA instruction in the scalar code, for example on ARM64 and with `-mfma`. Thus the scalar code path gave different results on different targets. Clang ignores `float_control` on some targets (for example ARMv7 and WASM), thus the headers disable contraction only on x86, x64, AArch64 (Clang 16+, Apple Clang 15+), and RISC-V (Clang 18+). With `-ffp-contract=fast`, LLVM Clang ignores the pragma: use `-ffp-contract=fast-honor-pragmas`
*  Fix `make.py -compiler android` on Linux: `make.py` stopped with "Unknown compiler: android" before it used the toolchain file of the NDK. Android builds on OS X were not affected
*  Fix the unit tests on macOS with the Xcode generator (`make.py -compiler osx`) on ARM64: CTest found no tests and passed. Xcode signs the executable after the post-build commands, and the OS stopped the executable when the Catch2 test discovery ran it. Thus macOS CI did not run the unit tests. Xcode does not sign the unit test executable now: the linker signs it ad hoc
*  Fix `scalar_exp` and `vector_exp` without SIMD on 32-bit x86 with x87 (for example GCC with `-m32`). The x87 registers keep more precision than float32 and float64, thus the result had an error of up to a factor of sqrt(2)

## 2.4.0

### Breaking changes

*  Remove the deprecated `float_traits` type: use `related_types`
*  Remove the deprecated implicit coercion to `scalarf`, `scalard`, `vector4f`, and `vector4d`: use the functions with the `as_scalar` and `as_vector` suffixes
*  Code that forward declares struct qvf, qvd, qvsf, qvsd, qvvf, or qvvd does not compile: include rtm/fwd.h instead

### Changes in behavior

*  Symmetric and banker's rounding keep the sign of the input as std::round and std::nearbyint do, for example round(-0.0) = -0.0
*  Use a float64 default threshold in quat_near_identity (double): 2.82729655E-7 rad (an error of 1.0E-14 on [w]) replaces the float32 value of 0.00284714461 rad. To keep the previous behavior, give 0.00284714461 as the threshold
*  `vqv_slerp` and the deprecated `qvv_slerp` interpolate the scale with eerp instead of lerp. If the two scales of a component have a different sign or if one scale is zero, they use lerp for that component. `vqv_lerp` does not change
*  Use FMA on ARM64 for float64 multiply-add and quaternion multiplication, as float32 does: the results can differ in the last bits

### Deprecations

*  Rename qvf and qvd to vqf and vqd, and the qv functions to vq: the name follows the order of operations (rotation, then translation). The new headers are rtm/vqf.h and rtm/vqd.h
*  Rename qvsf and qvsd to vqsf and vqsd, and the qvs functions to vqs. The new headers are rtm/vqsf.h and rtm/vqsd.h
*  Rename qvvf and qvvd to vqvf and vqvd, and the qvv functions to vqv. The new headers are rtm/vqvf.h and rtm/vqvd.h
*  Deprecate the qv, qvs, and qvv names: the types, the functions, matrix_from_qv, matrix_from_qvs, matrix_from_qvv, the `_arg` types, related_types::qv, related_types::qvs, related_types::qvv, and the headers rtm/qvf.h, rtm/qvd.h, rtm/qvsf.h, rtm/qvsd.h, rtm/qvvf.h, and rtm/qvvd.h. Use the vq, vqs, and vqv names. To be removed in 2.5

### New features

*  Add the VQM transform type, `vqmf` and `vqmd`: a rotation quaternion, a translation, and a 3x3 scale/shear matrix. Unlike VQV, VQM can hold shear and forms a group. Include `rtm/vqmf.h` or `rtm/vqmd.h`. `rtm/types.h` declares `vqmf` and `vqmd`, `rtm/type_traits.h` adds `related_types::vqm`, and the functions take the `vqmf_arg` and `vqmd_arg` types, with the same choices as the 3x4 matrices
*  `vqm_from_matrix` finds the rotation with the Gram-Schmidt process, and the scale/shear part contains the reflection, if any. `vqm_slerp` interpolates the scale (the diagonal of the scale/shear part) with eerp and the remaining shear with lerp. `vqm_lerp` interpolates the scale/shear part with lerp. A `vqm_inverse` overload takes a fallback scale
*  A VQM uses 4 registers (64 bytes for vqmf): the [w] lanes of the translation and of the first two rows hold the third row of the scale/shear part. Use the vqm accessors, not the members
*  A VQM stores a flag in the m22 slot when the scale/shear part is exactly the identity: a quiet NaN with a fixed payload. `vqm_identity`, `vqm_set`, `vqm_set_scale`, and `vqm_set_scale_shear` set the flag. `vqm_mul`, `vqm_mul_point3`, `vqm_mul_vector3`, `vqm_inverse`, `vqm_lerp`, and `vqm_slerp` then skip the scale/shear part, and keep the flag when the result has the identity scale/shear part. When the scale/shear part of the second input of `vqm_mul` is the identity, the result has the exact scale/shear part of the first input
*  Add `scalar_exp`, `scalar_log`, `vector_exp`, and `vector_log` for float32 and float64. All the code paths use the same approximations (Cephes): for the same input, the scalar and the vector functions give the same result, and the result does not depend on the C runtime library. The results can differ in the last bit on ARM because the code uses FMA there. The largest error that we measured is 1 ulp for float32 and 2 ulp for float64
*  Add `scalar_eerp` and `vector_eerp` for float32 and float64: the exponential interpolation `start * (end / start)^alpha`
*  Add `quat_add`, `quat_select`, and the `quat_mul` overloads that multiply a quaternion by a scalar
*  Add `mask_true`, `mask_false`, and `mask_not`
*  Add `vector_not_equal`, `vector_any_not_equal`, and `vector_all_not_equal`, with their 2 and 3 component variants
*  Add `vector_distance_squared3`
*  Add the transpose macros `RTM_MATRIXF_TRANSPOSE_2X2`, `RTM_MATRIXD_TRANSPOSE_2X2`, `RTM_MATRIXD_TRANSPOSE_3X4`, `RTM_MATRIXD_TRANSPOSE_4X3`, and `RTM_MATRIXD_TRANSPOSE_4X4`
*  Add `rtm/config.h`: the header lists and documents the macros that configure RTM
*  Add `RTM_NO_BIT_CAST` to not use `std::bit_cast` with C++20 and later. RTM also defines it when the `<bit>` header is not available
*  Add the `RTM_NO_DISCARD` macro: it is `[[nodiscard]]` with C++17 and later, and empty with an earlier version. All the public functions that return a value use it. With C++17 and later, the compiler gives a warning when the caller does not use the return value. To use a different attribute, or none, define `RTM_NO_DISCARD` before you include RTM
*  Add an API reference site: Doxygen reads the `///` comments, and MkDocs makes the site for develop and for each release

### Platforms and tools

*  Add support for WebAssembly SIMD128: compile with `-msimd128` to enable it, RTM then defines `RTM_WASM128_INTRINSICS`
*  Add support for ARM64EC with MSVC: RTM defines `RTM_ARCH_ARM64` and uses the ARM64 NEON code path, and `make.py` adds `-cpu arm64ec`
*  Add support for VS2026: add `vs2026` and `vs2026-clang` to `make.py` and add `RTM_COMPILER_MSVC_2026`
*  Use `__vectorcall` with Clang on Windows, as with MSVC
*  Add GCC 14, GCC 15, and Clang 19 to 23 to `make.py`
*  Add support for native ARMv7 builds on Linux to `make.py`
*  Add support for Android builds on OS X and Linux to `make.py`: the build uses the CMake toolchain of the NDK and `-unit_test` runs the unit tests on the device with `adb`
*  Compile the Emscripten unit tests with WebAssembly SIMD by default in `make.py`, use `-nosimd` for the scalar code path
*  Add the `-analyze` action to `make.py` to run the clang static analyzer on the public headers
*  Update Google Benchmark to 1.9.5

### Fixes

*  Disable fast math with `float_control` pragma under Clang where the target supports it
*  Fix symmetric rounding for values near 0.5 and for odd values above 2^23 (float32) or 2^52 (float64) on all code paths, for example round(0.49999997) = 0.0
*  Fix float64 floor, ceil, and symmetric rounding for values between 2^31 and 2^52 with SSE2 without SSE4
*  Fix floor and ceil with SSE2 without SSE4 to keep the sign of a zero result, as the other code paths do
*  Fix float32 banker's rounding for values of 2^31 and larger without SIMD
*  Fix compilation errors with GCC on ARMv7 in vector floor, vector ceil, and the 2x2 transpose macro
*  Fix vector floor and ceil on ARMv7 to keep the sign of a zero result, as the other code paths do
*  Fix `quat_slerp` when the two quaternions are equal or nearly equal: the result was NaN. When the angle is near zero, the function uses the weights (1.0 - alpha) and alpha
*  Fix quat_mul (quatd, scalard) with SSE2: the function used lane 1 of the scalar to multiply [y] and [w]
*  Fix the argument type of the second input of vq_slerp, vqs_lerp, vqs_lerp_no_scale, vqs_slerp, quat_slerp (double), and vector_neg_mul_sub (vector4d, scalard)
*  Fix vector_cast and quat_cast (float64 to float32) with SSE2 and MSVC 19.34 to 19.44: when [xy] and [zw] are the same constant, the compiler sets [zw] to 0
*  Fix vector_atan2 (vector4d) with SSE2 and MSVC 19.51 for x64: the compiler uses the [xy] result for [zw]
*  Fix vector_mix and matrix_from_scale with MSVC 19.44 and 19.51 for x86 with AVX: when the mix takes only [x] from a zero input, the compiler removes the blend
*  Fix an internal compiler error with MSVC 19.44 for arm64 in some functions that call quat_set_w (quatd, double)
*  Detect the C++ version from `_MSVC_LANG` first with MSVC: by default, MSVC sets `__cplusplus` to an old value

### Performance and accuracy

*  Use float64 SIMD on ARM64: vector4d, quatd, mask4d, and mask4q are now two 2-lane registers, as with SSE2
*  Optimize many float64 functions with SSE2, vector_mix with SSE2 and NEON, the unaligned loads and stores, and vector_cross3 with NEON
*  Add the SSE4 code path to vector4d ceil
*  Use the ARM64 round instruction (half away from zero) for vector and scalar symmetric rounding
*  Pass vqd and vqsd by register on ARM64
*  Pass vqvd, matrix3x3d, matrix3x4d, and matrix4x4d by reference on ARM64 to remove a copy to the stack
*  Pass the third vector4d, quatd, mask4d, and mask4q argument by register with `__vectorcall`
*  Pass the vqd or vqsd of vq_mul_point3, vqs_mul_point3, and vqs_mul_point3_no_scale by register with `__vectorcall`
*  Pass the vector4d of matrix_set_axis (double) by register with `__vectorcall` and on ARM64
*  Pass the vector4d of vqv_inverse (double) and qvv_inverse (double) by register with `__vectorcall`
*  Use the type arg aliases in the casts from double to float types
*  Use a square root and a division instead of the reciprocal square root estimate in float32 quat_normalize and quat_lerp with SSE2: the results are more accurate and do not change between Intel and AMD CPUs
*  Use a division instead of the reciprocal estimate in vector_reciprocal on ARMv7: the results are more accurate
*  Use a square root instead of two reciprocals in quat_from_matrix
*  Divide by the length instead of a multiplication by the reciprocal length to normalize float32 vectors and quaternions with SSE2 and WebAssembly SIMD: the code is faster and more accurate. This applies to vector_normalize, vector_normalize2, vector_normalize3, quat_normalize, quat_lerp, quat_to_axis_angle, quat_get_axis, and the functions that call them
*  Divide by the sine of the half angle instead of a multiplication by its reciprocal in float32 quat_slerp with SSE2 and WebAssembly SIMD
*  Multiply by the reciprocal length instead of two vector divisions in float64 quat_normalize: the code is faster
*  Use one division instead of a reciprocal and a multiplication to scale the result of quat_rotation_log
*  Compute sin(half angle) in `quat_slerp` as sqrt((1 - cos) * (1 + cos)) instead of sqrt(1 - cos^2): the result is more accurate for small angles. For example, the float32 error for an angle of 0.0336 rad is 1.0E-7 instead of 3.0E-5
*  Replicate a lane with one NEON dup instruction in float32 vector_dup_x/y/z/w and when vector_mix uses the same lane four times: on ARMv7, GCC previously moved the lane through a general purpose register or used a table lookup (vtbl)

## 2.3.1

*  Fix missing macro error when deprecation is disabled

## 2.3.0

*  Added missing 2D/4D variants of some vector arithmetic
*  Added support for Windows min/max macros
*  Added vector_get_component/vector_set_component
*  Added matrix_get_axis/matrix_set_axis and component versions
*  Added qv/qvs/qvv from matrix
*  Improved type traits
*  Improved code generation for float64 types
*  Added camera related matrix utilities
*  Deprecated scalar/vector coersion for some arithmetic functions in favor of `as_scalar` and `as_vector` suffixes
*  Other improvements and cleanup

## 2.2.1

*  Fix matrix 4x4 multiplication and add unit tests

## 2.2.0

*  Added support for Clang 15
*  Added support for GCC 12 and 13
*  Added support for XCode 14
*  Added support for VS2022
*  CI now uses docker where possible
*  Updated Catch2 to 2.13.7
*  Tons of static analysis fixes and polish
*  Added new QV transform type
*  Added new QVS transform type
*  Tons of new minor additions
*  Tons of optimizations, especially on ARM64
*  Many other improvements and cleanup

## 2.1.5

*  Force macro expansion in version namespace identifier

## 2.1.4

*  Add support for clang 12, 13, and 14
*  Add support for GCC 11
*  Add support for XCode 12 and 13
*  Add support for Arm64 development on OS X and Linux
*  Misc CI improvements

## 2.1.3

*  Add versioned namespace to allow multiple versions to coexist within a binary

## 2.1.2

*  Fix MSVC/clang static analysis warnings
*  Improve MSVC ARM64 intrinsic support detection

## 2.1.1

*  Avoid enabling NEON when just `__arm__` is present

## 2.1.0

*  Force inlined most functions to improve MSVC code generation
*  Migrated from Travis to GitHub Actions
*  Added support for clang 11
*  Lots of minor additions, fixes, and improvements

## 2.0.0

*  Added support for GCC10, clang8, clang9, clang10, VS 2019 clang, and emscripten
*  Added a lot of matrix math
*  Added trigonometric functions (scalar and vector)
*  Angle types have been removed
*  Lots of optimizations and improvements
*  Tons of cleanup to ensure a consistent API

## 1.1.0

*  Added support for Windows ARM64
*  Added support for VS2019, GCC9, clang7, and Xcode 11
*  Added support for Intel FMA and ARM64 FMA
*  Many optimizations, minor fixes, and cleanup

## 1.0.0

Initial release migrating and improving the code from the Animation Compression Library.

