<p align="center">
  <img src="./docs/images/rtm_banner.jpg" alt="Realtime Math" width="720" />
</p>

[![CLA assistant](https://cla-assistant.io/readme/badge/nfrechette/rtm)](https://cla-assistant.io/nfrechette/rtm)
[![All Contributors](https://img.shields.io/github/all-contributors/nfrechette/rtm)](CONTRIBUTORS.md)
[![Build status](https://github.com/nfrechette/rtm/actions/workflows/build_push.yml/badge.svg)](https://github.com/nfrechette/rtm/actions/workflows/build_push.yml)
[![Sonar Status](https://sonarcloud.io/api/project_badges/measure?project=nfrechette_rtm&metric=alert_status)](https://sonarcloud.io/dashboard?id=nfrechette_rtm)
[![GitHub release](https://img.shields.io/github/release/nfrechette/rtm.svg)](https://github.com/nfrechette/rtm/releases)
[![Documentation](https://img.shields.io/badge/docs-API%20reference-blue)](https://nfrechette.github.io/rtm/)
[![GitHub license](https://img.shields.io/badge/license-MIT-blue.svg)](https://raw.githubusercontent.com/nfrechette/rtm/master/LICENSE)
[![Conan](https://img.shields.io/conan/v/rtm)](https://conan.io/center/recipes/rtm)
[![Discord](https://img.shields.io/discord/691048241864769647?label=discord)](https://discord.gg/UERt4bS)

# Realtime Math

This library is geared towards realtime applications that require their math to be as fast as possible. Much care was taken to maximize inlining opportunities and for code generation to be optimal when a function isn't inlined by passing values in registers whenever possible. It contains 3D and 4D arithmetic commonly used in video games and realtime applications.

It offers an alternative to [GLM](https://github.com/g-truc/glm) and [DirectX Math](https://github.com/Microsoft/DirectXMath). See [here](https://nfrechette.github.io/2019/01/19/introducing_realtime_math/) for a comparison with similar libraries.

## Documentation

The [documentation site](https://nfrechette.github.io/rtm/) has the guides and the API reference of each public header. The site has one version for the `develop` branch and one version for each new release.

The blog series [Representing Affine Transforms](https://nfrechette.github.io/2026/11/07/transforms_toc/) explains the transform types of RTM (VQ, VQS, VQV, VQM, and the affine matrix) and helps you to select one.

## Philosophy

Much thought was put into designing the library for it to be as flexible and powerful as possible. To this end, the following decisions were made:

*  The library consists of **100% C++11** header files and is thus easy to integrate in any project
*  The interface follows C-style conventions to ensure optimal code generation
*  Both *float32* and *float64* arithmetic are supported
*  Row vectors are used
*  See [here](./docs/api_conventions.md) for more details

## Supported platforms

Continuous integration tests a variety of platforms and configurations but it generally runs as-is anywhere where C++11 (or later) is supported. CI currently tests:

*  Windows VS2022: x86, x64, ARM64, ARM64EC
*  Windows VS2026: x86, x64, ARM64, ARM64EC
*  Windows MinGW-w64 GCC (MSYS2): x86, x64
*  Windows MinGW-w64 Clang (MSYS2): x64
*  Linux GCC 14+: x86, x64, ARMv7, ARM64
*  Linux Clang 22+: x86, x64, ARMv7, ARM64
*  OS X XCode 16+: ARM64
*  Emscripten 6.0.11: WASM (with and without SIMD)

RISC-V/riscv64 currently uses the generic scalar path and does not enable SSE/AVX/NEON intrinsics. Native `make.py -cpu riscv64` builds are supported on Linux `riscv64` hosts; cross-compilation should be performed with CMake and a proper RISC-V toolchain file.

Each releases is also manually tested on iOS and Android.

## Getting started

This library is **100%** headers as such you just need to include them in your own project to start using it. However, if you wish to run the unit tests or to contribute to RTM head on over to the [getting started](./docs/getting_started.md) section in order to setup your environment and make sure to check out the [contributing guidelines](CONTRIBUTING.md).

You can install `rtm` with [Conan](https://conan.io/center/recipes/rtm).

## External dependencies

You don't need anything else to get started: everything is self contained.
See [here](./external) for details.

## License, copyright, and code of conduct

This project uses the [MIT license](LICENSE).

Copyright (c) 2018 Nicholas Frechette & Realtime Math contributors

This project was started from the math code found in the [Animation Compression Library](https://github.com/nfrechette/acl) v1.1.0 and it retains the copyright of the original contributors.

Please note that this project is released with a [Contributor Code of Conduct](CODE_OF_CONDUCT.md). By participating in this project you agree to abide by its terms.

## Contributors

See [CONTRIBUTORS.md](CONTRIBUTORS.md) for the list of people who contributed to this project.

This project follows the [all-contributors](https://github.com/all-contributors/all-contributors) specification. Contributions of any kind are welcome.
