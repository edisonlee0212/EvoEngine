# Hošek–Wilkie sky model

The five ArHosek source and data files come unchanged from
[PBRT v4, commit 20e41fd8](https://github.com/mmp/pbrt-v4/tree/20e41fd83789f12550e2c31b2047898c9e20e46c/src/ext/skymodel).
Their BSD 3-clause notice is in LICENSE.txt and in the source files.

[PBRT makesky](https://github.com/mmp/pbrt-v4/blob/20e41fd83789f12550e2c31b2047898c9e20e46c/src/pbrt/cmd/imgtool.cpp#L323-L407)
provides the spectral sampling convention. The CIE 1931 curves used to compute
the weights in HosekSky.cpp come from [spectrum.cpp](https://github.com/mmp/pbrt-v4/blob/20e41fd83789f12550e2c31b2047898c9e20e46c/src/pbrt/util/spectrum.cpp).
See LICENSE-pbrt.txt for the PBRT license. EvoEngine uses linear sRGB primaries
and separate angular tables for atmospheric scattering and the solar disk.
