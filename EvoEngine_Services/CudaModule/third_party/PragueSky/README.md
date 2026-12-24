# Prague Sky Model

Unmodified PragueSkyModel.cpp, PragueSkyModel.h and LICENSE.txt from
https://github.com/PetrVevoda/pragueskymodel/tree/2385c912e9051c1258013ff8c3ce2e19e10fb917
(Copyright 2022 Charles University, Apache 2.0). The linear RGB weights in
src/PragueSky.cpp follow the spectral conversion in PragueSkyModelTest.h,
with the same normalization as the engine's MakeSky option.

The separate ground dataset is available at https://zenodo.org/records/19140728
as PragueSkyModelDatasetGround.dat (MD5 953864f62c9434269b7f909cdff6c7cd).
Download it to out/prague/ before installation or set EVOENGINE_PRAGUE_DATASET
to the file. The engine uses the ground-level daylight model without polarisation.
