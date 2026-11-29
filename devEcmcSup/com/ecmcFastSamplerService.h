#ifndef ECMC_FAST_SAMPLER_SERVICE_H
#define ECMC_FAST_SAMPLER_SERVICE_H
#include <cstddef>
#include <cstdint>
#include "ecmcFastSamplerRuntime.h"

using ecmcSamplerRuntime = ecmcFastSamplerRuntime<65536>;
int ecmcFastSamplerPortStart();
void ecmcFastSamplerRuntimeOpen();
void ecmcFastSamplerRuntimeClose();
extern ecmcSamplerRuntime ecmcSampler;
#endif
