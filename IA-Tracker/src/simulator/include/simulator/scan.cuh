/* @author: YueLin */

#ifndef cudaKernelFunction
#define cudaKernelFunction _call

#include <cuda_runtime.h>

__global__ void kernel(float* __restrict__ scan,
                       int x, int y, double yaw,
                       int xt, int yt, int radius,
                       const float* __restrict__ map,
                       const int width, const int height,
                       const int num, const double resolution);

void _call(const int block, 
           const int threads,
           float* scan, float* map,
           const int width, const int height,
           const int num, const double resolution,
           const int x, const int y, const double yaw,
           const int xt, const int yt, const int radius);

#endif
