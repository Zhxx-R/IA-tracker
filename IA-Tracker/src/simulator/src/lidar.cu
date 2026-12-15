/* @author: YueLin */

#include "simulator/angle.h"
#include "simulator/scan.cuh"

__device__ int sgn(const double n)
{
    return (n > 0) - (n < 0);
}

__host__ __device__ int square(const int n)
{
    return n * n;
}

__device__ bool occupancy(const int x, const int y, 
                          const int x0, const int y0, 
                          const int w0, const int r2,
                          const float* __restrict__ arr)
{
    return arr[x + y * w0] <= 0 || square(x - x0) + square(y - y0) <= r2;
}

__global__ void kernel(float* __restrict__ scan,
                       int x, int y, double yaw,
                       int xt, int yt, int radius,
                       const float* __restrict__ map,
                       const int width, const int height,
                       const int num, const double resolution)
{
    const int index = blockIdx.x * blockDim.x + threadIdx.x;
    if(index < num)
    {
        if(map[y * width + x] <= 0)
        {
            scan[index] = 0;
        }
        else
        {
            yaw += 2 * PI * index / num;
            const double sine = sin(yaw), cosine = cos(yaw);
            const int sx = sgn(cosine), sy = sgn(sine);
            double tx = INFINITY, ty = INFINITY;
            double dx = 0, dy = 0;

            if(sy) {ty = 0.5 / abs(sine); dy = ty + ty;}
            if(sx) {tx = 0.5 / abs(cosine); dx = tx + tx;}
            while(true)
            {
                if(tx < ty)
                {
                    x += sx; tx += dx;
                    if(x < 0 || x >= width)
                    {
                        scan[index] = INFINITY; break;
                    }
                    if(occupancy(x, y, xt, yt, width, radius, map))
                    {
                        scan[index] = tx * resolution; break;
                    }
                }
                else
                {
                    y += sy; ty += dy;
                    if(y < 0 || y >= height)
                    {
                        scan[index] = INFINITY; break;
                    }
                    if(occupancy(x, y, xt, yt, width, radius, map))
                    {
                        scan[index] = ty * resolution; break;
                    }
                }
            }
        }
    }
}

void _call(const int block, 
           const int threads,
           float* scan, float* map,
           const int width, const int height,
           const int num, const double resolution,
           const int x, const int y, const double yaw,
           const int xt, const int yt, const int radius)
{
    kernel<<<block, threads>>>(
        scan, x, y, yaw, xt, yt, square(radius), 
        map, width, height, num, resolution
    );
}
