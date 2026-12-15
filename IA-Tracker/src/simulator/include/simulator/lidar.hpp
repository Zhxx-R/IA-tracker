/* @author: YueLin */

#pragma once

#include <vector>

#include "simulator/map.hpp"
#include "simulator/scan.cuh"

namespace simulator
{
    class LiDAR
    {
        private:
            int num;
            double length;
            RandomMap* map;
            float* esdf = nullptr;
            float* distance = nullptr;
            std::vector<float> ranges;

        public:
            ~LiDAR()
            {
                if(esdf) cudaFree(esdf);
                if(distance) cudaFree(distance);
            }

            LiDAR(RandomMap* world, int n): num(n), map(world), ranges(n)
            {
                size_t size = world->cols() * world->rows() * sizeof(float);
                cudaMalloc(&esdf, size);
                cudaMalloc(&distance, n * sizeof(float));
                cudaMemcpy(esdf, world->ptr(), size, cudaMemcpyHostToDevice);
            }
            
            std::vector<float> scan(const Eigen::Vector3d& pose,
                                    const Eigen::Vector3d& target)
            {
                const cv::Point point[] = {
                    map->index(pose.x(), pose.y()),
                    map->index(target.x(), target.y())
                };
                cudaKernelFunction(
                    (num + 0xFF) / 0x100, 0x100, 
                    distance, esdf, map->cols(), map->rows(),
                    num, map->resolution, point->x, point->y,
                    pose.z(), (point + 1)->x, (point + 1)->y,
                    std::ceil(target.z() / map->resolution)
                );
                cudaDeviceSynchronize();
                cudaMemcpy(
                    ranges.data(), distance, 
                    num * sizeof(float), cudaMemcpyDeviceToHost
                );
                return ranges;
            }
    };
}
