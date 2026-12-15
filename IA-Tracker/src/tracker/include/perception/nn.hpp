/* @author: YueLin */

#pragma once

#include <vector>

#include "NvInfer.h"
#include "cuda_runtime_api.h"
#include "opencv2/opencv.hpp"

#define setInputOutputType(input, output)                                      \
public: output inference(const input& data)                                    \
{                                                                              \
    preprocess(data);                                                          \
    NeuralNetwork::inference();                                                \
    return decode();                                                           \
}                                                                              \
private: void preprocess(input); output decode()

namespace ia
{
    class NeuralNetwork
    {
        /* Model parameters */
        protected:
            char* name;
            int length[2];
            cv::Size shape;
        
        /* For TensorRT inference */
        protected:
            int in, out;
            void* buffers[2];
            cudaStream_t stream;
            float *input, *output;
            nvinfer1::IExecutionContext* context;
        
        public:
            virtual ~NeuralNetwork();
            NeuralNetwork() = default;

        protected:
            void malloc();
            void inference();
            void init(std::string& path);
            virtual void warmup() {}
    };
}
