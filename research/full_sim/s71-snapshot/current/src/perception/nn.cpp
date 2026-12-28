/* @author: YueLin */

#include <string>
#include <cstring>
#include <fstream>

#include <ros/ros.h>

#include "perception/nn.hpp"

class Logger: public nvinfer1::ILogger
{
    public:
        void log(Severity severity, const char* msg) noexcept override
        {
            if(severity <= Severity::kERROR)
                ROS_ERROR("[TensorRT] %s", msg);
            else if(severity == Severity::kWARNING)
                ROS_WARN("[TensorRT] %s", msg);
            else if(severity == Severity::kINFO)
                ROS_INFO("[TensorRT] %s", msg);
            else if(severity == Severity::kVERBOSE)
                ROS_DEBUG("[TensorRT] %s", msg);
        }
};

static Logger logger;

namespace ia
{
    NeuralNetwork::~NeuralNetwork()
    {
        /* Release memory and stream */
        cudaFree(buffers[in]);
        cudaFree(buffers[out]);
        cudaStreamDestroy(stream);
        delete input; delete output;

        /* Release tensorrt context */
        delete context;
    }

    void NeuralNetwork::malloc()
    {
        /* Malloc CPU memory */
        input = new float[length[in]];
        output = new float[length[out]];

        /* Malloc CUDA memory */
        cudaMalloc(&buffers[in], length[in] * sizeof(float));
        cudaMalloc(&buffers[out], length[out] * sizeof(float));
        const nvinfer1::ICudaEngine& engine = context->getEngine();
        context->setTensorAddress(engine.getIOTensorName(in), buffers[in]);
        context->setTensorAddress(engine.getIOTensorName(out), buffers[out]);

        /* Create CUDA stream */
        cudaStreamCreate(&stream);
    }

    void NeuralNetwork::inference()
    {
        /* Copy data to CUDA */
        cudaMemcpyAsync(
            buffers[in], input,
            length[in] * sizeof(float),
            cudaMemcpyHostToDevice, stream
        );

        /* Inference */
        context->enqueueV3(stream);

        /* Copy results to CPU */
        cudaMemcpyAsync(
            output, buffers[out],
            length[out] * sizeof(float),
            cudaMemcpyDeviceToHost, stream
        );

        /* Wait for inference to complete */
        cudaStreamSynchronize(stream);
    }

    void NeuralNetwork::init(std::string& path)
    {
        /* Initialize */
        size_t size{0};
        cudaSetDevice(0);
        char *binary{nullptr};

        /* Load TensorRT file */
        std::ifstream file(path, std::ios::binary);
        file.seekg(0, file.end); size = file.tellg();
        file.seekg(0, file.beg); binary = new char[size];
        file.read(binary, size); file.close();

        /* Make tensorrt context and engine */
        context = nvinfer1::createInferRuntime(logger)
               -> deserializeCudaEngine(binary, size)
               -> createExecutionContext();
        const nvinfer1::ICudaEngine& engine = context->getEngine();

        /* Set bindding index */
        for(int io = engine.getNbIOTensors() - 1; io >= 0; --io)
            if(std::strcmp(engine.getIOTensorName(io), name))
                in = io;
            else
                out = io;
    }
}
