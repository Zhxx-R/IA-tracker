/* @author: YueLin */

#pragma once

#include <cmath>

#include "Eigen/Eigen"

#include "perception/nn.hpp"

namespace ia
{
    class Human
    {
        public:
            static const int SKELETON = 17;
            enum Skeleton{
                Nose = 0,
                LeftEye,      RightEye,
                LeftEar,      RightEar,
                LeftShoulder, RightShoulder,
                LeftElbow,    RightElbow,
                LeftWrist,    RightWrist,
                LeftHip,      RightHip,
                LeftKnee,     RightKnee,
                LeftAnkle,    RightAnkle
            };
        
        private:
            float confidence;
            float confidences[SKELETON];
        
        public:
            cv::Rect box;
            cv::Point keypoints[SKELETON];
            Eigen::Matrix<float, SKELETON, 3> skeleton;
        
        public:
            Human(float score, cv::Rect2f& rect, std::vector<cv::Point3f>& kps);

        public:
            Eigen::Vector3f projection(const cv::Mat& depth, 
                                       const Eigen::Matrix<float, 2, 3>& inv,
                                       float threshold, float min) const;
        
        /* For visualization */
        private:
            static const int LINE = 19;
            cv::Scalar colors[SKELETON + LINE] = {
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0x33, 0x99, 0xFF),
                cv::Scalar(0xFF, 0x33, 0x99),
                cv::Scalar(0xFF, 0x33, 0x99),
                cv::Scalar(0xFF, 0x33, 0x99),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0xFF, 0x80, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0),
                cv::Scalar(0, 0xFF, 0)
            };
            cv::Scalar color = cv::Scalar(0xF, 0xAF, 0x42);
            std::pair<Skeleton, Skeleton> connect[LINE] = {
                std::make_pair(LeftAnkle, LeftKnee), 
                std::make_pair(LeftKnee, LeftHip), 
                std::make_pair(RightAnkle, RightKnee),
                std::make_pair(RightKnee, RightHip), 
                std::make_pair(LeftHip, RightHip), 
                std::make_pair(LeftShoulder, LeftHip), 
                std::make_pair(RightShoulder, RightHip), 
                std::make_pair(LeftShoulder, RightShoulder), 
                std::make_pair(LeftShoulder, LeftElbow), 
                std::make_pair(RightShoulder, RightElbow), 
                std::make_pair(LeftElbow, LeftWrist), 
                std::make_pair(RightElbow, RightWrist),
                std::make_pair(LeftEye, RightEye), 
                std::make_pair(Nose, LeftEye), 
                std::make_pair(Nose, RightEye), 
                std::make_pair(LeftEye, LeftEar), 
                std::make_pair(RightEye, RightEar), 
                std::make_pair(LeftEar, LeftShoulder), 
                std::make_pair(RightEar, RightShoulder)
            };
        
        public:
            void visualize(cv::Mat& image, double threshold, 
                           bool rect, bool points, bool lines);
    };

    typedef Eigen::Matrix<float, Human::SKELETON, 3> Skeleton;

    class IntentNet: public NeuralNetwork
    {
        public:
            Eigen::Matrix<float, 2, 3> intrinsic;

        private:
            const float PI = std::acos(-1);
        
        setInputOutputType(Skeleton, float);
        
        public:
            ~IntentNet() {}
            IntentNet(std::string path, const Eigen::Matrix3f& matrix);
        
        protected:
            void warmup() override;
    };

    class YOLOv11Pose: public NeuralNetwork
    {
        public:
            float threshold;
            
        private:
            float r;
            cv::Size offset;
            bool prev = false;
            cv::Rect2f previous;
            cv::Size2f original;
            const int DIM = 8400;
        
        setInputOutputType(cv::Mat, std::vector<Human>);
        
        public:
            ~YOLOv11Pose() {}
            YOLOv11Pose(std::string path);

        protected:
            void warmup() override;
        
        private:
            int track(int numbers, 
                      const std::vector<cv::Rect2f>& boxes, 
                      const std::vector<float>& confidences);
            float value(int row, int col) {return output[col + row * DIM];}
    };
}
