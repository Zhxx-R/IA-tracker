/* @author: YueLin */

#include "perception/detection.hpp"

namespace ia
{
    Human::Human(float score, cv::Rect2f& rect, std::vector<cv::Point3f>& kps):
        confidence(score)
    {
        box.x = std::round(rect.x);
        box.y = std::round(rect.y);
        box.width = std::round(rect.width);
        box.height = std::round(rect.height);
        
        for(int p = 0; p < SKELETON; p++)
        {
            confidences[p] = kps[p].z;
            keypoints[p].x = std::round(skeleton(p, 0) = kps[p].x);
            keypoints[p].y = std::round(skeleton(p, 1) = kps[p].y);
        }
        skeleton.rightCols(1).setOnes();
    }

    Eigen::Vector3f Human::projection(const cv::Mat& depth,
                                      const Eigen::Matrix<float, 2, 3>& inv,
                                      float threshold, float min) const
    {
        /* Calculate average coordinate and average depth */
        Eigen::Vector3f coordinate = Eigen::Vector3f::Zero();
        Eigen::Vector3f position = Eigen::Vector3f::Zero();
        cv::Rect screen(0, 0, depth.cols, depth.rows);
        for(int p = 0; p < SKELETON; p++)
            if(confidences[p] > threshold && screen.contains(keypoints[p]))
            {
                float d = depth.at<float>(keypoints[p]);
                if(d > min)
                {
                    position.x() += d;
                    coordinate.z() += 1;
                    coordinate.x() += keypoints[p].x;
                    coordinate.y() += keypoints[p].y;
                }
            }

        /* If no keypoints are available, use the center point */
        if(coordinate.z() < 0.5f)
        {
            position.x() = depth.at<float>((box.tl() + box.br()) / 2);

            /* If the depth of the center point is effective */
            if(position.x() <= min)
            {
                cv::Rect rect(
                    box.x + (box.width >> 2),
                    box.y + (box.height >> 2),
                    box.width >> 1, box.height >> 1
                );
                cv::Mat mask, roi = depth(rect);
                cv::threshold(roi, mask, min, 1, cv::THRESH_BINARY);
                coordinate.z() = cv::sum(mask)[0];
                if(coordinate.z() > 0.5f)
                    position.x() = cv::sum(roi.mul(mask))[0] / coordinate.z();
            }

            /* Set coordinate */
            coordinate.z() = 1;
            coordinate.x() = box.x + box.width * 0.5f;
            coordinate.y() = box.y + box.height * 0.5f;
        }

        /* Calculate 3D pose */
        position.x() /= coordinate.z(); coordinate /= coordinate.z();
        position.segment(1, 2) = -position.x() * inv * coordinate;
        return position;
    }

    void Human::visualize(cv::Mat& image, double threshold, 
                          bool rect, bool points, bool lines)
    {
        /* Visualize box */
        if(rect) cv::rectangle(image, box, color, 4);

        /* Visualize keypoints */
        if(points)
            for(int p = 0; p < SKELETON; p++)
                if(confidences[p] > threshold)
                    cv::circle(image, keypoints[p], 8, colors[p], -1);
        
        /* Visualize lines */
        if(lines) for(int line = 0; line < LINE; line++)
        {
            Skeleton p1 = connect[line].first, p2 = connect[line].second;
            if(std::max(confidences[p1], confidences[p2]) > threshold)
                cv::line(
                    image,
                    keypoints[p1],
                    keypoints[p2], 
                    colors[line + SKELETON], 4
                );
        }
    }

    IntentNet::IntentNet(std::string path, const Eigen::Matrix3f& matrix)
    {
        /* Initialize neural network */
        name = (char*)"orientation";
        NeuralNetwork::init(path);
        
        /* Model configuration */
        length[out] = 2;
        length[in] = Human::SKELETON << 1;
        intrinsic = matrix.inverse().topRows(2);

        /* Malloc CPU and CUDA memory */
        NeuralNetwork::malloc(); warmup();
    }

    void IntentNet::warmup()
    {
        inference(Skeleton::Random());
    }

    void IntentNet::preprocess(Skeleton kp)
    {
        Eigen::Matrix2Xf c = intrinsic * kp.transpose();
        std::memcpy(input, c.data(), c.size() * sizeof(float));
    }

    float IntentNet::decode()
    {
        return 1.5 * PI - std::atan2(output[0], output[1]);
    }

    YOLOv11Pose::YOLOv11Pose(std::string path)
    {
        /* Initialize neural network */
        name = (char*)"output";
        NeuralNetwork::init(path);
        
        /* Model configuration */
        shape = cv::Size(640, 640);
        length[in] = shape.area() * 3;
        length[out] = DIM * (Human::SKELETON * 3 + 5);

        /* Malloc CPU and CUDA memory */
        NeuralNetwork::malloc(); warmup();
    }

    void YOLOv11Pose::warmup()
    {
        cv::Mat random(shape, CV_8UC3);
        cv::randu(random, cv::Scalar::all(0), cv::Scalar::all(0xFF));
        inference(random);
    }

    void YOLOv11Pose::preprocess(cv::Mat image)
    {
        /* Resize image */
        original.width = image.cols;
        original.height = image.rows;
        r = std::max(
            original.width / shape.width,
            original.height / shape.height
        );
        offset.height = std::round(image.rows / r);
        offset.width = std::round(image.cols / r);
        if(offset != image.size())
            cv::resize(image, image, offset);
        offset = (shape - offset) / 2;
        
        /* Padding */
        cv::copyMakeBorder(
            image, image, 
            offset.height, shape.height - offset.height - image.rows, 
            offset.width, shape.width - offset.width - image.cols, 
            cv::BORDER_CONSTANT, cv::Scalar::all(0x72)
        );
        
        /* Normalization */
        const int a = shape.area();
        const int c = image.channels();
        #pragma omp parallel for collapse(3)
        for(int channel = 0; channel < c; channel++)
        for(int y = 0; y < shape.height; y++)
        for(int x = 0; x < shape.width; x++)
            input[a * channel + shape.width * y + x] = (
                image.at<cv::Vec3b>(y, x)[c - channel - 1]
            ) / 255.f;
    }

    std::vector<Human> YOLOv11Pose::decode()
    {
        std::vector<std::vector<cv::Point3f>> keypoints;
        std::vector<float> confidences;
        std::vector<cv::Rect2f> boxes;
        std::vector<Human> objects;
        
        /* Predictions filtering by threshold */
        int numbers = 0;
        for(int index = 0; index < DIM; index++)
        {
            float confidence = value(4, index);
            if(confidence >= threshold)
            {
                ++numbers;
                boxes.emplace_back(
                    value(0, index),
                    value(1, index),
                    value(2, index),
                    value(3, index)
                );
                std::vector<cv::Point3f> points;
                for(int p = 0; p < Human::SKELETON; p++)
                    points.emplace_back(
                        value(5 + 3 * p, index),
                        value(6 + 3 * p, index),
                        value(7 + 3 * p, index)
                    );
                keypoints.push_back(points);
                confidences.push_back(confidence);
            }
        }
        if(!numbers)
        {
            prev = false;
            return objects;
        }

        /* Keep the previous detected object */
        const int match = track(numbers, boxes, confidences);
        if(match)
        {
            boxes[0] = boxes[match];
            keypoints[0] = keypoints[match];
            confidences[0] = confidences[match];
        }
        numbers = 1;
        previous = boxes[match];

        /* Post process */
        for(int index = 0; index < numbers; index++)
        {
            /* Process boxes: (x_center, y_center) -> (x_tl, y_tl) */
            boxes[index].y -= offset.height + boxes[index].height / 2;
            boxes[index].x -= offset.width + boxes[index].width / 2;
            boxes[index].y *= r; boxes[index].height *= r;
            boxes[index].x *= r; boxes[index].width *= r;
            
            /* Filter out edge boxes */
            if(boxes[index].x > original.width ||
               boxes[index].y > original.height ||
               boxes[index].x < -boxes[index].width ||
               boxes[index].y < -boxes[index].height) continue;
            
            /* Clip boxes to the shape of original image */
            boxes[index].x = std::max(boxes[index].x, 0.f);
            boxes[index].y = std::max(boxes[index].y, 0.f);
            boxes[index].width = std::min(
                boxes[index].width, original.width - boxes[index].x
            );
            boxes[index].height = std::min(
                boxes[index].height, original.height - boxes[index].y
            );

            /* Rescale keypoints to the shape of original image */
            for(int p = 0; p < Human::SKELETON; p++)
            {
                keypoints[index][p].y -= offset.height;
                keypoints[index][p].x -= offset.width;
                keypoints[index][p].y *= r;
                keypoints[index][p].x *= r;
            }
    
            objects.emplace_back(
                confidences[index], boxes[index], keypoints[index]
            );
        }
        return objects;
    }

    int YOLOv11Pose::track(int numbers,
                           const std::vector<cv::Rect2f>& boxes,
                           const std::vector<float>& confidences)
    {
        int match = -1;
        float score = 0;

        /* Find the best match with IoU */
        if(prev)
            for(int index = 0; index < numbers; index++)
            {
                float iou = (previous & boxes[index]).area()
                          / (previous | boxes[index]).area();
                if(iou > score) {score = iou; match = index;}
            }

        /* Find the best match with confidence */
        if(match == -1)
        {
            prev = true;
            score = threshold;
            for(int index = 0; index < numbers; index++)
                if(confidences[index] > score)
                {
                    match = index;
                    score = confidences[index];
                }
        }

        return match;
    }
}
