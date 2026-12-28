/* @author: YueLin */

#include <cmath>

#include "Eigen/Eigen"

namespace ia
{
    class Filter
    {
        private:
            const int size;
            int number, length;
            Eigen::Matrix3Xd poses;
        
        public:
            Filter(int num): size(num)
            {
                poses.resize(3, num); clear();
            }

            int len() const noexcept {return length;}
            bool empty() const noexcept {return !number;}
            bool full() const noexcept {return size == len();}

            void add() {assert(!full()); ++length;}
            void clear() noexcept {number = length = 0;}
            void add(const Eigen::Vector2d& point, double yaw)
            {
                add(); poses.col(number++) << point.x(), point.y(), yaw;
            }

            Eigen::Vector3d mean() const
            {
                assert(!empty());
                return 
                {
                    poses.row(0).head(number).sum() / number,
                    poses.row(1).head(number).sum() / number,
                    std::atan2(
                        poses.row(2).head(number).array().sin().sum(),
                        poses.row(2).head(number).array().cos().sum()
                    )
                };
            }
    };
}
