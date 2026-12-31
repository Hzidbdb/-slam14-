#pragma once

#include <Eigen/Core>
#include <cmath>
#include <random>
#include <vector>

// 三份练习用同一组 x、同一初值和同一噪声序列，方便对照。
namespace curve {
using Eigen::Vector3d;

struct Point {
    double x, y;
};

inline double predict(double x, const Vector3d& p) {
    return std::exp(p[0] * x * x + p[1] * x + p[2]);
}

struct Experiment {
    const Vector3d truth{1, 2, 1};
    const Vector3d initial{2, -1, 5};
    std::vector<Point> points;
    bool exact;

    explicit Experiment(bool no_noise) : exact(no_noise) {
        std::mt19937 rng(42);
        std::normal_distribution<double> noise(0.0, 1.0);
        for (int i = 0; i < 100; ++i) {
            const double x = i / 100.0;
            // 理想环境中的真值加上高斯噪声，模拟实际观测数据。
            points.push_back({x, predict(x, truth) + (exact ? 0.0 : noise(rng))});
        }
    }

    double cost(const Vector3d& p) const {
        double sum = 0;
        for (const auto& point : points) {
            const double r = point.y - predict(point.x, p);
            sum += r * r;
        }
        return sum;
    }

    bool passes(const Vector3d& p) const {
        const double final_cost = cost(p);
        return p.allFinite() && final_cost < cost(initial) &&
               (exact ? (p - truth).norm() < 1e-6 : final_cost <= cost(truth));
    }
};
}  // namespace curve
