// 高斯–牛顿曲线拟合。保留手写雅可比、累加正规方程和 LDLT 求解的步骤。
#include "curve_data.hpp"
#include <Eigen/Cholesky>
#include <iostream>
#include <string>

using Eigen::Matrix3d;
using Eigen::Vector3d;

int main(int argc, char** argv) {
    const bool exact = argc == 2 && std::string(argv[1]) == "--no-noise";
    if (argc > 1 && !exact) {
        std::cerr << "Usage: slam_newton [--no-noise]\n";
        return 2;
    }

    const curve::Experiment data(exact);
    Vector3d p = data.initial;
    double current = data.cost(p);
    std::cout << "iter 0   cost " << current << "   abc " << p.transpose() << '\n';
    for (int iter = 1; iter <= 100; ++iter) {
        Matrix3d H = Matrix3d::Zero();
        Vector3d b = Vector3d::Zero();
        for (const auto& point : data.points) {
            const double x = point.x;
            const double y = curve::predict(x, p);
            const double r = point.y - y;
            // 对 a、b、c 分别使用链式法则。误差是观测值减预测值，三项都有负号。
            const Vector3d J = -y * Vector3d(x * x, x, 1);
            // 噪声标准差为 1，所以这里每个点的权重也是 1。
            H += J * J.transpose();
            b -= J * r;
        }

        // 求解线性方程 H * dx = b，得到参数更新量。
        const Eigen::LDLT<Matrix3d> solver(H);
        if (solver.info() != Eigen::Success || !solver.isPositive()) {
            std::cerr << "Could not factor the normal matrix.\n";
            return 1;
        }
        const Vector3d step = solver.solve(b);
        const Vector3d candidate = p + step;
        const double next = data.cost(candidate);
        if (!step.allFinite() || !std::isfinite(next)) {
            std::cerr << "Non-finite update at iteration " << iter << '\n';
            return 1;
        }
        // 先比较代价再更新，防止最后一次迭代把参数带偏。
        if (next >= current) break;
        p = candidate;
        current = next;
        std::cout << "iter " << iter << "   cost " << current
                  << "   abc " << p.transpose() << '\n';
        if (step.norm() < 1e-10) break;
    }

    if (!data.passes(p)) {
        std::cerr << "Fit did not reach the expected result.\n";
        return 1;
    }
    return 0;
}
