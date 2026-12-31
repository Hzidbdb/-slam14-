// Gauss–Newton curve fitting, adapted from master:Newton_slam/build/slam_newton.cpp.
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <cmath>
#include <iostream>
#include <random>
#include <string>
#include <vector>

using Eigen::Matrix3d;
using Eigen::Vector3d;

struct Point {
    double x, y;
};

double predict(double x, const Vector3d& p) {
    return std::exp(p[0] * x * x + p[1] * x + p[2]);
}

double cost(const std::vector<Point>& points, const Vector3d& p) {
    double sum = 0;
    for (const auto& point : points) {
        const double r = point.y - predict(point.x, p);
        sum += r * r;
    }
    return sum;
}

int main(int argc, char** argv) {
    const bool exact = argc == 2 && std::string(argv[1]) == "--no-noise";
    if (argc > 1 && !exact) {
        std::cerr << "Usage: slam_newton [--no-noise]\n";
        return 2;
    }

    const Vector3d truth(1, 2, 1);
    Vector3d p(2, -1, 5);
    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 1.0);
    std::vector<Point> points;
    for (int i = 0; i < 100; ++i) {
        const double x = i / 100.0;
        points.push_back({x, predict(x, truth) + (exact ? 0.0 : noise(rng))});
    }

    const double initial = cost(points, p);
    double current = initial;
    std::cout << "iter 0   cost " << current << "   abc " << p.transpose() << '\n';
    for (int iter = 1; iter <= 100; ++iter) {
        Matrix3d H = Matrix3d::Zero();
        Vector3d b = Vector3d::Zero();
        for (const auto& point : points) {
            const double x = point.x;
            const double y = predict(x, p);
            const double r = point.y - y;
            // J is the gradient of the residual, written as a column.
            const Vector3d J = -y * Vector3d(x * x, x, 1);
            H += J * J.transpose();
            b -= J * r;
        }

        const Eigen::LDLT<Matrix3d> solver(H);
        if (solver.info() != Eigen::Success || !solver.isPositive()) {
            std::cerr << "Could not factor the normal matrix.\n";
            return 1;
        }
        const Vector3d step = solver.solve(b);
        const Vector3d candidate = p + step;
        const double next = cost(points, candidate);
        if (!step.allFinite() || !std::isfinite(next)) {
            std::cerr << "Non-finite update at iteration " << iter << '\n';
            return 1;
        }
        // Evaluate the proposal first so a rejected step never changes the result.
        if (next >= current) break;
        p = candidate;
        current = next;
        std::cout << "iter " << iter << "   cost " << current
                  << "   abc " << p.transpose() << '\n';
        if (step.norm() < 1e-10) break;
    }

    // For noisy samples, the generating curve is a feasible reference fit.
    if (current >= initial || (exact ? (p - truth).norm() > 1e-6 : current > cost(points, truth))) {
        std::cerr << "Fit did not reach the expected result.\n";
        return 1;
    }
    return 0;
}
