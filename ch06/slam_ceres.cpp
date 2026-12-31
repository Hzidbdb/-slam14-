#include "curve_data.hpp"
#include <ceres/ceres.h>
#include <iostream>
#include <string>

// 每个观测点贡献一个残差。T 可以是 double，也可以是带导数的 Jet。
struct CurveFittingCost {
    explicit CurveFittingCost(curve::Point point) : x(point.x), y(point.y) {}

    template <typename T>
    bool operator()(const T* const abc, T* residual) const {
        residual[0] = T(y) - ceres::exp(abc[0] * T(x) * T(x) + abc[1] * T(x) + abc[2]);
        return true;
    }

    const double x, y;
};

int main(int argc, char** argv) {
    const bool exact = argc == 2 && std::string(argv[1]) == "--no-noise";
    if (argc > 1 && !exact) {
        std::cerr << "Usage: slam_ceres [--no-noise]\n";
        return 2;
    }
    const curve::Experiment data(exact);
    Eigen::Vector3d abc = data.initial;
    ceres::Problem problem;
    for (const auto& point : data.points) {
        // 1 维残差，所有观测共享同一个 3 维参数块。
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<CurveFittingCost, 1, 3>(new CurveFittingCost(point)),
            nullptr, abc.data());
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_NORMAL_CHOLESKY;
    options.minimizer_progress_to_stdout = true;
    options.parameter_tolerance = 1e-12;
    options.function_tolerance = 1e-12;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    std::cout << summary.BriefReport() << '\n';
    std::cout << "cost " << data.cost(abc) << "   abc " << abc.transpose() << '\n';
    return summary.IsSolutionUsable() && data.passes(abc) ? 0 : 1;
}
