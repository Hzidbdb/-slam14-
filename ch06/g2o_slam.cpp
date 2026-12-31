#include "curve_data.hpp"
#include <g2o/core/base_vertex.h>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_gauss_newton.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/dense/linear_solver_dense.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <utility>

class CurveFittingVertex : public g2o::BaseVertex<3, Eigen::Vector3d> {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    void setToOriginImpl() override {
        _estimate << 0,0,0;
    }

    void oplusImpl(const double *update) override {
        _estimate += Eigen::Vector3d(update);
    }

    bool read(std::istream&) override { return false; }
    bool write(std::ostream&) const override { return false; }
};

class CurveFittingEdge : public g2o::BaseUnaryEdge<1,double,CurveFittingVertex> {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    explicit CurveFittingEdge(double x) : _x(x) {}

    void computeError() override {
        const auto *v = static_cast<const CurveFittingVertex*>(_vertices[0]);
        auto abc = v->estimate();
        _error(0,0) = _measurement - std::exp(abc[0]*_x*_x + abc[1]*_x + abc[2]);
    }

    void linearizeOplus() override {
        const auto *v = static_cast<const CurveFittingVertex*>(_vertices[0]);
        auto abc = v->estimate();

        double y = std::exp(abc[0]*_x*_x + abc[1]*_x + abc[2]);

        _jacobianOplusXi(0,0) = -_x*_x*y;
        _jacobianOplusXi(0,1) = -_x*y;
        _jacobianOplusXi(0,2) = -y;
    }

    bool read(std::istream&) override { return false; }
    bool write(std::ostream&) const override { return false; }

private:
    const double _x;
};

// 和原练习一样用红点画观测，蓝色画拟合曲线。按数据范围缩放，避免右上角被裁掉。
bool savePlot(const curve::Experiment& data, const Eigen::Vector3d& abc, const std::string& path) {
    cv::Mat img(472, 800, CV_8UC3, cv::Scalar::all(255));
    double lo = 0, hi = curve::predict(1, abc);
    for (const auto& p : data.points) {
        lo = std::min(lo, p.y);
        hi = std::max(hi, p.y);
    }
    lo = 10 * std::floor(lo / 10);
    hi = 10 * std::ceil(hi / 10);
    auto pixel = [lo, hi](double x, double y) {
        return cv::Point(cvRound(56 + x * 710), cvRound(425 - 356 * (y - lo) / (hi - lo)));
    };
    const cv::Scalar ink(82, 61, 39), grid(240, 233, 226), red(64, 77, 220), blue(180, 97, 20);
    auto label = [&](const std::string& text, cv::Point at) {
        cv::putText(img, text, at, cv::FONT_HERSHEY_SIMPLEX, 0.52, ink, 1, cv::LINE_AA);
    };
    for (int y = int(lo); y <= int(hi); y += 10) {
        cv::line(img, pixel(0, y), pixel(1, y), grid);
        label(std::to_string(y), {17, pixel(0, y).y + 5});
    }
    for (int i = 0; i <= 5; ++i) {
        const double x = i / 5.0;
        cv::line(img, pixel(x, lo), pixel(x, hi), grid);
        label(cv::format("%.1f", x), {pixel(x, lo).x - 12, 451});
    }
    cv::circle(img, {58, 31}, 4, red, cv::FILLED, cv::LINE_AA);
    label("100 observations", {71, 37});
    cv::line(img, {251, 31}, {284, 31}, blue, 2, cv::LINE_AA);
    label("g2o fit", {296, 37});
    label(cv::format("a = %.3f    b = %.3f    c = %.3f", abc[0], abc[1], abc[2]), {437, 37});
    for (const auto& p : data.points)
        cv::circle(img, pixel(p.x, p.y), 3, red, cv::FILLED, cv::LINE_AA);
    cv::Point prev = pixel(0, curve::predict(0, abc));
    for (int i = 1; i <= 720; ++i) {
        const double x = i / 720.0;
        const auto next = pixel(x, curve::predict(x, abc));
        cv::line(img, prev, next, blue, 2, cv::LINE_AA);
        prev = next;
    }
    return cv::imwrite(path, img);
}

int main(int argc, char** argv) try {
    bool exact = false, gaussNewton = false;
    std::string output;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--no-noise") exact = true;
        else if (arg == "--gn") gaussNewton = true;
        else if (arg == "--plot" && i + 1 < argc) output = argv[++i];
        else {
            std::cerr << "Usage: g2o_slam [--no-noise] [--gn] [--plot fit.png]\n";
            return 2;
        }
    }
    const curve::Experiment data(exact);
    using BlockSolver = g2o::BlockSolver<g2o::BlockSolverTraits<3, 1>>;
    using LinearSolver = g2o::LinearSolverDense<BlockSolver::PoseMatrixType>;
    auto block = std::make_unique<BlockSolver>(std::make_unique<LinearSolver>());

    // 原稿中先写了高斯–牛顿，后来改用 LM。两种都留着，便于比较。
    g2o::SparseOptimizer optimizer;
    if (gaussNewton)
        optimizer.setAlgorithm(new g2o::OptimizationAlgorithmGaussNewton(std::move(block)));
    else
        optimizer.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(std::move(block)));
    optimizer.setVerbose(true);

    auto* v = new CurveFittingVertex();
    v->setEstimate(data.initial);
    v->setId(0);
    optimizer.addVertex(v);

    // 一个顶点是三个待估参数，每个观测点是一条一元边。
    int id = 0;
    for (const auto& point : data.points) {
        auto* edge = new CurveFittingEdge(point.x);
        edge->setId(id++);
        edge->setVertex(0, v);
        edge->setMeasurement(point.y);
        edge->setInformation(Eigen::Matrix<double, 1, 1>::Identity());
        optimizer.addEdge(edge);
    }

    const auto start = std::chrono::steady_clock::now();
    if (!optimizer.initializeOptimization() || optimizer.optimize(20) <= 0) return 1;
    const auto elapsed = std::chrono::steady_clock::now() - start;
    std::cout << "Time: " << std::chrono::duration<double>(elapsed).count() << " s\n";
    const auto est = v->estimate();
    std::cout << "cost " << data.cost(est) << "   abc " << est.transpose() << '\n';
    if (!data.passes(est)) return 1;
    return output.empty() || savePlot(data, est, output) ? 0 : 1;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
