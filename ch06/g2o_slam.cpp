//  #include <iostream>
// #include <g2o/core/g2o_core_api.h>
// #include <g2o/core/base_vertex.h>
// #include <g2o/core/base_unary_edge.h>
// #include <g2o/core/block_solver.h>
// #include <g2o/core/optimization_algorithm_levenberg.h>
// #include <g2o/core/optimization_algorithm_gauss_newton.h>
// #include <g2o/core/optimization_algorithm_dogleg.h>
// #include <g2o/solvers/dense/linear_solver_dense.h>
// #include <Eigen/Core>
// #include <opencv2/core/core.hpp>
// #include <cmath>
// #include <chrono>
// #include <memory>

// using namespace std;
// using namespace chrono;

// class CurveFittingVertex : public g2o::BaseVertex<3,Eigen::Vector3d>{
//     public:
//         EIGEN_MAKE_ALIGNED_OPERATOR_NEW

//         virtual void oplusImpl(const double *update) override{
//             _estimate += Eigen::Vector3d(update);

//         };

//         virtual bool read(istream &in) {}
//         virtual bool write(ostream &out) {}

// };

// class CurveFittingEdge : public g2o::BaseUnaryEdge<1,double,CurveFittingVertex>{
//     public:
//     EIGEN_MAKE_ALIGNED_OPERATOR_NEW

//     CurveFittingEdge(double x) : BaseUnaryEdge(), _x(x) {}

//     virtual void computeError() override{
//         const CurveFittingVertex *v = static_cast<const CurveFittingVertex *> (_vertices[0]);
//         const Eigen::Vector3d abc= v->estimate();
//         _error(0,0) = _measurement - std::exp(abc(0,0) * _x * _x +abc(1,0) * _x +abc(2,0) );


//     }

//     virtual void linearizeOplus() override{
//         const CurveFittingVertex *v = static_cast<const CurveFittingVertex *> (_vertices[0]);
//         const Eigen::Vector3d abc= v->estimate();
//         double y=exp(abc[0]* _x *_x + abc[1] * _x + abc[2]);
//         _jacobianOplusXi[0] = -_x *_x *y;
//         _jacobianOplusXi[1] = -_x *y;
//         _jacobianOplusXi[2] = -y;
//     }

//     virtual bool read(istream &in) {};
//     virtual bool write(ostream &put) {};

//     public:
//     double _x;

// };

// int main(int argc,char **argv){
//       double ar=1.0,br=2.0,cr=1.0;
//     double ae=2.0,be=-1.0,ce=5.0;
//     int N=100;
//     double w_sigma=1.0;
//     double inv_sigma=1.0/w_sigma;
//     cv::RNG rng;
//      vector<double>  x_data,y_data;
//     for(int i=0;i<N;i++){
//         double x=i/100.0;
//         x_data.push_back(x);
//         y_data.push_back(exp(ar*x*x+br*x+cr)+rng.gaussian(w_sigma*w_sigma));
//     }



//     typedef g2o::BlockSolver<g2o::BlockSolverTraits<3,1> > BlockSolverType;

//     typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType> LinearSolverType;

//     auto solver =new g2o::OptimizationAlgorithmGaussNewton(
//             std::make_unique<BlockSolverType>(std::make_unique<LinearSolverType>()));
//             g2o::SparseOptimizer optimizer;
//             optimizer.setAlgorithm(solver);
//             optimizer.setVerbose(true);

//             CurveFittingVertex *v =new CurveFittingVertex();
//             v->setEstimate(Eigen::Vector3d(ae,be,ce));
//             v->setId(0);
//             optimizer.addVertex(v);
//             for(int i=0;i<N;i++){
//                 CurveFittingEdge *egde = new CurveFittingEdge(x_data[i]);
//                 egde->setId(i);
//                 egde->setVertex(0,v);
//                 egde->setMeasurement(y_data[i]);
//                 egde->setInformation(Eigen::Matrix<double,1,1>::Identity()*1/(w_sigma*w_sigma));
//                 optimizer.addEdge(egde);
//             }

//             cout<<"start optimization"<<endl;
//             steady_clock::time_point t1=steady_clock::now();
//             optimizer.initializeOptimization();
//             optimizer.optimize(10);

//             steady_clock::time_point t2=steady_clock::now();
//             chrono::duration<double> time_used=duration_cast<duration<double>>(t2-
//             t1);
//                 cout<<"solve time used"<<time_used.count()<<"second ."<<endl;
//                 Eigen::Vector3d abc_estimate = v->estimate();
//                 cout<<"estimate model:"<<abc_estimate.transpose()<<endl;
//                 return 0;
// }
#include <iostream>
#include <vector>
#include <cmath>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <Eigen/Core>

// g2o
#include <g2o/core/base_vertex.h>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/solvers/dense/linear_solver_dense.h>

using namespace std;

class CurveFittingVertex : public g2o::BaseVertex<3, Eigen::Vector3d> {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    virtual void setToOriginImpl() override {
        _estimate << 0,0,0;
    }

    virtual void oplusImpl(const double *update) override {
        _estimate += Eigen::Vector3d(update);
    }

    virtual bool read(istream &) override { return true; }
    virtual bool write(ostream &) const override { return true; }
};

class CurveFittingEdge : public g2o::BaseUnaryEdge<1,double,CurveFittingVertex> {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    CurveFittingEdge(double x):_x(x){}

    virtual void computeError() override {
        const auto *v = static_cast<const CurveFittingVertex*>(_vertices[0]);
        auto abc = v->estimate();
        _error(0,0) = _measurement - exp(abc[0]*_x*_x + abc[1]*_x + abc[2]);
    }

    virtual void linearizeOplus() override {
        const auto *v = static_cast<const CurveFittingVertex*>(_vertices[0]);
        auto abc = v->estimate();

        double y = exp(abc[0]*_x*_x + abc[1]*_x + abc[2]);

        _jacobianOplusXi(0,0) = -_x*_x*y;
        _jacobianOplusXi(0,1) = -_x*y;
        _jacobianOplusXi(0,2) = -y;
    }

    virtual bool read(istream &) override { return true; }
    virtual bool write(ostream &) const override { return true; }

public:
    double _x;
};

// ======================= main =======================
int main() {

    // 真实参数
    double ar=1.0, br=2.0, cr=1.0;

    // 初始估计
    double ae=2.0, be=-1.0, ce=5.0;

    int N = 100;
    double sigma = 1.0;

    vector<double> x_data, y_data;
    cv::RNG rng;

    // 生成数据
    for(int i=0;i<N;i++){
        double x = i/100.0;
        x_data.push_back(x);
        y_data.push_back(exp(ar*x*x+br*x+cr) + rng.gaussian(sigma));
    }

    // ================= g2o =================
    typedef g2o::BlockSolver<g2o::BlockSolverTraits<3,1>> BlockSolverType;
    typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType> LinearSolverType;

    auto solver = new g2o::OptimizationAlgorithmLevenberg(
        std::make_unique<BlockSolverType>(
        std::make_unique<LinearSolverType>()
        )
    );

    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(solver);
    optimizer.setVerbose(true);

    // vertex
    auto *v = new CurveFittingVertex();
    v->setEstimate(Eigen::Vector3d(ae,be,ce));
    v->setId(0);
    optimizer.addVertex(v);

    // edges
    for(int i=0;i<N;i++){
        auto *edge = new CurveFittingEdge(x_data[i]);
        edge->setId(i);
        edge->setVertex(0,v);
        edge->setMeasurement(y_data[i]);
        edge->setInformation(Eigen::Matrix<double,1,1>::Identity()/(sigma*sigma));
        optimizer.addEdge(edge);
    }

    cout<<"Start optimization..."<<endl;
    auto t1 = chrono::steady_clock::now();

    optimizer.initializeOptimization();
    optimizer.optimize(20);

    auto t2 = chrono::steady_clock::now();
    cout<<"Time: "<<chrono::duration<double>(t2-t1).count()<<" s"<<endl;

    auto est = v->estimate();
    cout<<"Estimated: "<<est.transpose()<<endl;

    // ================= 可视化 =================
    cv::Mat img(600,800,CV_8UC3, cv::Scalar(255,255,255));

    for(int i=0;i<N;i++){
        int x = x_data[i]*600;
        int y = 500 - y_data[i]*20;
        cv::circle(img, cv::Point(x,y),2,cv::Scalar(0,0,255),2);
    }

    for(double x=0;x<1;x+=0.01){
        double y = exp(est[0]*x*x + est[1]*x + est[2]);
        cv::circle(img, cv::Point(x*600,500-y*20),1,cv::Scalar(255,0,0),2);
    }

    cv::imshow("fit",img);
    cv::waitKey(0);

    return 0;
}
