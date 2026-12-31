#include <opencv2/opencv.hpp>
#include <bits/stdc++.h>
#include <Eigen/Core>
#include <Eigen/Dense>

using namespace std;
using namespace Eigen;

int main(int argc,char **argv){
    double ar=1.0,br=2.0,cr=1.0;
    double ae=2.0,be=-1.0,ce=5.0;
    int N=100;
    double w_sigma=1.0;
    double inv_sigma=1.0/w_sigma;
    cv::RNG rng; //生成随机数
    vector<double>  x_data,y_data; //定义数据点

    //生成数据
    for(int i=0;i<N;i++){
        double x=i/100.0;
        x_data.push_back(x);
        y_data.push_back(exp(ar*x*x+br*x+cr)+rng.gaussian(w_sigma*w_sigma));  //exp(ar*x*x+br*x+cr)是生成的真实数据，rng.gaussian(w_sigma*w_sigma)是高斯噪声
    }//生成100数据exp(ar*x*x+br*x+cr)的值表示理想环境，添加高斯噪声后的值模拟实际观测数据

    int iterations=100; //迭代次数
    double cost=0,leastCost=0; //定义代价函数和最小代价函数

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();//记录开始时间
    //迭代优化参数ae、be、ce，使得模型预测值与观测数据之间的误差最小化
    for(int iter=0;iter<iterations;iter++){
        Matrix3d H=Matrix3d::Zero();//定义Hessian矩阵，初始化为零
        Vector3d b=Vector3d::Zero();//定义梯度向量，初始化为零

        cost=0;//每次迭代开始时，重置代价函数为0
        for(int i=0;i<N;i++){
            double xi=x_data[i],yi=y_data[i];
            double error = yi - exp(ae*xi*xi + be*xi + ce);//计算误差，即观测值与模型预测值之间的差异
            Vector3d J;//定义雅可比矩阵J，包含误差对参数ae、be、ce的偏导数
            J[0] = -xi*xi*exp(ae*xi*xi + be*xi + ce);   //误差对ae的偏导数，使用链式法则计算得到
            J[1] = -xi*exp(ae*xi*xi + be*xi + ce); //误差对be的偏导数，使用链式法则计算得到
            J[2] = -exp(ae*xi*xi + be*xi + ce);//误差对ce的偏导数，使用链式法则计算得到

            H += inv_sigma * inv_sigma * J * J.transpose();//更新Hessian矩阵，使用雅可比矩阵的外积，并乘以权重inv_sigma^2
            b += -inv_sigma * inv_sigma * error * J;//更新梯度向量，使用误差和雅可比矩阵，并乘以权重inv_sigma^2

            cost += error * error;//累积代价函数，计算所有数据点的误差平方和，作为当前迭代的代价函数值
        }
        //得到Hessian矩阵H和梯度向量b
        Vector3d dx=H.ldlt().solve(b);//求解线性方程H*dx=b，得到参数更新量dx，使用LDLT分解方法求解线性系统
        if(isnan(dx[0])){ //检查dx是否包含NaN值，如果是，则输出提示信息并跳出循环
            cout<<"result is nan"<<endl;
            break;
        }
        if(iter>0 && cost >= leastCost){ //如果当前迭代的代价函数值不小于上一次迭代的最小代价函数值，则输出提示信息并跳出循环
            cout<<"cost: "<< cost <<">= last code:" << leastCost<<", break."<<endl;
            break;
        }

        ae += dx[0];//更新参数ae，使用计算得到的参数更新量dx
        be += dx[1];//更新参数be，使用计算得到的参数更新量dx
        ce += dx[2];//更新参数ce，使用计算得到的参数更新量dx

        leastCost = cost;

        cout<<"tatol cost:"<<cost<<", \t\tupdata: "<<dx.transpose()<<"\t\testimated params: "<<ae<<","<<be<<","<<ce<<endl;//输出当前迭代的代价函数值、参数更新量和估计的参数值

    }
    chrono::steady_clock::time_point t2=chrono::steady_clock::now();
    chrono::duration<double> time_used = chrono::duration_cast<chrono::duration<double>>(t2-t1);

    cout<<"solve time cost ="<<time_used.count() <<"second."<<endl;
    cout<<"estimate abc= "<<ae<<","<<be<<","<<ce<<endl;

    return 0;

}
