#include <iostream>

#include <Eigen/Dense>

int main(int argc, char* argv[]){
    Eigen::Matrix<double, 7, 7> src = Eigen::Matrix<double, 7, 7>::Identity();
    src(0, 0) = 1.0;
    src(1, 1) = 2.0;
    src(2, 2) = 3.0;
    src(3, 3) = 4.0;
    src(4, 4) = 5.0;
    src(5, 5) = 6.0;
    src(6, 6) = 7.0;

    std::cout << src.block<3, 3>(4, 4) << std::endl;;
    return true;
}