#include "iic_pure_pursuit/matrix_conversions.hpp"

void DM2MatrixXd(casadi::DM& in, Eigen::MatrixXd& out, int numRows, int numCol) {
    out.resize(numRows, numCol);
    std::vector<double> inVec = static_cast<std::vector<double>>(in);
    std::copy(inVec.data(), inVec.data() + inVec.size(), out.data());
    if(((int)inVec.size()) != numRows * numCol) std::cout << "Error in DM2MatrixXd: not matching dimensions" << std::endl;
}

casadi::DM MatrixXd2DM(Eigen::MatrixXd& in, int numRows, int numCol) {
    casadi::DM myDM(casadi::Sparsity::dense(numRows,numCol));
    std::copy(in.data(), in.data() + in.size(), myDM.ptr());
    return myDM;
}

casadi::DM Vector2DM(std::vector<double>& in, int numRows, int numCol) { 
    casadi::DM myDM(casadi::Sparsity::dense(numRows,numCol));
    std::copy(in.data(), in.data() + in.size(), myDM.ptr());
    return myDM;
}
