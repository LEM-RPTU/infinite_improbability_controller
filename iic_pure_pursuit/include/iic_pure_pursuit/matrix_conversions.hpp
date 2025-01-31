// matrix_conversions.hpp

#ifndef MATRIX_CONVERSIONS_HPP
#define MATRIX_CONVERSIONS_HPP

#include <vector>
#include <string>
#include <casadi/casadi.hpp>
#include <Eigen/Dense>

void DM2MatrixXd(casadi::DM& in, Eigen::MatrixXd& out, int numRows, int numCol);
casadi::DM MatrixXd2DM(Eigen::MatrixXd& in, int numRows, int numCol);
casadi::DM Vector2DM(std::vector<double>& in, int numRows, int numCol);

#endif // MATRIX_CONVERSIONS_HPP