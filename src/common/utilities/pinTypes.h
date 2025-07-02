/*! 
 * @file pinTypes.h
 * @brief Common pinocchio types
 */

#ifndef PROJECT_PINTYPES_H
#define PROJECT_PINTYPES_H

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/autodiff/casadi.hpp>
#include <pinocchio/algorithm/geometry.hpp>

// Numercial pinocchio (double)
typedef pinocchio::SE3Tpl<double> SE3;
typedef pinocchio::ModelTpl<double> Model;
typedef Model::Data Data;

// Symbolic pinocchio (casadi::SX)
typedef pinocchio::SE3Tpl<casadi::SX> SE3AD;
typedef pinocchio::ModelTpl<casadi::SX> ADModel;
typedef ADModel::Data ADData;

// Defining a list of obstacles
typedef std::vector<pinocchio::GeometryObject> pinObstacles;

#endif  // PROJECT_PINTYPES_H
