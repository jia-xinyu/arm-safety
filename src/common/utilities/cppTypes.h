/*! 
 * @file cppTypes.h
 * @brief Common Eigen types
 * 
 * This file is a copy of Cheetah-Software "cppTypes.h".
 * https://github.com/mit-biomimetics/Cheetah-Software.git
 * 
 * Licensed under the MIT License. See LICENSE file for details.
 * Modifications may have been made.
 */

#ifndef PROJECT_CPPTYPES_H
#define PROJECT_CPPTYPES_H

#include <vector>
#include <eigen3/Eigen/Dense>

// Rotation Matrix
template <typename T>
using RotMat = typename Eigen::Matrix<T, 3, 3>;

// 2x1 Vector
template <typename T>
using Vec2 = typename Eigen::Matrix<T, 2, 1>;

// 3x1 Vector
template <typename T>
using Vec3 = typename Eigen::Matrix<T, 3, 1>;

// 4x1 Vector
template <typename T>
using Vec4 = typename Eigen::Matrix<T, 4, 1>;

// 6x1 Vector
template <typename T>
using Vec6 = Eigen::Matrix<T, 6, 1>;

// 7x1 Vector
template <typename T>
using Vec7 = Eigen::Matrix<T, 7, 1>;

// 9x1 Vector
template <typename T>
using Vec9 = Eigen::Matrix<T, 9, 1>;

// 14x1 Vector
template <typename T>
using Vec14 = Eigen::Matrix<T, 14, 1>;

// 3x3 Matrix
template <typename T>
using Mat3 = typename Eigen::Matrix<T, 3, 3>;

// 4x1 Vector
template <typename T>
using Quat = typename Eigen::Matrix<T, 4, 1>;

// Spatial Vector (6x1, all subspaces)
template <typename T>
using SVec = typename Eigen::Matrix<T, 6, 1>;

// Spatial Transform (6x6)
template <typename T>
using SXform = typename Eigen::Matrix<T, 6, 6>;

// 6x6 Matrix
template <typename T>
using Mat6 = typename Eigen::Matrix<T, 6, 6>;

// 7x7 Matrix
template <typename T>
using Mat7 = typename Eigen::Matrix<T, 7, 7>;

// 4x4 Matrix
template <typename T>
using Mat4 = typename Eigen::Matrix<T, 4, 4>;

// 6x7 Matrix
template <typename T>
using Mat67 = Eigen::Matrix<T, 6, 7>;

// Dynamically sized vector
template <typename T>
using DVec = typename Eigen::Matrix<T, Eigen::Dynamic, 1>;

// Dynamically sized matrix
template <typename T>
using DMat = typename Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic>;

// Dynamically sized matrix with spatial vector columns
template <typename T>
using D6Mat = typename Eigen::Matrix<T, 6, Eigen::Dynamic>;

// Dynamically sized matrix with cartesian vector columns
template <typename T>
using D3Mat = typename Eigen::Matrix<T, 3, Eigen::Dynamic>;

// std::vector (a list) of Eigen things
template <typename T>
using vectorAligned = typename std::vector<T, Eigen::aligned_allocator<T>>;

// Get the sign of a number (1 for positive, 0 for 0, -1 for negative)
template <typename T>
int sgn(T val) { return (T(0) < val) - (val < T(0)); }

#endif  // PROJECT_CPPTYPES_H
