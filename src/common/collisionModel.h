/*! 
 * @file collisionModel.h
 * @brief Collision detection and distance computation
 */

#ifndef COLLISION_MODEL_H
#define COLLISION_MODEL_H

#include "robotModel.h"

template <typename T>
class collisionModel {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  collisionModel(robotModel& robot);
  ~collisionModel() {}

  void addObstacles(const pinObstacles& obstacles,
                    bool withSelf = false, bool ifPrint = false);
  int getNumPairs() const { return num_pairs; }
  int getNumLinks() const { return num_links; }
  int getNumObstacles() const { return num_obstacles; }
  
  void updateGeometry(const Vec7<T>& q);
  int checkAllCollisions();   // status, pair 1, pair 2
  void computeAllDistances(); // point1, point2, distances, norms
  void printInfo(size_t i); 

  void computeSDF(const Vec7<T>& q, 
                  std::vector<T>& dists, 
                  std::vector<Vec3<T>>& norms, 
                  std::vector<Mat67<T>>& Jacobians);
  std::vector<Mat67<T>> pointJacobians(
        const std::vector<Vec3<T>>& pointList, const Vec7<T>& q);
  void getPointsList(std::vector<Vec3<T>>& p1, std::vector<Vec3<T>>& p2) const
                  { p1 = points1_; p2 = points2_; }
  void getPoints(Vec3<T>& p1, Vec3<T>& p2, T joint) const
                  { p1 = points1_[joint]; p2 = points2_[joint]; }

  // Collision geometry
  pinocchio::GeometryModel geom_model;
  pinocchio::GeometryData geom_data;

 private:
  // Robot model
  robotModel robot_;

  // Constants
  size_t num_pairs, num_links, num_obstacles;  // num_links * obstacles

  // Distance result
  std::vector<Vec3<T>> collisionInfo_, points1_, points2_, normVec_;
  std::vector<T> distances_;    // 10 * obstacles
};

#endif  // COLLISION_MODEL_H
