/*! 
 * @file collisionModel.cpp
 * @brief Collision detection and distance computation
 */

#include "collisionModel.h"
#include <pinocchio/collision/collision.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include "utilities/utilities_print.h"

/*!
 * Constructor
 */
template <typename T>
collisionModel<T>::collisionModel(robotModel& robot) : robot_(robot) {
  // Load geometries in URDF
  pinocchio::urdf::buildGeom(robot_.model, robot_.urdf_filename, pinocchio::COLLISION, 
                              geom_model, robot_.robots_model_path);
  
  // Collect all collision pairs & Remove those listed in the SRDF file
  geom_model.addAllCollisionPairs();
  pinocchio::srdf::removeCollisionPairs(robot_.model, geom_model, robot_.srdf_filename);
  
  num_pairs = geom_model.collisionPairs.size();
  std::cout << "[Collision] Num of collision pairs [only robot]: " 
            << num_pairs << std::endl;

  // Generate data
  pinocchio::GeometryData geom_data_temp(geom_model); 
  geom_data = geom_data_temp;

  // 10 moving bodies: seven links (1-7), a hand(8), two fingers (9,10)
  num_links = geom_data.oMg.size() - 1;  // remove panda_link0 (0, static)
  num_obstacles = 0;
}


/*!
 * Add obstacles & Update geometries
 * @param obstacles : a vector of obstacles
 * @param withSelf  : if consider self collision (default is false)
 * @param ifPrint   : if print the status (default is false)
 */
template <typename T>
void collisionModel<T>::addObstacles( const pinObstacles& obstacles,
                                      bool withSelf, bool ifPrint) {
  // Copy robot collision pairs
  const auto robot_pairs = geom_model.collisionPairs;

  // Add obstacles
  num_obstacles = obstacles.size();
  for (size_t i = 0; i < obstacles.size(); ++i) {
    geom_model.addGeometryObject(obstacles[i]);
  }
  std::cout << "[Collision] Num of obstacles: " << obstacles.size() << std::endl;

  // Collect all collision pairs & Remove those listed in the SRDF file
  geom_model.addAllCollisionPairs();
  pinocchio::srdf::removeCollisionPairs(robot_.model, geom_model, robot_.srdf_filename);
  
  num_pairs = geom_model.collisionPairs.size();
  std::cout << "[Collision] Num of collision pairs [robot & obstacles]: " 
            << num_pairs << std::endl;

  // Remove self collisions (all - 21 robot pairs)
  if (!withSelf) {
    for(size_t i = 0; i < robot_pairs.size(); ++i) {
      geom_model.removeCollisionPair(robot_pairs[i]);
    }
    // final = 10 * obstacles
    num_pairs = geom_model.collisionPairs.size();
    std::cout << "[Collision] Num of collision pairs [after removing self collisions]: " 
              << num_pairs << std::endl;
  }

  // Print the status of all collision pairs
  if (ifPrint) {
    for(size_t k = 0; k < num_pairs; ++k) {
      const pinocchio::CollisionPair & cp = geom_model.collisionPairs[k];
      std::cout << "[Collision]: " << cp.first << " - " << cp.second << std::endl;
    }
  }

  // Generate data
  pinocchio::GeometryData geom_data_temp(geom_model); 
  geom_data = geom_data_temp;
}


/*!
 * Apply FK & Update the placement of all geometries
 * @param q : joint position (7x1)
 */
template <typename T>
void collisionModel<T>::updateGeometry(const Vec7<T>& q) {
  pinocchio::updateGeometryPlacements(robot_.model, robot_.data, geom_model, geom_data, q); 
}


/*!
 * Compute the number of collisions for every active pairs of "geom_data" - (no FK)
 * @return : number of collisions
 */
template <typename T>
int collisionModel<T>::checkAllCollisions() {
  
  // Assume that "updateGeometryPlacements()" has been called first
  pinocchio::computeCollisions(geom_model, geom_data, false); // stopAtFirstCollision = false (default)

  // Get the status of all pairs
  int count = 0;
  Vec3<T> info;
  collisionInfo_.clear();

  // Reorder of points: obstacle 1 (1-10), obstacle 2 (11-20), ...
  for(size_t i = 0; i < num_obstacles; ++i ) {

    // Get information: status, collision 1 (robot), collision 2 (obstacle)
    for(size_t k = 0+i; k < num_pairs; k+=num_obstacles ) {
      const pinocchio::CollisionPair & cp = geom_model.collisionPairs[k];
      const hpp::fcl::CollisionResult & cr = geom_data.collisionResults[k];
      
      info << cr.isCollision(), cp.first, cp.second;
      collisionInfo_.push_back(info);

      // Print the status if a collision occurs
      if (cr.isCollision()) {
        std::cout << "[Collision]: " << cp.first << " collides with " << cp.second << std::endl;
        count += 1;
      }
    }
  }
  // Check the order of result
  // for(size_t i = 0; i < collisionInfo_.size(); ++i ) {
  //   pretty_print(collisionInfo_[i], std::cout, "if collision between p1 and p2");
  // }

  return count;
}


/*!
 * Compute the distance between every active pairs of "geom_data" - (no FK)
 */
template <typename T>
void collisionModel<T>::computeAllDistances() {

  // Assume that "updateGeometryPlacements()" has been called first
  pinocchio::computeDistances(robot_.model, robot_.data, geom_model, geom_data); 

  points1_.clear();   points2_.clear();
  distances_.clear(); normVec_.clear();

  // Reorder of points: obstacle 1 (1-10), obstacle 2 (11-20), ...
  for(size_t i = 0; i < num_obstacles; ++i ) {

    // Get two nearest points, distance, norm vector
    for(size_t k = 0+i; k < num_pairs; k+=num_obstacles ) {
      const hpp::fcl::DistanceResult & dr = geom_data.distanceResults[k];

      points1_.push_back(dr.nearest_points[0]); // robot
      points2_.push_back(dr.nearest_points[1]); // obstacles
      distances_.push_back(dr.min_distance);
      
      // obstacle (p2) -> robot (p1) = point1 - point2
      Vec3<T> normal = Vec3<T>::Zero();
      if (abs(dr.min_distance) > 1e-5) {
        normal = (dr.nearest_points[0] - dr.nearest_points[1]) / dr.min_distance;
      }
      normVec_.push_back(normal);
    }
  }
}


/*!
 * Print information
 * @param i : index of collision pair (if only one obstacle, 0-9)
 */
template <typename T>
void collisionModel<T>::printInfo(size_t i) { 
  pretty_print(collisionInfo_[i], std::cout, "if collision bettwen p1 and p2");
  pretty_print(points1_[i], std::cout, "point 1");
  pretty_print(points2_[i], std::cout, "point 2");
  std::cout << "distance (m): " << distances_[i] << std::endl;
  pretty_print(normVec_[i], std::cout, "normal vector");
}


/*!
 * Compute signed distance function (SDF) - Core function
 * @param q : joint position (7x1)
 * @return dists : distances
 * @return norms : norm vectors
 * @return Jacobians : list of Jacobian matrices (6x7)
 */
template <typename T>
void collisionModel<T>::computeSDF( const Vec7<T>& q, 
                                    std::vector<T>& dists, 
                                    std::vector<Vec3<T>>& norms, 
                                    std::vector<Mat67<T>>& Jacobians) {
  updateGeometry(q);
  checkAllCollisions();
  computeAllDistances();

  dists = distances_;
  norms = normVec_;
  assert(dists.size() == norms.size());

  /* --------------------------- Jacobian --------------------------- */
  std::vector<Vec3<T>> slice_points;   // 10 points for 1 obstacle
  std::vector<Mat67<T>> slice_jacobians;

  // Slice the point1 list
  for(size_t i = 0; i < num_obstacles; ++i) {
    slice_points.insert(slice_points.end(), points1_.begin()+num_links*i, 
                                            points1_.begin()+num_links*(i+1));
    // obstacle 1 (1-10), obstacle 2 (11-20), ...
    slice_jacobians = pointJacobians(slice_points, q);                                       
    Jacobians.insert(Jacobians.end(), slice_jacobians.begin(), slice_jacobians.end());
  }
}


/*!
 * Compute point Jacobian (in LOCAL_WORLD_ALIGNED frame)
 * @param points : nearest point on robot link
 * @param q : joint position
 * @return : list of Jacobian matrices (6x7), 10 moving links
 */
template <typename T>
std::vector<Mat67<T>> collisionModel<T>::pointJacobians(
        const std::vector<Vec3<T>>& points, const Vec7<T>& q) {

  Vec3<T> dist;
  Mat67<T> Jlwa;      // LOCAL_WORLD_ALIGNED
  std::vector<Mat67<T>> jacobians;
  pinocchio::computeJointJacobians(robot_.model, robot_.data, q); 

  // joint 1-7 <=> link 1-7; joint 7 <=> hand 8, finger 9-10
  for(size_t i = 0; i < points.size(); ++i) {
    // [1] dist = nearest point - joint placement
    // [2] joint Jacobian
    Jlwa.setZero();
    if (i < 7) {
      dist = points[i] - robot_.data.oMi[i+1].translation();
      pinocchio::getJointJacobian(robot_.model, robot_.data, i+1, 
                                pinocchio::LOCAL_WORLD_ALIGNED, Jlwa);
    } else {
      dist = points[i] - robot_.data.oMi[7].translation();
      pinocchio::getJointJacobian(robot_.model, robot_.data, 7, 
                                pinocchio::LOCAL_WORLD_ALIGNED, Jlwa);
    }

    // [3] point Jacobian
    Jlwa.topRows(3) += pinocchio::skew(dist).transpose() * Jlwa.bottomRows(3);
    jacobians.push_back( Jlwa );
  }
  assert((jacobians.size()-num_links) < 1e-8);

  return jacobians;
}


template class collisionModel<double>;
