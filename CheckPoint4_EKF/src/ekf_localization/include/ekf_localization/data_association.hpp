#ifndef DATA_ASSOCIATION_HPP
#define DATA_ASSOCIATION_HPP

#include <vector>
#include <Eigen/Dense>

/**
 * @brief Probabilistic data association (Gaussian distance model)
 * 
 * @param map_cones Ground truth cones (global frame)
 * @param observed_cones Observed cones (global frame)
 * @param sigma Measurement noise std-dev (meters)
 * @param min_likelihood Threshold below which association is rejected
 * 
 * @return std::vector<int>
 *  - Same size as observed_cones
 *  - Each element = index of associated map cone
 *  - -1 if no valid match
 */
std::vector<int> associateConesProbabilistic(
    const std::vector<Eigen::Vector2d>& map_cones,
    const std::vector<Eigen::Vector2d>& observed_cones,
    double sigma,
    double min_likelihood
);

#endif
