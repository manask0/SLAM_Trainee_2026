#include "data_association.hpp"
#include <cmath>
#include <limits>

static double computeLikelihood(double dist, double sigma) {
    double exponent = -0.5 * (dist * dist) / (sigma * sigma);
    return std::exp(exponent);
}

std::vector<int> associateConesProbabilistic(
    const std::vector<Eigen::Vector2d>& map_cones,
    const std::vector<Eigen::Vector2d>& observed_cones,
    double sigma,
    double min_likelihood
) {
    std::vector<int> associations;
    associations.reserve(observed_cones.size());

    for (const auto& obs : observed_cones) {

        int best_index = -1;
        double best_likelihood = 0.0;

        for (int i = 0; i < map_cones.size(); i++) {

            double dist = (obs - map_cones[i]).norm();

            double likelihood = computeLikelihood(dist, sigma);

            if (likelihood > best_likelihood) {
                best_likelihood = likelihood;
                best_index = i;
            }
        }

        if (best_likelihood > min_likelihood) {
            associations.push_back(best_index);
        } else {
            associations.push_back(-1);
        }
    }

    return associations;
}