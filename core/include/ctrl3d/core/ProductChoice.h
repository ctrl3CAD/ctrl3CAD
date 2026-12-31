#pragma once

// Choosing a product of a catalogue as a maker's configurator does it: by its power, its speed, its
// mounting, its brake. Each of these is an axis with the values the products have; what is chosen on one
// narrows what is left on the others.

#include <string>
#include <vector>

#include "ctrl3d/core/DriveSizing.h"

namespace ctrl3d::core {

struct ProductAxis {
    std::string name, unit;
    std::vector<double> numbers;       // its values from the least, or
    std::vector<std::string> words;    // these, in the order of the catalogue
    std::vector<int> of;               // of each product the place of its value; -1: it is not said
    std::size_t size() const { return numbers.empty() ? words.size() : numbers.size(); }
};

// The axes on which 'products' of the catalogue differ. What all have alike is no choice.
std::vector<ProductAxis> productAxes(const DriveCatalogue& catalogue, const std::vector<DriveProduct>& products);
// The products that have every value of 'picked', one place per axis, -1 for any. An axis can be left out.
std::vector<std::size_t> productsThat(const std::vector<ProductAxis>& axes, const std::vector<int>& picked, std::size_t products, int without = -1);
// The values of an axis that go with what is picked on the others.
std::vector<int> valuesLeft(const std::vector<ProductAxis>& axes, const std::vector<int>& picked, std::size_t products, int axis);

}  // namespace ctrl3d::core
