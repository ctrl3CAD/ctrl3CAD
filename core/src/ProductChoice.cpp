#include "ctrl3d/core/ProductChoice.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {

ProductAxis numbersOf(const char* name, const char* unit, const std::vector<double>& values) {
    ProductAxis axis;
    axis.name = name, axis.unit = unit;
    for (const double v : values)
        if (v > 0.0) axis.numbers.push_back(v);
    std::sort(axis.numbers.begin(), axis.numbers.end());
    axis.numbers.erase(std::unique(axis.numbers.begin(), axis.numbers.end()), axis.numbers.end());
    for (const double v : values) axis.of.push_back(v > 0.0 ? static_cast<int>(std::lower_bound(axis.numbers.begin(), axis.numbers.end(), v) - axis.numbers.begin()) : -1);
    return axis;
}

ProductAxis wordsOf(const std::string& name, const std::vector<std::string>& values) {
    ProductAxis axis;
    axis.name = name;
    for (const std::string& v : values) {
        if (v.empty()) {
            axis.of.push_back(-1);
            continue;
        }
        const auto at = std::find(axis.words.begin(), axis.words.end(), v);
        axis.of.push_back(static_cast<int>(at - axis.words.begin()));
        if (at == axis.words.end()) axis.words.push_back(v);
    }
    return axis;
}

}  // namespace

std::vector<ProductAxis> productAxes(const DriveCatalogue& catalogue, const std::vector<DriveProduct>& products) {
    std::vector<ProductAxis> out;
    const auto keep = [&](ProductAxis axis) {
        if (axis.size() > 1) out.push_back(std::move(axis));
    };
    const auto motor = [&](const DriveProduct& p) { return p.motor > 0 ? &catalogue.motors[p.motor - 1] : nullptr; };
    const auto gearbox = [&](const DriveProduct& p) { return p.gearbox > 0 ? &catalogue.gearboxes[p.gearbox - 1] : nullptr; };
    const auto values = [&](auto&& of) {
        std::vector<double> all;
        for (const DriveProduct& p : products) all.push_back(of(p));
        return all;
    };
    bool geared = false;
    for (const DriveProduct& p : products) geared = geared || (motor(p) != nullptr && motor(p)->geared);
    keep(numbersOf("Rated power", "kW", values([&](const DriveProduct& p) { return motor(p) ? motor(p)->power : 0.0; })));
    keep(numbersOf("Rated torque", "N·m", values([&](const DriveProduct& p) { return motor(p) ? motor(p)->rated : gearbox(p)->torque; })));
    keep(numbersOf(geared ? "Output speed" : "Rated speed", "rpm", values([&](const DriveProduct& p) { return motor(p) ? motor(p)->speed : 0.0; })));
    keep(numbersOf("Ratio", "", values([&](const DriveProduct& p) { return motor(p) ? motor(p)->ratio : gearbox(p)->ratio; })));
    // What the catalogue itself calls a choice.
    const auto optionsOf = [&](const DriveProduct& p) -> const ProductOptions& { return motor(p) ? motor(p)->options : gearbox(p)->options; };
    std::vector<std::string> names;
    for (const DriveProduct& p : products)
        for (const auto& [name, value] : optionsOf(p))
            if (std::find(names.begin(), names.end(), name) == names.end()) names.push_back(name);
    for (const std::string& name : names) {
        std::vector<std::string> words;
        for (const DriveProduct& p : products) {
            const ProductOptions& all = optionsOf(p);
            const auto at = std::find_if(all.begin(), all.end(), [&](const auto& one) { return one.first == name; });
            words.push_back(at == all.end() ? std::string() : at->second);
        }
        keep(wordsOf(name, words));
    }
    std::vector<std::string> forms, brakes, models;
    for (const DriveProduct& p : products) {
        const CatalogueMotor* m = motor(p);
        forms.push_back(m != nullptr && !m->forms.empty() && p.name.size() > m->name.size() + 1 ? p.name.substr(m->name.size() + 1) : std::string());
        brakes.push_back(m == nullptr ? "" : m->brake > 0.0 ? "with" : "without");
        models.push_back(!p.shape.known() ? "" : p.shape.original() ? "original" : "generated");
    }
    keep(wordsOf("Mounting", forms));
    if (std::find(names.begin(), names.end(), "Brake") == names.end()) keep(wordsOf("Brake", brakes));
    keep(wordsOf("3D model", models));
    std::stable_partition(out.begin(), out.end(), [](const ProductAxis& axis) { return axis.name == "Size"; });
    return out;
}

std::vector<std::size_t> productsThat(const std::vector<ProductAxis>& axes, const std::vector<int>& picked, std::size_t products, int without) {
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < products; ++i) {
        bool fits = true;
        for (std::size_t a = 0; a < axes.size() && a < picked.size() && fits; ++a)
            if (picked[a] >= 0 && static_cast<int>(a) != without) fits = i < axes[a].of.size() && axes[a].of[i] == picked[a];
        if (fits) out.push_back(i);
    }
    return out;
}

std::vector<int> valuesLeft(const std::vector<ProductAxis>& axes, const std::vector<int>& picked, std::size_t products, int axis) {
    if (axis < 0 || static_cast<std::size_t>(axis) >= axes.size()) return {};
    const ProductAxis& one = axes[static_cast<std::size_t>(axis)];
    std::vector<bool> there(one.size(), false);
    for (const std::size_t i : productsThat(axes, picked, products, axis))
        if (one.of[i] >= 0) there[static_cast<std::size_t>(one.of[i])] = true;
    std::vector<int> out;
    for (std::size_t v = 0; v < there.size(); ++v)
        if (there[v]) out.push_back(static_cast<int>(v));
    return out;
}

}  // namespace ctrl3d::core
