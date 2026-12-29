#include "ctrl3d/geom/ProductDrawing.h"

#include <algorithm>
#include <array>
#include <utility>
#include <cmath>

namespace ctrl3d::geom {

namespace {

using K = core::AnnotationKind;
constexpr double kTurn = 2.0 * 3.14159265358979323846;

core::Annotation measured(core::ViewId view, K kind, core::Point2 a, core::Point2 b, core::Point2 place, const std::string& prefix = {}) {
    core::Annotation out;
    out.view = view, out.kind = kind, out.points = {a, b}, out.place = place, out.prefix = prefix;
    return out;
}

const char* const kRound = "\xE2\x8C\x80";  // ⌀

core::DrawingView seenFrom(core::Drawing& drawing, const std::string& file, const char* orientation) {
    core::DrawingView view;
    view.id = drawing.nextViewId++;
    view.name = orientation;
    view.source = file;
    view.orientation = *core::namedOrientation(orientation);
    return view;
}

void put(core::Drawing& drawing, std::vector<core::Annotation> all) {
    for (core::Annotation& each : all) {
        each.id = drawing.nextAnnotationId++;
        drawing.sheets[0].annotations.push_back(std::move(each));
    }
}

std::string number(double value, const core::Sheet& sheet) { return core::formatValue(value, -1, sheet.numbers()); }

// A maker's own model has its edges broken, so an outline does not come to where a dimension sheet
// measures: the end of a dimension that hangs in the air goes along its extension line to the nearest point
// of the outline. The value stays the maker's.
void holdOn(DrawingBuilder& builder, core::Drawing& drawing) {
    constexpr double kNear = 0.16;  // mm between the model and the dimension sheet
    core::Sheet& sheet = drawing.sheets[0];
    for (const LostAnnotation& lost : builder.lostAnnotations(drawing, 0)) {
        const auto it = std::find_if(sheet.annotations.begin(), sheet.annotations.end(), [&](const core::Annotation& each) { return each.id == lost.id; });
        if (it != sheet.annotations.end() && it->kind == K::Diameter && !lost.reattached) {
            // Seen from the mesh a hole is no circle: a leader says it.
            it->text = it->prefix + (it->text.empty() ? kRound + number(2.0 * it->radius, sheet) : it->text);
            it->points = {{it->centre.x + it->radius * std::sqrt(0.5), it->centre.y + it->radius * std::sqrt(0.5)}};
            it->kind = K::Note, it->prefix.clear();
            continue;
        }
        if (it == sheet.annotations.end() || (it->kind != K::Horizontal && it->kind != K::Vertical) || it->points.size() != 2) continue;
        const core::DrawingView* view = drawing.findView(it->view);
        const ProjectedView* seen = view != nullptr ? builder.viewProjection(drawing, *view) : nullptr;
        if (seen == nullptr) continue;
        const bool across = it->kind == K::Horizontal;
        const auto measuredValue = [&] { return std::abs(across ? it->points[1].x - it->points[0].x : it->points[1].y - it->points[0].y); };
        const double said = measuredValue();
        for (const int index : lost.points) {
            if (index < 0 || index > 1) continue;
            core::Point2& p = it->points[static_cast<std::size_t>(index)];
            core::Point2 best = p;
            double least = 1e300;
            for (const ProjectedEdge& edge : seen->edges) {
                if (edge.kind != ProjectedEdge::Kind::Visible || edge.points.size() < 2) continue;
                for (const auto& q : edge.points) {
                    const double off = std::abs(across ? q[0] - p.x : q[1] - p.y), far = std::abs(across ? q[1] - p.y : q[0] - p.x) + 20.0 * off;
                    if (off < kNear && far < least) least = far, best = {q[0], q[1]};
                }
            }
            if (least < 1e300) p = best;
        }
        if (it->text.empty() && std::abs(measuredValue() - said) > 0.004) it->text = it->prefix + number(said, sheet);
    }
}


}  // namespace

namespace {

// An IEC motor with feet or a round flange: the dimensions of the standard's sheet.
core::Document iecDrawing(const std::string& file, const core::DriveShape& s, const core::Sheet& fresh) {
    core::Drawing drawing;
    core::Sheet& sheet = drawing.sheets[0];
    sheet = fresh;
    sheet.views.clear(), sheet.annotations.clear();
    sheet.format = core::SheetFormat::A4, sheet.landscape = true;
    const auto paper = sheet.size();
    const double margin = core::styleOf(sheet.standard).margin, low = margin + 38.0;
    const bool feet = s.feet();
    const bool geared = s.geared();
    const double low_ = geared ? s.motorDrop - s.motorRise + s.foreDrop : 0.0, fore = geared && s.fore() ? s.foreLength : 0.0, gearDown = geared ? (s.gearBottom > 0.0 ? s.gearBottom : s.gearTop) : 0.0;  // the motor's axis stands lower than the shaft's
    const double r = s.frame / 2.0, wide_ = s.across() / 2.0, right = geared ? std::max(wide_, s.boxHeight) : wide_, end = s.shaftLength;
    const double up = std::max({geared ? s.gearTop : s.boxHeight, r - low_, s.disc / 2.0, fore > 0.0 ? s.foreAbove - low_ + s.foreDrop : 0.0}), down = feet ? s.height : std::max({r + low_, s.disc / 2.0, gearDown, fore > 0.0 ? s.foreBelow + low_ - s.foreDrop : 0.0});
    const double long_ = s.body + end, tall = up + down, both = wide_ + right;
    const auto scale = core::fittingScale(long_ + both, tall, paper[0] - 2.0 * margin - 100.0, paper[1] - margin - low - 48.0);
    sheet.scaleNumerator = scale[0], sheet.scaleDenominator = scale[1];
    const double k = sheet.scale(), mm = 1.0 / k;
    const bool third = sheet.projection == core::Projection::ThirdAngle;
    core::DrawingView side = seenFrom(drawing, file, "left"), face = seenFrom(drawing, file, "front");
    const double gap = geared ? 38.0 : 52.0, left = (paper[0] - (long_ + both) * k - gap) / 2.0 + 2.0, middle = low + (paper[1] - margin - low) / 2.0 + 2.0;
    side.position = {third ? left + long_ * k / 2.0 : left + both * k + gap + long_ * k / 2.0, middle};
    face.position = {third ? left + long_ * k + gap + both * k / 2.0 : left + both * k / 2.0, middle};
    side.tangentLines = face.tangentLines = false;
    sheet.views = {side, face};
    std::vector<core::Annotation> all;
    const auto along = [&](core::Point2 a, core::Point2 b, double y) { all.push_back(measured(side.id, K::Horizontal, a, b, {(a.x + b.x) / 2.0, y})); };
    // From the side: all of it and the shaft; the feet's holes from the shaft's shoulder.
    const double floor_ = -down, half = s.shaft / 2.0;
    const bool narrow = geared && feet && s.footFrom * k < 9.0;
    if (feet) {
        const double thick = s.footThickness > 0.0 ? s.footThickness : s.height * 0.11, y = -s.height + thick;
        for (const double z : {-s.footFrom, -s.footFrom - s.footAlong}) {
            core::Annotation axis;
            axis.view = side.id, axis.kind = K::CentreLine, axis.points = {{z, -s.height - 2.0 * mm}, {z, y + 3.0 * mm}};
            all.push_back(std::move(axis));
        }
        along({-s.footFrom - s.footAlong, -s.height}, {-s.footFrom, -s.height}, floor_ - 9.0 * mm);
        if (narrow) all.push_back(measured(side.id, K::Horizontal, {-s.footFrom, -s.height}, {0.0, -half}, {6.0 * mm, floor_ - 9.0 * mm}));
        else along({-s.footFrom, -s.height}, {0.0, -half}, floor_ - 9.0 * mm);
    }
    // Where the feet begin close to the shoulder, the shaft's length stands above.
    if (narrow) along({0.0, half}, {end, half}, up + 7.0 * mm);
    else along({0.0, -half}, {end, -half}, floor_ - 9.0 * mm);
    along({-s.body, -std::min(r + low_, down)}, {end, -half}, floor_ - 17.0 * mm);
    // Its width; one that is flat below has it whole only from the shaft.
    if (r + low_ <= down) all.push_back(measured(side.id, K::Vertical, {-s.body, -r - low_}, {-s.body, r - low_}, {-s.body - (std::abs(low_) > 0.05 ? 18.0 : 9.0) * mm, -low_}, kRound));
    else all.push_back(measured(face.id, K::Horizontal, {-r, 0.0}, {r, 0.0}, {0.0, floor_ - 25.0 * mm}, kRound));
    all.push_back(measured(side.id, K::Vertical, {end, -half}, {end, half}, {end + 9.0 * mm, s.shaft * k < 18.0 ? half + 9.0 * mm : 0.0}, kRound));
    if (s.disc > 0.0) {
        if (s.plate > 0.0) all.push_back(measured(side.id, K::Horizontal, {-s.plate, s.disc / 2.0}, {0.0, s.disc / 2.0}, {-s.plate - 7.0 * mm, up + 7.0 * mm}));
        if (s.pilotHeight > 0.0) all.push_back(measured(side.id, K::Horizontal, {0.0, s.pilot / 2.0}, {s.pilotHeight, s.pilot / 2.0}, {s.pilotHeight + 8.0 * mm, up + 7.0 * mm}));
        all.push_back(measured(side.id, K::Vertical, {s.pilotHeight, -s.pilot / 2.0}, {s.pilotHeight, s.pilot / 2.0}, {end + 18.0 * mm, 0.0}, kRound));
        all.push_back(measured(side.id, K::Vertical, {0.0, -s.disc / 2.0}, {0.0, s.disc / 2.0}, {end + 27.0 * mm, 0.0}, kRound));
    }
    if (geared) {
        // The housing of the gears: its length from the mounting face, its height over the axis; how much lower the motor stands.
        all.push_back(measured(side.id, K::Horizontal, {-s.gearLength, s.gearTop}, {0.0, half}, {-s.gearLength / 2.0, up + (s.disc > 0.0 ? 15.0 : 7.0) * mm}));
        if (std::abs(low_) > 0.05) all.push_back(measured(side.id, K::Vertical, {-s.body, -low_}, {end, 0.0}, {-s.body - 8.0 * mm, low_ < 0.0 ? -low_ / 2.0 : -low_ / 2.0 + 7.0 * mm}));
        if (fore > 0.0) all.push_back(measured(side.id, K::Horizontal, {-s.gearLength - fore, -low_ + s.foreDrop + s.foreAbove * 0.5}, {-s.gearLength, s.gearTop}, {-s.gearLength - fore / 2.0, up + (s.disc > 0.0 ? 15.0 : 7.0) * mm}));
        core::Annotation centre;
        centre.view = side.id, centre.kind = K::CentreLine, centre.points = {{-s.body - 3.0 * mm, -low_}, {-s.gearLength - fore, -low_}};
        all.push_back(std::move(centre));
    }
    // From the shaft: the height of the axis and of the box; the feet, or the holes of the flange.
    const double out_ = -wide_ - 9.0 * mm;
    core::Annotation axis;
    axis.view = face.id, axis.kind = K::CentreLine, axis.points = {{-wide_ - 3.0 * mm, 0.0}, {right + 3.0 * mm, 0.0}};
    all.push_back(axis);
    axis.points = {{0.0, -down - 3.0 * mm}, {0.0, up + 3.0 * mm}};
    all.push_back(std::move(axis));
    if (geared) {
        if (s.boxHeight > r) all.push_back(measured(face.id, K::Horizontal, {0.0, 0.0}, {s.boxHeight, -low_}, {s.boxHeight / 2.0, up + 9.0 * mm}));
        all.push_back(measured(face.id, K::Vertical, {0.0, 0.0}, {0.0, s.gearTop}, {out_, s.gearTop / 2.0}));
        if (!feet || s.gearWidth > s.footWidth + 0.5) all.push_back(measured(face.id, K::Horizontal, {-s.gearWidth / 2.0, 0.0}, {s.gearWidth / 2.0, 0.0}, {0.0, floor_ - (feet ? 25.0 : 17.0) * mm}));
        if (!feet && s.gearBottom > 0.0) all.push_back(measured(face.id, K::Vertical, {0.0, -s.gearBottom}, {0.0, 0.0}, {out_, -s.gearBottom / 2.0}));
    } else if (s.boxHeight > r) all.push_back(measured(face.id, K::Vertical, {0.0, 0.0}, {0.0, s.boxHeight}, {out_, s.boxHeight / 2.0}));
    if (feet) {
        all.push_back(measured(face.id, K::Vertical, {0.0, -s.height}, {0.0, 0.0}, {out_, -s.height / 2.0}));
        for (const double x : {-s.footAcross / 2.0, s.footAcross / 2.0}) {
            core::Annotation hole;
            hole.view = face.id, hole.kind = K::CentreLine, hole.points = {{x, -s.height - 2.0 * mm}, {x, -s.height + (s.footThickness > 0.0 ? s.footThickness : s.height * 0.11) + 3.0 * mm}};
            all.push_back(std::move(hole));
        }
        all.push_back(measured(face.id, K::Horizontal, {-s.footAcross / 2.0, -s.height}, {s.footAcross / 2.0, -s.height}, {0.0, floor_ - 9.0 * mm}));
        if (s.footWidth > 0.0) all.push_back(measured(face.id, K::Horizontal, {-s.footWidth / 2.0, -s.height}, {s.footWidth / 2.0, -s.height}, {0.0, floor_ - 17.0 * mm}));
    }
    if (s.disc > 0.0 && s.circle > 0.0) {
        // The hole its leader points at: right below, the nearest to the middle when there are more than four.
        const double angle = kTurn / 2.0 / s.holes(), at = s.circle / 2.0 * std::sin(angle), low = s.circle / 2.0 * std::cos(angle);
        const std::string times = std::to_string(s.holes()) + "\xC3\x97 ";
        core::Annotation ring;
        ring.view = face.id, ring.kind = K::Sketch, ring.shape = core::SketchShape::Polyline, ring.line = core::PaperLine::Centre, ring.closed = true;
        for (int i = 0; i < 72; ++i) ring.points.push_back({s.circle / 2.0 * std::cos(i * kTurn / 72.0), s.circle / 2.0 * std::sin(i * kTurn / 72.0)});
        all.push_back(std::move(ring));
        core::Annotation circle;
        circle.view = face.id, circle.kind = K::Note, circle.points = {{-s.circle / 2.0 * std::sqrt(0.75), -s.circle / 4.0}};
        circle.text = kRound + number(s.circle, sheet), circle.place = {-wide_ - 6.0 * mm, -down - 7.0 * mm};
        all.push_back(std::move(circle));
        core::Annotation hole;
        hole.view = face.id, hole.place = {at + 6.0 * mm, -down - 7.0 * mm};
        if (s.hole > 0.0) hole.kind = K::Diameter, hole.centre = {at, -low}, hole.radius = s.hole / 2.0, hole.prefix = times;
        else {  // tapped into the face (B14)
            hole.kind = K::Note, hole.points = {{at, -low}};
            hole.text = times + "M" + number(s.thread, sheet) + (s.threadDepth > 0.0 ? " \xC3\x97 " + number(s.threadDepth, sheet) : std::string());
        }
        all.push_back(std::move(hole));
    }
    std::string words;
    if (feet) words = "4\xC3\x97 " + std::string(kRound) + number(s.footHole, sheet);
    if (s.keyWidth > 0.0) words += (words.empty() ? "" : "\n") + std::string("DIN 6885 \xE2\x80\x93 ") + number(s.keyWidth, sheet) + " \xC3\x97 " + number(s.keyHeight, sheet) + (s.keyLength > 0.0 ? " \xC3\x97 " + number(s.keyLength, sheet) : std::string()) + (s.keyOver > 0.0 ? " (" + number(s.keyOver, sheet) + ")" : std::string());
    if (s.shaftThread > 0.0) words += (words.empty() ? "" : "\n") + std::string("DIN 332 \xE2\x80\x93 M") + number(s.shaftThread, sheet) + (s.shaftThreadDepth > 0.0 ? " \xC3\x97 " + number(s.shaftThreadDepth, sheet) : std::string());
    if (!words.empty()) {
        core::Annotation note;
        note.view = 0, note.kind = K::Note, note.text = words, note.place = {28.0, margin + (feet ? 14.0 : 9.0)};
        all.push_back(std::move(note));
    }
    put(drawing, std::move(all));
    core::Document out(core::DocumentType::Drawing, "Product");
    out.setDrawing(std::move(drawing));
    return out;
}

// A geared motor with its output beside or square to its motor. Seen along the output and from its side.
core::Document unitDrawing(const std::string& file, const core::DriveShape& s, const core::Sheet& fresh) {
    core::Drawing drawing;
    core::Sheet& sheet = drawing.sheets[0];
    sheet = fresh;
    sheet.views.clear(), sheet.annotations.clear();
    sheet.format = core::SheetFormat::A4, sheet.landscape = true;
    const auto paper = sheet.size();
    const double margin = core::styleOf(sheet.standard).margin, low = margin + 38.0;
    const bool feet = s.feet(), angled = s.angled();
    const double r = s.frame / 2.0, worm = s.motorRise - s.motorDrop, axis = worm + (s.turned() ? s.foreRise : s.fore() ? -s.foreDrop : 0.0), end = s.shoulder(), half = s.shaft / 2.0, floor_ = feet ? s.height : s.gearBottom;
    const bool turned = s.turned();
    const double fore = s.fore() && !turned ? s.foreLength : 0.0;  // in line
    const double back = s.rear(), disc = s.disc / 2.0;
    const double up = std::max({s.gearTop, axis + r, disc, s.fore() ? worm + s.foreAbove : 0.0}), down = std::max({floor_, r - axis, disc, s.fore() ? s.foreBelow - worm : 0.0});
    const double start = s.motorStart() + fore, turnedAt = s.motorStart() + s.foreSide;  // where the motor begins; the middle of one that lies along the output
    // Along the output, then across it.
    const double from = turned ? -s.motorDepth - s.foreLength - s.motorLength : angled ? -std::max(back, s.motorDepth + r) : -std::max(s.body, back);
    const double to = std::max({end, s.pilotHeight, turned ? s.foreFront - s.motorDepth : angled ? s.boxHeight - s.motorDepth : 0.0, s.sideFeet() ? s.sideAhead + (s.sideLength - s.sideAlong) / 2.0 : 0.0});
    const double left_ = -std::max({angled ? s.gearFront : s.gearWidth / 2.0, disc, s.sideFeet() ? s.sideWidth / 2.0 : 0.0});
    const double right_ = turned ? turnedAt + std::max({s.boxHeight, r, s.foreWidth / 2.0}) : angled ? start + s.motorLength : std::max({s.gearWidth / 2.0, disc, r, s.boxHeight, s.sideFeet() ? s.sideWidth / 2.0 : 0.0});
    const double deep = to - from, wide = right_ - left_;
    const auto scale = core::fittingScale(deep + wide, up + down, paper[0] - 2.0 * margin - 122.0, paper[1] - margin - low - 52.0);
    sheet.scaleNumerator = scale[0], sheet.scaleDenominator = scale[1];
    const double k = sheet.scale(), mm = 1.0 / k;
    const bool third = sheet.projection == core::Projection::ThirdAngle;
    core::DrawingView side = seenFrom(drawing, file, "left"), face = seenFrom(drawing, file, "front");
    const double gap = s.disc > 0.0 ? 60.0 : 46.0, left = (paper[0] - (deep + wide) * k - gap) / 2.0 + (third ? 0.0 : 3.0), middle = low + (paper[1] - margin - low) / 2.0 + 3.0;
    side.position = {third ? left + deep * k / 2.0 : left + wide * k + gap + deep * k / 2.0, middle};
    face.position = {third ? left + deep * k + gap + wide * k / 2.0 : left + wide * k / 2.0, middle};
    side.tangentLines = face.tangentLines = false;
    sheet.views = {side, face};
    std::vector<core::Annotation> all;
    const auto flat = [&](core::ViewId view, core::Point2 a, core::Point2 b, double y, const char* prefix = "") { all.push_back(measured(view, K::Horizontal, a, b, {(a.x + b.x) / 2.0, y}, prefix)); };
    const auto tall = [&](core::ViewId view, core::Point2 a, core::Point2 b, double x, const char* prefix = "") { all.push_back(measured(view, K::Vertical, a, b, {x, (a.y + b.y) / 2.0}, prefix)); };
    const auto centre = [&](core::ViewId view, core::Point2 a, core::Point2 b) {
        core::Annotation line;
        line.view = view, line.kind = K::CentreLine, line.points = {a, b};
        all.push_back(std::move(line));
    };
    const auto below = [&](int row) { return -down - (9.0 + 8.0 * row) * mm; };
    const auto above = [&](int row) { return up + (7.0 + 8.0 * row) * mm; };
    centre(side.id, {from - 3.0 * mm, 0.0}, {to + 3.0 * mm, 0.0});
    centre(face.id, {left_ - 3.0 * mm, 0.0}, {(angled ? s.gearBack : right_) + 3.0 * mm, 0.0});
    centre(face.id, {0.0, -down - 3.0 * mm}, {0.0, up + 3.0 * mm});
    if (turned) centre(face.id, {turnedAt - 4.0 * mm, axis}, {turnedAt + 4.0 * mm, axis}), centre(face.id, {turnedAt, axis - 4.0 * mm}, {turnedAt, axis + 4.0 * mm}), centre(side.id, {from - 3.0 * mm, axis}, {-s.motorDepth - s.foreLength, axis});
    else if (angled) centre(face.id, {start, axis}, {right_ + 3.0 * mm, axis}), centre(side.id, {-s.motorDepth, axis - 4.0 * mm}, {-s.motorDepth, axis + 4.0 * mm});
    else centre(side.id, {from - 3.0 * mm, axis}, {-s.gearLength - fore, axis}), centre(face.id, {-4.0 * mm, axis}, {4.0 * mm, axis});

    // From the side: how deep it is, the shaft, the flange.
    const double floorAt = -floor_;
    int row = 0;
    if (feet) {
        for (const double z : {-s.footStart(), -s.footStart() - s.footAlong}) centre(side.id, {z, floorAt - 2.0 * mm}, {z, floorAt + 6.0 * mm});
        flat(side.id, {-s.footStart() - s.footAlong, floorAt}, {-s.footStart(), floorAt}, below(row));
        if (std::abs(s.footStart()) * k < 0.05) {
        } else if (s.footStart() * k >= 9.0) flat(side.id, {-s.footStart(), floorAt}, {0.0, -half}, below(row));
        else all.push_back(measured(side.id, K::Horizontal, {-s.footStart(), floorAt}, {0.0, -half}, {6.0 * mm, below(row)}));
        ++row;
    }
    const double mouth = s.disc > 0.0 ? -disc : s.pilot > 0.0 ? -s.pilot / 2.0 : -half;
    flat(side.id, {-s.gearFrom - s.gearDepth, floorAt * 0.8}, {0.0, mouth}, below(row));
    if (s.shoulder() > 0.0) all.push_back(measured(side.id, K::Horizontal, {0.0, mouth}, {end, -half}, {end * k < 9.0 ? end + 7.0 * mm : end / 2.0, below(row)}));
    ++row;
    if (!angled) flat(side.id, {-s.body, axis - r}, {end, s.hollow() && end <= s.pilotHeight ? mouth : -half}, below(row));
    if (s.disc > 0.0 && s.plate > 0.0) all.push_back(measured(side.id, K::Horizontal, {-s.plate, disc}, {0.0, disc}, {-s.plate - 7.0 * mm, above(0)}));
    if (s.pilotHeight > 0.0) all.push_back(measured(side.id, K::Horizontal, {0.0, s.pilot / 2.0}, {s.pilotHeight, s.pilot / 2.0}, {s.pilotHeight + 8.0 * mm, above(0)}));
    double out = std::max(to, 0.0) + 9.0 * mm;
    if (!s.hollow()) all.push_back(measured(side.id, K::Vertical, {end, -half}, {end, half}, {out, s.shaft * k >= 18.0 ? 0.0 : down * k < 14.0 ? half + 9.0 * mm : -half - 9.0 * mm}, kRound)), out += 9.0 * mm;
    if (s.pilot > 0.0) tall(side.id, {s.pilotHeight, -s.pilot / 2.0}, {s.pilotHeight, s.pilot / 2.0}, out, kRound), out += 9.0 * mm;
    if (s.disc > 0.0) tall(side.id, {0.0, -disc}, {0.0, disc}, out, s.flangeSide > 0.0 ? "" : kRound);
    if (s.cover > 0.0) all.push_back(measured(side.id, K::Horizontal, {-s.gearFrom - s.gearDepth - s.coverLength, -s.cover / 2.0}, {-s.gearFrom - s.gearDepth, floorAt * 0.8}, {-s.gearFrom - s.gearDepth - s.coverLength / 2.0, below(row - 1)}));
    if (s.sideFeet()) {
        // The feet for a wall: their holes are round from here.
        const double front = s.sideAhead, low_ = -s.sideLow, high = s.sideUp - s.sideLow;
        for (const double z : {front, front - s.sideAlong})
            for (const double y : {low_, high}) centre(side.id, {z - s.sideHole, y}, {z + s.sideHole, y}), centre(side.id, {z, y - s.sideHole}, {z, y + s.sideHole});
        flat(side.id, {front - s.sideAlong, high}, {front, high}, above(0));
        tall(side.id, {front, low_}, {front, high}, out);
        out += 9.0 * mm;
    }
    const double behind = from - 9.0 * mm;
    if (!angled) {
        tall(side.id, {-s.body, axis - r}, {-s.body, axis + r}, behind, kRound);
        tall(side.id, {end, 0.0}, {-s.body, axis}, behind - 9.0 * mm);
        if (fore > 0.0) flat(side.id, {-s.gearLength - fore, worm - s.foreBelow * 0.5}, {-s.gearLength, worm + s.foreAbove * 0.2}, above(1));
        if (std::abs(s.gearLength - s.gearFrom - s.gearDepth) > 0.05) flat(side.id, {-s.gearLength, axis + r * 0.8}, {0.0, s.disc > 0.0 ? disc : s.pilot > 0.0 ? s.pilot / 2.0 : half}, above(1));
    } else if (turned) {
        flat(side.id, {from, axis + r}, {0.0, half}, above(1));
        tall(side.id, {from, axis - r}, {from, axis + r}, behind, kRound);
    } else {
        flat(side.id, {-s.motorDepth, axis}, {0.0, s.disc > 0.0 ? disc : s.pilot > 0.0 ? s.pilot / 2.0 : half}, above(1));
    }
    if (s.armHole > 0.0) {
        centre(side.id, {-s.armFrom, s.armHeight - 4.0 * mm}, {-s.armFrom, s.armHeight + 4.0 * mm});
        centre(side.id, {-s.armFrom - 4.0 * mm, s.armHeight}, {-s.armFrom + 4.0 * mm, s.armHeight});
        tall(side.id, {end, 0.0}, {-s.armFrom, s.armHeight}, std::max(to, 0.0) + (s.disc > 0.0 ? 36.0 : s.hollow() && s.pilot <= 0.0 ? 9.0 : 27.0) * mm);
    }

    // Along the output.
    const double beside = left_ - 9.0 * mm;
    tall(face.id, {0.0, floorAt}, {0.0, 0.0}, beside);
    tall(face.id, {0.0, 0.0}, {0.0, s.gearTop}, beside);
    row = 0;
    if (angled) {
        if (feet) {
            const double first = s.footFront > 0.0 ? s.footFront : s.footAcross / 2.0;
            if (s.footMiddle > 0.0) centre(face.id, {s.footMiddle - first, floorAt - 2.0 * mm}, {s.footMiddle - first, floorAt + 6.0 * mm});
            for (const double x : {-first, s.footAcross - first}) centre(face.id, {x, floorAt - 2.0 * mm}, {x, floorAt + 6.0 * mm});
            // Short ones stand outside their arrows.
            const double second = s.footAcross - first, room = 9.0 * mm;
            all.push_back(measured(face.id, K::Horizontal, {-first, floorAt}, {0.0, 0.0}, {first < room ? -first - 6.0 * mm : -first / 2.0, below(row)}));
            all.push_back(measured(face.id, K::Horizontal, {0.0, 0.0}, {second, floorAt}, {second < room ? second + 6.0 * mm : second / 2.0, below(row)}));
            ++row;
        }
        flat(face.id, {-s.gearFront, 0.0}, {0.0, 0.0}, below(row));
        flat(face.id, {0.0, 0.0}, {s.gearBack, floorAt * 0.5}, below(row));
        ++row;
        if (turned) {
            flat(face.id, {0.0, 0.0}, {turnedAt, axis}, below(row));
            tall(face.id, {s.gearBack, 0.0}, {turnedAt, axis}, right_ + 9.0 * mm);
        } else {
            if (fore > 0.0) flat(face.id, {s.gearBack, floorAt * 0.5}, {start, worm - s.foreBelow * 0.5}, below(row - 1));
            flat(face.id, {-s.gearFront, 0.0}, {right_, axis - r}, below(row));
            tall(face.id, {right_, axis - r}, {right_, axis + r}, right_ + 9.0 * mm, kRound);
        }
        if (!turned && std::abs(axis) > 0.05) all.push_back(measured(face.id, K::Vertical, {s.gearBack, 0.0}, {right_, axis}, {right_ + 18.0 * mm, std::abs(axis) * k < 14.0 ? std::min(axis, 0.0) - 8.0 * mm : axis / 2.0}));
        if (!turned && s.boxHeight > r) flat(side.id, {-s.motorDepth, axis}, {s.boxHeight - s.motorDepth, axis}, above(2));
    } else {
        const double wall = s.sideFeet() ? 0.0 : floorAt * 0.7;  // clear of the feet at the sides
        flat(face.id, {-s.gearWidth / 2.0, wall}, {s.gearWidth / 2.0, wall}, below(0));
        if (s.sideFeet()) flat(face.id, {-s.sideWidth / 2.0, -s.sideLow}, {s.sideWidth / 2.0, -s.sideLow}, below(1));
        if (s.boxHeight > r) all.push_back(measured(face.id, K::Horizontal, {0.0, 0.0}, {s.boxHeight, axis}, {s.boxHeight * 0.72, above(0)}));
    }
    if (s.circle > 0.0 && (s.hole > 0.0 || s.thread > 0.0)) {
        // The hole its leader points at: the nearest to the upper right.
        double angle = 0.0, least = 1e9;
        for (int i = 0; i < s.holes(); ++i)
            if (const double off = 1.0 - std::cos(s.holeAt(i) - kTurn * 0.15); off < least) least = off, angle = s.holeAt(i);
        const double at = s.circle / 2.0 * std::cos(angle), lowest = s.circle / 2.0 * std::sin(angle);
        const std::string times = std::to_string(s.holes()) + "\xC3\x97 ";
        core::Annotation ring;
        ring.view = face.id, ring.kind = K::Sketch, ring.shape = core::SketchShape::Polyline, ring.line = core::PaperLine::Centre, ring.closed = true;
        for (int i = 0; i < 72; ++i) ring.points.push_back({s.circle / 2.0 * std::cos(i * kTurn / 72.0), s.circle / 2.0 * std::sin(i * kTurn / 72.0)});
        all.push_back(std::move(ring));
        core::Annotation circle;
        circle.view = face.id, circle.kind = K::Note, circle.points = {{-s.circle / 2.0 * std::sqrt(0.5), s.circle / 2.0 * std::sqrt(0.5)}};
        circle.text = kRound + number(s.circle, sheet), circle.place = {left_ - 4.0 * mm, above(0)};
        all.push_back(std::move(circle));
        core::Annotation hole;
        hole.view = face.id, hole.kind = K::Note, hole.points = {{at, lowest}}, hole.place = {std::max(at, 4.0 * mm) + 8.0 * mm, above(angled ? 0 : 1)};
        hole.text = times + (s.hole > 0.0 ? kRound + number(s.hole, sheet) : "M" + number(s.thread, sheet) + (s.threadDepth > 0.0 ? " \xC3\x97 " + number(s.threadDepth, sheet) : std::string()));
        all.push_back(std::move(hole));
    }
    std::string words;
    const auto say = [&](const std::string& each) { words += (words.empty() ? "" : "\n") + each; };
    if (feet) say((s.footMiddle > 0.0 ? "6\xC3\x97 " : "4\xC3\x97 ") + std::string(kRound) + number(s.footHole, sheet));
    if (s.armHole > 0.0) say(kRound + number(s.armHole, sheet) + (s.armWidth > 0.0 ? " \xC3\x97 " + number(s.armWidth, sheet) : std::string()));
    if (s.sideFeet()) say("2 \xC3\x97 4\xC3\x97 " + std::string(kRound) + number(s.sideHole, sheet));
    if (s.socket > 0.0) say(kRound + number(s.socket, sheet) + " \xC3\x97 " + number(s.socketDepth, sheet));
    if (s.cover > 0.0) say(kRound + number(s.cover, sheet) + " \xC3\x97 " + number(s.coverLength, sheet));
    if (s.hollow()) {
        say(kRound + number(s.bore, sheet) + " H7 / " + kRound + number(s.shaft, sheet) + " \xC3\x97 " + number(s.boreLength, sheet));
        if (s.keyWidth > 0.0) say("DIN 6885 \xE2\x80\x93 " + number(s.keyWidth, sheet) + (s.keyOver > 0.0 ? " (" + number(s.keyOver, sheet) + ")" : std::string()));
    } else {
        if (s.keyWidth > 0.0) say("DIN 6885 \xE2\x80\x93 " + number(s.keyWidth, sheet) + " \xC3\x97 " + number(s.keyHeight, sheet) + (s.keyLength > 0.0 ? " \xC3\x97 " + number(s.keyLength, sheet) : std::string()) + (s.keyOver > 0.0 ? " (" + number(s.keyOver, sheet) + ")" : std::string()));
        if (s.shaftThread > 0.0) say("DIN 332 \xE2\x80\x93 M" + number(s.shaftThread, sheet) + (s.shaftThreadDepth > 0.0 ? " \xC3\x97 " + number(s.shaftThreadDepth, sheet) : std::string()));
    }
    if (!words.empty()) {
        core::Annotation note;
        note.view = 0, note.kind = K::Note, note.text = words, note.place = {28.0, margin + 14.0 + 5.3 * std::max<std::ptrdiff_t>(0, std::count(words.begin(), words.end(), '\n') - 2)};
        all.push_back(std::move(note));
    }
    put(drawing, std::move(all));
    core::Document made(core::DocumentType::Drawing, "Product");
    made.setDrawing(std::move(drawing));
    return made;
}

}  // namespace

core::Document driveDrawing(DrawingBuilder& builder, const std::string& file, const core::DriveShape& s, const core::Sheet& fresh) {
    if (s.unit()) return unitDrawing(file, s, fresh);
    if (s.iec()) return iecDrawing(file, s, fresh);
    core::Drawing drawing;
    core::Sheet& sheet = drawing.sheets[0];
    sheet = fresh;
    sheet.views.clear(), sheet.annotations.clear();
    sheet.format = core::SheetFormat::A4, sheet.landscape = true;
    if (sheet.titleHeight <= 0.0) sheet.titleHeight = 5.0;
    const auto paper = sheet.size();
    const double margin = core::styleOf(sheet.standard).margin, low = margin + sheet.titleBlock.layout.height + (sheet.titleBlock.layout.cells.empty() ? 36.0 : 0.0);
    const double across = s.across(), half = across / 2.0;
    // Room for three rows of dimensions round the views, and between them.
    const double wide = paper[0] - 2.0 * margin - 105.0, high = paper[1] - margin - low - 52.0;
    // The shaft points to the right; its end is seen from there: to the right of it in third angle.
    core::DrawingView side = seenFrom(drawing, file, "left"), face = seenFrom(drawing, file, "front");
    // A maker's own model has connectors that reach past its flange: the room for them is measured.
    std::array<double, 4> along{-s.body, -across / 2.0, s.shaftLength, across / 2.0}, end_{-across / 2.0, -across / 2.0, across / 2.0, across / 2.0};
    if (!s.model.empty()) {
        sheet.views = {side, face};
        builder.prefetchProjections(drawing, 0);  // side by side
        for (const auto& [view, box] : {std::pair{&side, &along}, std::pair{&face, &end_}})
            if (const ProjectedView* seen = builder.viewProjection(drawing, *view); seen != nullptr && !seen->edges.empty())
                for (std::size_t i = 0; i < 4; ++i) (*box)[i] = i < 2 ? std::min((*box)[i], seen->box[i]) : std::max((*box)[i], seen->box[i]);
    }
    const double up = std::max(along[3], end_[3]), down = -std::min(along[1], end_[1]), length = along[2] - along[0], width = end_[2] - end_[0];
    const auto scale = core::fittingScale(length + width, up + down, wide, high);
    sheet.scaleNumerator = scale[0], sheet.scaleDenominator = scale[1];
    const double k = sheet.scale();
    const bool third = sheet.projection == core::Projection::ThirdAngle;

    const double used = (length + width) * k + 60.0, left = (paper[0] - used) / 2.0, middle = low + (paper[1] - margin - low) / 2.0 + 4.0;
    const double sideAt = third ? left + length * k / 2.0 : left + width * k + 60.0 + length * k / 2.0, faceAt = third ? left + length * k + 60.0 + width * k / 2.0 : left + width * k / 2.0;
    // From the left the paper's x is the model's Z: the mounting face at 0, the shaft beyond it.
    side.position = {sideAt, middle}, face.position = {faceAt, middle};
    side.tangentLines = face.tangentLines = false;
    sheet.views = {side, face};

    std::vector<core::Annotation> all;
    const double mm = 1.0 / k;
    const auto below = [&](double from, double to, int row) { return measured(side.id, K::Horizontal, {from, -half}, {to, -half}, {(from + to) / 2.0, -down - (10.0 + 8.0 * row) * mm}); };
    const auto above = [&](double from, double to, double y, int row, double shift = 0.0) { return measured(side.id, K::Horizontal, {from, y}, {to, y}, {(from + to) / 2.0 + shift * mm, up + (8.0 + 7.0 * row) * mm}); };
    const double end = s.shaftLength;
    // Lengths: the body behind its mounting face, the shaft before it, all of it.
    {
        core::Annotation body = below(-s.body, 0.0, 0), shaft = measured(side.id, K::Horizontal, {0.0, -s.pilot / 2.0}, {end, -s.shaft / 2.0}, {end / 2.0, -down - 10.0 * mm});
        core::Annotation whole = measured(side.id, K::Horizontal, {-s.body, -s.back() / 2.0}, {end, -s.shaft / 2.0}, {(end - s.body) / 2.0, -down - 18.0 * mm});
        body.points[0].y = -s.back() / 2.0;
        all.push_back(std::move(body)), all.push_back(std::move(shaft)), all.push_back(std::move(whole));
    }
    if (s.plate > 0.0) all.push_back(above(-s.plate, 0.0, s.square / 2.0, 0, -9.0));
    if (s.pilotHeight > 0.0) all.push_back(measured(side.id, K::Horizontal, {0.0, s.pilot / 2.0}, {s.pilotHeight, s.pilot / 2.0}, {s.pilotHeight + 7.0 * mm, up + 8.0 * mm}));
    if (s.housingLength > 0.0 && s.housingLength < s.body) all.push_back(above(-s.housingLength, 0.0, s.round / 2.0, 1));
    // Diameters: the shaft's by its end, the pilot's beyond it, a round housing's behind.
    all.push_back(measured(side.id, K::Vertical, {end, -s.shaft / 2.0}, {end, s.shaft / 2.0}, {end + 9.0 * mm, s.shaft * k < 18.0 ? s.shaft / 2.0 + 9.0 * mm : 0.0}, kRound));
    all.push_back(measured(side.id, K::Vertical, {s.pilotHeight, -s.pilot / 2.0}, {s.pilotHeight, s.pilot / 2.0}, {end + 18.0 * mm, 0.0}, kRound));
    if (s.round > 0.0) all.push_back(measured(side.id, K::Vertical, {s.motorSide() ? -s.housingLength : -s.body, -s.round / 2.0}, {s.motorSide() ? -s.housingLength : -s.body, s.round / 2.0}, {-s.body - 10.0 * mm, 0.0}, kRound));
    if (s.collar > 0.0 && s.collarLength > 0.0) all.push_back(measured(side.id, K::Horizontal, {s.collarLength, s.collar / 2.0}, {end, s.shaft / 2.0}, {(end + s.collarLength) / 2.0, up + 15.0 * mm}));
    // The face: its square, the holes' circle and the holes.
    if (s.square > 0.0) {
        all.push_back(measured(face.id, K::Horizontal, {-s.square / 2.0, -s.square / 2.0 + s.square * 0.2}, {s.square / 2.0, -s.square / 2.0 + s.square * 0.2}, {0.0, -down - 10.0 * mm}));
        all.push_back(measured(face.id, K::Vertical, {-s.square / 2.0 + s.square * 0.2, -s.square / 2.0}, {-s.square / 2.0 + s.square * 0.2, s.square / 2.0}, {end_[0] - 9.0 * mm, 0.0}));
    }
    if (s.circle > 0.0) {
        const double at = s.circle / 2.0 * std::sqrt(0.5);
        core::Annotation ring;
        ring.view = face.id, ring.kind = K::Sketch, ring.shape = core::SketchShape::Polyline, ring.line = core::PaperLine::Centre;
        for (int i = 0; i < 72; ++i) ring.points.push_back({s.circle / 2.0 * std::cos(i * kTurn / 72.0), s.circle / 2.0 * std::sin(i * kTurn / 72.0)});
        ring.closed = true;
        all.push_back(std::move(ring));
        // Said by a leader: a dimension across it would run over the shaft.
        core::Annotation circle;
        circle.view = face.id, circle.kind = K::Note, circle.points = {{-s.circle / 2.0 * 0.5, s.circle / 2.0 * std::sqrt(0.75)}};
        circle.text = kRound + number(s.circle, sheet), circle.place = {-half * 0.5 - 9.0 * mm, up + 8.0 * mm};
        all.push_back(std::move(circle));
        core::Annotation hole;
        hole.view = face.id, hole.kind = K::Diameter, hole.centre = {at, at};
        hole.radius = (s.hole > 0.0 ? s.hole : s.thread) / 2.0;
        hole.prefix = std::to_string(s.holes()) + "\xC3\x97 ";
        if (s.hole <= 0.0) hole.text = "M" + number(s.thread, sheet) + (s.threadDepth > 0.0 ? " \xC3\x97 " + number(s.threadDepth, sheet) : std::string());
        hole.place = {at + 9.0 * mm, up + 7.0 * mm};
        all.push_back(std::move(hole));
    }
    // The key (and in brackets the height over it and the shaft) and the thread in the shaft's end: too small to dimension.
    std::string words;
    if (s.keyWidth > 0.0) words = "DIN 6885 \xE2\x80\x93 " + number(s.keyWidth, sheet) + " \xC3\x97 " + number(s.keyHeight, sheet) + (s.keyLength > 0.0 ? " \xC3\x97 " + number(s.keyLength, sheet) : std::string()) + (s.keyOver > 0.0 ? " (" + number(s.keyOver, sheet) + ")" : std::string());
    if (s.shaftThread > 0.0) words += (words.empty() ? "" : "\n") + std::string("DIN 332 \xE2\x80\x93 M") + number(s.shaftThread, sheet) + (s.shaftThreadDepth > 0.0 ? " \xC3\x97 " + number(s.shaftThreadDepth, sheet) : std::string());
    if (!words.empty()) {
        core::Annotation note;
        note.view = 0, note.kind = K::Note, note.text = words, note.place = {28.0, margin + 9.0};
        all.push_back(std::move(note));
    }
    put(drawing, std::move(all));
    if (!s.model.empty()) holdOn(builder, drawing);
    core::Document out(core::DocumentType::Drawing, "Product");
    out.setDrawing(std::move(drawing));
    return out;
}

core::Document slottedDrawing(DrawingBuilder& builder, const std::string& file, const core::SlottedProfile& p, double length, const core::Sheet& fresh) {
    (void)builder;
    core::Drawing drawing;
    core::Sheet& sheet = drawing.sheets[0];
    sheet = fresh;
    sheet.views.clear(), sheet.annotations.clear(), sheet.tables.clear();
    sheet.format = core::SheetFormat::A4, sheet.landscape = true;
    if (sheet.titleHeight <= 0.0) sheet.titleHeight = 5.0;
    const auto paper = sheet.size();
    const double margin = core::styleOf(sheet.standard).margin, low = margin + sheet.titleBlock.layout.height + (sheet.titleBlock.layout.cells.empty() ? 36.0 : 0.0);
    // The section on the left, as large as it goes; the piece on the right over the title block.
    const double left = margin + 32.0, wide = 0.5 * paper[0] - left, high = paper[1] - 2.0 * margin - 48.0;
    const auto scale = core::fittingScale(p.width, p.height, wide, high);
    sheet.scaleNumerator = scale[0], sheet.scaleDenominator = scale[1];
    const double k = sheet.scale(), mm = 1.0 / k, x = p.width / 2.0, y = p.height / 2.0;
    core::DrawingView face = seenFrom(drawing, file, "front"), piece = seenFrom(drawing, file, "isometric");
    face.position = {left + 4.0 + p.width * k / 2.0, margin + 22.0 + high / 2.0 + 2.0};
    piece.position = {0.74 * paper[0], low + (paper[1] - margin - low) * 0.72};
    const auto small = core::fittingScale((p.width + length) * 0.75, p.height + (p.width + length) * 0.5, 0.36 * paper[0], (paper[1] - margin - low) * 0.5);
    piece.scale = small[0] / small[1];
    face.tangentLines = piece.tangentLines = false;
    sheet.views = {face, piece};
    std::vector<core::Annotation> all;
    const double turn = std::min(p.corner, p.module * 0.2);
    all.push_back(measured(face.id, K::Horizontal, {-x, -y + turn}, {x, -y + turn}, {0.0, -y - 16.0 * mm}));
    all.push_back(measured(face.id, K::Vertical, {-x + turn, -y}, {-x + turn, y}, {-x - 16.0 * mm, 0.0}));
    // The opening of a slot on a side that has them, and how far the next one is.
    using P = core::SlottedProfile;
    const double s = (p.mouth > p.slot ? p.mouth : p.slot) / 2.0, first = -x + p.module / 2.0, second = -y + p.module / 2.0;
    if ((p.closed & P::Top) == 0) all.push_back(measured(face.id, K::Horizontal, {first - s, y}, {first + s, y}, {first + s + 9.0 * mm, y + 8.0 * mm}));
    if ((p.closed & P::Top) == 0 && p.width > p.module * 1.5) all.push_back(measured(face.id, K::Horizontal, {first + s, y}, {first + s + p.module, y}, {first + s + p.module / 2.0, y + 16.0 * mm}));
    else if ((p.closed & P::Right) == 0 && p.height > p.module * 1.5) all.push_back(measured(face.id, K::Vertical, {x, second + s}, {x, second + s + p.module}, {x + 10.0 * mm, second + s + p.module / 2.0}));
    put(drawing, std::move(all));
    // What its maker says of it.
    const core::SlottedValues v = core::valuesOf(p);
    core::DrawingTable table;
    table.id = 1, table.header = false, table.rowHeight = 6.0, table.widths = {24.0, 34.0};
    const auto row = [&](const std::string& name, double value, const char* unit) {
        if (value > 0.0) table.cells.push_back({name, number(value, sheet) + " " + unit});
    };
    if (!p.number.empty()) table.cells.push_back({"No.", p.number});
    row("A", v.area / 100.0, "cm\xC2\xB2"), row("Ix", v.ix / 1e4, "cm\xE2\x81\xB4"), row("Iy", v.iy / 1e4, "cm\xE2\x81\xB4"), row("It", v.it / 1e4, "cm\xE2\x81\xB4");
    row("m", v.mass, "kg/m");
    table.cells.push_back({"T-slot", number(p.slot, sheet) + " / " + p.screw});
    table.at = {paper[0] - margin - 58.0 - 4.0, low + 5.0};
    sheet.tables = {table};
    core::Document out(core::DocumentType::Drawing, "Product");
    out.setDrawing(std::move(drawing));
    return out;
}

core::Document robotDrawing(DrawingBuilder& builder, const std::string& file, const core::robot::RobotModel& robot, const core::Sheet& fresh) {
    core::Drawing drawing;
    core::Sheet& sheet = drawing.sheets[0];
    sheet = fresh;
    sheet.views.clear(), sheet.annotations.clear();
    sheet.format = core::SheetFormat::A3, sheet.landscape = true;
    const auto paper = sheet.size();
    const double margin = core::styleOf(sheet.standard).margin;
    // Most makers say how far the middle of the wrist gets, some how far the flange does: the one
    // that is nearer to what this one says.
    auto space = core::robot::reachEnvelope(robot, core::Transform{}, 120, true);
    if (!robot.delta && robot.reach > 0.0 && std::abs(space.reach - robot.reach) > 0.02 * robot.reach) {
        auto flange = core::robot::reachEnvelope(robot, core::Transform{}, 120, false);
        if (std::abs(flange.reach - robot.reach) < std::abs(space.reach - robot.reach)) space = std::move(flange);
    }
    // An arm with three parallel axes one after another (Universal Robots) turns its wrist in the
    // plane of the arm too, and its maker gives the space as a ball about the shoulder.
    if (const auto axes = robot.axes(); !robot.delta && robot.reach > 0.0 && axes.size() >= 6) {
        const std::vector<double> zero(axes.size(), 0.0);
        const auto poses = core::robot::linkPoses(robot, zero);
        const auto along = [&](std::size_t k) {
            const auto& joint = robot.joints[static_cast<std::size_t>(axes[k])];
            const auto& m = poses[static_cast<std::size_t>(joint.child)].m;
            std::array<double, 3> out{};
            for (std::size_t i = 0; i < 3; ++i) out[i] = m[4 * i] * joint.axis[0] + m[4 * i + 1] * joint.axis[1] + m[4 * i + 2] * joint.axis[2];
            return out;
        };
        const auto a = along(2), b = along(3);
        if (std::abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) > 0.999) {
            const double height = poses[static_cast<std::size_t>(robot.joints[static_cast<std::size_t>(axes[1])].child)].m[11];
            space = {};
            space.reach = robot.reach;
            for (int i = 0; i < 180; ++i) space.outer.push_back({robot.reach * std::cos(i * kTurn / 180.0), height + robot.reach * std::sin(i * kTurn / 180.0)});
        }
    }
    core::DrawingView side = seenFrom(drawing, file, "front"), top = seenFrom(drawing, file, "top");
    using Box = std::array<double, 4>;
    const auto boxOf = [&](const char* orientation) {
        // The robot itself, then all it reaches.
        core::Drawing alone;
        core::DrawingView view = seenFrom(alone, file, orientation);
        alone.sheets[0].views = {view};
        const ProjectedView* seen = builder.viewProjection(alone, view);
        return seen != nullptr ? seen->box : Box{-1.0, -1.0, 1.0, 1.0};
    };
    const Box ownSide = boxOf("front"), ownTop = boxOf("top");
    Box s = ownSide, t = ownTop;
    for (const auto* line : {&space.outer, &space.inner})
        for (const auto& p : *line) s = {std::min(s[0], p[0]), std::min(s[1], p[1]), std::max(s[2], p[0]), std::max(s[3], p[1])};
    const double reach = space.outer.empty() ? robot.reach : space.reach;
    t = {std::min(t[0], -reach), std::min(t[1], -reach), std::max(t[2], reach), std::max(t[3], reach)};
    const double sw = s[2] - s[0], sh = s[3] - s[1], tw = t[2] - t[0], th = t[3] - t[1];
    // The side view on the left, the one from above beside it, over the title block.
    const double low = margin + 42.0, wide = paper[0] - 2.0 * margin - 90.0, high = paper[1] - margin - low - 38.0;
    const auto scale = core::fittingScale(sw + tw, std::max(sh, th), wide, high);
    sheet.scaleNumerator = scale[0], sheet.scaleDenominator = scale[1];
    const double k = sheet.scale(), mm = 1.0 / k;
    const double used = (sw + tw) * k + 40.0, left = (paper[0] - used) / 2.0 + 8.0, middle = low + (paper[1] - margin - low) / 2.0 + 4.0;
    // A view's place is the middle of the robot itself on the paper.
    const auto placed = [&](const Box& own, const Box& all, double x) {
        return core::Point2{x + ((own[0] + own[2]) / 2.0 - (all[0] + all[2]) / 2.0) * k, middle + ((own[1] + own[3]) / 2.0 - (all[1] + all[3]) / 2.0) * k};
    };
    side.position = placed(ownSide, s, left + sw * k / 2.0), top.position = placed(ownTop, t, left + sw * k + 40.0 + tw * k / 2.0);
    side.tangentLines = top.tangentLines = side.centreMarks = top.centreMarks = side.centreLines = top.centreLines = false;
    sheet.views = {side, top};

    std::vector<core::Annotation> all;
    const auto line = [&](core::ViewId view, const std::vector<std::array<double, 2>>& points) {
        if (points.size() < 3) return;
        core::Annotation drawn;
        drawn.view = view, drawn.kind = K::Sketch, drawn.shape = core::SketchShape::Polyline, drawn.line = core::PaperLine::Phantom, drawn.closed = true;
        for (const auto& p : points) drawn.points.push_back({p[0], p[1]});
        all.push_back(std::move(drawn));
    };
    line(side.id, space.outer), line(side.id, space.inner);
    std::vector<std::array<double, 2>> round;
    for (int i = 0; i < 120; ++i) round.push_back({reach * std::cos(i * kTurn / 120.0), reach * std::sin(i * kTurn / 120.0)});
    line(top.id, round);
    // The space from side to side and from top to bottom, from the first axis and from the floor;
    // each dimension holds on to the outline where that is farthest.
    core::Point2 far, back, up, down;
    if (!space.outer.empty()) {
        const auto [left_, right_] = std::minmax_element(space.outer.begin(), space.outer.end(), [](const auto& a, const auto& b) { return a[0] < b[0]; });
        const auto [low_, high_] = std::minmax_element(space.outer.begin(), space.outer.end(), [](const auto& a, const auto& b) { return a[1] < b[1]; });
        back = {(*left_)[0], (*left_)[1]}, far = {(*right_)[0], (*right_)[1]}, down = {(*low_)[0], (*low_)[1]}, up = {(*high_)[0], (*high_)[1]};
    }
    const double under = s[1] - 9.0 * mm, beside = s[0] - 10.0 * mm;
    const auto vertical = [&](core::Point2 a, core::Point2 b) { all.push_back(measured(side.id, K::Vertical, a, b, {beside, (a.y + b.y) / 2.0})); };
    if (!space.outer.empty() && robot.delta) {
        // A parallel robot hangs over what it works on: its space's width and height, and how far under
        // its top it begins.
        all.push_back(measured(side.id, K::Horizontal, back, far, {0.0, under}, kRound));
        vertical(down, up), vertical(up, {0.0, ownSide[3]});
    } else if (!space.outer.empty()) {
        if (far.x > 1.0) all.push_back(measured(side.id, K::Horizontal, {0.0, far.y}, far, {far.x / 2.0, under}));
        if (back.x < -1.0) all.push_back(measured(side.id, K::Horizontal, back, {0.0, back.y}, {back.x / 2.0, under}));
        if (up.y > 1.0) vertical({0.0, 0.0}, up);
        if (down.y < -1.0) vertical(down, {0.0, 0.0});
    }
    if (!space.outer.empty()) {
        core::Annotation axis;
        axis.view = side.id, axis.kind = K::CentreLine, axis.points = {{0.0, s[1] - 3.0 * mm}, {0.0, s[3] + 3.0 * mm}};
        all.push_back(axis);
        const double out_ = reach + 3.0 * mm;
        axis.view = top.id, axis.points = {{-out_, 0.0}, {out_, 0.0}};
        all.push_back(axis);
        axis.points = {{0.0, -out_}, {0.0, out_}};
        all.push_back(std::move(axis));
    }
    // From above: how far it reaches all round.
    core::Annotation radius;
    radius.view = top.id, radius.kind = K::Aligned, radius.points = {{0.0, 0.0}, {reach * std::sqrt(0.5), reach * std::sqrt(0.5)}}, radius.prefix = "R";
    radius.place = {reach * 0.52, reach * 0.52};
    all.push_back(std::move(radius));
    // To a millimetre, as a data sheet says it.
    for (core::Annotation& each : all) each.decimals = 0;
    put(drawing, std::move(all));
    core::Document out(core::DocumentType::Drawing, "Product");
    out.setDrawing(std::move(drawing));
    return out;
}

core::Document wheelDrawing(DrawingBuilder& builder, const std::string& file, const std::map<std::string, double>& params, const core::Sheet& fresh) {
    (void)builder;
    const core::chain::WheelForm form = core::chain::wheelForm(params);
    const core::chain::BodySizes& body = form.body;
    const auto properties = core::chain::wheelProperties(params);
    core::Drawing drawing;
    core::Sheet& sheet = drawing.sheets[0];
    sheet = fresh;
    sheet.views.clear(), sheet.annotations.clear(), sheet.tables.clear();
    sheet.format = core::SheetFormat::A3, sheet.landscape = true;
    const auto paper = sheet.size();
    const double margin = core::styleOf(sheet.standard).margin;
    double radius = 0.0, low = 0.0, high = form.width;  // the largest, and from where to where it is
    for (const core::Loop& each : form.turned)
        for (const core::Point2& p : each.points) low = std::min(low, p.y), high = std::max(high, p.y), radius = form.teeth > 0 && &each == &form.turned.front() ? radius : std::max(radius, p.x);
    for (const core::Point2& p : form.slice.points) radius = std::max(radius, std::hypot(p.x, p.y));
    const double back = std::max(body.hubDiameter > 0.0 && body.back > 0.0 ? form.flange + body.back : 0.0, -low), front = std::max(form.width + (body.front > 0.0 ? form.flange + body.front : 0.0), high), deep = back + front;
    // Beside the table; the views stand on the left of it.
    const double tableWide = 94.0, wide = paper[0] - 2.0 * margin - tableWide - 118.0, tall = paper[1] - 2.0 * margin - 60.0;
    const auto scale = core::fittingScale(2.0 * radius + deep, 2.0 * radius, wide, tall);
    sheet.scaleNumerator = scale[0], sheet.scaleDenominator = scale[1];
    const double k = sheet.scale(), mm = 1.0 / k;
    const bool third = sheet.projection == core::Projection::ThirdAngle;
    core::DrawingView face = seenFrom(drawing, file, "front");
    core::DrawingView cut = face;
    cut.id = drawing.nextViewId++;
    cut.kind = core::ViewKind::Section, cut.parent = face.id, cut.letter = "A", cut.name = "Section A-A";
    cut.cut = {core::Point2{0.0, radius + 4.0 * mm}, core::Point2{0.0, -radius - 4.0 * mm}};
    const double gap = 46.0, used = (2.0 * radius + deep) * k + gap, left = margin + 20.0 + std::max(0.0, (paper[0] - 2.0 * margin - tableWide - 40.0 - used) / 2.0), middle = paper[1] / 2.0 + 14.0;
    (void)third;
    face.position = {left + radius * k, middle};
    cut.position = {left + 2.0 * radius * k + gap + deep * k / 2.0, middle};
    cut.offset = cut.position.x - face.position.x;
    face.tangentLines = cut.tangentLines = false;
    sheet.views = {face, cut};
    std::vector<core::Annotation> all;
    const auto ring = [&](double r) {
        core::Annotation out;
        out.view = face.id, out.kind = K::Sketch, out.shape = core::SketchShape::Polyline, out.line = core::PaperLine::Centre, out.closed = true;
        for (int i = 0; i < 120; ++i) out.points.push_back({r * std::cos(i * kTurn / 120.0), r * std::sin(i * kTurn / 120.0)});
        all.push_back(std::move(out));
    };
    const auto round = [&](double r, core::Point2 centre, core::Point2 place, const std::string& prefix = {}, const std::string& fit = {}) {
        core::Annotation out;
        out.view = face.id, out.kind = K::Diameter, out.centre = centre, out.radius = r, out.place = place, out.prefix = prefix;
        if (!fit.empty()) out.tolerance = core::ToleranceKind::Fit, out.fit = fit;
        all.push_back(std::move(out));
    };
    core::Annotation axis;
    axis.view = face.id, axis.kind = K::CentreLine;
    axis.points = {{-radius - 3.0 * mm, 0.0}, {radius + 3.0 * mm, 0.0}};
    all.push_back(axis);
    axis.points = {{0.0, -radius - 3.0 * mm}, {0.0, radius + 3.0 * mm}};
    all.push_back(axis);
    axis.view = cut.id, axis.points = {{-back - 3.0 * mm, 0.0}, {front + 3.0 * mm, 0.0}};
    all.push_back(std::move(axis));
    // From the front: the tips, the pitch circle, the bore with its keyway, the holes.
    const double slant = std::sqrt(0.5);
    {
        core::Annotation tips;
        tips.view = face.id, tips.kind = K::Note, tips.text = kRound + number(2.0 * radius, sheet), tips.place = {-radius * slant - 14.0 * mm, radius * slant + 14.0 * mm};
        // At the tooth nearest to where its leader comes from.
        const double at = form.teeth > 0 ? (std::round(kTurn * 0.375 / (kTurn / form.teeth) - 0.5) + 0.5) * kTurn / form.teeth : kTurn * 0.375;
        tips.points = {{radius * std::cos(at), radius * std::sin(at)}};
        all.push_back(std::move(tips));
    }
    if (const auto pitch = params.find("pitch"); form.teeth > 0 && pitch != params.end() && pitch->second > 0.0) ring(core::chain::pitchDiameter(params) / 2.0);
    if (body.holes > 0.0) {
        ring(body.holeCircle / 2.0);
        const double a = kTurn / 4.0 + kTurn * (form.holes - 1 + 0.5) / form.holes, r = body.holeCircle / 2.0;
        round(body.holes / 2.0, {r * std::cos(a), r * std::sin(a)}, {radius * slant + 10.0 * mm, radius * slant + 16.0 * mm}, std::to_string(form.holes) + "\xC3\x97 ");
        core::Annotation circle;
        circle.view = face.id, circle.kind = K::Note, circle.points = {{-r * slant, -r * slant}};
        circle.text = kRound + number(body.holeCircle, sheet), circle.place = {-radius * slant - 14.0 * mm, -radius * slant - 14.0 * mm};
        all.push_back(std::move(circle));
    }
    double bore = 0.0, top = 0.0;
    std::string keyed;
    if (form.hole.isCircle) bore = top = form.hole.radius;
    for (const core::Point2& p : form.hole.points) top = std::max(top, p.y);
    const auto kind = params.find("shaft");
    const int shaft = kind == params.end() ? 0 : static_cast<int>(std::lround(kind->second));
    if (!form.hole.isCircle && !form.hole.points.empty() && (shaft == 1 || shaft == 2)) {
        bore = params.at("bore") / 2.0;
        if (const auto key = core::gear::keywayFor(2.0 * bore)) {
            keyed = "DIN 6885 \xE2\x80\x93 " + number(key->width, sheet) + " JS9";
            if (shaft == 1) all.push_back(measured(cut.id, K::Vertical, {-back, -bore}, {-back, top}, {-back - 9.0 * mm, 0.0}));
        }
    }
    if (bore > 0.0) round(bore, {0.0, 0.0}, {radius * slant + 14.0 * mm, -radius * slant - 14.0 * mm}, {}, "H7");
    // Cut: how wide, how long, the hub.
    const double under = -radius - 9.0 * mm, r0 = form.teeth > 0 ? form.turned.front().points[1].x : radius, hub = body.hubDiameter / 2.0;
    const auto along = [&](double from, double to, double y0, double y1, double y) {
        const double length = to - from;
        all.push_back(measured(cut.id, K::Horizontal, {from, y0}, {to, y1}, {length * k < 9.0 ? to + 8.0 * mm : (from + to) / 2.0, y}));
    };
    if (low < -0.01 || high > form.width + 0.01) along(low, high, -radius, -radius, under);
    else along(0.0, form.width, -std::min(r0, radius), -std::min(r0, radius), under);
    if (hub > 0.0) {
        along(-back, front, body.back > 0.0 ? -hub : -std::min(r0, radius), body.front > 0.0 ? -hub : -std::min(r0, radius), under - 9.0 * mm);
        const double x = body.front > 0.0 ? front : -back;
        all.push_back(measured(cut.id, K::Vertical, {x, -hub}, {x, hub}, {front + 10.0 * mm, 0.0}, kRound));
    }
    std::string words;
    const auto say = [&](const std::string& line) { words += (words.empty() ? "" : "\n") + line; };
    if (const auto it = properties.find("Bore"); it != properties.end() && bore <= 0.0) say(it->second);
    if (!keyed.empty()) say(keyed);
    if (body.tap > 0.0) say("M" + number(params.at("setScrew"), sheet) + " \xC3\x97 " + number(hub > 0.0 ? hub - bore : radius - bore, sheet));
    if (!words.empty()) {
        core::Annotation note;
        note.view = 0, note.kind = K::Note, note.text = words, note.place = {margin + 18.0, margin + 16.0};
        all.push_back(std::move(note));
    }
    put(drawing, std::move(all));
    if (auto table = core::gear::tableOf(properties, paper[0], paper[1])) {
        table->id = 1;
        sheet.tables = {*table};
    }
    core::Document out(core::DocumentType::Drawing, "Product");
    out.setDrawing(std::move(drawing));
    return out;
}

}  // namespace ctrl3d::geom
