// The chain and belt designer: roller, conveyor and lifting chains, timing and V-belts, cable carriers - worked
// out as they are typed, drawn round their wheels, made as an assembly that turns, put into the open one or
// led round wheels that stand in it.

#include "MainWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMenu>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextBrowser>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>

#include "ctrl3d/core/BeltDrive.h"
#include "ctrl3d/core/CableCarrier.h"
#include "ctrl3d/core/ChainDrive.h"
#include "ctrl3d/core/LiftChain.h"
#include "ctrl3d/geom/ProductDrawing.h"
#include "ctrl3d/io/ChainFiles.h"
#include "ctrl3d/io/DocumentFile.h"

namespace ch = ctrl3d::core::chain;
namespace bt = ctrl3d::core::belt;
namespace lf = ctrl3d::core::lift;
namespace cr = ctrl3d::core::carrier;
using ctrl3d::core::Loop;
using ctrl3d::core::Point2;

namespace {

void trace(QPainterPath& path, const Loop& loop, double x = 0.0, double y = 0.0, double turn = 0.0) {
    const double c = std::cos(turn), s = std::sin(turn);
    const std::vector<Point2> points = ctrl3d::core::outline(loop, 0.05);
    for (std::size_t i = 0; i < points.size(); ++i) {
        const QPointF at(x + points[i].x * c - points[i].y * s, -(y + points[i].x * s + points[i].y * c));
        if (i == 0) path.moveTo(at);
        else path.lineTo(at);
    }
    path.closeSubpath();
}

struct Picture {
    QPainterPath wheels, band, pins;
};

class DrivePreview : public QWidget {
public:
    explicit DrivePreview(QWidget* parent) : QWidget(parent) { setMinimumSize(460, 320); }
    void show(Picture picture) {
        m_picture = std::move(picture);
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), Qt::white);
        const QRectF box = m_picture.wheels.boundingRect().united(m_picture.band.boundingRect());
        if (box.isEmpty()) return;
        const double scale = 0.92 * std::min(width() / box.width(), height() / box.height());
        painter.translate(width() / 2.0, height() / 2.0);
        painter.scale(scale, scale);
        painter.translate(-box.center());
        QPen pen(QColor(20, 20, 20));
        pen.setCosmetic(true), pen.setWidthF(1.0);
        painter.setPen(pen);
        painter.setBrush(QColor(206, 210, 215));
        painter.drawPath(m_picture.wheels);
        painter.setBrush(QColor(90, 95, 102, 150));
        painter.drawPath(m_picture.band);
        painter.setBrush(Qt::white);
        painter.drawPath(m_picture.pins);
    }

private:
    Picture m_picture;
};

QDoubleSpinBox* spin(double low, double high, double value, int decimals, const QString& suffix = {}, const QString& none = {}) {
    auto* s = new QDoubleSpinBox;
    s->setRange(low, high);
    s->setDecimals(decimals);
    s->setValue(value);
    if (!suffix.isEmpty()) s->setSuffix(suffix);
    if (!none.isEmpty()) s->setSpecialValueText(none);
    return s;
}
QSpinBox* count(int low, int high, int value, const QString& none = {}) {
    auto* s = new QSpinBox;
    s->setRange(low, high);
    s->setValue(value);
    if (!none.isEmpty()) s->setSpecialValueText(none);
    return s;
}
QString fixed(double v, int digits = 2) { return QString::number(v, 'f', digits); }

// The body of a wheel beside its teeth.
struct BodyFields {
    QComboBox *shaft, *hub, *bush, *screw;
    QDoubleSpinBox *bore, *hubDiameter, *hubLength, *holeDiameter;
    QSpinBox* holes;
    ch::WheelBody body() const {
        static const double screws[] = {0, 3, 4, 5, 6, 8, 10, 12, 16};
        ch::WheelBody b;
        b.shaft = static_cast<ctrl3d::core::gear::Shaft>(shaft->currentIndex()), b.hub = static_cast<ctrl3d::core::gear::Hub>(hub->currentIndex());
        if (bush->currentIndex() > 0) b.bush = bush->currentText().toStdString();
        b.setScrew = b.bush.empty() ? screws[std::max(0, screw->currentIndex())] : 0.0;
        b.bore = bore->value(), b.hubDiameter = hubDiameter->value(), b.hubLength = hubLength->value(), b.holes = holes->value(), b.holeDiameter = holeDiameter->value();
        return b;
    }
};

// What a page works out from its fields.
struct Shown {
    QString title, html;
    std::vector<std::string> problems, warnings;
    Picture picture;
    std::vector<std::map<std::string, double>> wheels;  // those that can be made alone
    std::function<ch::Built(ch::BuildOptions)> build;
    std::vector<std::vector<QString>> others;  // rows of what else would do; the first cell chooses it
};

using Rows = std::vector<std::pair<QString, QString>>;
QString tableOf(const Rows& rows) {
    QString html = QStringLiteral("<table cellspacing=\"0\" cellpadding=\"2\">");
    for (const auto& [label, value] : rows) html += QStringLiteral("<tr><td>%1</td><td align=\"right\"><b>%2</b></td></tr>").arg(label.toHtmlEscaped(), value.toHtmlEscaped());
    return html + QStringLiteral("</table>");
}

template <class Fitted>
Picture pictureOf(const Fitted& f, const std::function<Loop(std::size_t)>& outline, double inside, double outside, bool pins, double pinRadius) {
    Picture out;
    out.wheels.setFillRule(Qt::OddEvenFill), out.band.setFillRule(Qt::OddEvenFill);
    for (std::size_t i = 0; i < f.runner.wheels.size() && i < f.layout.wheels.size(); ++i) trace(out.wheels, outline(i), f.runner.wheels[i].x, f.runner.wheels[i].y, i < f.turns.size() ? f.turns[i] * M_PI / 180.0 : 0.0);
    if (!f.runner.wheels.empty())
        for (const Loop& loop : ch::bandLoops(f.runner, inside, outside)) trace(out.band, loop);
    if (pins && f.runner.pitch > 0.0)
        for (double at = 0.0; at < f.length - 1e-6; at += f.runner.pitch) {
            const auto p = ctrl3d::core::runnerPoint(f.runner, at);
            out.pins.addEllipse(QPointF(p.x, -p.y), pinRadius, pinRadius);
        }
    return out;
}
Loop ringOf(double radius) {
    Loop loop;
    loop.isCircle = true, loop.radius = radius;
    return loop;
}

}  // namespace

void MainWindow::driveDesigner(const QString& mode) {
    QDialog dialog(this);
    dialog.setWindowTitle(tr("Chains and Belts"));
    dialog.resize(1240, 800);
    auto* top = new QHBoxLayout(&dialog);
    auto* left = new QVBoxLayout;
    top->addLayout(left, 0);
    auto* modes = new QComboBox(&dialog);
    modes->addItems({tr("Roller chain (ISO 606)"), tr("Timing belt"), tr("V-belt"), tr("Conveyor chain (ISO 1977)"), tr("Lifting chain (ISO 4347, DIN 8150)"), tr("Cable carrier")});
    left->addWidget(modes);
    auto* stack = new QStackedWidget(&dialog);
    left->addWidget(stack, 1);
    const QString choose = tr("Automatic"), usual = tr("Usual"), mm = tr(" mm");

    const auto bodyPage = [&](QTabWidget* tabs, const QString& title, double bore) {
        BodyFields f;
        auto* page = new QWidget;
        auto* form = new QFormLayout(page);
        f.shaft = new QComboBox, f.shaft->addItems(gearShafts()), f.shaft->setCurrentIndex(1);
        form->addRow(tr("Shaft:"), f.shaft);
        f.bore = spin(0.0, 500.0, bore, 2, mm), f.bore->setToolTip(tr("The shaft's diameter; with a taper bush the shaft in the bush. 0: no hole."));
        form->addRow(tr("Shaft size:"), f.bore);
        f.bush = new QComboBox, f.bush->addItem(tr("None"));
        for (const ch::TaperBush& b : ch::taperBushes()) f.bush->addItem(QString::fromStdString(b.name));
        form->addRow(tr("Taper bush:"), f.bush);
        f.hub = new QComboBox, f.hub->addItems(gearHubs()), f.hub->setCurrentIndex(1);
        form->addRow(tr("Hub:"), f.hub);
        f.hubDiameter = spin(0.0, 2000.0, 0.0, 2, mm, usual), form->addRow(tr("Hub diameter:"), f.hubDiameter);
        f.hubLength = spin(0.0, 2000.0, 0.0, 2, mm, usual), form->addRow(tr("Hub length:"), f.hubLength);
        f.screw = new QComboBox, f.screw->addItems(gearScrews(true)), form->addRow(tr("Set screw:"), f.screw);
        f.holes = count(0, 24, 0), form->addRow(tr("Lightening holes:"), f.holes);
        f.holeDiameter = spin(0.0, 1000.0, 0.0, 2, mm, tr("As large as fits")), form->addRow(tr("Lightening hole diameter:"), f.holeDiameter);
        tabs->addTab(page, title);
        return f;
    };
    // More wheels than two: a table, and which wheel gives way until the chain or belt closes.
    struct More {
        QTableWidget* table;
        QComboBox* moved;
        QDoubleSpinBox* angle;
        std::vector<ch::Wheel> wheels(bool diameters) const {
            std::vector<ch::Wheel> out;
            for (int row = 0; row < table->rowCount(); ++row) {
                const auto value = [&](int column) { return static_cast<QDoubleSpinBox*>(table->cellWidget(row, column))->value(); };
                ch::Wheel w;
                w.teeth = diameters ? 0 : static_cast<int>(value(0)), w.diameter = w.teeth > 0 ? 0.0 : value(1), w.x = value(2), w.y = value(3), w.body.bore = value(4);
                w.body.hub = ctrl3d::core::gear::Hub::None;
                out.push_back(w);
            }
            return out;
        }
    };
    std::function<void()> refresh = [] {};
    const auto morePage = [&](QTabWidget* tabs, bool teeth) {
        More m;
        auto* page = new QWidget;
        auto* box = new QVBoxLayout(page);
        m.table = new QTableWidget(0, 5);
        m.table->setHorizontalHeaderLabels({tr("Teeth"), tr("Diameter"), QStringLiteral("X"), QStringLiteral("Y"), tr("Shaft")});
        m.table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        m.table->setSelectionBehavior(QAbstractItemView::SelectRows);
        if (!teeth) m.table->setColumnHidden(0, true);
        auto* hint = new QLabel(tr("Tensioners and further wheels, from the middle of the first one. Without teeth a wheel is a plain roller; one that lies inside the others presses on the back."));
        hint->setWordWrap(true);
        box->addWidget(hint);
        box->addWidget(m.table, 1);
        auto* row = new QHBoxLayout;
        auto *add = new QPushButton(tr("Add Wheel")), *remove = new QPushButton(tr("Remove"));
        row->addWidget(add), row->addWidget(remove), row->addStretch(1);
        box->addLayout(row);
        auto* form = new QFormLayout;
        m.moved = new QComboBox, m.moved->addItems({tr("The second wheel"), tr("The last wheel added")});
        m.moved->setToolTip(tr("This one is moved until the chain or belt closes"));
        form->addRow(tr("Gives way:"), m.moved);
        m.angle = spin(-180.0, 180.0, 0.0, 1, QStringLiteral("°"));
        form->addRow(tr("Second wheel lies at:"), m.angle);
        box->addLayout(form);
        QTableWidget* table = m.table;
        connect(add, &QPushButton::clicked, &dialog, [table, teeth, &refresh, &dialog] {
            const int at = table->rowCount();
            table->insertRow(at);
            const double values[] = {teeth ? 15.0 : 0.0, 60.0, 150.0, 60.0, 15.0};
            for (int c = 0; c < 5; ++c) {
                auto* s = spin(c == 2 || c == 3 ? -20000.0 : 0.0, 20000.0, values[c], c == 0 ? 0 : 2);
                table->setCellWidget(at, c, s);
                QObject::connect(s, &QDoubleSpinBox::valueChanged, &dialog, [&refresh] { refresh(); });
            }
            refresh();
        });
        connect(remove, &QPushButton::clicked, &dialog, [table, &refresh] {
            table->removeRow(table->currentRow() >= 0 ? table->currentRow() : table->rowCount() - 1);
            refresh();
        });
        tabs->addTab(page, tr("More Wheels"));
        return m;
    };
    const auto pageOf = [&] {
        auto* tabs = new QTabWidget;
        auto* page = new QWidget;
        auto* form = new QFormLayout(page);
        tabs->addTab(page, tr("Drive"));
        stack->addWidget(tabs);
        return std::make_pair(tabs, form);
    };
    // Two wheels as rated, and the others round them.
    const auto withMore = [&](std::vector<ch::Wheel>& wheels, int& adjust, double& alongX, double& alongY, const More& more, bool diameters, std::vector<std::string>& problems) {
        const double a = more.angle->value() * M_PI / 180.0, centre = wheels[1].x;
        wheels[1].x = centre * std::cos(a), wheels[1].y = centre * std::sin(a);
        alongX = alongY = 0.0, adjust = 1;
        const std::vector<ch::Wheel> others = more.wheels(diameters);
        if (others.empty()) return false;
        const std::size_t gives = more.moved->currentIndex() == 0 ? 1 : 1 + others.size();
        wheels.insert(wheels.end(), others.begin(), others.end());
        const ch::Wheel wanted = wheels[gives];
        const std::string why = ch::putInOrder(wheels);
        if (!why.empty()) problems.push_back(why);
        for (std::size_t i = 0; i < wheels.size(); ++i)
            if (wheels[i].x == wanted.x && wheels[i].y == wanted.y) adjust = static_cast<int>(i);
        return true;
    };

    // ---- Roller chain
    const auto [chainTabs, chainForm] = pageOf();
    auto *cPower = spin(0.0, 10000.0, 3.0, 3, tr(" kW")), *cSpeed = spin(0.1, 20000.0, 500.0, 1, tr(" rpm")), *cRatio = spin(0.05, 20.0, 2.0, 3), *cCentre = spin(0.0, 50000.0, 0.0, 1, mm, tr("40 pitches")), *cApplication = spin(1.0, 3.0, 1.3, 2),
         *cHours = spin(100.0, 200000.0, 15000.0, 0, tr(" h"));
    auto *cTeeth = count(0, 300, 0, choose), *cDriven = count(0, 300, 0, choose), *cStrands = count(0, 3, 0, choose), *cLinks = count(0, 5000, 0, tr("By the distance"));
    auto *cSeries = new QComboBox, *cChain = new QComboBox;
    cSeries->addItems({tr("European (series B)"), tr("American (series A)")});
    cChain->addItem(choose);
    for (const ch::Size& s : ch::sizes()) cChain->addItem(QString::fromStdString(s.name));
    chainForm->addRow(tr("Power:"), cPower), chainForm->addRow(tr("Speed of the driving wheel:"), cSpeed), chainForm->addRow(tr("Ratio:"), cRatio);
    chainForm->addRow(tr("Application factor:"), cApplication), chainForm->addRow(tr("Life wanted:"), cHours), chainForm->addRow(tr("Series:"), cSeries), chainForm->addRow(tr("Chain:"), cChain), chainForm->addRow(tr("Strands:"), cStrands);
    chainForm->addRow(tr("Teeth of the driving wheel:"), cTeeth), chainForm->addRow(tr("Teeth of the driven wheel:"), cDriven), chainForm->addRow(tr("Centre distance wished:"), cCentre), chainForm->addRow(tr("Links:"), cLinks);
    cApplication->setToolTip(tr("1 for a smooth load, 1.4 for moderate shocks, 1.8 to 2.1 for heavy ones"));
    const BodyFields cFirst = bodyPage(chainTabs, tr("Driving Wheel"), 20.0), cSecond = bodyPage(chainTabs, tr("Driven Wheel"), 25.0);
    const More cMore = morePage(chainTabs, true);

    // ---- Timing belt
    const auto [timingTabs, timingForm] = pageOf();
    auto *tPower = spin(0.0, 1000.0, 1.1, 3, tr(" kW")), *tSpeed = spin(0.1, 40000.0, 1450.0, 1, tr(" rpm")), *tRatio = spin(0.05, 20.0, 2.0, 3), *tCentre = spin(0.0, 20000.0, 0.0, 1, mm, usual), *tApplication = spin(1.0, 3.0, 1.4, 2), *tWidth = spin(0.0, 500.0, 0.0, 1, mm, choose);
    auto *tTeeth = count(0, 400, 0, choose), *tDriven = count(0, 400, 0, choose), *tLength = count(0, 5000, 0, tr("By the distance"));
    auto *tFamily = new QComboBox, *tBelt = new QComboBox;
    tFamily->addItems({tr("Any"), QStringLiteral("T"), QStringLiteral("AT"), QStringLiteral("HTD"), QStringLiteral("GT"), QStringLiteral("Imperial")}), tFamily->setCurrentIndex(3);
    tBelt->addItem(choose);
    for (const bt::Timing& t : bt::timings()) tBelt->addItem(QString::fromStdString(t.name));
    timingForm->addRow(tr("Power:"), tPower), timingForm->addRow(tr("Speed of the driving wheel:"), tSpeed), timingForm->addRow(tr("Ratio:"), tRatio), timingForm->addRow(tr("Application factor:"), tApplication);
    timingForm->addRow(tr("Family:"), tFamily), timingForm->addRow(tr("Belt:"), tBelt), timingForm->addRow(tr("Belt width:"), tWidth), timingForm->addRow(tr("Teeth of the driving wheel:"), tTeeth), timingForm->addRow(tr("Teeth of the driven wheel:"), tDriven);
    timingForm->addRow(tr("Centre distance wished:"), tCentre), timingForm->addRow(tr("Teeth of the belt:"), tLength);
    const BodyFields tFirst = bodyPage(timingTabs, tr("Driving Wheel"), 14.0), tSecond = bodyPage(timingTabs, tr("Driven Wheel"), 19.0);
    const More tMore = morePage(timingTabs, true);

    // ---- V-belt
    const auto [veeTabs, veeForm] = pageOf();
    auto *vPower = spin(0.0, 2000.0, 7.5, 3, tr(" kW")), *vSpeed = spin(0.1, 10000.0, 1450.0, 1, tr(" rpm")), *vRatio = spin(0.05, 20.0, 2.0, 3), *vCentre = spin(0.0, 20000.0, 0.0, 1, mm, usual), *vApplication = spin(1.0, 3.0, 1.3, 2), *vHours = spin(100.0, 100000.0, 20000.0, 0, tr(" h")),
         *vFirst = spin(0.0, 3000.0, 0.0, 1, mm, choose), *vSecond = spin(0.0, 3000.0, 0.0, 1, mm, choose), *vLength = spin(0.0, 20000.0, 0.0, 0, mm, tr("By the distance"));
    auto* vBelts = count(0, 16, 0, choose);
    auto *vFamily = new QComboBox, *vBelt = new QComboBox;
    vFamily->addItems({tr("Any"), tr("Narrow (DIN 7753)"), tr("Classical (DIN 2215)")}), vFamily->setCurrentIndex(1);
    vBelt->addItem(choose);
    for (const bt::Vee& v : bt::vees()) vBelt->addItem(QString::fromStdString(v.name));
    veeForm->addRow(tr("Power:"), vPower), veeForm->addRow(tr("Speed of the driving wheel:"), vSpeed), veeForm->addRow(tr("Ratio:"), vRatio), veeForm->addRow(tr("Application factor:"), vApplication), veeForm->addRow(tr("Life wanted:"), vHours);
    veeForm->addRow(tr("Family:"), vFamily), veeForm->addRow(tr("Belt:"), vBelt), veeForm->addRow(tr("Belts side by side:"), vBelts), veeForm->addRow(tr("Datum diameter, driving:"), vFirst), veeForm->addRow(tr("Datum diameter, driven:"), vSecond);
    veeForm->addRow(tr("Centre distance wished:"), vCentre), veeForm->addRow(tr("Datum length:"), vLength);
    const BodyFields vOne = bodyPage(veeTabs, tr("Driving Wheel"), 28.0), vTwo = bodyPage(veeTabs, tr("Driven Wheel"), 35.0);
    const More vMore = morePage(veeTabs, false);

    // ---- Conveyor chain
    const auto [conveyorTabs, conveyorForm] = pageOf();
    auto *kLength = spin(100.0, 200000.0, 3000.0, 0, mm), *kRise = spin(0.0, 50000.0, 0.0, 0, mm), *kLoad = spin(0.0, 10000.0, 60.0, 1, tr(" kg/m")), *kCarried = spin(0.0, 5000.0, 10.0, 1, tr(" kg/m")), *kSpeed = spin(0.001, 5.0, 0.2, 3, tr(" m/s")), *kFriction = spin(0.0, 1.0, 0.0, 3, {}, tr("By the rollers")),
         *kSafety = spin(1.0, 50.0, 8.0, 1), *kApplication = spin(1.0, 3.0, 1.2, 2);
    auto *kChains = count(1, 8, 2), *kTeeth = count(6, 60, 8), *kEvery = count(1, 50, 2);
    auto *kRollers = new QComboBox, *kPitch = new QComboBox, *kForce = new QComboBox, *kAttachment = new QComboBox;
    kRollers->addItems({tr("Plain rollers (P)"), tr("Flanged rollers (F)"), tr("Small rollers (S)"), tr("Bushes alone (B)")});
    for (const int p : {40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630}) kPitch->addItem(QString::number(p));
    kPitch->setCurrentIndex(4);
    kForce->addItem(choose);
    for (const int f : ch::conveyorForces()) kForce->addItem(QStringLiteral("M%1").arg(f));
    kAttachment->addItems({tr("None"), tr("K1: one hole a side"), tr("K2: two holes a side")}), kAttachment->setCurrentIndex(2);
    conveyorForm->addRow(tr("Between the shafts:"), kLength), conveyorForm->addRow(tr("Rise:"), kRise), conveyorForm->addRow(tr("Load on it:"), kLoad), conveyorForm->addRow(tr("Slats or trays going round:"), kCarried), conveyorForm->addRow(tr("Chains side by side:"), kChains), conveyorForm->addRow(tr("Speed:"), kSpeed);
    conveyorForm->addRow(tr("Friction on the track:"), kFriction), conveyorForm->addRow(tr("Safety against breaking:"), kSafety), conveyorForm->addRow(tr("Application factor:"), kApplication), conveyorForm->addRow(tr("Rollers:"), kRollers), conveyorForm->addRow(tr("Pitch:"), kPitch), conveyorForm->addRow(tr("Chain:"), kForce);
    conveyorForm->addRow(tr("Teeth z:"), kTeeth), conveyorForm->addRow(tr("Attachments:"), kAttachment), conveyorForm->addRow(tr("On every so many links:"), kEvery);
    const BodyFields kBody = bodyPage(conveyorTabs, tr("Sprockets"), 40.0);

    // ---- Lifting chain
    const auto [liftTabs, liftForm] = pageOf();
    auto *lLoad = spin(1.0, 1e7, 10000.0, 0, tr(" N")), *lSafety = spin(1.0, 50.0, 5.0, 1), *lSheave = spin(0.0, 5000.0, 0.0, 1, mm, tr("Five pitches")), *lLeft = spin(10.0, 50000.0, 400.0, 0, mm), *lRight = spin(10.0, 50000.0, 800.0, 0, mm);
    auto *lSeries = new QComboBox, *lChain = new QComboBox;
    auto* lTeeth = count(0, 300, 0, tr("Automatic"));
    lSeries->addItems({tr("Heavy (LH)"), tr("Light (LL)"), tr("Gall chain (GK)")});
    const auto liftChains = [=] {
        const QSignalBlocker quiet(lChain);
        const int series = lSeries->currentIndex();
        lChain->clear(), lChain->addItem(choose);
        for (const lf::Leaf& l : lf::leaves())
            if (series < 2 && l.light == (series == 1)) lChain->addItem(QString::fromStdString(l.name));
        for (const ch::Size& s : ch::gallSizes())
            if (series == 2) lChain->addItem(QString::fromStdString(s.name));
        lSheave->setEnabled(series < 2), lTeeth->setEnabled(series == 2);
    };
    liftChains();
    liftForm->addRow(tr("Load on one chain:"), lLoad), liftForm->addRow(tr("Safety against breaking:"), lSafety), liftForm->addRow(tr("Series:"), lSeries), liftForm->addRow(tr("Chain:"), lChain), liftForm->addRow(tr("Sheave diameter:"), lSheave), liftForm->addRow(tr("Teeth z:"), lTeeth);
    liftForm->addRow(tr("Hangs on the left:"), lLeft), liftForm->addRow(tr("Hangs on the right:"), lRight);
    const BodyFields lBody = bodyPage(liftTabs, tr("Sheave or Sprocket"), 40.0);

    // ---- Cable carrier
    const auto [carrierTabs, carrierForm] = pageOf();
    (void)carrierTabs;
    auto *rStroke = spin(10.0, 100000.0, 1000.0, 1, mm), *rOffset = spin(-50000.0, 50000.0, 0.0, 1, mm), *rSpeed = spin(0.01, 20.0, 1.0, 2, tr(" m/s")), *rAcceleration = spin(0.1, 200.0, 2.0, 1, tr(" m/s²"));
    auto *rSize = new QComboBox, *rWidth = new QComboBox, *rRadius = new QComboBox, *rAxis = new QComboBox, *rUp = new QComboBox;
    auto* rUnder = new QCheckBox(tr("The moving end below the fixed one"));
    rSize->addItem(choose);
    for (const cr::Size& s : cr::sizes()) rSize->addItem(QString::fromStdString(s.name));
    const auto fillSize = [&] {
        const cr::Size* s = cr::findSize(rSize->currentText().toStdString());
        for (QComboBox* box : {rWidth, rRadius}) {
            const QSignalBlocker quiet(box);
            box->clear(), box->addItem(choose);
            if (s)
                for (const double v : box == rWidth ? s->widths : s->radii) box->addItem(QString::number(v));
        }
    };
    fillSize();
    auto* cables = new QTableWidget(1, 4);
    cables->setHorizontalHeaderLabels({tr("Cable Ø"), tr("Pieces"), tr("kg/m"), tr("Bend")});
    cables->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    cables->setMinimumHeight(130);
    const auto cableRow = [&](int row, double diameter, int pieces, double mass) {
        const double values[] = {diameter, static_cast<double>(pieces), mass, 0.0};
        for (int c = 0; c < 4; ++c) {
            auto* s = spin(c == 0 ? 0.5 : c == 1 ? 1.0 : 0.0, 1000.0, values[c], c == 1 ? 0 : c == 2 ? 3 : 1, {}, c == 3 ? QStringLiteral("10 × Ø") : QString());
            cables->setCellWidget(row, c, s);
            connect(s, &QDoubleSpinBox::valueChanged, &dialog, [&refresh] { refresh(); });
        }
    };
    cableRow(0, 10.0, 3, 0.15);
    auto *cableAdd = new QPushButton(tr("Add Cable")), *cableRemove = new QPushButton(tr("Remove"));
    connect(cableAdd, &QPushButton::clicked, &dialog, [&] {
        cables->insertRow(cables->rowCount());
        cableRow(cables->rowCount() - 1, 8.0, 1, 0.1);
        refresh();
    });
    connect(cableRemove, &QPushButton::clicked, &dialog, [&] {
        if (cables->rowCount() > 0) cables->removeRow(cables->currentRow() >= 0 ? cables->currentRow() : cables->rowCount() - 1);
        refresh();
    });
    auto* cableButtons = new QHBoxLayout;
    cableButtons->addWidget(cableAdd), cableButtons->addWidget(cableRemove), cableButtons->addStretch(1);
    carrierForm->addRow(cables), carrierForm->addRow(cableButtons);
    carrierForm->addRow(tr("Size:"), rSize), carrierForm->addRow(tr("Inner width:"), rWidth), carrierForm->addRow(tr("Bend radius:"), rRadius);
    rAxis->addItem(tr("A carrier of its own"), QVariant::fromValue<qulonglong>(0));
    if (isAssembly())
        for (const auto& j : m_document.joints())
            if (j.type == ctrl3d::core::Joint::Type::Prismatic && j.high - j.low > 1.0 && j.high - j.low < 1e5) rAxis->addItem(QString::fromStdString(j.name), QVariant::fromValue<qulonglong>(j.id));
    carrierForm->addRow(tr("On the axis:"), rAxis);
    carrierForm->addRow(tr("Stroke:"), rStroke), carrierForm->addRow(tr("Fixed end off the middle:"), rOffset), carrierForm->addRow(tr("Speed:"), rSpeed), carrierForm->addRow(tr("Acceleration:"), rAcceleration);
    rUp->addItems({QStringLiteral("+Y"), QStringLiteral("−Y"), QStringLiteral("+Z"), QStringLiteral("−Z"), QStringLiteral("+X"), QStringLiteral("−X")});
    rUp->setToolTip(tr("The way from the fixed end to the moving one, in the assembly"));
    carrierForm->addRow(tr("Up is:"), rUp), carrierForm->addRow(rUnder);
    std::array<QDoubleSpinBox*, 3> rAt{};
    auto* atRow = new QHBoxLayout;
    for (auto& s : rAt) s = spin(-1e6, 1e6, 0.0, 1), atRow->addWidget(s);
    carrierForm->addRow(tr("Moving end now at X, Y, Z:"), atRow);

    // ---- The right side
    auto* right = new QVBoxLayout;
    top->addLayout(right, 1);
    auto* preview = new DrivePreview(&dialog);
    right->addWidget(preview, 3);
    auto* results = new QTabWidget(&dialog);
    auto* report = new QTextBrowser;
    auto* others = new QTableWidget;
    others->setEditTriggers(QAbstractItemView::NoEditTriggers), others->setSelectionBehavior(QAbstractItemView::SelectRows), others->verticalHeader()->hide();
    results->addTab(report, tr("Result"));
    results->addTab(others, tr("What Else Would Do"));
    right->addWidget(results, 2);
    auto* moving = new QCheckBox(tr("Every link and tooth, moving (without it one light body)"), &dialog);
    moving->setChecked(true);
    right->addWidget(moving);
    auto* buttons = new QHBoxLayout;
    auto *makeAssembly = new QPushButton(tr("Create Assembly")), *insert = new QPushButton(tr("Insert into Assembly")), *around = new QPushButton(tr("Round the Selected Wheels")), *single = new QPushButton(tr("One Wheel")), *close = new QPushButton(tr("Close"));
    around->setToolTip(tr("Leads the chain or belt round the sprockets or pulleys selected in the assembly, the driving one first; the last one is moved until it closes"));
    for (QPushButton* b : {makeAssembly, insert, around, single}) b->setAutoDefault(false), buttons->addWidget(b);
    buttons->addStretch(1), buttons->addWidget(close);
    right->addLayout(buttons);
    connect(close, &QPushButton::clicked, &dialog, &QDialog::reject);
    const std::vector<ctrl3d::core::ComponentId> selected = isAssembly() ? selectedComponents() : std::vector<ctrl3d::core::ComponentId>{};

    Shown shown;
    const auto percent = [&](double use) { return fixed(100.0 * use, 0) + QStringLiteral(" %"); };
    const auto chainPage = [&] {
        Shown s;
        ch::Drive d;
        d.power = cPower->value(), d.speed = cSpeed->value(), d.ratio = cRatio->value(), d.application = cApplication->value(), d.hours = cHours->value(), d.american = cSeries->currentIndex() == 1;
        d.teeth = cTeeth->value(), d.driven = cDriven->value(), d.strands = cStrands->value(), d.centre = cCentre->value(), d.links = cLinks->value();
        if (cChain->currentIndex() > 0) d.chain = cChain->currentText().toStdString();
        const ch::Rating r = ch::rate(d);
        s.problems = r.problems, s.warnings = r.warnings;
        const ch::Size* size = ch::findSize(r.chain);
        if (!size || r.links <= 0) return s;
        ch::Layout layout = ch::layoutOf(r, cFirst.body(), cSecond.body());
        if (withMore(layout.wheels, layout.adjust, layout.alongX, layout.alongY, cMore, false, s.problems)) layout.links = cLinks->value();
        const ch::Fitted f = ch::fit(layout);
        s.problems.insert(s.problems.end(), f.problems.begin(), f.problems.end()), s.warnings.insert(s.warnings.end(), f.warnings.begin(), f.warnings.end());
        s.title = tr("Chain %1, %2 links").arg(QString::fromStdString(ch::designation(*size, r.strands))).arg(f.layout.links);
        Rows rows = {{tr("Teeth"), QStringLiteral("%1 / %2").arg(r.teeth).arg(r.driven)}, {tr("Ratio"), fixed(r.ratio, 3)}};
        if (f.layout.wheels.size() == 2) rows.push_back({tr("Exact centre distance"), fixed(r.centre, 2) + mm}), rows.push_back({tr("Sag of the slack side"), fixed(r.slack, 1) + mm}), rows.push_back({tr("Wrap on the small wheel"), fixed(r.wrap, 1) + QStringLiteral("°")});
        else
            for (std::size_t i = 0; i < f.layout.wheels.size() && i < f.wraps.size(); ++i) rows.push_back({QString::fromStdString(ch::wheelName(f.layout, i)), tr("X %1, Y %2, wrap %3°").arg(fixed(f.layout.wheels[i].x), fixed(f.layout.wheels[i].y), fixed(f.wraps[i], 0))});
        rows.insert(rows.end(), {{tr("Speed"), fixed(r.velocity, 2) + tr(" m/s")}, {tr("Speed ripple"), fixed(r.ripple, 2) + QStringLiteral(" %")}, {tr("Pull"), fixed(r.pull, 0) + tr(" N")}, {tr("Power carried"), fixed(r.power, 2) + tr(" kW")}, {tr("Utilisation"), percent(r.use)},
                                 {tr("Safety, still / running"), fixed(r.staticSafety, 1) + QStringLiteral(" / ") + fixed(r.dynamicSafety, 1)}, {tr("Pressure in the joints"), fixed(r.pressure, 1) + QStringLiteral(" N/mm²")}, {tr("Life, about"), fixed(r.life, 0) + tr(" h")},
                                 {tr("Lubrication"), r.lubrication == 1 ? tr("By hand") : r.lubrication == 2 ? tr("Drip") : r.lubrication == 3 ? tr("Oil bath or disc") : tr("Forced")}, {tr("Mass of the chain"), fixed(r.mass, 2) + tr(" kg")}});
        s.html = tableOf(rows);
        s.picture = pictureOf<ch::Fitted>(f, [&](std::size_t i) {
            const ch::Wheel& w = f.layout.wheels[i];
            if (w.teeth <= 0) return ringOf(w.diameter / 2.0);
            ch::Sprocket one;
            one.chain = f.layout.chain, one.strands = f.layout.strands, one.teeth = w.teeth;
            return ch::toothLoop(one);
        }, -size->plate / 2.0, size->plate / 2.0, true, size->roller / 2.0);
        for (std::size_t i = 0; i < 2 && i < f.layout.wheels.size(); ++i) {
            ch::Sprocket one;
            one.chain = r.chain, one.strands = r.strands, one.teeth = i == 0 ? r.teeth : r.driven, one.body = i == 0 ? cFirst.body() : cSecond.body();
            const std::string why = ch::problem(one);
            if (!why.empty()) s.problems.push_back(why);
            s.wheels.push_back(ch::paramsOf(one));
        }
        if (!f.runner.wheels.empty()) s.build = [f](ch::BuildOptions o) { return ch::build(f, o); };
        s.others.push_back({tr("Chain"), tr("Strands"), tr("Utilisation"), tr("kg"), tr("Centre distance")});
        for (const ch::Rating& each : ch::choices(d)) s.others.push_back({QString::fromStdString(each.chain), QString::number(each.strands), percent(each.use), fixed(each.mass, 1), fixed(each.centre, 1)});
        return s;
    };
    const auto beltPage = [&](bool timing) {
        Shown s;
        bt::Drive d;
        d.timing = timing;
        if (timing) {
            d.power = tPower->value(), d.speed = tSpeed->value(), d.ratio = tRatio->value(), d.application = tApplication->value(), d.teeth = tTeeth->value(), d.driven = tDriven->value(), d.width = tWidth->value(), d.centre = tCentre->value(), d.length = tLength->value();
            if (tFamily->currentIndex() > 0) d.family = tFamily->currentText().toStdString();
            if (tBelt->currentIndex() > 0) d.belt = tBelt->currentText().toStdString();
        } else {
            d.power = vPower->value(), d.speed = vSpeed->value(), d.ratio = vRatio->value(), d.application = vApplication->value(), d.hours = vHours->value(), d.diameter = vFirst->value(), d.drivenDiameter = vSecond->value(), d.belts = vBelts->value(), d.centre = vCentre->value(), d.length = vLength->value();
            d.family = vFamily->currentIndex() == 1 ? "narrow" : vFamily->currentIndex() == 2 ? "classical" : "";
            if (vBelt->currentIndex() > 0) d.belt = vBelt->currentText().toStdString();
        }
        const bt::Rating r = bt::rate(d);
        s.problems = r.problems, s.warnings = r.warnings;
        if (r.length <= 0.0) return s;
        const BodyFields &one = timing ? tFirst : vOne, &two = timing ? tSecond : vTwo;
        bt::Layout layout = bt::layoutOf(r, one.body(), two.body());
        if (withMore(layout.wheels, layout.adjust, layout.alongX, layout.alongY, timing ? tMore : vMore, !timing, s.problems)) {
            layout.length = d.length;
            // On a belt's back every wheel is a plain roller.
            for (ch::Wheel& w : layout.wheels)
                if (w.outside && w.teeth > 0) w.diameter = w.teeth * (timing ? bt::findTiming(r.belt)->pitch : 0.0) / M_PI, w.teeth = 0;
        }
        const bt::Fitted f = bt::fit(layout);
        s.problems.insert(s.problems.end(), f.problems.begin(), f.problems.end()), s.warnings.insert(s.warnings.end(), f.warnings.begin(), f.warnings.end());
        s.title = QString::fromStdString(bt::designation(f.layout, f.length));
        if (!timing) s.title = tr("%1 × %2").arg(r.belts).arg(s.title);
        Rows rows = {{timing ? tr("Teeth") : tr("Datum diameters"), timing ? QStringLiteral("%1 / %2").arg(r.teeth).arg(r.driven) : fixed(r.diameter1, 0) + QStringLiteral(" / ") + fixed(r.diameter2, 0) + mm}, {tr("Ratio"), fixed(r.ratio, 3)}};
        if (f.layout.wheels.size() == 2) rows.push_back({tr("Exact centre distance"), fixed(r.centre, 2) + mm}), rows.push_back({tr("Wrap on the small wheel"), fixed(r.wrap, 1) + QStringLiteral("°")});
        else
            for (std::size_t i = 0; i < f.layout.wheels.size() && i < f.wraps.size(); ++i) rows.push_back({QString::fromStdString(bt::wheelName(f.layout, i)), tr("X %1, Y %2, wrap %3°").arg(fixed(f.layout.wheels[i].x), fixed(f.layout.wheels[i].y), fixed(f.wraps[i], 0))});
        if (timing) rows.push_back({tr("Teeth in mesh"), fixed(std::floor(r.engaged), 0)});
        rows.insert(rows.end(), {{tr("Speed"), fixed(r.velocity, 2) + tr(" m/s")}, {tr("Pull"), fixed(r.pull, 0) + tr(" N")}, {tr("Power carried"), fixed(r.power, 2) + tr(" kW")}, {tr("Utilisation"), percent(r.use)}, {tr("Tight side / slack side"), fixed(r.tight, 0) + QStringLiteral(" / ") + fixed(r.slack, 0) + tr(" N")},
                                 {tr("Tension at rest, each side"), fixed(r.preload, 0) + tr(" N")}, {tr("Load on the shafts at rest"), fixed(r.shaft, 0) + tr(" N")}, {tr("Bends a second"), fixed(r.bendingRate, 1)}});
        if (!timing) rows.push_back({tr("Life, about"), fixed(r.life, 0) + tr(" h")});
        s.html = tableOf(rows);
        const bt::Timing* t = bt::findTiming(r.belt);
        const bt::Vee* v = bt::findVee(r.belt);
        const auto pulley = [&, timing](std::size_t i) {
            bt::Pulley p;
            p.belt = f.layout.belt, p.teeth = f.layout.wheels[i].teeth, p.diameter = f.layout.wheels[i].diameter, p.width = f.layout.width, p.belts = f.layout.belts, p.body = f.layout.wheels[i].body;
            return p;
        };
        s.picture = pictureOf<bt::Fitted>(f, [&](std::size_t i) {
            const ch::Wheel& w = f.layout.wheels[i];
            if (timing) return w.teeth > 0 ? bt::toothLoop(pulley(i)) : ringOf(w.diameter / 2.0);
            return ringOf(w.diameter / 2.0 + (w.outside || !v ? 0.0 : v->above));
        }, timing ? -t->line : v->above - v->height, timing ? t->height - t->tooth - t->line : v->above, false, 0.0);
        for (std::size_t i = 0; i < 2; ++i) {
            bt::Pulley p;
            p.belt = r.belt, p.teeth = i == 0 ? r.teeth : r.driven, p.diameter = i == 0 ? r.diameter1 : r.diameter2, p.width = r.width, p.belts = std::max(1, r.belts), p.body = i == 0 ? one.body() : two.body();
            if (timing) p.flanges = i == 0 ? r.teeth <= r.driven : r.driven < r.teeth;
            const auto g = bt::geometry(p);
            if (!g.problems.empty()) s.problems.push_back(g.problems.front());
            s.wheels.push_back(bt::paramsOf(p));
        }
        if (!f.runner.wheels.empty()) s.build = [f](ch::BuildOptions o) { return bt::build(f, o); };
        s.others.push_back({tr("Belt"), timing ? tr("Width") : tr("Belts"), tr("Wheels"), tr("Utilisation"), tr("Centre distance"), tr("Load on the shafts at rest")});
        for (const bt::Rating& each : bt::choices(d))
            s.others.push_back({QString::fromStdString(each.belt), timing ? fixed(each.width, 1) : QString::number(each.belts), QStringLiteral("Ø%1 / Ø%2").arg(fixed(each.diameter1, 0), fixed(each.diameter2, 0)), percent(each.use), fixed(each.centre, 1), fixed(each.shaft, 0) + tr(" N")});
        return s;
    };
    const auto conveyorPage = [&] {
        Shown s;
        ch::Conveyor c;
        c.length = kLength->value(), c.rise = kRise->value(), c.load = kLoad->value(), c.carried = kCarried->value(), c.chains = kChains->value(), c.speed = kSpeed->value(), c.friction = kFriction->value(), c.teeth = kTeeth->value(), c.safety = kSafety->value(), c.application = kApplication->value();
        c.rollers = "PFSB"[std::clamp(kRollers->currentIndex(), 0, 3)], c.pitch = kPitch->currentText().toDouble();
        if (kForce->currentIndex() > 0) c.force = kForce->currentText().mid(1).toInt();
        const ch::ConveyorRating r = ch::rate(c);
        s.problems = r.problems, s.warnings = r.warnings;
        const ch::Size* size = ch::findSize(r.chain);
        if (!size) return s;
        ch::Layout layout;
        layout.chain = r.chain, layout.attachment = kAttachment->currentIndex(), layout.every = kEvery->value(), layout.alongX = layout.alongY = 0.0;
        ch::Wheel a, b;
        a.teeth = b.teeth = c.teeth, a.body = b.body = kBody.body(), b.x = std::sqrt(std::max(0.0, c.length * c.length - c.rise * c.rise)), b.y = c.rise;
        layout.wheels = {a, b};
        const ch::Fitted f = ch::fit(layout);
        s.problems.insert(s.problems.end(), f.problems.begin(), f.problems.end());
        s.title = tr("Chain %1, %2 links").arg(QString::fromStdString(r.chain)).arg(f.layout.links);
        s.html = tableOf({{tr("Friction on the track"), fixed(r.friction, 3)}, {tr("Pull, all chains"), fixed(r.pull, 0) + tr(" N")}, {tr("Pull in one chain"), fixed(r.each, 0) + tr(" N")}, {tr("Safety against breaking"), fixed(r.safety, 1)}, {tr("Pressure in the joints"), fixed(r.pressure, 1) + QStringLiteral(" N/mm²")},
                          {tr("Power at the shaft"), fixed(r.power, 3) + tr(" kW")}, {tr("Torque at the shaft"), fixed(r.torque, 1) + tr(" N·m")}, {tr("Shaft speed"), fixed(r.speed, 1) + tr(" rpm")}, {tr("Between the shafts"), f.layout.wheels.size() > 1 ? fixed(std::hypot(f.layout.wheels[1].x, f.layout.wheels[1].y), 2) + mm : QString()},
                          {tr("Mass of the chain"), fixed(r.mass, 2) + tr(" kg/m")}});
        ch::Sprocket one;
        one.chain = r.chain, one.teeth = c.teeth, one.body = kBody.body();
        if (const std::string why = ch::problem(one); !why.empty()) s.problems.push_back(why);
        s.wheels = {ch::paramsOf(one)};
        s.picture = pictureOf<ch::Fitted>(f, [&](std::size_t) { return ch::toothLoop(one); }, -size->plate / 2.0, size->plate / 2.0, true, size->roller / 2.0);
        if (!f.runner.wheels.empty()) s.build = [f](ch::BuildOptions o) { return ch::build(f, o); };
        return s;
    };
    const auto liftPage = [&] {
        Shown s;
        lf::Lift l;
        l.load = lLoad->value(), l.safety = lSafety->value(), l.light = lSeries->currentIndex() == 1, l.gall = lSeries->currentIndex() == 2, l.teeth = lTeeth->value(), l.sheave = lSheave->value(), l.left = lLeft->value(), l.right = lRight->value(), l.body = lBody.body();
        if (lChain->currentIndex() > 0) l.chain = lChain->currentText().toStdString();
        const lf::Rating r = lf::rate(l);
        s.problems = r.problems, s.warnings = r.warnings;
        const lf::Leaf* c = lf::findLeaf(r.chain);
        const ch::Size* gall = ch::findSize(r.chain);
        if (r.sheave <= 0.0 || (!c && (!gall || !gall->gall))) return s;
        const double plate = c ? c->height : gall->plate;
        if (!c) {
            const ch::Sprocket wheel = lf::sprocketOf(l, r);
            if (const std::string why = ch::problem(wheel); !why.empty()) s.problems.push_back(why);
            s.wheels = {ch::paramsOf(wheel)};
            s.title = tr("Gall chain %1, %2 links").arg(QString::fromStdString(r.chain)).arg(r.links);
            s.html = tableOf({{tr("Breaking force"), fixed(gall->strength[0], 1) + tr(" kN")}, {tr("Safety against breaking"), fixed(r.safety, 1)}, {tr("Plates in a link"), QString::number(gall->gall)}, {tr("Pressure in the joints"), fixed(r.pressure, 1) + QStringLiteral(" N/mm²")}, {tr("Teeth"), QString::number(r.teeth)}, {tr("Pitch diameter"), fixed(r.sheave, 1) + mm},
                              {tr("Lifts"), fixed(r.travel, 0) + mm}, {tr("Mass of the chain"), fixed(r.mass, 2) + tr(" kg/m")}});
        } else {
        s.title = tr("Leaf chain %1, %2 links").arg(QString::fromStdString(r.chain)).arg(r.links);
        s.html = tableOf({{tr("Breaking force"), fixed(c->strength, 1) + tr(" kN")}, {tr("Safety against breaking"), fixed(r.safety, 1)}, {tr("Lacing"), QStringLiteral("%1 × %2").arg(c->outer).arg(c->inner)}, {tr("Pressure in the joints"), fixed(r.pressure, 1) + QStringLiteral(" N/mm²")}, {tr("Sheave diameter"), fixed(r.sheave, 0) + mm},
                          {tr("Lifts"), fixed(r.travel, 0) + mm}, {tr("Mass of the chain"), fixed(r.mass, 2) + tr(" kg/m")}});
        }
        const double radius = c ? (r.sheave + plate) / 2.0 : r.sheave / 2.0;
        s.picture.wheels.setFillRule(Qt::OddEvenFill);
        trace(s.picture.wheels, c ? ringOf(r.sheave / 2.0) : ch::toothLoop(lf::sprocketOf(l, r)));
        const double h = plate / 2.0;
        // Down, over the wheel and down again, as one outline.
        const double far = radius + h, near = std::max(0.0, radius - h);
        QPainterPath& band = s.picture.band;
        band.moveTo(-far, l.left), band.lineTo(-far, 0.0);
        band.arcTo(QRectF(-far, -far, 2.0 * far, 2.0 * far), 180.0, -180.0);
        band.lineTo(far, l.right), band.lineTo(near, l.right), band.lineTo(near, 0.0);
        band.arcTo(QRectF(-near, -near, 2.0 * near, 2.0 * near), 0.0, 180.0);
        band.lineTo(-near, l.left), band.closeSubpath();
        s.build = [l](ch::BuildOptions o) { return lf::build(l, o); };
        return s;
    };
    const auto carrierPage = [&] {
        Shown s;
        cr::Need n;
        cr::Options options;
        const auto joint = static_cast<ctrl3d::core::JointId>(rAxis->currentData().toULongLong());
        const ctrl3d::core::Joint* on = joint != 0 ? m_document.findJoint(joint) : nullptr;
        n.stroke = on ? on->high - on->low : rStroke->value(), n.offset = rOffset->value(), n.speed = rSpeed->value(), n.acceleration = rAcceleration->value();
        if (rSize->currentIndex() > 0) n.size = rSize->currentText().toStdString();
        if (rWidth->currentIndex() > 0) n.width = rWidth->currentText().toDouble();
        if (rRadius->currentIndex() > 0) n.radius = rRadius->currentText().toDouble();
        for (int row = 0; row < cables->rowCount(); ++row) {
            const auto value = [&](int column) { return static_cast<QDoubleSpinBox*>(cables->cellWidget(row, column))->value(); };
            n.cables.push_back({value(0), value(2), static_cast<int>(value(1)), value(3)});
        }
        options.under = rUnder->isChecked();
        if (on) options.joint = *on;
        for (std::size_t i = 0; i < 3; ++i) options.at[i] = rAt[i]->value();
        const int up = rUp->currentIndex();
        options.up = {0.0, 0.0, 0.0}, options.up[up / 2 == 0 ? 1 : up / 2 == 1 ? 2 : 0] = up % 2 ? -1.0 : 1.0;
        const cr::Design d = cr::design(n);
        s.problems = d.problems, s.warnings = d.warnings;
        const cr::Size* size = cr::findSize(d.size);
        if (!size || d.links < 2) return s;
        s.title = tr("Cable carrier %1, %2 mm wide, bend %3 mm").arg(QString::fromStdString(d.size), fixed(d.width, 0), fixed(d.radius, 0));
        s.html = tableOf({{tr("Stroke"), fixed(n.stroke, 0) + mm}, {tr("Links"), QString::number(d.links)}, {tr("Length"), fixed(d.length, 0) + mm}, {tr("Height over all"), fixed(d.height, 0) + mm}, {tr("Height to leave free"), fixed(d.clearance, 0) + mm}, {tr("Beyond the stroke's end"), fixed(d.out, 0) + mm},
                          {tr("Filling"), fixed(d.filling, 2) + tr(" kg/m")}, {tr("Stands free over"), fixed(d.free, 0) + mm}, {tr("Allowed free, about"), fixed(d.allowed, 0) + mm}, {tr("Mass of the carrier"), fixed(d.mass, 2) + tr(" kg")}});
        // At both ends of the stroke.
        ctrl3d::core::Runner runner;
        runner.kind = ctrl3d::core::Runner::Kind::Carrier, runner.pitch = size->pitch, runner.radius = d.radius, runner.length = d.length, runner.reach = n.offset - n.stroke / 2.0, runner.under = options.under;
        for (const double value : {0.0, n.stroke}) {
            QPolygonF outer, inner;
            for (int i = 0; i <= d.links * 4; ++i) {
                const auto p = ctrl3d::core::runnerPoint(runner, std::min(d.length, i * size->pitch / 4.0), value);
                const double h = size->outside / 2.0;
                outer << QPointF(p.x + h * std::sin(p.angle), -(p.y - h * std::cos(p.angle))), inner << QPointF(p.x - h * std::sin(p.angle), -(p.y + h * std::cos(p.angle)));
            }
            for (int i = static_cast<int>(inner.size()) - 1; i >= 0; --i) outer << inner[i];
            QPainterPath& path = value > 0.0 ? s.picture.wheels : s.picture.band;
            path.addPolygon(outer), path.closeSubpath();
        }
        s.build = [n, options](ch::BuildOptions o) mutable {
            options.base = std::move(o);
            return cr::build(n, options);
        };
        return s;
    };

    refresh = [&] {
        const int m = modes->currentIndex();
        stack->setCurrentIndex(m);
        shown = m == 0 ? chainPage() : m == 1 ? beltPage(true) : m == 2 ? beltPage(false) : m == 3 ? conveyorPage() : m == 4 ? liftPage() : carrierPage();
        const auto list = [](std::vector<std::string> items, const char* colour) {
            QString html;
            std::vector<std::string> said;
            for (const std::string& each : items) {
                if (std::find(said.begin(), said.end(), each) != said.end()) continue;
                said.push_back(each);
                html += QStringLiteral("<p style=\"color:%1\">%2</p>").arg(QLatin1String(colour), QString::fromStdString(each).toHtmlEscaped());
            }
            return html;
        };
        report->setHtml(QStringLiteral("<h3>%1</h3>").arg(shown.title.toHtmlEscaped()) + list(shown.problems, "#b00020") + list(shown.warnings, "#a05a00") + shown.html);
        preview->show(shown.picture);
        others->setRowCount(0);
        results->setTabVisible(1, shown.others.size() > 1);
        if (shown.others.size() > 1) {
            others->setColumnCount(static_cast<int>(shown.others.front().size()));
            others->setHorizontalHeaderLabels(QStringList(shown.others.front().begin(), shown.others.front().end()));
            for (std::size_t r = 1; r < shown.others.size(); ++r) {
                others->insertRow(static_cast<int>(r) - 1);
                for (std::size_t c = 0; c < shown.others[r].size(); ++c) others->setItem(static_cast<int>(r) - 1, static_cast<int>(c), new QTableWidgetItem(shown.others[r][c]));
            }
            others->resizeColumnsToContents();
        }
        const bool own = m == 5 && rAxis->currentData().toULongLong() != 0;
        makeAssembly->setEnabled(shown.build && !own), insert->setEnabled(shown.build && isAssembly());
        around->setVisible(m <= 3 && isAssembly()), around->setEnabled(selected.size() >= 2);
        single->setVisible(m <= 4), single->setEnabled(!shown.wheels.empty());
        moving->setVisible(m <= 1 || m == 3);
        rStroke->setEnabled(!own), rUp->setEnabled(own);
        for (auto* s : rAt) s->setEnabled(own);
    };
    connect(others, &QTableWidget::cellDoubleClicked, &dialog, [&](int row, int) {
        // Chosen: its field says so, everything follows.
        const QString name = others->item(row, 0)->text(), number = others->item(row, 1)->text();
        const int m = modes->currentIndex();
        QComboBox* box = m == 0 ? cChain : m == 1 ? tBelt : vBelt;
        if (m == 0) cStrands->setValue(number.toInt());
        box->setCurrentIndex(std::max(0, box->findText(name)));
        results->setCurrentIndex(0);
    });
    connect(lSeries, &QComboBox::currentIndexChanged, &dialog, liftChains);
    connect(rSize, &QComboBox::currentIndexChanged, &dialog, fillSize);
    connect(rAxis, &QComboBox::currentIndexChanged, &dialog, [&] {
        // The moving end starts from where the axis's part has its origin.
        const auto* j = m_document.findJoint(static_cast<ctrl3d::core::JointId>(rAxis->currentData().toULongLong()));
        const auto* c = j ? m_document.findComponent(j->moving) : nullptr;
        for (int i = 0; c && i < 3; ++i) {
            const QSignalBlocker quiet(rAt[static_cast<std::size_t>(i)]);
            rAt[static_cast<std::size_t>(i)]->setValue(c->placement.m[static_cast<std::size_t>(4 * i + 3)]);
        }
    });
    for (QWidget* w : dialog.findChildren<QWidget*>()) {
        if (auto* s = qobject_cast<QDoubleSpinBox*>(w)) s->setKeyboardTracking(false), connect(s, &QDoubleSpinBox::valueChanged, &dialog, [&refresh] { refresh(); });
        if (auto* s = qobject_cast<QSpinBox*>(w)) s->setKeyboardTracking(false), connect(s, &QSpinBox::valueChanged, &dialog, [&refresh] { refresh(); });
        if (auto* c = qobject_cast<QComboBox*>(w)) connect(c, &QComboBox::currentIndexChanged, &dialog, [&refresh] { refresh(); });
        if (auto* c = qobject_cast<QCheckBox*>(w); c && c != moving) connect(c, &QCheckBox::toggled, &dialog, [&refresh] { refresh(); });
    }

    QString made;
    const auto folderOf = [&] {
        QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
        if (isAssembly() && !m_filePath.isEmpty()) folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
        QDir().mkpath(folder);
        return folder;
    };
    const auto warn = [&](const std::string& why) { QMessageBox::warning(&dialog, tr("Chains and Belts"), QString::fromStdString(why)); };
    connect(makeAssembly, &QPushButton::clicked, &dialog, [&] {
        ch::BuildOptions options;
        options.links = moving->isChecked();
        const ch::Built built = shown.build(options);
        if (!built.error.empty()) return warn(built.error);
        const QString assembly = QFileDialog::getSaveFileName(&dialog, tr("Save Assembly"), QDir(folderOf()).filePath(modes->currentText().section(QLatin1Char('('), 0, 0).trimmed() + QStringLiteral(".ctrl3dasm")), tr("Assembly (*.ctrl3dasm)"));
        if (assembly.isEmpty()) return;
        std::string error;
        const QString parts = QFileInfo(assembly).dir().filePath(QFileInfo(assembly).completeBaseName());
        if (ctrl3d::io::saveChainDrive(built, parts.toStdString(), assembly.toStdString(), error).empty()) return warn(error);
        made = assembly;
        dialog.accept();
    });
    // Into the open assembly, in one step that can be undone.
    const auto put = [&](ch::BuildOptions options, const std::function<ch::Built(ch::BuildOptions)>& build, const std::string& name) {
        options.links = moving->isChecked();
        for (const auto& c : m_document.components()) {
            options.components = std::max(options.components, c.id);
            if (c.fixed && !options.base && std::none_of(options.standing.begin(), options.standing.end(), [&](const auto& s) { return s.id == c.id; })) options.base = c;
        }
        for (const auto& j : m_document.joints()) options.joints = std::max(options.joints, j.id);
        options.others = m_document.components(), options.existing = m_document.joints(), options.frame = options.standing.empty();
        ch::Built built = build(options);
        if (!built.error.empty()) return warn(built.error);
        std::string error;
        const QString folder = QDir(folderOf()).filePath(QString::fromStdString(name));
        if (ctrl3d::io::saveChainParts(built, folder.toStdString(), error).empty()) return warn(error);
        auto components = m_document.components();
        auto joints = m_document.joints();
        ch::merge(built, components, joints);
        if (!execute(std::make_unique<ctrl3d::core::SetMechanismCommand>(std::move(components), std::move(joints), tr("Add drive").toStdString()))) return warn("The drive could not be added to the assembly");
        dialog.accept();
    };
    connect(insert, &QPushButton::clicked, &dialog, [&] { put({}, shown.build, "drive"); });
    connect(around, &QPushButton::clicked, &dialog, [&] {
        std::vector<ch::Standing> wheels;
        for (const auto id : selected) {
            const auto* c = m_document.findComponent(id);
            if (!c) continue;
            ch::Standing s;
            s.component = *c;
            std::string error;
            ctrl3d::core::Document part;
            if (!ctrl3d::io::load(c->path, part, error)) return warn(error);
            s.properties = part.properties();
            wheels.push_back(std::move(s));
        }
        ch::BuildOptions options;
        std::vector<std::size_t> order;
        const auto last = [&] { return static_cast<int>(std::find(order.begin(), order.end(), wheels.size() - 1) - order.begin()); };
        if (!wheels.empty() && wheels.front().properties.count("Belt")) {
            bt::Found found = bt::layoutOf(wheels);
            if (!found.error.empty()) return warn(found.error);
            order = found.order, options.at = found.frame, found.layout.adjust = last();
            const bt::Fitted f = bt::fit(found.layout);
            if (!f.problems.empty()) return warn(f.problems.front());
            for (const std::size_t i : order) options.standing.push_back(wheels[i].component);
            put(options, [f](ch::BuildOptions o) { return bt::build(f, o); }, "belt");
        } else {
            ch::Found found = ch::layoutOf(wheels);
            if (!found.error.empty()) return warn(found.error);
            order = found.order, options.at = found.frame, found.layout.adjust = last(), found.layout.alongX = found.layout.alongY = 0.0;
            const ch::Fitted f = ch::fit(found.layout);
            if (!f.problems.empty()) return warn(f.problems.front());
            for (const std::size_t i : order) options.standing.push_back(wheels[i].component);
            put(options, [f](ch::BuildOptions o) { return ch::build(f, o); }, "chain");
        }
    });
    // One wheel: a part, its drawing, its outline.
    QString drawingOf;
    std::map<std::string, double> drawn;
    const auto part = [&](std::size_t index) -> QString {
        const auto& params = shown.wheels[index];
        const ctrl3d::core::Document wheel = ch::wheelPart(params);
        QString file = QString::fromStdString(wheel.name());
        file.replace(QLatin1Char(' '), QLatin1Char('_'));
        const QString path = QDir(folderOf()).filePath(file + QStringLiteral(".ctrl3d"));
        std::string error;
        if (!ctrl3d::io::save(wheel, path.toStdString(), error)) {
            warn(error);
            return {};
        }
        return path;
    };
    connect(single, &QPushButton::clicked, &dialog, [&] {
        QMenu menu(&dialog);
        for (std::size_t i = 0; i < shown.wheels.size(); ++i) {
            const QString name = QString::fromStdString(ch::wheelPart(shown.wheels[i]).name());
            menu.addAction(tr("%1: Part").arg(name), &dialog, [&, i] {
                made = part(i);
                if (!made.isEmpty()) dialog.accept();
            });
            menu.addAction(tr("%1: Drawing").arg(name), &dialog, [&, i] {
                drawingOf = part(i), drawn = shown.wheels[i];
                if (!drawingOf.isEmpty()) dialog.accept();
            });
            if (modes->currentIndex() == 0 || modes->currentIndex() >= 3)
                menu.addAction(tr("%1: Export DXF...").arg(name), &dialog, [&, i, name] {
                    const QString path = QFileDialog::getSaveFileName(&dialog, tr("Export DXF"), name + QStringLiteral(".dxf"), tr("DXF (*.dxf)"));
                    std::string error;
                    if (!path.isEmpty() && !ctrl3d::io::writeSprocketDxf(ch::sprocketOf(shown.wheels[i]), path.toStdString(), error)) warn(error);
                });
        }
        menu.exec(single->mapToGlobal(QPoint(0, -menu.sizeHint().height())));
    });
    const QStringList names = {QStringLiteral("chain"), QStringLiteral("timing"), QStringLiteral("vbelt"), QStringLiteral("conveyor"), QStringLiteral("lift"), QStringLiteral("carrier")};
    modes->setCurrentIndex(std::max(0, static_cast<int>(names.indexOf(mode))));
    refresh();
    if (dialog.exec() != QDialog::Accepted) return;
    if (!drawingOf.isEmpty()) {
        if (!m_drawingBuilder) refreshDrawingBuilder();
        ctrl3d::core::Sheet fresh = freshDrawing(drawingOf).sheets.front();
        ctrl3d::core::Document sheet = ctrl3d::geom::wheelDrawing(*m_drawingBuilder, drawingOf.toStdString(), drawn, fresh);
        sheet.setName(QFileInfo(drawingOf).completeBaseName().toStdString());
        m_sheet = 0, m_drawingView = 0;
        addDocument(std::move(sheet), QString());
        m_ribbon->setCurrentIndex(m_drawingTab);
        return;
    }
    if (made.isEmpty()) return;
    if (isAssembly() && made.endsWith(QStringLiteral(".ctrl3d"))) insertComponentFiles({made});
    else if (openFile(made)) statusBar()->showMessage(tr("Opened: %1").arg(made), 5000);
}
