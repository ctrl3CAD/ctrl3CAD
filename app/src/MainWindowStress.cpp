// Strength of the open part: the faces that hold it and those that are loaded are picked in the model,
// what comes out turns in a picture of its own beside the numbers.

#include "MainWindow.h"

#include <QApplication>
#include <QCoreApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLocale>
#include <QMessageBox>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QPainter>
#include <QPointer>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

#include <atomic>
#include <cmath>
#include <memory>
#include <thread>

#include "Viewport.h"
#include "ctrl3d/core/Material.h"
#include "ctrl3d/geom/PartStress.h"

namespace core = ctrl3d::core;
namespace geom = ctrl3d::geom;

namespace {

// The part in the colours of its stress or movement: dragged it turns, with the wheel it comes nearer.
class StressPicture : public QWidget {
public:
    explicit StressPicture(QWidget* parent) : QWidget(parent) {
        setMinimumSize(520, 420);
        setCursor(Qt::OpenHandCursor);
        m_fine.setSingleShot(true);
        m_fine.setInterval(180);
        connect(&m_fine, &QTimer::timeout, this, [this] { m_coarse = false, m_image = {}, update(); });
    }
    void show(std::shared_ptr<const geom::Mesh> mesh, std::vector<float> values, double top, std::vector<float> moved, double scale, QString unit) {
        m_mesh = std::move(mesh), m_values = std::move(values), m_top = top, m_moved = std::move(moved), m_scale = scale, m_unit = std::move(unit);
        m_image = {};
        update();
    }
    void setScale(double scale) { m_scale = scale, touched(); }
    QImage picture(QSize size) const {
        QImage image(size, QImage::Format_RGB888);
        image.fill(Qt::white);
        if (m_mesh) {
            const auto rgb = geom::stressPicture(*m_mesh, m_values, m_top, m_moved, m_scale, m_view, size.width(), size.height());
            for (int y = 0; y < size.height(); ++y) std::copy_n(rgb.data() + 3 * static_cast<std::ptrdiff_t>(y) * size.width(), 3 * static_cast<std::ptrdiff_t>(size.width()), image.scanLine(y));
        }
        if (m_mesh && m_top > 0.0) {
            QPainter painter(&image);
            painter.setRenderHint(QPainter::Antialiasing);
            const double k = size.height() / 600.0;
            QFont font = painter.font();
            font.setPixelSize(static_cast<int>(13 * k));
            painter.setFont(font);
            const int left = static_cast<int>(14 * k), top = static_cast<int>(34 * k), wide = static_cast<int>(16 * k), tall = static_cast<int>(240 * k);
            for (int y = 0; y < tall; ++y) {
                const auto c = geom::stressColour(1.0 - static_cast<double>(y) / tall);
                painter.fillRect(left, top + y, wide, 1, QColor(c[0], c[1], c[2]));
            }
            painter.setPen(QColor(0x22, 0x22, 0x22));
            painter.drawText(QPointF(left, top - 10 * k), m_unit);
            for (int i = 0; i <= 4; ++i) {
                const double value = m_top * (4 - i) / 4.0;
                painter.drawText(QPointF(left + wide + 6 * k, top + tall * i / 4.0 + 5 * k), QLocale().toString(value, 'g', 3));
            }
        }
        return image;
    }

protected:
    void paintEvent(QPaintEvent*) override {
        const double ratio = devicePixelRatioF() * (m_coarse ? 0.5 : 1.0);
        const QSize size(std::max(1, static_cast<int>(width() * ratio)), std::max(1, static_cast<int>(height() * ratio)));
        if (m_image.isNull() || m_image.size() != size) m_image = picture(size);
        QPainter painter(this);
        painter.setRenderHint(QPainter::SmoothPixmapTransform);
        painter.drawImage(rect(), m_image);
    }
    void mousePressEvent(QMouseEvent* event) override { m_last = event->position(); }
    void mouseMoveEvent(QMouseEvent* event) override {
        const QPointF by = event->position() - m_last;
        m_last = event->position();
        if (event->buttons() & (Qt::RightButton | Qt::MiddleButton)) m_view.panX += by.x() / height(), m_view.panY += by.y() / height();
        else if (event->buttons() & Qt::LeftButton) m_view.yaw -= 0.4 * by.x(), m_view.pitch = std::clamp(m_view.pitch + 0.4 * by.y(), -89.0, 89.0);
        else return;
        touched();
    }
    void wheelEvent(QWheelEvent* event) override {
        m_view.zoom = std::clamp(m_view.zoom * std::pow(1.0015, event->angleDelta().y()), 0.2, 40.0);
        touched();
    }
    void mouseDoubleClickEvent(QMouseEvent*) override { m_view = {}, touched(); }

private:
    // Half as fine while it moves.
    void touched() { m_coarse = true, m_image = {}, m_fine.start(), update(); }

    std::shared_ptr<const geom::Mesh> m_mesh;
    std::vector<float> m_values, m_moved;
    double m_top = 0.0, m_scale = 0.0;
    QString m_unit;
    geom::StressView m_view;
    QImage m_image;
    QPointF m_last;
    QTimer m_fine;
    bool m_coarse = false;
};

struct Run {
    std::atomic<double> part{0.0};
    std::atomic<bool> stop{false}, ready{false};
    geom::StressInput input;
    std::shared_ptr<const geom::Mesh> mesh;
    geom::StressResult result;
    std::thread thread;
    ~Run() {
        stop = true;
        if (thread.joinable()) thread.join();
    }
};

// What the solver says when it cannot.
[[maybe_unused]] const char* const kStressErrors[] = {
    QT_TRANSLATE_NOOP("Stress", "a load's face is not on this body"),
    QT_TRANSLATE_NOOP("Stress", "no face is held"),
    QT_TRANSLATE_NOOP("Stress", "the body is not closed"),
    QT_TRANSLATE_NOOP("Stress", "the body is thinner than the grid is fine"),
    QT_TRANSLATE_NOOP("Stress", "the equations could not be solved: is every piece of the body held?"),
    QT_TRANSLATE_NOOP("Stress", "the held faces are smaller than the grid is fine"),
    QT_TRANSLATE_NOOP("Stress", "there is no body"),
    QT_TRANSLATE_NOOP("Stress", "there is no load"),
};

struct Load {
    std::vector<std::uint32_t> faces;
    std::array<double, 4> values{0.0, -1000.0, 0.0, 0.0};  // N along X, Y, Z; N/mm² against them
};

}  // namespace

void MainWindow::showPartStress() {
    static QPointer<QDialog> open;
    if (open) {
        open->raise(), open->activateWindow();
        return;
    }
    if (m_document.type() != core::DocumentType::Part || m_shape.isNull()) {
        statusBar()->showMessage(tr("Open a part with a body: an assembly's parts are worked out one by one."), 6000);
        return;
    }
    auto* dialog = new QDialog(this);
    open = dialog;
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(tr("Strength of the Part"));
    auto* across = new QHBoxLayout(dialog);
    auto* left = new QVBoxLayout;
    across->addLayout(left);
    // The picture comes with the first result: until then the model behind has to be seen for picking.
    auto* side = new QWidget(dialog);
    auto* right = new QVBoxLayout(side);
    right->setContentsMargins(0, 0, 0, 0);
    across->addWidget(side, 1);
    side->hide();

    struct State {
        std::vector<std::uint32_t> held;
        std::vector<Load> loads;
        std::unique_ptr<Run> run;
        std::shared_ptr<const geom::Mesh> mesh;
        geom::StressResult strength, swinging;
        double yield = 235.0, size = 1.0;
        std::size_t triangles = 0;
    };
    auto state = std::make_shared<State>();
    const auto namesOf = [](const std::vector<std::uint32_t>& faces) { return faces.empty() ? tr("none yet") : tr("%n face(s)", nullptr, static_cast<int>(faces.size())); };
    const auto picked = [this] {
        std::vector<std::uint32_t> out;
        for (const int face : m_viewport->selectedFaces()) out.push_back(static_cast<std::uint32_t>(face));
        return out;
    };

    auto* hint = new QLabel(tr("Select faces in the model (Shift or Ctrl adds more), then press a button here."), dialog);
    hint->setWordWrap(true);
    left->addWidget(hint);
    auto* heldRow = new QHBoxLayout;
    auto* heldLabel = new QLabel(namesOf({}), dialog);
    auto* hold = new QPushButton(tr("Hold the Selected Faces"), dialog);
    auto* showHeld = new QPushButton(tr("Show"), dialog);
    heldRow->addWidget(hold);
    heldRow->addWidget(heldLabel, 1);
    heldRow->addWidget(showHeld);
    left->addLayout(heldRow);
    auto* loadRow = new QHBoxLayout;
    auto* load = new QPushButton(tr("Load the Selected Faces"), dialog);
    auto* drop = new QPushButton(tr("Remove the Load"), dialog);
    loadRow->addWidget(load);
    loadRow->addWidget(drop);
    loadRow->addStretch(1);
    left->addLayout(loadRow);
    auto* table = new QTableWidget(0, 5, dialog);
    table->setHorizontalHeaderLabels({tr("Faces"), tr("X, N"), tr("Y, N"), tr("Z, N"), tr("Pressure, N/mm²")});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(4, QHeaderView::ResizeToContents);
    table->verticalHeader()->hide();
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setMinimumWidth(430);
    table->setMaximumHeight(170);
    left->addWidget(table);
    auto* form = new QFormLayout;
    left->addLayout(form);
    auto* weight = new QCheckBox(tr("Its own weight, down along Y"), dialog);
    form->addRow(QString(), weight);
    auto* material = new QComboBox(dialog);
    for (const geom::StressSteel& each : geom::stressMaterials()) material->addItem(QString::fromLatin1(each.name));
    form->addRow(tr("Material:"), material);
    // What the part is made of already, as near as the list has it.
    const QString made = QString::fromStdString(m_document.appearance().material);
    material->setCurrentText(made.startsWith(QStringLiteral("alumin")) ? QStringLiteral("EN AW-6082-T6") : made.startsWith(QStringLiteral("stainless")) ? QStringLiteral("1.4301") : made == QStringLiteral("cast-iron") ? QStringLiteral("EN-GJL-250") : QStringLiteral("S235"));
    auto* fine = new QComboBox(dialog);
    for (const auto& [name, cells] : {std::pair{tr("Coarse, quick"), 20000}, std::pair{tr("Medium"), 60000}, std::pair{tr("Fine"), 200000}, std::pair{tr("Very fine, slow"), 600000}}) fine->addItem(name, cells);
    fine->setCurrentIndex(1);
    form->addRow(tr("Fineness:"), fine);
    auto* modes = new QSpinBox(dialog);
    modes->setRange(1, 12);
    modes->setValue(4);
    form->addRow(tr("Natural frequencies, how many:"), modes);
    auto* start = new QPushButton(tr("Work Out the Strength"), dialog);
    auto* swing = new QPushButton(tr("Work Out the Frequencies"), dialog);
    auto* buckle = new QPushButton(tr("Work Out the Buckling"), dialog);
    buckle->setToolTip(tr("The stresses, and how many times these loads the part carries before it gives way sideways"));
    auto* stop = new QPushButton(tr("Stop"), dialog);
    auto* bar = new QProgressBar(dialog);
    bar->setRange(0, 100);
    auto* go = new QHBoxLayout;
    go->addWidget(start);
    go->addWidget(swing);
    left->addLayout(go);
    auto* second = new QHBoxLayout;
    second->addWidget(buckle);
    second->addWidget(stop);
    left->addLayout(second);
    left->addWidget(bar);
    auto* told = new QLabel(dialog);
    told->setWordWrap(true);
    told->setTextInteractionFlags(Qt::TextSelectableByMouse);
    told->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    left->addWidget(told, 1);
    for (QPushButton* each : {hold, showHeld, load, drop, start, swing, buckle, stop}) each->setAutoDefault(false);

    auto* picture = new StressPicture(dialog);
    right->addWidget(picture, 1);
    auto* under = new QHBoxLayout;
    auto* what = new QComboBox(dialog);
    what->setMinimumContentsLength(18);
    auto* slider = new QSlider(Qt::Horizontal, dialog);
    slider->setRange(0, 100);
    slider->setValue(40);
    auto* keep = new QPushButton(tr("Save Picture..."), dialog);
    keep->setAutoDefault(false);
    under->addWidget(new QLabel(tr("Show:"), dialog));
    under->addWidget(what);
    under->addSpacing(12);
    under->addWidget(new QLabel(tr("Movement enlarged:"), dialog));
    under->addWidget(slider, 1);
    under->addWidget(keep);
    right->addLayout(under);

    // The slider's middle moves the farthest point by a twentieth of the part's size.
    const auto scaleNow = [state, slider, what] {
        const double part = slider->value() / 100.0, wanted = 0.3 * part * part * state->size;
        return what->currentData().toInt() >= 10 ? wanted : state->strength.largest > 0.0 ? wanted / state->strength.largest : 0.0;
    };
    const auto draw = [state, picture, what, scaleNow] {
        if (!state->mesh || what->count() == 0) return;
        const int kind = what->currentData().toInt();
        const auto lengths = [](const std::vector<float>& field) {
            std::vector<float> out;
            out.reserve(field.size() / 3);
            for (std::size_t i = 0; i + 2 < field.size(); i += 3) out.push_back(std::hypot(field[i], field[i + 1], field[i + 2]));
            return out;
        };
        if (kind == 0) picture->show(state->mesh, state->strength.stress, state->strength.worst, state->strength.moved, scaleNow(), QStringLiteral("N/mm²"));
        else if (kind == 1) picture->show(state->mesh, state->strength.stress, state->yield, state->strength.moved, scaleNow(), QStringLiteral("N/mm²"));
        else if (kind == 2) picture->show(state->mesh, lengths(state->strength.moved), state->strength.largest, state->strength.moved, scaleNow(), QStringLiteral("mm"));
        else if (const auto way = static_cast<std::size_t>(kind - 30); kind >= 30 && way < state->strength.buckled.size()) picture->show(state->mesh, lengths(state->strength.buckled[way]), 1.0, state->strength.buckled[way], scaleNow(), QString());
        else if (const auto mode = static_cast<std::size_t>(kind - 10); mode < state->swinging.shapes.size()) picture->show(state->mesh, lengths(state->swinging.shapes[mode]), 1.0, state->swinging.shapes[mode], scaleNow(), QString());
    };
    connect(what, &QComboBox::currentIndexChanged, dialog, draw);
    connect(slider, &QSlider::valueChanged, dialog, [picture, scaleNow] { picture->setScale(scaleNow()); });
    connect(keep, &QPushButton::clicked, dialog, [this, dialog, picture] {
        QSettings settings;
        const QString folder = settings.value(QStringLiteral("stress/folder"), QStandardPaths::writableLocation(QStandardPaths::PicturesLocation)).toString();
        QString file = QFileDialog::getSaveFileName(dialog, tr("Save Picture..."), QDir(folder).filePath(QString::fromStdString(m_document.name()) + QStringLiteral(".png")), QStringLiteral("PNG (*.png)"));
        if (file.isEmpty()) return;
        if (!file.endsWith(QStringLiteral(".png"), Qt::CaseInsensitive)) file += QStringLiteral(".png");
        settings.setValue(QStringLiteral("stress/folder"), QFileInfo(file).absolutePath());
        if (!picture->picture(picture->size() * 2).save(file)) QMessageBox::warning(dialog, tr("Strength of the Part"), tr("The file could not be saved:\n%1").arg(file));
    });

    connect(hold, &QPushButton::clicked, dialog, [=] {
        state->held = picked();
        heldLabel->setText(namesOf(state->held));
    });
    const auto select = [this](const std::vector<std::uint32_t>& faces) {
        std::vector<int> out(faces.begin(), faces.end());
        m_viewport->selectFaces(out);
    };
    connect(showHeld, &QPushButton::clicked, dialog, [=] { select(state->held); });
    connect(load, &QPushButton::clicked, dialog, [=] {
        Load one;
        one.faces = picked();
        if (one.faces.empty()) {
            told->setText(tr("No face is selected in the model."));
            return;
        }
        state->loads.push_back(one);
        const int row = table->rowCount();
        table->insertRow(row);
        auto* name = new QTableWidgetItem(namesOf(one.faces));
        name->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
        table->setItem(row, 0, name);
        for (int c = 0; c < 4; ++c) {
            auto* box = new QDoubleSpinBox(table);
            box->setRange(-1e9, 1e9);
            box->setDecimals(c == 3 ? 3 : 1);
            box->setMinimumWidth(40);
            box->setButtonSymbols(QAbstractSpinBox::NoButtons);
            box->setValue(one.values[static_cast<std::size_t>(c)]);
            table->setCellWidget(row, c + 1, box);
        }
        table->selectRow(row);
    });
    connect(drop, &QPushButton::clicked, dialog, [=] {
        const int row = table->currentRow();
        if (row < 0) return;
        state->loads.erase(state->loads.begin() + row);
        table->removeRow(row);
    });
    connect(table, &QTableWidget::cellClicked, dialog, [=](int row, int) { select(state->loads[static_cast<std::size_t>(row)].faces); });

    auto* watch = new QTimer(dialog);
    watch->setInterval(100);
    const auto busy = [=](bool on) {
        for (QWidget* each : std::initializer_list<QWidget*>{hold, load, drop, start, swing, buckle, table}) each->setEnabled(!on);
        stop->setEnabled(on);
        bar->setVisible(on);
    };
    busy(false);
    const auto begin = [=, this](int wanted, int buckles = 0) {
        const geom::Mesh plain = m_kernel->tessellate(m_shape);
        if (state->triangles != 0 && state->triangles != plain.triangleCount()) {
            // Faces are known by their numbers, and those may have moved.
            state->held.clear(), state->loads.clear();
            table->setRowCount(0);
            heldLabel->setText(namesOf({}));
            state->triangles = 0;
            told->setText(tr("The part was changed: pick its faces again."));
            return;
        }
        state->triangles = plain.triangleCount();
        state->run = std::make_unique<Run>();
        Run& run = *state->run;
        run.input.held = state->held;
        run.input.cells = fine->currentData().toInt();
        run.input.modes = wanted;
        run.input.buckles = buckles;
        const auto& steel = geom::stressMaterials()[static_cast<std::size_t>(material->currentIndex())];
        run.input.material = steel.material;
        state->yield = steel.yield;
        for (int row = 0; row < table->rowCount(); ++row) {
            const auto value = [&](int c) { return static_cast<QDoubleSpinBox*>(table->cellWidget(row, c))->value(); };
            run.input.loads.push_back({state->loads[static_cast<std::size_t>(row)].faces, {value(1), value(2), value(3)}, value(4)});
        }
        if (weight->isChecked()) run.input.gravity = {0.0, -9.81, 0.0};
        run.input.progress = [&run](double part) {
            run.part = part;
            return !run.stop;
        };
        run.mesh = std::make_shared<const geom::Mesh>(geom::stressMesh(plain, run.input.cells));
        std::array<float, 3> low{1e30f, 1e30f, 1e30f}, high{-1e30f, -1e30f, -1e30f};
        for (std::size_t i = 0; i < plain.positions.size(); ++i) low[i % 3] = std::min(low[i % 3], plain.positions[i]), high[i % 3] = std::max(high[i % 3], plain.positions[i]);
        state->size = std::hypot(high[0] - low[0], high[1] - low[1], high[2] - low[2]);
        run.thread = std::thread([&run] {
            run.result = geom::partStress(*run.mesh, run.input);
            run.ready = true;
        });
        told->setText(tr("Working it out..."));
        busy(true);
        watch->start();
    };
    connect(start, &QPushButton::clicked, dialog, [=] { begin(0); });
    connect(swing, &QPushButton::clicked, dialog, [=] { begin(modes->value()); });
    connect(buckle, &QPushButton::clicked, dialog, [=] { begin(0, 3); });
    connect(stop, &QPushButton::clicked, dialog, [state] {
        if (state->run) state->run->stop = true;
    });
    connect(watch, &QTimer::timeout, dialog, [=] {
        Run& run = *state->run;
        bar->setValue(static_cast<int>(100.0 * run.part));
        if (!run.ready) return;
        watch->stop();
        run.thread.join();
        busy(false);
        if (!run.result.error.empty()) {
            told->setText(run.result.error == "stopped" ? tr("Stopped.") : tr("It cannot be worked out: %1").arg(QCoreApplication::translate("Stress", run.result.error.c_str())));
            return;
        }
        state->mesh = run.mesh;
        if (side->isHidden()) {
            side->show();
            dialog->resize(1120, std::max(dialog->height(), 680));
            const QRect room = dialog->screen()->availableGeometry();
            dialog->move(std::max(room.left(), std::min(dialog->x(), room.right() - 1130)), std::max(room.top(), std::min(dialog->y(), room.bottom() - 720)));
        }
        const auto number = [](double value, int decimals) { return QLocale().toString(value, 'f', decimals); };
        const auto place = [&](const std::array<double, 3>& p) { return QStringLiteral("(%1; %2; %3)").arg(number(p[0], 0), number(p[1], 0), number(p[2], 0)); };
        const QSignalBlocker quiet(what);
        what->clear();
        QString text;
        if (run.input.modes > 0) {
            state->swinging = std::move(run.result);
            text = QStringLiteral("<b>%1</b><br>").arg(tr("Natural frequencies"));
            for (std::size_t i = 0; i < state->swinging.frequencies.size(); ++i) {
                const QString one = tr("%1. %2 Hz").arg(i + 1).arg(number(state->swinging.frequencies[i], 1));
                what->addItem(one, 10 + static_cast<int>(i));
                text += one + QStringLiteral("<br>");
            }
            text += tr("A drive that turns or knocks at one of them makes it swing hard: keep a fifth away.");
        } else {
            state->strength = std::move(run.result);
            const geom::StressResult& r = state->strength;
            what->addItem(tr("Stress"), 0), what->addItem(tr("Stress, red from the yield point on"), 1), what->addItem(tr("Movement"), 2);
            const double safety = state->yield / std::max(r.worst, 1e-9);
            QString buckles;
            if (run.input.buckles > 0 && r.buckling.empty()) buckles = tr("These loads do not make it buckle.") + QStringLiteral("<br>");
            for (std::size_t i = 0; i < r.buckling.size(); ++i) {
                what->addItem(tr("Buckling %1: at %2 times the loads").arg(i + 1).arg(number(r.buckling[i], 2)), 30 + static_cast<int>(i));
                if (i == 0) buckles = QStringLiteral("<span style='color:%1'><b>%2</b></span><br>").arg(r.buckling[0] >= 3.0 ? QStringLiteral("#2e9e4a") : QStringLiteral("#d0453a"), tr("It buckles at %1 times these loads").arg(number(r.buckling[0], 2))) +
                                      tr("This holds for a straight part loaded in its middle. A real one gives way sooner: want at least 3.") + QStringLiteral("<br>");
            }
            text = QStringLiteral("<b>%1</b><br><span style='color:%2'><b>%3</b></span><br>").arg(tr("Largest stress %1 N/mm² at %2").arg(number(r.worst, 1), place(r.worstAt)), safety >= 1.0 ? QStringLiteral("#2e9e4a") : QStringLiteral("#d0453a"), tr("Safety against yielding %1").arg(number(safety, 2)));
            text += buckles + tr("Away from the held faces %1 N/mm² at %2").arg(number(r.worstAway, 1), place(r.worstAwayAt)) + QStringLiteral("<br>") + tr("Largest movement %1 mm at %2").arg(number(r.largest, 4), place(r.largestAt)) + QStringLiteral("<br>") +
                    tr("Force in the held faces %1 N").arg(place({-r.applied[0], -r.applied[1], -r.applied[2]})) + QStringLiteral("<br>") + tr("Mass %1 kg").arg(number(r.mass, 3)) + QStringLiteral("<br><br>") +
                    tr("In sharp inner corners and at held edges the stress grows with the fineness: judge it a little beside them.");
        }
        const geom::StressResult& r = run.input.modes > 0 ? state->swinging : state->strength;
        text += QStringLiteral("<br><small>%1</small>").arg(tr("%1 bricks of %2 mm").arg(QLocale().toString(r.cells), number(r.cell, 2)));
        told->setText(text);
        if (run.input.buckles > 0 && !state->strength.buckled.empty()) what->setCurrentIndex(3);
        draw();
    });
    connect(dialog, &QObject::destroyed, this, [state] { state->run.reset(); });
    dialog->resize(460, 640);
    dialog->show();
    dialog->move(mapToGlobal(QPoint(std::max(0, width() - dialog->width() - 24), 130)));
}
