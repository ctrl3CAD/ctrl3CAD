#include "ProductView.h"

#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QLabel>
#include <QRegularExpression>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QTimer>
#include <algorithm>

#include "DrawingWidget.h"
#include "Viewport.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/ProductDrawing.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Packages.h"
#include "ctrl3d/io/RobotFiles.h"

namespace core = ctrl3d::core;
namespace geom = ctrl3d::geom;
namespace io = ctrl3d::io;

namespace {

bool load(const std::string& path, core::Document& out, std::string& error) { return io::load(path, out, error); }

QString fileFor(const QString& name, const char* ending) {
    static const QRegularExpression unfit(QStringLiteral(R"([\\/:*?"<>|=]+)"));
    const QString folder = QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + QStringLiteral("/products");
    QDir().mkpath(folder);
    return folder + QLatin1Char('/') + QString(name).replace(unfit, QStringLiteral(" ")) + QLatin1String(ending);
}

}  // namespace

ProductView::ProductView(const Settings& settings, core::Sheet sheet, QWidget* parent) : QTabWidget(parent), m_sheet(std::move(sheet)), m_kernel(geom::createKernel()) {
    m_builder = std::make_unique<geom::DrawingBuilder>(*m_kernel, load);
    if (const QString cache = QStandardPaths::writableLocation(QStandardPaths::CacheLocation); !cache.isEmpty()) m_builder->setProjectionCache(QDir(cache).filePath(QStringLiteral("projections")).toStdString());
    m_model = new QStackedWidget(this);
    m_viewport = new Viewport(m_model);
    m_viewport->setBasePlanesVisible(false);
    m_viewport->setConfirmVisible(false);
    m_viewport->setNavigation(settings);
    m_viewport->setCubeCorner(settings.cubeCorner);
    m_picture = new QLabel(m_model);
    m_picture->setAlignment(Qt::AlignCenter);
    m_picture->setWordWrap(true);
    m_model->addWidget(m_viewport);
    m_model->addWidget(m_picture);
    m_paper = new QStackedWidget(this);
    m_drawing = new DrawingWidget(m_paper);
    m_nothing = new QLabel(m_paper);
    m_nothing->setAlignment(Qt::AlignCenter);
    m_nothing->setWordWrap(true);
    m_paper->addWidget(m_drawing);
    m_paper->addWidget(m_nothing);
    addTab(m_model, tr("3D Model"));
    addTab(m_paper, tr("Drawing"));
    m_model->setCurrentWidget(m_picture);
    m_paper->setCurrentWidget(m_nothing);
    // The drawing is worked out when it is looked at.
    connect(this, &QTabWidget::currentChanged, this, [this] { draw(); });
}

ProductView::~ProductView() = default;

void ProductView::showPicture(const QPixmap& picture, const QString& words) {
    m_file.clear();
    if (picture.isNull()) m_picture->setText(words);
    else m_picture->setPixmap(picture);
    m_nothing->setText(words);
    m_model->setCurrentWidget(m_picture);
    m_paper->setCurrentWidget(m_nothing);
}

void ProductView::show(const core::Document& model, const QString& file) {
    std::string error;
    if (!io::save(model, file.toStdString(), error)) return showPicture({}, QString::fromStdString(error));
    m_file = file, m_drawn = false;
    geom::Mesh mesh;
    if (model.type() == core::DocumentType::Assembly) {
        geom::AssemblyBuilder builder(*m_kernel, load);
        mesh = builder.build(model).mesh;
    } else {
        mesh = m_kernel->tessellate(geom::buildModel(*m_kernel, model).shape);
        const std::uint32_t colour = model.appearance().color;
        const std::uint32_t faces = mesh.triangleFace.empty() ? 0 : *std::max_element(mesh.triangleFace.begin(), mesh.triangleFace.end()) + 1;
        if (colour != 0) mesh.faceColor.assign(faces, colour);
    }
    m_model->setCurrentWidget(m_viewport);
    m_viewport->setMesh(std::move(mesh), true);
    // Once more when the window has its size.
    QTimer::singleShot(0, m_viewport, [this] { m_viewport->zoomToFit(); });
    draw();
}

bool ProductView::showDrive(const core::DriveShape& shape, const QString& maker, const QString& name, double mass) {
    const QString file = fileFor(maker + QLatin1Char(' ') + name, ".ctrl3d");
    // A maker's own model takes a while to read.
    if (!shape.model.empty()) QApplication::setOverrideCursor(Qt::WaitCursor);
    struct Back {
        bool waiting;
        ~Back() { if (waiting) QApplication::restoreOverrideCursor(); }
    } back{!shape.model.empty()};
    const auto part = io::driveDocument(shape, (maker + QLatin1Char(' ') + name).toStdString(), file.toStdString());
    if (!part) return false;
    m_robot.clear(), m_slotted.reset(), m_shape = shape, m_maker = maker, m_name = name, m_mass = mass;
    show(*part, file);
    return true;
}

bool ProductView::showProfile(const core::SlottedProfile& profile, double length) {
    const auto part = core::slottedPart(profile, length);
    if (!part) return false;
    m_robot.clear(), m_slotted = profile, m_length = length;
    m_maker = QString::fromStdString(profile.maker), m_name = QString::fromStdString(profile.name), m_mass = core::valuesOf(profile).mass * length / 1000.0;
    show(*part, fileFor(QString::fromStdString(part->name()), ".ctrl3d"));
    return true;
}

bool ProductView::showRobot(const QString& folder) {
    std::string error;
    const auto model = io::robotOnShow(folder.toStdString(), &error);
    if (!model) return false;
    m_robot = folder;
    show(*model, fileFor(QDir(folder).dirName(), ".ctrl3dasm"));
    return true;
}

std::optional<core::Document> ProductView::sheet() {
    core::Sheet fresh = m_sheet;
    core::Document sheet;
    if (m_robot.isEmpty()) {
        fresh.titleBlock.fields["title"] = m_name.toStdString(), fresh.titleBlock.fields["company"] = m_maker.toStdString();
        if (m_mass > 0.0) fresh.titleBlock.fields["mass"] = core::formatValue(m_mass, -1, fresh.standard) + " kg";
        sheet = m_slotted ? geom::slottedDrawing(*m_builder, m_file.toStdString(), *m_slotted, m_length, fresh) : geom::driveDrawing(*m_builder, m_file.toStdString(), m_shape, fresh);
    } else {
        const auto robot = io::loadRobot(m_robot.toStdString());
        if (!robot) return std::nullopt;
        fresh.titleBlock.fields["title"] = robot->name, fresh.titleBlock.fields["company"] = robot->maker;
        sheet = geom::robotDrawing(*m_builder, m_file.toStdString(), *robot, fresh);
    }
    return sheet;
}

bool ProductView::saveAs(const QString& path, QString* error) {
    if (m_file.isEmpty()) return false;
    std::string why;
    bool done = false;
    if (const QString ending = QFileInfo(path).suffix().toLower(); ending != QLatin1String("step") && ending != QLatin1String("stp")) {
        if (const auto paper = sheet()) done = geom::writeDrawing({m_builder->draw(paper->drawing(), 0)}, path.toStdString(), why);
    } else if (core::Document model; io::load(m_file.toStdString(), model, why)) {
        if (model.type() == core::DocumentType::Assembly) {
            std::vector<std::string> missing;
            geom::AssemblyBuilder builder(*m_kernel, load);
            builder.build(model);
            done = builder.exportStep(model, path.toStdString(), missing);
            if (!missing.empty()) why = missing.front();
        } else if (const auto original = model.properties().find("3D model"); original != model.properties().end() && original->second == "original") {
            // The maker's own file, as it gave it.
            const QString own = QFileInfo(m_file).path() + QLatin1Char('/') + QFileInfo(m_file).completeBaseName() + QStringLiteral(".step");
            done = QFileInfo(own) == QFileInfo(path) || ((!QFile::exists(path) || QFile::remove(path)) && QFile::copy(own, path));
        } else {
            done = m_kernel->exportStep(geom::buildModel(*m_kernel, model).shape, path.toStdString(), model.appearance().color, model.faceColors());
        }
    }
    if (!done && error != nullptr) *error = QString::fromStdString(why);
    return done;
}

void ProductView::draw() {
    if (currentWidget() != m_paper || m_drawn || m_file.isEmpty()) return;
    m_drawn = true;
    const auto paper = sheet();
    if (!paper) return;
    m_drawing->setSheet(m_builder->draw(paper->drawing(), 0), paper->drawing(), 0);
    m_drawing->setSheetNames({}, 0, false);
    m_drawing->setEnabled(true);
    m_paper->setCurrentWidget(m_drawing);
    m_drawing->fit();
}
