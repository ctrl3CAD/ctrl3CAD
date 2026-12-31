#pragma once

// A product of the library to look at: its model, to be turned and zoomed, and its drawing with the
// main dimensions.

#include <QTabWidget>
#include <memory>

#include "Settings.h"
#include <optional>

#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/core/SlottedProfile.h"
#include "ctrl3d/geom/DrawingModel.h"

class DrawingWidget;
class QLabel;
class QStackedWidget;
class Viewport;

class ProductView : public QTabWidget {
    Q_OBJECT

public:
    // 'sheet' is what its drawings start from: their standard and title block.
    ProductView(const Settings& settings, ctrl3d::core::Sheet sheet, QWidget* parent = nullptr);
    ~ProductView() override;

    // A drive by its maker's dimension sheet; false when that says too little.
    bool showDrive(const ctrl3d::core::DriveShape& shape, const QString& maker, const QString& name, double mass);
    // A piece of an aluminium profile.
    bool showProfile(const ctrl3d::core::SlottedProfile& profile, double length);
    // A robot out of the folder with its robot.json.
    bool showRobot(const QString& folder);
    // Nothing to turn: a picture and why.
    void showPicture(const QPixmap& picture, const QString& words);
    // The part or assembly that is shown; empty for none.
    QString file() const { return m_file; }
    // Writes what is shown by the ending: the model as STEP, its drawing as PDF, DXF, DWG or SVG.
    bool saveAs(const QString& path, QString* error);

private:
    void show(const ctrl3d::core::Document& model, const QString& file);
    void draw();
    std::optional<ctrl3d::core::Document> sheet();   // the drawing of what is shown

    ctrl3d::core::Sheet m_sheet;
    std::unique_ptr<ctrl3d::geom::Kernel> m_kernel;
    std::unique_ptr<ctrl3d::geom::DrawingBuilder> m_builder;
    QStackedWidget *m_model, *m_paper;
    Viewport* m_viewport;
    DrawingWidget* m_drawing;
    QLabel *m_picture, *m_nothing;
    QString m_file, m_robot, m_maker, m_name;
    ctrl3d::core::DriveShape m_shape;
    std::optional<ctrl3d::core::SlottedProfile> m_slotted;
    double m_mass = 0.0, m_length = 0.0;
    bool m_drawn = false;
};
