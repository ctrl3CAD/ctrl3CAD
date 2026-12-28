// The Aluminium Frame dialog: posts and beams of the profiles in the downloaded library, put together
// with brackets, screws and T-nuts; the cut list, mass and sag as the numbers change.
#include "MainWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStatusBar>
#include <QVBoxLayout>

#include "LibraryWindow.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/io/Packages.h"
#include "ctrl3d/io/PipeRouteFiles.h"

namespace core = ctrl3d::core;

void MainWindow::profileFrame() {
    if (m_document.type() != core::DocumentType::Assembly) {
        QMessageBox::information(this, tr("Aluminium Frame"), tr("An aluminium frame is put together in an assembly."));
        return;
    }
    const auto kept = ctrl3d::io::profileFramesOf(m_document);
    core::ProfileFrameSpec start;
    QString called = tr("Frame");
    if (!kept.empty()) start = kept.begin()->second, called = QString::fromStdString(kept.begin()->first);
    std::vector<core::SlottedProfile> all = ctrl3d::io::slottedProfiles(LibraryWindow::folder().toStdString());
    // The profiles a frame has stay, should their package be gone.
    if (!kept.empty())
        for (const core::SlottedProfile& each : {start.beam, start.post ? *start.post : start.beam})
            if (core::findSlotted(all, core::fullName(each)) == nullptr) all.insert(all.begin(), each);
    std::erase_if(all, [](const core::SlottedProfile& p) { return p.closed != 0; });     // a bracket needs a slot on every side
    if (all.empty()) {
        if (QMessageBox::question(this, tr("Aluminium Frame"), tr("The profiles come from the library to download, category Profiles. Open it now?")) == QMessageBox::Yes) showLibraryWindow();
        return;
    }

    QDialog dialog(this);
    dialog.setWindowTitle(tr("Aluminium Frame"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* sides = new QHBoxLayout;
    layout->addLayout(sides);
    auto* form = new QFormLayout;
    auto* second = new QFormLayout;
    sides->addLayout(form);
    sides->addSpacing(16);
    sides->addLayout(second);
    auto* name = new QLineEdit(called, &dialog);
    form->addRow(tr("Name:"), name);
    auto* maker = new QComboBox(&dialog);
    for (const auto& p : all)
        if (const QString text = QString::fromStdString(p.maker); maker->findText(text) < 0) maker->addItem(text);
    form->addRow(tr("Maker:"), maker);
    auto* post = new QComboBox(&dialog);
    auto* beam = new QComboBox(&dialog);
    for (QComboBox* each : {post, beam}) each->setMaxVisibleItems(24);
    form->addRow(tr("Posts:"), post);
    form->addRow(tr("Beams:"), beam);
    auto* flat = new QCheckBox(tr("Lay oblong beams flat"), &dialog);
    flat->setChecked(start.flat);
    form->addRow(QString(), flat);
    const auto mm = [&](double low, double high, double value, const QString& special = QString()) {
        auto* box = new QDoubleSpinBox(&dialog);
        box->setRange(low, high);
        box->setDecimals(0);
        box->setSingleStep(10.0);
        box->setSuffix(QStringLiteral(" mm"));
        if (!special.isEmpty()) box->setSpecialValueText(special);
        box->setValue(value);
        return box;
    };
    auto* width = mm(50, 20000, start.width);
    form->addRow(tr("Width:"), width);
    auto* depth = mm(50, 20000, start.depth);
    form->addRow(tr("Depth:"), depth);
    auto* height = mm(50, 20000, start.height);
    form->addRow(tr("Height with feet:"), height);
    auto* lowest = mm(-1, 20000, start.lowest, tr("auto"));
    lowest->setToolTip(tr("The top of the lowest beams over the floor; 0 for none"));
    second->addRow(tr("Lowest beams at:"), lowest);
    QStringList heights;
    for (const double each : start.levels) heights << QString::number(each);
    auto* levels = new QLineEdit(heights.join(QLatin1String("; ")), &dialog);
    levels->setPlaceholderText(tr("such as 400; 700"));
    levels->setToolTip(tr("More levels between: the height of their top over the floor, in mm"));
    second->addRow(tr("More levels at:"), levels);
    auto* across = new QSpinBox(&dialog);
    across->setRange(0, 50);
    across->setValue(start.across);
    across->setToolTip(tr("Bars from front to back in every level but the lowest"));
    second->addRow(tr("Cross bars:"), across);
    auto* load = new QDoubleSpinBox(&dialog);
    load->setRange(0, 1e6);
    load->setDecimals(0);
    load->setSingleStep(100.0);
    load->setSuffix(QStringLiteral(" N"));
    load->setValue(start.load);
    load->setToolTip(tr("Spread evenly over a level; 1 kg is about 10 N"));
    second->addRow(tr("Load on a level:"), load);
    auto* stock = mm(100, 20000, start.stock);
    second->addRow(tr("Bars are bought in:"), stock);
    auto* feet = new QCheckBox(tr("Levelling feet"), &dialog);
    feet->setChecked(start.feet);
    second->addRow(QString(), feet);
    auto* caps = new QCheckBox(tr("End caps"), &dialog);
    caps->setChecked(start.caps);
    second->addRow(QString(), caps);
    auto* result = new QLabel(&dialog);
    result->setWordWrap(true);
    result->setTextFormat(Qt::RichText);
    result->setMinimumHeight(170);
    result->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    layout->addWidget(result, 1);

    const auto chosen = [&](const QComboBox* box) -> const core::SlottedProfile* {
        const int at = box->currentData().isValid() ? box->currentData().toInt() : -1;
        return at >= 0 && at < static_cast<int>(all.size()) ? &all[static_cast<std::size_t>(at)] : nullptr;
    };
    // The beams that go with the posts: of the same module and slot.
    const auto fillBeams = [&] {
        const QString before = beam->currentText();
        const QSignalBlocker quiet(beam);
        beam->clear();
        const core::SlottedProfile* of = chosen(post);
        for (std::size_t i = 0; of != nullptr && i < all.size(); ++i) {
            const auto& p = all[i];
            if (p.maker != of->maker || std::abs(p.module - of->module) > 0.01 || std::abs(p.slot - of->slot) > 0.3 || p.screw != of->screw) continue;
            if (std::min(p.width, p.height) > std::min(of->width, of->height) + 0.01) continue;
            beam->addItem(QString::fromStdString(p.name), static_cast<int>(i));
        }
        const int same = beam->findText(before);
        beam->setCurrentIndex(std::max(0, same >= 0 ? same : beam->findText(post->currentText())));
    };
    const auto fillPosts = [&] {
        {
            const QSignalBlocker quiet(post);
            post->clear();
            for (std::size_t i = 0; i < all.size(); ++i)
                if (QString::fromStdString(all[i].maker) == maker->currentText()) post->addItem(QString::fromStdString(all[i].name), static_cast<int>(i));
            // What most frames are made of.
            for (const char* common : {"Profile 8 40x40 light", "40x40L", "Profile 45x45", "V-Slot 20x40"})
                if (const int at = post->findText(QString::fromLatin1(common)); at >= 0) {
                    post->setCurrentIndex(at);
                    break;
                }
        }
        fillBeams();
    };
    if (!kept.empty()) maker->setCurrentText(QString::fromStdString(start.beam.maker));
    fillPosts();
    if (!kept.empty()) {
        post->setCurrentText(QString::fromStdString((start.post ? *start.post : start.beam).name));
        fillBeams();
        beam->setCurrentText(QString::fromStdString(start.beam.name));
    }
    const auto spec = [&] {
        core::ProfileFrameSpec s = start;
        if (const auto* p = chosen(beam)) s.beam = *p;
        s.post.reset();
        if (const auto* p = chosen(post); p != nullptr && p != chosen(beam)) s.post = *p;
        s.width = width->value(), s.depth = depth->value(), s.height = height->value();
        s.lowest = lowest->value();
        s.levels.clear();
        static const QRegularExpression between(QStringLiteral("[;\\s]+"));
        for (const QString& each : levels->text().split(between, Qt::SkipEmptyParts)) {
            bool ok = false;
            double at = QLocale().toDouble(each, &ok);
            if (!ok) at = each.toDouble(&ok);
            if (ok && at > 0.0) s.levels.push_back(at);
        }
        s.across = across->value(), s.load = load->value(), s.stock = stock->value();
        s.feet = feet->isChecked(), s.caps = caps->isChecked(), s.flat = flat->isChecked();
        return s;
    };
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, &dialog);
    auto* make = buttons->addButton(tr("Put Together"), QDialogButtonBox::AcceptRole);
    make->setDefault(true);
    layout->addWidget(buttons);
    const auto check = [&] {
        const core::ProfileFrameSpec s = spec();
        const core::ProfileFramePlan plan = core::planProfileFrame(s);
        make->setEnabled(plan.problems.empty());
        if (!plan.problems.empty()) return result->setText(QStringLiteral("<b>") + QString::fromStdString(plan.problems.front()).toHtmlEscaped() + QStringLiteral("</b>"));
        const QLocale say;
        QString text = tr("Mass %1 kg, %2 parts.").arg(say.toString(plan.mass, 'f', 1)).arg(plan.places.size());
        text += QStringLiteral("<br>") + tr("The weakest beam (%1 mm) sags %2 mm, stress %3 N/mm².").arg(say.toString(plan.span, 'f', 0), say.toString(plan.sag, 'f', 2), say.toString(plan.stress, 'f', 1));
        for (const auto& w : plan.warnings) text += QStringLiteral("<br><b>") + QString::fromStdString(w).toHtmlEscaped() + QStringLiteral("</b>");
        for (const auto& [profile, bars] : plan.cutting) {
            text += QStringLiteral("<br><br><b>") + QString::fromStdString(profile).toHtmlEscaped() + QStringLiteral("</b>");
            QStringList pieces;
            for (const auto& each : plan.bars)
                if (each.profile == profile) pieces << QStringLiteral("%1 × %2 mm").arg(each.count).arg(say.toString(each.length));
            text += QStringLiteral("<br>") + pieces.join(QStringLiteral(", ")) + QStringLiteral("<br>") + tr("To buy: %1 bars of %2 mm").arg(bars.size()).arg(say.toString(s.stock, 'f', 0));
        }
        result->setText(text);
    };
    connect(maker, &QComboBox::currentIndexChanged, &dialog, [&] { fillPosts(), check(); });
    connect(post, &QComboBox::currentIndexChanged, &dialog, [&] { fillBeams(), check(); });
    connect(beam, &QComboBox::currentIndexChanged, &dialog, check);
    for (QDoubleSpinBox* box : {width, depth, height, lowest, load, stock}) connect(box, &QDoubleSpinBox::valueChanged, &dialog, check);
    connect(across, &QSpinBox::valueChanged, &dialog, check);
    connect(levels, &QLineEdit::textChanged, &dialog, check);
    for (QCheckBox* box : {feet, caps, flat}) connect(box, &QCheckBox::toggled, &dialog, check);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    check();
    dialog.resize(720, dialog.sizeHint().height());
    if (dialog.exec() != QDialog::Accepted) return;

    const std::string title = name->text().trimmed().toStdString();
    QString folder = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/toolbox");
    if (!m_filePath.isEmpty()) folder = QFileInfo(m_filePath).dir().filePath(QStringLiteral("toolbox"));
    std::string error;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto made = ctrl3d::io::makeProfileFrame(m_document, title, spec(), folder.toStdString(), error);
    QApplication::restoreOverrideCursor();
    if (!made) {
        QMessageBox::warning(this, tr("Aluminium Frame"), tr("The frame cannot be put together:\n%1").arg(QString::fromStdString(error)));
        return;
    }
    m_history.execute(m_document, std::make_unique<core::SetRouteCommand>(made->components, made->mates, made->properties, "Aluminium frame " + title));
    refreshAll(true);
    statusBar()->showMessage(tr("Aluminium frame %1 - %2 parts, %3 kg.").arg(QString::fromStdString(title)).arg(made->plan.places.size()).arg(QLocale().toString(made->plan.mass, 'f', 1)), 10000);
}
