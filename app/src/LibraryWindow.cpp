#include "LibraryWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QDesktopServices>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QLocale>
#include <QMessageBox>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QPainter>
#include <QProgressBar>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollBar>
#include <QSettings>
#include <QSplitter>
#include <QStandardPaths>
#include <QTextBrowser>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>
#include <tuple>
#include <utility>

#include "Icons.h"
#include "ProductView.h"

namespace io = ctrl3d::io;

namespace {

constexpr int kChoicesInRow = 5;
constexpr qint64 kMostModel = 64 * 1024 * 1024;
constexpr int kAtOnce = 4;                         // files asked for at the same time
constexpr qint64 kMostIndex = 32 * 1024 * 1024;
constexpr qint64 kMostPicture = 4 * 1024 * 1024;

QString q(const std::string& text) { return QString::fromStdString(text); }

// The words of the packages that are said in the user's language.
QString known(const std::string& text) {
    static const char* const words[] = {
        QT_TRANSLATE_NOOP("LibraryWindow", "robots"),   QT_TRANSLATE_NOOP("LibraryWindow", "drives"),       QT_TRANSLATE_NOOP("LibraryWindow", "parts"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Payload"),  QT_TRANSLATE_NOOP("LibraryWindow", "Reach"),        QT_TRANSLATE_NOOP("LibraryWindow", "Axes"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Motors"),   QT_TRANSLATE_NOOP("LibraryWindow", "Gearboxes"),    QT_TRANSLATE_NOOP("LibraryWindow", "Rated torque"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Ratio"),    QT_TRANSLATE_NOOP("LibraryWindow", "Peak torque"),  QT_TRANSLATE_NOOP("LibraryWindow", "Speed"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Torque"),   QT_TRANSLATE_NOOP("LibraryWindow", "Backlash"),     QT_TRANSLATE_NOOP("LibraryWindow", "Mass"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Geared motors"), QT_TRANSLATE_NOOP("LibraryWindow", "Rated power"), QT_TRANSLATE_NOOP("LibraryWindow", "Original 3D models"), QT_TRANSLATE_NOOP("LibraryWindow", "Generated 3D models"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Output speed"), QT_TRANSLATE_NOOP("LibraryWindow", "Rated speed"), QT_TRANSLATE_NOOP("LibraryWindow", "Mounting"), QT_TRANSLATE_NOOP("LibraryWindow", "Brake"),
        QT_TRANSLATE_NOOP("LibraryWindow", "with"), QT_TRANSLATE_NOOP("LibraryWindow", "without"), QT_TRANSLATE_NOOP("LibraryWindow", "3D model"),
        QT_TRANSLATE_NOOP("LibraryWindow", "original"), QT_TRANSLATE_NOOP("LibraryWindow", "generated"), QT_TRANSLATE_NOOP("LibraryWindow", "Size"), QT_TRANSLATE_NOOP("LibraryWindow", "Flange"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Shaft"), QT_TRANSLATE_NOOP("LibraryWindow", "Shaft Ø"), QT_TRANSLATE_NOOP("LibraryWindow", "Feedback"), QT_TRANSLATE_NOOP("LibraryWindow", "Connection"), QT_TRANSLATE_NOOP("LibraryWindow", "Protection"),
        QT_TRANSLATE_NOOP("LibraryWindow", "with a key"), QT_TRANSLATE_NOOP("LibraryWindow", "smooth"), QT_TRANSLATE_NOOP("LibraryWindow", "connectors"), QT_TRANSLATE_NOOP("LibraryWindow", "cables"),
        QT_TRANSLATE_NOOP("LibraryWindow", "terminal box"), QT_TRANSLATE_NOOP("LibraryWindow", "Resolver"), QT_TRANSLATE_NOOP("LibraryWindow", "no sensor"), QT_TRANSLATE_NOOP("LibraryWindow", "Incremental encoder"),
        QT_TRANSLATE_NOOP("LibraryWindow", "Hiperface, one turn"), QT_TRANSLATE_NOOP("LibraryWindow", "Hiperface, many turns"), QT_TRANSLATE_NOOP("LibraryWindow", "Hiperface DSL, one turn"), QT_TRANSLATE_NOOP("LibraryWindow", "Hiperface DSL, many turns"),
        QT_TRANSLATE_NOOP("LibraryWindow", "EnDat, many turns"), QT_TRANSLATE_NOOP("LibraryWindow", "Hiperface SIL2, many turns"), QT_TRANSLATE_NOOP("LibraryWindow", "round connectors"), QT_TRANSLATE_NOOP("LibraryWindow", "connectors to the front"), QT_TRANSLATE_NOOP("LibraryWindow", "connectors to the back"), QT_TRANSLATE_NOOP("LibraryWindow", "terminal box to the back"), QT_TRANSLATE_NOOP("LibraryWindow", "terminal box to the front"), QT_TRANSLATE_NOOP("LibraryWindow", "one DSL connector"),
        QT_TRANSLATE_NOOP("LibraryWindow", "profiles"), QT_TRANSLATE_NOOP("LibraryWindow", "Profiles"),     QT_TRANSLATE_NOOP("LibraryWindow", "Module"),       QT_TRANSLATE_NOOP("LibraryWindow", "Slot"),
    };
    for (const char* each : words)
        if (text == each) return LibraryWindow::tr(each);
    // What stands in brackets behind is a type: "Hiperface, many turns (SKM36)".
    if (const std::size_t from = text.rfind(" ("); from != std::string::npos && text.back() == ')') return known(text.substr(0, from)) + q(text.substr(from));
    return q(text);
}
QString category(const std::string& id) {
    QString out = known(id);
    if (!out.isEmpty()) out[0] = out[0].toUpper();
    return out;
}
QString sizeText(qint64 bytes) { return QLocale().formattedDataSize(bytes, 1, QLocale::DataSizeTraditionalFormat); }

QPixmap onSquare(const QPixmap& from, int side) {
    QPixmap out(side, side);
    out.fill(Qt::transparent);
    QPainter painter(&out);
    const QPixmap small = from.scaled(side, side, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    painter.drawPixmap((side - small.width()) / 2, (side - small.height()) / 2, small);
    return out;
}

}  // namespace

QString LibraryWindow::folder() { return QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/packages"); }

QString LibraryWindow::address() {
    // A company may keep one of its own; a folder on this computer does too.
    QString out = qEnvironmentVariable("CTRL3D_LIBRARY");
    if (out.isEmpty()) out = QSettings().value(QStringLiteral("library/address")).toString();
    if (out.isEmpty()) out = QString::fromLatin1(io::kLibraryAddress);
    if (QDir(out).exists()) out = QUrl::fromLocalFile(QDir(out).absolutePath()).toString();
    return out.endsWith(QLatin1Char('/')) ? out : out + QLatin1Char('/');
}

LibraryWindow::LibraryWindow(const QString& folder, QStringList own, const Settings& settings, ctrl3d::core::Sheet sheet, QWidget* parent) : QDialog(parent), m_folder(folder), m_own(std::move(own)), m_network(new QNetworkAccessManager(this)) {
    setWindowTitle(tr("Library to Download"));
    m_network->setRedirectPolicy(QNetworkRequest::NoLessSafeRedirectPolicy);
    m_network->setTransferTimeout(30000);
    auto* layout = new QVBoxLayout(this);
    auto* top = new QHBoxLayout;
    m_words = new QLineEdit(this);
    m_words->setPlaceholderText(tr("Search: a name, a maker, a value"));
    m_words->setClearButtonEnabled(true);
    m_category = new QComboBox(this);
    m_maker = new QComboBox(this);
    m_state = new QComboBox(this);
    m_state->addItems({tr("Everything"), tr("On this computer"), tr("With a newer version"), tr("With original 3D models")});
    top->addWidget(m_words, 1);
    for (QComboBox* each : {m_category, m_maker, m_state}) {
        each->setSizeAdjustPolicy(QComboBox::AdjustToContents);
        top->addWidget(each);
        connect(each, &QComboBox::currentIndexChanged, this, &LibraryWindow::fill);
    }
    // The first that fits is read and drawn: once the word is written, not at each of its letters.
    auto* written = new QTimer(this);
    written->setSingleShot(true);
    written->setInterval(200);
    connect(m_words, &QLineEdit::textChanged, written, qOverload<>(&QTimer::start));
    connect(written, &QTimer::timeout, this, [this] {
        fill();
        pickProduct();
    });
    layout->addLayout(top);

    auto* split = new QSplitter(this);
    m_list = new QListWidget(split);
    m_list->setIconSize(QSize(64, 64));
    m_list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    m_list->setUniformItemSizes(true);
    connect(m_list, &QListWidget::itemSelectionChanged, this, &LibraryWindow::showDetails);
    connect(m_list, &QListWidget::currentItemChanged, this, &LibraryWindow::showDetails);
    connect(m_list->verticalScrollBar(), &QScrollBar::valueChanged, this, &LibraryWindow::picturesInSight);
    // The product in the middle: which one of the package, its model and its drawing.
    auto* middle = new QWidget(split);
    auto* middleLayout = new QVBoxLayout(middle);
    middleLayout->setContentsMargins(8, 0, 0, 0);
    m_product = new QComboBox(middle);
    m_product->setMaxVisibleItems(24);
    connect(m_product, &QComboBox::currentIndexChanged, this, [this] { showDetails(); });
    // What is chosen on one narrows the others and the list of the products under them.
    m_choice = new QWidget(middle);
    auto* choiceLayout = new QVBoxLayout(m_choice);
    choiceLayout->setContentsMargins(0, 0, 0, 0);
    m_grid = new QGridLayout;
    m_grid->setHorizontalSpacing(8);
    m_grid->setVerticalSpacing(1);
    for (int c = 0; c < kChoicesInRow; ++c) m_grid->setColumnStretch(c, 1);
    auto* fits = new QHBoxLayout;
    m_fits = new QLabel(m_choice);
    m_any = new QPushButton(tr("Start Again"), m_choice);
    m_any->setAutoDefault(false);
    m_any->setToolTip(tr("Takes back what was chosen and shows all products of the package"));
    connect(m_any, &QPushButton::clicked, this, [this] {
        std::fill(m_picked.begin(), m_picked.end(), -1);
        choose();
    });
    fits->addWidget(m_fits, 1);
    fits->addWidget(m_any);
    choiceLayout->addLayout(m_grid);
    choiceLayout->addLayout(fits);
    m_length = new QDoubleSpinBox(middle);
    m_length->setRange(10.0, 6000.0);
    m_length->setDecimals(1);
    m_length->setValue(200.0);
    m_length->setKeyboardTracking(false);
    m_length->setPrefix(tr("Length") + QStringLiteral(": "));
    m_length->setSuffix(QStringLiteral(" mm"));
    m_length->hide();
    connect(m_length, &QDoubleSpinBox::valueChanged, this, [this] { showDetails(); });
    m_view = new ProductView(settings, std::move(sheet), middle);
    middleLayout->addWidget(m_choice);
    middleLayout->addWidget(m_product);
    middleLayout->addWidget(m_length);
    middleLayout->addWidget(m_view, 1);
    auto* side = new QWidget(split);
    auto* sideLayout = new QVBoxLayout(side);
    sideLayout->setContentsMargins(8, 0, 0, 0);
    m_details = new QTextBrowser(side);
    m_details->setOpenLinks(false);
    connect(m_details, &QTextBrowser::anchorClicked, this, [](const QUrl& link) {
        if (link.scheme() == QLatin1String("https")) QDesktopServices::openUrl(link);
    });
    m_details->setFrameShape(QFrame::NoFrame);
    sideLayout->addWidget(m_details, 1);
    auto* actions = new QHBoxLayout;
    m_download = new QPushButton(Icons::get("cloud-download"), tr("Download"), side);
    m_place = new QPushButton(tr("Place in the Assembly"), side);
    m_remove = new QPushButton(tr("Remove"), side);
    m_remove->setToolTip(tr("Takes it off this computer. Assemblies that use it keep what they have."));
    connect(m_download, &QPushButton::clicked, this, [this] {
        std::vector<const io::Package*> all;
        for (const QListWidgetItem* item : m_list->selectedItems())
            for (const io::Package& p : m_index.packages)
                if (q(p.id) == item->data(Qt::UserRole).toString() && !p.files.empty() && (io::stateOf(p, m_installed) != io::PackageState::Installed || (m_models->isChecked() && modelsLeft(p) > 0))) all.push_back(&p);
        download(all);
    });
    connect(m_place, &QPushButton::clicked, this, [this] {
        const io::Package* p = selected();
        if (p != nullptr && p->kind == "robot") emit place(q(p->id));
        else if (!m_view->file().isEmpty()) emit placePart(m_view->file());
    });
    m_open = new QPushButton(tr("Open the Model"), side);
    m_open->setToolTip(tr("Opens the model of the product by itself, to look at it, change it or save it"));
    connect(m_open, &QPushButton::clicked, this, [this] {
        if (!m_view->file().isEmpty()) emit open(m_view->file());
    });
    connect(m_remove, &QPushButton::clicked, this, &LibraryWindow::removeSelected);
    for (QPushButton* each : {m_download, m_remove}) actions->addWidget(each), each->setAutoDefault(false);
    auto* uses = new QHBoxLayout;
    m_save = new QPushButton(tr("Save As…"), side);
    m_save->setToolTip(tr("The model as STEP, or its drawing as PDF, DXF, DWG or SVG"));
    connect(m_save, &QPushButton::clicked, this, &LibraryWindow::saveAs);
    for (QPushButton* each : {m_place, m_open, m_save}) each->setAutoDefault(false);
    for (QPushButton* each : {m_open, m_save}) uses->addWidget(each);
    sideLayout->addWidget(m_place);
    sideLayout->addLayout(uses);
    m_models = new QCheckBox(side);
    m_models->setToolTip(tr("Without it each model comes when you look at it. With it all of them are on this computer, also without a network."));
    connect(m_models, &QCheckBox::toggled, this, [this] { showDetails(); });
    sideLayout->addWidget(m_models);
    sideLayout->addLayout(actions);
    split->addWidget(m_list);
    split->addWidget(middle);
    split->addWidget(side);
    split->setStretchFactor(0, 2);
    split->setStretchFactor(1, 4);
    split->setStretchFactor(2, 2);
    split->setSizes({300, 600, 330});
    layout->addWidget(split, 1);

    auto* bottom = new QHBoxLayout;
    m_status = new QLabel(this);
    m_status->setWordWrap(true);
    m_bar = new QProgressBar(this);
    m_bar->setMaximumWidth(220);
    m_cancel = new QPushButton(tr("Stop"), this);
    m_all = new QPushButton(tr("Update All"), this);
    m_again = new QPushButton(tr("Look for News"), this);
    m_again->setToolTip(tr("Reads the list of the library from the network again"));
    auto* close = new QPushButton(tr("Close"), this);
    connect(m_cancel, &QPushButton::clicked, this, [this] { stop(tr("Stopped.")); });
    connect(m_again, &QPushButton::clicked, this, &LibraryWindow::refresh);
    connect(m_all, &QPushButton::clicked, this, [this] {
        std::vector<const io::Package*> all;
        for (const io::Package& p : m_index.packages)
            if (io::stateOf(p, m_installed) == io::PackageState::Newer) all.push_back(&p);
        download(all);
    });
    connect(close, &QPushButton::clicked, this, &QDialog::accept);
    bottom->addWidget(m_status, 1);
    bottom->addWidget(m_bar);
    for (QPushButton* each : {m_cancel, m_all, m_again, close}) bottom->addWidget(each), each->setAutoDefault(false);
    layout->addLayout(bottom);
    m_bar->hide();
    m_cancel->hide();
    resize(1240, 740);

    m_installed = io::installedPackages(m_folder.toStdString());
    QFile kept(m_folder + QStringLiteral("/index.json"));
    if (kept.open(QIODevice::ReadOnly)) readIndex(kept.readAll());
    if (m_index.packages.empty()) m_index.packages = m_installed, addOwn(), fill();
    QTimer::singleShot(0, this, &LibraryWindow::refresh);
}

LibraryWindow::~LibraryWindow() {
    m_waiting.clear();
    m_job.reset();       // before the network goes: what is half there is taken away
}

QNetworkReply* LibraryWindow::get(const QString& path, qint64 most) {
    QNetworkRequest request(QUrl(address() + QString::fromLatin1(QUrl::toPercentEncoding(path, "/"))));
    request.setHeader(QNetworkRequest::UserAgentHeader, QStringLiteral("ctrl3CAD"));
    QNetworkReply* reply = m_network->get(request);
    // More than was said is not what was asked for.
    connect(reply, &QNetworkReply::downloadProgress, reply, [reply, most](qint64 now, qint64) {
        if (now > most) reply->abort();
    });
    return reply;
}

QNetworkReply* LibraryWindow::get(const io::Package& p, const io::PackageFile& file) {
    if (file.from.empty()) return get(QStringLiteral("packages/") + q(p.folder()) + QLatin1Char('/') + q(file.path), file.size);
    if (!file.from.starts_with("https://")) return get(q(file.from), file.size);
    QNetworkRequest request{QUrl(q(file.from))};
    request.setHeader(QNetworkRequest::UserAgentHeader, QStringLiteral("ctrl3CAD"));
    QNetworkReply* reply = m_network->get(request);
    connect(reply, &QNetworkReply::downloadProgress, reply, [reply, most = file.size](qint64 now, qint64) {
        if (now > most) reply->abort();
    });
    return reply;
}

qint64 LibraryWindow::modelsLeft(const io::Package& p) const {
    qint64 out = 0;
    const QString here = m_folder + QLatin1Char('/') + q(p.folder()) + QLatin1Char('/');
    for (const io::PackageFile& f : p.files)
        if (f.later && QFileInfo(here + q(f.path)).size() != f.size) out += f.size;
    return out;
}

void LibraryWindow::refresh() {
    m_again->setEnabled(false);
    m_status->setText(tr("Reading the list…"));
    QNetworkReply* reply = get(QStringLiteral("index.json"), kMostIndex);
    connect(reply, &QNetworkReply::finished, this, [this, reply] {
        reply->deleteLater();
        m_again->setEnabled(true);
        const bool had = !m_index.updated.empty();
        QString why = reply->errorString();
        const QByteArray text = reply->error() == QNetworkReply::NoError ? reply->readAll() : QByteArray();
        if (!text.isEmpty() && readIndex(text, &why)) {
            QDir().mkpath(m_folder);
            QSaveFile keep(m_folder + QStringLiteral("/index.json"));
            if (keep.open(QIODevice::WriteOnly)) keep.write(text), keep.commit();
            return;
        }
        m_status->setText(had ? tr("The library cannot be reached (%1). The list is the one of %2.").arg(why, QLocale().toString(QDate::fromString(q(m_index.updated), Qt::ISODate), QLocale::ShortFormat))
                              : tr("The library cannot be reached (%1). What is on this computer is there.").arg(why));
    });
}

bool LibraryWindow::readIndex(const QByteArray& text, QString* why) {
    std::string error;
    auto index = io::readPackageIndex(text.toStdString(), &error);
    if (!index) {
        if (why != nullptr) *why = error == "the library is made for a newer version of the program" ? tr("the library is made for a newer version of the program") : tr("it is no library");
        return false;
    }
    m_index = std::move(*index);
    // What is here and no longer there is shown all the same.
    for (const io::Package& each : m_installed)
        if (std::none_of(m_index.packages.begin(), m_index.packages.end(), [&](const io::Package& p) { return p.id == each.id; })) m_index.packages.push_back(each);
    addOwn();
    const auto choices = [](QComboBox* box, const QString& all, const std::vector<std::pair<QString, QString>>& items) {
        const QString was = box->currentData().toString();
        const QSignalBlocker quiet(box);
        box->clear();
        box->addItem(all, QString());
        for (const auto& [text1, data] : items) box->addItem(text1, data);
        box->setCurrentIndex(std::max(0, box->findData(was)));
    };
    std::vector<std::pair<QString, QString>> categories, makers;
    for (const io::Package& p : m_index.packages) {
        const std::pair<QString, QString> one{category(p.category), q(p.category)}, by{q(p.maker), q(p.maker)};
        if (std::find(categories.begin(), categories.end(), one) == categories.end()) categories.push_back(one);
        if (!p.maker.empty() && std::find(makers.begin(), makers.end(), by) == makers.end()) makers.push_back(by);
    }
    std::sort(categories.begin(), categories.end());
    std::sort(makers.begin(), makers.end());
    choices(m_category, tr("All categories"), categories);
    choices(m_maker, tr("All makers"), makers);
    fill();
    return true;
}

void LibraryWindow::fill() {
    const QString was = m_list->currentItem() != nullptr ? m_list->currentItem()->data(Qt::UserRole).toString() : QString();
    {
        const QSignalBlocker quiet(m_list);
        m_list->clear();
        for (const io::Package* p : io::findPackages(m_index.packages, m_words->text().toStdString(), m_category->currentData().toString().toStdString(), m_maker->currentData().toString().toStdString())) {
            const io::PackageState state = io::stateOf(*p, m_installed);
            const bool own = m_own.contains(q(p->id));
            if ((m_state->currentIndex() == 1 && state == io::PackageState::Available && !own) || (m_state->currentIndex() == 2 && state != io::PackageState::Newer)) continue;
            if (m_state->currentIndex() == 3 && std::none_of(p->facts.begin(), p->facts.end(), [](const io::PackageFact& f) { return f.name == "Original 3D models" && f.value.value_or(0.0) > 0.0; })) continue;
            const QString there = state == io::PackageState::Newer ? tr("newer version") : state == io::PackageState::Installed ? tr("on this computer") : own ? tr("part of the program") : sizeText(p->size());
            auto* item = new QListWidgetItem(QStringLiteral("%1 %2\n%3 · %4").arg(q(p->maker), q(p->name), category(p->category), there), m_list);
            item->setData(Qt::UserRole, q(p->id));
            item->setSizeHint(QSize(0, 72));
            const auto kept = m_pictures.constFind(q(p->id));
            item->setIcon(kept != m_pictures.constEnd() ? QIcon(onSquare(*kept, 64)) : Icons::get(p->kind == "robot" ? "robot-arm" : p->kind == "drives" ? "drive-sizing" : p->kind == "profiles" ? "profile-frame" : "cube"));
            if (q(p->id) == was) m_list->setCurrentItem(item);
        }
        if (m_list->currentItem() == nullptr && m_list->count() > 0) m_list->setCurrentRow(0);
    }
    const auto newer = std::count_if(m_index.packages.begin(), m_index.packages.end(), [&](const io::Package& p) { return io::stateOf(p, m_installed) == io::PackageState::Newer; });
    m_all->setVisible(newer > 0);
    if (m_job == nullptr && !m_index.updated.empty())
        m_status->setText(tr("%1 of %2 shown, list of %3").arg(m_list->count()).arg(m_index.packages.size()).arg(QLocale().toString(QDate::fromString(q(m_index.updated), Qt::ISODate), QLocale::ShortFormat)) +
                          (newer > 0 ? QStringLiteral(" · ") + tr("with a newer version: %1").arg(newer) : QString()));
    showDetails();
    QTimer::singleShot(0, this, &LibraryWindow::picturesInSight);
}

const io::Package* LibraryWindow::selected() const {
    const QListWidgetItem* item = m_list->currentItem();
    if (item == nullptr) return nullptr;
    for (const io::Package& p : m_index.packages)
        if (q(p.id) == item->data(Qt::UserRole).toString()) return &p;
    return nullptr;
}

void LibraryWindow::showDetails() {
    const io::Package* p = selected();
    int wanted = 0, there = 0;
    qint64 bytes = 0, models = 0;
    for (const QListWidgetItem* item : m_list->selectedItems())
        for (const io::Package& each : m_index.packages)
            if (q(each.id) == item->data(Qt::UserRole).toString()) {
                const io::PackageState state = io::stateOf(each, m_installed);
                const qint64 left = modelsLeft(each);
                models += left;
                if ((state != io::PackageState::Installed && !each.files.empty()) || (left > 0 && m_models->isChecked())) ++wanted, bytes += (state != io::PackageState::Installed ? each.size() : 0) + (m_models->isChecked() ? left : 0);
                if (state != io::PackageState::Available) ++there;
            }
    const bool newer = p != nullptr && io::stateOf(*p, m_installed) == io::PackageState::Newer;
    m_models->setVisible(models > 0);
    m_models->setText(tr("With all 3D models (%1)").arg(sizeText(models)));
    m_download->setText(wanted > 1 ? tr("Download %1 (%2)").arg(wanted).arg(sizeText(bytes)) : newer ? tr("Update") : tr("Download"));
    m_download->setEnabled(wanted > 0 && m_job == nullptr);
    m_remove->setEnabled(there > 0 && m_job == nullptr);
    showProduct();
    // While its maker's model is on its way there is nothing to take yet.
    const bool ready = !m_view->file().isEmpty() && !m_awaited;
    m_place->setEnabled(ready);
    m_open->setEnabled(ready);
    m_save->setEnabled(ready);
    if (p == nullptr) {
        m_details->setHtml(QStringLiteral("<p>%1</p>").arg(m_index.packages.empty() ? tr("Nothing has been downloaded yet.") : tr("Nothing fits the search.")));
        return;
    }
    const auto safe = [](const std::string& text) { return q(text).toHtmlEscaped(); };
    QString html = QStringLiteral("<h3>%1 %2</h3><p>%3</p><table cellspacing='0' cellpadding='3'>").arg(safe(p->maker), safe(p->name), safe(p->summary));
    const auto row = [&](const QString& name, const QString& value) { html += QStringLiteral("<tr><td style='color:gray'>%1</td><td>%2</td></tr>").arg(name.toHtmlEscaped(), value); };
    const QString product = m_product->isVisibleTo(this) ? m_product->currentText() : QString();
    if (!product.isEmpty()) html = QStringLiteral("<h3>%1 %2</h3><table cellspacing='0' cellpadding='3'>").arg(safe(p->maker), product.toHtmlEscaped());
    const auto value = [&](const QString& name, double number, const char* unit) {
        if (number > 0.0) row(name, QLocale().toString(number, 'g', 5) + QLatin1Char(' ') + (qstrcmp(unit, "rpm") == 0 ? tr("rpm") : QString::fromUtf8(unit)));
    };
    const auto one = std::find_if(m_products.begin(), m_products.end(), [&](const auto& each) { return !product.isEmpty() && q(each.name) == product; });
    if (one != m_products.end() && one->motor > 0) {
        const auto& m = m_drives.motors[one->motor - 1];
        value(tr("Rated power"), m.power, "kW");
        value(tr("Rated torque"), m.rated, "N·m"), value(tr("Standstill torque"), m.stall, "N·m"), value(tr("Peak torque"), m.peak, "N·m");
        if (m.ratio > 0.0) row(tr("Ratio"), QLocale().toString(m.ratio, 'g', 5) + QStringLiteral(" : 1"));
        value(m.geared ? tr("Output speed") : tr("Rated speed"), m.speed, "rpm"), value(tr("Highest speed"), m.fastest, "rpm"), value(tr("Inertia"), m.inertia * 1e4, "kg·cm²");
        value(tr("Mass"), m.mass, "kg"), value(tr("Brake torque"), m.brake, "N·m"), value(tr("Rated current"), m.ratedCurrent, "A"), value(tr("Standstill current"), m.current, "A");
    }
    if (one != m_products.end() && (one->motor > 0 || one->gearbox > 0) && one->shape.known())
        row(tr("3D model"), !one->shape.original() ? tr("generated by the dimensions") : m_awaited ? tr("original, of the maker: on its way") : m_shown.endsWith(QLatin1String("/generated")) ? tr("generated by the dimensions; the maker's could not be fetched") : tr("original, of the maker"));
    if (one != m_products.end())
        for (const auto& [name, chosen] : one->motor > 0 ? m_drives.motors[one->motor - 1].options : m_drives.gearboxes[one->gearbox - 1].options) row(known(name), known(chosen).toHtmlEscaped());
    if (one != m_products.end() && one->gearbox > 0) {
        const auto& g = m_drives.gearboxes[one->gearbox - 1];
        row(tr("Ratio"), QLocale().toString(g.ratio, 'g', 5) + QStringLiteral(" : 1"));
        value(tr("Torque"), g.torque, "N·m"), value(tr("Peak torque"), g.peak, "N·m"), value(tr("Efficiency"), g.efficiency * 100.0, "%");
        value(tr("Input speed"), g.speed, "rpm"), value(tr("Highest speed"), g.fastest, "rpm"), value(tr("Inertia"), g.inertia * 1e4, "kg·cm²"), value(tr("Mass"), g.mass, "kg");
    }
    if (const auto profile = std::find_if(m_profiles.begin(), m_profiles.end(), [&](const auto& each) { return !product.isEmpty() && q(each.name) == product; }); profile != m_profiles.end()) {
        const ctrl3d::core::SlottedValues v = ctrl3d::core::valuesOf(*profile);
        if (!profile->number.empty()) row(tr("Part number"), safe(profile->number));
        if (!profile->line.empty()) row(tr("Product line"), safe(profile->line));
        row(tr("Slot"), QLocale().toString(profile->slot) + QStringLiteral(" mm · ") + safe(profile->screw));
        value(QStringLiteral("A"), v.area / 100.0, "cm²"), value(QStringLiteral("Ix"), v.ix / 1e4, "cm⁴"), value(QStringLiteral("Iy"), v.iy / 1e4, "cm⁴"), value(QStringLiteral("It"), v.it / 1e4, "cm⁴");
        value(tr("Mass"), v.mass, "kg/m");
        row(tr("Material"), safe(profile->material));
    }
    if (product.isEmpty()) for (const io::PackageFact& f : p->facts)
        row(known(f.name), (f.value ? QLocale().toString(*f.value, 'g', 6) : q(f.text)).toHtmlEscaped() + (f.unit.empty() ? QString() : QStringLiteral(" ") + (f.unit == "rpm" ? tr("rpm") : safe(f.unit))));
    QString version = safe(p->version);
    for (const io::Package& each : m_installed)
        if (each.id == p->id && each.version != p->version) version += QStringLiteral(" (") + tr("here: %1").arg(q(each.version)).toHtmlEscaped() + QLatin1Char(')');
    row(tr("Version"), version);
    if (!p->files.empty()) row(tr("File size"), sizeText(p->size()) + (p->sizeLater() > 0 ? QStringLiteral(" + ") + tr("3D models %1").arg(sizeText(p->sizeLater())) : QString()));
    row(tr("Licence"), safe(p->licence));
    const QString source = q(p->source);
    row(tr("Source"), source.startsWith(QLatin1String("https://")) ? QStringLiteral("<a href='%1'>%2</a>").arg(source.section(QLatin1Char(' '), 0, 0).toHtmlEscaped(), source.toHtmlEscaped()) : source.toHtmlEscaped());
    html += QStringLiteral("</table>");
    if (!p->note.empty()) html += QStringLiteral("<p style='color:gray'>%1</p>").arg(safe(p->note));
    m_details->setHtml(html);
}

QString LibraryWindow::robotFolder(const io::Package& p) const {
    const QString here = m_folder + QLatin1Char('/') + q(p.folder());
    if (QFile::exists(here + QStringLiteral("/robot.json"))) return here;
    // The program's own, as a folder: its models are read from files.
    const QDir own(QStringLiteral(":/robots/") + q(p.id));
    if (!own.exists()) return {};
    const QString copy = QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + QStringLiteral("/robots/") + q(p.id);
    QDir().mkpath(copy);
    for (const QFileInfo& each : own.entryInfoList(QDir::Files)) {
        const QString to = copy + QLatin1Char('/') + each.fileName();
        if (QFileInfo(to).size() == each.size()) continue;
        QFile::remove(to);
        QFile::copy(each.filePath(), to);
        QFile::setPermissions(to, QFile::ReadOwner | QFile::WriteOwner);
    }
    return copy;
}

// The motors and gearboxes, or the profiles, of a package: from this computer, else looked into on the network.
void LibraryWindow::products(const io::Package& p) {
    const std::string name = p.kind + ".json";
    const QString id = q(p.id) + QLatin1Char(' ') + q(p.version);
    if (m_drivesOf == id) return;
    QByteArray text = m_read.value(id);
    QString of = id;
    const io::PackageState state = io::stateOf(p, m_installed);
    if (text.isEmpty() && state != io::PackageState::Available) {
        QFile file(m_folder + QLatin1Char('/') + q(p.folder()) + QLatin1Char('/') + q(name));
        if (file.open(QIODevice::ReadOnly)) text = file.readAll();
        if (state == io::PackageState::Newer) of += QStringLiteral(" before");
    }
    // What is not here, or is newer there, is looked into on the network.
    if (text.isEmpty() || of != id) {
        const auto file = std::find_if(p.files.begin(), p.files.end(), [&](const io::PackageFile& f) { return f.path == name; });
        if (file != p.files.end() && file->size <= kMostPicture && !m_asked.contains(id)) {
            m_asked.insert(id);
            QNetworkReply* reply = get(QStringLiteral("packages/") + q(p.folder()) + QLatin1Char('/') + q(name), file->size);
            connect(reply, &QNetworkReply::finished, this, [this, reply, id, sum = file->sha256] {
                reply->deleteLater();
                const QByteArray bytes = reply->error() == QNetworkReply::NoError ? reply->readAll() : QByteArray();
                if (bytes.isEmpty() || io::sha256(bytes.toStdString()) != sum) return;
                m_read.insert(id, bytes);
                showDetails();
            });
        }
    }
    if (m_drivesOf == of) return;
    m_drives = {};
    m_drivesOf.clear();
    m_profiles.clear();
    if (p.kind == "profiles") {
        if (auto read = text.isEmpty() ? std::nullopt : io::readProfiles(text.toStdString())) m_profiles = std::move(*read), m_drivesOf = of;
    } else if (auto read = text.isEmpty() ? std::nullopt : io::readDrives(text.toStdString())) m_drives = std::move(*read), m_drivesOf = of;
    m_products = ctrl3d::core::driveProducts(m_drives);
    m_axes = ctrl3d::core::productAxes(m_drives, m_products);
    m_picked.assign(m_axes.size(), -1);
    axes();
}

// A box for every axis, made anew for every package.
void LibraryWindow::axes() {
    while (QLayoutItem* item = m_grid->takeAt(0)) {
        if (item->widget() != nullptr) item->widget()->deleteLater();
        delete item;
    }
    m_choices.clear();
    for (std::size_t a = 0; a < m_axes.size(); ++a) {
        const int row = static_cast<int>(a) / kChoicesInRow * 2, column = static_cast<int>(a) % kChoicesInRow;
        auto* name = new QLabel(known(m_axes[a].name) + (m_axes[a].unit.empty() ? QString() : QStringLiteral(" [%1]").arg(m_axes[a].unit == "rpm" ? tr("rpm") : q(m_axes[a].unit))), m_choice);
        auto* box = new QComboBox(m_choice);
        box->setMaxVisibleItems(24);
        box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        box->setMinimumContentsLength(6);
        name->setBuddy(box);
        m_grid->addWidget(name, row, column);
        m_grid->addWidget(box, row + 1, column);
        connect(box, &QComboBox::currentIndexChanged, this, [this, a, box] {
            m_picked[a] = box->currentData().toInt();
            choose();
        });
        m_choices.push_back(box);
    }
}

void LibraryWindow::choose() {
    for (std::size_t a = 0; a < m_choices.size(); ++a) {
        QComboBox* box = m_choices[a];
        const QSignalBlocker quiet(box);
        box->clear();
        box->addItem(tr("any"), -1);
        for (const int v : ctrl3d::core::valuesLeft(m_axes, m_picked, m_products.size(), static_cast<int>(a)))
            box->addItem(m_axes[a].numbers.empty() ? known(m_axes[a].words[static_cast<std::size_t>(v)]) : QLocale().toString(m_axes[a].numbers[static_cast<std::size_t>(v)], 'g', 6), v);
        box->setCurrentIndex(std::max(0, box->findData(m_picked[a])));
    }
    {
        const QSignalBlocker quiet(m_product);
        const QString before = m_product->currentText();
        int first = 0;                                  // one with its maker's own model, if there is one
        m_product->clear();
        for (const std::size_t i : ctrl3d::core::productsThat(m_axes, m_picked, m_products.size())) {
            if (first == 0 && m_products[i].shape.original()) first = m_product->count() + 1;
            m_product->addItem(q(m_products[i].name));
        }
        for (const auto& each : m_profiles) m_product->addItem(q(each.name));
        const int again = before.isEmpty() ? -1 : m_product->findText(before);
        m_product->setCurrentIndex(again >= 0 ? again : std::max(0, first - 1));
        m_fits->setText(tr("%1 of %2 fit").arg(m_product->count()).arg(m_products.size()));
        m_any->setEnabled(std::any_of(m_picked.begin(), m_picked.end(), [](int v) { return v >= 0; }));
    }
    if (m_product->property("of").toString() == m_drivesOf) showDetails();
}

ctrl3d::core::DriveShape LibraryWindow::placed(const io::Package& p, ctrl3d::core::DriveShape shape, bool* coming) {
    *coming = false;
    if (shape.model.empty()) return shape;
    const std::string path = std::exchange(shape.model, std::string());
    const QString here = m_folder + QLatin1Char('/') + q(p.folder()) + QLatin1Char('/') + q(path);
    const auto file = std::find_if(p.files.begin(), p.files.end(), [&](const io::PackageFile& f) { return f.path == path; });
    const QString kept = file == p.files.end() ? QString() : QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + QStringLiteral("/library/") + q(file->sha256) + QLatin1Char('.') + QFileInfo(here).suffix();
    for (const QString& each : {here, kept})
        if (!each.isEmpty() && QFile::exists(each)) return shape.model = each.toStdString(), shape;
    if (kept.isEmpty() || file->size > kMostModel || m_failed.contains(kept)) return shape;
    *coming = true;
    if (m_coming.contains(kept)) return shape;
    m_coming.insert(kept);
    const bool installed = io::stateOf(p, m_installed) == io::PackageState::Installed;
    QNetworkReply* reply = get(p, *file);
    connect(reply, &QNetworkReply::finished, this, [this, reply, kept, here, installed, sum = file->sha256] {
        reply->deleteLater();
        m_coming.remove(kept);
        const QByteArray bytes = reply->error() == QNetworkReply::NoError ? reply->readAll() : QByteArray();
        // With its package on this computer it stays there: Drive Sizing takes it from it.
        const QString to = installed ? here : kept;
        QDir().mkpath(QFileInfo(to).absolutePath());
        QSaveFile keep(to);
        if (bytes.isEmpty() || io::sha256(bytes.toStdString()) != sum || !keep.open(QIODevice::WriteOnly) || keep.write(bytes) != bytes.size() || !keep.commit()) m_failed.insert(kept);
        showDetails();
    });
    return shape;
}

void LibraryWindow::saveAs() {
    const QString name = QFileInfo(m_view->file()).completeBaseName();
    QString kind;
    QString path = QFileDialog::getSaveFileName(this, tr("Save As"), QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath(name + QStringLiteral(".step")),
                                                tr("3D model") + QStringLiteral(" STEP (*.step *.stp);;") + tr("Drawing") + QStringLiteral(" PDF (*.pdf);;") + tr("Drawing") + QStringLiteral(" DXF (*.dxf);;") + tr("Drawing") + QStringLiteral(" DWG (*.dwg);;") + tr("Drawing") + QStringLiteral(" SVG (*.svg)"), &kind);
    if (path.isEmpty()) return;
    // The kind that was chosen says the ending.
    const QString ending = kind.section(QStringLiteral("(*."), 1).section(QLatin1Char(' '), 0, 0).section(QLatin1Char(')'), 0, 0);
    static const QStringList all{QStringLiteral("step"), QStringLiteral("stp"), QStringLiteral("pdf"), QStringLiteral("dxf"), QStringLiteral("dwg"), QStringLiteral("svg")};
    if (const QString has = QFileInfo(path).suffix().toLower(); !all.contains(has)) path += QLatin1Char('.') + ending;
    else if (has != ending && !(ending == QLatin1String("step") && has == QLatin1String("stp"))) path.chop(has.size()), path += ending;
    QString error;
    setCursor(Qt::WaitCursor);
    const bool done = m_view->saveAs(path, &error);
    unsetCursor();
    if (done) m_status->setText(tr("Saved: %1").arg(QDir::toNativeSeparators(path)));
    else QMessageBox::warning(this, tr("Save As"), tr("%1 could not be written.").arg(QDir::toNativeSeparators(path)) + (error.isEmpty() ? QString() : QLatin1Char('\n') + error));
}

// What was looked for, if it is one of the products of the package: the one with most of the words.
void LibraryWindow::pickProduct() {
    const QStringList words = m_words->text().split(QLatin1Char(' '), Qt::SkipEmptyParts);
    const auto fits = [&](const QString& name) { return std::count_if(words.begin(), words.end(), [&](const QString& word) { return name.contains(word, Qt::CaseInsensitive); }); };
    int best = m_product->currentIndex();
    for (int i = 0; i < m_product->count(); ++i)
        if (fits(m_product->itemText(i)) > fits(m_product->itemText(best))) best = i;
    if (best >= 0) m_product->setCurrentIndex(best);
}

// The robots that come with the program and are not in the library are products too.
void LibraryWindow::addOwn() {
    for (const QString& id : m_own) {
        if (std::any_of(m_index.packages.begin(), m_index.packages.end(), [&](const io::Package& p) { return q(p.id) == id; })) continue;
        QFile file(QStringLiteral(":/robots/%1/robot.json").arg(id));
        if (!file.open(QIODevice::ReadOnly)) continue;
        const QJsonObject words = QJsonDocument::fromJson(file.readAll()).object();
        const auto text = [&](const char* key) { return words.value(QLatin1String(key)).toString().toStdString(); };
        io::Package p;
        p.id = id.toStdString(), p.category = "robots", p.kind = "robot", p.name = text("name"), p.maker = text("maker"), p.licence = text("licence"), p.source = text("source"), p.note = text("notice");
        p.version = "1.0.0", p.preview = "preview.png";
        p.facts = {{"Payload", "kg", "", words.value(QLatin1String("payload")).toDouble()}, {"Reach", "mm", "", words.value(QLatin1String("reach")).toDouble()}};
        m_index.packages.push_back(std::move(p));
    }
    std::stable_sort(m_index.packages.begin(), m_index.packages.end(), [](const io::Package& a, const io::Package& b) { return std::tie(a.category, a.maker) < std::tie(b.category, b.maker); });
}

void LibraryWindow::showProduct() {
    const io::Package* p = selected();
    if (p == nullptr) {
        m_product->hide(), m_length->hide(), m_choice->hide();
        m_view->showPicture({}, {});
        m_shown.clear();
        return;
    }
    const auto still = [&](const QString& words) {
        m_shown.clear();
        const auto kept = m_pictures.constFind(q(p->id));
        m_view->showPicture(kept == m_pictures.constEnd() ? QPixmap() : *kept, words);
    };
    m_length->setVisible(p->kind == "profiles");
    m_awaited = false;
    if (p->kind == "drives" || p->kind == "profiles") {
        products(*p);
        if (m_product->property("of").toString() != m_drivesOf) {
            const QSignalBlocker quiet(m_product);
            choose();                                       // not shown yet: whose they are is said after it
            m_product->setProperty("of", m_drivesOf);
            pickProduct();
        }
        m_product->setVisible(m_product->count() > 0);
        m_choice->setVisible(!m_axes.empty());
        const QString name = m_product->currentText();
        QString key = m_drivesOf + QLatin1Char('/') + name + (m_profiles.empty() ? QString() : QLatin1Char('/') + QString::number(m_length->value()));
        for (const auto& each : m_products) {
            if (q(each.name) != name) continue;
            // Until its maker's model comes the one by the dimensions is shown.
            const ctrl3d::core::DriveShape shape = placed(*p, each.shape, &m_awaited);
            if (!shape.original() && each.shape.original()) key += QStringLiteral("/generated");
            if (key == m_shown && !m_view->file().isEmpty()) return;
            if (m_view->showDrive(shape, q(each.maker), name, each.mass)) return void(m_shown = key);
        }
        if (key == m_shown && !m_view->file().isEmpty()) return;
        for (const auto& each : m_profiles)
            if (q(each.name) == name && m_view->showProfile(each, m_length->value())) return void(m_shown = key);
        return still(tr("The library does not say how big it is."));
    }
    m_product->hide(), m_choice->hide();
    if (p->kind == "robot") {
        const QString folder = robotFolder(*p);
        if (!folder.isEmpty() && folder == m_shown) return;
        if (!folder.isEmpty() && m_view->showRobot(folder)) return void(m_shown = folder);
    }
    still(tr("Download it to turn its model and to see its drawing."));
}

void LibraryWindow::picturesInSight() {
    const QRect sight = m_list->viewport()->rect();
    for (int i = 0; i < m_list->count(); ++i) {
        QListWidgetItem* item = m_list->item(i);
        if (!m_list->visualItemRect(item).intersects(sight)) continue;
        for (const io::Package& p : m_index.packages)
            if (q(p.id) == item->data(Qt::UserRole).toString()) picture(p, item);
    }
}

void LibraryWindow::picture(const io::Package& p, QListWidgetItem*) {
    const QString id = q(p.id);
    if (m_asked.contains(id) || p.preview.empty()) return;
    m_asked.insert(id);
    const auto show = [this](const QString& of, const QPixmap& pixmap) {
        if (pixmap.isNull()) return;
        m_pictures.insert(of, pixmap);
        for (int i = 0; i < m_list->count(); ++i)
            if (m_list->item(i)->data(Qt::UserRole).toString() == of) m_list->item(i)->setIcon(QIcon(onSquare(pixmap, 64)));
        if (const io::Package* now = selected(); now != nullptr && q(now->id) == of && m_view->file().isEmpty()) showProduct();
    };
    // The program's own, the installed one's, the one looked at before; then the network's.
    const auto file = std::find_if(p.files.begin(), p.files.end(), [&](const io::PackageFile& f) { return f.path == p.preview; });
    const QString cached = file == p.files.end() ? QString() : QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + QStringLiteral("/library/") + q(file->sha256) + QStringLiteral(".png");
    for (const QString& from : {QStringLiteral(":/toolbox/robot_%1.png").arg(id), m_folder + QLatin1Char('/') + q(p.folder()) + QLatin1Char('/') + q(p.preview), cached})
        if (!from.isEmpty() && QFile::exists(from)) return show(id, QPixmap(from));
    if (file == p.files.end() || file->size > kMostPicture) return;
    QNetworkReply* reply = get(QStringLiteral("packages/") + q(p.folder()) + QLatin1Char('/') + q(p.preview), file->size);
    connect(reply, &QNetworkReply::finished, this, [reply, show, id, cached, sum = file->sha256] {
        reply->deleteLater();
        if (reply->error() != QNetworkReply::NoError) return;
        const QByteArray bytes = reply->readAll();
        if (io::sha256(bytes.toStdString()) != sum) return;
        QPixmap pixmap;
        if (!pixmap.loadFromData(bytes)) return;
        QDir().mkpath(QFileInfo(cached).absolutePath());
        QSaveFile keep(cached);
        if (keep.open(QIODevice::WriteOnly)) keep.write(bytes), keep.commit();
        show(id, pixmap);
    });
}

void LibraryWindow::download(const std::vector<const io::Package*>& packages) {
    if (m_job != nullptr || packages.empty()) return;
    for (const io::Package* each : packages) m_waiting.push_back(*each);
    m_came = 0;
    next();
}

// The next files of the package on its way, or the next package.
void LibraryWindow::next() {
    if (m_job == nullptr) {
        if (m_waiting.empty()) {
            m_bar->hide(), m_cancel->hide();
            m_installed = io::installedPackages(m_folder.toStdString());
            const int came = m_came;
            fill();
            if (came > 0) {
                m_status->setText(tr("Downloaded: %1").arg(came));
                emit changed();
            }
            return;
        }
        m_job = std::make_unique<Job>();
        m_job->install = std::make_unique<io::PackageInstall>(m_folder.toStdString(), m_waiting.front());
        m_waiting.erase(m_waiting.begin());
        m_job->every = m_models->isChecked() && !m_models->isHidden();
        m_job->left = m_job->install->missing(m_job->every);
        for (const io::PackageFile& each : m_job->left) m_job->total += each.size;
        m_bar->show(), m_cancel->show();
        m_download->setEnabled(false), m_remove->setEnabled(false);
        progress();
    }
    Job& job = *m_job;
    std::erase_if(job.running, [](const QPointer<QNetworkReply>& each) { return each.isNull(); });
    while (!job.left.empty() && static_cast<int>(job.running.size()) < kAtOnce) {
        const io::PackageFile file = job.left.front();
        job.left.erase(job.left.begin());
        QNetworkReply* reply = get(job.install->package(), file);
        job.running.push_back(reply);
        connect(reply, &QNetworkReply::finished, this, [this, reply, file] {
            reply->deleteLater();
            if (m_job == nullptr || std::find(m_job->running.begin(), m_job->running.end(), reply) == m_job->running.end()) return;     // stopped meanwhile
            std::erase(m_job->running, reply);
            std::string error;
            if (reply->error() != QNetworkReply::NoError) return stop(tr("%1 could not be downloaded: %2").arg(q(m_job->install->package().name), reply->errorString()));
            if (!m_job->install->take(file.path, reply->readAll().toStdString(), &error)) return stop(tr("%1 could not be downloaded: %2").arg(q(m_job->install->package().name), tr("a file came damaged or could not be written")));
            m_job->done += file.size;
            progress();
            next();
        });
    }
    if (!job.left.empty() || !job.running.empty()) return;
    std::string error;
    if (!job.install->finish(&error)) return stop(tr("%1 could not be put in its place. Close what uses it and try again.").arg(q(job.install->package().name)));
    ++m_came;
    m_job.reset();
    next();
}

void LibraryWindow::progress() {
    if (m_job == nullptr) return;
    m_bar->setRange(0, 1000);
    m_bar->setValue(m_job->total > 0 ? static_cast<int>(1000 * m_job->done / m_job->total) : 1000);
    m_status->setText(tr("Downloading %1…").arg(q(m_job->install->package().maker + " " + m_job->install->package().name)) + (m_waiting.empty() ? QString() : QStringLiteral(" ") + tr("Then %1 more.").arg(m_waiting.size())));
}

void LibraryWindow::stop(const QString& why) {
    const auto job = std::move(m_job);
    m_waiting.clear();
    if (job)
        for (const auto& each : job->running)
            if (each) each->abort();
    const int came = m_came;
    m_came = 0;
    m_bar->hide(), m_cancel->hide();
    m_installed = io::installedPackages(m_folder.toStdString());
    fill();
    m_status->setText(why);
    if (came > 0) emit changed();
}

void LibraryWindow::removeSelected() {
    std::vector<const io::Package*> all;
    for (const QListWidgetItem* item : m_list->selectedItems())
        for (const io::Package& p : m_index.packages)
            if (q(p.id) == item->data(Qt::UserRole).toString() && io::stateOf(p, m_installed) != io::PackageState::Available) all.push_back(&p);
    if (all.empty()) return;
    const QString what = all.size() == 1 ? q(all.front()->maker + " " + all.front()->name) : tr("%1 packages").arg(all.size());
    if (QMessageBox::question(this, tr("Remove"), tr("Take %1 off this computer? It can be downloaded again.").arg(what)) != QMessageBox::Yes) return;
    for (const io::Package* each : all) {
        std::string error;
        if (!io::removePackage(m_folder.toStdString(), *each, &error)) QMessageBox::warning(this, tr("Remove"), QString::fromStdString(error));
    }
    m_installed = io::installedPackages(m_folder.toStdString());
    fill();
    emit changed();
}
