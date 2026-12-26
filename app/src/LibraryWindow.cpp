#include "LibraryWindow.h"

#include <QComboBox>
#include <QDesktopServices>
#include <QDir>
#include <QFile>
#include <QHBoxLayout>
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

#include "Icons.h"

namespace io = ctrl3d::io;

namespace {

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
    };
    for (const char* each : words)
        if (text == each) return LibraryWindow::tr(each);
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

LibraryWindow::LibraryWindow(const QString& folder, QStringList own, QWidget* parent) : QDialog(parent), m_folder(folder), m_own(std::move(own)), m_network(new QNetworkAccessManager(this)) {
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
    m_state->addItems({tr("Everything"), tr("On this computer"), tr("With a newer version")});
    top->addWidget(m_words, 1);
    for (QComboBox* each : {m_category, m_maker, m_state}) {
        each->setSizeAdjustPolicy(QComboBox::AdjustToContents);
        top->addWidget(each);
        connect(each, &QComboBox::currentIndexChanged, this, &LibraryWindow::fill);
    }
    connect(m_words, &QLineEdit::textChanged, this, &LibraryWindow::fill);
    layout->addLayout(top);

    auto* split = new QSplitter(this);
    m_list = new QListWidget(split);
    m_list->setIconSize(QSize(64, 64));
    m_list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    m_list->setUniformItemSizes(true);
    connect(m_list, &QListWidget::itemSelectionChanged, this, &LibraryWindow::showDetails);
    connect(m_list, &QListWidget::currentItemChanged, this, &LibraryWindow::showDetails);
    connect(m_list->verticalScrollBar(), &QScrollBar::valueChanged, this, &LibraryWindow::picturesInSight);
    auto* side = new QWidget(split);
    auto* sideLayout = new QVBoxLayout(side);
    sideLayout->setContentsMargins(8, 0, 0, 0);
    m_picture = new QLabel(side);
    m_picture->setAlignment(Qt::AlignCenter);
    m_picture->setMinimumHeight(200);
    m_details = new QTextBrowser(side);
    m_details->setOpenLinks(false);
    connect(m_details, &QTextBrowser::anchorClicked, this, [](const QUrl& link) {
        if (link.scheme() == QLatin1String("https")) QDesktopServices::openUrl(link);
    });
    m_details->setFrameShape(QFrame::NoFrame);
    sideLayout->addWidget(m_picture);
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
                if (q(p.id) == item->data(Qt::UserRole).toString() && io::stateOf(p, m_installed) != io::PackageState::Installed) all.push_back(&p);
        download(all);
    });
    connect(m_place, &QPushButton::clicked, this, [this] {
        if (const io::Package* p = selected()) emit place(q(p->id));
    });
    connect(m_remove, &QPushButton::clicked, this, &LibraryWindow::removeSelected);
    for (QPushButton* each : {m_download, m_place, m_remove}) actions->addWidget(each), each->setAutoDefault(false);
    sideLayout->addLayout(actions);
    split->addWidget(m_list);
    split->addWidget(side);
    split->setStretchFactor(0, 1);
    split->setStretchFactor(1, 1);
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
    resize(980, 660);

    m_installed = io::installedPackages(m_folder.toStdString());
    QFile kept(m_folder + QStringLiteral("/index.json"));
    if (kept.open(QIODevice::ReadOnly)) readIndex(kept.readAll());
    if (m_index.packages.empty()) m_index.packages = m_installed, fill();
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
            const QString there = state == io::PackageState::Newer ? tr("newer version") : state == io::PackageState::Installed ? tr("on this computer") : own ? tr("part of the program") : sizeText(p->size());
            auto* item = new QListWidgetItem(QStringLiteral("%1 %2\n%3 · %4").arg(q(p->maker), q(p->name), category(p->category), there), m_list);
            item->setData(Qt::UserRole, q(p->id));
            item->setSizeHint(QSize(0, 72));
            const auto kept = m_pictures.constFind(q(p->id));
            item->setIcon(kept != m_pictures.constEnd() ? QIcon(onSquare(*kept, 64)) : Icons::get(p->kind == "robot" ? "robot-arm" : p->kind == "drives" ? "drive-sizing" : "cube"));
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
    m_picture->clear();
    int wanted = 0, there = 0;
    qint64 bytes = 0;
    for (const QListWidgetItem* item : m_list->selectedItems())
        for (const io::Package& each : m_index.packages)
            if (q(each.id) == item->data(Qt::UserRole).toString()) {
                const io::PackageState state = io::stateOf(each, m_installed);
                if (state != io::PackageState::Installed && !each.files.empty()) ++wanted, bytes += each.size();
                if (state != io::PackageState::Available) ++there;
            }
    const bool newer = p != nullptr && io::stateOf(*p, m_installed) == io::PackageState::Newer;
    m_download->setText(wanted > 1 ? tr("Download %1 (%2)").arg(wanted).arg(sizeText(bytes)) : newer ? tr("Update") : tr("Download"));
    m_download->setEnabled(wanted > 0 && m_job == nullptr);
    m_remove->setEnabled(there > 0 && m_job == nullptr);
    m_place->setVisible(p != nullptr && p->kind == "robot");
    m_place->setEnabled(p != nullptr && (m_own.contains(q(p->id)) || io::stateOf(*p, m_installed) != io::PackageState::Available));
    if (p == nullptr) {
        m_details->setHtml(QStringLiteral("<p>%1</p>").arg(m_index.packages.empty() ? tr("Nothing has been downloaded yet.") : tr("Nothing fits the search.")));
        return;
    }
    if (const auto kept = m_pictures.constFind(q(p->id)); kept != m_pictures.constEnd()) m_picture->setPixmap(onSquare(*kept, 200));
    const auto safe = [](const std::string& text) { return q(text).toHtmlEscaped(); };
    QString html = QStringLiteral("<h3>%1 %2</h3><p>%3</p><table cellspacing='0' cellpadding='3'>").arg(safe(p->maker), safe(p->name), safe(p->summary));
    const auto row = [&](const QString& name, const QString& value) { html += QStringLiteral("<tr><td style='color:gray'>%1</td><td>%2</td></tr>").arg(name.toHtmlEscaped(), value); };
    for (const io::PackageFact& f : p->facts)
        row(known(f.name), (f.value ? QLocale().toString(*f.value, 'g', 6) : q(f.text)).toHtmlEscaped() + (f.unit.empty() ? QString() : QStringLiteral(" ") + safe(f.unit)));
    QString version = safe(p->version);
    for (const io::Package& each : m_installed)
        if (each.id == p->id && each.version != p->version) version += QStringLiteral(" (") + tr("here: %1").arg(q(each.version)).toHtmlEscaped() + QLatin1Char(')');
    row(tr("Version"), version);
    if (!p->files.empty()) row(tr("File size"), sizeText(p->size()));
    row(tr("Licence"), safe(p->licence));
    const QString source = q(p->source);
    row(tr("Source"), source.startsWith(QLatin1String("https://")) ? QStringLiteral("<a href='%1'>%2</a>").arg(source.section(QLatin1Char(' '), 0, 0).toHtmlEscaped(), source.toHtmlEscaped()) : source.toHtmlEscaped());
    html += QStringLiteral("</table>");
    if (!p->note.empty()) html += QStringLiteral("<p style='color:gray'>%1</p>").arg(safe(p->note));
    m_details->setHtml(html);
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
        if (const io::Package* now = selected(); now != nullptr && q(now->id) == of) m_picture->setPixmap(onSquare(pixmap, 200));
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
        m_job->left = m_job->install->missing();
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
        QNetworkReply* reply = get(QStringLiteral("packages/") + q(job.install->package().folder()) + QLatin1Char('/') + q(file.path), file.size);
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
