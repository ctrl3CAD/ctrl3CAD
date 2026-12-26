#pragma once

// The library that is downloaded: what there is, searched and shown with its values, and what of it is
// on this computer. The list is kept, so that it is there without the network too.

#include <QDialog>
#include <QHash>
#include <QPixmap>
#include <QPointer>
#include <QSet>
#include <memory>
#include <vector>

#include "ctrl3d/io/Packages.h"

class QComboBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QListWidgetItem;
class QNetworkAccessManager;
class QNetworkReply;
class QProgressBar;
class QPushButton;
class QTextBrowser;

class LibraryWindow : public QDialog {
    Q_OBJECT

public:
    // 'folder' keeps the packages; 'own' are the ids of what the program brings itself.
    LibraryWindow(const QString& folder, QStringList own, QWidget* parent = nullptr);
    ~LibraryWindow() override;

    static QString folder();             // where packages are kept
    static QString address();            // where they come from, with a / at its end

signals:
    void changed();                      // something came or went
    void place(const QString& robot);    // into the assembly that is open

private:
    struct Job {                         // one package on its way
        std::unique_ptr<ctrl3d::io::PackageInstall> install;
        std::vector<ctrl3d::io::PackageFile> left;
        std::vector<QPointer<QNetworkReply>> running;
        qint64 total = 0, done = 0;
    };
    void refresh();                      // the list from the network
    bool readIndex(const QByteArray& text, QString* why = nullptr);
    void fill();
    void showDetails();
    void picture(const ctrl3d::io::Package& package, QListWidgetItem* item);
    void picturesInSight();
    void download(const std::vector<const ctrl3d::io::Package*>& packages);
    void next();
    void stop(const QString& why);
    void removeSelected();
    void progress();
    const ctrl3d::io::Package* selected() const;
    QNetworkReply* get(const QString& path, qint64 most);

    QString m_folder;
    QStringList m_own;
    ctrl3d::io::PackageIndex m_index;
    std::vector<ctrl3d::io::Package> m_installed;
    QNetworkAccessManager* m_network;
    QLineEdit* m_words;
    QComboBox *m_category, *m_maker, *m_state;
    QListWidget* m_list;
    QLabel *m_picture, *m_status;
    QTextBrowser* m_details;
    QPushButton *m_download, *m_remove, *m_place, *m_all, *m_cancel, *m_again;
    QProgressBar* m_bar;
    QHash<QString, QPixmap> m_pictures;
    QSet<QString> m_asked;               // pictures on their way, or not to be had
    std::unique_ptr<Job> m_job;
    std::vector<ctrl3d::io::Package> m_waiting;
    int m_came = 0;
};
