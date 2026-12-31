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

#include "Settings.h"
#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/core/ProductChoice.h"
#include "ctrl3d/io/Packages.h"

class ProductView;

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGridLayout;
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
    // 'sheet' is what the drawings of products start from.
    LibraryWindow(const QString& folder, QStringList own, const Settings& settings, ctrl3d::core::Sheet sheet, QWidget* parent = nullptr);
    ~LibraryWindow() override;

    static QString folder();             // where packages are kept
    static QString address();            // where they come from, with a / at its end

signals:
    void changed();                      // something came or went
    void place(const QString& robot);    // into the assembly that is open
    void placePart(const QString& file); // the same of a part
    void open(const QString& file);      // a product's model by itself

private:
    struct Job {                         // one package on its way
        std::unique_ptr<ctrl3d::io::PackageInstall> install;
        std::vector<ctrl3d::io::PackageFile> left;
        std::vector<QPointer<QNetworkReply>> running;
        qint64 total = 0, done = 0;
        bool every = false;              // with the models that otherwise come when they are looked at
    };
    void refresh();                      // the list from the network
    bool readIndex(const QByteArray& text, QString* why = nullptr);
    void fill();
    void showDetails();
    void pickProduct();
    void addOwn();
    void axes();                         // the choices of the package, and what is left on each
    void choose();                       // the products that have what is chosen
    // The product's shape with its maker's model where it lies on this computer. 'coming': it is on its way.
    ctrl3d::core::DriveShape placed(const ctrl3d::io::Package& package, ctrl3d::core::DriveShape shape, bool* coming);
    void saveAs();
    void showProduct();                  // the chosen one of the package, to be turned
    QString robotFolder(const ctrl3d::io::Package& package) const;
    void products(const ctrl3d::io::Package& package);   // reads its drives or profiles
    void picture(const ctrl3d::io::Package& package, QListWidgetItem* item);
    void picturesInSight();
    void download(const std::vector<const ctrl3d::io::Package*>& packages);
    void next();
    void stop(const QString& why);
    void removeSelected();
    void progress();
    const ctrl3d::io::Package* selected() const;
    QNetworkReply* get(const QString& path, qint64 most);
    QNetworkReply* get(const ctrl3d::io::Package& package, const ctrl3d::io::PackageFile& file);
    qint64 modelsLeft(const ctrl3d::io::Package& package) const;   // of its later files, what is not here

    QString m_folder;
    QStringList m_own;
    ctrl3d::io::PackageIndex m_index;
    std::vector<ctrl3d::io::Package> m_installed;
    QNetworkAccessManager* m_network;
    QLineEdit* m_words;
    QComboBox *m_category, *m_maker, *m_state;
    QListWidget* m_list;
    QLabel* m_status;
    ProductView* m_view;
    QComboBox* m_product;
    ctrl3d::core::DriveCatalogue m_drives;   // of the package that is shown
    std::vector<ctrl3d::core::DriveProduct> m_products;   // of them
    std::vector<ctrl3d::core::SlottedProfile> m_profiles;
    std::vector<ctrl3d::core::ProductAxis> m_axes;
    std::vector<int> m_picked;               // of each axis its value, -1 for any
    std::vector<QComboBox*> m_choices;
    QWidget* m_choice;                       // they lie in it
    QGridLayout* m_grid;
    QLabel* m_fits;
    QPushButton* m_any;
    QDoubleSpinBox* m_length;                 // of the piece of a profile
    QString m_drivesOf, m_shown;             // whose they are; what the view shows
    QHash<QString, QByteArray> m_read;       // drive packages looked into before they are here
    QTextBrowser* m_details;
    QPushButton *m_download, *m_remove, *m_place, *m_open, *m_save, *m_all, *m_cancel, *m_again;
    QCheckBox* m_models;                 // download them all
    QProgressBar* m_bar;
    QHash<QString, QPixmap> m_pictures;
    QSet<QString> m_coming, m_failed;    // makers' models on their way, or not to be had
    bool m_awaited = false;              // the shown one's is on its way
    QSet<QString> m_asked;               // pictures on their way, or not to be had
    std::unique_ptr<Job> m_job;
    std::vector<ctrl3d::io::Package> m_waiting;
    int m_came = 0;
};
