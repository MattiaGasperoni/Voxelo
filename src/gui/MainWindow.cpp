#include "gui/MainWindow.h"

#include "core/PointCloudIO.h"
#include "gui/PointCloudWidget.h"

#include <QAction>
#include <QApplication>
#include <QDragEnterEvent>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileInfo>
#include <QLabel>
#include <QLocale>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QSlider>
#include <QStatusBar>
#include <QToolBar>
#include <QVBoxLayout>
#include <QCryptographicHash>
#include <QSettings>

#include <filesystem>

namespace 
{

std::filesystem::path toPath(const QString& s)
{
#ifdef _WIN32
    return std::filesystem::path(s.toStdWString());
#else
    return std::filesystem::path(s.toStdString()); // UTF-8
#endif
}

// Chiave stabile per file: hash del percorso assoluto
QString orientationKey(const QString& path)
{
    const QString abs = QFileInfo(path).absoluteFilePath();
    const QByteArray h = QCryptographicHash::hash(abs.toUtf8(), QCryptographicHash::Sha1).toHex();
    return QStringLiteral("cameraOrientation/") + QString::fromLatin1(h);
}

} // namespace

MainWindow::MainWindow()
    : view_(new PointCloudWidget(this)), info_(new QLabel(this)), welcome_(new QLabel(view_))
{
    setWindowTitle("Voxelo");
    setCentralWidget(view_);
    statusBar()->addWidget(info_);
    setAcceptDrops(true);

    // --- Menu File
    auto* fileMenu = menuBar()->addMenu(tr("&File"));

    auto* openAct = fileMenu->addAction(tr("&Apri…"));
    openAct->setShortcut(QKeySequence::Open);
    connect(openAct, &QAction::triggered, this, &MainWindow::openFileDialog);


    fileMenu->addSeparator();
    auto* quitAct = fileMenu->addAction(tr("&Esci"));
    quitAct->setShortcut(QKeySequence::Quit);
    connect(quitAct, &QAction::triggered, this, &QWidget::close);

    // --- Menu Vista
    auto* viewMenu = menuBar()->addMenu(tr("&Vista"));

    auto* resetAct = viewMenu->addAction(tr("&Reset camera"));
    resetAct->setShortcut(QKeySequence(Qt::Key_R));
    connect(resetAct, &QAction::triggered, view_, &PointCloudWidget::resetCamera);

    auto* saveViewAct = viewMenu->addAction(tr("&Salva vista"));
    saveViewAct->setShortcut(QKeySequence(Qt::Key_V));
    connect(saveViewAct, &QAction::triggered, view_, &PointCloudWidget::saveCameraOrientation);

    connect(view_, &PointCloudWidget::cameraOrientationSaved, this,
            [this](const voxelo::CameraOrientation& o) {
                cloud_.setCameraOrientation(o);
                if (currentPath_.isEmpty()) return;
                QSettings("Voxelo", "Voxelo").setValue(
                    orientationKey(currentPath_),
                    QVariantList{o.w, o.x, o.y, o.z});
            });

    // --- Toolbar: dimensione dei punti
    auto* toolbar = addToolBar(tr("Vista"));
    toolbar->setMovable(false);
    toolbar->addWidget(new QLabel(tr(" Dimensione punti  "), this));
    auto* slider = new QSlider(Qt::Horizontal, this);
    slider->setRange(1, 20);
    slider->setValue(3);
    slider->setFixedWidth(140);
    toolbar->addWidget(slider);
    connect(slider, &QSlider::valueChanged, this, [this](int v) { view_->setPointSize(static_cast<float>(v)); });

    // Messaggio di benvenuto sopra il viewer
    welcome_->setText(tr("Nessuna nuvola caricata\nApri un file (Ctrl+O) o trascinalo qui"));
    welcome_->setAlignment(Qt::AlignCenter);
    welcome_->setAttribute(Qt::WA_TransparentForMouseEvents); // il mouse passa al viewer
    welcome_->setStyleSheet("color: #8a93a6; font-size: 20px; background: transparent;");
    auto* overlay = new QVBoxLayout(view_);
    overlay->addWidget(welcome_);
}

void MainWindow::openFileDialog()
{
    // Cartella iniziale: data/point_cloud dentro al progetto (creata se manca).
    const QString startDir = QStringLiteral(VOXELO_DATA_DIR);
    QDir().mkpath(startDir);

    const QString path = QFileDialog::getOpenFileName(
        this, tr("Apri nuvola di punti"), startDir,
        tr("Nuvole di punti (*.ply *.pcd *.xyz *.txt *.pts *.csv);;Tutti i file (*)"));
    if (!path.isEmpty()) loadFile(path);
}

void MainWindow::loadFile(const QString& path)
{
    QApplication::setOverrideCursor(Qt::WaitCursor);
    try {
        QElapsedTimer timer;
        timer.start();

        cloud_ = voxelo::io::load(toPath(path));
        currentPath_ = path;

        const QVariantList v = QSettings("Voxelo", "Voxelo").value(orientationKey(path)).toList();
        if (v.size() == 4) {
            cloud_.setCameraOrientation({v[0].toFloat(), v[1].toFloat(), v[2].toFloat(), v[3].toFloat()});
        }

        const qint64 ms = timer.elapsed();
        QApplication::restoreOverrideCursor();
        showCloud(cloud_, tr("%1 (caricato in %2 ms)").arg(QFileInfo(path).fileName()).arg(ms));
    } catch (const std::exception& e) {
        QApplication::restoreOverrideCursor();
        QMessageBox::critical(this, tr("Errore di caricamento"), QString::fromUtf8(e.what()));
    }
}

void MainWindow::showCloud(const voxelo::PointCloud& cloud, const QString& description)
{
    welcome_->setVisible(cloud.isEmpty());
    
    view_->setPointCloud(cloud);

    const auto size = cloud.boundingBox().size();
    info_->setText(tr("%1  |  %2 punti  |  bbox %3 × %4 × %5  |  %6")
                       .arg(description)
                       .arg(QLocale().toString(static_cast<qulonglong>(cloud.size())))
                       .arg(size.x(), 0, 'g', 4)
                       .arg(size.y(), 0, 'g', 4)
                       .arg(size.z(), 0, 'g', 4)
                       .arg(cloud.hasColors() ? tr("con colori") : tr("colore per quota")));
}

void MainWindow::dragEnterEvent(QDragEnterEvent* e)
{
    if (e->mimeData()->hasUrls()) e->acceptProposedAction();
}

void MainWindow::dropEvent(QDropEvent* e)
{
    const auto urls = e->mimeData()->urls();
    if (!urls.isEmpty() && urls.first().isLocalFile()) loadFile(urls.first().toLocalFile());
}
