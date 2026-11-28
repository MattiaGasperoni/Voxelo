#include <QApplication>
#include <QLabel>
#include <QMainWindow>
#include <Eigen/Dense>

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);

    Eigen::Vector3d p(1.0, 2.0, 3.0);

    QMainWindow window;
    window.setWindowTitle("PointCloud Studio");
    window.resize(900, 600);
    window.setCentralWidget(new QLabel(
        QString("Setup OK! Eigen vector norm = %1").arg(p.norm()),
        &window));
    window.centralWidget()->setStyleSheet("font-size: 20px; qproperty-alignment: AlignCenter;");
    window.show();

    return app.exec();
}
