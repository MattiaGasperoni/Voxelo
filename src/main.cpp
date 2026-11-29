#include "gui/MainWindow.h"

#include <QApplication>
#include <QSurfaceFormat>

int main(int argc, char* argv[])
{
    // OpenGL 3.3 core: il massimo comune a Windows e macOS (su Mac OpenGL e' fermo alla 4.1)
    QSurfaceFormat format;
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);
    app.setApplicationName("Voxelo");

    MainWindow window;
    window.resize(1100, 720);
    window.show();

    return app.exec();
}
