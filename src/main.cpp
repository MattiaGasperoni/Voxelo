#include "gui/MainWindow.h"

#include <QApplication>
#include <QSurfaceFormat>

// Punto di ingresso dell'applicazione
//
// Responsabilita':
//   1. Configurare il formato di superficie OpenGL di default (versione, profilo, depth buffer).
//   2. Creare l'applicazione Qt e la finestra principale.
//   3. Avviare l'event loop di Qt.
int main(int argc, char* argv[])
{
    // Il formato OpenGL va impostato PRIMA di creare QApplication (e quindi qualsiasi
    // widget/contesto GL): Qt lo applica a tutte le superfici create successivamente.
    //
    // OpenGL 3.3 core: il massimo comune a Windows e macOS (su Mac OpenGL e' fermo alla 4.1)
    QSurfaceFormat format;
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile); 
    format.setDepthBufferSize(24);                  // depth buffer a 24 bit per il test di profondita' dei punti
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);
    app.setApplicationName("Voxelo");

    // La finestra deve vivere finche' dura l'event loop, quindi e' allocata sullo stack di main().
    MainWindow window;
    window.resize(1100, 720); // dimensione iniziale (ridimensionabile)
    window.show();

    // Blocca fino alla chiusura dell'ultima finestra, il valore di ritorno e' il codice di uscita.
    return app.exec();
}
