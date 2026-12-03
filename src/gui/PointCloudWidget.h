#pragma once

#include "core/PlaneCut.h"
#include "core/PointCloud.h"

#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPoint>
#include <QVector3D>
#include <QVector4D>
#include <QQuaternion>

#include <memory>
#include <vector>
#include <optional>

// Viewer OpenGL 3.3 core con camera orbitale (asse Z verso l'alto).
//   Tasto sinistro: ruota   |   Destro / centrale: sposta   |   Rotella: zoom
class PointCloudWidget : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core {
    Q_OBJECT
public:
    explicit PointCloudWidget(QWidget* parent = nullptr);
    ~PointCloudWidget() override;

    void setPointCloud(const voxelo::PointCloud& cloud, bool keepCamera = false);
    void setPointSize(float pixels);
    void resetCamera();
    void saveCameraOrientation();

    // Mostra (come gizmo semitrasparenti con freccia sul lato mantenuto) i piani di taglio;
    // `selected` e' l'indice del piano in modifica. clearCutPlanes() li nasconde.
    void setCutPlanes(const std::vector<voxelo::CutPlane>& planes, int selected);
    void clearCutPlanes();

signals:
    // Emesso da saveCameraOrientation(): chi possiede la nuvola lo salva con setCameraOrientation()
    void cameraOrientationSaved(const voxelo::CameraOrientation& orientation);

    protected:
    void initializeGL() override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;

private:
    struct Vertex {
        float x, y, z;
        std::uint8_t r, g, b, a;
    };

    void uploadPending();
    void drawCutPlanes(const QMatrix4x4& mvp);
    void drawGizmo(GLenum mode, const std::vector<QVector3D>& verts, const QVector4D& color);
    QMatrix4x4 viewMatrix() const;
    QVector3D eyePosition() const;

    // GPU
    std::unique_ptr<QOpenGLShaderProgram> program_;
    QOpenGLBuffer vbo_{QOpenGLBuffer::VertexBuffer};
    QOpenGLVertexArrayObject vao_;
    std::vector<Vertex> pending_; // dati CPU in attesa di upload (serve il contesto GL)
    bool dirty_{false};
    int pointCount_{0};

    // Gizmo dei piani di taglio (shader a colore uniforme, buffer dinamico)
    std::unique_ptr<QOpenGLShaderProgram> gizmoProgram_;
    QOpenGLBuffer gizmoVbo_{QOpenGLBuffer::VertexBuffer};
    QOpenGLVertexArrayObject gizmoVao_;
    std::vector<voxelo::CutPlane> cutPlanes_;
    int cutSelected_{-1};
    Eigen::Vector3d center_{Eigen::Vector3d::Zero()}; // centro sottratto alle coordinate dei punti

    // Camera
    QQuaternion                rot_;      // orientamento della camera
    std::optional<QQuaternion> savedRot_; // vista iniziale della nuvola corrente
    float distance_{3.f};
    float radius_{1.f}; // raggio della sfera che contiene la nuvola
    QVector3D target_{0.f, 0.f, 0.f};
    float pointSize_{3.f};
    QPoint lastPos_;
};
