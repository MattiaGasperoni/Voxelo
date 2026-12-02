#include "gui/PointCloudWidget.h"

#include <QMouseEvent>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

#ifndef GL_PROGRAM_POINT_SIZE
#define GL_PROGRAM_POINT_SIZE 0x8642
#endif

namespace {

constexpr float kFovDegrees = 45.f;
constexpr float kRotDegPerPixel = 0.45f;

const char* kVertexShader = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aColor;
uniform mat4 uMvp;
uniform float uPointSize;
out vec4 vColor;
void main() {
    gl_Position = uMvp * vec4(aPos, 1.0);
    gl_PointSize = uPointSize;
    vColor = aColor;
}
)";

// Punti tondi: scarta i frammenti fuori dal cerchio inscritto
const char* kFragmentShader = R"(#version 330 core
in vec4 vColor;
out vec4 fragColor;
void main() {
    vec2 c = gl_PointCoord * 2.0 - 1.0;
    if (dot(c, c) > 1.0) discard;
    fragColor = vec4(vColor.rgb, 1.0);
}
)";

// Colormap "jet" per nuvole senza colori (in base alla quota Z)
voxelo::Color heightColor(float t)
{
    t = std::clamp(t, 0.f, 1.f);
    auto ch = [](float v) { return static_cast<std::uint8_t>(std::clamp(1.5f - std::fabs(v), 0.f, 1.f) * 255.f); };
    return {ch(4.f * t - 3.f), ch(4.f * t - 2.f), ch(4.f * t - 1.f)};
}

} // namespace

PointCloudWidget::PointCloudWidget(QWidget* parent) : QOpenGLWidget(parent)
{
    setMinimumSize(320, 240);
}

PointCloudWidget::~PointCloudWidget()
{
    if (!isValid()) return; // contesto OpenGL mai creato: niente da liberare
    makeCurrent();
    vbo_.destroy();
    vao_.destroy();
    program_.reset();
    doneCurrent();
}

void PointCloudWidget::setPointCloud(const voxelo::PointCloud& cloud, bool keepCamera)
{
    // Orientamento salvato nella nuvola (se c'è); prima di resetCamera()!
    if (const auto& o = cloud.cameraOrientation())
    {
        savedRot_ = QQuaternion(o->w, o->x, o->y, o->z).normalized();
    }
    else
    {
        savedRot_.reset();
    }

    pending_.clear();
    pointCount_ = 0;
    dirty_ = true;

    if (!cloud.isEmpty()) 
    {
        // Le coordinate vengono centrate sull'origine: evita problemi di
        // precisione float con coordinate grandi (es. UTM).
        const auto bb = cloud.boundingBox();
        const Eigen::Vector3f center = bb.center();
        const float zMin = bb.min.z();
        const float zRange = std::max(bb.max.z() - bb.min.z(), 1e-6f);

        const auto& pts = cloud.points();
        pending_.reserve(pts.size());
        for (std::size_t i = 0; i < pts.size(); ++i) 
        {
            const Eigen::Vector3f p = pts[i] - center;
            const voxelo::Color c = cloud.hasColors() ? cloud.colors()[i] : heightColor((pts[i].z() - zMin) / zRange);
            pending_.push_back({p.x(), p.y(), p.z(), c.r, c.g, c.b, 255});
        }
        radius_ = std::max(0.5f * bb.diagonal(), 1e-6f);
    }
    if (keepCamera) 
    {
        update();
    } 
    else 
    {
        resetCamera();
    }
}

void PointCloudWidget::setPointSize(float pixels)
{
    pointSize_ = pixels;
    update();
}


void PointCloudWidget::resetCamera()
{
    if (savedRot_) 
    {
        rot_ = *savedRot_;
    } 
    else 
    {
        constexpr float yaw = -2.35f;
        constexpr float pitch = 0.45f;
        const QVector3D toEye(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch));
        const QVector3D right = QVector3D::crossProduct(-toEye, QVector3D(0.f, 0.f, 1.f)).normalized();
        const QVector3D up = QVector3D::crossProduct(right, -toEye);
        rot_ = QQuaternion::fromAxes(right, up, toEye);
    }

    target_ = QVector3D(0.f, 0.f, 0.f);
    distance_ = radius_ * 2.6f;
    update();
}

void PointCloudWidget::saveCameraOrientation()
{
    // La camera corrente diventa la vista iniziale di questa nuvola
    const QQuaternion q = rot_.normalized();
    savedRot_ = q;
    emit cameraOrientationSaved({q.scalar(), q.x(), q.y(), q.z()});
}

void PointCloudWidget::initializeGL()
{
    initializeOpenGLFunctions();

    program_ = std::make_unique<QOpenGLShaderProgram>();
    program_->addShaderFromSourceCode(QOpenGLShader::Vertex, kVertexShader);
    program_->addShaderFromSourceCode(QOpenGLShader::Fragment, kFragmentShader);
    if (!program_->link()) qWarning("Shader link error: %s", qPrintable(program_->log()));

    vao_.create();
    vbo_.create();
    vbo_.setUsagePattern(QOpenGLBuffer::StaticDraw);
}

void PointCloudWidget::uploadPending()
{
    vao_.bind();
    vbo_.bind();
    pointCount_ = static_cast<int>(pending_.size());
    vbo_.allocate(pending_.data(), static_cast<int>(pending_.size() * sizeof(Vertex)));

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, x)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, r)));

    vbo_.release();
    vao_.release();

    pending_.clear();
    pending_.shrink_to_fit();
    dirty_ = false;
}

QVector3D PointCloudWidget::eyePosition() const
{
    return target_ + rot_.rotatedVector(QVector3D(0.f, 0.f, distance_));
}

QMatrix4x4 PointCloudWidget::viewMatrix() const
{
    QMatrix4x4 view;
    view.lookAt(eyePosition(), target_, rot_.rotatedVector(QVector3D(0.f, 1.f, 0.f)));
    return view;
}

void PointCloudWidget::paintGL()
{
    glClearColor(0.07f, 0.08f, 0.10f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (dirty_) uploadPending();
    if (pointCount_ == 0 || !program_) return;

    const float aspect = height() > 0 ? static_cast<float>(width()) / static_cast<float>(height()) : 1.f;
    const float nearPlane = std::max(distance_ * 0.01f, 1e-5f);
    const float farPlane = distance_ + 2.f * radius_ + target_.length();

    QMatrix4x4 proj;
    proj.perspective(kFovDegrees, aspect, nearPlane, farPlane);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);

    program_->bind();
    program_->setUniformValue("uMvp", proj * viewMatrix());
    program_->setUniformValue("uPointSize", pointSize_ * static_cast<float>(devicePixelRatioF()));

    vao_.bind();
    glDrawArrays(GL_POINTS, 0, pointCount_);
    vao_.release();
    program_->release();
}

void PointCloudWidget::mousePressEvent(QMouseEvent* e)
{
    lastPos_ = e->pos();
}

void PointCloudWidget::mouseMoveEvent(QMouseEvent* e)
{
    const QPoint d = e->pos() - lastPos_;
    lastPos_ = e->pos();

    if (e->buttons() & Qt::LeftButton) {
    const QVector3D right = rot_.rotatedVector(QVector3D(1.f, 0.f, 0.f));
    const QVector3D up = rot_.rotatedVector(QVector3D(0.f, 1.f, 0.f));
    const QQuaternion yaw = QQuaternion::fromAxisAndAngle(up, -d.x() * kRotDegPerPixel);
    const QQuaternion pitch = QQuaternion::fromAxisAndAngle(right, -d.y() * kRotDegPerPixel);
    rot_ = (yaw * pitch * rot_).normalized();
    update();
    }
    else if (e->buttons() & (Qt::RightButton | Qt::MiddleButton)) 
    {
        const QVector3D right = rot_.rotatedVector(QVector3D(1.f, 0.f, 0.f));
        const QVector3D up = rot_.rotatedVector(QVector3D(0.f, 1.f, 0.f));
        const float worldPerPixel = 2.f * distance_ * std::tan(kFovDegrees * 0.5f * 3.14159265f / 180.f) / std::max(height(), 1);
        target_ += (-right * static_cast<float>(d.x()) + up * static_cast<float>(d.y())) * worldPerPixel;
        update();
    }
}

void PointCloudWidget::wheelEvent(QWheelEvent* e)
{
    const float steps = static_cast<float>(e->angleDelta().y());
    distance_ = std::max(distance_ * std::pow(0.9985f, steps), radius_ * 1e-3f);
    update();
}
