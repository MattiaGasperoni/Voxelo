#pragma once

#include "core/PlaneCut.h"
#include "core/PointCloud.h"

#include <QDockWidget>

#include <vector>

class QCheckBox;
class QDoubleSpinBox;
class QFormLayout;
class QListWidget;
class QPushButton;
class QSlider;

// Pannello laterale per posizionare uno o piu' piani di taglio.
// Non conosce la nuvola ne' il viewer: comunica solo con i segnali.
class CutPanel : public QDockWidget {
    Q_OBJECT
public:
    explicit CutPanel(QWidget* parent = nullptr);

    // Riparte con un solo piano orizzontale al centro della nuvola
    void start(const voxelo::BoundingBox& bounds);

signals:
    void planesChanged(const std::vector<voxelo::CutPlane>& planes, int selected);
    void applyRequested(const std::vector<voxelo::CutPlane>& planes);

private:
    struct Row {
        QSlider* slider{nullptr};
        QDoubleSpinBox* spin{nullptr};
    };

    Row makeRow(QFormLayout* form, const QString& label, QWidget* parent);
    void configureRow(const Row& row, double lo, double hi);
    static void syncSlider(const Row& row);

    voxelo::CutPlane defaultPlane() const;
    void refreshList();
    void loadFromPlane();
    void onEdited();
    void onRowChanged(int row);
    void emitChanged();

    voxelo::BoundingBox bounds_;
    std::vector<voxelo::CutPlane> planes_;
    int current_{-1};
    bool loading_{false};

    QListWidget* list_{nullptr};
    QPushButton* addBtn_{nullptr};
    QPushButton* removeBtn_{nullptr};
    Row ox_, oy_, oz_;
    Row pitch_, yaw_, roll_;
    QCheckBox* invert_{nullptr};
};
