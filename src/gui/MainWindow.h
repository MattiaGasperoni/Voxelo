#pragma once

#include <QMainWindow>
#include <QString>

#include "core/PlaneCut.h"
#include "core/PointCloud.h"

#include <vector>

class CutPanel;
class PointCloudWidget;
class QLabel;

class MainWindow : public QMainWindow 
{
    Q_OBJECT
public:
    MainWindow();

protected:
    void dragEnterEvent(QDragEnterEvent* e) override;
    void dropEvent(QDropEvent* e) override;

private:
    void openFileDialog();
    void loadFile(const QString& path);
    void voxelizeDialog();
    void showOriginal();
    void cutWithSlicingPlanes();
    void applyCut(const std::vector<voxelo::CutPlane>& planes);
    void showCloud(const voxelo::PointCloud& cloud, const QString& description, bool keepCamera = false);

    PointCloudWidget* view_;
    QLabel* info_;
    QLabel* welcome_;
    CutPanel* cutPanel_;
    voxelo::PointCloud cloud_;
    QString currentPath_;
    voxelo::PointCloud processed_; // risultato delle elaborazioni (voxel, taglio), mostrato al posto dell'originale

    // La nuvola su cui lavorano le elaborazioni: il risultato precedente, se c'e', altrimenti l'originale
    const voxelo::PointCloud& current() const { return processed_.isEmpty() ? cloud_ : processed_; }
};
