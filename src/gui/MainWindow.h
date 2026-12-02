#pragma once

#include <QMainWindow>
#include <QString>

#include "core/PointCloud.h"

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
    void showCloud(const voxelo::PointCloud& cloud, const QString& description, bool keepCamera = false);

    PointCloudWidget* view_;
    QLabel* info_;
    QLabel* welcome_;
    voxelo::PointCloud cloud_;
    QString currentPath_;
    voxelo::PointCloud voxelized_; 
};
