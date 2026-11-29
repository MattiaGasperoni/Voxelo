#pragma once

#include <QMainWindow>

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
    void showCloud(const voxelo::PointCloud& cloud, const QString& description);

    PointCloudWidget* view_;
    QLabel* info_;
    QLabel* welcome_;
};
