#pragma once
#include <QWidget>
#include <QByteArray>
#include <QJsonArray>
#include <array>
#include <vector>
#include <vtkSmartPointer.h>

class QVTKOpenGLNativeWidget;
class vtkGenericOpenGLRenderWindow;
class vtkRenderer;
class vtkPolyData;
class vtkPolyDataMapper;
class vtkActor;
class vtkAxesActor;
class vtkPoints;
class vtkOrientationMarkerWidget;

class CloudView : public QWidget {
  Q_OBJECT
 public:
  explicit CloudView(QWidget *parent = nullptr);
  void setCloud(const QByteArray &xyzi);
  void setPose(const QJsonArray &pose);
  void resetScene();
  void fitMap();
  void topView();
  void setFollow(bool follow);
  void setColorMode(int mode);
  int pointCount() const { return static_cast<int>(values_.size()); }
 signals:
  void pointPicked(const QJsonArray &point);
 protected:
  bool eventFilter(QObject *object, QEvent *event) override;
 private:
  void updateColors();
  void render();
  QVTKOpenGLNativeWidget *widget_;
  vtkSmartPointer<vtkGenericOpenGLRenderWindow> window_;
  vtkSmartPointer<vtkRenderer> renderer_;
  vtkSmartPointer<vtkPolyData> cloud_;
  vtkSmartPointer<vtkPolyData> path_;
  vtkSmartPointer<vtkPoints> pathPoints_;
  vtkSmartPointer<vtkPolyDataMapper> mapper_;
  vtkSmartPointer<vtkActor> actor_;
  vtkSmartPointer<vtkAxesActor> body_;
  vtkSmartPointer<vtkOrientationMarkerWidget> orientation_;
  std::vector<std::array<float, 4>> values_;
  std::array<double, 3> lastPose_{{0, 0, 0}};
  bool follow_ = true;
  bool havePose_ = false;
  bool haveCloud_ = false;
  int colorMode_ = 0;
};
