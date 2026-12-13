#include "scanner_ui/cloud_view.hpp"
#include <QVTKOpenGLNativeWidget.h>
#include <QVBoxLayout>
#include <QtEndian>
#include <QColor>
#include <QMouseEvent>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vtkActor.h>
#include <vtkAxesActor.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkMatrix4x4.h>
#include <vtkOrientationMarkerWidget.h>
#include <vtkPointData.h>
#include <vtkPointPicker.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkUnsignedCharArray.h>

CloudView::CloudView(QWidget *parent) : QWidget(parent) {
  auto *layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  widget_ = new QVTKOpenGLNativeWidget(this);
  widget_->setObjectName("pointCloudViewport");
  widget_->installEventFilter(this);
  layout->addWidget(widget_);
  window_ = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
  renderer_ = vtkSmartPointer<vtkRenderer>::New();
  renderer_->SetBackground(0.032, 0.055, 0.086);
  window_->AddRenderer(renderer_);
  widget_->setRenderWindow(window_);
  auto style = vtkSmartPointer<vtkInteractorStyleTrackballCamera>::New();
  widget_->interactor()->SetInteractorStyle(style);

  cloud_ = vtkSmartPointer<vtkPolyData>::New();
  mapper_ = vtkSmartPointer<vtkPolyDataMapper>::New();
  mapper_->SetInputData(cloud_);
  mapper_->SetColorModeToDirectScalars();
  mapper_->ScalarVisibilityOn();
  actor_ = vtkSmartPointer<vtkActor>::New();
  actor_->SetMapper(mapper_);
  actor_->GetProperty()->SetPointSize(2.0);
  actor_->GetProperty()->LightingOff();
  renderer_->AddActor(actor_);

  auto gridPoints = vtkSmartPointer<vtkPoints>::New();
  auto lines = vtkSmartPointer<vtkCellArray>::New();
  for (int axis = 0; axis < 2; ++axis) for (int step = -20; step <= 20; ++step) {
    const auto first = gridPoints->InsertNextPoint(axis == 0 ? step : -20, axis == 0 ? -20 : step, 0);
    const auto second = gridPoints->InsertNextPoint(axis == 0 ? step : 20, axis == 0 ? 20 : step, 0);
    const vtkIdType pair[]{first, second};
    lines->InsertNextCell(2, pair);
  }
  auto grid = vtkSmartPointer<vtkPolyData>::New();
  grid->SetPoints(gridPoints); grid->SetLines(lines);
  auto gridMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
  gridMapper->SetInputData(grid);
  auto gridActor = vtkSmartPointer<vtkActor>::New();
  gridActor->SetMapper(gridMapper); gridActor->GetProperty()->SetColor(0.10, 0.16, 0.22);
  renderer_->AddActor(gridActor);

  path_ = vtkSmartPointer<vtkPolyData>::New();
  pathPoints_ = vtkSmartPointer<vtkPoints>::New();
  path_->SetPoints(pathPoints_);
  auto pathMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
  pathMapper->SetInputData(path_);
  auto pathActor = vtkSmartPointer<vtkActor>::New();
  pathActor->SetMapper(pathMapper); pathActor->GetProperty()->SetColor(0.98, 0.68, 0.25);
  pathActor->GetProperty()->SetLineWidth(2.5); pathActor->GetProperty()->LightingOff();
  renderer_->AddActor(pathActor);
  body_ = vtkSmartPointer<vtkAxesActor>::New();
  body_->SetTotalLength(0.75, 0.75, 0.75); body_->AxisLabelsOff();
  renderer_->AddActor(body_);

  auto axes = vtkSmartPointer<vtkAxesActor>::New();
  orientation_ = vtkSmartPointer<vtkOrientationMarkerWidget>::New();
  orientation_->SetOrientationMarker(axes);
  orientation_->SetInteractor(widget_->interactor());
  orientation_->SetViewport(0.0, 0.0, 0.16, 0.23);
  orientation_->SetEnabled(1); orientation_->InteractiveOff();
  auto *camera = renderer_->GetActiveCamera();
  camera->SetPosition(9, -11, 9); camera->SetFocalPoint(0, 0, 0); camera->SetViewUp(0, 0, 1);
}

bool CloudView::eventFilter(QObject *object, QEvent *event) {
  if (object==widget_ && event->type()==QEvent::MouseButtonPress) {
    auto *mouse=static_cast<QMouseEvent*>(event);
    if (mouse->button()==Qt::LeftButton && mouse->modifiers().testFlag(Qt::ControlModifier)) {
      auto picker=vtkSmartPointer<vtkPointPicker>::New();
      picker->PickFromListOn(); picker->AddPickList(actor_); picker->SetTolerance(.015);
      const double ratio=widget_->devicePixelRatioF();
      if (picker->Pick(mouse->localPos().x()*ratio,window_->GetSize()[1]-1-mouse->localPos().y()*ratio,0,renderer_) && picker->GetPointId()>=0) {
        double point[3]; cloud_->GetPoint(picker->GetPointId(),point);
        emit pointPicked(QJsonArray{point[0],point[1],point[2]});
      }
      return true;
    }
  }
  return QWidget::eventFilter(object,event);
}

void CloudView::setCloud(const QByteArray &binary) {
  if (binary.size() % 16 != 0 || binary.size() > 500000 * 16) return;
  values_.clear(); values_.reserve(binary.size() / 16);
  auto points = vtkSmartPointer<vtkPoints>::New(); points->SetDataTypeToFloat();
  auto vertices = vtkSmartPointer<vtkCellArray>::New();
  for (int offset = 0; offset < binary.size(); offset += 16) {
    std::array<float, 4> value;
    for (int column = 0; column < 4; ++column) {
      const quint32 bits = qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(binary.constData() + offset + column * 4));
      std::memcpy(&value[column], &bits, sizeof(float));
    }
    if (!std::all_of(value.begin(), value.end(), [](float v) { return std::isfinite(v); })) continue;
    const vtkIdType index = points->InsertNextPoint(value[0], value[1], value[2]);
    vertices->InsertNextCell(1, &index);
    values_.push_back(value);
  }
  cloud_->SetPoints(points); cloud_->SetVerts(vertices);
  updateColors(); cloud_->Modified();
  if (!haveCloud_ && !values_.empty()) {
    haveCloud_ = true;
    if (!follow_ || !havePose_) fitMap();
  }
  render();
}

void CloudView::updateColors() {
  auto colors = vtkSmartPointer<vtkUnsignedCharArray>::New();
  colors->SetNumberOfComponents(3); colors->SetName("preview_rgb");
  float minimum = 0, maximum = 1;
  if (!values_.empty()) {
    const int column = colorMode_ == 1 ? 3 : 2;
    minimum = maximum = values_.front()[column];
    for (const auto &point : values_) { minimum = std::min(minimum, point[column]); maximum = std::max(maximum, point[column]); }
  }
  for (const auto &point : values_) {
    const float normalized = std::clamp((point[colorMode_ == 1 ? 3 : 2] - minimum) / std::max(0.001f, maximum - minimum), 0.0f, 1.0f);
    const QColor color = colorMode_ == 2 ? QColor(68, 191, 237) : QColor::fromHsvF(0.62 - normalized * 0.56, 0.72, 0.96);
    const unsigned char rgb[]{static_cast<unsigned char>(color.red()), static_cast<unsigned char>(color.green()), static_cast<unsigned char>(color.blue())};
    colors->InsertNextTypedTuple(rgb);
  }
  cloud_->GetPointData()->SetScalars(colors);
}

void CloudView::setPose(const QJsonArray &pose) {
  if (pose.size() != 7) return;
  const std::array<double, 3> position{{pose[0].toDouble(), pose[1].toDouble(), pose[2].toDouble()}};
  auto *camera = renderer_->GetActiveCamera();
  if (follow_) {
    double eye[3], focal[3]; camera->GetPosition(eye); camera->GetFocalPoint(focal);
    for (int i = 0; i < 3; ++i) {
      const double delta = position[i] - (havePose_ ? lastPose_[i] : focal[i]);
      eye[i] += delta; focal[i] += delta;
    }
    camera->SetPosition(eye); camera->SetFocalPoint(focal);
  }
  lastPose_ = position; havePose_ = true;
  auto count = pathPoints_->GetNumberOfPoints();
  bool moved = count == 0;
  if (count > 0) {
    double last[3]; pathPoints_->GetPoint(count-1,last);
    double distance = 0;
    for (int i=0;i<3;++i) distance += (last[i]-position[i])*(last[i]-position[i]);
    moved = distance > 0.0001;
  }
  if (moved) {
    if (count >= 12000) {
      for (vtkIdType i=0;i<6000;++i) { double p[3]; pathPoints_->GetPoint(i*2,p); pathPoints_->SetPoint(i,p); }
      pathPoints_->SetNumberOfPoints(6000);
    }
    pathPoints_->InsertNextPoint(position.data());
  }
  auto lines = vtkSmartPointer<vtkCellArray>::New();
  if (pathPoints_->GetNumberOfPoints() > 1) {
    lines->InsertNextCell(pathPoints_->GetNumberOfPoints());
    for (vtkIdType i = 0; i < pathPoints_->GetNumberOfPoints(); ++i) lines->InsertCellPoint(i);
  }
  path_->SetLines(lines); pathPoints_->Modified(); path_->Modified();
  double x = pose[3].toDouble(), y = pose[4].toDouble(), z = pose[5].toDouble(), w = pose[6].toDouble();
  const double norm = std::sqrt(x*x + y*y + z*z + w*w);
  if (norm > 1e-8) {
    x /= norm; y /= norm; z /= norm; w /= norm;
    auto matrix = vtkSmartPointer<vtkMatrix4x4>::New(); matrix->Identity();
    const double rotation[3][3]{{1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)},
                              {2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)},
                              {2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)}};
    for (int row=0; row<3; ++row) { for (int column=0; column<3; ++column) matrix->SetElement(row,column,rotation[row][column]); matrix->SetElement(row,3,position[row]); }
    body_->SetUserMatrix(matrix);
  }
  renderer_->ResetCameraClippingRange(); render();
}

void CloudView::resetScene() {
  values_.clear(); cloud_->Initialize(); pathPoints_->Reset(); path_->Initialize(); path_->SetPoints(pathPoints_);
  havePose_ = haveCloud_ = false; body_->SetUserMatrix(nullptr); render();
}
void CloudView::fitMap() {
  if (!values_.empty()) { double bounds[6]; cloud_->GetBounds(bounds); renderer_->ResetCamera(bounds); }
  renderer_->ResetCameraClippingRange(); render();
}
void CloudView::topView() {
  auto *camera = renderer_->GetActiveCamera(); double focal[3]; camera->GetFocalPoint(focal);
  const double distance = std::max(10.0, camera->GetDistance());
  camera->SetPosition(focal[0], focal[1], focal[2] + distance); camera->SetViewUp(0, 1, 0); render();
}
void CloudView::setFollow(bool follow) { follow_ = follow; if (follow && havePose_) {
  auto *camera = renderer_->GetActiveCamera(); double eye[3], focal[3]; camera->GetPosition(eye); camera->GetFocalPoint(focal);
  for (int i=0; i<3; ++i) eye[i] += lastPose_[i] - focal[i];
  camera->SetPosition(eye); camera->SetFocalPoint(lastPose_.data()); render();
} }
void CloudView::setColorMode(int mode) { colorMode_ = mode; updateColors(); render(); }
void CloudView::render() { if (isVisible()) window_->Render(); }
