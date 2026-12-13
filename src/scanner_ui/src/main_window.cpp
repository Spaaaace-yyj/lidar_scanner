#include "scanner_ui/main_window.hpp"
#include "scanner_ui/client.hpp"
#include "scanner_ui/cloud_view.hpp"
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QInputDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QMap>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPixmap>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QTabWidget>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>
#include <cmath>

namespace {
QString phaseName(const QString &state) {
  const QMap<QString, QString> labels{{"idle", "待机"}, {"ready", "准备就绪"}, {"starting", "准备录制"},
    {"initializing", "初始化中 · 请保持静止"}, {"scanning", "正在建图"}, {"finalizing", "正在保存，请勿断电"},
    {"viewing", "项目查看"}, {"replaying", "项目回放"}, {"error", "采集已中断"}};
  return labels.value(state, state);
}
QString projectState(const QString &state) {
  return QMap<QString, QString>{{"draft", "未开始"}, {"starting", "准备中"}, {"recording", "采集中"},
    {"finalizing", "保存中"}, {"completed", "已完成"}, {"interrupted", "已中断 · 数据已保留"}}.value(state, state);
}
QString clockText(double seconds) {
  const auto value = static_cast<int>(seconds);
  return QString("%1:%2:%3").arg(value / 3600, 2, 10, QChar('0'))
    .arg((value / 60) % 60, 2, 10, QChar('0')).arg(value % 60, 2, 10, QChar('0'));
}
QPushButton *button(const QString &text, const QString &name, QWidget *parent = nullptr) {
  auto *result = new QPushButton(text, parent); result->setObjectName(name); result->setCursor(Qt::PointingHandCursor); return result;
}
QLabel *metricCard(QHBoxLayout *layout, const QString &title) {
  auto *frame = new QFrame; frame->setObjectName("metricCard");
  auto *column = new QVBoxLayout(frame); column->setContentsMargins(15, 10, 15, 10);
  auto *label = new QLabel(title); label->setObjectName("muted");
  auto *value = new QLabel("—"); value->setObjectName("metricValue");
  column->addWidget(label); column->addWidget(value); layout->addWidget(frame, 1); return value;
}
}

MainWindow::MainWindow(QString socketPath, bool demo, QWidget *parent)
  : QMainWindow(parent), client_(new ScannerClient(std::move(socketPath), this)), demo_(demo) {
  setWindowTitle(demo ? "Lidar Scanner · 演示模式" : "Lidar Scanner · 手持建图工作台");
  resize(1440, 900); setMinimumSize(1120, 720);
  buildUi();
  connect(client_, &ScannerClient::eventReceived, this, &MainWindow::handleEvent);
  connect(client_, &ScannerClient::requestFailed, this, &MainWindow::showError);
  connect(client_, &ScannerClient::connectedToBackend, this, [this] {
    client_->call("status", {}, [this](const auto &value) {
      if (value.toObject()["control_mode"].toString()=="mobile") {
        closing_=true;
        QMessageBox::warning(this,"模式占用","当前是手机控制模式。请先停止手机控制服务，再使用 Qt 模式。");
        qApp->quit();
        return;
      }
      refreshProjects();
      client_->call("settings.get", {}, [this](const auto &item) { settings_ = item.toObject(); });
      updateStatus(value.toObject());
      const auto id = status_["selected_project"].toString();
      if (!id.isEmpty()) client_->call("project.info", {{"id", id}}, [this](const auto &item) { updateProject(item.toObject()); });
    });
  });
  connect(client_, &ScannerClient::disconnectedFromBackend, this, [this] {
    connection_->setText("后台服务重连中");
    if (closing_) { QTimer::singleShot(0, qApp, [this] { qApp->exit(smoke_ && !smokePassed_ ? 2 : 0); }); return; }
    banner_->setText("后台连接中断，正在重新连接。采集期间请勿直接断电。"); banner_->show();
    updateStatus(status_);
  });
  client_->start();
  QTimer::singleShot(12000,this,[this] {
    if (!client_->connected()) showError("后台服务未能连接。请关闭并重新打开软件；如仍失败，请检查 ~/.local/share/lidar_scanner/logs/backend.log 或联系部署人员。");
  });
}

void MainWindow::buildUi() {
  setStyleSheet(R"(
    QMainWindow, QWidget { background: #0c1422; color: #d9e5f1; font-family: "Noto Sans CJK SC", "Noto Sans", sans-serif; font-size: 13px; }
    QLabel, QCheckBox { background: transparent; }
    QFrame#sidebar { background: #111d2e; border-right: 1px solid #243247; }
    QLabel#brand { color: #f5f9ff; font-size: 22px; font-weight: 700; letter-spacing: 2px; }
    QLabel#muted { color: #8194aa; font-size: 11px; }
    QLabel#title { color: #eff6ff; font-size: 18px; font-weight: 600; }
    QLabel#badge { color: #62d3ff; background: #173048; border-radius: 10px; padding: 5px 12px; }
    QLabel#banner { color: #f2cd85; background: #382f20; border: 1px solid #65502f; border-radius: 6px; padding: 9px; }
    QFrame#metricCard { background: #152235; border: 1px solid #213249; border-radius: 8px; }
    QLabel#metricValue { color: #f0f7ff; font-size: 23px; font-weight: 500; }
    QPushButton { background: #19283c; border: 1px solid #2e425c; border-radius: 6px; padding: 8px 13px; color: #dce8f5; }
    QPushButton:hover { background: #243a55; border-color: #45749a; }
    QPushButton:pressed { background: #102237; }
    QPushButton:disabled { color: #52667b; background: #111d2c; border-color: #223146; }
    QPushButton#primary, QPushButton#newProject { background: #2689d5; color: white; border-color: #2689d5; font-weight: 600; }
    QPushButton#primary:hover, QPushButton#newProject:hover { background: #35a2ec; }
    QPushButton#primary:disabled, QPushButton#newProject:disabled { color: #52667b; background: #111d2c; border-color: #223146; }
    QPushButton#stopScan { background: #462833; color: #ffb8b8; border-color: #704050; }
    QListWidget { background: transparent; border: none; outline: none; }
    QListWidget::item { border-radius: 7px; padding: 8px; margin: 3px 0; color: #9eb0c4; }
    QListWidget::item:selected { background: #1d3854; color: #eff8ff; }
    QListWidget::item:hover { background: #1a2b42; }
    QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox { background: #142236; border: 1px solid #30445e; border-radius: 5px; padding: 6px; selection-background-color: #287eb7; }
    QComboBox::drop-down { border: none; width: 22px; }
    QComboBox QAbstractItemView { background: #182b42; selection-background-color: #275178; }
    QSlider::groove:horizontal { height: 5px; border-radius: 2px; background: #24374c; }
    QSlider::sub-page:horizontal { background: #369fe1; border-radius: 2px; }
    QSlider::handle:horizontal { width: 13px; margin: -5px 0; border-radius: 6px; background: #bdeaff; }
    QPlainTextEdit { background: #09111d; color: #91abc1; border: none; font-family: monospace; font-size: 11px; }
    QDialog { background: #111e30; }
    QMenu { background: #15263b; border: 1px solid #31455e; padding: 5px; }
    QMenu::item { padding: 7px 20px; } QMenu::item:selected { background: #244a6b; }
    QDockWidget { color: #a5bbcf; }
    QCheckBox { spacing: 7px; } QCheckBox::indicator { width: 15px; height: 15px; }
  )");
  auto *root = new QWidget; setCentralWidget(root);
  auto *horizontal = new QHBoxLayout(root); horizontal->setContentsMargins(0,0,0,0); horizontal->setSpacing(0);
  auto *sidebar = new QFrame; sidebar->setObjectName("sidebar"); sidebar->setFixedWidth(278);
  auto *side = new QVBoxLayout(sidebar); side->setContentsMargins(18,24,18,18); side->setSpacing(14);
  auto *brand = new QLabel("LIDAR SCANNER"); brand->setObjectName("brand");
  side->addWidget(brand); auto *subtitle = new QLabel("手持建图工作台  /  0.1"); subtitle->setObjectName("muted"); side->addWidget(subtitle);
  if (demo_) { auto *demo = new QLabel("演示模式 · 仅使用合成数据"); demo->setStyleSheet("color:#efbd73; padding:5px 0;"); side->addWidget(demo); }
  auto *create = button("＋  新建扫描项目", "newProject"); side->addWidget(create);
  connect(create, &QPushButton::clicked, this, &MainWindow::createProject);
  auto *row = new QHBoxLayout; auto *caption = new QLabel("项目空间"); caption->setObjectName("muted"); row->addWidget(caption); row->addStretch();
  auto *refresh = button("刷新", "refreshProjects"); row->addWidget(refresh); side->addLayout(row);
  connect(refresh, &QPushButton::clicked, this, &MainWindow::refreshProjects);
  projects_ = new QListWidget; projects_->setObjectName("projectList"); projects_->setContextMenuPolicy(Qt::CustomContextMenu);
  side->addWidget(projects_, 1);
  connect(projects_, &QListWidget::itemClicked, this, [this] { openSelectedProject(); });
  connect(projects_, &QListWidget::customContextMenuRequested, this, [this](const QPoint &position) {
    auto *item = projects_->itemAt(position); if (!item) return; projects_->setCurrentItem(item);
    QMenu menu; auto *rename = menu.addAction("重命名项目"); auto *exportProject = menu.addAction("导出完整工程…");
    auto *folder = menu.addAction("在文件管理器中打开"); menu.addSeparator(); auto *trash = menu.addAction("移入回收站");
    auto *choice = menu.exec(projects_->viewport()->mapToGlobal(position)); const auto id = selectedListId();
    if (choice == rename) {
      bool ok = false; const auto name = QInputDialog::getText(this,"重命名项目","项目名称",QLineEdit::Normal,item->text().section('\n',0,0),&ok);
      if (ok) client_->call("project.rename",{{"id",id},{"name",name}},[this](const auto &) { refreshProjects(); });
    } else if (choice == exportProject) {
      const auto destination = QFileDialog::getExistingDirectory(this,"导出到目录");
      if (!destination.isEmpty()) client_->call("project.export",{{"id",id},{"destination",destination}});
    } else if (choice == folder) {
      for (const auto &value : projectList_) if (value.toObject()["id"].toString()==id) QDesktopServices::openUrl(QUrl::fromLocalFile(value.toObject()["path"].toString()));
    } else if (choice == trash && QMessageBox::question(this,"移入回收站","项目会移到项目目录的 .trash 中，可以手动恢复。继续吗？")==QMessageBox::Yes) {
      client_->call("project.trash",{{"id",id}},[this](const auto &) { refreshProjects(); project_={}; updateStatus(status_); });
    }
  });
  auto *openExternal = button("打开外部 PCD…", "externalPcd"); side->addWidget(openExternal);
  connect(openExternal,&QPushButton::clicked,this,[this] {
    const auto path=QFileDialog::getOpenFileName(this,"打开点云文件",{},"点云文件 (*.pcd)");
    if (!path.isEmpty()) client_->call("pcd.open",{{"path",path}});
  });
  exportNavigation_=button("导出导航地图…", "exportNavigation"); side->addWidget(exportNavigation_);
  connect(exportNavigation_,&QPushButton::clicked,this,&MainWindow::exportNavigation);
  processPcd_=button("点云整理与地面校正…", "processPcd"); side->addWidget(processPcd_);
  connect(processPcd_,&QPushButton::clicked,this,&MainWindow::processPcd);
  cancelProcessing_=button("取消离线点云处理", "cancelProcessing"); side->addWidget(cancelProcessing_);
  connect(cancelProcessing_,&QPushButton::clicked,this,[this]{client_->call("pcd.process.cancel");});
  auto *settings = button("设备与存储设置", "settings"); side->addWidget(settings);
  connect(settings,&QPushButton::clicked,this,&MainWindow::settings);
  horizontal->addWidget(sidebar);

  auto *content = new QWidget; auto *body = new QVBoxLayout(content); body->setContentsMargins(22,20,22,16); body->setSpacing(12);
  auto *heading = new QHBoxLayout; auto *title = new QLabel("扫描工作区"); title->setObjectName("title"); heading->addWidget(title); heading->addStretch();
  connection_ = new QLabel("正在连接后台服务"); connection_->setObjectName("badge"); heading->addWidget(connection_); body->addLayout(heading);
  auto *controls = new QHBoxLayout;
  startDriver_=button("连接雷达","startDriver"); stopDriver_=button("停止雷达","stopDriver"); restartDriver_=button("重启雷达","restartDriver");
  startScan_=button("开始建图","primary"); stopScan_=button("结束并保存","stopScan");
  for (auto *item : {startDriver_,stopDriver_,restartDriver_}) controls->addWidget(item);
  controls->addStretch(); controls->addWidget(startScan_); controls->addWidget(stopScan_); body->addLayout(controls);
  connect(startDriver_,&QPushButton::clicked,this,[this] { client_->call("driver.start"); });
  connect(stopDriver_,&QPushButton::clicked,this,[this] { client_->call("driver.stop"); });
  connect(restartDriver_,&QPushButton::clicked,this,[this] {
    if (!status_["active_project"].toString().isEmpty() && QMessageBox::question(this,"重启雷达","重启会结束当前项目并保存已有数据。之后需要新建项目扫描。继续吗？")!=QMessageBox::Yes) return;
    client_->call("driver.restart");
  });
  connect(startScan_,&QPushButton::clicked,this,[this] { client_->call("scan.start"); });
  connect(stopScan_,&QPushButton::clicked,this,[this] { client_->call("scan.stop"); });
  banner_=new QLabel; banner_->setObjectName("banner"); banner_->setWordWrap(true); banner_->hide(); body->addWidget(banner_);
  auto *metrics = new QHBoxLayout; metrics->setSpacing(9);
  lidarRate_=metricCard(metrics,"雷达 / Hz"); imuRate_=metricCard(metrics,"IMU / Hz"); points_=metricCard(metrics,"采集点数");
  duration_=metricCard(metrics,"采集时间"); disk_=metricCard(metrics,"可用存储 / GiB"); body->addLayout(metrics);
  auto *viewControls = new QHBoxLayout;
  phase_=new QLabel("待机"); phase_->setObjectName("muted"); viewControls->addWidget(phase_); viewControls->addStretch();
  pickedPointLabel_=new QLabel("Ctrl＋左键：拾取地面坐标"); pickedPointLabel_->setObjectName("muted"); viewControls->addWidget(pickedPointLabel_);
  auto *follow = new QCheckBox("跟随里程计"); follow->setChecked(true); viewControls->addWidget(follow);
  auto *colors = new QComboBox; colors->addItems({"高度着色","强度着色","单色"}); viewControls->addWidget(colors);
  auto *fit=button("适应地图","fitMap"); auto *top=button("俯视","topView"); viewControls->addWidget(fit); viewControls->addWidget(top); body->addLayout(viewControls);
  view_=new CloudView; body->addWidget(view_,1);
  connect(view_,&CloudView::pointPicked,this,[this](const QJsonArray &point){
    pickedPoint_=point; pickedPcdPath_=currentPcdPath_;
    pickedPointLabel_->setText(QString("拾取 X %1  Y %2  Z %3 m").arg(point[0].toDouble(),0,'f',3).arg(point[1].toDouble(),0,'f',3).arg(point[2].toDouble(),0,'f',3));
  });
  connect(follow,&QCheckBox::toggled,view_,&CloudView::setFollow);
  connect(colors,qOverload<int>(&QComboBox::currentIndexChanged),view_,&CloudView::setColorMode);
  connect(fit,&QPushButton::clicked,view_,&CloudView::fitMap); connect(top,&QPushButton::clicked,view_,&CloudView::topView);
  auto *hint=new QLabel("左键旋转 · 中键平移 · 滚轮缩放 · 关闭跟随后可自由查看"); hint->setObjectName("muted"); body->addWidget(hint);
  auto *projectRow=new QHBoxLayout; projectTitle_=new QLabel("新建项目开始扫描，或从左侧打开已有项目"); projectTitle_->setObjectName("title"); projectRow->addWidget(projectTitle_,1);
  replay_=button("回放项目","openReplay"); projectRow->addWidget(replay_); body->addLayout(projectRow);
  projectInfo_=new QLabel; projectInfo_->setWordWrap(true); projectInfo_->setObjectName("muted"); body->addWidget(projectInfo_);
  auto *fileRow=new QHBoxLayout; pcdFiles_=new QComboBox; pcdFiles_->setMinimumWidth(240); fileRow->addWidget(pcdFiles_,1);
  openPcd_=button("查看 PCD","openPcd"); fileRow->addWidget(openPcd_); body->addLayout(fileRow);
  connect(openPcd_,&QPushButton::clicked,this,[this] {
    const auto path=pcdFiles_->currentData().toString(); if (!path.isEmpty()) client_->call("pcd.open",{{"path",path}});
  });
  connect(replay_,&QPushButton::clicked,this,[this] { if (!project_.isEmpty()) client_->call("replay.open",{{"id",project_["id"]}}); });
  auto *playback = new QHBoxLayout; play_=button("播放","playPause"); playback->addWidget(play_);
  speed_=new QComboBox; speed_->addItems({"0.25×","0.5×","1×","2×","4×"}); speed_->setCurrentIndex(2); playback->addWidget(speed_);
  slider_=new QSlider(Qt::Horizontal); slider_->setRange(0,10000); slider_->setObjectName("replayTimeline"); playback->addWidget(slider_,1);
  timeline_=new QLabel("00:00:00 / 00:00:00"); timeline_->setObjectName("muted"); playback->addWidget(timeline_); body->addLayout(playback);
  connect(play_,&QPushButton::clicked,this,[this] { client_->call(replayState_["playing"].toBool()?"replay.pause":"replay.play"); });
  connect(speed_,qOverload<int>(&QComboBox::currentIndexChanged),this,[this](int index) {
    const double rates[]{.25,.5,1,2,4}; if (status_["state"].toString()=="replaying") client_->call("replay.speed",{{"speed",rates[index]}});
  });
  connect(slider_,&QSlider::sliderReleased,this,[this] { client_->call("replay.seek",{{"position",replayState_["duration"].toDouble()*slider_->value()/10000.0}}); });
  horizontal->addWidget(content,1);
  auto *dock = new QDockWidget("运行日志",this); logs_=new QPlainTextEdit; logs_->setReadOnly(true); logs_->setMaximumBlockCount(1200); dock->setWidget(logs_);
  addDockWidget(Qt::BottomDockWidgetArea,dock); dock->hide();
  auto *logButton=button("查看运行日志","logs"); side->addWidget(logButton);
  connect(logButton,&QPushButton::clicked,this,[dock] { dock->setVisible(!dock->isVisible()); });
  if (demo_) { auto *disconnect=button("演示：模拟断联","demoFault"); side->addWidget(disconnect); connect(disconnect,&QPushButton::clicked,this,[this] { client_->call("demo.disconnect"); }); }
  updateStatus({});
}

void MainWindow::handleEvent(const QString &event,const QJsonValue &data) {
  const auto object=data.toObject();
  if (event=="status") updateStatus(object);
  else if (event=="projects") updateProjects(data.toArray());
  else if (event=="project") updateProject(object);
  else if (event=="cloud") view_->setCloud(QByteArray::fromBase64(object["xyzi"].toString().toLatin1()));
  else if (event=="pose") view_->setPose(object["pose"].toArray());
  else if (event=="view.reset") {
    view_->resetScene(); pickedPoint_={}; currentPcdPath_.clear(); pickedPcdPath_.clear(); pickedPointLabel_->setText("Ctrl＋左键：拾取地面坐标");
  }
  else if (event=="error") showError(object["message"].toString());
  else if (event=="log") logs_->appendPlainText(object["time"].toString()+" ["+object["source"].toString()+"] "+object["text"].toString());
  else if (event=="exported") { banner_->setText("工程已导出到："+object["path"].toString()); banner_->show(); }
  else if (event=="navigation.exported") { navigationResult_=object; showNavigationResult(object); }
  else if (event=="pcd.processed") { processingResult_=object; showProcessingResult(object); }
  else if (event=="pcd.processing_cancelled") { banner_->setText(object["message"].toString()); banner_->show(); }
  else if (event=="pcd.loaded") {
    pcdLoaded_=true;
    currentPcdPath_=object["path"].toString();
    projectInfo_->setText(QString("%1  ·  总点数 %2  ·  预览 %3 点").arg(object["path"].toString())
                         .arg(object["total_points"].toDouble(),0,'f',0).arg(object["preview_points"].toInt()));
    view_->fitMap();
  } else if (event=="replay") {
    replayState_=object;
    play_->setText(object["playing"].toBool()?"暂停":"播放");
    const double length=object["duration"].toDouble();
    if (!slider_->isSliderDown()) slider_->setValue(length>0?static_cast<int>(object["position"].toDouble()/length*10000):0);
    timeline_->setText(object["rebuilding"].toBool()?"正在定位并重建预览…":clockText(object["position"].toDouble())+" / "+clockText(length));
  }
}

void MainWindow::updateStatus(const QJsonObject &value) {
  status_=value;
  const bool available=client_->connected();
  const bool busy=!value["operation"].toString().isEmpty();
  const bool active=!value["active_project"].toString().isEmpty();
  const bool running=value["driver_running"].toBool();
  if (active) projectInfo_->setText(phaseName(value["state"].toString())+"  ·  "+project_["path"].toString());
  connection_->setText(!available?"后台服务连接中":value["connected"].toBool()?"● 雷达与 IMU 已连接":running?"等待雷达数据":"雷达未启动");
  const QMap<QString,QString> operations{{"driver_start","连接雷达"},{"driver_stop","停止雷达"},
    {"driver_restart","重启雷达"},{"scan_start","准备建图"},{"scan_stop","保存项目"},
    {"fault_save","保存故障前数据"},{"export","导出项目"},{"load_pcd","读取点云"},
    {"open_replay","打开回放"},{"shutdown","保存并退出"},{"navigation_export","导出导航地图"},
    {"pcd_process","点云整理与地面校正"}};
  phase_->setText(phaseName(value["state"].toString())+(busy?"  /  "+operations.value(value["operation"].toString(),"处理中"):QString()));
  startDriver_->setEnabled(available&&!busy&&!running);
  stopDriver_->setEnabled(available&&!busy&&running&&!active);
  restartDriver_->setEnabled(available&&!busy);
  startScan_->setEnabled(available&&!busy&&!active&&value["connected"].toBool()&&project_["status"].toString()=="draft");
  stopScan_->setEnabled(available&&active&&value["state"].toString()!="finalizing");
  projects_->setEnabled(available&&!active&&!busy);
  replay_->setEnabled(available&&!active&&!busy&&project_["has_replay"].toBool());
  openPcd_->setEnabled(available&&!active&&!busy&&pcdFiles_->count()>0);
  exportNavigation_->setEnabled(available&&!active&&!busy);
  processPcd_->setEnabled(available&&!active&&!busy);
  cancelProcessing_->setVisible(value["operation"].toString()=="pcd_process");
  cancelProcessing_->setEnabled(available&&value["operation"].toString()=="pcd_process");
  const bool replay=value["state"].toString()=="replaying";
  for (QWidget *widget : QList<QWidget *>{play_,speed_,slider_}) widget->setEnabled(available&&replay&&!busy);
  lidarRate_->setText(QString::number(value["rates"].toObject()["lidar_hz"].toDouble(),'f',1));
  imuRate_->setText(QString::number(value["rates"].toObject()["imu_hz"].toDouble(),'f',0));
  points_->setText(QString::number(active?value["point_count"].toDouble():project_["point_count"].toDouble(),'f',0));
  duration_->setText(clockText(active?value["duration"].toDouble():project_["duration"].toDouble()));
  disk_->setText(QString::number(value["free_bytes"].toDouble()/(1024.0*1024*1024),'f',1));
  if (!value["processing_progress"].toString().isEmpty()) { banner_->setText(value["processing_progress"].toString()); banner_->show(); }
  else if (!value["navigation_progress"].toString().isEmpty()) { banner_->setText(value["navigation_progress"].toString()); banner_->show(); }
  else if (!value["error"].toString().isEmpty()) { banner_->setText(value["error"].toString()); banner_->show(); }
  else if (!value["ros_error"].toString().isEmpty()) { banner_->setText(value["ros_error"].toString()); banner_->show(); }
  else if (available) banner_->hide();
}

void MainWindow::updateProjects(const QJsonArray &values) {
  projectList_=values;
  const auto selected=status_["selected_project"].toString();
  projects_->clear();
  for (const auto &value : values) {
    const auto object=value.toObject();
    auto *item=new QListWidgetItem(object["name"].toString()+"\n"+projectState(object["status"].toString()),projects_);
    item->setData(Qt::UserRole,object["id"]); item->setSizeHint(QSize(230,66));
    item->setToolTip(object["path"].toString());
    if (object["id"].toString()==selected) projects_->setCurrentItem(item);
  }
}

void MainWindow::updateProject(const QJsonObject &value) {
  project_=value; projectTitle_->setText(value["name"].toString());
  projectInfo_->setText(projectState(value["status"].toString())+"  ·  "+value["path"].toString());
  pcdFiles_->clear();
  for (const auto &value : value["pcd_files"].toArray()) { const auto item=value.toObject(); pcdFiles_->addItem(item["name"].toString(),item["path"]); }
  updateStatus(status_);
}
void MainWindow::refreshProjects() { client_->call("projects.list",{},[this](const auto &value) { updateProjects(value.toArray()); }); }
QString MainWindow::selectedListId() const { return projects_->currentItem()?projects_->currentItem()->data(Qt::UserRole).toString():QString(); }
void MainWindow::openSelectedProject() {
  const auto id=selectedListId(); if (id.isEmpty()) return;
  client_->call("project.open",{{"id",id}},[this](const auto &value) {
    const auto files=value.toObject()["pcd_files"].toArray();
    if (!files.isEmpty()) client_->call("pcd.open",{{"path",files.first().toObject()["path"]}});
  });
}
void MainWindow::createProject() {
  bool ok=false;
  const auto name=QInputDialog::getText(this,"新建扫描项目","项目名称",QLineEdit::Normal,
    QDateTime::currentDateTime().toString("yyyy-MM-dd 扫描"),&ok);
  if (ok) client_->call("project.create",{{"name",name}});
}

void MainWindow::processPcd() {
  QDialog dialog(this); dialog.setObjectName("processingDialog"); dialog.setWindowTitle("点云整理与地面校正"); dialog.resize(760,720);
  auto *layout=new QVBoxLayout(&dialog);
  auto *intro=new QLabel("完整 PCD → 体素平均 → 离群过滤 → 可选表面收薄 → 选定地面平面校正。结果另存，原项目保留。");
  intro->setWordWrap(true); layout->addWidget(intro);
  auto *scroll=new QScrollArea; scroll->setWidgetResizable(true); scroll->setFrameShape(QFrame::NoFrame);
  auto *panel=new QWidget; auto *form=new QFormLayout(panel); form->setSpacing(12); scroll->setWidget(panel); layout->addWidget(scroll,1);
  auto number=[](double low,double high,double value,double step=0.01,int decimals=3) {
    auto *spin=new QDoubleSpinBox; spin->setRange(low,high); spin->setDecimals(decimals); spin->setSingleStep(step); spin->setValue(value); return spin;
  };
  const auto current=status_["pcd_path"].toString();
  auto *source=new QLineEdit(current.isEmpty()?pcdFiles_->currentData().toString():current); source->setObjectName("processingInput");
  const auto name="clean_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz");
  const bool completedProject=project_["status"].toString()=="completed" || project_["status"].toString()=="interrupted";
  auto *output=new QLineEdit((completedProject?project_["path"].toString()+"/processing":QDir::homePath()+"/LidarScannerProcessedMaps")+"/"+name);
  auto *inputRow=new QHBoxLayout; inputRow->addWidget(source,1); auto *browseInput=button("选择 PCD","processingBrowseInput"); inputRow->addWidget(browseInput);
  auto *outputRow=new QHBoxLayout; outputRow->addWidget(output,1); auto *browseOutput=button("选择父目录","processingBrowseOutput"); outputRow->addWidget(browseOutput);
  connect(browseInput,&QPushButton::clicked,&dialog,[this,source] {
    const auto path=QFileDialog::getOpenFileName(this,"选择完整点云",source->text(),"点云文件 (*.pcd)"); if (!path.isEmpty()) source->setText(path);
  });
  connect(browseOutput,&QPushButton::clicked,&dialog,[this,output,name] {
    const auto path=QFileDialog::getExistingDirectory(this,"选择结果父目录",QFileInfo(output->text()).absolutePath()); if (!path.isEmpty()) output->setText(path+"/"+name);
  });
  const bool hasPicked=pickedPoint_.size()==3 && !pickedPcdPath_.isEmpty() && QFileInfo(pickedPcdPath_).canonicalFilePath()==QFileInfo(source->text()).canonicalFilePath();
  auto *voxel=number(.5,50.,2.,.5,2); voxel->setObjectName("processingVoxelCm");
  auto *outliers=new QCheckBox("过滤孤立噪声点"); outliers->setChecked(true);
  auto *ratio=number(.5,10.,2.,.1,2); auto *meanK=new QSpinBox; meanK->setRange(4,128); meanK->setValue(20);
  auto *smoothing=new QCheckBox("温和收薄局部平面（不合并建图重影）"); smoothing->setChecked(true);
  auto *strength=number(.05,1.,.5,.05,2); auto *smoothRadius=number(3,100,18.,1,1); auto *maximumMove=number(.1,5.,2.,.1,2);
  auto *level=new QCheckBox("拟合已拾取地面，将整张点云校正到 Z=0"); level->setObjectName("processingLevelGround"); level->setChecked(hasPicked); level->setEnabled(hasPicked);
  auto *seed=new QLabel; seed->setWordWrap(true);
  auto updateSeed=[this,source,level,seed] {
    const bool valid=pickedPoint_.size()==3 && !pickedPcdPath_.isEmpty() && QFileInfo(pickedPcdPath_).canonicalFilePath()==QFileInfo(source->text()).canonicalFilePath();
    level->setEnabled(valid);
    if (!valid) level->setChecked(false);
    seed->setText(valid?QString("原图拾取点：(%1, %2, %3) m").arg(pickedPoint_[0].toDouble(),0,'f',3).arg(pickedPoint_[1].toDouble(),0,'f',3).arg(pickedPoint_[2].toDouble(),0,'f',3):"未拾取该文件的地面。先关闭窗口，在三维地面上 Ctrl＋左键拾取；当前可仅降采样和滤波。");
  };
  updateSeed(); connect(source,&QLineEdit::textChanged,&dialog,[updateSeed](const QString &){updateSeed();});
  auto *radius=number(.3,20.,2.,.1); auto *distance=number(.3,15.,3.,.5,2); auto *tilt=number(1,60,45,1,1);
  for (auto *widget : {static_cast<QWidget*>(radius),static_cast<QWidget*>(distance),static_cast<QWidget*>(tilt)}) {
    widget->setEnabled(level->isChecked()); connect(level,&QCheckBox::toggled,widget,&QWidget::setEnabled);
  }
  connect(outliers,&QCheckBox::toggled,ratio,&QWidget::setEnabled); connect(outliers,&QCheckBox::toggled,meanK,&QWidget::setEnabled);
  for (auto *widget : {strength,smoothRadius,maximumMove}) connect(smoothing,&QCheckBox::toggled,widget,&QWidget::setEnabled);
  form->addRow("完整输入点云",inputRow); form->addRow("新的结果目录",outputRow);
  form->addRow("体素边长 / cm",voxel); form->addRow(outliers); form->addRow("邻域点数",meanK); form->addRow("离群标准差倍数",ratio);
  form->addRow(smoothing); form->addRow("收薄强度",strength); form->addRow("平滑邻域半径 / cm",smoothRadius); form->addRow("最大单点调整 / cm",maximumMove);
  form->addRow(level); form->addRow(seed); form->addRow("地面拟合半径 / m",radius); form->addRow("平面距离容差 / cm",distance); form->addRow("允许原图地面倾角 / °",tilt);
  auto *note=new QLabel("请选现实中平整、开阔的地面，避开墙脚、台阶和坡道转折。整图只做一次刚体旋转和平移，其他坡道保留相对坡度。收薄只处理局部平面并限制位移；建图重影需另行定位/轨迹优化。稀疏区域或细结构被误删时可关闭离群过滤或收薄。");
  note->setWordWrap(true); note->setObjectName("muted"); form->addRow(note);
  auto *buttons=new QDialogButtonBox(QDialogButtonBox::Save|QDialogButtonBox::Cancel); buttons->setObjectName("processingButtons");
  buttons->button(QDialogButtonBox::Save)->setText("处理并另存"); buttons->button(QDialogButtonBox::Cancel)->setText("取消"); layout->addWidget(buttons);
  connect(buttons,&QDialogButtonBox::accepted,&dialog,[&] {
    if (source->text().trimmed().isEmpty() || output->text().trimmed().isEmpty()) { QMessageBox::warning(&dialog,"缺少路径","请选择完整 PCD 和新的输出目录。"); return; }
    dialog.accept();
  });
  connect(buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
  if (dialog.exec()!=QDialog::Accepted) return;
  QJsonObject options{{"voxel_size",voxel->value()/100.},{"remove_outliers",outliers->isChecked()},
    {"mean_k",meanK->value()},{"std_ratio",ratio->value()},{"planar_smoothing",smoothing->isChecked()},
    {"smooth_strength",strength->value()},{"smooth_radius",smoothRadius->value()/100.},{"smooth_max_move",maximumMove->value()/100.},
    {"level_ground",level->isEnabled()&&level->isChecked()},{"ground_radius",radius->value()},{"plane_distance",distance->value()/100.},{"max_ground_tilt",tilt->value()}};
  if (level->isEnabled()&&level->isChecked()) options["seed"]=pickedPoint_;
  QJsonObject params{{"pcd",source->text().trimmed()},{"output",output->text().trimmed()},{"options",options}};
  if (project_["status"].toString()=="completed" || project_["status"].toString()=="interrupted") params["id"]=project_["id"];
  processingResult_={}; client_->call("pcd.process",params);
}

void MainWindow::showProcessingResult(const QJsonObject &result) {
  auto *dialog=new QDialog(this); dialog->setAttribute(Qt::WA_DeleteOnClose); dialog->setObjectName("processingResultDialog");
  dialog->setWindowTitle("点云处理完成"); dialog->resize(690,440); auto *layout=new QVBoxLayout(dialog);
  const auto stats=result["statistics"].toObject(), plane=result["ground_plane"].toObject();
  auto *summary=new QLabel(QString("原始 %1 点 → 体素平均 %2 点 → 最终 %3 点\n去除无效点 %4 · 离群点 %5 · 表面调整 %6 点\n用时 %7 s；当前三维视图显示处理结果。")
    .arg(stats["input_points"].toDouble(),0,'f',0).arg(stats["voxel_points"].toDouble(),0,'f',0).arg(stats["output_points"].toDouble(),0,'f',0)
    .arg(stats["invalid_points_removed"].toInt()).arg(stats["outlier_points_removed"].toInt()).arg(stats["smoothed_points"].toInt())
    .arg(result["elapsed_seconds"].toDouble(),0,'f',2));
  summary->setWordWrap(true); layout->addWidget(summary);
  auto *ground=new QLabel(plane.isEmpty()?"未执行地面旋转。可先查看滤波效果，再拾取地面重新处理。":
    QString("地面校正角 %1° · 拟合支撑 %2 点 · RMS 距离 %3 mm\n选定平面已对齐 Z=0；实际回波仍保留测量厚度，没有逐点压平。")
      .arg(plane["tilt_deg"].toDouble(),0,'f',2).arg(plane["inlier_points"].toInt()).arg(plane["rms_distance"].toDouble()*1000.,0,'f',2));
  ground->setWordWrap(true); layout->addWidget(ground);
  auto *detail=new QLabel(result["output"].toString()+"\n原始 PCD、录包、轨迹和项目回放保留原坐标。新结果可继续导出配套 GICP / PGM / YAML；导出时地面基准已接近 0，不要再次填写原图的负地面 Z。");
  detail->setWordWrap(true); detail->setTextInteractionFlags(Qt::TextSelectableByMouse); layout->addWidget(detail);
  auto *compare=new QHBoxLayout; auto *before=button("查看原图","processingBefore"); auto *after=button("查看处理后","processingAfter"); auto *patch=button("查看拟合地面片段","processingGroundPatch");
  compare->addWidget(before); compare->addWidget(after); compare->addWidget(patch); layout->addLayout(compare);
  connect(before,&QPushButton::clicked,this,[this,result]{client_->call("pcd.open",{{"path",result["input"]}});});
  connect(after,&QPushButton::clicked,this,[this,result]{client_->call("pcd.open",{{"path",result["pcd"]}});});
  patch->setEnabled(!plane.isEmpty()); connect(patch,&QPushButton::clicked,this,[this,result]{client_->call("pcd.open",{{"path",result["artifacts"].toObject()["ground_patch.pcd"]}});});
  auto *buttons=new QDialogButtonBox(QDialogButtonBox::Close); buttons->button(QDialogButtonBox::Close)->setText("关闭");
  auto *folder=buttons->addButton("打开结果目录",QDialogButtonBox::ActionRole); layout->addWidget(buttons);
  connect(folder,&QPushButton::clicked,this,[result]{QDesktopServices::openUrl(QUrl::fromLocalFile(result["output"].toString()));});
  connect(buttons,&QDialogButtonBox::rejected,dialog,&QDialog::close); dialog->show();
  if (smoke_) dialog->grab().save(QFileInfo(smokePath_).absolutePath()+"/ui-processing-result.png");
}

void MainWindow::exportNavigation() {
  QDialog dialog(this); dialog.setObjectName("navigationExportDialog");
  dialog.setWindowTitle("导出机器人导航地图"); dialog.resize(760,680);
  auto *layout=new QVBoxLayout(&dialog);
  auto *intro=new QLabel("目标：LCRM dev_new_urdf / lc_sentry2027。从完整 PCD 生成同一 map 坐标的 GICP 三维地图和 Nav2 二维地图。");
  intro->setWordWrap(true); layout->addWidget(intro);
  auto *tabs=new QTabWidget; layout->addWidget(tabs,1);
  auto *basic=new QWidget; auto *form=new QFormLayout(basic); form->setSpacing(12);
  auto *basicScroll=new QScrollArea; basicScroll->setWidgetResizable(true); basicScroll->setWidget(basic); basicScroll->setFrameShape(QFrame::NoFrame);
  tabs->addTab(basicScroll,"地图与地面");
  const auto current=status_["pcd_path"].toString();
  auto *source=new QLineEdit(current.isEmpty()?pcdFiles_->currentData().toString():current);
  source->setObjectName("navigationInput");
  const auto projectPath=project_["path"].toString();
  const auto exportName="navigation_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz");
  auto *output=new QLineEdit((projectPath.isEmpty()?QDir::homePath()+"/LidarScannerNavigationExports":projectPath+"/navigation")+"/"+exportName);
  output->setObjectName("navigationOutput");
  auto *inputRow=new QHBoxLayout; inputRow->addWidget(source,1); auto *browseInput=button("选择 PCD", "navigationBrowseInput"); inputRow->addWidget(browseInput);
  auto *outputRow=new QHBoxLayout; outputRow->addWidget(output,1); auto *browseOutput=button("选择父目录", "navigationBrowseOutput"); outputRow->addWidget(browseOutput);
  connect(browseInput,&QPushButton::clicked,&dialog,[this,source] {
    const auto path=QFileDialog::getOpenFileName(this,"选择完整点云地图",source->text(),"点云文件 (*.pcd)");
    if (!path.isEmpty()) source->setText(path);
  });
  connect(browseOutput,&QPushButton::clicked,&dialog,[this,output,exportName] {
    const auto path=QFileDialog::getExistingDirectory(this,"选择导出父目录",QFileInfo(output->text()).absolutePath());
    if (!path.isEmpty()) output->setText(path+"/"+exportName);
  });
  auto number=[](double low,double high,double value,double step=0.01,int decimals=3) {
    auto *spin=new QDoubleSpinBox; spin->setRange(low,high); spin->setDecimals(decimals); spin->setSingleStep(step); spin->setValue(value); return spin;
  };
  auto *resolution=number(.01,.5,.05); resolution->setObjectName("navigationResolution");
  const bool hasPicked=pickedPoint_.size()==3 && !pickedPcdPath_.isEmpty() && QFileInfo(pickedPcdPath_).canonicalFilePath()==QFileInfo(source->text()).canonicalFilePath();
  const bool alreadyAligned=!processingResult_["ground_plane"].isNull() && processingResult_["state"].toString()=="completed" && QFileInfo(processingResult_["pcd"].toString()).canonicalFilePath()==QFileInfo(source->text()).canonicalFilePath();
  auto *automatic=new QCheckBox("自动估计水平地面（单层场景）"); automatic->setChecked(!hasPicked&&!alreadyAligned); automatic->setObjectName("navigationAutoGround");
  auto *ground=number(-10000,10000,hasPicked?pickedPoint_[2].toDouble():0.); ground->setEnabled(hasPicked||alreadyAligned); ground->setObjectName("navigationGroundZ");
  auto *groundRow=new QHBoxLayout; groundRow->addWidget(ground,1); auto *usePick=button("使用已拾取地面", "navigationUsePickedGround"); groundRow->addWidget(usePick);
  auto *seedPick=new QCheckBox("从已拾取点确定地面连通区域"); seedPick->setChecked(hasPicked); seedPick->setEnabled(hasPicked);
  seedPick->setObjectName("navigationPickedSeed");
  usePick->setEnabled(hasPicked); usePick->setToolTip("先在三维地图地面上按住 Ctrl 并单击左键，之后再打开本窗口。修改地图旋转角后，可重新点击此按钮计算地面 Z。");
  connect(source,&QLineEdit::textChanged,&dialog,[this,usePick,automatic,seedPick](const QString &path){
    usePick->setEnabled(pickedPoint_.size()==3 && !pickedPcdPath_.isEmpty() && QFileInfo(pickedPcdPath_).canonicalFilePath()==QFileInfo(path).canonicalFilePath());
    seedPick->setChecked(false); seedPick->setEnabled(false);
    automatic->setChecked(true);
  });
  connect(automatic,&QCheckBox::toggled,ground,[ground](bool value){ground->setEnabled(!value);});
  connect(automatic,&QCheckBox::toggled,seedPick,[seedPick,usePick](bool value){seedPick->setEnabled(!value && usePick->isEnabled());});
  auto *band=number(.02,1,.3); auto *tolerance=number(.005,.5,.06); auto *minimum=number(.01,4,.1); auto *maximum=number(.02,5,.5);
  auto *fill=number(0,.5,.1); auto *step=number(.01,1,.1);
  auto *slope=number(1,60,30,1,1); slope->setObjectName("navigationMaxSlope");
  auto *quantile=number(0,.5,.2,.05,2); auto *terrainCell=number(.05,1,.2,.05,2);
  auto *ceilingEnabled=new QCheckBox("按 Z 上限剔除天花板（仅二维）"); ceilingEnabled->setObjectName("navigationCeilingEnabled");
  auto *ceiling=number(-10000,10000,3.,.1); ceiling->setEnabled(false); ceiling->setObjectName("navigationCeilingZ");
  auto *ceilingRow=new QHBoxLayout; ceilingRow->addWidget(ceilingEnabled); ceilingRow->addWidget(ceiling,1);
  connect(ceilingEnabled,&QCheckBox::toggled,ceiling,&QWidget::setEnabled);
  ceiling->setToolTip("相对于基准地面归零后的 map Z。只剔除二维处理中的高处点，完整三维点云仍保留。上限须高于最高坡面加机器人净空；默认关闭。");
  band->setToolTip("用于寻找接近基准 Z=0 的地面起点；坡道累计高差不受该范围限制。");
  form->addRow("输入完整 PCD",inputRow); form->addRow("新的导出目录",outputRow);
  form->addRow("二维分辨率 / m",resolution); form->addRow("地面基准",automatic);
  form->addRow("原图起点地面 Z（旋转后）/ m",groundRow); form->addRow(seedPick);
  form->addRow("起点高度搜索容差 ±m",band);
  form->addRow("地面测量容差 / m",tolerance);
  form->addRow("局部地面分位数",quantile); form->addRow("地形单元尺寸 / m",terrainCell);
  form->addRow("最大可通行坡度 / °",slope); form->addRow("天花板上限（地面归零后 Z）/ m",ceilingRow);
  form->addRow("最小障碍高度 / m",minimum); form->addRow("机器人净空高度 / m",maximum);
  form->addRow("最大地面台阶 / m",step); form->addRow("地面补洞距离 / m",fill);
  auto *note=new QLabel("推荐先在三维地面上 Ctrl＋左键拾取起点。起点归零后，局部分位数与法向估计沿连续坡面延伸；天花板和不连通桌面不作为可通行地面。天花板上限若启用，须留足最高坡面净空。补洞 0 表示关闭。导出后检查二维预览。");
  note->setWordWrap(true); note->setObjectName("muted"); form->addRow(note);
  auto *advanced=new QWidget; auto *coordinates=new QFormLayout(advanced); coordinates->setSpacing(12);
  auto *advancedScroll=new QScrollArea; advancedScroll->setWidgetResizable(true); advancedScroll->setWidget(advanced); advancedScroll->setFrameShape(QFrame::NoFrame); tabs->addTab(advancedScroll,"坐标与机器人");
  auto *roll=number(-180,180,0,.1,2); auto *pitch=number(-180,180,0,.1,2); auto *yaw=number(-180,180,0,.1,2);
  connect(usePick,&QPushButton::clicked,&dialog,[this,roll,pitch,ground,automatic,seedPick]{
    const double r=roll->value()*std::acos(-1.)/180., p=pitch->value()*std::acos(-1.)/180.;
    ground->setValue(-std::sin(p)*pickedPoint_[0].toDouble()+std::cos(p)*std::sin(r)*pickedPoint_[1].toDouble()+std::cos(p)*std::cos(r)*pickedPoint_[2].toDouble());
    automatic->setChecked(false);
    seedPick->setChecked(true);
  });
  auto *offsetX=number(-10000,10000,0); auto *offsetY=number(-10000,10000,0);
  auto *urdf=new QLineEdit; urdf->setPlaceholderText("留空使用 dev_new_urdf 的 lc_sentry2027 TF 参考快照");
  auto *urdfRow=new QHBoxLayout; urdfRow->addWidget(urdf,1); auto *browseUrdf=button("选择 URDF", "navigationBrowseUrdf"); urdfRow->addWidget(browseUrdf);
  connect(browseUrdf,&QPushButton::clicked,&dialog,[this,urdf] {
    const auto path=QFileDialog::getOpenFileName(this,"选择已展开的机器人 URDF",{},"机器人描述 (*.urdf *.xml)"); if (!path.isEmpty()) urdf->setText(path);
  });
  auto *baseFrame=new QLineEdit("base_footprint"); auto *lidarFrame=new QLineEdit("mid360_imu");
  auto *joints=new QLineEdit("{}");
  coordinates->addRow("地图 Roll / °",roll); coordinates->addRow("地图 Pitch / °",pitch); coordinates->addRow("地图 Yaw / °",yaw);
  coordinates->addRow("地图 X 偏移 / m",offsetX); coordinates->addRow("地图 Y 偏移 / m",offsetY);
  coordinates->addRow("机器人 URDF（参考）",urdfRow); coordinates->addRow("机器人底座坐标系",baseFrame); coordinates->addRow("Point-LIO body 坐标系",lidarFrame);
  coordinates->addRow("参考关节位置 JSON / rad",joints);
  auto *tfNote=new QLabel("dev_new_urdf 直接读取 map 坐标 PCD，scan.pcd、三维查看副本和二维图使用同一坐标。URDF 来自 lc_sentry2027，原始雷达为 front_mid360，Point-LIO body 为 mid360_imu；这些参数只用于机器人 TF 核对，安装角和关节角不会再次作用于整张地图。旧版导航包请从原始点云重新导出。");
  tfNote->setWordWrap(true); tfNote->setObjectName("muted"); coordinates->addRow(tfNote);
  auto *buttons=new QDialogButtonBox(QDialogButtonBox::Save|QDialogButtonBox::Cancel); buttons->setObjectName("navigationExportButtons"); buttons->button(QDialogButtonBox::Save)->setText("生成导航地图"); layout->addWidget(buttons);
  buttons->button(QDialogButtonBox::Cancel)->setText("取消");
  connect(buttons,&QDialogButtonBox::accepted,&dialog,[&] {
    if (source->text().trimmed().isEmpty() || output->text().trimmed().isEmpty()) {
      QMessageBox::warning(&dialog,"缺少路径","请选择完整 PCD，并填写新的导出目录。"); return;
    }
    QJsonParseError error; const auto data=QJsonDocument::fromJson(joints->text().toUtf8(),&error);
    if (error.error!=QJsonParseError::NoError || !data.isObject()) {
      QMessageBox::warning(&dialog,"关节位置格式","关节位置应为 JSON 对象，例如 {\"yaw_joint\":0.0}；角度单位为弧度。"); return;
    }
    dialog.accept();
  });
  connect(buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
  if (dialog.exec()!=QDialog::Accepted) return;
  QJsonObject options{{"resolution",resolution->value()},{"ground_band",band->value()},
    {"ground_tolerance",tolerance->value()},{"ground_quantile",quantile->value()},
    {"terrain_cell",terrainCell->value()},{"max_slope_deg",slope->value()},
    {"min_obstacle_height",minimum->value()},{"max_obstacle_height",maximum->value()},
    {"ground_fill_radius",fill->value()},{"max_step_height",step->value()},
    {"roll_deg",roll->value()},{"pitch_deg",pitch->value()},{"yaw_deg",yaw->value()},
    {"offset_x",offsetX->value()},{"offset_y",offsetY->value()}};
  if (!automatic->isChecked()) options["ground_z"]=ground->value();
  if (ceilingEnabled->isChecked()) options["ceiling_z"]=ceiling->value();
  if (seedPick->isEnabled() && seedPick->isChecked()) {
    const double r=roll->value()*std::acos(-1.)/180., p=pitch->value()*std::acos(-1.)/180., y=yaw->value()*std::acos(-1.)/180.;
    const double px=pickedPoint_[0].toDouble(), py=pickedPoint_[1].toDouble(), pz=pickedPoint_[2].toDouble();
    const double rx=std::cos(p)*px+std::sin(p)*std::sin(r)*py+std::sin(p)*std::cos(r)*pz;
    const double ry=std::cos(r)*py-std::sin(r)*pz;
    options["ground_seed_x"]=std::cos(y)*rx-std::sin(y)*ry+offsetX->value();
    options["ground_seed_y"]=std::sin(y)*rx+std::cos(y)*ry+offsetY->value();
  }
  QJsonObject params{{"pcd",source->text().trimmed()},{"output",output->text().trimmed()},{"options",options},
    {"robot_urdf",urdf->text().trimmed()},{"base_frame",baseFrame->text().trimmed()},{"lidar_frame",lidarFrame->text().trimmed()},
    {"joint_positions",QJsonDocument::fromJson(joints->text().toUtf8()).object()}};
  if (project_["status"].toString()=="completed" || project_["status"].toString()=="interrupted") params["id"]=project_["id"];
  navigationResult_={}; client_->call("navigation.export",params);
}

void MainWindow::showNavigationResult(const QJsonObject &result) {
  auto *dialog=new QDialog(this); dialog->setAttribute(Qt::WA_DeleteOnClose); dialog->setObjectName("navigationMapPreview");
  dialog->setWindowTitle("导航地图已生成 · 二维预览"); dialog->resize(900,760);
  auto *layout=new QVBoxLayout(dialog);
  const auto stats=result["statistics"].toObject();
  auto *summary=new QLabel(QString("%1 × %2  /  %3 m 每格\n可通行 %4 格 · 障碍 %5 格 · 未知 %6 格\n起点基准 Z = %7 m（%8）\n黑色：障碍　白色：可通行　灰色：未知")
    .arg(result["width"].toInt()).arg(result["height"].toInt()).arg(result["options"].toObject()["resolution"].toDouble())
    .arg(stats["free_cells"].toInt()).arg(stats["occupied_cells"].toInt()).arg(stats["unknown_cells"].toInt())
    .arg(result["ground_z_after_rotation"].toDouble(),0,'f',3).arg(result["ground_was_estimated"].toBool()?"自动建议":"手动/三维拾取"));
  summary->setWordWrap(true); layout->addWidget(summary);
  auto *terrainSummary=new QLabel(QString("坡度限制 %1° · 局部地面高程 %2 ～ %3 m · 未连通地形 %4 单元")
    .arg(stats["max_slope_deg"].toDouble(),0,'f',1).arg(stats["ground_height_min"].toDouble(),0,'f',2)
    .arg(stats["ground_height_max"].toDouble(),0,'f',2).arg(stats["disconnected_terrain_cells"].toInt()));
  terrainSummary->setWordWrap(true); layout->addWidget(terrainSummary);
  const auto path=result["output"].toString();
  auto *image=new QLabel; image->setObjectName("navigationMapImage"); image->setAlignment(Qt::AlignCenter);
  const QPixmap pixmap(path+"/map.pgm");
  image->setPixmap(pixmap.scaled(840,510,Qt::KeepAspectRatio,Qt::FastTransformation));
  image->setMinimumHeight(300); layout->addWidget(image,1);
  auto *details=new QLabel("结果目录："+path+"\n目标分支：dev_new_urdf。scan.pcd 与 map_frame.pcd 内容相同，可直接与二维图叠加。请检查障碍、未知区域和地面高度，再进行机器人定位验证。");
  details->setWordWrap(true); details->setTextInteractionFlags(Qt::TextSelectableByMouse); layout->addWidget(details);
  auto *buttons=new QDialogButtonBox(QDialogButtonBox::Close); auto *folder=buttons->addButton("打开结果目录",QDialogButtonBox::ActionRole);
  buttons->button(QDialogButtonBox::Close)->setText("关闭");
  connect(folder,&QPushButton::clicked,dialog,[path]{QDesktopServices::openUrl(QUrl::fromLocalFile(path));});
  connect(buttons,&QDialogButtonBox::rejected,dialog,&QDialog::close); layout->addWidget(buttons);
  dialog->show();
  if (smoke_) {
    if (pixmap.isNull()) { showError("导航地图预览无法读取 PGM"); return; }
    dialog->grab().save(QFileInfo(smokePath_).absolutePath()+"/ui-navigation.png");
  }
}

void MainWindow::settings() {
  QDialog dialog(this); dialog.setWindowTitle("设备与存储设置"); dialog.setMinimumWidth(600);
  auto *layout=new QVBoxLayout(&dialog); auto *form=new QFormLayout; form->setSpacing(14);
  auto *lidar=new QLineEdit(settings_["lidar_ip"].toString()); auto *host=new QLineEdit(settings_["host_ip"].toString());
  auto *root=new QLineEdit(settings_["project_root"].toString()); auto *config=new QLineEdit(settings_["pointlio_config"].toString());
  config->setPlaceholderText("留空使用随软件安装的 MID360 配置");
  auto *destination=new QCheckBox("启动时写入本机的数据接收地址"); destination->setChecked(settings_["configure_dest"].toBool());
  auto *maximum=new QSpinBox; maximum->setRange(1000,500000); maximum->setSingleStep(10000); maximum->setValue(settings_["preview_max_points"].toInt(120000));
  auto *voxel=new QDoubleSpinBox; voxel->setRange(.01,10); voxel->setDecimals(2); voxel->setSingleStep(.02); voxel->setValue(settings_["preview_voxel"].toDouble(.12));
  form->addRow("雷达 IP",lidar); form->addRow("电脑网口 IP",host); form->addRow("设备目的地址",destination);
  form->addRow("项目存储目录",root); form->addRow("高级：建图配置文件",config); form->addRow("预览最大点数",maximum); form->addRow("预览体素 / 米",voxel);
  layout->addLayout(form); auto *note=new QLabel("修改设置前，请停止雷达和回放。预览设置只影响显示，原始数据会完整保存。"); note->setWordWrap(true); note->setObjectName("muted"); layout->addWidget(note);
  auto *buttons=new QDialogButtonBox(QDialogButtonBox::Save|QDialogButtonBox::Cancel); layout->addWidget(buttons);
  connect(buttons,&QDialogButtonBox::accepted,&dialog,&QDialog::accept); connect(buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
  if (dialog.exec()!=QDialog::Accepted) return;
  const QJsonObject changes{{"lidar_ip",lidar->text()},{"host_ip",host->text()},{"project_root",root->text()},
    {"pointlio_config",config->text()},{"configure_dest",destination->isChecked()},
    {"preview_max_points",maximum->value()},{"preview_cache_points",std::max(350000,maximum->value())},{"preview_voxel",voxel->value()}};
  client_->call("settings.update",changes,[this](const auto &value) { settings_=value.toObject(); project_={}; refreshProjects(); });
}

void MainWindow::showError(const QString &message) {
  banner_->setText(message); banner_->show(); logs_->appendPlainText("[错误] "+message);
  if (smoke_) { qCritical("UI smoke failure: %s",qPrintable(message)); client_->call("shutdown"); QTimer::singleShot(1000,qApp,[]{qApp->exit(2);}); }
  else QMessageBox::warning(this,"操作提示",message);
}

void MainWindow::closeEvent(QCloseEvent *event) {
  if (closing_ || !client_->connected()) { event->accept(); return; }
  if (!status_["active_project"].toString().isEmpty() && QMessageBox::question(this,"保存后退出","当前项目正在采集。结束采集、保存数据并退出吗？")!=QMessageBox::Yes) { event->ignore(); return; }
  event->ignore(); closing_=true;
  banner_->setText("正在保存数据并停止后台服务，请勿断电…"); banner_->show();
  client_->call("shutdown");
}

void MainWindow::runSmokeTest(const QString &path) {
  smoke_=true; smokePath_=path; smokeClock_.start();
  auto *timer=new QTimer(this); timer->setInterval(100);
  connect(timer,&QTimer::timeout,this,[this,timer] {
    if (smokeClock_.elapsed()>75000) { qCritical("UI smoke timed out at stage %d",smokeStage_); client_->call("shutdown"); qApp->exit(2); return; }
    const auto state=status_["state"].toString(); const bool busy=!status_["operation"].toString().isEmpty();
    if (smokeStage_==0 && client_->connected()) {
      smokeStage_=1;
      client_->call("project.create",{{"name","演示 · 室内扫描项目"}},[this](const auto &value){smokeProject_=value.toObject()["id"].toString();});
      client_->call("driver.start");
    } else if (smokeStage_==1 && !busy && status_["connected"].toBool() && !smokeProject_.isEmpty()) {
      smokeStage_=2; client_->call("scan.start");
    } else if (smokeStage_==2 && state=="scanning" && !busy && status_["duration"].toDouble()>2 && view_->pointCount()>0) {
      QDir().mkpath(QFileInfo(smokePath_).absolutePath());
      if (!grab().save(smokePath_)) { qCritical("Cannot save UI smoke screenshot"); qApp->exit(2); return; }
      smokeStage_=3; client_->call("scan.stop");
    } else if (smokeStage_==3 && !busy && state=="viewing" && status_["active_project"].toString().isEmpty()) {
      smokeStage_=4; client_->call("replay.open",{{"id",smokeProject_}});
    } else if (smokeStage_==4 && state=="replaying" && !busy && replayState_["duration"].toDouble()>0) {
      smokeStage_=5; client_->call("replay.play");
    } else if (smokeStage_==5 && replayState_["position"].toDouble()>.3) {
      smokeStage_=6; client_->call("replay.pause"); client_->call("replay.seek",{{"position",replayState_["duration"].toDouble()/2}});
    } else if (smokeStage_==6 && !replayState_["rebuilding"].toBool() &&
               std::abs(replayState_["position"].toDouble()-replayState_["duration"].toDouble()/2)<.05 && view_->pointCount()>0) {
      smokeStage_=7; pcdLoaded_=false;
      client_->call("pcd.open",{{"path",project_["path"].toString()+"/map.pcd"}});
    } else if (smokeStage_==7 && pcdLoaded_ && !busy && state=="viewing") {
      smokeStage_=8;
      view_->topView();
      auto *viewport=view_->findChild<QWidget*>("pointCloudViewport");
      if (!viewport) { showError("点云视图不存在"); return; }
      QMouseEvent click(QEvent::MouseButtonPress,QPointF(viewport->rect().center()),Qt::LeftButton,Qt::LeftButton,Qt::ControlModifier);
      QApplication::sendEvent(viewport,&click);
      if (pickedPoint_.size()!=3 || std::abs(pickedPoint_[2].toDouble())>.05) { showError("三维地面拾取未获得地面坐标"); return; }
      QTimer::singleShot(0,this,[this] {
        auto *dialog=findChild<QDialog*>("processingDialog");
        if (!dialog) { showError("点云处理窗口未打开"); return; }
        auto *voxel=dialog->findChild<QDoubleSpinBox*>("processingVoxelCm");
        auto *level=dialog->findChild<QCheckBox*>("processingLevelGround");
        auto *buttons=dialog->findChild<QDialogButtonBox*>("processingButtons");
        if (!voxel || voxel->value()!=2. || !level || !level->isChecked() || !buttons) {
          showError("2 cm 体素或地面拾取参数未传入处理窗口"); return;
        }
        dialog->grab().save(QFileInfo(smokePath_).absolutePath()+"/ui-processing-options.png");
        buttons->button(QDialogButtonBox::Save)->click();
      });
      processPcd();
    } else if (smokeStage_==8 && !busy && processingResult_["state"].toString()=="completed" && pcdLoaded_) {
      auto *result=findChild<QDialog*>("processingResultDialog");
      if (!result || processingResult_["ground_plane"].toObject().isEmpty() ||
          processingResult_["statistics"].toObject()["output_points"].toInt()<10 ||
          currentPcdPath_!=processingResult_["pcd"].toString()) {
        showError("点云处理未生成结果、拟合地面或加载新坐标点云"); return;
      }
      result->close(); smokeStage_=9;
      view_->topView();
      auto *viewport=view_->findChild<QWidget*>("pointCloudViewport");
      QMouseEvent click(QEvent::MouseButtonPress,QPointF(viewport->rect().center()),Qt::LeftButton,Qt::LeftButton,Qt::ControlModifier);
      QApplication::sendEvent(viewport,&click);
      if (pickedPoint_.size()!=3 || std::abs(pickedPoint_[2].toDouble())>.06) { showError("处理后地面没有归零"); return; }
      grab().save(QFileInfo(smokePath_).absolutePath()+"/ui-processed-cloud.png");
      QTimer::singleShot(0,this,[this] {
        auto *dialog=findChild<QDialog*>("navigationExportDialog");
        if (!dialog) { showError("导航导出对话框未打开"); return; }
        auto *buttons=dialog->findChild<QDialogButtonBox*>("navigationExportButtons");
        if (!buttons) { showError("导航导出按钮未创建"); return; }
        auto *slope=dialog->findChild<QDoubleSpinBox*>("navigationMaxSlope");
        auto *ceiling=dialog->findChild<QCheckBox*>("navigationCeilingEnabled");
        auto *seed=dialog->findChild<QCheckBox*>("navigationPickedSeed");
        if (!slope || std::abs(slope->value()-30.)>.01 || !ceiling || ceiling->isChecked() || !seed || !seed->isChecked()) {
          showError("坡度、天花板或地面起点设置未正确初始化"); return;
        }
        dialog->grab().save(QFileInfo(smokePath_).absolutePath()+"/ui-navigation-options.png");
        buttons->button(QDialogButtonBox::Save)->click();
      });
      exportNavigation();
    } else if (smokeStage_==9 && !busy && navigationResult_["state"].toString()=="completed") {
      if (!findChild<QDialog*>("navigationMapPreview") || navigationResult_["statistics"].toObject()["free_cells"].toInt()<1) {
        showError("导航导出缺少二维预览或地面数据"); return;
      }
      const auto options=navigationResult_["options"].toObject();
      if (options["max_slope_deg"].toDouble()!=30. || options["ground_seed_x"].isNull() || options["ground_seed_y"].isNull()) {
        showError("地面起点与坡度设置未传递到导出后台"); return;
      }
      timer->stop(); smokePassed_=true; closing_=true;
      qInfo("UI smoke passed: live preview, save, replay, seek, PCD cleaning, picked floor levelling, navigation export and PGM preview"); client_->call("shutdown");
    }
  });
  timer->start();
}
