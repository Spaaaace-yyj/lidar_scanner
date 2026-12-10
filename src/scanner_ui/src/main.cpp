#include "scanner_ui/main_window.hpp"
#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QStandardPaths>
#include <QFileInfo>
#include <QLockFile>
#include <QLocalSocket>
#include <QMessageBox>
#include <QProcess>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <QVTKOpenGLNativeWidget.h>
#include <unistd.h>

int main(int argc,char **argv) {
  QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
  QApplication application(argc,argv);
  application.setApplicationName("Lidar Scanner"); application.setApplicationVersion("0.1.0");
  application.setOrganizationName("LidarScanner");
  QCommandLineParser parser; parser.setApplicationDescription("手持激光扫描与项目管理工作台"); parser.addHelpOption(); parser.addVersionOption();
  parser.addOption({"demo","使用明确标识的合成数据演示模式"});
  parser.addOption({"socket","后台服务 socket 路径","path"});
  parser.addOption({"project-root","项目存储目录","path"});
  parser.addOption({"no-autostart","只连接已有后台服务"});
  parser.addOption({"smoke-test","开发验收：运行演示流程并保存界面截图","png"});
  parser.process(application);
  const bool demo=parser.isSet("demo");
  if (parser.isSet("smoke-test")&&!demo) parser.showHelp(2);
  QTemporaryDir smokeDirectory;
  const auto runtime=qEnvironmentVariable("XDG_RUNTIME_DIR",QDir::tempPath()+"/lidar-scanner-"+QString::number(getuid()));
  QDir().mkpath(runtime);
  auto socket=parser.value("socket");
  if (socket.isEmpty()) socket=runtime+(demo?"/lidar-scanner-demo.sock":"/lidar-scanner.sock");
  auto root=parser.value("project-root");
  if (parser.isSet("smoke-test")) { socket=smokeDirectory.path()+"/control.sock"; root=smokeDirectory.path()+"/projects"; }
  QLockFile uiLock(socket+".ui.lock");
  if (!uiLock.tryLock(0)) { QMessageBox::information(nullptr,"Lidar Scanner","已有扫描界面正在运行。"); return 1; }
  if (!parser.isSet("no-autostart")) {
    QLocalSocket probe;
    probe.connectToServer(socket);
    const bool existing=probe.waitForConnected(200);
    probe.abort();
    QStringList arguments{"-m","scanner_backend.app","--socket",socket};
    if (demo) arguments<<"--demo";
    if (!root.isEmpty()) arguments<<"--project-root"<<root;
    const auto logDirectory=QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation)+"/lidar_scanner/logs";
    QDir().mkpath(logDirectory);
    QProcess backend; backend.setProgram("/usr/bin/python3"); backend.setArguments(arguments);
    backend.setProcessChannelMode(QProcess::MergedChannels);
    backend.setStandardOutputFile(logDirectory+"/backend.log",QIODevice::Append);
    qint64 pid=0;
    if (!existing && !backend.startDetached(&pid)) { QMessageBox::critical(nullptr,"启动失败","无法启动扫描后台服务，请检查安装。"); return 1; }
  }
  MainWindow window(socket,demo); window.show();
  if (parser.isSet("smoke-test")) window.runSmokeTest(parser.value("smoke-test"));
  return application.exec();
}
