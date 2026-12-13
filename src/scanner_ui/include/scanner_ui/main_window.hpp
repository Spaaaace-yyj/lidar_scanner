#pragma once
#include <QMainWindow>
#include <QJsonObject>
#include <QJsonArray>
#include <QElapsedTimer>

class ScannerClient;
class CloudView;
class QLabel;
class QPushButton;
class QListWidget;
class QComboBox;
class QSlider;
class QPlainTextEdit;
class QCloseEvent;
class QTimer;

class MainWindow : public QMainWindow {
  Q_OBJECT
 public:
  explicit MainWindow(QString socketPath, bool demo, QWidget *parent = nullptr);
  void runSmokeTest(const QString &screenshot);
 protected:
  void closeEvent(QCloseEvent *event) override;
 private:
  void buildUi();
  void handleEvent(const QString &, const QJsonValue &);
  void updateStatus(const QJsonObject &);
  void updateProjects(const QJsonArray &);
  void updateProject(const QJsonObject &);
  void refreshProjects();
  void openSelectedProject();
  void createProject();
  void settings();
  void exportNavigation();
  void showNavigationResult(const QJsonObject &);
  void processPcd();
  void showProcessingResult(const QJsonObject &);
  void showError(const QString &);
  QString selectedListId() const;
  ScannerClient *client_;
  CloudView *view_;
  QListWidget *projects_;
  QComboBox *pcdFiles_;
  QComboBox *speed_;
  QPushButton *startDriver_, *stopDriver_, *restartDriver_, *startScan_, *stopScan_;
  QPushButton *replay_, *play_, *openPcd_, *exportNavigation_;
  QPushButton *processPcd_, *cancelProcessing_;
  QLabel *connection_, *phase_, *projectTitle_, *projectInfo_, *banner_;
  QLabel *lidarRate_, *imuRate_, *points_, *duration_, *disk_, *timeline_;
  QLabel *pickedPointLabel_;
  QSlider *slider_;
  QPlainTextEdit *logs_;
  QJsonObject status_, project_, settings_;
  QJsonArray projectList_;
  QJsonObject replayState_;
  QJsonObject navigationResult_;
  QJsonObject processingResult_;
  QJsonArray pickedPoint_;
  QString currentPcdPath_, pickedPcdPath_;
  bool demo_, closing_ = false, smoke_ = false, pcdLoaded_ = false, smokePassed_ = false;
  QString smokePath_, smokeProject_;
  int smokeStage_ = 0;
  QElapsedTimer smokeClock_;
};
