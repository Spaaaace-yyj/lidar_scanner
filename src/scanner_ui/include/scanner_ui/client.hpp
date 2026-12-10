#pragma once
#include <QObject>
#include <QJsonObject>
#include <QJsonValue>
#include <QLocalSocket>
#include <QTimer>
#include <QHash>
#include <functional>

class ScannerClient : public QObject {
  Q_OBJECT
 public:
  explicit ScannerClient(QString socketPath, QObject *parent = nullptr);
  void start();
  bool connected() const;
  qint64 call(const QString &method, const QJsonObject &params = {},
              std::function<void(const QJsonValue &)> callback = {});
 signals:
  void connectedToBackend();
  void disconnectedFromBackend();
  void eventReceived(const QString &event, const QJsonValue &data);
  void requestFailed(const QString &message);
 private:
  void readMessages();
  QString path_;
  QLocalSocket socket_;
  QTimer retry_;
  QByteArray buffer_;
  qint64 nextId_ = 0;
  QHash<qint64, std::function<void(const QJsonValue &)>> pending_;
};
