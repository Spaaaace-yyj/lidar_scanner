#include "scanner_ui/client.hpp"
#include <QJsonDocument>

ScannerClient::ScannerClient(QString socketPath, QObject *parent)
    : QObject(parent), path_(std::move(socketPath)) {
  retry_.setInterval(600);
  connect(&retry_, &QTimer::timeout, this, [this] {
    if (socket_.state() == QLocalSocket::UnconnectedState) socket_.connectToServer(path_);
  });
  connect(&socket_, &QLocalSocket::connected, this, [this] {
    buffer_.clear();
    emit connectedToBackend();
  });
  connect(&socket_, &QLocalSocket::disconnected, this, [this] {
    pending_.clear();
    buffer_.clear();
    emit disconnectedFromBackend();
  });
  connect(&socket_, &QLocalSocket::readyRead, this, &ScannerClient::readMessages);
}

void ScannerClient::start() { retry_.start(); socket_.connectToServer(path_); }
bool ScannerClient::connected() const { return socket_.state() == QLocalSocket::ConnectedState; }

qint64 ScannerClient::call(const QString &method, const QJsonObject &params,
                          std::function<void(const QJsonValue &)> callback) {
  if (!connected()) {
    emit requestFailed(QStringLiteral("后台服务尚未连接，请稍候。"));
    return -1;
  }
  const qint64 identity = ++nextId_;
  if (callback) pending_.insert(identity, std::move(callback));
  const QJsonObject request{{"id", identity}, {"method", method}, {"params", params}};
  socket_.write(QJsonDocument(request).toJson(QJsonDocument::Compact) + '\n');
  return identity;
}

void ScannerClient::readMessages() {
  buffer_ += socket_.readAll();
  if (buffer_.size() > 64 * 1024 * 1024) { socket_.abort(); return; }
  int end = 0;
  while ((end = buffer_.indexOf('\n')) >= 0) {
    const auto line = buffer_.left(end);
    buffer_.remove(0, end + 1);
    QJsonParseError error;
    const auto document = QJsonDocument::fromJson(line, &error);
    if (error.error != QJsonParseError::NoError || !document.isObject()) continue;
    const auto object = document.object();
    if (object.contains("event")) {
      emit eventReceived(object["event"].toString(), object["data"]);
      continue;
    }
    const auto identity = object["id"].toVariant().toLongLong();
    auto callback = pending_.take(identity);
    if (!object["ok"].toBool()) {
      emit requestFailed(object["error"].toObject()["message"].toString());
    } else if (callback) callback(object["result"]);
  }
}
