#pragma once

// What the screen shows of the phone's link to the dingopilot cloud. selfdrive/loggerd/dp_uploader.py writes
// /dev/shm/dp_cloud_status while the car is parked; the dingopilot version comes from common/dp_version.py.

#include <QDateTime>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QString>

// the advanced settings are open (Settings > Dingopilot, with the device's password), until locked or restarted
inline bool &dpAdvancedOpen() {
  static bool open = false;
  return open;
}

struct DpCloud {
  QString state = "off";  // off, driving, no network, metered, no server, pending, uploading, done, error
  int waiting = 0;
  double waiting_mb = 0.;
  qint64 last_sync = 0;   // unix time everything had been sent
  bool fresh = false;     // written in the last half minute, the uploader is running
  bool connected = false; // the server answered the last report
  // whose phone this is, and a pairing under way (see selfdrive/loggerd/dp_uploader.py)
  QString owner;          // the account's address, masked
  QString pair_code;      // to be typed on the web page
  qint64 pair_expires = 0;
  QString pair_claim;     // who typed it, waiting for a yes here
  QString pair_error;
  // a copy of the settings the server holds from before the device was wiped, offered once
  qint64 restore_at = 0;
  int restore_params = 0;
  QString restore_state;
};

inline DpCloud dpCloudStatus() {
  DpCloud c;
  QFile f("/dev/shm/dp_cloud_status");
  if (!f.open(QIODevice::ReadOnly)) return c;
  const QJsonObject o = QJsonDocument::fromJson(f.readAll()).object();
  if (o.isEmpty()) return c;
  c.state = o["state"].toString("off");
  c.waiting = o["waiting"].toInt();
  c.waiting_mb = o["waiting_mb"].toDouble();
  c.last_sync = o["last_sync"].toVariant().toLongLong();
  c.fresh = qAbs(QDateTime::currentSecsSinceEpoch() - o["t"].toVariant().toLongLong()) < 30;
  c.connected = o["connected"].toBool();
  c.owner = o["owner"].toString();
  c.pair_code = o["pair_code"].toString();
  c.pair_expires = o["pair_expires"].toVariant().toLongLong();
  c.pair_claim = o["pair_claim"].toString();
  c.pair_error = o["pair_error"].toString();
  c.restore_at = o["restore_at"].toVariant().toLongLong();
  c.restore_params = o["restore_params"].toInt();
  c.restore_state = o["restore_state"].toString();
  return c;
}

// one line for the settings pages
inline QString dpCloudText(const DpCloud &c) {
  const QString last = c.last_sync > 0 ? QDateTime::fromSecsSinceEpoch(c.last_sync).toString("yyyy-MM-dd hh:mm") : QString();
  const QString since = last.isEmpty() ? QString() : QObject::tr(" · last complete %1").arg(last);
  if (c.state == "off") return QObject::tr("Off");
  if (!c.fresh || c.state == "driving") return QObject::tr("Paused while driving") + since;
  if (c.state == "uploading") return QObject::tr("Uploading, %1 files (%2 MB) left").arg(c.waiting).arg(c.waiting_mb, 0, 'f', 0) + since;
  if (c.state == "done") return QObject::tr("Everything is synced") + (last.isEmpty() ? QString() : " · " + last);
  if (c.state == "pending") return QObject::tr("Connected, waiting for approval");
  if (c.state == "no network") return QObject::tr("No Wi-Fi") + since;
  if (c.state == "metered") return QObject::tr("Waiting for Wi-Fi, this connection is metered") + since;
  if (c.state == "no server") return QObject::tr("Server not reachable") + since;
  return QObject::tr("Error") + since;
}

inline QString dpVersion() {
  static QString version;
  if (version.isEmpty()) {
    QFile f("../../common/dp_version.py");
    if (f.open(QIODevice::ReadOnly)) {
      const auto m = QRegularExpression("DP_VERSION\\s*=\\s*\"([^\"]+)\"").match(QString::fromUtf8(f.readAll()));
      if (m.hasMatch()) version = m.captured(1);
    }
    if (version.isEmpty()) version = "?";
  }
  return version;
}
