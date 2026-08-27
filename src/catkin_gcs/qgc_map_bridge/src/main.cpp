#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <mutex>

#include <QBuffer>
#include <QCoreApplication>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLocalServer>
#include <QLocalSocket>
#include <QMouseEvent>
#include <QPointer>
#include <QQuickView>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQmlEngine>
#include <QSocketNotifier>
#include <QTimer>
#include <QWheelEvent>

#include <ros/ros.h>

// The lightweight helper intentionally does not call QGC's normal boot path,
// but PX4 ActuatorComponent expects QGCApplication::_qmlAppEngine to exist.
// Expose that one field only in this isolated translation unit; the user's QGC
// source tree remains untouched.
#define private public
#include "QGCApplication.h"
#undef private
#include "QGCMapEngine.h"
#include "QGeoServiceProviderPluginQGC.h"
#include "RosMapBridge.h"

Q_IMPORT_PLUGIN(QGeoServiceProviderFactoryQGC)

namespace {
QGCApplication* application = nullptr;
volatile std::sig_atomic_t stopRequested = 0;
std::atomic_bool tileErrorReported(false);
std::mutex logMutex;

void qgcMessageHandler(
    QtMsgType type, const QMessageLogContext& context, const QString& message) {
    Q_UNUSED(context)
    const QByteArray text = message.toLocal8Bit();
    std::lock_guard<std::mutex> lock(logMutex);
    if ((message.contains(QStringLiteral("Fetch tile error"), Qt::CaseInsensitive)
         || message.contains(QStringLiteral("tile provider"), Qt::CaseInsensitive))
        && !tileErrorReported.exchange(true)) {
        std::cout << "[QGC Map] tile provider unavailable: "
                  << text.constData() << std::endl;
    }
    FILE* stream = type == QtDebugMsg || type == QtInfoMsg ? stdout : stderr;
    std::fprintf(stream, "%s\n", text.constData());
    std::fflush(stream);
}

void stopHandler(int) {
    stopRequested = 1;
}

QByteArray packet(char type, const QByteArray& payload) {
    QByteArray body;
    body.reserve(payload.size() + 1);
    body.append(type);
    body.append(payload);
    const quint32 length = static_cast<quint32>(body.size());
    QByteArray framed(4, Qt::Uninitialized);
    framed[0] = static_cast<char>((length >> 24) & 0xff);
    framed[1] = static_cast<char>((length >> 16) & 0xff);
    framed[2] = static_cast<char>((length >> 8) & 0xff);
    framed[3] = static_cast<char>(length & 0xff);
    framed.append(body);
    return framed;
}

quint32 packetLength(const QByteArray& data) {
    return (static_cast<quint32>(static_cast<unsigned char>(data[0])) << 24)
         | (static_cast<quint32>(static_cast<unsigned char>(data[1])) << 16)
         | (static_cast<quint32>(static_cast<unsigned char>(data[2])) << 8)
         | static_cast<quint32>(static_cast<unsigned char>(data[3]));
}

void dispatchCommand(
    const QJsonObject& object, QQuickView& view, RosMapBridge& bridge) {
    const QString command = object.value(QStringLiteral("command")).toString();
    if (command == QStringLiteral("fit_swarm")) {
        bridge.requestFit();
        return;
    }
    if (command == QStringLiteral("quit")) {
        application->quit();
        return;
    }
    if (command != QStringLiteral("pointer")) return;

    const qreal x = object.value(QStringLiteral("x")).toDouble() * view.width();
    const qreal y = object.value(QStringLiteral("y")).toDouble() * view.height();
    const QPointF local(x, y);
    const QPointF screen(view.mapToGlobal(local.toPoint()));
    const QString action = object.value(QStringLiteral("action")).toString();
    const Qt::MouseButton button = static_cast<Qt::MouseButton>(
        object.value(QStringLiteral("button")).toInt());
    const Qt::MouseButtons buttons = static_cast<Qt::MouseButtons>(
        object.value(QStringLiteral("buttons")).toInt());

    if (action == QStringLiteral("wheel")) {
        const int delta = object.value(QStringLiteral("delta")).toInt();
        QWheelEvent event(
            local, screen, QPoint(), QPoint(0, delta), Qt::NoButton,
            Qt::NoModifier, Qt::NoScrollPhase, false);
        QCoreApplication::sendEvent(&view, &event);
        return;
    }

    QEvent::Type type = QEvent::MouseMove;
    if (action == QStringLiteral("press")) type = QEvent::MouseButtonPress;
    if (action == QStringLiteral("release")) type = QEvent::MouseButtonRelease;
    QMouseEvent event(type, local, local, screen, button, buttons, Qt::NoModifier);
    QCoreApplication::sendEvent(&view, &event);
}
}  // namespace

int main(int argc, char* argv[]) {
    qInstallMessageHandler(qgcMessageHandler);
    ros::init(argc, argv, "qgc_map_helper",
              ros::init_options::AnonymousName | ros::init_options::NoSigintHandler);
    ros::NodeHandle node;
    ros::AsyncSpinner spinner(1);
    spinner.start();

    application = new QGCApplication(argc, argv, false);
    application->setQuitOnLastWindowClosed(false);
    if (application->isErrorState()) {
        std::cerr << "[QGC Map] QGCApplication initialization failed" << std::endl;
        delete application;
        return 2;
    }
    std::signal(SIGINT, stopHandler);
    std::signal(SIGTERM, stopHandler);
    QTimer signalTimer;
    QObject::connect(&signalTimer, &QTimer::timeout, [] {
        if (stopRequested && application) application->quit();
    });
    signalTimer.start(100);

    application->_initCommon();
    getQGCMapEngine()->init();
    auto* helperEngine = new QQmlApplicationEngine(application);
    application->_qmlAppEngine = helperEngine;
    int exitCode = 0;
    {
        RosMapBridge bridge(node);
        QQuickView view(helperEngine, nullptr);
        view.setResizeMode(QQuickView::SizeRootObjectToView);
        view.setColor(QColor("#111827"));
        view.setFlags(Qt::FramelessWindowHint | Qt::Tool
                      | Qt::X11BypassWindowManagerHint);
        view.engine()->addImportPath(QStringLiteral("qrc:/qml"));
        view.rootContext()->setContextProperty("mapBridge", &bridge);
        view.setSource(QUrl(QStringLiteral("qrc:/EmbeddedFlightMap.qml")));
        if (view.status() == QQuickView::Error) {
            std::cerr << "[QGC Map] EmbeddedFlightMap.qml load failed" << std::endl;
            exitCode = 3;
        } else {
            view.resize(1280, 800);
            view.setPosition(-16000, -16000);
            view.show();

            const QString socketName = qEnvironmentVariable("QGC_MAP_SOCKET_NAME");
            if (socketName.isEmpty()) {
                std::cerr << "[QGC Map] QGC_MAP_SOCKET_NAME is not set" << std::endl;
                exitCode = 4;
            } else {
                QLocalServer::removeServer(socketName);
                QLocalServer server;
                if (!server.listen(socketName)) {
                    std::cerr << "[QGC Map] local socket listen failed: "
                              << server.errorString().toStdString() << std::endl;
                    exitCode = 5;
                } else {
                    QPointer<QLocalSocket> client;
                    QByteArray inputBuffer;
                    QObject::connect(&server, &QLocalServer::newConnection, [&] {
                        if (client) {
                            client->disconnectFromServer();
                            client->deleteLater();
                        }
                        client = server.nextPendingConnection();
                        inputBuffer.clear();
                        QObject::connect(client, &QLocalSocket::readyRead, [&] {
                            if (!client) return;
                            inputBuffer.append(client->readAll());
                            while (inputBuffer.size() >= 4) {
                                const quint32 length = packetLength(inputBuffer);
                                if (length == 0 || length > 1024 * 1024) {
                                    inputBuffer.clear();
                                    break;
                                }
                                if (inputBuffer.size() < static_cast<int>(length + 4)) break;
                                const QByteArray body = inputBuffer.mid(4, length);
                                inputBuffer.remove(0, length + 4);
                                if (body.isEmpty() || body[0] != 'C') continue;
                                const QJsonDocument document =
                                    QJsonDocument::fromJson(body.mid(1));
                                if (document.isObject()) {
                                    dispatchCommand(document.object(), view, bridge);
                                }
                            }
                        });
                    });

                    QTimer frameTimer;
                    QObject::connect(&frameTimer, &QTimer::timeout, [&] {
                        if (!client || client->state() != QLocalSocket::ConnectedState
                            || client->bytesToWrite() > 2 * 1024 * 1024) return;
                        const QImage image = view.grabWindow();
                        if (image.isNull()) return;
                        QByteArray jpeg;
                        QBuffer buffer(&jpeg);
                        buffer.open(QIODevice::WriteOnly);
                        if (image.save(&buffer, "JPG", 82)) {
                            client->write(packet('F', jpeg));
                        }
                    });
                    frameTimer.start(100);
                    std::cout << "[QGC Map] frame transport ready" << std::endl;

                    QFile stdinFile;
                    stdinFile.open(stdin, QIODevice::ReadOnly | QIODevice::Text);
                    QSocketNotifier stdinNotifier(fileno(stdin), QSocketNotifier::Read);
                    QObject::connect(&stdinNotifier, &QSocketNotifier::activated,
                                     [&bridge, &stdinFile](int) {
                        const QByteArray line = stdinFile.readLine();
                        if (line.contains("fit_swarm")) bridge.requestFit();
                        if (line.contains("quit")) application->quit();
                    });
                    exitCode = application->exec();
                }
                QLocalServer::removeServer(socketName);
            }
        }
    }

    spinner.stop();
    ros::shutdown();
    application = nullptr;
    destroyMapEngine();
    std::cout << "[QGC Map] helper stopped cleanly" << std::endl;
    std::_Exit(exitCode);
}
