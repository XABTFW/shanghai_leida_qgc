/****************************************************************************
 *
 * TCS virtual serial point-selection bridge.
 *
 * TCS --COM20/COM21--> QGC --MAVLink--> flight controller --> camera
 *
 ****************************************************************************/

#pragma once

#include <QtCore/QByteArray>
#include <QtCore/QElapsedTimer>
#include <QtCore/QLoggingCategory>
#include <QtCore/QObject>
#include <QtCore/QString>
#include <QtCore/QTimer>

#ifndef Q_OS_WIN
class QSerialPort;
#endif

Q_DECLARE_LOGGING_CATEGORY(TcsCameraBridgeLog)

class TcsCameraBridge : public QObject
{
    Q_OBJECT

    Q_PROPERTY(bool open READ isOpen NOTIFY statusChanged)
    Q_PROPERTY(QString portName READ portName NOTIFY statusChanged)
    Q_PROPERTY(QString lastError READ lastError NOTIFY statusChanged)
    Q_PROPERTY(qulonglong validFrames READ validFrames NOTIFY statisticsChanged)
    Q_PROPERTY(qulonglong invalidFrames READ invalidFrames NOTIFY statisticsChanged)
    Q_PROPERTY(qulonglong pointFrames READ pointFrames NOTIFY statisticsChanged)
    Q_PROPERTY(qulonglong doubleClicks READ doubleClicks NOTIFY statisticsChanged)
    Q_PROPERTY(qulonglong forwardedCommands READ forwardedCommands NOTIFY statisticsChanged)
    Q_PROPERTY(int lastX READ lastX NOTIFY pointChanged)
    Q_PROPERTY(int lastY READ lastY NOTIFY pointChanged)
    Q_PROPERTY(double lastNormalizedX READ lastNormalizedX NOTIFY pointChanged)
    Q_PROPERTY(double lastNormalizedY READ lastNormalizedY NOTIFY pointChanged)

public:
    explicit TcsCameraBridge(QObject *parent = nullptr);
    ~TcsCameraBridge() override;

    static TcsCameraBridge *instance();
    void init();

    bool isOpen() const;
    QString portName() const { return _portName; }
    QString lastError() const { return _lastError; }
    qulonglong validFrames() const { return _validFrames; }
    qulonglong invalidFrames() const { return _invalidFrames; }
    qulonglong pointFrames() const { return _pointFrames; }
    qulonglong doubleClicks() const { return _doubleClicks; }
    qulonglong forwardedCommands() const { return _forwardedCommands; }
    int lastX() const { return _lastX; }
    int lastY() const { return _lastY; }
    double lastNormalizedX() const { return _lastNormalizedX; }
    double lastNormalizedY() const { return _lastNormalizedY; }

signals:
    void statusChanged();
    void statisticsChanged();
    void pointChanged();

private slots:
    void _readAvailable();
    void _serialError(int error);

private:
    void _processBuffer();
    void _processPointFrame(const QByteArray &frame);
    void _sendTrackPoint(qint16 x, qint16 y);
    void _trace(const QString &message) const;
    static bool _validChecksum(const QByteArray &frame);

#ifdef Q_OS_WIN
    quintptr _nativeHandle = 0;
#else
    QSerialPort *_serial = nullptr;
#endif
    QTimer _pollTimer;
    QByteArray _buffer;
    QString _portName = QStringLiteral("COM21");
    QString _lastError;
    QString _traceFilePath;
    int _baudRate = 115200;
    int _imageWidth = 1920;
    int _imageHeight = 1080;
    int _cameraComponent = 100;
    int _doubleClickMs = 500;
    int _coordinateTolerance = 12;
    float _pointRadius = 0.02f;

    bool _hasPendingPoint = false;
    qint16 _pendingX = 0;
    qint16 _pendingY = 0;
    QElapsedTimer _pendingTimer;

    qulonglong _validFrames = 0;
    qulonglong _invalidFrames = 0;
    qulonglong _pointFrames = 0;
    qulonglong _doubleClicks = 0;
    qulonglong _forwardedCommands = 0;
    int _lastX = 0;
    int _lastY = 0;
    double _lastNormalizedX = 0.5;
    double _lastNormalizedY = 0.5;
};
