/****************************************************************************
 *
 * TCS proprietary point frame -> MAV_CMD_CAMERA_TRACK_POINT.
 *
 ****************************************************************************/

#include "TcsCameraBridge.h"

#include "LinkInterface.h"
#include "MAVLinkLib.h"
#include "MAVLinkProtocol.h"
#include "MultiVehicleManager.h"
#include "QGCLoggingCategory.h"
#include "Vehicle.h"
#include "VehicleLinkManager.h"

#include <QtCore/QtEndian>
#include <QtCore/QDateTime>
#include <QtCore/QFile>
#include <QtCore/QTextStream>
#include <QtCore/qapplicationstatic.h>
#ifndef Q_OS_WIN
#include <QtSerialPort/QSerialPort>
#endif

#ifdef Q_OS_WIN
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include <algorithm>
#include <cmath>

QGC_LOGGING_CATEGORY(TcsCameraBridgeLog, "qgc.tcscamerabridge")

namespace {
constexpr char Header0 = static_cast<char>(0x55);
constexpr char Header1 = static_cast<char>(0xAA);
constexpr int PointFrameSize = 33;
constexpr int PointXOffset = 12;
constexpr int PointYOffset = 14;
}

Q_APPLICATION_STATIC(TcsCameraBridge, _tcsCameraBridgeInstance);

TcsCameraBridge::TcsCameraBridge(QObject *parent)
    : QObject(parent)
{
    _pollTimer.setInterval(20);
    connect(&_pollTimer, &QTimer::timeout, this, &TcsCameraBridge::_readAvailable);
}

TcsCameraBridge::~TcsCameraBridge()
{
#ifdef Q_OS_WIN
    if (_nativeHandle != 0) {
        CloseHandle(reinterpret_cast<HANDLE>(_nativeHandle));
        _nativeHandle = 0;
    }
#endif
}

TcsCameraBridge *TcsCameraBridge::instance()
{
    return _tcsCameraBridgeInstance();
}

bool TcsCameraBridge::isOpen() const
{
#ifdef Q_OS_WIN
    return _nativeHandle != 0;
#else
    return _serial && _serial->isOpen();
#endif
}

void TcsCameraBridge::init()
{
#ifdef Q_OS_WIN
    if (_nativeHandle != 0) {
        return;
    }
#else
    if (_serial) {
        return;
    }
#endif

    const QByteArray portEnv = qgetenv("QGC_TCS_PORT");
    if (!portEnv.isEmpty()) {
        _portName = QString::fromLocal8Bit(portEnv).trimmed();
    }
    _traceFilePath = QString::fromLocal8Bit(qgetenv("QGC_TCS_TRACE_FILE")).trimmed();

    auto readPositiveInt = [](const char *name, int &value) {
        const QByteArray env = qgetenv(name);
        bool ok = false;
        const int parsed = env.toInt(&ok);
        if (ok && parsed > 0) {
            value = parsed;
        }
    };
    readPositiveInt("QGC_TCS_BAUD", _baudRate);
    readPositiveInt("QGC_TCS_IMAGE_WIDTH", _imageWidth);
    readPositiveInt("QGC_TCS_IMAGE_HEIGHT", _imageHeight);
    readPositiveInt("QGC_TCS_CAMERA_COMPONENT", _cameraComponent);
    readPositiveInt("QGC_TCS_DOUBLE_CLICK_MS", _doubleClickMs);

#ifdef Q_OS_WIN
    const QString devicePath = QStringLiteral("\\\\.\\%1").arg(_portName);
    HANDLE handle = CreateFileW(reinterpret_cast<LPCWSTR>(devicePath.utf16()),
                                GENERIC_READ | GENERIC_WRITE,
                                0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (handle == INVALID_HANDLE_VALUE) {
        _lastError = QStringLiteral("CreateFile(%1) failed: %2").arg(_portName).arg(GetLastError());
        _trace(_lastError);
        qCWarning(TcsCameraBridgeLog) << _lastError;
        emit statusChanged();
        return;
    }

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(handle, &dcb)) {
        const DWORD error = GetLastError();
        CloseHandle(handle);
        _lastError = QStringLiteral("GetCommState(%1) failed: %2").arg(_portName).arg(error);
        _trace(_lastError);
        qCWarning(TcsCameraBridgeLog) << _lastError;
        emit statusChanged();
        return;
    }
    dcb.BaudRate = static_cast<DWORD>(_baudRate);
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    if (!SetCommState(handle, &dcb)) {
        const DWORD error = GetLastError();
        CloseHandle(handle);
        _lastError = QStringLiteral("SetCommState(%1) failed: %2").arg(_portName).arg(error);
        _trace(_lastError);
        qCWarning(TcsCameraBridgeLog) << _lastError;
        emit statusChanged();
        return;
    }

    COMMTIMEOUTS timeouts{};
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier = 0;
    timeouts.ReadTotalTimeoutConstant = 0;
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = 100;
    SetCommTimeouts(handle, &timeouts);
    SetupComm(handle, 8192, 8192);
    PurgeComm(handle, PURGE_RXCLEAR | PURGE_TXCLEAR);
    EscapeCommFunction(handle, SETDTR);
    EscapeCommFunction(handle, SETRTS);
    _nativeHandle = reinterpret_cast<quintptr>(handle);
#else
    _serial = new QSerialPort(this);
    _serial->setPortName(_portName);
    _serial->setBaudRate(_baudRate);
    _serial->setDataBits(QSerialPort::Data8);
    _serial->setParity(QSerialPort::NoParity);
    _serial->setStopBits(QSerialPort::OneStop);
    _serial->setFlowControl(QSerialPort::NoFlowControl);
    connect(_serial, &QSerialPort::readyRead, this, &TcsCameraBridge::_readAvailable);
    connect(_serial, &QSerialPort::errorOccurred, this,
            [this](QSerialPort::SerialPortError error) { _serialError(static_cast<int>(error)); });

    if (!_serial->open(QIODevice::ReadWrite)) {
        _lastError = _serial->errorString();
        qCWarning(TcsCameraBridgeLog) << "Failed to open TCS serial port" << _portName << _lastError;
        emit statusChanged();
        return;
    }

    _serial->setDataTerminalReady(true);
    _serial->setRequestToSend(true);
#endif
    _lastError.clear();
    _pollTimer.start();
    qCInfo(TcsCameraBridgeLog) << "TCS bridge listening" << _portName << _baudRate
                               << "image" << _imageWidth << "x" << _imageHeight
                               << "camera component" << _cameraComponent;
    _trace(QStringLiteral("open port=%1 baud=%2 image=%3x%4 camera_component=%5")
               .arg(_portName).arg(_baudRate).arg(_imageWidth).arg(_imageHeight).arg(_cameraComponent));
    emit statusChanged();
}

void TcsCameraBridge::_readAvailable()
{
#ifdef Q_OS_WIN
    if (_nativeHandle == 0) {
        return;
    }
    HANDLE handle = reinterpret_cast<HANDLE>(_nativeHandle);
    DWORD errors = 0;
    COMSTAT status{};
    if (!ClearCommError(handle, &errors, &status)) {
        _lastError = QStringLiteral("ClearCommError(%1) failed: %2").arg(_portName).arg(GetLastError());
        emit statusChanged();
        return;
    }
    while (status.cbInQue > 0) {
        char chunk[4096];
        const DWORD requested = std::min<DWORD>(status.cbInQue, sizeof(chunk));
        DWORD bytesRead = 0;
        if (!ReadFile(handle, chunk, requested, &bytesRead, nullptr)) {
            _lastError = QStringLiteral("ReadFile(%1) failed: %2").arg(_portName).arg(GetLastError());
            emit statusChanged();
            return;
        }
        if (bytesRead == 0) {
            break;
        }
        _buffer.append(chunk, static_cast<qsizetype>(bytesRead));
        if (!ClearCommError(handle, &errors, &status)) {
            break;
        }
    }
#else
    if (!_serial || !_serial->isOpen() || _serial->bytesAvailable() <= 0) {
        return;
    }
    _buffer.append(_serial->readAll());
#endif
    _processBuffer();
}

void TcsCameraBridge::_serialError(int error)
{
#ifdef Q_OS_WIN
    Q_UNUSED(error)
#else
    if (error == static_cast<int>(QSerialPort::NoError)) {
        return;
    }
    _lastError = _serial ? _serial->errorString() : QStringLiteral("Serial port unavailable");
    qCWarning(TcsCameraBridgeLog) << "TCS serial error" << error << _lastError;
    emit statusChanged();
#endif
}

void TcsCameraBridge::_processBuffer()
{
    const QByteArray header {Header0, Header1};
    while (true) {
        const int headerIndex = _buffer.indexOf(header);
        if (headerIndex < 0) {
            if (_buffer.endsWith(Header0)) {
                _buffer = QByteArray(1, Header0);
            } else {
                _buffer.clear();
            }
            return;
        }
        if (headerIndex > 0) {
            _buffer.remove(0, headerIndex);
        }
        if (_buffer.size() < 3) {
            return;
        }

        const int totalSize = static_cast<unsigned char>(_buffer.at(2)) + 4;
        if (totalSize < 5 || totalSize > 260) {
            ++_invalidFrames;
            _buffer.remove(0, 1);
            emit statisticsChanged();
            continue;
        }
        if (_buffer.size() < totalSize) {
            return;
        }

        const QByteArray frame = _buffer.left(totalSize);
        _buffer.remove(0, totalSize);
        if (!_validChecksum(frame)) {
            ++_invalidFrames;
            emit statisticsChanged();
            continue;
        }

        ++_validFrames;
        _trace(QStringLiteral("valid_frame size=%1 frame_id=0x%2 command=0x%3")
                   .arg(frame.size())
                   .arg(static_cast<unsigned char>(frame.at(3)), 2, 16, QLatin1Char('0'))
                   .arg(static_cast<unsigned char>(frame.at(4)), 2, 16, QLatin1Char('0')));
        if (frame.size() == PointFrameSize &&
            static_cast<unsigned char>(frame.at(3)) == 0x00 &&
            static_cast<unsigned char>(frame.at(4)) == 0x06) {
            _processPointFrame(frame);
        }
        emit statisticsChanged();
    }
}

bool TcsCameraBridge::_validChecksum(const QByteArray &frame)
{
    if (frame.size() < 5) {
        return false;
    }
    quint8 value = 0;
    for (int i = 2; i < frame.size() - 1; ++i) {
        value ^= static_cast<quint8>(frame.at(i));
    }
    value = static_cast<quint8>(~value);
    return value == static_cast<quint8>(frame.back());
}

void TcsCameraBridge::_processPointFrame(const QByteArray &frame)
{
    const qint16 x = qFromBigEndian<qint16>(reinterpret_cast<const uchar *>(frame.constData() + PointXOffset));
    const qint16 y = qFromBigEndian<qint16>(reinterpret_cast<const uchar *>(frame.constData() + PointYOffset));
    ++_pointFrames;
    _lastX = x;
    _lastY = y;
    _lastNormalizedX = std::clamp(0.5 + static_cast<double>(x) / _imageWidth, 0.0, 1.0);
    _lastNormalizedY = std::clamp(0.5 + static_cast<double>(y) / _imageHeight, 0.0, 1.0);
    emit pointChanged();
    qCDebug(TcsCameraBridgeLog) << "TCS point frame" << x << y
                                << "normalized" << _lastNormalizedX << _lastNormalizedY;
    _trace(QStringLiteral("point x=%1 y=%2 normalized_x=%3 normalized_y=%4")
               .arg(x).arg(y).arg(_lastNormalizedX, 0, 'f', 7).arg(_lastNormalizedY, 0, 'f', 7));

    const bool isSecondClick = _hasPendingPoint && _pendingTimer.isValid() &&
                               _pendingTimer.elapsed() <= _doubleClickMs &&
                               std::abs(static_cast<int>(x) - _pendingX) <= _coordinateTolerance &&
                               std::abs(static_cast<int>(y) - _pendingY) <= _coordinateTolerance;
    if (isSecondClick) {
        _hasPendingPoint = false;
        ++_doubleClicks;
        _trace(QStringLiteral("double_click x=%1 y=%2").arg(x).arg(y));
        _sendTrackPoint(x, y);
        return;
    }

    _pendingX = x;
    _pendingY = y;
    _hasPendingPoint = true;
    _pendingTimer.restart();
}

void TcsCameraBridge::_sendTrackPoint(qint16 x, qint16 y)
{
    Vehicle *vehicle = MultiVehicleManager::instance()->activeVehicle();
    if (!vehicle) {
        _lastError = QStringLiteral("TCS double-click received, but no active vehicle is connected");
        _trace(_lastError);
        qCWarning(TcsCameraBridgeLog) << _lastError << "point" << x << y;
        emit statusChanged();
        emit statisticsChanged();
        return;
    }

    const SharedLinkInterfacePtr sharedLink = vehicle->vehicleLinkManager()->primaryLink().lock();
    if (!sharedLink) {
        _lastError = QStringLiteral("TCS double-click received, but the active vehicle has no primary link");
        _trace(_lastError);
        qCWarning(TcsCameraBridgeLog) << _lastError;
        emit statusChanged();
        emit statisticsChanged();
        return;
    }

    const float normalizedX = static_cast<float>(std::clamp(0.5 + static_cast<double>(x) / _imageWidth, 0.0, 1.0));
    const float normalizedY = static_cast<float>(std::clamp(0.5 + static_cast<double>(y) / _imageHeight, 0.0, 1.0));
    mavlink_message_t message;
    mavlink_msg_command_long_pack_chan(
        static_cast<uint8_t>(MAVLinkProtocol::instance()->getSystemId()),
        static_cast<uint8_t>(MAVLinkProtocol::getComponentId()),
        sharedLink->mavlinkChannel(),
        &message,
        static_cast<uint8_t>(vehicle->id()),
        static_cast<uint8_t>(_cameraComponent),
        MAV_CMD_CAMERA_TRACK_POINT,
        0,
        normalizedX,
        normalizedY,
        _pointRadius,
        0.f, 0.f, 0.f, 0.f);

    if (!vehicle->sendMessageOnLinkThreadSafe(sharedLink.get(), message)) {
        _lastError = QStringLiteral("Failed to write MAV_CMD_CAMERA_TRACK_POINT to the vehicle link");
        _trace(_lastError);
        qCWarning(TcsCameraBridgeLog) << _lastError;
        emit statusChanged();
        emit statisticsChanged();
        return;
    }

    _lastError.clear();
    ++_forwardedCommands;
    _trace(QStringLiteral("forwarded command=%1 target=%2:%3 normalized_x=%4 normalized_y=%5")
               .arg(MAV_CMD_CAMERA_TRACK_POINT).arg(vehicle->id()).arg(_cameraComponent)
               .arg(normalizedX, 0, 'f', 7).arg(normalizedY, 0, 'f', 7));
    qCInfo(TcsCameraBridgeLog).nospace()
        << "TCS double-click -> MAV_CMD_CAMERA_TRACK_POINT raw=(" << x << ',' << y
        << ") normalized=(" << normalizedX << ',' << normalizedY << ") target="
        << vehicle->id() << ':' << _cameraComponent << " tx=" << _forwardedCommands;
    emit statusChanged();
    emit statisticsChanged();
}

void TcsCameraBridge::_trace(const QString &message) const
{
    if (_traceFilePath.isEmpty()) {
        return;
    }
    QFile file(_traceFilePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text)) {
        return;
    }
    QTextStream stream(&file);
    stream << QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss.zzz "))
           << message << Qt::endl;
}
