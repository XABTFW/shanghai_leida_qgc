/****************************************************************************
 *
 * RadarBridge 实现: 反无雷达协议帧(UDP) -> MAVLink UAV_INFO -> 飞控
 *
 ****************************************************************************/

#include "RadarBridge.h"

#include "MAVLinkProtocol.h"
#include "MAVLinkLib.h"
#include "MultiVehicleManager.h"
#include "Vehicle.h"
#include "VehicleLinkManager.h"
#include "LinkInterface.h"
#include "QGCLoggingCategory.h"
#include "FirmwarePlugin/PX4/px4_custom_mode.h"

#include <QtCore/QByteArray>
#include <QtCore/QDateTime>
#include <QtCore/QJsonDocument>
#include <QtCore/QJsonObject>
#include <QtCore/QString>
#include <QtCore/QVariantMap>
#include <QtCore/qapplicationstatic.h>
#include <QtNetwork/QHostAddress>
#include <QtNetwork/QUdpSocket>

#include <cstring>
#include <cmath>

QGC_LOGGING_CATEGORY(RadarBridgeLog, "qgc.radarbridge")

// ---- 反无雷达协议常量 (与 PX4 target_frame_codec 一致) ----
namespace {
constexpr uint8_t  FRAME_HEADER         = 0xFD;
constexpr uint8_t  PAYLOAD_LENGTH_FIELD = 0x10;
constexpr uint8_t  MESSAGE_TYPE         = 0x01;
constexpr uint8_t  RESERVED             = 0x01;
constexpr int      HEADER_SIZE          = 19; // 8-byte (u64) time field
constexpr int      TARGET_SIZE          = 50;
constexpr int      CRC_SIZE             = 2;
constexpr int      MAX_DATAGRAM_SIZE    = 1472;
constexpr int      MAX_TARGETS          = (MAX_DATAGRAM_SIZE - HEADER_SIZE - CRC_SIZE) / TARGET_SIZE;

// ---- UAV_INFO (common.xml id=12921, mavgen crc_extra=100) ----
constexpr uint32_t UAV_INFO_MSG_ID    = 12921;
constexpr uint8_t  UAV_INFO_CRC_EXTRA = 100;
constexpr uint8_t  UAV_INFO_LEN       = 45;

// Radar forwarding protocol (雷达转发协议.docx).
constexpr quint16 FORWARD_TARGET_ID = 1; // TargetId is UShort; the name is carried in BatchName.
constexpr quint16 FORWARD_PORT      = 19800;
constexpr uint8_t FORWARD_HEADER_0  = 0xFF;
constexpr uint8_t FORWARD_HEADER_1  = 0x00;
constexpr uint8_t FORWARD_TAIL      = 0xEE;
constexpr uint16_t QUICK_TARGET_ID  = 1;
constexpr double QUICK_TAKEOFF_ALT_M = 10.0;
constexpr double QUICK_ALT_READY_M   = 9.0;
constexpr double QUICK_CLIMB_STABLE_M_S = 0.8;
constexpr qint64 QUICK_TARGET_FRESH_MS = 1000;

inline uint16_t get_u16(const uint8_t *b, int off)
{
    return static_cast<uint16_t>(b[off]) | static_cast<uint16_t>(b[off + 1] << 8);
}
inline uint32_t get_u32(const uint8_t *b, int off)
{
    return static_cast<uint32_t>(b[off]) | (static_cast<uint32_t>(b[off + 1]) << 8) |
           (static_cast<uint32_t>(b[off + 2]) << 16) | (static_cast<uint32_t>(b[off + 3]) << 24);
}
inline float get_float(const uint8_t *b, int off)
{
    uint32_t bits = get_u32(b, off);
    float v = 0.f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}
inline int frame_size(int count) { return HEADER_SIZE + count * TARGET_SIZE + CRC_SIZE; }
} // namespace

Q_APPLICATION_STATIC(RadarBridge, _radarBridgeInstance);

RadarBridge::RadarBridge(QObject *parent)
    : QObject(parent)
{
    _receivingTimer.setSingleShot(true);
    _receivingTimer.setInterval(3000);
    connect(&_receivingTimer, &QTimer::timeout, this, [this]() {
        _receiving = false;
        emit statusChanged();
    });

    _forwardReportTimer.setInterval(500);
    connect(&_forwardReportTimer, &QTimer::timeout, this, &RadarBridge::_sendVehicleReport);
    _forwardHeartbeatTimer.setInterval(1000);
    connect(&_forwardHeartbeatTimer, &QTimer::timeout, this, &RadarBridge::_sendHeartbeat);

    _quickTimer.setInterval(200);
    connect(&_quickTimer, &QTimer::timeout, this, &RadarBridge::_updateQuickWorkflow);
}

RadarBridge::~RadarBridge()
{
}

RadarBridge *RadarBridge::instance()
{
    return _radarBridgeInstance();
}

QString RadarBridge::crcModeName() const
{
    switch (_crcMode) {
    case CrcMode::None:
        return QStringLiteral("None");
    case CrcMode::Modbus:
        return QStringLiteral("Modbus");
    case CrcMode::CcittFalse:
        return QStringLiteral("CCITT-FALSE");
    case CrcMode::X25:
        return QStringLiteral("X25-RAW-LE");
    }
    return QStringLiteral("Unknown");
}

void RadarBridge::init()
{
    // 环境变量可覆盖默认监听端口与 CRC 模式
    const QByteArray portEnv = qgetenv("QGC_RADAR_PORT");
    if (!portEnv.isEmpty()) {
        bool ok = false;
        const uint p = portEnv.toUInt(&ok);
        if (ok && p > 0 && p <= 65535) {
            _listenPort = static_cast<quint16>(p);
        }
    }

    const QByteArray crcEnv = qgetenv("QGC_RADAR_CRC");
    if (!crcEnv.isEmpty()) {
        const QString c = QString::fromLatin1(crcEnv).trimmed().toLower();
        if (c == "none")        { _crcMode = CrcMode::None; }
        else if (c == "modbus") { _crcMode = CrcMode::Modbus; }
        else if (c == "ccitt" || c == "ccitt-false") { _crcMode = CrcMode::CcittFalse; }
        else if (c == "x25")    { _crcMode = CrcMode::X25; }
    }

    if (!_forwardSocket) {
        _forwardSocket = new QUdpSocket(this);
    }
    _forwardReportTimer.start();
    _forwardHeartbeatTimer.start();
    connect(MultiVehicleManager::instance(), &MultiVehicleManager::activeVehicleChanged,
            this, &RadarBridge::_activeVehicleChanged, Qt::UniqueConnection);
    _activeVehicleChanged(MultiVehicleManager::instance()->activeVehicle());

    if (_socket) {
        return;
    }

    _socket = new QUdpSocket(this);
    if (!_socket->bind(QHostAddress::AnyIPv4, _listenPort, QUdpSocket::ShareAddress)) {
        _lastError = _socket->errorString();
        qCWarning(RadarBridgeLog) << "绑定 UDP 端口失败" << _listenPort << _socket->errorString();
        delete _socket;
        _socket = nullptr;
        emit statusChanged();
        return;
    }

    connect(_socket, &QUdpSocket::readyRead, this, &RadarBridge::_readPendingDatagrams);
    _lastError.clear();
    emit statusChanged();
    qCInfo(RadarBridgeLog) << "RadarBridge 监听雷达协议帧 UDP 端口" << _listenPort
                           << "CRC=" << static_cast<int>(_crcMode);
}

void RadarBridge::_activeVehicleChanged(Vehicle *vehicle)
{
    if (_forwardVehicle.data() == vehicle) {
        return;
    }

    if (_quickActive) {
        _stopQuickWorkflow(QStringLiteral("飞控连接发生变化，快捷流程已终止"), false);
    }

    if (_armedConnection) {
        disconnect(_armedConnection);
        _armedConnection = QMetaObject::Connection();
    }

    _forwardVehicle = vehicle;
    _rendezvousTargetValid = false;
    _quickResumeAvailable = false;
    _vehicleWasArmed = vehicle && vehicle->armed();
    _forwardLastError.clear();
    emit forwardingChanged();
    emit quickWorkflowChanged();

    if (vehicle) {
        _armedConnection = connect(vehicle, &Vehicle::armedChanged,
                                   this, &RadarBridge::_activeVehicleArmedChanged);
        qCInfo(RadarBridgeLog) << "开始向雷达转发活动无人机位置, 设备编号 QD-UAV01";
    } else {
        qCInfo(RadarBridgeLog) << "没有活动无人机, 暂停向雷达转发位置";
    }
}

void RadarBridge::_activeVehicleArmedChanged(bool armed)
{
    _vehicleWasArmed = armed;

    if (!armed) {
        _quickResumeAvailable = false;
    }

    emit quickWorkflowChanged();
}

bool RadarBridge::quickCanResume() const
{
    const Vehicle *const vehicle = _forwardVehicle.data();
    return !_quickActive && _quickResumeAvailable && vehicle && vehicle->px4Firmware()
           && vehicle->armed() && vehicle->flying() && quickTargetFresh();
}

bool RadarBridge::quickTargetFresh() const
{
    const qint64 lastSeen = _latestActiveTargetTimes.value(QUICK_TARGET_ID, 0);
    return lastSeen > 0 && (QDateTime::currentMSecsSinceEpoch() - lastSeen) <= QUICK_TARGET_FRESH_MS;
}

bool RadarBridge::startQuickRendezvous()
{
    Vehicle *const vehicle = _forwardVehicle.data();

    if (_quickActive) {
        return false;
    }

    if (!vehicle || vehicle->isOfflineEditingVehicle() || !vehicle->px4Firmware()) {
        _setQuickState(QStringLiteral("启动失败：需要连接PX4飞控"));
        return false;
    }

    if (vehicle->armed() || vehicle->flying()) {
        _setQuickState(QStringLiteral("启动失败：快捷起飞要求飞机在地面且未解锁"));
        return false;
    }

    if (!vehicle->coordinate().isValid() || !std::isfinite(vehicle->altitudeAMSL()->rawValue().toDouble())) {
        _setQuickState(QStringLiteral("启动失败：GPS或高度数据无效"));
        return false;
    }

    _quickActive = true;
    _quickPhase = QuickPhase::TakingOff;
    _quickOffboardSeen = false;
    _quickTakeoffModeSeen = false;
    _quickResumeAvailable = false;
    _quickCommandStep = 0;
    _rendezvousTargetValid = false;
    _quickElapsed.restart();
    _quickStableElapsed.invalidate();
    _quickStepElapsed.invalidate();
    _quickTimer.start();
    _setQuickState(QStringLiteral("正在起飞至相对高度10米"));
    vehicle->guidedModeTakeoff(QUICK_TAKEOFF_ALT_M);
    return true;
}

bool RadarBridge::resumeQuickRendezvous()
{
    Vehicle *const vehicle = _forwardVehicle.data();

    if (_quickActive || !_quickResumeAvailable) {
        return false;
    }

    if (!vehicle || vehicle->isOfflineEditingVehicle() || !vehicle->px4Firmware()) {
        _setQuickState(QStringLiteral("继续失败：需要连接PX4飞控"));
        return false;
    }

    if (!vehicle->armed() || !vehicle->flying()) {
        _setQuickState(QStringLiteral("继续失败：飞机必须已解锁并处于飞行中"));
        return false;
    }

    if (!quickTargetFresh() || !_latestActiveTargets.contains(QUICK_TARGET_ID)) {
        _setQuickState(QStringLiteral("继续失败：目标1雷达数据无效或已超时"));
        return false;
    }

    if (!vehicle->pauseVehicleSupported()) {
        _setQuickState(QStringLiteral("继续失败：当前飞控不支持位置保持"));
        return false;
    }

    _quickActive = true;
    _quickPhase = QuickPhase::ResumingGuidance;
    _quickOffboardSeen = false;
    _quickTakeoffModeSeen = false;
    _quickCommandStep = 0;
    _quickElapsed.restart();
    _quickStepElapsed.invalidate();
    _quickTimer.start();
    _setQuickState(QStringLiteral("正在进入位置保持，准备继续中制导"));
    vehicle->pauseVehicle();
    return true;
}

void RadarBridge::cancelQuickRendezvous()
{
    if (_quickActive || _quickResumeAvailable) {
        _stopQuickWorkflow(QStringLiteral("快捷中制导已终止，飞机进入位置保持"), true);
    }
}

void RadarBridge::_setQuickState(const QString &text)
{
    if (_quickStateText != text) {
        _quickStateText = text;
        emit quickWorkflowChanged();
    }
}

void RadarBridge::_stopQuickWorkflow(const QString &text, bool pauseVehicle, bool allowResume)
{
    Vehicle *const vehicle = _forwardVehicle.data();

    if (vehicle) {
        _sendShellCommand(vehicle, QByteArrayLiteral("dyt_guidance deactivate\n"));
        // Keep the work-queue module and its shared uORB publishers alive in flight.
        // Removing a trajectory_setpoint publisher here can interrupt the normal
        // FlightModeManager immediately after switching to Land/RTL.
        _sendShellCommand(vehicle, QByteArrayLiteral("cooperative_rendezvous deactivate\n"));

        if (pauseVehicle && vehicle->armed() && vehicle->pauseVehicleSupported()) {
            vehicle->pauseVehicle();
        }
    }

    _quickTimer.stop();
    _quickActive = false;
    _quickPhase = QuickPhase::Idle;
    _quickOffboardSeen = false;
    _quickTakeoffModeSeen = false;
    _quickCommandStep = 0;
    _rendezvousTargetValid = false;
    _quickResumeAvailable = allowResume;
    _setQuickState(text);
    emit quickWorkflowChanged();
}

bool RadarBridge::_quickVehicleInOffboard(const Vehicle *vehicle) const
{
    if (!vehicle || !vehicle->px4Firmware()) {
        return false;
    }

    px4_custom_mode mode{};
    mode.data = vehicle->customMode();
    return mode.main_mode == PX4_CUSTOM_MAIN_MODE_OFFBOARD;
}

bool RadarBridge::_quickVehicleInTakeoffOrHold(const Vehicle *vehicle) const
{
    if (!vehicle || !vehicle->px4Firmware()) {
        return false;
    }

    px4_custom_mode mode{};
    mode.data = vehicle->customMode();
    return mode.main_mode == PX4_CUSTOM_MAIN_MODE_AUTO
           && (mode.sub_mode == PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF
               || mode.sub_mode == PX4_CUSTOM_SUB_MODE_AUTO_LOITER);
}

bool RadarBridge::_quickVehicleInHold(const Vehicle *vehicle) const
{
    if (!vehicle || !vehicle->px4Firmware()) {
        return false;
    }

    px4_custom_mode mode{};
    mode.data = vehicle->customMode();
    return mode.main_mode == PX4_CUSTOM_MAIN_MODE_AUTO
           && mode.sub_mode == PX4_CUSTOM_SUB_MODE_AUTO_LOITER;
}

void RadarBridge::_updateQuickWorkflow()
{
    Vehicle *const vehicle = _forwardVehicle.data();

    if (!_quickActive) {
        _quickTimer.stop();
        return;
    }

    if (!vehicle) {
        _stopQuickWorkflow(QStringLiteral("飞控连接丢失，快捷流程已终止"), false);
        return;
    }

    if (_quickPhase == QuickPhase::TakingOff) {
        if (_quickElapsed.elapsed() > 60000) {
            _stopQuickWorkflow(QStringLiteral("起飞超时，快捷流程已终止"), true);
            return;
        }

        if (!vehicle->armed() && _quickElapsed.elapsed() > 15000) {
            _stopQuickWorkflow(QStringLiteral("飞控未能解锁，快捷流程已终止"), false);
            return;
        }

        const bool takeoffOrHold = _quickVehicleInTakeoffOrHold(vehicle);

        if (takeoffOrHold) {
            _quickTakeoffModeSeen = true;

        } else if (_quickTakeoffModeSeen) {
            _stopQuickWorkflow(QStringLiteral("飞手已切换飞行模式，快捷流程已释放"), false);
            return;
        }

        const double altitude = vehicle->altitudeRelative()->rawValue().toDouble();
        const double climbRate = vehicle->climbRate()->rawValue().toDouble();
        const bool altitudeReady = vehicle->armed() && std::isfinite(altitude) && std::isfinite(climbRate)
                                   && altitude >= QUICK_ALT_READY_M
                                   && std::abs(climbRate) <= QUICK_CLIMB_STABLE_M_S;

        if (!altitudeReady) {
            _quickStableElapsed.invalidate();
            return;
        }

        if (!_quickStableElapsed.isValid()) {
            _quickStableElapsed.start();
            _setQuickState(QStringLiteral("已到达10米，正在确认高度稳定"));
            return;
        }

        if (_quickStableElapsed.elapsed() < 1000) {
            return;
        }

        _quickPhase = QuickPhase::StartingGuidance;
        _quickCommandStep = 0;
        _quickStepElapsed.restart();
        _setQuickState(QStringLiteral("高度稳定，正在启动中制导"));
        return;
    }

    if (_quickPhase == QuickPhase::StartingGuidance) {
        if (!_quickVehicleInTakeoffOrHold(vehicle) && !_quickVehicleInOffboard(vehicle)) {
            _stopQuickWorkflow(QStringLiteral("飞手已切换飞行模式，快捷流程已释放"), false);
            return;
        }

        if (_quickStepElapsed.elapsed() < 350) {
            return;
        }

        bool sent = true;

        if (_quickCommandStep == 0) {
            sent = _sendShellCommand(vehicle, QByteArrayLiteral("dyt_guidance start\n"));

        } else if (_quickCommandStep == 1) {
            _sendRendezvousCommands(vehicle, QUICK_TARGET_ID, true);
            sent = _rendezvousTargetValid;

        } else {
            sent = _sendShellCommand(vehicle, QByteArrayLiteral("dyt_guidance activate-intercept 1\n"));
        }

        if (!sent) {
            _stopQuickWorkflow(QStringLiteral("飞控命令发送失败，快捷流程已终止"), true);
            return;
        }

        ++_quickCommandStep;
        _quickStepElapsed.restart();

        if (_quickCommandStep < 3) {
            return;
        }

        if (quickTargetFresh() && _latestActiveTargets.contains(QUICK_TARGET_ID)) {
            _sendUavInfo(_latestActiveTargets.value(QUICK_TARGET_ID));
        }

        _quickPhase = QuickPhase::Active;
        _quickResumeAvailable = true;
        _quickStepElapsed.restart();
        _setQuickState(quickTargetFresh() ? QStringLiteral("目标1有效，正在进入Offboard")
                                         : QStringLiteral("Offboard等待目标1雷达数据"));
        return;
    }

    if (_quickPhase == QuickPhase::ResumingGuidance) {
        if (!vehicle->armed()) {
            _stopQuickWorkflow(QStringLiteral("飞机已上锁，无法继续中制导"), false);
            return;
        }

        if (!quickTargetFresh() || !_latestActiveTargets.contains(QUICK_TARGET_ID)) {
            _stopQuickWorkflow(QStringLiteral("目标1数据已超时，未继续中制导"), false, true);
            return;
        }

        if (!_quickVehicleInHold(vehicle)) {
            if (_quickElapsed.elapsed() > 10000) {
                _stopQuickWorkflow(QStringLiteral("进入位置保持超时，未继续中制导"), false, true);
            }

            return;
        }

        if (!_quickStepElapsed.isValid()) {
            _quickStepElapsed.start();
            _setQuickState(QStringLiteral("已进入位置保持，正在恢复中制导"));
            return;
        }

        if (_quickStepElapsed.elapsed() < 350) {
            return;
        }

        bool sent = true;

        if (_quickCommandStep == 0) {
            sent = _sendShellCommand(vehicle, QByteArrayLiteral("dyt_guidance start\n"));

        } else if (_quickCommandStep == 1) {
            sent = _sendShellCommand(vehicle, QByteArrayLiteral("cooperative_rendezvous activate\n"));

        } else {
            sent = _sendShellCommand(vehicle, QByteArrayLiteral("dyt_guidance activate-intercept 1\n"));
        }

        if (!sent) {
            _stopQuickWorkflow(QStringLiteral("恢复命令发送失败，未继续中制导"), false, true);
            return;
        }

        ++_quickCommandStep;
        _quickStepElapsed.restart();

        if (_quickCommandStep < 3) {
            return;
        }

        _sendUavInfo(_latestActiveTargets.value(QUICK_TARGET_ID));
        _quickPhase = QuickPhase::Active;
        _quickOffboardSeen = false;
        _setQuickState(QStringLiteral("目标1有效，正在重新进入Offboard"));
        return;
    }

    if (_quickPhase == QuickPhase::Active) {
        if (!vehicle->armed()) {
            _stopQuickWorkflow(QStringLiteral("飞机已上锁，快捷流程结束"), false);
            return;
        }

        const bool offboard = _quickVehicleInOffboard(vehicle);

        if (!offboard && !_quickOffboardSeen && !_quickVehicleInTakeoffOrHold(vehicle)) {
            _stopQuickWorkflow(QStringLiteral("飞手已切换飞行模式，快捷流程已释放"), false);
            return;
        }

        if (offboard) {
            _quickOffboardSeen = true;

        } else if (_quickOffboardSeen) {
            _stopQuickWorkflow(QStringLiteral("飞手已切出Offboard，可点击继续中制导"), false, true);
            return;

        } else if (_quickStepElapsed.elapsed() > 10000) {
            _stopQuickWorkflow(QStringLiteral("进入Offboard超时，快捷流程已终止"), false);
            return;
        }

        _setQuickState(quickTargetFresh() ? (_quickOffboardSeen ? QStringLiteral("中制导已启用，正在跟踪目标1")
                                                                 : QStringLiteral("目标1有效，正在进入Offboard"))
                                         : (_quickOffboardSeen ? QStringLiteral("Offboard等待目标1雷达数据")
                                                               : QStringLiteral("正在进入Offboard，等待目标1")));
    }
}

QByteArray RadarBridge::_buildForwardDatagram(quint16 dataType, const QJsonObject &data) const
{
    QJsonObject root;
    root.insert(QStringLiteral("DataType"), static_cast<int>(dataType));
    root.insert(QStringLiteral("Data"), data);

    const QByteArray json = QJsonDocument(root).toJson(QJsonDocument::Compact);
    QByteArray datagram;
    datagram.reserve(json.size() + 4);
    datagram.append(static_cast<char>(FORWARD_HEADER_0));
    datagram.append(static_cast<char>(FORWARD_HEADER_1));
    datagram.append(json);

    uint8_t checksum = 0;
    for (const char byte : datagram) {
        checksum = static_cast<uint8_t>(checksum + static_cast<uint8_t>(static_cast<unsigned char>(byte)));
    }
    datagram.append(static_cast<char>(checksum));
    datagram.append(static_cast<char>(FORWARD_TAIL));
    return datagram;
}

bool RadarBridge::_sendForwardDatagram(const QByteArray &datagram, const char *description)
{
    if (!_forwardSocket || datagram.isEmpty()) {
        return false;
    }

    const qint64 written = _forwardSocket->writeDatagram(datagram,
                                                          QHostAddress(QStringLiteral("192.168.1.2")),
                                                          FORWARD_PORT);
    if (written != datagram.size()) {
        _forwardLastError = _forwardSocket->errorString();
        if (_forwardLastError.isEmpty()) {
            _forwardLastError = QStringLiteral("UDP datagram write failed");
        }
        qCWarning(RadarBridgeLog) << "向雷达发送" << description << "失败:" << _forwardLastError;
        emit forwardingChanged();
        return false;
    }

    if (!_forwardLastError.isEmpty()) {
        _forwardLastError.clear();
        emit forwardingChanged();
    }
    return true;
}

void RadarBridge::_sendHeartbeat()
{
    Vehicle *const vehicle = _forwardVehicle.data();
    if (!vehicle || vehicle->isOfflineEditingVehicle()) {
        return;
    }

    QJsonObject data;
    data.insert(QStringLiteral("DeviceNo"), QStringLiteral("QD-UAV01"));
    data.insert(QStringLiteral("TimeStamp"), QDateTime::currentMSecsSinceEpoch());
    if (_sendForwardDatagram(_buildForwardDatagram(1000, data), "心跳")) {
        ++_forwardedHeartbeats;
        emit forwardingStatisticsChanged();
    }
}

void RadarBridge::_sendVehicleReport()
{
    Vehicle *const vehicle = _forwardVehicle.data();
    if (!vehicle || vehicle->isOfflineEditingVehicle()) {
        return;
    }

    const QGeoCoordinate coordinate = vehicle->coordinate();
    if (!coordinate.isValid()) {
        return;
    }

    const auto finiteOrZero = [](double value) {
        return std::isfinite(value) ? value : 0.0;
    };
    const double latitude = finiteOrZero(coordinate.latitude());
    const double longitude = finiteOrZero(coordinate.longitude());
    // The radar protocol expects absolute altitude (AMSL), in metres.
    const double altitudeAmsl = vehicle->altitudeAMSL()->rawValue().toDouble();
    if (!std::isfinite(altitudeAmsl)) {
        return;
    }
    const double groundSpeed = std::abs(finiteOrZero(vehicle->groundSpeed()->rawValue().toDouble()));

    QJsonObject data;
    data.insert(QStringLiteral("DeviceNo"), QStringLiteral("QD-UAV01"));
    data.insert(QStringLiteral("TargetId"), static_cast<int>(FORWARD_TARGET_ID));
    data.insert(QStringLiteral("BatchName"), QStringLiteral("火箭机01"));
    data.insert(QStringLiteral("Lon"), longitude);
    data.insert(QStringLiteral("Lat"), latitude);
    data.insert(QStringLiteral("Hei"), altitudeAmsl);
    data.insert(QStringLiteral("Rcs"), 0.0);
    data.insert(QStringLiteral("Speed"), groundSpeed);
    data.insert(QStringLiteral("SpeedX"), 0.0);
    data.insert(QStringLiteral("SpeedY"), 0.0);
    data.insert(QStringLiteral("SpeedZ"), 0.0);
    data.insert(QStringLiteral("HeadDir"), 0.0);
    data.insert(QStringLiteral("TargetType"), 2); // fixed-wing aircraft
    data.insert(QStringLiteral("TimeStamp"), QDateTime::currentMSecsSinceEpoch());

    if (_sendForwardDatagram(_buildForwardDatagram(0, data), "目标位置")) {
        ++_forwardedReports;
        emit forwardingStatisticsChanged();
    }
}

void RadarBridge::_readPendingDatagrams()
{
    while (_socket && _socket->hasPendingDatagrams()) {
        QByteArray datagram;
        datagram.resize(static_cast<int>(_socket->pendingDatagramSize()));
        QHostAddress senderAddress;
        quint16 senderPort = 0;
        const qint64 n = _socket->readDatagram(datagram.data(), datagram.size(), &senderAddress, &senderPort);
        if (n <= 0) {
            continue;
        }

        const QString endpoint = QStringLiteral("%1:%2").arg(senderAddress.toString()).arg(senderPort);
        const QString packetTime = QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss.zzz"));
        const bool statusWasChanged = endpoint != _sourceEndpoint || packetTime != _lastPacketTime;
        _sourceEndpoint = endpoint;
        _lastPacketTime = packetTime;
        _lastDatagramBytes = static_cast<int>(n);
        _receiving = true;
        _receivingTimer.start();
        if (statusWasChanged) {
            emit statusChanged();
        }
        _processRadarFrame(reinterpret_cast<const uint8_t *>(datagram.constData()),
                           static_cast<int>(n));
    }
}

void RadarBridge::_processRadarFrame(const uint8_t *buffer, int length)
{
    RadarTarget targets[MAX_TARGETS];
    int count = 0;

    if (!_decodeRadarFrame(buffer, length, targets, MAX_TARGETS, count)) {
        ++_dropped;
        emit statisticsChanged();
        if ((_dropped % 100) == 1) {
            qCWarning(RadarBridgeLog) << "丢弃无效雷达帧, 累计" << _dropped;
        }
        return;
    }

    ++_rxFrames;
    qCDebug(RadarBridgeLog) << "收到雷达帧, 目标数" << count << "rx_frames" << _rxFrames;

    QVariantList targetList;
    targetList.reserve(count);
    for (int i = 0; i < count; ++i) {
        const RadarTarget &target = targets[i];
        const double latitude = static_cast<double>(target.latitude_e7) * 1e-7;
        const double longitude = static_cast<double>(target.longitude_e7) * 1e-7;
        const bool active = target.delete_flag == 0;
        const QGeoCoordinate coordinate(latitude, longitude, target.altitude_m);
        QList<QGeoCoordinate> &history = _targetTrajectories[target.target_id];

        // A delete record ends the current track. If this id is seen again later,
        // start a new track instead of joining two unrelated flights.
        if (active) {
            if (!_targetWasActive.value(target.target_id, false)) {
                history.clear();
            }
            if (coordinate.isValid() && (history.isEmpty() || history.constLast().distanceTo(coordinate) >= 0.5)) {
                history.append(coordinate);
                if (history.size() > MaxTrajectoryPoints) {
                    history.removeFirst();
                }
            }
            _targetWasActive.insert(target.target_id, true);
            _latestActiveTargets.insert(target.target_id, target);
            _latestActiveTargetTimes.insert(target.target_id, QDateTime::currentMSecsSinceEpoch());

            if (target.target_id == QUICK_TARGET_ID) {
                emit quickWorkflowChanged();
            }
        } else {
            _targetWasActive.insert(target.target_id, false);
            _latestActiveTargets.remove(target.target_id);
            _latestActiveTargetTimes.remove(target.target_id);

            if (target.target_id == QUICK_TARGET_ID) {
                emit quickWorkflowChanged();
            }
        }

        QVariantList trajectory;
        trajectory.reserve(history.size());
        for (const QGeoCoordinate &point : history) {
            trajectory.append(QVariant::fromValue(point));
        }

        const double vectorSpeed = std::sqrt(static_cast<double>(target.vx_m_s) * target.vx_m_s +
                                             static_cast<double>(target.vy_m_s) * target.vy_m_s +
                                             static_cast<double>(target.vz_m_s) * target.vz_m_s);
        targetList.append(QVariantMap {
            {QStringLiteral("targetId"), target.target_id},
            {QStringLiteral("active"), active},
            {QStringLiteral("deleteFlag"), target.delete_flag},
            {QStringLiteral("latitude"), latitude},
            {QStringLiteral("longitude"), longitude},
            {QStringLiteral("coordinate"), QVariant::fromValue(coordinate)},
            {QStringLiteral("trajectory"), trajectory},
            {QStringLiteral("altitudeM"), target.altitude_m},
            {QStringLiteral("protocolAltitudeM"), static_cast<double>(target.altitude_mm) / 1000.0},
            {QStringLiteral("speedMps"), target.speed_m_s},
            {QStringLiteral("vectorSpeedMps"), vectorSpeed},
            {QStringLiteral("vxMps"), target.vx_m_s},
            {QStringLiteral("vyMps"), target.vy_m_s},
            {QStringLiteral("vzMps"), target.vz_m_s},
            {QStringLiteral("trackType"), target.track_type},
            {QStringLiteral("targetAttribute"), target.target_attribute},
        });

        if (targets[i].delete_flag != 0) {
            if (_rendezvousTargetValid && _rendezvousTargetId == targets[i].target_id) {
                // Allow the same radar id to trigger a new command if it is
                // removed and later appears again.
                _rendezvousTargetValid = false;
            }
            if (_latestRadarTargetValid && _latestRadarTargetId == targets[i].target_id) {
                _latestRadarTargetValid = false;
            }
            continue;
        }
        _sendUavInfo(targets[i]);
        _latestRadarTargetId = targets[i].target_id;
        _latestRadarTargetValid = true;
    }

    _targets = targetList;
    emit targetsChanged();
    emit statisticsChanged();
}

bool RadarBridge::_sendShellCommand(Vehicle *vehicle, const QByteArray &command)
{
    if (!vehicle || command.isEmpty() || command.size() > MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN) {
        return false;
    }

    const SharedLinkInterfacePtr sharedLink = vehicle->vehicleLinkManager()->primaryLink().lock();
    if (!sharedLink) {
        qCDebug(RadarBridgeLog) << "无法发送 rendezvous 命令: 飞控主链路不可用";
        return false;
    }

    QByteArray payload(command);
    const int commandSize = payload.size();
    payload.append(MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN - commandSize, '\0');

    mavlink_message_t message{};
    mavlink_msg_serial_control_pack_chan(
        static_cast<uint8_t>(MAVLinkProtocol::instance()->getSystemId()),
        static_cast<uint8_t>(MAVLinkProtocol::getComponentId()),
        sharedLink->mavlinkChannel(),
        &message,
        SERIAL_CONTROL_DEV_SHELL,
        SERIAL_CONTROL_FLAG_EXCLUSIVE | SERIAL_CONTROL_FLAG_RESPOND | SERIAL_CONTROL_FLAG_MULTI,
        0,
        0,
        static_cast<uint8_t>(commandSize),
        reinterpret_cast<const uint8_t *>(payload.constData()),
        static_cast<uint8_t>(vehicle->id()),
        static_cast<uint8_t>(vehicle->defaultComponentId()));

    return vehicle->sendMessageOnLinkThreadSafe(sharedLink.get(), message);
}

void RadarBridge::_sendRendezvousCommands(Vehicle *vehicle, uint16_t targetId, bool force)
{
    if (!vehicle || vehicle->isOfflineEditingVehicle() ||
        (!force && _rendezvousTargetValid && _rendezvousTargetId == targetId)) {
        return;
    }

    const QByteArray stopCommand = QByteArrayLiteral("cooperative_rendezvous stop\n");
    const QByteArray startCommand = QByteArrayLiteral("cooperative_rendezvous start -r rendezvous -t ")
                                     + QByteArray::number(targetId)
                                     + QByteArrayLiteral(" -T 15 -Q\n");

    // Mark the id only after both commands have been accepted by the link.
    // A later radar frame retries the complete pair if either send fails.
    if (_sendShellCommand(vehicle, stopCommand) && _sendShellCommand(vehicle, startCommand)) {
        _rendezvousTargetId = targetId;
        _rendezvousTargetValid = true;
        qCInfo(RadarBridgeLog).nospace()
            << "已向飞控发送 rendezvous 命令, 雷达目标 ID=" << targetId;
    }
}

bool RadarBridge::_decodeRadarFrame(const uint8_t *buffer, int length, RadarTarget *targets,
                                    int targetCapacity, int &targetCount)
{
    targetCount = 0;
    if (!buffer || length < frame_size(1)) { return false; }
    if (buffer[0] != FRAME_HEADER || buffer[3] != MESSAGE_TYPE || buffer[4] != RESERVED) { return false; }
    if (buffer[5] != 0xC5 || buffer[6] != 0xCE || buffer[7] != 0xC2) { return false; }
    if (buffer[1] != PAYLOAD_LENGTH_FIELD) { return false; }

    const int count = buffer[18];
    if (count == 0 || count > MAX_TARGETS || count > targetCapacity) { return false; }

    const int expected = frame_size(count);
    if (length != expected || static_cast<int>(get_u16(buffer, 16)) != expected) { return false; }

    if (_crcMode != CrcMode::None) {
        const uint16_t got = get_u16(buffer, length - CRC_SIZE);
        const uint16_t calc = _crc16(_crcMode, buffer, length - CRC_SIZE);
        if (got != calc) { return false; }
    }

    for (int i = 0; i < count; ++i) {
        const uint8_t *t = &buffer[HEADER_SIZE + i * TARGET_SIZE];
        RadarTarget &out = targets[i];
        out.longitude_e7     = static_cast<int32_t>(get_u32(t, 0));
        out.latitude_e7      = static_cast<int32_t>(get_u32(t, 4));
        out.altitude_mm      = static_cast<int32_t>(get_u32(t, 8));
        out.target_id        = get_u16(t, 12);
        out.delete_flag      = get_u16(t, 14);
        out.speed_m_s        = get_float(t, 16);
        out.altitude_m       = get_float(t, 32);
        out.track_type       = t[36];
        out.target_attribute = t[37];
        out.vx_m_s           = get_float(t, 38);
        out.vy_m_s           = get_float(t, 42);
        out.vz_m_s           = get_float(t, 46);
    }
    targetCount = count;
    return true;
}

void RadarBridge::_sendUavInfo(const RadarTarget &target)
{
    Vehicle *vehicle = MultiVehicleManager::instance()->activeVehicle();
    if (!vehicle) {
        qCDebug(RadarBridgeLog) << "无 active vehicle, 丢弃目标" << target.target_id;
        return;
    }

    WeakLinkInterfacePtr weakLink = vehicle->vehicleLinkManager()->primaryLink();
    if (weakLink.expired()) {
        return;
    }
    SharedLinkInterfacePtr sharedLink = weakLink.lock();
    if (!sharedLink) {
        return;
    }

    // 组装 UAV_INFO 45 字节载荷 (线序: mavid,group_id,lat,lon,yaw,yaw_speed,
    // rel_alt,vx,vy,vz,land 均在前 44 字节, is_leader 为最后 1 字节)
    const float lat = static_cast<float>(static_cast<double>(target.latitude_e7) * 1e-7);
    const float lon = static_cast<float>(static_cast<double>(target.longitude_e7) * 1e-7);

    char buf[UAV_INFO_LEN];
    _mav_put_uint32_t(buf, 0,  target.target_id); // mavid = 目标编号
    _mav_put_uint32_t(buf, 4,  0);                // group_id
    _mav_put_float(buf, 8,  lat);
    _mav_put_float(buf, 12, lon);
    _mav_put_float(buf, 16, 0.f);                 // yaw
    _mav_put_float(buf, 20, 0.f);                 // yaw_speed
    _mav_put_float(buf, 24, target.altitude_m);   // rel_alt
    _mav_put_float(buf, 28, target.vx_m_s);
    _mav_put_float(buf, 32, target.vy_m_s);
    _mav_put_float(buf, 36, target.vz_m_s);
    _mav_put_uint32_t(buf, 40, 0);                // land
    _mav_put_uint8_t(buf, 44, 0);                 // is_leader=0 -> PX4 落到 follower_info.mavid=目标编号

    mavlink_message_t msg;
    std::memset(&msg, 0, sizeof(msg));
    std::memcpy(_MAV_PAYLOAD_NON_CONST(&msg), buf, UAV_INFO_LEN);
    msg.msgid = UAV_INFO_MSG_ID;

    const uint8_t sysid  = static_cast<uint8_t>(MAVLinkProtocol::instance()->getSystemId());
    const uint8_t compid = static_cast<uint8_t>(MAVLinkProtocol::getComponentId());

    mavlink_finalize_message_chan(&msg, sysid, compid, sharedLink->mavlinkChannel(),
                                  UAV_INFO_LEN, UAV_INFO_LEN, UAV_INFO_CRC_EXTRA);

    if (vehicle->sendMessageOnLinkThreadSafe(sharedLink.get(), msg)) {
        ++_txMessages;
        const double speed = std::sqrt(static_cast<double>(target.vx_m_s) * target.vx_m_s +
                                       static_cast<double>(target.vy_m_s) * target.vy_m_s +
                                       static_cast<double>(target.vz_m_s) * target.vz_m_s);
        qCDebug(RadarBridgeLog).nospace()
            << "-> UAV_INFO id=" << target.target_id
            << " lon=" << lon << " lat=" << lat
            << " alt=" << target.altitude_m << " speed=" << speed
            << " (tx=" << _txMessages << ")";
    }
}

uint16_t RadarBridge::_crc16(CrcMode mode, const uint8_t *data, int length)
{
    switch (mode) {
    case CrcMode::None:
        return 0;

    case CrcMode::Modbus: {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < length; ++i) {
            crc ^= data[i];
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001)
                                : static_cast<uint16_t>(crc >> 1);
            }
        }
        return crc;
    }

    case CrcMode::CcittFalse: {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < length; ++i) {
            crc ^= static_cast<uint16_t>(data[i] << 8);
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                     : static_cast<uint16_t>(crc << 1);
            }
        }
        return crc;
    }

    case CrcMode::X25: {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < length; ++i) {
            crc ^= data[i];
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0x8408)
                                : static_cast<uint16_t>(crc >> 1);
            }
        }
        // The radar places the uncomplemented reflected CRC on the wire,
        // least-significant byte first.
        return crc;
    }
    }
    return 0;
}
