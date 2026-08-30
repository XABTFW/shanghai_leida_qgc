/****************************************************************************
 *
 * Radar receiver status and current-target table for Fly View.
 *
 ****************************************************************************/

import QtQuick
import QtQuick.Controls
import QtQuick.Dialogs
import QtQuick.Layouts

import QGroundControl.Controls
import QGroundControl.Controllers
import QGroundControl.Palette
import QGroundControl.RadarBridge
import QGroundControl.ScreenTools

Rectangle {
    id: _root

    width:  Math.max(220, Math.min(ScreenTools.defaultFontPixelWidth * 90,
                                   mainWindow.width - ScreenTools.defaultFontPixelWidth * 12))
    height: Math.max(300, Math.min(ScreenTools.defaultFontPixelHeight * 30,
                                   mainWindow.height * 0.72))
    color:  "transparent"

    readonly property real _cellPadding: ScreenTools.defaultFontPixelWidth
    readonly property real _columnSpacing: ScreenTools.defaultFontPixelWidth * 0.8
    readonly property real _idWidth: ScreenTools.defaultFontPixelWidth * 6
    readonly property real _stateWidth: ScreenTools.defaultFontPixelWidth * 7
    readonly property real _coordinateWidth: ScreenTools.defaultFontPixelWidth * 14
    readonly property real _valueWidth: ScreenTools.defaultFontPixelWidth * 9
    readonly property real _velocityWidth: Math.max(ScreenTools.defaultFontPixelWidth * 18,
                                                     targetTable.width - _cellPadding - _idWidth - _stateWidth
                                                     - _coordinateWidth * 2 - _valueWidth * 2
                                                     - _columnSpacing * 6)

    QGCPalette { id: qgcPal }

    ColumnLayout {
        anchors.fill: parent
        spacing: ScreenTools.defaultFontPixelHeight * 0.45

        RowLayout {
            Layout.fillWidth: true

            QGCColoredImage {
                Layout.preferredWidth: ScreenTools.defaultFontPixelHeight * 1.3
                Layout.preferredHeight: Layout.preferredWidth
                source: "/InstrumentValueIcons/radar.svg"
                color: qgcPal.text
            }

            QGCLabel {
                text: qsTr("雷达数据")
                font.bold: true
                font.pointSize: ScreenTools.largeFontPointSize
            }

            Item { Layout.fillWidth: true }

            Rectangle {
                Layout.preferredWidth: ScreenTools.defaultFontPixelHeight * 0.65
                Layout.preferredHeight: Layout.preferredWidth
                radius: width / 2
                color: !RadarBridge.listening ? qgcPal.colorRed
                                               : (RadarBridge.receiving
                                                  ? qgcPal.colorGreen : qgcPal.colorYellow)
            }

            QGCLabel {
                text: !RadarBridge.listening ? qsTr("监听失败")
                                             : (RadarBridge.receiving
                                                ? qsTr("正在接收") : qsTr("等待数据"))
                color: !RadarBridge.listening ? qgcPal.colorRed
                                              : (RadarBridge.receiving
                                                 ? qgcPal.colorGreen : qgcPal.colorYellow)
                font.bold: true
            }
        }

        GridLayout {
            Layout.fillWidth: true
            columns: 4
            columnSpacing: ScreenTools.defaultFontPixelWidth * 1.5
            rowSpacing: ScreenTools.defaultFontPixelHeight * 0.2

            QGCLabel { text: qsTr("监听端口"); color: qgcPal.colorGrey }
            QGCLabel { text: RadarBridge.listenPort + " / " + RadarBridge.crcModeName; font.bold: true }
            QGCLabel { text: qsTr("数据来源"); color: qgcPal.colorGrey }
            QGCLabel {
                Layout.fillWidth: true
                text: RadarBridge.sourceEndpoint.length > 0 ? RadarBridge.sourceEndpoint : qsTr("--")
                elide: Text.ElideRight
            }

            QGCLabel { text: qsTr("最近接收"); color: qgcPal.colorGrey }
            QGCLabel {
                text: RadarBridge.lastPacketTime.length > 0 ? RadarBridge.lastPacketTime : qsTr("--")
                font.family: ScreenTools.fixedFontFamily
            }
            QGCLabel { text: qsTr("报文大小"); color: qgcPal.colorGrey }
            QGCLabel { text: RadarBridge.lastDatagramBytes > 0 ? RadarBridge.lastDatagramBytes + qsTr(" 字节") : qsTr("--") }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 1
            color: qgcPal.groupBorder
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: ScreenTools.defaultFontPixelWidth * 2

            QGCLabel { text: qsTr("有效帧 %1").arg(RadarBridge.receivedFrames); font.bold: true }
            QGCLabel { text: qsTr("丢弃 %1").arg(RadarBridge.droppedFrames); color: RadarBridge.droppedFrames > 0 ? qgcPal.colorOrange : qgcPal.text }
            QGCLabel { text: qsTr("转发 %1").arg(RadarBridge.forwardedMessages) }
            QGCLabel { text: qsTr("当前目标 %1").arg(RadarBridge.targetCount); color: qgcPal.colorBlue; font.bold: true }
            Item { Layout.fillWidth: true }
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: ScreenTools.defaultFontPixelWidth

            QGCButton {
                text: qsTr("一键中制导")
                enabled: !RadarBridge.quickActive
                onClicked: quickStartConfirm.open()
            }

            QGCButton {
                text: qsTr("继续中制导")
                enabled: RadarBridge.quickCanResume
                onClicked: quickResumeConfirm.open()
            }

            QGCButton {
                text: qsTr("终止中制导")
                enabled: RadarBridge.quickActive || RadarBridge.quickCanResume
                onClicked: quickStopConfirm.open()
            }

            QGCLabel {
                Layout.fillWidth: true
                text: RadarBridge.quickStateText
                color: RadarBridge.quickActive ? qgcPal.colorGreen : qgcPal.text
                wrapMode: Text.WordWrap
            }

            QGCLabel {
                text: RadarBridge.quickTargetFresh ? qsTr("目标1有效") : qsTr("目标1等待")
                color: RadarBridge.quickTargetFresh ? qgcPal.colorGreen : qgcPal.colorYellow
                font.bold: true
            }
        }

        Rectangle {
            id: targetTable
            Layout.fillWidth: true
            Layout.fillHeight: true
            color: "transparent"
            border.width: 1
            border.color: qgcPal.groupBorder

            ColumnLayout {
                anchors.fill: parent
                spacing: 0

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: ScreenTools.defaultFontPixelHeight * 1.8
                    color: qgcPal.windowShadeDark

                    Row {
                        anchors.fill: parent
                        anchors.leftMargin: _cellPadding
                        spacing: _columnSpacing

                        QGCLabel { width: _idWidth; anchors.verticalCenter: parent.verticalCenter; text: qsTr("目标") ; font.bold: true }
                        QGCLabel { width: _stateWidth; anchors.verticalCenter: parent.verticalCenter; text: qsTr("状态"); font.bold: true }
                        QGCLabel { width: _coordinateWidth; anchors.verticalCenter: parent.verticalCenter; text: qsTr("经度"); font.bold: true }
                        QGCLabel { width: _coordinateWidth; anchors.verticalCenter: parent.verticalCenter; text: qsTr("纬度"); font.bold: true }
                        QGCLabel { width: _valueWidth; anchors.verticalCenter: parent.verticalCenter; text: qsTr("高度 m"); font.bold: true }
                        QGCLabel { width: _valueWidth; anchors.verticalCenter: parent.verticalCenter; text: qsTr("速度 m/s"); font.bold: true }
                        QGCLabel { width: _velocityWidth; anchors.verticalCenter: parent.verticalCenter; text: qsTr("Vx / Vy / Vz m/s"); font.bold: true }
                    }
                }

                ListView {
                    id: targetList
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true
                    model: RadarBridge.targets

                    delegate: Rectangle {
                        required property var modelData
                        required property int index

                        width: targetList.width
                        height: ScreenTools.defaultFontPixelHeight * 1.85
                        color: index % 2 === 0 ? qgcPal.windowShade : "transparent"

                        Row {
                            anchors.fill: parent
                            anchors.leftMargin: _cellPadding
                            spacing: _columnSpacing

                            QGCLabel { width: _idWidth; anchors.verticalCenter: parent.verticalCenter; text: modelData.targetId; font.bold: true }
                            QGCLabel {
                                width: _stateWidth
                                anchors.verticalCenter: parent.verticalCenter
                                text: modelData.active ? qsTr("有效") : qsTr("删除")
                                color: modelData.active ? qgcPal.colorGreen : qgcPal.colorOrange
                            }
                            QGCLabel { width: _coordinateWidth; anchors.verticalCenter: parent.verticalCenter; text: Number(modelData.longitude).toFixed(7); font.family: ScreenTools.fixedFontFamily }
                            QGCLabel { width: _coordinateWidth; anchors.verticalCenter: parent.verticalCenter; text: Number(modelData.latitude).toFixed(7); font.family: ScreenTools.fixedFontFamily }
                            QGCLabel { width: _valueWidth; anchors.verticalCenter: parent.verticalCenter; text: Number(modelData.altitudeM).toFixed(1) }
                            QGCLabel { width: _valueWidth; anchors.verticalCenter: parent.verticalCenter; text: Number(modelData.speedMps).toFixed(1) }
                            QGCLabel {
                                width: _velocityWidth
                                anchors.verticalCenter: parent.verticalCenter
                                text: Number(modelData.vxMps).toFixed(1) + " / "
                                      + Number(modelData.vyMps).toFixed(1) + " / "
                                      + Number(modelData.vzMps).toFixed(1)
                                elide: Text.ElideRight
                            }
                        }
                    }

                    QGCLabel {
                        anchors.centerIn: parent
                        visible: targetList.count === 0
                        text: RadarBridge.listening ? qsTr("等待雷达目标数据")
                                                    : (RadarBridge.lastError.length > 0
                                                       ? RadarBridge.lastError : qsTr("雷达监听未启动"))
                        color: RadarBridge.listening ? qgcPal.colorGrey : qgcPal.colorRed
                    }
                }
            }
        }
    }

    MessageDialog {
        id: quickStartConfirm
        title: qsTr("确认一键中制导")
        text: qsTr("飞机将自动解锁并起飞至10米，随后进入Offboard跟踪目标1；导引头发现目标后会自动锁定并进入拦截末制导。确认周围安全且已准备好人工接管。")
        buttons: MessageDialog.Yes | MessageDialog.No
        onAccepted: RadarBridge.startQuickRendezvous()
    }

    MessageDialog {
        id: quickResumeConfirm
        title: qsTr("确认继续中制导")
        text: qsTr("飞机将先进入位置保持，再重新进入Offboard并继续跟踪当前目标1；不会重复解锁或起飞。确认飞行区域安全且已准备好人工接管。")
        buttons: MessageDialog.Yes | MessageDialog.No
        onAccepted: RadarBridge.resumeQuickRendezvous()
    }

    MessageDialog {
        id: quickStopConfirm
        title: qsTr("确认终止中制导")
        text: qsTr("将停止中制导和导引头末制导，并请求飞机进入位置保持。")
        buttons: MessageDialog.Yes | MessageDialog.No
        onAccepted: RadarBridge.cancelQuickRendezvous()
    }
}
