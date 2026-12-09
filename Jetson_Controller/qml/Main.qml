import QtQuick
import QtQuick.Window

Window {
    id: win
    width: 1280
    height: 720
    visible: false            // gauge_app.py calls show() / showFullScreen()
    color: "#0d1418"
    title: "Jetson Gauge"

    readonly property bool sig: gauge.signalOk
    readonly property bool rpmMode: gauge.units === "rpm"
    // ECU_OFF=0, RUN=1, E-STOP=2, WAIT_RESTART=3, FAULT=4 (can_proto.h)
    readonly property var stateColors: ["#607d8b", "#43a047", "#e53935", "#fdd835", "#fb8c00"]
    readonly property color ecuColor: gauge.ecuState >= 0 && gauge.ecuState < 5
                                      ? stateColors[gauge.ecuState] : "#607d8b"
    readonly property real u: Math.min(width / 1280, height / 720)

    Shortcut { sequences: ["Esc", "Q"]; onActivated: Qt.quit() }
    Shortcut {
        sequence: "F"
        onActivated: win.visibility === Window.FullScreen ? win.showNormal() : win.showFullScreen()
    }

    Item {
        id: cluster
        anchors.fill: parent
        opacity: win.sig ? 1.0 : 0.25
        Behavior on opacity { NumberAnimation { duration: 150 } }

        // ---- Top bar: ECU state + warning lamps ----
        Row {
            id: topBar
            anchors.top: parent.top
            anchors.topMargin: 18 * win.u
            anchors.horizontalCenter: parent.horizontalCenter
            spacing: 18 * win.u

            Rectangle {
                id: ecuBadge
                width: 260 * win.u
                height: 56 * win.u
                radius: 10 * win.u
                color: win.ecuColor
                Text {
                    anchors.centerIn: parent
                    text: gauge.ecuName
                    color: gauge.ecuState === 3 ? "#1b1b1b" : "white"
                    font.pixelSize: 30 * win.u
                    font.bold: true
                }
                SequentialAnimation on opacity {
                    running: gauge.ecuState === 2 && win.sig
                    loops: Animation.Infinite
                    onRunningChanged: if (!running) ecuBadge.opacity = 1.0
                    NumberAnimation { to: 0.3; duration: 350 }
                    NumberAnimation { to: 1.0; duration: 350 }
                }
            }
            Lamp { text: "MOTOR EN"; on: gauge.motorEnable; onColor: "#43a047" }
            Lamp { text: "HW E-STOP"; on: gauge.hwEstop; onColor: "#e53935" }
            Lamp { text: "JETSON E-STOP"; on: gauge.jetsonEstop; onColor: "#e53935" }
            Lamp { text: gauge.stallFault ? "STALL" : (gauge.speedMode ? "PI SPEED" : "OPEN LOOP")
                   on: gauge.speedMode || gauge.stallFault
                   onColor: gauge.stallFault ? "#e53935" : "#1e88e5" }
        }

        // ---- Left: pedals ----
        Row {
            anchors.left: parent.left
            anchors.leftMargin: 50 * win.u
            anchors.verticalCenter: speedo.verticalCenter
            spacing: 26 * win.u
            PedalBar {
                width: 90 * win.u; height: 420 * win.u
                label: "BRAKE"; value: gauge.brake; barColor: "#ef5350"
            }
            PedalBar {
                width: 90 * win.u; height: 420 * win.u
                label: "ACCEL"; value: gauge.accel; barColor: "#66bb6a"
            }
        }

        // ---- Center: speedometer ----
        Speedometer {
            id: speedo
            width: 540 * win.u
            height: 540 * win.u
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.top: topBar.bottom
            anchors.topMargin: 20 * win.u
            active: gauge.motorFresh || gauge.ecuState === 0
            value: win.rpmMode ? gauge.rpm : gauge.kmh
            maxValue: win.rpmMode ? gauge.maxRpm : gauge.maxKmh
            unit: win.rpmMode ? "RPM" : "km/h"
            subText: (win.rpmMode
                      ? (gauge.kmh < 0 ? "-" : "") + Math.abs(gauge.kmh).toFixed(2) + " km/h"
                      : (gauge.rpm < 0 ? "-" : "") + Math.abs(gauge.rpm).toFixed(1) + " RPM")
                     + (gauge.speedMode ? "  · tgt " + gauge.targetRpm.toFixed(0) : "")
        }

        // ---- Right: steering + PWM ----
        Column {
            anchors.right: parent.right
            anchors.rightMargin: 60 * win.u
            anchors.verticalCenter: speedo.verticalCenter
            spacing: 30 * win.u
            SteeringIndicator {
                width: 220 * win.u
                height: 270 * win.u
                permille: gauge.steer
            }
            Column {
                anchors.horizontalCenter: parent.horizontalCenter
                Text {
                    anchors.horizontalCenter: parent.horizontalCenter
                    text: (gauge.pwm > 0 ? "+" : "") + gauge.pwm + "%"
                    color: "white"
                    font.pixelSize: 40 * win.u
                    font.family: "monospace"
                    font.bold: true
                }
                Text {
                    anchors.horizontalCenter: parent.horizontalCenter
                    text: "MOTOR PWM"
                    color: "#90a4ae"
                    font.pixelSize: 18 * win.u
                    font.bold: true
                }
            }
        }

        // ---- Bottom: motor link warning ----
        Text {
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 22 * win.u
            anchors.horizontalCenter: parent.horizontalCenter
            visible: !gauge.motorFresh && gauge.ecuState !== 0
            text: "⚠ MOTOR LINK LOST (no CAN 0x200)"
            color: "#ffb74d"
            font.pixelSize: 26 * win.u
            font.bold: true
        }
    }

    // ---- NO SIGNAL overlay ----
    Rectangle {
        anchors.centerIn: parent
        visible: !win.sig
        width: 620 * win.u
        height: 170 * win.u
        radius: 16 * win.u
        color: "#cc000000"
        border.color: "#e53935"
        border.width: 4 * win.u
        Column {
            anchors.centerIn: parent
            spacing: 8 * win.u
            Text {
                anchors.horizontalCenter: parent.horizontalCenter
                text: "NO SIGNAL"
                color: "#e53935"
                font.pixelSize: 72 * win.u
                font.bold: true
            }
            Text {
                anchors.horizontalCenter: parent.horizontalCenter
                text: gauge.rxCount === 0 ? "waiting for telemetry…" : "telemetry lost"
                color: "#b0bec5"
                font.pixelSize: 22 * win.u
            }
        }
    }

    component Lamp: Rectangle {
        property string text: ""
        property bool on: false
        property color onColor: "#43a047"
        width: 190 * win.u
        height: 56 * win.u
        radius: 10 * win.u
        color: on ? onColor : "#1c262b"
        border.color: on ? onColor : "#37474f"
        border.width: 2
        Text {
            anchors.centerIn: parent
            text: parent.text
            color: parent.on ? "white" : "#546e7a"
            font.pixelSize: 20 * win.u
            font.bold: true
        }
    }
}
