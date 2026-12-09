import QtQuick

// Vertical pedal bar, value 0..1000 permille.
Item {
    id: root
    property string label: "ACCEL"
    property int value: 0
    property color barColor: "#66bb6a"

    readonly property real frac: Math.max(0, Math.min(1000, value)) / 1000.0

    Text {
        id: pct
        anchors.top: parent.top
        anchors.horizontalCenter: parent.horizontalCenter
        text: Math.round(root.frac * 100) + "%"
        color: "white"
        font.pixelSize: root.width * 0.32
        font.family: "monospace"
        font.bold: true
    }
    Rectangle {
        id: track
        anchors.top: pct.bottom
        anchors.topMargin: 8
        anchors.bottom: name.top
        anchors.bottomMargin: 8
        anchors.horizontalCenter: parent.horizontalCenter
        width: root.width * 0.55
        radius: 6
        color: "#1c262b"
        border.color: "#37474f"
        border.width: 2

        Rectangle {
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.bottom: parent.bottom
            anchors.margins: 4
            height: Math.max(0, (parent.height - 8) * root.frac)
            radius: 4
            color: root.barColor
            Behavior on height { NumberAnimation { duration: 80 } }
        }
    }
    Text {
        id: name
        anchors.bottom: parent.bottom
        anchors.horizontalCenter: parent.horizontalCenter
        text: root.label
        color: "#90a4ae"
        font.pixelSize: root.width * 0.22
        font.bold: true
    }
}
