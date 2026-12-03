import QtQuick

// Circular 270-degree gauge. `value` is signed (negative = reverse); the needle shows |value|.
Item {
    id: root
    property real value: 0
    property real maxValue: 5
    property string unit: "km/h"
    property string subText: ""
    property bool active: true
    property color accent: "#4fc3f7"

    readonly property real startDeg: 135
    readonly property real sweepDeg: 270
    readonly property bool reverse: value < -0.05
    property real shown: Math.min(Math.abs(value), maxValue * 1.05)

    Behavior on shown { NumberAnimation { duration: 120; easing.type: Easing.OutQuad } }

    function niceStep(range) {
        var raw = range / 10.0
        var mag = Math.pow(10, Math.floor(Math.log(raw) / Math.LN10))
        var n = raw / mag
        return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * mag
    }
    function fmt(v, step) { return step < 1 ? v.toFixed(1) : Math.round(v).toString() }

    // Static dial: ticks and labels
    Canvas {
        id: dial
        anchors.fill: parent
        onPaint: {
            var ctx = getContext("2d")
            ctx.reset()
            var cx = width / 2, cy = height / 2
            var r = Math.min(width, height) / 2 - 8
            var step = root.niceStep(root.maxValue)
            var minor = step / 5

            ctx.lineCap = "round"
            ctx.strokeStyle = "#263238"
            ctx.lineWidth = r * 0.06
            ctx.beginPath()
            ctx.arc(cx, cy, r * 0.93, root.startDeg * Math.PI / 180,
                    (root.startDeg + root.sweepDeg) * Math.PI / 180, false)
            ctx.stroke()

            ctx.fillStyle = "#cfd8dc"
            ctx.font = "bold " + Math.round(r * 0.09) + "px sans-serif"
            ctx.textAlign = "center"
            ctx.textBaseline = "middle"
            for (var v = 0; v <= root.maxValue + 1e-6; v += minor) {
                var isMajor = Math.abs(v / step - Math.round(v / step)) < 1e-3
                var a = (root.startDeg + root.sweepDeg * v / root.maxValue) * Math.PI / 180
                var r0 = r * (isMajor ? 0.76 : 0.81), r1 = r * 0.86
                ctx.strokeStyle = (v >= root.maxValue * 0.8) ? "#ef5350" : "#90a4ae"
                ctx.lineWidth = isMajor ? r * 0.018 : r * 0.008
                ctx.beginPath()
                ctx.moveTo(cx + r0 * Math.cos(a), cy + r0 * Math.sin(a))
                ctx.lineTo(cx + r1 * Math.cos(a), cy + r1 * Math.sin(a))
                ctx.stroke()
                if (isMajor)
                    ctx.fillText(root.fmt(v, step), cx + r * 0.64 * Math.cos(a), cy + r * 0.64 * Math.sin(a))
            }
        }
        onWidthChanged: requestPaint()
        onHeightChanged: requestPaint()
        Connections { target: root; function onMaxValueChanged() { dial.requestPaint() } }
    }

    // Value arc
    Canvas {
        id: arc
        anchors.fill: parent
        property real v: root.shown
        onVChanged: requestPaint()
        onPaint: {
            var ctx = getContext("2d")
            ctx.reset()
            if (!root.active || v <= 0) return
            var cx = width / 2, cy = height / 2
            var r = Math.min(width, height) / 2 - 8
            var frac = Math.min(1.0, v / root.maxValue)
            ctx.lineCap = "round"
            ctx.lineWidth = r * 0.06
            ctx.strokeStyle = root.reverse ? "#ffb74d" : (frac >= 0.8 ? "#ef5350" : root.accent)
            ctx.beginPath()
            ctx.arc(cx, cy, r * 0.93, root.startDeg * Math.PI / 180,
                    (root.startDeg + root.sweepDeg * frac) * Math.PI / 180, false)
            ctx.stroke()
        }
    }

    // Needle
    Item {
        id: needle
        anchors.centerIn: parent
        width: Math.min(root.width, root.height)
        height: width
        rotation: root.startDeg + root.sweepDeg * Math.min(1.0, root.shown / root.maxValue) + 90
        visible: root.active
        Rectangle {
            width: needle.width * 0.014
            height: needle.height * 0.40
            radius: width / 2
            color: root.reverse ? "#ffb74d" : "#ff7043"
            antialiasing: true
            x: (needle.width - width) / 2
            y: needle.height / 2 - height
        }
    }
    Rectangle {
        anchors.centerIn: parent
        width: Math.min(root.width, root.height) * 0.07
        height: width; radius: width / 2
        color: "#37474f"; border.color: "#90a4ae"; border.width: 2
    }

    // Digital readout
    Column {
        anchors.horizontalCenter: parent.horizontalCenter
        y: parent.height * 0.585
        spacing: 2
        Row {
            anchors.horizontalCenter: parent.horizontalCenter
            spacing: 10
            Text {
                visible: root.reverse && root.active
                text: "R"
                color: "#ffb74d"
                font.pixelSize: Math.min(root.width, root.height) * 0.11
                font.bold: true
                anchors.verticalCenter: parent.verticalCenter
            }
            Text {
                text: root.active ? Math.abs(root.value).toFixed(root.maxValue < 20 ? 2 : 0) : "--"
                color: "white"
                font.pixelSize: Math.min(root.width, root.height) * 0.12
                font.bold: true
                font.family: "monospace"
            }
        }
        Text {
            anchors.horizontalCenter: parent.horizontalCenter
            text: root.unit
            color: "#90a4ae"
            font.pixelSize: Math.min(root.width, root.height) * 0.045
        }
        Text {
            anchors.horizontalCenter: parent.horizontalCenter
            text: root.subText
            color: "#b0bec5"
            font.pixelSize: Math.min(root.width, root.height) * 0.05
            font.family: "monospace"
        }
    }
}
