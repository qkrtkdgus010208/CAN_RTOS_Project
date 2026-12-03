import QtQuick

// Steering wheel icon rotated by the applied steering command (-1000..+1000 permille).
Item {
    id: root
    property int permille: 0
    property real maxDeg: 90          // visual rotation at full lock

    readonly property real pct: permille / 10.0

    Item {
        id: wheel
        width: Math.min(root.width, root.height - label.height - 8)
        height: width
        anchors.horizontalCenter: parent.horizontalCenter
        rotation: root.maxDeg * root.permille / 1000.0
        Behavior on rotation { NumberAnimation { duration: 80 } }

        Canvas {
            anchors.fill: parent
            onPaint: {
                var ctx = getContext("2d")
                ctx.reset()
                var cx = width / 2, cy = height / 2, r = width / 2 - width * 0.06
                ctx.lineWidth = width * 0.09
                ctx.strokeStyle = "#90a4ae"
                ctx.beginPath(); ctx.arc(cx, cy, r, 0, 2 * Math.PI); ctx.stroke()
                ctx.lineWidth = width * 0.07
                ctx.beginPath()
                ctx.moveTo(cx - r, cy); ctx.lineTo(cx + r, cy)
                ctx.moveTo(cx, cy); ctx.lineTo(cx, cy + r)
                ctx.stroke()
                ctx.fillStyle = "#546e7a"
                ctx.beginPath(); ctx.arc(cx, cy, r * 0.28, 0, 2 * Math.PI); ctx.fill()
                // Top-center marker shows the rotation clearly
                ctx.fillStyle = "#ff7043"
                ctx.fillRect(cx - width * 0.03, cy - r - width * 0.05, width * 0.06, width * 0.1)
            }
            onWidthChanged: requestPaint()
        }
    }
    Text {
        id: label
        anchors.bottom: parent.bottom
        anchors.horizontalCenter: parent.horizontalCenter
        text: (root.permille === 0 ? "CENTER"
               : (root.permille < 0 ? "L " : "R ") + Math.abs(root.pct).toFixed(1) + "%")
        color: "white"
        font.pixelSize: Math.max(14, root.width * 0.14)
        font.family: "monospace"
        font.bold: true
    }
}
