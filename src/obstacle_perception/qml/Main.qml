import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Controls.Material 2.15

ApplicationWindow {
    id: window
    visible: true
    width: 1080; height: 760
    minimumWidth: 860; minimumHeight: 640
    title: "NavSense · 感知控制台"
    color: "#101820"
    Material.theme: Material.Dark
    Material.accent: "#4ce0b3"
    font.family: "Noto Sans CJK SC"
    font.pixelSize: 14
    ChangeReplay { id: changeWindow }
    NavigationWindow { id: navigationWindow }
    onClosing: {
        close.accepted = navigationBridge.requestClose()
        if (close.accepted) { changeWindow.close(); navigationWindow.close(); Qt.quit() }
    }

    ColumnLayout {
        anchors.fill: parent; anchors.margins: 24; spacing: 16
        RowLayout {
            Layout.fillWidth: true
            ColumnLayout {
                Label { text: "NAVSENSE"; color: "#4ce0b3"; font.pixelSize: 13; font.letterSpacing: 3 }
                Label { text: "机器人感知控制台"; color: "#e6edf3"; font.pixelSize: 26; font.bold: true }
            }
            Item { Layout.fillWidth: true }
            Button { text: "机器人导航驾驶舱"; onClicked: { navigationWindow.show(); navigationWindow.raise(); navigationWindow.requestActivate() } }
            Label { text: consoleBridge.status; color: "#4ce0b3" }
        }
        Label { text: "合成场景 / ROS2 Humble    ·    实时点云 → 地面分割 → 聚类 → 障碍物"; color: "#9baebb" }
        RowLayout {
            spacing: 12
            Button { text: "▶  启动演示"; highlighted: true; enabled: !consoleBridge.running && !consoleBridge.busy; onClicked: consoleBridge.start() }
            Button { text: "停止任务"; onClicked: { consoleBridge.stop(); navigationBridge.cancel() } }
            Button { text: "30 帧评估"; enabled: consoleBridge.running && !consoleBridge.evaluating && !consoleBridge.busy; onClicked: consoleBridge.evaluate() }
            Button { text: "打开 RViz"; enabled: !consoleBridge.busy; onClicked: consoleBridge.rviz() }
            Button { text: "变化回放"; onClicked: { changeWindow.show(); changeWindow.raise(); changeWindow.requestActivate() } }
            Item { Layout.fillWidth: true }
            Label { text: "已接收 " + consoleBridge.frameCount + " 帧"; color: "#9baebb" }
        }
        RowLayout {
            Layout.fillWidth: true; Layout.fillHeight: true; spacing: 16
            Rectangle {
                Layout.fillWidth: true; Layout.fillHeight: true; Layout.preferredWidth: 560
                color: "#182530"; radius: 12
                Label { anchors.left: parent.left; anchors.top: parent.top; anchors.margins: 18; text: "障碍物俯视图"; color: "#e6edf3"; font.bold: true }
                Label { anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 18; text: "base_link · 米"; color: "#9baebb" }
                Canvas {
                    id: map
                    anchors.fill: parent; anchors.margins: 20; anchors.topMargin: 54; anchors.bottomMargin: 30
                    onWidthChanged: requestPaint()
                    onHeightChanged: requestPaint()
                    Connections { target: consoleBridge; function onChanged() { map.requestPaint() } }
                    onPaint: {
                        var c = getContext("2d"); c.clearRect(0, 0, width, height)
                        var scale = Math.min((width - 30) / 4, (height - 24) / 8)
                        var cx = width / 2, cy = 12 + 6 * scale
                        c.strokeStyle = "#2d414f"; c.lineWidth = 1
                        for (var x = -2; x <= 6; ++x) {
                            c.beginPath(); c.moveTo(0, cy-x*scale); c.lineTo(width, cy-x*scale); c.stroke()
                            c.fillStyle = "#78909e"; c.font = "11px sans-serif"; c.fillText(x + " m", 4, cy-x*scale-4)
                        }
                        for (var y = -2; y <= 2; ++y) {
                            c.beginPath(); c.moveTo(cx+y*scale, 0); c.lineTo(cx+y*scale, height); c.stroke()
                        }
                        c.fillStyle = "#e6edf3"; c.beginPath(); c.moveTo(cx, cy-10); c.lineTo(cx-7,cy+7); c.lineTo(cx+7,cy+7); c.closePath(); c.fill()
                        var rows = consoleBridge.obstacles
                        for (var i=0; i<rows.length; ++i) {
                            var o=rows[i], px=cx-o.y*scale, py=cy-o.x*scale
                            var w=Math.max(8,o.dy*scale), h=Math.max(8,o.dx*scale)
                            c.fillStyle = "#245b50"; c.strokeStyle = "#4ce0b3"; c.lineWidth = 2
                            c.fillRect(px-w/2,py-h/2,w,h); c.strokeRect(px-w/2,py-h/2,w,h)
                            c.fillStyle = "#baf7e2"; c.fillText("#"+o.id,px+w/2+5,py)
                        }
                    }
                }
                Label { anchors.bottom: parent.bottom; anchors.horizontalCenter: parent.horizontalCenter; anchors.bottomMargin: 10; text: "↑ 前方 +X    ·    左侧 +Y    ·    三角形为机器人原点"; color: "#9baebb"; font.pixelSize: 12 }
            }
            Rectangle {
                Layout.preferredWidth: 310; Layout.fillHeight: true; color: "#182530"; radius: 12
                ColumnLayout {
                    anchors.fill: parent; anchors.margins: 18; spacing: 12
                    Label { text: "障碍物  /  " + consoleBridge.obstacles.length; color: "#e6edf3"; font.bold: true; font.pixelSize: 17 }
                    Label { text: "编号仅在当前帧有效"; color: "#9baebb"; font.pixelSize: 12 }
                    ListView {
                        Layout.fillWidth: true; Layout.fillHeight: true; clip: true; spacing: 10
                        model: consoleBridge.obstacles
                        ScrollBar.vertical: ScrollBar {}
                        delegate: Rectangle {
                            width: ListView.view.width; height: 70; radius: 8; color: "#223440"
                            Column {
                                anchors.fill: parent; anchors.margins: 12; spacing: 5
                                Label { text: "#" + modelData.id + "     距离 " + modelData.distance + " m"; color: "#4ce0b3"; font.bold: true }
                                Label { text: "X " + modelData.x + "   Y " + modelData.y + "    ·    " + modelData.points + " 点"; color: "#c9d9e4"; font.pixelSize: 12 }
                            }
                        }
                        Label { anchors.centerIn: parent; visible: consoleBridge.obstacles.length === 0; text: "暂无实时障碍物"; color: "#9baebb" }
                    }
                }
            }
        }
        Rectangle {
            Layout.fillWidth: true; Layout.preferredHeight: 155; color: "#0b1218"; radius: 10
            ScrollView {
                anchors.fill: parent; anchors.margins: 12; clip: true
                TextArea { text: consoleBridge.logs; readOnly: true; selectByMouse: true; font.pixelSize: 12; color: "#b5c6d2"; wrapMode: TextEdit.Wrap; onTextChanged: cursorPosition = length; background: null }
            }
        }
        Label { text: "当前为合成数据感知演示；真实相机、SLAM 与 Nav2 尚未接入。"; color: "#9baebb"; font.pixelSize: 12 }
    }
}
