import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Rectangle {
    id: root
    property var ui
    color: "white"; radius: 14; border.color: "#e5eaf2"
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 16; spacing: 10
        RowLayout {
            Text { text: "变化发现"; color: "#172b45"; font.pixelSize: 17; font.weight: Font.DemiBold }
            Rectangle {
                width: 25; height: 23; radius: 7; color: "#edf2fd"
                Text { anchors.centerIn: parent; text: ui.displayEvents.length; color: "#2f6fed"; font.pixelSize: 12 }
            }
            Item { Layout.fillWidth: true }
            ActionButton {
                text: "导出"; font.pixelSize: 12; implicitWidth: 60; implicitHeight: 30; enabled: ui.stage !== "idle"
                onClicked: navigationBridge.exportReport()
                ToolTip.text: "导出本轮进度与已确认结果"; ToolTip.visible: hovered
            }
        }
        Text {
            Layout.fillWidth: true
            visible: ui.stage === "failed" || ui.stage === "cancelled" || (navigationBridge.systemActive && !ui.learningReference)
            text: navigationBridge.systemActive ? "巡检进行中 · 结果仍在更新" : "本轮未完整结束 · 以下为已确认发现"
            color: "#a77835"; font.pixelSize: 12; wrapMode: Text.Wrap
        }
        ListView {
            objectName: "changeEventList"
            Layout.fillWidth: true; Layout.fillHeight: true
            model: ui.displayEvents; clip: true; spacing: 8
            ScrollBar.vertical: ScrollBar { }
            delegate: Rectangle {
                width: ListView.view.width; height: eventBody.implicitHeight+20
                radius: 10; color: "#f7f9fc"; border.color: "#e9edf4"
                Rectangle { width: 3; anchors.left: parent.left; anchors.top: parent.top; anchors.bottom: parent.bottom; anchors.topMargin: 12; anchors.bottomMargin: 12; radius: 2; color: ui.eventColor(modelData.kind) }
                Column {
                    id: eventBody
                    anchors.left: parent.left; anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 10; spacing: 5
                    RowLayout {
                        width: parent.width
                        Text { Layout.fillWidth: true; text: ui.eventTitle(modelData); color: "#28446a"; font.pixelSize: 14; font.weight: Font.DemiBold; wrapMode: Text.Wrap }
                        Text { text: ui.expandedEvent === ui.eventKey(modelData) ? "−" : "+"; color: "#91a1b7"; font.pixelSize: 14 }
                    }
                    Text { width: parent.width; text: ui.eventSummary(modelData); color: "#6b7c93"; font.pixelSize: 12; wrapMode: Text.Wrap }
                    Text {
                        width: parent.width; visible: ui.expandedEvent === ui.eventKey(modelData)
                        text: "变化前  " + ui.formatPosition(modelData.before) + "\n变化后  " + ui.formatPosition(modelData.after)
                              + "\n平面坐标 · 地图参考系\n证据观测 " + (modelData.supporting_observations || []).length + " 帧"
                        color: "#7a899f"; font.pixelSize: 12; lineHeight: 1.25; wrapMode: Text.Wrap
                    }
                }
                MouseArea { anchors.fill: parent; cursorShape: Qt.PointingHandCursor; onClicked: ui.expandedEvent = ui.expandedEvent === ui.eventKey(modelData) ? "" : ui.eventKey(modelData) }
                activeFocusOnTab: true
                Keys.onSpacePressed: ui.expandedEvent = ui.expandedEvent === ui.eventKey(modelData) ? "" : ui.eventKey(modelData)
                Accessible.role: Accessible.Button
                Accessible.name: ui.eventTitle(modelData) + "，展开详情"
            }
            Column {
                anchors.centerIn: parent; width: parent.width-24; spacing: 9
                visible: ui.displayEvents.length === 0
                Rectangle {
                    width: 44; height: 44; radius: 13; color: "#f0f4fa"; anchors.horizontalCenter: parent.horizontalCenter
                    Text { anchors.centerIn: parent; text: "◎"; color: "#a5b4c8"; font.pixelSize: 26 }
                }
                Text { width: parent.width; text: ui.learningReference ? "先记录，再对比" : ui.stage === "completed" ? "暂无已确认变化" : "等待巡检发现"; horizontalAlignment: Text.AlignHCenter; color: "#667b97"; font.pixelSize: 14 }
                Text { width: parent.width; text: ui.learningReference ? "首次巡检用于记录现场，\n不会作为变化事件展示。" : ui.stage === "completed" ? "本轮未产生已确认的变化事件。" : "再次巡检后，已确认的新增、移动\n和消失会显示在这里。"; color: "#96a1b2"; font.pixelSize: 12; horizontalAlignment: Text.AlignHCenter; wrapMode: Text.Wrap }
            }
        }
    }
}
