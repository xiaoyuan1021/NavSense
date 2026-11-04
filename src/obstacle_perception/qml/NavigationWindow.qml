import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Controls.Material 2.15

ApplicationWindow {
    id: window
    objectName: "navigationWindow"
    visible: false; width: 1180; height: 800
    title: "NavSense · 机器人导航驾驶舱"
    color: "#f3f5f9"
    Material.theme: Material.Light
    Material.accent: "#1a6fd4"
    property real targetX: 0
    property real targetY: 0
    property bool picked: false
    onClosing: navigationBridge.cancel()
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 20; spacing: 12
        Text { text: "机器人导航驾驶舱"; font.pixelSize: 27; font.bold: true; color: "#1c2430" }
        Text { text: "Gazebo / Nav2  ·  实际 ROS 地图、定位与规划路径  ·  地图组件复用 BotCockpit"; color: "#5d6b80"; font.pixelSize: 14 }
        RowLayout {
            Button { text: "定位到默认出生点"; enabled: !navigationBridge.navigating; onClicked: navigationBridge.initializePose() }
            Text { text: picked ? "目标 ("+targetX.toFixed(2)+", "+targetY.toFixed(2)+") m" : "在地图中点击选择目标"; color: "#1c2430" }
            Button { text: "前往目标"; enabled: picked && navigationBridge.pose.valid && !navigationBridge.navigating; onClicked: navigationBridge.navigate(targetX, targetY) }
            Button { text: "取消导航"; enabled: navigationBridge.navigating; onClicked: navigationBridge.cancel() }
            Item { Layout.fillWidth: true }
            Text { text: navigationBridge.status; color: "#1565c0"; font.pixelSize: 15 }
        }
        NavMapView {
            Layout.fillWidth: true; Layout.fillHeight: true
            mapData: navigationBridge.mapData
            pose: navigationBridge.pose
            pathPts: navigationBridge.path
            trailPts: navigationBridge.trail
            goal: navigationBridge.goal
            onGoalPicked: { window.targetX=x; window.targetY=y; window.picked=true }
        }
        Text { text: "当前接入地图与到点导航；自动巡视、变化观测和复核调度正在集成。"; color: "#5d6b80"; font.pixelSize: 13 }
    }
}
