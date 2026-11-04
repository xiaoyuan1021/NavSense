import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Controls.Material 2.15

ApplicationWindow {
    id: window
    objectName: "navigationWindow"
    visible: false; width: 1180; height: 800
    minimumWidth: 1000; minimumHeight: 680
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
            Button { text: "定位到默认出生点"; enabled: !navigationBridge.busy; onClicked: navigationBridge.initializePose() }
            Text { text: picked ? "目标 ("+targetX.toFixed(2)+", "+targetY.toFixed(2)+") m" : "在地图中点击选择目标"; color: "#1c2430" }
            Button { text: "前往目标"; enabled: picked && navigationBridge.ready && !navigationBridge.busy; onClicked: navigationBridge.navigate(targetX, targetY) }
            Button { text: "取消当前执行"; enabled: navigationBridge.busy; onClicked: navigationBridge.cancel() }
            Text { Layout.fillWidth: true; text: navigationBridge.status; color: "#1565c0"; font.pixelSize: 15; elide: Text.ElideRight; horizontalAlignment: Text.AlignRight }
        }
        RowLayout {
            Text { text: "巡视路线"; color: "#1c2430"; font.bold: true; font.pixelSize: 15 }
            Button { text: "添加选中点"; enabled: picked && !navigationBridge.busy; onClicked: navigationBridge.addRoutePoint(targetX, targetY) }
            Button { text: "清空路线"; enabled: navigationBridge.routePoints.length > 0 && !navigationBridge.busy; onClicked: navigationBridge.clearRoute() }
            Button { text: "开始巡视"; highlighted: true; enabled: navigationBridge.routePoints.length > 0 && navigationBridge.ready && !navigationBridge.busy; onClicked: navigationBridge.startPatrol() }
            Text { text: "按顺序到点，每点停留 1 秒"; color: "#5d6b80"; font.pixelSize: 13 }
            Item { Layout.fillWidth: true }
            Text { text: "到达 " + navigationBridge.routeReport.reached_waypoints + " / " + navigationBridge.routeReport.total_waypoints; color: "#1565c0"; font.pixelSize: 15 }
        }
        ListView {
            Layout.fillWidth: true; Layout.preferredHeight: 37
            orientation: ListView.Horizontal; spacing: 8; clip: true
            model: navigationBridge.routePoints
            ScrollBar.horizontal: ScrollBar {}
            delegate: Rectangle {
                width: pointLabel.implicitWidth + 20; height: 30; radius: 6
                color: index < navigationBridge.routeReport.reached_waypoints ? "#e2f2e8" : "#e8eef6"
                border.color: "#cfd8e6"
                Text { id: pointLabel; anchors.centerIn: parent; text: modelData.name + " (" + modelData.x.toFixed(2) + ", " + modelData.y.toFixed(2) + ")"; color: "#1c2430"; font.pixelSize: 13 }
            }
            Text { anchors.verticalCenter: parent.verticalCenter; visible: navigationBridge.routePoints.length === 0; text: "先点选地图位置，再添加巡视点；地图点选不会直接移动机器人。"; color: "#5d6b80"; font.pixelSize: 13 }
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
        Text { text: "已接入地图、到点导航与顺序巡视；变化观测和复核调度正在集成。"; color: "#5d6b80"; font.pixelSize: 13 }
    }
}
