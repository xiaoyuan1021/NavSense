import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Drawer {
    id: settings
    objectName: "settingsDrawer"
    property var ui
    edge: Qt.RightEdge
    width: Math.min(420, ui.width-60); height: ui.height
    padding: 0
    background: Rectangle { color: "white" }
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 22; spacing: 16
        RowLayout {
            Text { text: "巡检设置"; color: "#172b45"; font.pixelSize: 23; font.weight: Font.DemiBold }
            Item { Layout.fillWidth: true }
            ActionButton { text: "关闭"; implicitWidth: 68; implicitHeight: 34; onClicked: settings.close() }
        }
        TabBar {
            Layout.fillWidth: true
            currentIndex: ui.settingsTab
            onCurrentIndexChanged: ui.settingsTab=currentIndex
            TabButton { text: "路线"; font.pixelSize: 14 }
            TabButton { text: "演示场景"; font.pixelSize: 14 }
            TabButton { text: "运行详情"; font.pixelSize: 14 }
        }
        StackLayout {
            Layout.fillWidth: true; Layout.fillHeight: true; currentIndex: ui.settingsTab
            ScrollView {
                id: routeScroll
                clip: true; contentWidth: availableWidth
                ColumnLayout {
                    width: routeScroll.availableWidth; spacing: 14
                    Text { Layout.fillWidth: true; text: "按顺序设置观察点，机器人会依次前往并停留观察。"; wrapMode: Text.Wrap; color: "#718097"; font.pixelSize: 13 }
                    ActionButton { Layout.fillWidth: true; text: "在地图上编辑"; tone: "primary"; enabled: !ui.busy && ui.hasMap; onClicked: { ui.editRoute=true; ui.picked=false; settings.close() } }
                    ActionButton { Layout.fillWidth: true; text: "使用示例路线"; enabled: !ui.busy && ui.hasMap && !ui.points.length; onClicked: navigationBridge.addExampleRoute() }
                    Text { text: "当前路线 · " + ui.points.length + " 个点"; color: "#28446a"; font.weight: Font.DemiBold; font.pixelSize: 14 }
                    Repeater {
                        model: ui.points
                        delegate: Rectangle {
                            Layout.fillWidth: true; Layout.preferredHeight: 42; color: "#f5f7fb"; radius: 8
                            Text { anchors.verticalCenter: parent.verticalCenter; anchors.left: parent.left; anchors.leftMargin: 12; text: "观察点 " + (index+1) + "    " + ui.formatPosition([modelData.x,modelData.y]); color: "#667b97"; font.pixelSize: 13 }
                        }
                    }
                    ActionButton { Layout.fillWidth: true; text: "清空路线"; tone: "danger"; enabled: !ui.busy && ui.points.length > 0; onClicked: { navigationBridge.clearRoute(); ui.picked=false } }
                    Rectangle { Layout.fillWidth: true; height: 1; color: "#e8edf4" }
                    Text { text: "单独检查路线"; color: "#28446a"; font.weight: Font.DemiBold }
                    Text { Layout.fillWidth: true; text: "只执行导航，便于检查路线是否合适；不进行现场变化对比。"; wrapMode: Text.Wrap; color: "#718097"; font.pixelSize: 12 }
                    ActionButton { Layout.fillWidth: true; text: "仅巡视路线"; enabled: navigationBridge.ready && ui.points.length > 0 && !ui.busy; onClicked: { navigationBridge.startPatrol(); settings.close() } }
                    ActionButton { Layout.fillWidth: true; text: "重新记录现场"; enabled: navigationBridge.referenceReady && ui.points.length > 0 && ui.readyToObserve && !ui.busy; onClicked: { navigationBridge.collectReference(); settings.close() } }
                }
            }
            ScrollView {
                id: demoScroll
                clip: true; contentWidth: availableWidth
                ColumnLayout {
                    width: demoScroll.availableWidth; spacing: 16
                    Text { text: "调整现场，再观察变化"; color: "#28446a"; font.pixelSize: 17; font.weight: Font.DemiBold }
                    Text { Layout.fillWidth: true; text: "先应用“初始现场”并完成首次记录，再选择一种变化，应用后返回主界面开始对比巡检。"; wrapMode: Text.Wrap; color: "#718097"; font.pixelSize: 13; lineHeight: 1.2 }
                    ComboBox {
                        id: scenarioChoice
                        Layout.fillWidth: true; textRole: "title"; enabled: !ui.busy
                        model: [{id:"baseline",title:"初始现场"},{id:"moved",title:"移动目标物体"},{id:"added",title:"新增一个物体"},{id:"occluded",title:"遮挡目标物体"},{id:"removed",title:"移除目标物体"}]
                    }
                    ActionButton { objectName: "applySceneButton"; Layout.fillWidth: true; text: "应用到仿真场景"; tone: "primary"; enabled: !ui.busy; onClicked: navigationBridge.applyScene(scenarioChoice.model[scenarioChoice.currentIndex].id) }
                    Rectangle {
                        Layout.fillWidth: true; Layout.preferredHeight: sceneLabel.implicitHeight+28; color: ui.scene.error ? "#fff4e9" : "#f2f6fc"; radius: 10
                        Text { id: sceneLabel; anchors.fill: parent; anchors.margins: 14; text: ui.scene.error || ui.scene.status; wrapMode: Text.Wrap; color: ui.scene.error ? "#a77835" : "#667b97"; font.pixelSize: 13 }
                    }
                    Text { Layout.fillWidth: true; text: "场景操作会实际改变仿真中的物体。变化结果仍由机器人观测决定。"; wrapMode: Text.Wrap; color: "#8a98ab"; font.pixelSize: 12 }
                }
            }
            ScrollView {
                id: diagnosticScroll
                clip: true; contentWidth: availableWidth
                ColumnLayout {
                    width: diagnosticScroll.availableWidth; spacing: 14
                    Text { text: "系统状态"; color: "#28446a"; font.pixelSize: 17; font.weight: Font.DemiBold }
                    Text { Layout.fillWidth: true; text: navigationBridge.status; wrapMode: Text.WrapAnywhere; color: "#667b97"; font.pixelSize: 13 }
                    Rectangle { Layout.fillWidth: true; height: 1; color: "#e8edf4" }
                    Text { Layout.fillWidth: true; text: "观测帧数   " + ui.observations.frames + "\n观测延迟   " + (ui.observations.age_ms === null ? "—" : ui.observations.age_ms + " ms") + "\n当前物体   " + ui.observations.objects + "\n已记录物体   " + ui.referenceCount; color: "#667b97"; font.pixelSize: 13; lineHeight: 1.7 }
                    Text { Layout.fillWidth: true; visible: !!ui.mission; text: ui.mission ? "已结束的复核   " + ui.mission.reviews.length + "\n等待复核   " + ui.mission.pending_objects.length + "\n未解决目标   " + (ui.mission.unresolved_objects || []).length : ""; color: "#667b97"; font.pixelSize: 13; lineHeight: 1.7 }
                    Text { Layout.fillWidth: true; visible: !!ui.observations.error; text: ui.observations.error || ""; wrapMode: Text.WrapAnywhere; color: "#b56a22"; font.pixelSize: 12 }
                    Text { Layout.fillWidth: true; text: "当前使用已知地图定位与几何聚类观测，尚不识别物体的语义类别。"; wrapMode: Text.Wrap; color: "#8a98ab"; font.pixelSize: 12 }
                    ActionButton { Layout.fillWidth: true; text: "导出当前报告"; onClicked: navigationBridge.exportReport() }
                    Rectangle { Layout.fillWidth: true; height: 1; color: "#e8edf4" }
                    Text { text: "手动导航与定位"; color: "#28446a"; font.weight: Font.DemiBold }
                    Text { Layout.fillWidth: true; text: ui.picked ? "地图选点  " + ui.formatPosition([ui.targetX,ui.targetY]) : "先关闭设置，在地图上选择目标。"; wrapMode: Text.Wrap; color: "#718097"; font.pixelSize: 12 }
                    ActionButton { Layout.fillWidth: true; text: "前往选中位置"; enabled: ui.picked && navigationBridge.ready && !ui.busy; onClicked: { navigationBridge.navigate(ui.targetX,ui.targetY); settings.close() } }
                    Text { Layout.fillWidth: true; text: "出生点定位仅用于机器人仍在默认出生位置时。机器人移动后，请勿用它重置位姿。"; wrapMode: Text.Wrap; color: "#a77835"; font.pixelSize: 12 }
                    ActionButton { Layout.fillWidth: true; text: "设为默认出生点位姿"; enabled: !ui.busy; onClicked: navigationBridge.initializePose() }
                }
            }
        }
    }
}
