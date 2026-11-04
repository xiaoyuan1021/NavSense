import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Controls.Material 2.15

ApplicationWindow {
    id: window
    objectName: "navigationWindow"
    visible: false
    width: 1280; height: 820
    minimumWidth: 1040; minimumHeight: 720
    title: "NavSense · 环境巡检"
    color: "#f5f7fb"
    font.family: "Noto Sans CJK SC"
    font.pixelSize: 14
    Material.theme: Material.Light
    Material.accent: "#2f6fed"
    property bool layoutPreview: false
    property string previewDrawer: ""
    onPreviewDrawerChanged: if (layoutPreview && previewDrawer) openSettings(previewDrawer)
    property real targetX: 0
    property real targetY: 0
    property bool picked: false
    property bool editRoute: false
    property bool stopRequested: false
    property int settingsTab: 0
    property string expandedEvent: ""
    property string eventsSignature: ""
    property var displayEvents: []
    property string notice: ""
    property string lastExportNotice: ""
    readonly property var report: navigationBridge.systemReport
    readonly property var observations: navigationBridge.observationStats
    readonly property var route: navigationBridge.routeReport
    readonly property var points: navigationBridge.routePoints
    readonly property var scene: navigationBridge.sceneReport
    readonly property var mission: report.runtime ? report.runtime.mission : null
    readonly property string stage: report.stage
    readonly property bool learningReference: stage === "reference" || stage === "reference_ready"
        || String(report.session_id || "").indexOf("reference-") === 0
    readonly property bool hasMap: !!navigationBridge.mapData.width
    readonly property bool busy: navigationBridge.busy
    readonly property bool motionBusy: navigationBridge.systemActive || navigationBridge.patrolActive || navigationBridge.navigating
    readonly property bool stopping: stage === "stopping" || route.state === "stopping"
        || (stopRequested && motionBusy) || (busy && !motionBusy && !navigationBridge.sceneBusy)
    readonly property bool readyToObserve: navigationBridge.ready && observations.fresh && observations.localization_ok
    readonly property int referenceCount: Math.max(report.reference_objects.length, report.diagnostics.reference_confirmed_objects || 0)
    readonly property int flowStep: stage === "completed" ? 3 : navigationBridge.referenceReady && stage !== "reference" ? 2 : points.length ? 1 : 0
    readonly property int reached: Math.min(route.reached_waypoints || 0, points.length)
    readonly property string taskTitle: navigationBridge.sceneBusy ? "正在更新演示场景"
        : stopping ? "正在等待停止确认"
        : navigationBridge.systemActive && stage === "reference" ? "正在记录现场"
        : navigationBridge.systemActive && stage === "reviewing" ? "正在再次确认"
        : navigationBridge.systemActive && stage === "patrolling" ? "正在对比现场"
        : motionBusy ? "机器人正在移动"
        : stage === "failed" ? "本轮巡检未完成"
        : stage === "cancelled" ? "巡检已停止"
        : stage === "completed" ? "本轮巡检已完成"
        : stage === "reference_ready" ? "现场记录已就绪"
        : !points.length ? "从一条路线开始" : "准备首次记录"
    readonly property string blocker: !hasMap ? "等待地图连接后，可设置巡检路线。"
        : !navigationBridge.ready ? "等待机器人定位和导航就绪。"
        : !observations.fresh ? "等待新的现场观测。"
        : !observations.localization_ok ? "等待定位稳定后开始巡检。" : ""

    function taskHint() {
        if (navigationBridge.sceneBusy) return "场景操作正在确认，完成后即可继续。"
        if (stopping) return "正在等待机器人确认停止，请稍候。"
        if (motionBusy) {
            if (stage === "reviewing") return "机器人正返回观察位置，确认尚不明确的变化。"
            if (report.reason === "waiting_for_observation") return "等待新观测后开始移动。"
            if (report.reason === "confirming_new_candidates") return "已走完路线，正在原地确认新发现的物体。"
            if (route.state === "dwelling") return "已到达观察点，正在停留观察。"
            if (route.state === "navigating") return "正在前往第 " + Math.min(reached+1,points.length) + " 个观察点。"
            return "正在执行导航并接收现场观测。"
        }
        if (stage === "failed") return report.reason === "unresolved_reviews" ? "部分物体仍未确认。已确认的发现保留在下方，可查看详情。" : "本轮未完成，已确认的发现仍保留。可查看详情后重新开始。"
        if (stage === "cancelled") return "本轮已中止，已记录的信息仍可导出。"
        if (!points.length) return "在地图上设置观察点，或使用示例路线快速开始。"
        if (blocker) return blocker
        if (stage === "completed") return displayEvents.length ? "发现已汇总在下方，可展开查看或导出报告。" : "本轮巡检已结束，未产生已确认的变化事件。"
        if (navigationBridge.referenceReady) return "现场已记录。调整演示场景后，再次巡检并对比变化。"
        return "机器人将按路线巡视，保存现场记录作为后续对比依据。"
    }
    function primaryAction() {
        if (!points.length) { openSettings("route"); return }
        if (navigationBridge.referenceReady) navigationBridge.startChangePatrol()
        else navigationBridge.collectReference()
    }
    function openSettings(tab) {
        settingsTab = tab === "demo" ? 1 : tab === "diagnostics" ? 2 : 0
        settings.open()
    }
    function eventKey(event) { return event.object_id + ":" + event.kind + ":" + event.timestamp_ns }
    function eventColor(kind) { return ({moved:"#2f6fed",added:"#148977",removed:"#b56a22",reappeared:"#7962bc"})[kind] || "#66758b" }
    function objectLabel(id) { return "物体 " + String(id || "").replace(/^obj-0*/, "") }
    function eventTitle(event) { return objectLabel(event.object_id) + " · " + (({moved:"位置移动",added:"新增",removed:"已消失",reappeared:"再次出现"})[event.kind] || "变化已确认") }
    function eventSummary(event) {
        if (event.kind === "moved" && event.before && event.after) {
            var dx=event.after[0]-event.before[0], dy=event.after[1]-event.before[1]
            return "平面位置移动约 " + Math.sqrt(dx*dx+dy*dy).toFixed(2) + " 米"
        }
        return ({added:"在现场发现新的物体",removed:"连续观测确认原位置的物体消失",reappeared:"此前消失的物体再次被观测到"})[event.kind] || "已记录变化证据"
    }
    function formatPosition(point) {
        if (!point || point.length < 2) return "无"
        return "(" + Number(point[0]).toFixed(2) + ", " + Number(point[1]).toFixed(2) + ") 米"
    }
    function refreshEvents() {
        var events=learningReference ? [] : report.events || []
        var signature=JSON.stringify(events)
        if (eventsSignature !== signature) {
            eventsSignature=signature
            displayEvents=events.slice().reverse()
        }
    }
    onLearningReferenceChanged: refreshEvents()
    onReportChanged: refreshEvents()
    Component.onCompleted: refreshEvents()
    onClosing: navigationBridge.cancel()
    Connections {
        target: navigationBridge
        function onIdentityChanged() { window.picked=false; window.editRoute=false; window.expandedEvent="" }
        function onChanged() {
            window.refreshEvents()
            var status=navigationBridge.status
            if ((status.indexOf("报告已导出") === 0 || status.indexOf("报告导出失败") === 0) && window.lastExportNotice !== status) {
                window.lastExportNotice=status; window.notice=status; noticeTimer.restart()
            }
            if (navigationBridge.busy) window.editRoute=false
            if (!window.motionBusy) window.stopRequested=false
        }
    }
    Timer { id: noticeTimer; interval: 10000; onTriggered: window.notice="" }

    ColumnLayout {
        anchors.fill: parent; anchors.margins: 22; spacing: 16
        RowLayout {
            Layout.fillWidth: true; spacing: 12
            Rectangle {
                width: 44; height: 44; radius: 13; color: "#172b45"
                Text { anchors.centerIn: parent; text: "N"; font.pixelSize: 27; font.weight: Font.Bold; color: "white" }
                Rectangle { width: 7; height: 7; radius: 3.5; x: 33; y: 7; color: "#51d6bc" }
            }
            ColumnLayout {
                spacing: 1
                Text { text: "NavSense  /  环境巡检"; color: "#172b45"; font.pixelSize: 23; font.weight: Font.DemiBold }
                Text { text: layoutPreview ? "布局预览 · 示例数据" : "记录现场，发现环境变化"; color: layoutPreview ? "#b56a22" : "#758399"; font.pixelSize: 12 }
            }
            Item { Layout.fillWidth: true }
            StatusPill { text: hasMap ? "地图已连接" : "等待地图"; good: hasMap }
            StatusPill { text: navigationBridge.ready && observations.localization_ok ? "定位正常" : "定位待就绪"; good: navigationBridge.ready && observations.localization_ok }
            StatusPill { text: observations.fresh ? "观测已接入" : "等待观测"; good: observations.fresh }
            ActionButton { text: "设置"; implicitWidth: 72; onClicked: window.openSettings("demo") }
        }
        Rectangle {
            Layout.fillWidth: true; Layout.preferredHeight: 70
            color: "white"; radius: 12; border.color: "#e5eaf2"
            RowLayout {
                anchors.fill: parent; anchors.leftMargin: 20; anchors.rightMargin: 20; spacing: 12
                Repeater {
                    model: [{title:"准备路线",hint:"选择观察位置"},{title:"记录现场",hint:"保存首次巡检"},
                            {title:"对比巡检",hint:"再次检查变化"},{title:"查看结果",hint:"回顾与导出"}]
                    delegate: RowLayout {
                        Layout.fillWidth: true; spacing: 10
                        Rectangle {
                            width: 30; height: 30; radius: 15
                            color: index < flowStep ? "#e7f4ef" : index === flowStep ? "#2f6fed" : "#f1f4f8"
                            Text { anchors.centerIn: parent; text: index < flowStep ? "✓" : index+1; color: index < flowStep ? "#148977" : index === flowStep ? "white" : "#8996a9"; font.pixelSize: 14; font.bold: true }
                        }
                        ColumnLayout {
                            spacing: 2
                            Text { text: modelData.title; color: index <= flowStep ? "#172b45" : "#8b97a9"; font.pixelSize: 14; font.weight: Font.DemiBold }
                            Text { text: modelData.hint; color: "#8591a3"; font.pixelSize: 12 }
                        }
                        Item { Layout.fillWidth: true }
                        Text { visible: index < 3; text: "›"; color: "#b6c0ce"; font.pixelSize: 22 }
                    }
                }
            }
        }
        RowLayout {
            Layout.fillWidth: true; Layout.fillHeight: true; spacing: 18
            ColumnLayout {
                Layout.fillWidth: true; Layout.fillHeight: true; spacing: 10
                RowLayout {
                    Layout.fillWidth: true
                    Text { text: "巡检地图"; color: "#172b45"; font.pixelSize: 17; font.weight: Font.DemiBold }
                    Text { text: editRoute ? "点击地图选择观察点" : "路线与变化位置"; color: "#8290a3"; font.pixelSize: 12 }
                    Item { Layout.fillWidth: true }
                    ActionButton { objectName: "editRouteButton"; text: editRoute ? "完成编辑" : "编辑路线"; implicitHeight: 34; enabled: !busy && hasMap; onClicked: { editRoute=!editRoute; picked=false } }
                }
                NavMapView {
                    id: mapView
                    objectName: "inspectionMap"
                    Layout.fillWidth: true; Layout.fillHeight: true
                    mapData: navigationBridge.mapData
                    pose: navigationBridge.pose
                    pathPts: navigationBridge.path
                    trailPts: navigationBridge.trail
                    goal: navigationBridge.goal
                    routePoints: window.points
                    reachedWaypoints: window.reached
                    changeEvents: window.displayEvents
                    editMode: window.editRoute
                    interactionEnabled: !window.busy
                    compactHeader: true
                    onGoalPicked: { window.targetX=x; window.targetY=y; window.picked=true }
                }
                Rectangle {
                    Layout.fillWidth: true; Layout.preferredHeight: 60; radius: 11
                    color: editRoute ? "#eaf0fe" : "white"; border.color: editRoute ? "#cad9fb" : "#e5eaf2"
                    RowLayout {
                        anchors.fill: parent; anchors.leftMargin: 15; anchors.rightMargin: 12; spacing: 10
                        ColumnLayout {
                            Layout.fillWidth: true; spacing: 3
                            Text { Layout.fillWidth: true; elide: Text.ElideRight; text: editRoute ? (picked ? "已选中 · " + formatPosition([targetX,targetY]) : "点击地图选择观察位置") : (points.length ? "巡检路线 · " + points.length + " 个观察点" : "尚未设置巡检路线"); color: "#28446a"; font.pixelSize: 13; font.weight: Font.DemiBold }
                            Text { Layout.fillWidth: true; elide: Text.ElideRight; text: editRoute ? "按加入顺序巡视，到点后停留观察。" : (points.length ? "已到达 " + reached + " / " + points.length + "  ·  编号与地图路线点对应" : "可以先使用示例路线熟悉操作。"); color: "#7a899f"; font.pixelSize: 12 }
                        }
                        ActionButton {
                            objectName: "addRoutePointButton"
                            visible: editRoute; tone: "primary"; text: "加入路线"; implicitHeight: 36
                            enabled: picked && !busy && points.length < 50
                            onClicked: { navigationBridge.addRoutePoint(targetX,targetY); picked=false }
                        }
                        ActionButton { visible: !editRoute && !points.length; text: "使用示例路线"; implicitHeight: 36; enabled: hasMap && !busy; onClicked: navigationBridge.addExampleRoute() }
                        ActionButton { visible: !editRoute && points.length > 0; text: "路线详情"; implicitHeight: 36; onClicked: window.openSettings("route") }
                    }
                }
            }
            ColumnLayout {
                Layout.preferredWidth: window.width < 1150 ? 310 : 338
                Layout.minimumWidth: 310; Layout.maximumWidth: window.width < 1150 ? 310 : 338
                Layout.fillHeight: true; spacing: 14
                Rectangle {
                    Layout.fillWidth: true; Layout.preferredHeight: taskContent.implicitHeight+36
                    color: "white"; radius: 14; border.color: "#e5eaf2"
                    Column {
                        id: taskContent
                        anchors.left: parent.left; anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 18
                        spacing: 10
                        RowLayout {
                            width: parent.width
                            Text { text: "当前任务"; color: "#8190a4"; font.pixelSize: 12 }
                            Item { Layout.fillWidth: true }
                            Text { text: stage === "failed" && !busy ? "需关注" : busy ? "进行中" : "待命"; color: stage === "failed" && !busy ? "#b56a22" : "#148977"; font.pixelSize: 12 }
                        }
                        Text { width: parent.width; text: taskTitle; wrapMode: Text.Wrap; color: "#172b45"; font.pixelSize: 21; font.weight: Font.DemiBold }
                        Text { width: parent.width; text: window.taskHint(); wrapMode: Text.Wrap; color: "#718097"; font.pixelSize: 13; lineHeight: 1.15 }
                        ProgressBar {
                            id: routeProgress
                            width: parent.width; height: 5
                            from: 0; to: Math.max(1,points.length); value: reached; visible: points.length > 0
                            background: Rectangle { color: "#edf1f7"; radius: 3 }
                            contentItem: Item { Rectangle { width: parent.width*routeProgress.visualPosition; height: parent.height; color: "#2f6fed"; radius: 3 } }
                        }
                        ActionButton {
                            objectName: "primaryActionButton"
                            width: parent.width; height: 43; tone: motionBusy ? "danger" : "primary"
                            text: navigationBridge.sceneBusy ? "等待场景确认" : stopping ? "等待停止确认"
                                  : motionBusy ? "停止本次任务" : !points.length ? "设置巡检路线"
                                  : navigationBridge.referenceReady ? (stage === "completed" ? "再次对比巡检" : "开始对比巡检") : "开始首次记录"
                            enabled: !navigationBridge.sceneBusy && !stopping && (motionBusy || (!busy && (!points.length || readyToObserve)))
                            onClicked: { if (motionBusy) { stopRequested=true; navigationBridge.cancel() } else window.primaryAction() }
                        }
                        RowLayout {
                            width: parent.width
                            Text { text: "现场记录 " + referenceCount + " 个物体"; color: "#8591a3"; font.pixelSize: 12 }
                            Item { Layout.fillWidth: true }
                            Text { text: observations.fresh ? "当前观测 " + observations.objects + " 个" : "等待观测"; color: "#8591a3"; font.pixelSize: 12 }
                        }
                        ActionButton { visible: stage === "failed" && !busy; width: parent.width; text: "查看运行详情"; height: 32; onClicked: window.openSettings("diagnostics") }
                    }
                }
                InspectionResults { Layout.fillWidth: true; Layout.fillHeight: true; Layout.minimumHeight: 180; ui: window }
            }
        }
        RowLayout {
            Layout.fillWidth: true; spacing: 8
            Rectangle { width: 5; height: 5; radius: 2.5; color: "#96a8bf" }
            Text { text: layoutPreview ? "布局预览 · 示例数据 · 未连接机器人" : "仿真环境 · 几何物体观测"; color: "#8a98ab"; font.pixelSize: 12 }
            Item { Layout.fillWidth: true }
            Text { text: "首次记录 → 调整现场 → 对比巡检"; color: "#8a98ab"; font.pixelSize: 12 }
        }
    }
    InspectionSettings { id: settings; ui: window }
    Rectangle {
        anchors.horizontalCenter: parent.horizontalCenter; anchors.bottom: parent.bottom; anchors.bottomMargin: 50
        width: Math.min(window.width-80,700); height: noticeText.implicitHeight+28; radius: 10; z: 10
        color: "#172b45"; visible: window.notice.length > 0
        Text { id: noticeText; anchors.left: parent.left; anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 14; text: window.notice; wrapMode: Text.WrapAnywhere; color: "white"; font.pixelSize: 12 }
    }
}
