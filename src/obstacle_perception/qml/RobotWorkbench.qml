import QtQuick 2.15
import QtQuick.Window 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Controls.Material 2.15

ApplicationWindow {
    id: window
    objectName: "robotWorkbench"
    visible: true
    minimumWidth: 620; minimumHeight: 510
    width: Math.max(minimumWidth, Math.min(1180, (Screen.desktopAvailableWidth || 1212)-32))
    height: Math.max(minimumHeight, Math.min(780, (Screen.desktopAvailableHeight || 852)-72))
    title: "NavSense · 机器人工作台"; color: "#f5f7fb"
    font.family: "Noto Sans CJK SC"; font.pixelSize: 14
    Material.theme: Material.Light; Material.accent: "#2f6fed"

    readonly property string sessionState: workbenchBridge.mappingState
    readonly property bool idle: sessionState === "idle"
    readonly property bool mapping: sessionState === "mapping"
    readonly property bool failed: sessionState === "error"
    readonly property bool hasMap: !!(workbenchBridge.mapData && workbenchBridge.mapData.width > 0)
    readonly property bool stacked: width < 840
    readonly property bool canStart: (idle || failed) && !workbenchBridge.busy
    readonly property bool canCancelStart: sessionState === "starting"
    readonly property bool canEnd: mapping && !workbenchBridge.busy
    readonly property var messages: workbenchBridge.logs || []
    readonly property string lastMessage: messages.length ? String(messages[messages.length-1]) : "启动建图后，运行记录会显示在这里。"
    property bool logsExpanded: false
    property bool closeRequested: false
    property string savedBeforeSession: ""
    onSessionStateChanged: if (sessionState === "starting") savedBeforeSession=workbenchBridge.savedMapPath || ""

    function stateLabel() {
        switch (sessionState) {
        case "idle": return "待启动"
        case "starting": return "启动中"
        case "mapping": return "建图中"
        case "stopping": return "结束中"
        case "error": return "需要检查"
        default: return "等待状态"
        }
    }
    function sessionHint() {
        switch (sessionState) {
        case "idle": return "点击开始后，工作台会启动仿真并接收机器人扫描。"
        case "starting": return workbenchBridge.status
        case "mapping": return "先转向空地，再按住前进。地图会随行驶更新。"
        case "stopping": return "正在结束本次建图，请等待工作台回到待启动状态。"
        case "error": return "打开下方运行日志查看原因，处理后可以重新启动。"
        default: return "正在读取工作台状态。"
        }
    }
    function saveCurrentMap() {
        if (!workbenchBridge.canSave || workbenchBridge.busy) return
        var name = mapName.text.trim()
        if (!name) name = "map-" + Qt.formatDateTime(new Date(), "yyyyMMdd-HHmmss")
        workbenchBridge.saveMap(name)
    }
    function confirmWorkbenchClose() {
        drivePad.releaseDrive("")
        closeRequested = true
        endDialog.open()
    }
    onActiveChanged: if (!active && drivePad) drivePad.releaseDrive("")
    onClosing: if (drivePad) drivePad.releaseDrive("")

    ColumnLayout {
        anchors.fill: parent; spacing: 0
        Rectangle {
            Layout.fillWidth: true; Layout.preferredHeight: 70
            color: "#ffffff"; border.color: "#e3e9f1"
            RowLayout {
                anchors.fill: parent; anchors.leftMargin: 22; anchors.rightMargin: 22; spacing: 12
                Rectangle {
                    Layout.preferredWidth: 38; Layout.preferredHeight: 38; radius: 11; color: "#172b45"
                    Text { anchors.centerIn: parent; text: "N"; color: "white"; font.bold: true; font.pixelSize: 24 }
                }
                Text { text: "NavSense"; color: "#172b45"; font.bold: true; font.pixelSize: 20 }
                Rectangle { Layout.preferredWidth: 1; Layout.preferredHeight: 19; color: "#d7dfe9" }
                Text { Layout.fillWidth: true; text: "机器人工作台"; color: "#28446a"; font.pixelSize: 17; font.weight: Font.DemiBold; elide: Text.ElideRight }
                StatusPill { text: window.stateLabel(); good: window.mapping }
            }
        }

        ScrollView {
            id: viewport
            Layout.fillWidth: true; Layout.fillHeight: true; clip: true
            contentWidth: availableWidth; contentHeight: page.implicitHeight + 32
            ScrollBar.horizontal.policy: ScrollBar.AlwaysOff
            ColumnLayout {
                id: page
                x: 16; y: 16; width: Math.max(1, viewport.availableWidth-32); spacing: 12
                GridLayout {
                    Layout.fillWidth: true; columns: window.stacked ? 1 : 2; columnSpacing: 14; rowSpacing: 12
                    Rectangle {
                        Layout.fillWidth: true; Layout.fillHeight: !window.stacked
                        Layout.preferredWidth: 710; Layout.minimumWidth: 290
                        Layout.preferredHeight: window.stacked ? 290 : 500
                        color: "white"; radius: 14; border.color: "#dce4ef"
                        ColumnLayout {
                            anchors.fill: parent; anchors.margins: 12; spacing: 8
                            RowLayout {
                                Layout.fillWidth: true; spacing: 10
                                Text { text: window.idle && window.hasMap ? "最近一次地图" : "实时地图"; color: "#172b45"; font.pixelSize: 18; font.weight: Font.DemiBold }
                                Item { Layout.fillWidth: true }
                                Text { text: window.hasMap ? "每格 " + Number(workbenchBridge.mapData.resolution).toFixed(2) + " 米" : "等待地图"; color: "#718097"; font.pixelSize: 12 }
                            }
                            Item {
                                Layout.fillWidth: true; Layout.fillHeight: true
                                NavMapView {
                                    objectName: "workbenchMap"; anchors.fill: parent; visible: window.hasMap
                                    compactHeader: true; inspectionLegend: false; interactionEnabled: false
                                    mapData: workbenchBridge.mapData; pose: workbenchBridge.pose; trailPts: workbenchBridge.trail
                                }
                                Rectangle {
                                    anchors.fill: parent; visible: !window.hasMap
                                    radius: 12; color: "#f5f7fb"; border.color: "#e5ebf3"
                                    Column {
                                        anchors.centerIn: parent; width: Math.min(parent.width-28,340); spacing: 10
                                        Text { width: parent.width; text: window.idle ? "地图将显示在这里" : "等待第一张地图"; color: "#28446a"; horizontalAlignment: Text.AlignHCenter; font.pixelSize: 20; font.weight: Font.DemiBold }
                                        Text { width: parent.width; text: window.idle ? "开始建图后，这里会逐步显示扫描到的房间轮廓。" : "机器人发布地图后，此区域会自动更新。"; color: "#718097"; horizontalAlignment: Text.AlignHCenter; wrapMode: Text.Wrap; font.pixelSize: 14 }
                                    }
                                }
                            }
                        }
                    }

                    ColumnLayout {
                        Layout.fillWidth: true; Layout.alignment: Qt.AlignTop
                        Layout.preferredWidth: window.stacked ? 680 : 324
                        Layout.maximumWidth: window.stacked ? 2000 : 342; Layout.minimumWidth: 282; spacing: 10
                        Rectangle {
                            Layout.fillWidth: true; Layout.preferredHeight: sessionBody.implicitHeight + 28
                            color: "#ffffff"; radius: 14; border.color: "#dce4ef"
                            Column {
                                id: sessionBody
                                x: 15; y: 14; width: parent.width-30; spacing: 8
                                Text { width: parent.width; text: "建图任务"; color: "#172b45"; font.pixelSize: 17; font.weight: Font.DemiBold }
                                Text { width: parent.width; text: window.sessionHint(); color: "#63758d"; font.pixelSize: 13; wrapMode: Text.Wrap; lineHeight: 1.15 }
                                ActionButton {
                                    objectName: window.mapping ? "stopMappingButton" : window.canCancelStart ? "cancelStartingButton" : "startMappingButton"
                                    width: parent.width; implicitHeight: 40; tone: window.canStart ? "primary" : "secondary"
                                    text: window.canStart ? (window.failed ? "重新启动建图" : "开始建图") : window.mapping ? "结束建图" : window.canCancelStart ? "取消启动" : window.stateLabel()
                                    enabled: window.canStart || window.canEnd || window.canCancelStart
                                    onClicked: {
                                        if (window.canStart) workbenchBridge.startMapping()
                                        else if (window.canCancelStart) workbenchBridge.stopMapping()
                                        else if (window.canEnd) { drivePad.releaseDrive(""); window.closeRequested=false; endDialog.open() }
                                    }
                                }
                            }
                        }
                        Rectangle {
                            Layout.fillWidth: true; Layout.preferredHeight: driveBody.implicitHeight + 28
                            color: "#ffffff"; radius: 14; border.color: "#dce4ef"
                            Column {
                                id: driveBody
                                x: 15; y: 14; width: parent.width-30; spacing: 7
                                Text { width: parent.width; text: "手动控制"; color: "#172b45"; font.pixelSize: 17; font.weight: Font.DemiBold }
                                Text { width: parent.width; text: workbenchBridge.canDrive ? "按住方向按钮移动，松开即停车。" : "机器人就绪后，方向按钮会亮起。"; color: "#63758d"; font.pixelSize: 13; wrapMode: Text.Wrap }
                                WorkbenchDrivePad {
                                    id: drivePad; objectName: "workbenchDrivePad"
                                    width: Math.min(parent.width,310); anchors.horizontalCenter: parent.horizontalCenter
                                    height: implicitHeight; available: workbenchBridge.canDrive && window.active
                                    onDriveRequested: workbenchBridge.drive(direction)
                                    onStopRequested: workbenchBridge.stopDrive()
                                }
                            }
                        }
                        Rectangle {
                            Layout.fillWidth: true; Layout.preferredHeight: saveBody.implicitHeight + 28
                            color: "#ffffff"; radius: 14; border.color: "#dce4ef"
                            Column {
                                id: saveBody
                                x: 15; y: 14; width: parent.width-30; spacing: 8
                                Text { width: parent.width; text: "保存地图"; color: "#172b45"; font.pixelSize: 17; font.weight: Font.DemiBold }
                                RowLayout {
                                    width: parent.width; spacing: 8
                                    TextField {
                                        id: mapName; objectName: "mapNameInput"; Layout.fillWidth: true; Layout.minimumWidth: 70
                                        implicitHeight: 38; selectByMouse: true; font.pixelSize: 13
                                        placeholderText: "名称（留空用时间）"; onAccepted: window.saveCurrentMap()
                                    }
                                    ActionButton { objectName: "saveMapButton"; text: "保存地图"; tone: window.mapping ? "primary" : "secondary"; implicitWidth: 92; implicitHeight: 38; enabled: workbenchBridge.canSave && !workbenchBridge.busy; onClicked: window.saveCurrentMap() }
                                }
                                Text { width: parent.width; visible: !workbenchBridge.savedMapPath; text: "收到地图后即可保存。"; color: "#718097"; font.pixelSize: 12 }
                                TextEdit { id: savedPath; visible: false; readOnly: true; text: workbenchBridge.savedMapPath }
                                RowLayout {
                                    visible: !!workbenchBridge.savedMapPath; width: parent.width; spacing: 6
                                    Text {
                                        Layout.fillWidth: true; elide: Text.ElideRight
                                        text: workbenchBridge.savedMapPath === window.savedBeforeSession ? "上次保存的地图" : "地图已保存"
                                        color: "#148977"; font.pixelSize: 13; font.weight: Font.DemiBold
                                    }
                                    ToolButton {
                                        id: openSavedFolder; objectName: "openSavedMapFolderButton"
                                        text: "打开文件夹"; font.pixelSize: 12; leftPadding: 3; rightPadding: 3; implicitHeight: 30; hoverEnabled: true
                                        Accessible.description: workbenchBridge.savedMapPath
                                        onClicked: workbenchBridge.openMapFolder()
                                        ToolTip {
                                            id: pathTip; visible: openSavedFolder.hovered || openSavedFolder.visualFocus; delay: 500
                                            width: Math.min(window.width-48, 420); text: workbenchBridge.savedMapPath
                                            contentItem: Text { text: pathTip.text; wrapMode: Text.WrapAnywhere; color: "white"; font.pixelSize: 12 }
                                            background: Rectangle { color: "#263a55"; radius: 6 }
                                        }
                                    }
                                    ToolButton {
                                        id: copySavedPath; objectName: "copySavedMapPathButton"
                                        text: copied ? "已复制" : "复制路径"; font.pixelSize: 12; leftPadding: 3; rightPadding: 3; implicitHeight: 30
                                        property bool copied: false
                                        onClicked: { savedPath.selectAll(); savedPath.copy(); savedPath.deselect(); copied=true; copyNotice.restart() }
                                        Timer { id: copyNotice; interval: 1400; onTriggered: copySavedPath.copied=false }
                                    }
                                }
                            }
                        }
                    }
                }
                Rectangle {
                    id: logSection
                    Layout.fillWidth: true; Layout.preferredHeight: logBody.implicitHeight + 24
                    color: "white"; radius: 12; border.color: "#dce4ef"
                    property bool revealPending: false
                    // ScrollView exposes its page's Flickable as a generic Item.
                    readonly property var scrollArea: viewport.contentItem
                    Connections {
                        target: logSection.scrollArea
                        function onContentHeightChanged() {
                            if (!logSection.revealPending || !window.logsExpanded) return
                            logSection.revealPending = false
                            var scroll = logSection.scrollArea
                            scroll.contentY = scroll.originY + Math.max(0, scroll.contentHeight-scroll.height)
                        }
                    }
                    Column {
                        id: logBody
                        x: 14; y: 12; width: parent.width-28; spacing: 6
                        RowLayout {
                            width: parent.width; spacing: 10
                            Text { text: "运行日志"; color: "#172b45"; font.pixelSize: 15; font.weight: Font.DemiBold }
                            Text { Layout.fillWidth: true; text: workbenchBridge.status || window.lastMessage; color: window.failed ? "#ad5e28" : "#63758d"; font.pixelSize: 13; elide: Text.ElideRight }
                            ActionButton {
                                objectName: "toggleLogsButton"; text: window.logsExpanded ? "收起日志" : "展开日志"
                                implicitWidth: 88; implicitHeight: 32
                                onClicked: {
                                    logSection.revealPending = !window.logsExpanded
                                    window.logsExpanded = !window.logsExpanded
                                    if (!window.logsExpanded && logSection.scrollArea) logSection.scrollArea.returnToBounds()
                                }
                            }
                        }
                        RowLayout {
                            width: parent.width; spacing: 8; visible: window.logsExpanded
                            Text {
                                Layout.fillWidth: true; wrapMode: Text.Wrap
                                text: workbenchBridge.diagnosticsPath ? "遇到故障时，可将诊断摘要发给维护者。" : "开始建图后，即可查看本次诊断记录。"; color: "#63758d"; font.pixelSize: 12
                            }
                            ActionButton {
                                id: copyDiagnosticsButton; objectName: "copyDiagnosticsButton"
                                text: copied ? "已复制" : "复制诊断摘要"; implicitWidth: 126; implicitHeight: 32
                                enabled: !!workbenchBridge.diagnosticsPath; property bool copied: false
                                onClicked: { workbenchBridge.copyDiagnostics(); copied=true; diagnosticNotice.restart() }
                                Timer { id: diagnosticNotice; interval: 1400; onTriggered: copyDiagnosticsButton.copied=false }
                            }
                            ActionButton {
                                objectName: "openDiagnosticsFolderButton"; text: "打开本次日志"; implicitHeight: 32
                                enabled: !!workbenchBridge.diagnosticsPath
                                onClicked: workbenchBridge.openDiagnosticsFolder()
                            }
                        }
                        ListView {
                            id: logList; objectName: "workbenchLogs"
                            width: parent.width; height: 120; visible: window.logsExpanded; clip: true; spacing: 4
                            model: window.messages
                            delegate: Text { width: ListView.view.width-16; text: String(modelData); color: "#52647e"; font.pixelSize: 12; wrapMode: Text.WrapAnywhere }
                            Text { anchors.centerIn: parent; visible: !logList.count; text: "暂无运行记录"; color: "#718097"; font.pixelSize: 12 }
                            ScrollBar.vertical: ScrollBar {}
                            onCountChanged: if (visible && count) Qt.callLater(function() { logList.positionViewAtEnd() })
                            onVisibleChanged: if (visible && count) Qt.callLater(function() { logList.positionViewAtEnd() })
                        }
                    }
                }
            }
        }
    }
    Dialog {
        id: endDialog; objectName: "endMappingDialog"
        parent: Overlay.overlay; anchors.centerIn: parent
        width: Math.min(window.width-48,420); modal: true; focus: true
        title: window.closeRequested ? "关闭机器人工作台？" : "结束本次建图？"; closePolicy: Popup.CloseOnEscape
        // Paint the full panel directly on the VM's software renderer.
        background: Rectangle { color: "#ffffff"; border.color: "#dce4ef"; radius: 12 }
        onClosed: window.closeRequested=false
        contentItem: ColumnLayout {
            spacing: 16
            Text {
                Layout.fillWidth: true; wrapMode: Text.Wrap; color: "#52647e"; font.pixelSize: 14
                text: "工作台将关闭建图仿真。如果还要保留新扫描的区域，请返回工作台保存地图。"
            }
            RowLayout {
                Layout.fillWidth: true; spacing: 8
                Item { Layout.fillWidth: true }
                ActionButton { objectName: "returnWorkbenchButton"; text: "返回工作台"; onClicked: endDialog.close() }
                ActionButton {
                    objectName: window.closeRequested ? "confirmCloseWorkbenchButton" : "confirmStopMappingButton"
                    text: window.closeRequested ? "确认关闭" : "确认结束"; tone: "danger"; enabled: window.canEnd
                    onClicked: {
                        var closeWindow = window.closeRequested
                        endDialog.close()
                        if (closeWindow) workbenchBridge.closeWindow()
                        else workbenchBridge.stopMapping()
                    }
                }
            }
        }
    }
}
