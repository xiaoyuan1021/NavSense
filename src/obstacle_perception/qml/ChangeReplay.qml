import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import QtQuick.Controls.Material 2.15

ApplicationWindow {
    id: replayWindow
    objectName: "changeReplayWindow"
    width: 1180; height: 800
    minimumWidth: 1050; minimumHeight: 740
    visible: false
    title: "NavSense · 环境变化回放"
    color: "#101820"
    Material.theme: Material.Dark
    Material.accent: "#4ce0b3"
    font.family: "Noto Sans CJK SC"
    font.pixelSize: 14
    function positionText(value) { return value ? "(" + value.join(", ") + ") m" : "不存在" }
    onClosing: replayBridge.pause()
    ColumnLayout {
        anchors.fill: parent; anchors.margins: 22; spacing: 12
        RowLayout {
            Layout.fillWidth: true
            Label { text: "环境变化与遮挡回放"; color: "#e6edf3"; font.pixelSize: 28; font.bold: true }
            Item { Layout.fillWidth: true }
            Label { text: "NAVSENSE  /  OBSERVATION REPLAY"; color: "#4ce0b3"; font.pixelSize: 12 }
        }
        Label { text: "合成观测数据  ·  地图坐标系：" + replayBridge.snapshot.frame_id + "  ·  固定节奏播放，原始观测时间参与算法"; color: "#9baebb" }
        RowLayout {
            ComboBox {
                id: sceneChoice
                Layout.preferredWidth: 265
                model: replayBridge.scenes; textRole: "title"
                Component.onCompleted: {
                    for (var i=0; i<model.length; ++i)
                        if (model[i].id === replayBridge.snapshot.scene_id) currentIndex=i
                }
                onActivated: replayBridge.select(model[currentIndex].id)
            }
            Button { text: replayBridge.playing ? "暂停" : "播放"; enabled: !replayBridge.snapshot.done; onClicked: replayBridge.playing ? replayBridge.pause() : replayBridge.play() }
            Button { text: "下一帧"; enabled: !replayBridge.playing && !replayBridge.snapshot.done; onClicked: replayBridge.step() }
            Button { text: "重置"; onClicked: replayBridge.reset() }
            Button { text: "导出报告"; onClicked: replayBridge.exportReport() }
            ComboBox { model: ["慢速", "标准", "快速"]; currentIndex: 1; Layout.preferredWidth: 95; onActivated: replayBridge.setPace(currentIndex) }
            Item { Layout.fillWidth: true }
            Label { text: replayBridge.snapshot.index + " / " + replayBridge.snapshot.total_frames + (replayBridge.snapshot.done ? "  已结束" : " 帧"); color: "#4ce0b3" }
        }
        ProgressBar { Layout.fillWidth: true; from: 0; to: Math.max(1, replayBridge.snapshot.total_frames); value: replayBridge.snapshot.index }
        Rectangle {
            Layout.fillWidth: true; Layout.preferredHeight: 74; radius: 10; color: "#20363d"
            Column {
                anchors.fill: parent; anchors.margins: 14; spacing: 6
                Label { text: "当前判断"; font.pixelSize: 12; color: "#9baebb" }
                Label { text: replayBridge.headline; font.pixelSize: 22; font.bold: true; color: "#e6edf3" }
            }
        }
        RowLayout {
            Layout.fillWidth: true; Layout.fillHeight: true; spacing: 14
            Rectangle {
                Layout.fillWidth: true; Layout.fillHeight: true; color: "#182530"; radius: 10
                ColumnLayout {
                    anchors.fill: parent; anchors.margins: 16
                    Label { text: "当前物体状态"; font.bold: true; color: "#e6edf3" }
                    Label { text: "观测时刻 " + (replayBridge.snapshot.timestamp_ns / 1e9).toFixed(2) + " s  ·  检测 " + replayBridge.snapshot.observations.length + " 个"; color: "#9baebb" }
                    ListView {
                        Layout.fillWidth: true; Layout.fillHeight: true; clip: true; spacing: 8
                        model: replayBridge.snapshot.states
                        ScrollBar.vertical: ScrollBar {}
                        delegate: Rectangle {
                            width: ListView.view.width; height: stateText.implicitHeight + 24; radius: 7; color: "#223440"
                            Text {
                                id: stateText; anchors.left: parent.left; anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 12
                                wrapMode: Text.Wrap; font.pixelSize: 16; lineHeight: 1.4; color: modelData.status === "uncertain" || modelData.status === "suspected_missing" ? "#f2cd7b" : "#baf7e2"
                                text: modelData.object_id + "  ·  " + replayBridge.label(modelData.category) + "  /  " + replayBridge.label(modelData.status) + "\n" + replayBridge.label(modelData.reason)
                            }
                        }
                        Label { anchors.centerIn: parent; visible: replayBridge.snapshot.states.length === 0; text: "本帧无物体状态"; color: "#9baebb"; font.pixelSize: 12 }
                    }
                }
            }
            Rectangle {
                Layout.fillWidth: true; Layout.fillHeight: true; color: "#182530"; radius: 10
                ColumnLayout {
                    anchors.fill: parent; anchors.margins: 16
                    Label { text: "已确认事件  /  " + replayBridge.snapshot.events.length; font.bold: true; color: "#e6edf3" }
                    Label { text: "仅包含已播放到的事件"; color: "#9baebb" }
                    ListView {
                        Layout.fillWidth: true; Layout.fillHeight: true; clip: true; spacing: 8
                        model: replayBridge.snapshot.events
                        ScrollBar.vertical: ScrollBar {}
                        delegate: Rectangle {
                            width: ListView.view.width; height: eventText.implicitHeight+24; radius: 7; color: "#223440"
                            Text {
                                id: eventText; anchors.left: parent.left; anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 12
                                wrapMode: Text.Wrap; font.pixelSize: 16; lineHeight: 1.4; color: "#baf7e2"
                                text: replayBridge.label(modelData.kind) + "  ·  " + modelData.object_id + "  ·  " + (modelData.timestamp_ns/1e9).toFixed(2) + " s\n" + "之前 " + replayWindow.positionText(modelData.before) + " → 之后 " + replayWindow.positionText(modelData.after)
                            }
                        }
                        Label { anchors.centerIn: parent; visible: replayBridge.snapshot.events.length === 0; text: "暂无确认事件"; color: "#9baebb" }
                    }
                }
            }
        }
        RowLayout {
            Layout.fillWidth: true
            Label { text: "为什么这样判断"; color: "#e6edf3"; font.bold: true; font.pixelSize: 17 }
            Item { Layout.fillWidth: true }
            Button { text: "查看原始证据"; onClicked: evidenceDialog.open() }
        }
        Rectangle {
            Layout.fillWidth: true; Layout.preferredHeight: 115; color: "#0b1218"; radius: 8
            ListView {
                anchors.fill: parent; anchors.margins: 14; clip: true; spacing: 10
                model: replayBridge.evidenceCards; ScrollBar.vertical: ScrollBar {}
                delegate: Column {
                    width: ListView.view.width; spacing: 8
                    Label { text: modelData.title; color: "#4ce0b3"; font.pixelSize: 16; font.bold: true }
                    Text { width: parent.width; text: modelData.detail; color: "#c3d6e2"; font.pixelSize: 15; wrapMode: Text.Wrap }
                }
            }
        }
        Label { Layout.fillWidth: true; text: replayBridge.notice; visible: text.length > 0; wrapMode: Text.Wrap; color: "#4ce0b3"; font.pixelSize: 12 }
        Label { text: "回放用于验证变化判断；不代表机器人实际执行了巡视或主动复核。"; color: "#9baebb"; font.pixelSize: 12 }
    }
    Dialog {
        id: evidenceDialog
        title: "本帧原始证据"
        anchors.centerIn: parent; width: parent.width * 0.8; height: parent.height * 0.75
        modal: true; standardButtons: Dialog.Close
        contentItem: ScrollView { implicitWidth: 700; implicitHeight: 400; clip: true
            TextArea { text: replayBridge.evidence; readOnly: true; selectByMouse: true; wrapMode: TextEdit.Wrap; font.pixelSize: 14 }
        }
    }
}
