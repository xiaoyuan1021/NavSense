import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Item {
    id: pad
    property bool available: false
    property string heldDirection: ""
    signal driveRequested(string direction)
    signal stopRequested()
    implicitHeight: 126

    function beginDrive(direction) {
        if (!available || !direction) return
        heldDirection = direction
        driveRequested(direction)
    }
    function releaseDrive(direction) {
        // A late release from a previous button must not cancel the new one.
        if (!heldDirection || (direction && heldDirection !== direction)) return
        heldDirection = ""
        stopRequested()
    }
    function stopNow() {
        heldDirection = ""
        stopRequested()
    }
    onAvailableChanged: if (!available) releaseDrive("")
    Timer {
        interval: 100; repeat: true
        running: pad.available && pad.heldDirection.length > 0
        onTriggered: pad.driveRequested(pad.heldDirection)
    }
    GridLayout {
        anchors.fill: parent; columns: 3; rowSpacing: 6; columnSpacing: 6
        Repeater {
            model: [{key:"forward",label:"↑  前进",row:0,col:1},
                    {key:"left",label:"↶  左转",row:1,col:0},
                    {key:"stop",label:"停车",row:1,col:1},
                    {key:"right",label:"右转  ↷",row:1,col:2},
                    {key:"backward",label:"↓  后退",row:2,col:1}]
            delegate: ActionButton {
                objectName: "drive-" + modelData.key
                Layout.row: modelData.row; Layout.column: modelData.col
                Layout.fillWidth: true; Layout.fillHeight: true; Layout.preferredWidth: 70
                implicitWidth: 70; implicitHeight: 38; leftPadding: 3; rightPadding: 3
                text: modelData.label; enabled: pad.available
                tone: modelData.key === "stop" ? "danger" : "secondary"
                onPressed: {
                    if (modelData.key === "stop") pad.stopNow()
                    else pad.beginDrive(modelData.key)
                }
                onReleased: pad.releaseDrive(modelData.key)
                onCanceled: pad.releaseDrive(modelData.key)
            }
        }
    }
}
