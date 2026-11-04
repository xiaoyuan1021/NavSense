import QtQuick 2.15

Rectangle {
    id: root
    property string text: ""
    property bool good: false
    implicitWidth: label.implicitWidth + 30
    implicitHeight: 28
    radius: 14
    color: good ? "#eaf5ef" : "#f1f3f7"
    Row {
        anchors.centerIn: parent; spacing: 6
        Rectangle { width: 6; height: 6; radius: 3; anchors.verticalCenter: parent.verticalCenter; color: root.good ? "#148977" : "#8b98aa" }
        Text { id: label; text: root.text; font.pixelSize: 12; color: root.good ? "#176957" : "#66758b" }
    }
}
