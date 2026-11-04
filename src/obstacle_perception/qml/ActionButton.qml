import QtQuick 2.15
import QtQuick.Controls 2.15

Button {
    id: control
    property string tone: "secondary"
    implicitHeight: 40
    implicitWidth: Math.max(100, label.implicitWidth + 36)
    leftPadding: 14; rightPadding: 14
    topPadding: 0; bottomPadding: 0
    topInset: 0; bottomInset: 0; leftInset: 0; rightInset: 0
    hoverEnabled: true
    font.pixelSize: 14
    font.weight: Font.DemiBold
    contentItem: Text {
        id: label
        text: control.text; font: control.font
        horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter
        elide: Text.ElideRight
        color: !control.enabled ? "#96a1b2" : control.tone === "primary" ? "white"
               : control.tone === "danger" ? "#b54343" : "#28446a"
    }
    background: Rectangle {
        radius: 9
        color: !control.enabled ? "#eef1f5" : control.tone === "primary"
               ? (control.down ? "#2255c0" : control.hovered ? "#255fd7" : "#2f6fed")
               : control.tone === "danger" ? (control.hovered ? "#fbe4e4" : "#fff1f0")
               : (control.hovered ? "#e8eef8" : "#f2f5fa")
        border.width: control.visualFocus ? 2 : 1
        border.color: control.visualFocus ? "#2f6fed" : control.tone === "primary" && control.enabled ? "transparent" : "#e2e8f0"
    }
}
