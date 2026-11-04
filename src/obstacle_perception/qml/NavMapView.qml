import QtQuick 2.15
import QtQuick.Layouts 1.15

// Adapted from Bot_Project/ui/botcockpit/qml/NavMapView.qml (local user project).
// Retains its map/path/trail/robot/goal visual grammar and click-to-pick workflow.
// No synthetic map or RobotState dependency: all coordinates below are in the
// OccupancyGrid header's frame. Replace mapData/pose/path arrays to notify QML.
Rectangle {
    id: root
    implicitWidth: 600; implicitHeight: 390
    Layout.minimumWidth: 280; Layout.minimumHeight: 220
    Layout.fillWidth: true; Layout.fillHeight: true
    color: "#fbfcfe"; border.color: "#cfd8e6"; radius: 8; clip: true

    property var mapData: ({})
    property var pose: ({x: 0, y: 0, yaw: 0, valid: false})
    property var pathPts: []
    property var trailPts: []
    property var goal: ({x: 0, y: 0, valid: false})
    signal goalPicked(real x, real y)
    property bool fitKnownArea: true

    readonly property var grid: mapData || ({})
    readonly property int gridWidth: Math.floor(Number(grid.width) || 0)
    readonly property int gridHeight: Math.floor(Number(grid.height) || 0)
    readonly property real resolution: Number(grid.resolution)
    readonly property real originX: Number(grid.origin_x)
    readonly property real originY: Number(grid.origin_y)
    readonly property real originYaw: Number(grid.origin_yaw)
    readonly property bool mapReady: gridWidth > 0 && gridHeight > 0
        && Number(grid.width) === gridWidth && Number(grid.height) === gridHeight
        && isFinite(resolution) && resolution > 0
        && isFinite(originX) && isFinite(originY) && isFinite(originYaw)
        && grid.data !== undefined && grid.data !== null
        && grid.data.length === gridWidth * gridHeight
    readonly property real padLeft: 24
    readonly property real padRight: 24
    readonly property real padTop: 62
    readonly property real padBottom: 42
    readonly property real plotWidth: Math.max(1, width-padLeft-padRight)
    readonly property real plotHeight: Math.max(1, height-padTop-padBottom)
    // These depend on map contents, not window size or pose. Scan once per map.
    readonly property var knownCells: findKnownCells()
    readonly property var viewCells: visibleCells()
    readonly property var bounds: computeBounds()
    readonly property real metersToPixels: mapReady
        ? Math.min(plotWidth / (bounds.x1-bounds.x0), plotHeight / (bounds.y1-bounds.y0)) : 1
    readonly property real offsetX: padLeft + (plotWidth-(bounds.x1-bounds.x0)*metersToPixels)/2
    readonly property real offsetY: padTop + (plotHeight-(bounds.y1-bounds.y0)*metersToPixels)/2
    property real hoverX: NaN
    property real hoverY: NaN
    property real pendingX: NaN
    property real pendingY: NaN

    function localToWorld(x, y) {
        var c = Math.cos(originYaw), s = Math.sin(originYaw)
        return [originX+c*x-s*y, originY+s*x+c*y]
    }
    function findKnownCells() {
        var found=false, x0=gridWidth, y0=gridHeight, x1=0, y1=0
        if (mapReady) {
            var data=grid.data, w=gridWidth, h=gridHeight
            for (var row=0;row<h;++row) {
                for (var col=0;col<w;++col) {
                    var value=Number(data[row*w+col])
                    if (!isFinite(value) || value < 0 || value > 100) continue
                    found=true; x0=Math.min(x0,col); y0=Math.min(y0,row)
                    x1=Math.max(x1,col+1); y1=Math.max(y1,row+1)
                }
            }
        }
        return {found: found, x0: x0, y0: y0, x1: x1, y1: y1}
    }
    function visibleCells() {
        if (!mapReady || !fitKnownArea || !knownCells.found)
            return {x0: 0, y0: 0, x1: gridWidth, y1: gridHeight}
        var margin=Math.max(2,Math.ceil(0.5/resolution),
                            Math.ceil(Math.max(knownCells.x1-knownCells.x0,
                                               knownCells.y1-knownCells.y0)*0.07))
        return {x0: Math.max(0,knownCells.x0-margin), y0: Math.max(0,knownCells.y0-margin),
                x1: Math.min(gridWidth,knownCells.x1+margin), y1: Math.min(gridHeight,knownCells.y1+margin)}
    }
    function computeBounds() {
        if (!mapReady) return {x0: 0, y0: 0, x1: 1, y1: 1}
        var x0=viewCells.x0*resolution, y0=viewCells.y0*resolution
        var x1=viewCells.x1*resolution, y1=viewCells.y1*resolution
        var corners=[localToWorld(x0,y0),localToWorld(x1,y0),localToWorld(x0,y1),localToWorld(x1,y1)]
        var xs=[], ys=[]
        for (var i=0;i<corners.length;++i) { xs.push(corners[i][0]); ys.push(corners[i][1]) }
        return {x0: Math.min.apply(null,xs), y0: Math.min.apply(null,ys),
                x1: Math.max.apply(null,xs), y1: Math.max.apply(null,ys)}
    }
    function worldToScreen(x, y) {
        return [offsetX+(x-bounds.x0)*metersToPixels, offsetY+(bounds.y1-y)*metersToPixels]
    }
    function screenToWorld(x, y) {
        return [bounds.x0+(x-offsetX)/metersToPixels, bounds.y1-(y-offsetY)/metersToPixels]
    }
    function containsWorld(x, y) {
        if (!mapReady || !isFinite(x) || !isFinite(y)) return false
        var dx=x-originX, dy=y-originY, c=Math.cos(originYaw), s=Math.sin(originYaw)
        var lx=c*dx+s*dy, ly=-s*dx+c*dy
        return lx >= 0 && ly >= 0 && lx < gridWidth*resolution && ly < gridHeight*resolution
    }
    function containsVisibleWorld(x,y) {
        if (!containsWorld(x,y)) return false
        var dx=x-originX, dy=y-originY, c=Math.cos(originYaw), s=Math.sin(originYaw)
        var col=(c*dx+s*dy)/resolution, row=(-s*dx+c*dy)/resolution
        return col >= viewCells.x0 && row >= viewCells.y0 && col < viewCells.x1 && row < viewCells.y1
    }
    function inPlot(x,y) {
        return x >= padLeft && x < padLeft+plotWidth && y >= padTop && y < padTop+plotHeight
    }
    function occupancyColor(value) {
        if (!isFinite(value) || value < 0 || value > 100) return "#bcc5d0"
        if (value === 0) return "#f0f4f9"
        var shade=Math.round(240-value*1.5)
        return "rgb("+shade+","+shade+","+Math.min(255,shade+12)+")"
    }
    function pair(p) {
        if (!p) return null
        var x=Number(p.x !== undefined ? p.x : p[0])
        var y=Number(p.y !== undefined ? p.y : p[1])
        return isFinite(x) && isFinite(y) ? [x,y] : null
    }
    function pathLength(points) {
        var length=0, previous=null
        for (var i=0;i<points.length;++i) {
            var current=pair(points[i])
            if (current && previous) {
                var dx=current[0]-previous[0], dy=current[1]-previous[1]
                length += Math.sqrt(dx*dx+dy*dy)
            }
            previous=current
        }
        return length
    }
    function repaintAll() {
        if (baseCanvas) baseCanvas.requestPaint()
        if (overlayCanvas) overlayCanvas.requestPaint()
    }
    onMapDataChanged: {
        pendingX=NaN; pendingY=NaN; hoverX=NaN; hoverY=NaN
        repaintAll()
    }
    onFitKnownAreaChanged: {
        pendingX=NaN; pendingY=NaN; hoverX=NaN; hoverY=NaN
        repaintAll()
    }
    onPoseChanged: overlayCanvas.requestPaint()
    onPathPtsChanged: overlayCanvas.requestPaint()
    onTrailPtsChanged: overlayCanvas.requestPaint()
    onGoalChanged: {
        pendingX=NaN; pendingY=NaN
        overlayCanvas.requestPaint()
    }
    onWidthChanged: repaintAll()
    onHeightChanged: repaintAll()
    Component.onCompleted: repaintAll()

    // Static occupancy raster: pose/path updates repaint only the overlay.
    Canvas {
        id: baseCanvas
        anchors.fill: parent
        onPaint: {
            var c=getContext("2d"); c.clearRect(0,0,width,height)
            if (!root.mapReady) return
            c.save(); c.beginPath(); c.rect(root.padLeft,root.padTop,root.plotWidth,root.plotHeight); c.clip()
            // Cell coordinates -> rotated map frame -> screen. One transform
            // replaces four per-cell vertex/trigonometry calculations.
            var scale=root.resolution*root.metersToPixels
            var cosine=Math.cos(root.originYaw), sine=Math.sin(root.originYaw)
            var origin=root.worldToScreen(root.originX,root.originY)
            c.transform(cosine*scale,-sine*scale,-sine*scale,-cosine*scale,origin[0],origin[1])
            var data=root.grid.data, w=root.gridWidth, area=root.viewCells
            for (var row=area.y0;row<area.y1;++row) {
                var start=area.x0, color=root.occupancyColor(Number(data[row*w+start]))
                for (var col=start+1;col<=area.x1;++col) {
                    var next=col < area.x1 ? root.occupancyColor(Number(data[row*w+col])) : ""
                    if (next === color) continue
                    c.fillStyle=color; c.fillRect(start,row,col-start,1)
                    start=col; color=next
                }
            }
            c.restore()
            // A metric ruler remains correct when resizing or rotating the map.
            var target=80/root.metersToPixels
            var unit=Math.pow(10,Math.floor(Math.log(target)/Math.LN10))
            var value=(target/unit >= 5 ? 5 : target/unit >= 2 ? 2 : 1)*unit
            var x=root.padLeft+6, y=height-18, length=value*root.metersToPixels
            c.strokeStyle="#5d6b80"; c.lineWidth=2; c.beginPath()
            c.moveTo(x,y-4); c.lineTo(x,y); c.lineTo(x+length,y); c.lineTo(x+length,y-4); c.stroke()
            c.font="11px sans-serif"; c.fillStyle="#5d6b80"; c.fillText(Number(value.toPrecision(3))+" m",x,y-8)
        }
    }

    Canvas {
        id: overlayCanvas
        anchors.fill: parent
        antialiasing: true
        onPaint: {
            var c=getContext("2d"); c.clearRect(0,0,width,height)
            if (!root.mapReady) return
            c.save(); c.beginPath(); c.rect(root.padLeft,root.padTop,root.plotWidth,root.plotHeight); c.clip()
            function drawPath(points,color,lineWidth,dashed) {
                c.strokeStyle=color; c.lineWidth=lineWidth; c.lineJoin="round"; c.lineCap="round"
                c.setLineDash(dashed ? [7,4] : [])
                c.beginPath(); var started=false
                for (var i=0;i<points.length;++i) {
                    var world=root.pair(points[i])
                    if (!world) { started=false; continue }
                    var p=root.worldToScreen(world[0],world[1])
                    if (!started) { c.moveTo(p[0],p[1]); started=true }
                    else c.lineTo(p[0],p[1])
                }
                c.stroke(); c.setLineDash([])
            }
            function cross(x,y,color,dashed) {
                var p=root.worldToScreen(x,y)
                c.strokeStyle=color; c.lineWidth=2; c.setLineDash(dashed ? [4,3] : [])
                c.beginPath(); c.moveTo(p[0]-9,p[1]); c.lineTo(p[0]+9,p[1]);
                c.moveTo(p[0],p[1]-9); c.lineTo(p[0],p[1]+9); c.stroke(); c.setLineDash([])
                c.beginPath(); c.arc(p[0],p[1],5,0,Math.PI*2); c.stroke()
            }
            drawPath(root.pathPts,"#1565c0",3,true)
            drawPath(root.trailPts,"#e67e22",4,false)
            if (root.goal && root.goal.valid && root.pair(root.goal))
                cross(root.goal.x,root.goal.y,"#0f8a4a",false)
            if (isFinite(root.pendingX) && isFinite(root.pendingY))
                cross(root.pendingX,root.pendingY,"#7b1fa2",true)
            if (root.pose && root.pose.valid && root.pair(root.pose) && isFinite(Number(root.pose.yaw))) {
                var robot=root.worldToScreen(root.pose.x,root.pose.y)
                c.save(); c.translate(robot[0],robot[1]); c.rotate(-Number(root.pose.yaw))
                c.fillStyle="#1565c0"; c.beginPath(); c.moveTo(11,0); c.lineTo(-7,6); c.lineTo(-7,-6); c.closePath(); c.fill(); c.restore()
            }
            c.restore()
        }
    }

    Text {
        anchors.centerIn: parent; visible: !root.mapReady
        text: "等待地图数据\n连接地图来源后显示占据栅格、位姿和路径"
        color: "#5d6b80"; horizontalAlignment: Text.AlignHCenter; font.pixelSize: 14
    }
    Text {
        anchors.left: parent.left; anchors.right: fitButton.left; anchors.top: parent.top; anchors.margins: 14
        text: root.mapReady ? "导航地图  ·  "+root.gridWidth+" × "+root.gridHeight+"  ·  "+Number(root.resolution.toPrecision(3))+" m/格" : "导航地图"
        color: "#1c2430"; font.bold: true; font.pixelSize: 13; elide: Text.ElideRight
    }
    Text {
        anchors.left: parent.left; anchors.top: parent.top; anchors.leftMargin: 14; anchors.topMargin: 36
        text: (root.fitKnownArea && root.knownCells.found ? "已知区域" : "全图") + "  ·  "
              + (isFinite(root.hoverX) ? root.hoverX.toFixed(2)+", "+root.hoverY.toFixed(2)+" m" : "路径 "+root.pathLength(root.pathPts).toFixed(1)+" m")
        color: "#5d6b80"; font.pixelSize: 12
    }
    Text {
        anchors.right: parent.right; anchors.bottom: parent.bottom; anchors.margins: 12
        text: "灰：未知/占据   蓝：路径   橙：轨迹   绿：目标"; color: "#5d6b80"; font.pixelSize: 11
    }

    MouseArea {
        anchors.fill: parent; hoverEnabled: true; acceptedButtons: Qt.LeftButton
        onPositionChanged: {
            var p=root.screenToWorld(mouseX,mouseY)
            if (root.inPlot(mouseX,mouseY) && root.containsVisibleWorld(p[0],p[1])) { root.hoverX=p[0]; root.hoverY=p[1] }
            else { root.hoverX=NaN; root.hoverY=NaN }
        }
        onExited: { root.hoverX=NaN; root.hoverY=NaN }
        onClicked: {
            var p=root.screenToWorld(mouse.x,mouse.y)
            if (!root.inPlot(mouse.x,mouse.y) || !root.containsVisibleWorld(p[0],p[1])) return
            root.pendingX=p[0]; root.pendingY=p[1]
            root.goalPicked(p[0],p[1])
            overlayCanvas.requestPaint()
        }
    }
    Rectangle {
        id: fitButton
        anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 10
        width: 84; height: 26; radius: 5; z: 2
        color: fitHit.containsMouse ? "#dce8f6" : "#eef3f9"; border.color: "#c5d2e4"
        opacity: root.mapReady ? 1 : 0.5
        Text {
            anchors.centerIn: parent; color: "#1565c0"; font.pixelSize: 12
            text: root.fitKnownArea ? "显示全图" : "聚焦已知"
        }
        MouseArea {
            id: fitHit
            anchors.fill: parent; hoverEnabled: true; enabled: root.mapReady
            onClicked: root.fitKnownArea=!root.fitKnownArea
        }
    }
}
