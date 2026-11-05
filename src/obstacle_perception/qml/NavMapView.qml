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
    color: "#f5f7fb"; border.color: "#dce4ef"; radius: 14; clip: true

    property var mapData: ({})
    property var pose: ({x: 0, y: 0, yaw: 0, valid: false})
    property var pathPts: []
    property var trailPts: []
    property var goal: ({x: 0, y: 0, valid: false})
    // Frontend overlays use the same real map-frame coordinates as the raster.
    // Reference-learning events should not be supplied as changeEvents.
    property var routePoints: []
    property int reachedWaypoints: 0
    property var changeEvents: []
    property bool interactionEnabled: true
    property bool editMode: false
    property bool compactHeader: false
    property bool inspectionLegend: true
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
    readonly property real padTop: compactHeader ? 56 : 112
    readonly property real padBottom: compactHeader
        ? Math.max(48, legendFlow.implicitHeight+20) : Math.max(64, legendFlow.implicitHeight+28)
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
        if (!isFinite(value) || value < 0 || value > 100) return "#e6ebf2"
        if (value === 0) return "#ffffff"
        var fraction=value/100
        return "rgb("+Math.round(238-156*fraction)+","+Math.round(244-141*fraction)+","+Math.round(250-121*fraction)+")"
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
    onRoutePointsChanged: overlayCanvas.requestPaint()
    onReachedWaypointsChanged: overlayCanvas.requestPaint()
    onChangeEventsChanged: overlayCanvas.requestPaint()
    onInteractionEnabledChanged: {
        hoverX=NaN; hoverY=NaN
        overlayCanvas.requestPaint()
    }
    onGoalChanged: {
        pendingX=NaN; pendingY=NaN
        overlayCanvas.requestPaint()
    }
    onWidthChanged: repaintAll()
    onHeightChanged: repaintAll()
    onPadTopChanged: repaintAll()
    onPadBottomChanged: repaintAll()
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
            c.strokeStyle="#63758d"; c.lineWidth=2; c.beginPath()
            c.moveTo(x,y-4); c.lineTo(x,y); c.lineTo(x+length,y); c.lineTo(x+length,y-4); c.stroke()
            c.font="13px sans-serif"; c.fillStyle="#63758d"; c.fillText(Number(value.toPrecision(3))+" m",x,y-8)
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
            drawPath(root.trailPts,"#7bb9ae",3,false)
            drawPath(root.routePoints || [],"#a7bce7",2,true)
            drawPath(root.pathPts,"#2f6fed",3,false)

            // A moved event connects its measured old/new positions. Removed
            // events retain the old position; additions use the new position.
            var events=root.changeEvents || []
            for (var e=0;e<events.length;++e) {
                var event=events[e]
                if (!event || ["added","moved","removed","reappeared"].indexOf(event.kind) < 0) continue
                var before=root.pair(event.before), after=root.pair(event.after)
                var position=event.kind === "removed" ? before : after
                if (!position) continue
                var color=({moved:"#2f6fed",added:"#148977",removed:"#b56a22",reappeared:"#7962bc"})[event.kind]
                var point=root.worldToScreen(position[0],position[1])
                if (event.kind === "moved" && before && after) {
                    var old=root.worldToScreen(before[0],before[1])
                    c.strokeStyle=color; c.lineWidth=2; c.setLineDash([4,3])
                    c.beginPath(); c.moveTo(old[0],old[1]); c.lineTo(point[0],point[1]); c.stroke(); c.setLineDash([])
                    c.fillStyle="#ffffff"; c.beginPath(); c.arc(old[0],old[1],5,0,Math.PI*2); c.fill(); c.stroke()
                }
                c.fillStyle="#ffffff"; c.strokeStyle=color; c.lineWidth=2
                c.beginPath(); c.arc(point[0],point[1],11,0,Math.PI*2); c.fill(); c.stroke()
                c.fillStyle=color; c.font="bold 13px sans-serif"; c.textAlign="center"; c.textBaseline="middle"
                c.fillText(event.kind === "moved" ? "移" : event.kind === "removed" ? "×" : event.kind === "reappeared" ? "返" : "+",point[0],point[1])
            }

            var route=root.routePoints || []
            for (var i=0;i<route.length;++i) {
                var location=root.pair(route[i])
                if (!location) continue
                var mark=root.worldToScreen(location[0],location[1]), crowded=false
                for (var j=0;j<route.length;++j) {
                    if (i === j) continue
                    var neighbour=root.pair(route[j])
                    if (!neighbour) continue
                    var nearby=root.worldToScreen(neighbour[0],neighbour[1])
                    if (Math.pow(mark[0]-nearby[0],2)+Math.pow(mark[1]-nearby[1],2) < 34*34) { crowded=true; break }
                }
                var badgeX=mark[0]+(crowded ? (i%2 === 0 ? -20 : 20) : 0)
                var badgeY=mark[1]-(crowded ? 25 : 0)
                var routeColor=i < root.reachedWaypoints ? "#148977" : "#2f6fed"
                if (crowded) {
                    // Offset only the number label. The dot and leader remain
                    // anchored to the actual waypoint, including nearby 1/2.
                    c.strokeStyle=routeColor; c.lineWidth=1.5; c.beginPath()
                    c.moveTo(mark[0],mark[1]); c.lineTo(badgeX,badgeY); c.stroke()
                    c.fillStyle=routeColor; c.beginPath(); c.arc(mark[0],mark[1],3.5,0,Math.PI*2); c.fill()
                }
                c.fillStyle=routeColor; c.strokeStyle="#ffffff"; c.lineWidth=2
                c.beginPath(); c.arc(badgeX,badgeY,12,0,Math.PI*2); c.fill(); c.stroke()
                c.fillStyle="#ffffff"; c.font="bold 14px sans-serif"; c.textAlign="center"; c.textBaseline="middle"
                c.fillText(String(i+1),badgeX,badgeY)
            }
            if (root.goal && root.goal.valid && root.pair(root.goal))
                cross(root.goal.x,root.goal.y,"#148977",false)
            if (root.interactionEnabled && isFinite(root.pendingX) && isFinite(root.pendingY))
                cross(root.pendingX,root.pendingY,"#2f6fed",true)
            if (root.pose && root.pose.valid && root.pair(root.pose) && isFinite(Number(root.pose.yaw))) {
                var robot=root.worldToScreen(root.pose.x,root.pose.y)
                c.save(); c.translate(robot[0],robot[1]); c.rotate(-Number(root.pose.yaw))
                c.fillStyle="#dbe7ff"; c.beginPath(); c.arc(0,0,16,0,Math.PI*2); c.fill()
                c.fillStyle="#2f6fed"; c.strokeStyle="#ffffff"; c.lineWidth=2
                c.beginPath(); c.moveTo(13,0); c.lineTo(-8,8); c.lineTo(-5,0); c.lineTo(-8,-8); c.closePath(); c.fill(); c.stroke(); c.restore()
            }
            c.restore()
        }
    }

    Column {
        anchors.centerIn: parent; width: Math.min(parent.width-48,360); spacing: 12; visible: !root.mapReady
        Rectangle {
            width: 58; height: 58; radius: 14; color: "#e6edfc"; anchors.horizontalCenter: parent.horizontalCenter
            Text { anchors.centerIn: parent; text: "地图"; color: "#2f6fed"; font.pixelSize: 17; font.bold: true }
        }
        Text { width: parent.width; text: "等待地图连接"; color: "#172b45"; horizontalAlignment: Text.AlignHCenter; font.pixelSize: 18; font.bold: true }
        Text {
            width: parent.width; text: "连接仿真后，这里会显示机器人位置、巡视路线和已确认变化。"
            color: "#63758d"; horizontalAlignment: Text.AlignHCenter; wrapMode: Text.Wrap; font.pixelSize: 14; lineHeight: 1.3
        }
    }
    Text {
        anchors.left: parent.left; anchors.right: fitButton.left; anchors.top: parent.top; anchors.margins: 18
        text: "巡视地图"; visible: !root.compactHeader
        color: "#172b45"; font.bold: true; font.pixelSize: 19; elide: Text.ElideRight
    }
    Text {
        anchors.left: parent.left; anchors.right: root.compactHeader ? fitButton.left : parent.right; anchors.top: parent.top
        anchors.leftMargin: 18; anchors.rightMargin: root.compactHeader ? 12 : 18; anchors.topMargin: root.compactHeader ? 21 : 46
        text: !root.mapReady ? "尚未收到地图" : (root.fitKnownArea && root.knownCells.found ? "已知区域" : "全图") + "  ·  "
              + (isFinite(root.hoverX) ? root.hoverX.toFixed(2)+", "+root.hoverY.toFixed(2)+" m" : root.pose && root.pose.valid ? "机器人已定位" : "等待机器人定位")
        color: "#63758d"; font.pixelSize: 13; elide: Text.ElideRight
    }
    Rectangle {
        anchors.left: parent.left; anchors.right: parent.right; anchors.top: parent.top
        anchors.leftMargin: 18; anchors.rightMargin: 18; anchors.topMargin: 72
        height: 28; radius: 7; visible: root.mapReady && !root.compactHeader
        color: root.interactionEnabled && root.editMode ? "#e3f3ef" : "#eaf0fa"
        Text {
            anchors.fill: parent; anchors.leftMargin: 10; anchors.rightMargin: 10; verticalAlignment: Text.AlignVCenter
            text: !root.interactionEnabled ? "查看模式 · 当前不能选点" : root.editMode ? "编辑路线 · 点击地图选择路线点" : "点击地图选择位置，再确认下一步操作"
            color: root.interactionEnabled && root.editMode ? "#148977" : "#395b8b"; font.pixelSize: 13; elide: Text.ElideRight
        }
    }
    Flow {
        id: legendFlow
        anchors.left: parent.left; anchors.right: parent.right; anchors.bottom: parent.bottom
        anchors.leftMargin: root.compactHeader ? 124 : 146; anchors.rightMargin: 18; anchors.bottomMargin: root.compactHeader ? 12 : 16
        spacing: root.compactHeader ? 8 : 10; visible: root.mapReady
        Repeater {
            model: [{label:"机器人",color:"#2f6fed",kind:"robot",show:true},
                    {label:"空地",color:"#ffffff",kind:"free",show:!root.inspectionLegend},
                    {label:"未知",color:"#e6ebf2",kind:"area",show:true},{label:"障碍",color:"#526781",kind:"area",show:true},
                    {label:"规划路径",color:"#2f6fed",kind:"line",show:root.inspectionLegend},{label:"行走轨迹",color:"#7bb9ae",kind:"line",show:true},
                    {label:"路线点",color:"#2f6fed",kind:"number",show:root.inspectionLegend},{label:"已到达",color:"#148977",kind:"number",show:root.inspectionLegend},
                    {label:"当前目标",color:"#148977",kind:"goal",show:root.inspectionLegend && !!(root.goal && root.goal.valid)},
                    {label:"确认变化",color:"#2f6fed",kind:"change",show:root.inspectionLegend && !!(root.changeEvents && root.changeEvents.length)}]
            delegate: Row {
                spacing: 5; height: 18; visible: modelData.show
                Rectangle {
                    anchors.verticalCenter: parent.verticalCenter
                    width: 16; height: modelData.kind === "line" ? 3 : 16
                    radius: modelData.kind === "area" || modelData.kind === "free" ? 3 : 8; color: modelData.color
                    border.width: modelData.kind === "free" ? 1 : 0; border.color: "#acbacd"
                    Text { anchors.centerIn: parent; text: modelData.kind === "number" ? "1" : modelData.kind === "change" ? "移" : modelData.kind === "robot" ? "▲" : modelData.kind === "goal" ? "+" : ""; color: "white"; font.pixelSize: 10; font.bold: true }
                }
                Text { text: modelData.label; color: "#63758d"; font.pixelSize: 13 }
            }
        }
    }

    MouseArea {
        anchors.fill: parent; hoverEnabled: true; acceptedButtons: Qt.LeftButton
        enabled: root.interactionEnabled && root.mapReady
        cursorShape: containsMouse && root.inPlot(mouseX,mouseY) ? Qt.CrossCursor : Qt.ArrowCursor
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
        anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 14
        width: 94; height: 30; radius: 8; z: 2
        color: fitHit.containsMouse ? "#dce7fc" : "#ffffff"; border.color: "#ccd9ee"
        opacity: root.mapReady ? 1 : 0.5
        Text {
            anchors.centerIn: parent; color: "#2f6fed"; font.pixelSize: 13
            text: root.fitKnownArea ? "显示全图" : "聚焦已知"
        }
        MouseArea {
            id: fitHit
            anchors.fill: parent; hoverEnabled: true; enabled: root.mapReady
            onClicked: root.fitKnownArea=!root.fitKnownArea
        }
    }
}
