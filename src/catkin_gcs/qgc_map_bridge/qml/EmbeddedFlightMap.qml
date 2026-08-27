/****************************************************************************
 * Minimal embedded map derived from QGroundControl v4.2.4 FlightMap.qml.
 * The QGC FlightMap and QGroundControl QtLocation provider are used as-is;
 * ROS vehicles are deliberately lightweight MapQuickItem objects so the
 * full QGC Vehicle/MultiVehicle UI is not embedded.
 ****************************************************************************/

import QtQuick          2.3
import QtLocation       5.3
import QtPositioning    5.3

import QGroundControl                   1.0
import QGroundControl.FlightMap         1.0

Item {
    id: root
    width: 1000
    height: 700

    property bool firstCentered: false

    function centerFirstVehicle() {
        if (firstCentered || mapBridge.vehicles.length === 0)
            return
        var first = mapBridge.vehicles[0]
        map.center = QtPositioning.coordinate(first.latitude, first.longitude, first.altitude)
        map.zoomLevel = 17
        firstCentered = true
        mapBridge.reportFirstCenter(first.uavId, first.latitude, first.longitude)
    }

    function fitSwarm() {
        var values = mapBridge.vehicles
        if (values.length === 0) {
            mapBridge.reportMapError("No valid UAV GPS position")
            return
        }
        if (values.length === 1) {
            map.center = QtPositioning.coordinate(values[0].latitude, values[0].longitude, values[0].altitude)
            map.zoomLevel = 17
            return
        }
        var minLat = values[0].latitude
        var maxLat = values[0].latitude
        var minLon = values[0].longitude
        var maxLon = values[0].longitude
        for (var index = 1; index < values.length; index++) {
            minLat = Math.min(minLat, values[index].latitude)
            maxLat = Math.max(maxLat, values[index].latitude)
            minLon = Math.min(minLon, values[index].longitude)
            maxLon = Math.max(maxLon, values[index].longitude)
        }
        var latPadding = Math.max((maxLat - minLat) * 0.18, 0.00005)
        var lonPadding = Math.max((maxLon - minLon) * 0.18, 0.00005)
        map.setVisibleRegion(QtPositioning.rectangle(
            QtPositioning.coordinate(maxLat + latPadding, minLon - lonPadding),
            QtPositioning.coordinate(minLat - latPadding, maxLon + lonPadding)))
    }

    FlightMap {
        id: map
        anchors.fill: parent
        mapName: "embeddedRosSwarmMap"
        allowGCSLocationCenter: false
        allowVehicleLocationCenter: false
        center: QGroundControl.flightMapPosition
        zoomLevel: QGroundControl.flightMapZoom

        MapItemView {
            // Keep nine stable delegates for UAV-0..UAV-8. Replacing a
            // QVariantList at telemetry rate destroys MapQuickItems while the
            // scene graph renders and can crash QtQml.
            model: mapBridge.vehicleModel
            delegate: MapQuickItem {
                id: marker
                coordinate: QtPositioning.coordinate(
                    latitude, longitude, altitude)
                visible: gpsValid
                anchorPoint.x: markerBody.width / 2
                anchorPoint.y: markerBody.height / 2
                z: 100 + uavId

                sourceItem: Item {
                    id: markerBody
                    width: 72
                    height: 72

                    Image {
                        id: aircraft
                        anchors.horizontalCenter: parent.horizontalCenter
                        anchors.top: parent.top
                        width: 46
                        height: 46
                        source: "qrc:/qmlimages/vehicleArrowOpaque.svg"
                        sourceSize.width: width
                        sourceSize.height: height
                        mipmap: true
                        antialiasing: true
                        transform: Rotation {
                            origin.x: aircraft.width / 2
                            origin.y: aircraft.height / 2
                            angle: heading
                        }
                    }

                    Rectangle {
                        anchors.horizontalCenter: parent.horizontalCenter
                        anchors.top: aircraft.bottom
                        width: label.implicitWidth + 12
                        height: label.implicitHeight + 4
                        radius: 3
                        color: "#CC111827"
                        border.color: uavId === 0 ? "#E74C3C" : "#3498DB"
                        Text {
                            id: label
                            anchors.centerIn: parent
                            text: "UAV-" + uavId
                            color: "white"
                            font.bold: true
                            font.pixelSize: 13
                        }
                    }
                }
            }
        }

        Rectangle {
            anchors.left: parent.left
            anchors.bottom: parent.bottom
            anchors.margins: 10
            width: providerLabel.implicitWidth + 18
            height: providerLabel.implicitHeight + 10
            color: "#CC111827"
            border.color: "#3498DB"
            radius: 4
            Text {
                id: providerLabel
                anchors.centerIn: parent
                text: "QGroundControl FlightMap"
                color: "#E0E0E0"
                font.pixelSize: 12
                font.bold: true
            }
        }

        onErrorChanged: {
            if (error !== Map.NoError)
                mapBridge.reportMapError(errorString)
        }
    }

    Connections {
        target: mapBridge
        onVehiclesChanged: root.centerFirstVehicle()
        onFitRequested: root.fitSwarm()
    }

    Component.onCompleted: mapBridge.reportMapReady()
}
