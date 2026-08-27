#include "RosMapBridge.h"

#include <cmath>
#include <iostream>

#include <boost/bind.hpp>
#include <sensor_msgs/NavSatStatus.h>

namespace {
constexpr double kEarthRadiusMeters = 6378137.0;
constexpr double kWorldOriginLatitude = 37.615223;
constexpr double kWorldOriginLongitude = -122.389979;
constexpr double kWorldOriginAltitude = 0.0;

double quaternionYaw(const geometry_msgs::Quaternion& q) {
    const double siny = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny, cosy);
}

double yawToHeading(double yaw) {
    double heading = 90.0 - yaw * 180.0 / M_PI;
    while (heading < 0.0) heading += 360.0;
    while (heading >= 360.0) heading -= 360.0;
    return heading;
}
}  // namespace

VehicleListModel::VehicleListModel(QObject* parent)
    : QAbstractListModel(parent) {}

int VehicleListModel::rowCount(const QModelIndex& parent) const {
    return parent.isValid() ? 0 : static_cast<int>(rows_.size());
}

QVariant VehicleListModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid() || index.row() < 0
        || index.row() >= static_cast<int>(rows_.size())) return QVariant();
    const Row& row = rows_.at(index.row());
    switch (role) {
    case UavIdRole: return index.row();
    case GpsValidRole: return row.gpsValid;
    case LatitudeRole: return row.latitude;
    case LongitudeRole: return row.longitude;
    case AltitudeRole: return row.altitude;
    case HeadingRole: return row.heading;
    default: return QVariant();
    }
}

QHash<int, QByteArray> VehicleListModel::roleNames() const {
    return {
        {UavIdRole, "uavId"},
        {GpsValidRole, "gpsValid"},
        {LatitudeRole, "latitude"},
        {LongitudeRole, "longitude"},
        {AltitudeRole, "altitude"},
        {HeadingRole, "heading"},
    };
}

void VehicleListModel::updateVehicle(
    int uavId, bool gpsValid, double latitude, double longitude,
    double altitude, double heading) {
    if (uavId < 0 || uavId >= static_cast<int>(rows_.size())) return;
    Row& row = rows_.at(uavId);
    if (row.gpsValid == gpsValid && row.latitude == latitude
        && row.longitude == longitude && row.altitude == altitude
        && row.heading == heading) return;
    row.gpsValid = gpsValid;
    row.latitude = latitude;
    row.longitude = longitude;
    row.altitude = altitude;
    row.heading = heading;
    const QModelIndex changed = index(uavId, 0);
    emit dataChanged(changed, changed, {
        GpsValidRole, LatitudeRole, LongitudeRole, AltitudeRole, HeadingRole});
}

RosMapBridge::RosMapBridge(ros::NodeHandle& node, QObject* parent)
    : QObject(parent), vehicleModel_(this) {
    subscribers_.reserve(18);
    for (int uavId = 0; uavId < 9; ++uavId) {
        subscribers_.push_back(node.subscribe<sensor_msgs::NavSatFix>(
            "/plane_" + std::to_string(uavId) + "/mavros/global_position/global",
            1, boost::bind(&RosMapBridge::globalCallback, this, _1, uavId)));
        subscribers_.push_back(node.subscribe<geometry_msgs::PoseStamped>(
            "/plane_" + std::to_string(uavId) + "/mavros/local_position/pose",
            1, boost::bind(&RosMapBridge::localCallback, this, _1, uavId)));
    }
    gazeboSubscriber_ = node.subscribe<gazebo_msgs::ModelStates>(
        "/gazebo/model_states", 1, &RosMapBridge::gazeboCallback, this);
    connect(&flushTimer_, &QTimer::timeout, this, &RosMapBridge::flushTelemetry);
    flushTimer_.start(100);
    std::cout << "[QGC Map] 已订阅 UAV-0..UAV-8 的 GPS 与本地姿态" << std::endl;
}

QVariantList RosMapBridge::vehicles() const {
    return vehicles_;
}

QAbstractItemModel* RosMapBridge::vehicleModel() {
    return &vehicleModel_;
}

void RosMapBridge::requestFit() {
    std::cout << "[QGC Map] fitting map to valid UAV GPS positions" << std::endl;
    emit fitRequested();
}

void RosMapBridge::reportMapReady() {
    std::cout << "[QGC Map] QGroundControl FlightMap QML ready" << std::endl;
}

void RosMapBridge::reportMapError(const QString& message) {
    std::cout << "[QGC Map] tile provider unavailable: "
              << message.toStdString() << std::endl;
}

void RosMapBridge::reportFirstCenter(
    int uavId, double latitude, double longitude) {
    std::cout << "[QGC Map] First map center: UAV-" << uavId << " "
              << latitude << ", " << longitude << std::endl;
}

void RosMapBridge::globalCallback(
    const sensor_msgs::NavSatFix::ConstPtr& message, int uavId) {
    const bool finite = std::isfinite(message->latitude)
        && std::isfinite(message->longitude)
        && std::isfinite(message->altitude);
    const bool withinBounds = std::abs(message->latitude) <= 90.0
        && std::abs(message->longitude) <= 180.0;
    const bool nonZero = std::abs(message->latitude) > 1e-8
        || std::abs(message->longitude) > 1e-8;
    const bool valid = finite && withinBounds && nonZero
        && message->status.status != sensor_msgs::NavSatStatus::STATUS_NO_FIX;

    bool announce = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Telemetry& value = telemetry_.at(uavId);
        value.gpsValid = valid;
        if (valid) {
            value.latitude = message->latitude;
            value.longitude = message->longitude;
            value.altitude = message->altitude;
            if (!value.gpsAnnounced) {
                value.gpsAnnounced = true;
                announce = true;
            }
        }
        dirty_ = true;
    }
    if (announce) {
        std::cout << "[QGC Map] UAV-" << uavId << " GPS available" << std::endl;
    }
}

void RosMapBridge::localCallback(
    const geometry_msgs::PoseStamped::ConstPtr& message, int uavId) {
    const double heading = yawToHeading(quaternionYaw(message->pose.orientation));
    std::lock_guard<std::mutex> lock(mutex_);
    Telemetry& value = telemetry_.at(uavId);
    value.localValid = std::isfinite(message->pose.position.x)
        && std::isfinite(message->pose.position.y)
        && std::isfinite(message->pose.position.z);
    value.localX = message->pose.position.x;
    value.localY = message->pose.position.y;
    value.localZ = message->pose.position.z;
    value.heading = heading;
    dirty_ = true;
}

void RosMapBridge::gazeboCallback(
    const gazebo_msgs::ModelStates::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (int uavId = 0; uavId < 9; ++uavId) {
        const std::array<std::string, 4> candidates = {
            "standard_vtol_" + std::to_string(uavId),
            "plane_" + std::to_string(uavId),
            "iris_" + std::to_string(uavId),
            "uav" + std::to_string(uavId),
        };
        bool found = false;
        for (std::size_t index = 0; index < message->name.size(); ++index) {
            bool matches = false;
            for (const std::string& candidate : candidates) {
                if (message->name[index] == candidate) {
                    matches = true;
                    break;
                }
            }
            if (!matches || index >= message->pose.size()) continue;
            const geometry_msgs::Pose& pose = message->pose[index];
            Telemetry& value = telemetry_.at(uavId);
            value.gazeboValid = std::isfinite(pose.position.x)
                && std::isfinite(pose.position.y)
                && std::isfinite(pose.position.z);
            value.gazeboX = pose.position.x;
            value.gazeboY = pose.position.y;
            value.gazeboZ = pose.position.z;
            value.gazeboHeading = yawToHeading(quaternionYaw(pose.orientation));
            found = true;
            break;
        }
        if (!found) telemetry_.at(uavId).gazeboValid = false;
    }
    dirty_ = true;
}

void RosMapBridge::flushTelemetry() {
    std::array<Telemetry, 9> snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!dirty_) return;
        snapshot = telemetry_;
        dirty_ = false;
    }

    QVariantList next;
    for (int uavId = 0; uavId < 9; ++uavId) {
        const Telemetry& value = snapshot.at(uavId);
        const bool positionValid = value.gazeboValid
            || value.gpsValid || value.localValid;
        double latitude = value.latitude;
        double longitude = value.longitude;
        double altitude = value.altitude;
        double heading = value.heading;
        if (value.gazeboValid || (!value.gpsValid && value.localValid)) {
            const double east = value.gazeboValid ? value.gazeboX : value.localX;
            const double north = value.gazeboValid ? value.gazeboY : value.localY;
            const double up = value.gazeboValid ? value.gazeboZ : value.localZ;
            latitude = kWorldOriginLatitude
                + north / kEarthRadiusMeters * 180.0 / M_PI;
            longitude = kWorldOriginLongitude
                + east / (kEarthRadiusMeters
                    * std::cos(kWorldOriginLatitude * M_PI / 180.0))
                    * 180.0 / M_PI;
            altitude = kWorldOriginAltitude + up;
            if (value.gazeboValid) heading = value.gazeboHeading;
        }
        vehicleModel_.updateVehicle(
            uavId, positionValid, latitude, longitude, altitude, heading);
        if (positionValid) {
            QVariantMap item;
            item.insert("uavId", uavId);
            item.insert("latitude", latitude);
            item.insert("longitude", longitude);
            item.insert("altitude", altitude);
            item.insert("heading", heading);
            next.append(item);
        }
    }
    vehicles_ = next;
    emit vehiclesChanged();
}
