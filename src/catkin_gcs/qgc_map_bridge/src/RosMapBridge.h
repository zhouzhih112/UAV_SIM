#pragma once

#include <array>
#include <mutex>
#include <vector>

#include <QAbstractListModel>
#include <QObject>
#include <QTimer>
#include <QVariantList>

#include <geometry_msgs/PoseStamped.h>
#include <gazebo_msgs/ModelStates.h>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>

class VehicleListModel : public QAbstractListModel {
public:
    enum Roles {
        UavIdRole = Qt::UserRole + 1,
        GpsValidRole,
        LatitudeRole,
        LongitudeRole,
        AltitudeRole,
        HeadingRole,
    };

    explicit VehicleListModel(QObject* parent = nullptr);
    int rowCount(const QModelIndex& parent = QModelIndex()) const override;
    QVariant data(const QModelIndex& index, int role) const override;
    QHash<int, QByteArray> roleNames() const override;
    void updateVehicle(int uavId, bool gpsValid, double latitude,
                       double longitude, double altitude, double heading);

private:
    struct Row {
        bool gpsValid = false;
        double latitude = 0.0;
        double longitude = 0.0;
        double altitude = 0.0;
        double heading = 0.0;
    };
    std::array<Row, 9> rows_;
};

class RosMapBridge : public QObject {
    Q_OBJECT
    Q_PROPERTY(QVariantList vehicles READ vehicles NOTIFY vehiclesChanged)
    Q_PROPERTY(QAbstractItemModel* vehicleModel READ vehicleModel CONSTANT)

public:
    explicit RosMapBridge(ros::NodeHandle& node, QObject* parent = nullptr);

    QVariantList vehicles() const;
    QAbstractItemModel* vehicleModel();

    Q_INVOKABLE void requestFit();
    Q_INVOKABLE void reportMapReady();
    Q_INVOKABLE void reportMapError(const QString& message);
    Q_INVOKABLE void reportFirstCenter(int uavId, double latitude, double longitude);

signals:
    void vehiclesChanged();
    void fitRequested();

private slots:
    void flushTelemetry();

private:
    struct Telemetry {
        bool gpsValid = false;
        bool gpsAnnounced = false;
        bool localValid = false;
        bool gazeboValid = false;
        double latitude = 0.0;
        double longitude = 0.0;
        double altitude = 0.0;
        double localX = 0.0;
        double localY = 0.0;
        double localZ = 0.0;
        double gazeboX = 0.0;
        double gazeboY = 0.0;
        double gazeboZ = 0.0;
        double gazeboHeading = 0.0;
        double heading = 0.0;
    };

    void globalCallback(const sensor_msgs::NavSatFix::ConstPtr& message, int uavId);
    void localCallback(const geometry_msgs::PoseStamped::ConstPtr& message, int uavId);
    void gazeboCallback(const gazebo_msgs::ModelStates::ConstPtr& message);

    mutable std::mutex mutex_;
    std::array<Telemetry, 9> telemetry_;
    std::vector<ros::Subscriber> subscribers_;
    ros::Subscriber gazeboSubscriber_;
    QVariantList vehicles_;
    VehicleListModel vehicleModel_;
    bool dirty_ = true;
    QTimer flushTimer_;
};
