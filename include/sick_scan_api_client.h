#ifndef SICK_SCAN_API_CLIENT_H
#define SICK_SCAN_API_CLIENT_H

#include <atomic>
#include <cstddef>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>

#include "sick_scan_xd/sick_scan_api.h"

struct TrackedCluster
{
    Eigen::Vector3d centroid;
    int color_idx;
};

class SickScanApiClient
{
public:
    SickScanApiClient(std::string launchfile, std::string host);
    ~SickScanApiClient();

    void connect();
    void disconnect();
    bool isConnected() const;

    void startVisualization();
    void stopVisualization();
    bool isVisualizationRunning();

    void startRecording();
    void stopRecording();

    void setRecordPath(std::string path);
    void setNMEARecordFlag(bool flag);
    void setRecordFrequency(float frequency);
    void setDrawBoundingBoxFlag(bool flag);

    void enableMergerCandidateMode(
        const std::string& sensor_ip,
        double sensor_x,
        double sensor_y,
        double sensor_yaw_deg
    );

    void disableMergerCandidateMode();

    pcl::PointCloud<pcl::PointXYZ>::Ptr readSharedCloud();

    void detectClusters(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        std::vector<pcl::PointIndices>& cluster_indices,
        pcl::PointIndices::Ptr& ground_indices
    );

    void generate_and_transmit_NMEA_for_cluster(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        const pcl::PointIndices& cluster_indices
    );

    void playbackFromPCD(const std::string& folder);

    void playbackMergerFromPCD(
        const std::string& folder,
        const std::string& sync_session_id
    );

    void setMergerCandidateTimestampOverride(long long timestamp_ms);
    void clearMergerCandidateTimestampOverride();

    /*
     * Public lightweight geometry structs.
     *
     * These are kept public because file-local helper functions in
     * sick_scan_api_client.cpp use them for CAND candidate construction,
     * candidate point reduction, and point-blob encoding.
     */
    struct ShipPoint
    {
        bool valid;
        double x;
        double y;
        double z;

        ShipPoint()
            : valid(false),
              x(0.0),
              y(0.0),
              z(0.0)
        {
        }

        ShipPoint(double x_value, double y_value, double z_value)
            : valid(true),
              x(x_value),
              y(y_value),
              z(z_value)
        {
        }
    };

    struct ClusterSelectedPoints
    {
        bool valid;
        ShipPoint left_point_ship;
        ShipPoint closest_point_ship;
        ShipPoint right_point_ship;

        ClusterSelectedPoints()
            : valid(false),
              left_point_ship(),
              closest_point_ship(),
              right_point_ship()
        {
        }
    };

    struct ClusterFootprint
    {
        bool valid;

        double centroid_x_ship;
        double centroid_y_ship;
        double distance_from_sensor;

        double aabb_min_x;
        double aabb_max_x;
        double aabb_min_y;
        double aabb_max_y;
        double aabb_area;

        double obb_center_x;
        double obb_center_y;
        double axis_x;
        double axis_y;
        double length;
        double width;

        std::size_t cluster_point_count;
        ClusterSelectedPoints selected_points;
        std::vector<ShipPoint> ship_points;

        ClusterFootprint()
            : valid(false),
              centroid_x_ship(0.0),
              centroid_y_ship(0.0),
              distance_from_sensor(0.0),
              aabb_min_x(0.0),
              aabb_max_x(0.0),
              aabb_min_y(0.0),
              aabb_max_y(0.0),
              aabb_area(0.0),
              obb_center_x(0.0),
              obb_center_y(0.0),
              axis_x(1.0),
              axis_y(0.0),
              length(0.0),
              width(0.0),
              cluster_point_count(0),
              selected_points(),
              ship_points()
        {
        }
    };

private:
    std::string host;
    std::string launchfile;
    SickScanApiHandle apiHandle;

    pcl::PointCloud<pcl::PointXYZ>::Ptr shared_cloud;
    std::mutex cloud_mutex;

    std::thread visu_thread;
    std::atomic<bool> visu_running;

    std::thread record_thread;
    std::atomic<bool> record_running;

    std::string record_path;
    bool nmea_record_flag;
    float record_frequency;
    bool draw_bounding_box_flag;

    bool merger_candidate_mode;
    std::string merger_sensor_ip;
    double merger_sensor_x;
    double merger_sensor_y;
    double merger_sensor_yaw_rad;

    int merger_candidate_tcp_socket;

    bool merger_candidate_timestamp_override_enabled;
    long long merger_candidate_timestamp_override_ms;

    void overWriteSharedCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud);

    void visualizePointCloud();
    void recordPointCloud();
    void recordPointCloudWithNMEA();

    void configureKnownSensorPoseFromHost();

    ShipPoint transformLocalPointToShip(
        const pcl::PointXYZ& point
    ) const;

    ClusterSelectedPoints selectSingleClusterPointsFromShipPoints(
        const std::vector<ShipPoint>& ship_points
    ) const;

    static double distance2D(
        const ShipPoint& a,
        const ShipPoint& b
    );

    static double distanceFromRearCenter(
        const ShipPoint& point
    );

    static double angleFromRearCenterDeg(
        const ShipPoint& point
    );

    static std::string buildECWALFromSelectedShipPoints(
        const std::string& source_id,
        std::size_t cluster_point_count,
        const ShipPoint& left_point_ship,
        const ShipPoint& closest_point_ship,
        const ShipPoint& right_point_ship
    );

    std::string buildECWALForCluster(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        const pcl::PointIndices& cluster_indices,
        double& centroid_x,
        double& centroid_y,
        double& centroid_z,
        double& centroid_distance
    );

    ClusterFootprint buildMergerClusterFootprint(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        const pcl::PointIndices& cluster_indices,
        double centroid_x,
        double centroid_y,
        double centroid_distance
    );

    void transmitFinalNMEADirect(const std::string& nmea_msg);

    void transmitCandidateToMerger(
        const std::string& nmea_msg,
        const ClusterFootprint& footprint
    );

    bool ensureMergerCandidateTcpConnected();
    void closeMergerCandidateTcp();

    bool sendAllToMergerCandidateTcp(
        const void* data,
        std::size_t byte_count
    );

    bool sendLengthPrefixedCandidateToMerger(
        const std::string& candidate_message
    );

    static void sickPointCloudMsgCallback(
        SickScanApiHandle apiHandle,
        const SickScanPointCloudMsg *msg
    );

    static std::vector<std::vector<float>> sickScanCartesianPointCloudMsgToXYZ(
        const SickScanPointCloudMsg *msg
    );
};

extern SickScanApiClient *globalPtrApiClient;

#endif