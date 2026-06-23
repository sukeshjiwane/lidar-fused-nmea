#include <X11/Xlib.h>
#undef Success

#include "sick_scan_api_client.h"
#include "nmea_logger.h"

#include <iostream>
#include <thread>
#include <chrono>
#include <string>
#include <vector>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <csignal>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <cctype>
#include <atomic>
#include <limits>
#include <filesystem>
#include <memory>
#include <mutex>
#include <deque>
#include <regex>
#include <cstdio>
#include <cstdint>

#include <Eigen/Dense>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/visualization/pcl_visualizer.h>

#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <sys/types.h>
#include <netinet/in.h>
#include <arpa/inet.h>

namespace fs = std::filesystem;

struct SensorConfig
{
    std::string host;
    std::string launchfile;
    std::string record_path;
    double x;
    double y;
    double yaw_deg;
};

struct ShipPointReport
{
    bool valid;
    double x;
    double y;
    double z;

    ShipPointReport()
        : valid(false),
          x(0.0),
          y(0.0),
          z(0.0)
    {
    }

    ShipPointReport(double x_value, double y_value, double z_value)
        : valid(true),
          x(x_value),
          y(y_value),
          z(z_value)
    {
    }
};

struct CandidateReport
{
    std::string sensor_ip;
    long long timestamp_ms;

    double x_ship;
    double y_ship;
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
    double obb_area;

    std::size_t cluster_point_count;

    ShipPointReport single_left_point;
    ShipPointReport single_closest_point;
    ShipPointReport single_right_point;

    std::vector<ShipPointReport> ship_points;

    long long received_ms;
    bool processed;
};

struct FinalNmeaOutput
{
    std::string nmea;
    bool print_as_common;

    FinalNmeaOutput()
        : nmea(),
          print_as_common(false)
    {
    }

    FinalNmeaOutput(const std::string& nmea_value, bool print_common_value)
        : nmea(nmea_value),
          print_as_common(print_common_value)
    {
    }
};

struct CandidateTcpClientState
{
    int fd;
    std::vector<std::uint8_t> buffer;

    explicit CandidateTcpClientState(int socket_fd)
        : fd(socket_fd),
          buffer()
    {
    }
};

struct OverlapFrameInfo
{
    int frame_index;
    long long elapsed_ms;
    std::string path;
};

struct OverlapSensorState
{
    std::string folder;
    SensorConfig cfg;

    std::vector<OverlapFrameInfo> frames;
    int current_vector_position;
    int last_nmea_frame_number;

    std::unique_ptr<SickScanApiClient> client;

    std::vector<TrackedCluster> previous_clusters;
    int next_color_idx;

    std::atomic<bool> heartbeat_running;
    std::thread heartbeat_thread;

    OverlapSensorState()
        : current_vector_position(0),
          last_nmea_frame_number(std::numeric_limits<int>::min()),
          next_color_idx(0),
          heartbeat_running(false)
    {
    }
};

struct LiveOverlapSensorState
{
    SensorConfig cfg;

    std::unique_ptr<SickScanApiClient> client;

    std::vector<TrackedCluster> previous_clusters;
    int next_color_idx;

    std::atomic<bool> heartbeat_running;
    std::thread heartbeat_thread;

    bool connected;
    bool has_last_processed_cloud_stamp;
    std::uint64_t last_processed_cloud_stamp;

    LiveOverlapSensorState()
        : next_color_idx(0),
          heartbeat_running(false),
          connected(false),
          has_last_processed_cloud_stamp(false),
          last_processed_cloud_stamp(0)
    {
    }
};

static volatile sig_atomic_t merger_running = 1;
static volatile sig_atomic_t sensor_mode_running = 1;

static const double rear_center_x = -19.8120;
static const double rear_center_y = 0.3374;
static const double overlap_point_distance_threshold_m = 1.5;
static const double subset_containment_ratio_threshold = 0.85;
static const double subset_max_area_ratio_threshold = 0.80;
static const double subset_boundary_extension_threshold_m = 1.0;

static const int merger_status_udp_port = 12349;
static const int merger_final_nmea_tcp_port = 12348;
static const int merger_candidate_tcp_port = 12350;
static const std::size_t max_candidate_tcp_frame_bytes = 16u * 1024u * 1024u;

static void signalHandler(int)
{
    merger_running = 0;
    sensor_mode_running = 0;
}

static long long nowMillis()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()
    ).count();
}

static bool readMenuChoice(int& choice)
{
    std::string line;

    if (!std::getline(std::cin, line)) {
        std::cin.clear();
        return false;
    }

    std::stringstream ss(line);
    return static_cast<bool>(ss >> choice);
}

static void waitUntilVisualizationStops(SickScanApiClient& client)
{
    while (client.isVisualizationRunning()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}

static bool startsWithIPMode(const std::string& arg)
{
    if (arg.size() < 4) return false;
    if (arg.rfind("--", 0) != 0) return false;

    std::string ip = arg.substr(2);

    int dot_count = 0;
    for (char c : ip) {
        if (c == '.') {
            dot_count++;
        } else if (!std::isdigit(static_cast<unsigned char>(c))) {
            return false;
        }
    }

    return dot_count == 3;
}

static std::string extractIPFromModeArg(const std::string& arg)
{
    if (arg.rfind("--", 0) == 0) {
        return arg.substr(2);
    }
    return "";
}

static bool isSupportedFerrySensorHost(const std::string& host)
{
    return host == "192.168.123.90" ||
           host == "192.168.123.94" ||
           host == "192.168.123.93" ||
           host == "192.168.123.97";
}

static bool looksLikePlainIPAddress(const std::string& input)
{
    int dot_count = 0;

    if (input.empty()) {
        return false;
    }

    for (char c : input) {
        if (c == '.') {
            dot_count++;
        } else if (!std::isdigit(static_cast<unsigned char>(c))) {
            return false;
        }
    }

    return dot_count == 3;
}

static std::vector<SensorConfig> getSensorConfigs()
{
    std::vector<SensorConfig> configs;

    /*
     * Test LiDAR sensors.
     */

    configs.push_back({
        "192.168.178.41",
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_97_cloud",
        0.0,
        +0.175,
        0.0
    });

    configs.push_back({
        "192.168.178.44",
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_93_cloud",
        0.0,
        -0.175,
        180.0
    });

    configs.push_back({
        "192.168.178.43",
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_6xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs6000_43_cloud",
        0.0,
        -0.050,
        0.0
    });

    /*
     * Ferry-mounted LiDAR sensors.
     *
     * Mapping:
     * - 192.168.123.90 = LFBBC = SICK MRS6000
     * - 192.168.123.94 = LFSBC = SICK MRS1000
     * - 192.168.123.93 = LRBBC = SICK MRS1000
     * - 192.168.123.97 = LRSBG = SICK MRS1000
     *
     * Coordinate convention:
     * - x = North / ferry-forward
     * - y = East / lateral
     * - yaw_deg = sensor facing direction relative to North
     */

    configs.push_back({
        "192.168.123.90",
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_6xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs6000_90_cloud",
        17.6678,
        -4.5604,
        0.0
    });

    configs.push_back({
        "192.168.123.94",
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_94_cloud",
        17.8429,
        5.7652,
        45.0
    });

    configs.push_back({
        "192.168.123.93",
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_93_cloud",
        -19.7627,
        -4.5170,
        225.0
    });

    configs.push_back({
        "192.168.123.97",
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_97_cloud",
        -19.8613,
        5.1918,
        135.0
    });

    return configs;
}

static SensorConfig resolveSensorConfig(const std::string& host)
{
    std::vector<SensorConfig> configs = getSensorConfigs();

    for (const auto& cfg : configs) {
        if (cfg.host == host) {
            return cfg;
        }
    }

    return {
        host,
        "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch",
        "/home/sukesh/Downloads/workspace/recording/",
        0.0,
        0.0,
        0.0
    };
}

static std::string inferSensorHostFromRecordingPath(const std::string& folder)
{
    std::string name = fs::path(folder).filename().string();

    if (name.find("_90_cloud") != std::string::npos) return "192.168.123.90";
    if (name.find("_94_cloud") != std::string::npos) return "192.168.123.94";
    if (name.find("_93_cloud") != std::string::npos) return "192.168.123.93";
    if (name.find("_97_cloud") != std::string::npos) return "192.168.123.97";

    if (name.find("_41_cloud") != std::string::npos) return "192.168.178.41";
    if (name.find("_44_cloud") != std::string::npos) return "192.168.178.44";
    if (name.find("_43_cloud") != std::string::npos) return "192.168.178.43";

    return "";
}

static std::string derivePlaybackSyncSessionId(const std::string& folder)
{
    fs::path p(folder);

    if (p.has_parent_path()) {
        return p.parent_path().filename().string();
    }

    return "default";
}

static void sendMergerStatusMessage(const std::string& msg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) return;

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(merger_status_udp_port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    sendto(sock, msg.c_str(), msg.length(), 0, (struct sockaddr*)&addr, sizeof(addr));
    close(sock);
}

static bool splitPipeMessage(const std::string& msg, std::vector<std::string>& parts)
{
    parts.clear();

    std::stringstream ss(msg);
    std::string item;

    while (std::getline(ss, item, '|')) {
        parts.push_back(item);
    }

    return !parts.empty();
}

static double safeArea(double length, double width)
{
    return std::max(length, 0.05) * std::max(width, 0.05);
}

static double shipPointDistance2D(const ShipPointReport& a, const ShipPointReport& b)
{
    if (!a.valid || !b.valid) {
        return std::numeric_limits<double>::max();
    }

    double dx = a.x - b.x;
    double dy = a.y - b.y;

    return std::sqrt(dx * dx + dy * dy);
}

static double distanceFromRearCenter(const ShipPointReport& p)
{
    if (!p.valid) {
        return std::numeric_limits<double>::max();
    }

    double dx = p.x - rear_center_x;
    double dy = p.y - rear_center_y;

    return std::sqrt(dx * dx + dy * dy);
}

static double angleFromRearCenterDeg(const ShipPointReport& p)
{
    if (!p.valid) {
        return 0.0;
    }

    double dx = p.x - rear_center_x;
    double dy = p.y - rear_center_y;

    return std::atan2(dy, dx) * 180.0 / M_PI;
}

static std::string cleanNmeaLine(const std::string& nmea)
{
    std::string out = nmea;

    while (!out.empty() && (out.back() == '\r' || out.back() == '\n')) {
        out.pop_back();
    }

    return out;
}

static std::string buildECWALFromSelectedShipPoints(
    const std::string& source_id,
    std::size_t cluster_point_count,
    const ShipPointReport& left_point,
    const ShipPointReport& closest_point,
    const ShipPointReport& right_point
)
{
    if (!left_point.valid || !closest_point.valid || !right_point.valid) {
        return "";
    }

    double dist1 = distanceFromRearCenter(left_point);
    double angle1 = angleFromRearCenterDeg(left_point);

    double dist2 = distanceFromRearCenter(closest_point);
    double angle2 = angleFromRearCenterDeg(closest_point);

    double dist3 = distanceFromRearCenter(right_point);
    double angle3 = angleFromRearCenterDeg(right_point);

    char payload[256];

    std::snprintf(
        payload,
        sizeof(payload),
        "ECWAL,%s,%zu,,%.2f,%.1f,%.2f,%.1f,%.2f,%.1f,0,0",
        source_id.c_str(),
        cluster_point_count,
        dist1,
        angle1,
        dist2,
        angle2,
        dist3,
        angle3
    );

    int checksum = 0;

    for (int i = 0; payload[i] != '\0'; ++i) {
        checksum ^= payload[i];
    }

    char final_nmea[512];

    std::snprintf(
        final_nmea,
        sizeof(final_nmea),
        "$%s*%02X\r\n",
        payload,
        checksum
    );

    return std::string(final_nmea);
}

static bool parseShipPointTriple(
    const std::string& sx,
    const std::string& sy,
    const std::string& sz,
    ShipPointReport& point
)
{
    try {
        point = ShipPointReport(
            std::stod(sx),
            std::stod(sy),
            std::stod(sz)
        );
    } catch (...) {
        point = ShipPointReport();
        return false;
    }

    return true;
}

static bool parseShipPointBlob(
    const std::string& blob,
    std::vector<ShipPointReport>& points
)
{
    points.clear();

    if (blob.empty() || blob == "-") {
        return true;
    }

    std::stringstream ss(blob);
    std::string item;

    while (std::getline(ss, item, ';')) {
        if (item.empty()) {
            continue;
        }

        std::stringstream ps(item);
        std::string sx;
        std::string sy;
        std::string sz;

        if (!std::getline(ps, sx, ',')) return false;
        if (!std::getline(ps, sy, ',')) return false;
        if (!std::getline(ps, sz, ',')) return false;

        ShipPointReport point;
        if (!parseShipPointTriple(sx, sy, sz, point)) {
            return false;
        }

        points.push_back(point);
    }

    return true;
}

static bool parseCandidateMessage(const std::string& msg, CandidateReport& cand)
{
    std::vector<std::string> parts;

    if (!splitPipeMessage(msg, parts)) return false;
    if (parts.size() < 29) return false;
    if (parts[0] != "CAND") return false;

    try {
        cand.sensor_ip = parts[1];
        cand.timestamp_ms = std::stoll(parts[2]);

        cand.x_ship = std::stod(parts[3]);
        cand.y_ship = std::stod(parts[4]);
        cand.distance_from_sensor = std::stod(parts[5]);

        cand.aabb_min_x = std::stod(parts[6]);
        cand.aabb_max_x = std::stod(parts[7]);
        cand.aabb_min_y = std::stod(parts[8]);
        cand.aabb_max_y = std::stod(parts[9]);
        cand.aabb_area = std::stod(parts[10]);

        cand.obb_center_x = std::stod(parts[11]);
        cand.obb_center_y = std::stod(parts[12]);
        cand.axis_x = std::stod(parts[13]);
        cand.axis_y = std::stod(parts[14]);
        cand.length = std::stod(parts[15]);
        cand.width = std::stod(parts[16]);

        cand.cluster_point_count = static_cast<std::size_t>(std::stoull(parts[17]));

        if (!parseShipPointTriple(parts[18], parts[19], parts[20], cand.single_left_point)) {
            return false;
        }

        if (!parseShipPointTriple(parts[21], parts[22], parts[23], cand.single_closest_point)) {
            return false;
        }

        if (!parseShipPointTriple(parts[24], parts[25], parts[26], cand.single_right_point)) {
            return false;
        }

        if (!parseShipPointBlob(parts[27], cand.ship_points)) {
            return false;
        }

        if (parts.size() > 28) {
            for (size_t i = 28; i < parts.size(); ++i) {
                if (!cand.ship_points.empty()) {
                    break;
                }
            }
        }

        double axis_norm = std::sqrt(cand.axis_x * cand.axis_x + cand.axis_y * cand.axis_y);
        if (axis_norm > 1e-9) {
            cand.axis_x /= axis_norm;
            cand.axis_y /= axis_norm;
        } else {
            cand.axis_x = 1.0;
            cand.axis_y = 0.0;
        }

        cand.length = std::max(0.0, cand.length);
        cand.width = std::max(0.0, cand.width);
        cand.obb_area = safeArea(cand.length, cand.width);

        cand.received_ms = nowMillis();
        cand.processed = false;
    } catch (...) {
        return false;
    }

    return true;
}

static void setNonBlocking(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);

    if (flags >= 0) {
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
}

static void sendToTcpClients(std::vector<int>& tcp_clients, const std::string& nmea)
{
    if (nmea.empty()) return;

    std::string output = nmea;

    if (output.back() != '\n') {
        output += "\r\n";
    }

    std::vector<int> alive_clients;
    alive_clients.reserve(tcp_clients.size());

    for (int fd : tcp_clients) {
        ssize_t sent = send(fd, output.c_str(), output.length(), MSG_NOSIGNAL);

        if (sent >= 0) {
            alive_clients.push_back(fd);
        } else {
            close(fd);
        }
    }

    tcp_clients.swap(alive_clients);
}


static void updateActiveSensor(
    std::map<std::string, long long>& active_sensors,
    const std::string& sensor_ip,
    int& last_sensor_count
);

static int createLoopbackTcpServer(int port, const std::string& description)
{
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        std::cerr << "Error: Failed to create " << description << " socket: "
                  << std::strerror(errno) << std::endl;
        return -1;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    addr.sin_port = htons(port);

    if (bind(server_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "Error: Failed to bind " << description << " on 127.0.0.1:"
                  << port << ": " << std::strerror(errno) << std::endl;
        close(server_fd);
        return -1;
    }

    if (listen(server_fd, 16) < 0) {
        std::cerr << "Error: Failed to listen on " << description << ": "
                  << std::strerror(errno) << std::endl;
        close(server_fd);
        return -1;
    }

    setNonBlocking(server_fd);
    return server_fd;
}

static bool receiveFromCandidateTcpClient(CandidateTcpClientState& client)
{
    bool keep_client = true;
    std::uint8_t temp_buffer[8192];

    while (true) {
        ssize_t received = recv(
            client.fd,
            temp_buffer,
            sizeof(temp_buffer),
            0
        );

        if (received > 0) {
            client.buffer.insert(
                client.buffer.end(),
                temp_buffer,
                temp_buffer + received
            );

            if (client.buffer.size() > max_candidate_tcp_frame_bytes + sizeof(std::uint32_t)) {
                std::cerr << "Warning: Candidate TCP receive buffer exceeded limit. Closing client." << std::endl;
                keep_client = false;
                break;
            }

            continue;
        }

        if (received == 0) {
            keep_client = false;
            break;
        }

        if (errno == EINTR) {
            continue;
        }

        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        }

        std::cerr << "Warning: Candidate TCP receive failed: "
                  << std::strerror(errno) << std::endl;
        keep_client = false;
        break;
    }

    return keep_client;
}

static bool extractOneCandidateTcpFrame(
    CandidateTcpClientState& client,
    std::string& frame_body,
    bool& protocol_error
)
{
    frame_body.clear();
    protocol_error = false;

    if (client.buffer.size() < sizeof(std::uint32_t)) {
        return false;
    }

    std::uint32_t network_length = 0;
    std::memcpy(&network_length, client.buffer.data(), sizeof(network_length));
    std::uint32_t body_length = ntohl(network_length);

    if (body_length == 0 || body_length > max_candidate_tcp_frame_bytes) {
        std::cerr << "Warning: Invalid candidate TCP frame length: "
                  << body_length << ". Closing client." << std::endl;
        protocol_error = true;
        return false;
    }

    std::size_t full_frame_size = sizeof(std::uint32_t) + static_cast<std::size_t>(body_length);

    if (client.buffer.size() < full_frame_size) {
        return false;
    }

    const char* body_begin = reinterpret_cast<const char*>(client.buffer.data() + sizeof(std::uint32_t));
    frame_body.assign(body_begin, body_begin + body_length);

    client.buffer.erase(client.buffer.begin(), client.buffer.begin() + static_cast<std::ptrdiff_t>(full_frame_size));
    return true;
}

static void handleCandidateTcpFrame(
    const std::string& frame_body,
    std::map<std::string, long long>& active_sensors,
    int& last_sensor_count,
    std::vector<CandidateReport>& candidates
)
{
    CandidateReport cand;

    if (!parseCandidateMessage(frame_body, cand)) {
        std::cerr << "Warning: Received malformed CAND frame on TCP candidate stream." << std::endl;
        return;
    }

    updateActiveSensor(active_sensors, cand.sensor_ip, last_sensor_count);
    candidates.push_back(cand);
}

static bool processCandidateTcpClient(
    CandidateTcpClientState& client,
    std::map<std::string, long long>& active_sensors,
    int& last_sensor_count,
    std::vector<CandidateReport>& candidates
)
{
    if (!receiveFromCandidateTcpClient(client)) {
        return false;
    }

    while (true) {
        std::string frame_body;
        bool protocol_error = false;

        if (!extractOneCandidateTcpFrame(client, frame_body, protocol_error)) {
            return !protocol_error;
        }

        handleCandidateTcpFrame(
            frame_body,
            active_sensors,
            last_sensor_count,
            candidates
        );
    }
}

static void printSensorCountIfChanged(
    const std::map<std::string, long long>& active_sensors,
    int& last_sensor_count
)
{
    int current_count = static_cast<int>(active_sensors.size());

    if (current_count != last_sensor_count) {
        std::cout << "Connected LiDAR sensors: " << current_count << std::endl;
        last_sensor_count = current_count;
    }
}

static void updateActiveSensor(
    std::map<std::string, long long>& active_sensors,
    const std::string& sensor_ip,
    int& last_sensor_count
)
{
    active_sensors[sensor_ip] = nowMillis();
    printSensorCountIfChanged(active_sensors, last_sensor_count);
}

static void removeSensor(
    std::map<std::string, long long>& active_sensors,
    const std::string& sensor_ip,
    int& last_sensor_count
)
{
    auto it = active_sensors.find(sensor_ip);

    if (it != active_sensors.end()) {
        active_sensors.erase(it);
        printSensorCountIfChanged(active_sensors, last_sensor_count);
    }
}

static void removeTimedOutSensors(
    std::map<std::string, long long>& active_sensors,
    int& last_sensor_count
)
{
    const long long timeout_ms = 3500;
    long long now = nowMillis();

    bool changed = false;

    for (auto it = active_sensors.begin(); it != active_sensors.end();) {
        if (now - it->second > timeout_ms) {
            it = active_sensors.erase(it);
            changed = true;
        } else {
            ++it;
        }
    }

    if (changed) {
        printSensorCountIfChanged(active_sensors, last_sensor_count);
    }
}

static double intervalGap(double min_a, double max_a, double min_b, double max_b)
{
    if (max_a < min_b) return min_b - max_a;
    if (max_b < min_a) return min_a - max_b;
    return 0.0;
}

static void projectCandidateOnAxis(
    const CandidateReport& cand,
    double axis_x,
    double axis_y,
    double& min_v,
    double& max_v
)
{
    double perp_x = -cand.axis_y;
    double perp_y = cand.axis_x;

    double center = cand.obb_center_x * axis_x + cand.obb_center_y * axis_y;

    double radius =
        0.5 * cand.length * std::abs(cand.axis_x * axis_x + cand.axis_y * axis_y) +
        0.5 * cand.width  * std::abs(perp_x * axis_x + perp_y * axis_y);

    min_v = center - radius;
    max_v = center + radius;
}

static double aabbArea(const CandidateReport& cand)
{
    return safeArea(
        std::max(0.0, cand.aabb_max_x - cand.aabb_min_x),
        std::max(0.0, cand.aabb_max_y - cand.aabb_min_y)
    );
}

static double candidateAreaForCompleteness(const CandidateReport& cand)
{
    return std::max(aabbArea(cand), cand.obb_area);
}

static double aabbOverlapRatioOverSmaller(const CandidateReport& a, const CandidateReport& b)
{
    double overlap_min_x = std::max(a.aabb_min_x, b.aabb_min_x);
    double overlap_max_x = std::min(a.aabb_max_x, b.aabb_max_x);
    double overlap_min_y = std::max(a.aabb_min_y, b.aabb_min_y);
    double overlap_max_y = std::min(a.aabb_max_y, b.aabb_max_y);

    double overlap_w = std::max(0.0, overlap_max_x - overlap_min_x);
    double overlap_h = std::max(0.0, overlap_max_y - overlap_min_y);
    double overlap_area = overlap_w * overlap_h;

    double area_a = aabbArea(a);
    double area_b = aabbArea(b);

    double smaller_area = std::min(area_a, area_b);
    if (smaller_area <= 1e-9) return 0.0;

    return overlap_area / smaller_area;
}

static bool isElongated(const CandidateReport& cand)
{
    double minor = std::max(cand.width, 0.10);
    double major = std::max(cand.length, cand.width);

    return major >= 4.0 && (major / minor) >= 4.0;
}

static bool elongatedContinuityMatch(const CandidateReport& a, const CandidateReport& b)
{
    if (!isElongated(a) || !isElongated(b)) {
        return false;
    }

    const double orientation_threshold_deg = 15.0;
    const double orientation_threshold_cos = std::cos(orientation_threshold_deg * M_PI / 180.0);
    const double lateral_gap_threshold_m = 1.5;
    const double longitudinal_gap_threshold_m = 2.0;

    double dot = std::abs(a.axis_x * b.axis_x + a.axis_y * b.axis_y);
    if (dot < orientation_threshold_cos) {
        return false;
    }

    double ref_x = a.axis_x;
    double ref_y = a.axis_y;
    double normal_x = -ref_y;
    double normal_y = ref_x;

    double a_min_s, a_max_s, b_min_s, b_max_s;
    double a_min_t, a_max_t, b_min_t, b_max_t;

    projectCandidateOnAxis(a, ref_x, ref_y, a_min_s, a_max_s);
    projectCandidateOnAxis(b, ref_x, ref_y, b_min_s, b_max_s);

    projectCandidateOnAxis(a, normal_x, normal_y, a_min_t, a_max_t);
    projectCandidateOnAxis(b, normal_x, normal_y, b_min_t, b_max_t);

    double longitudinal_gap = intervalGap(a_min_s, a_max_s, b_min_s, b_max_s);
    double lateral_gap = intervalGap(a_min_t, a_max_t, b_min_t, b_max_t);

    return lateral_gap <= lateral_gap_threshold_m &&
           longitudinal_gap <= longitudinal_gap_threshold_m;
}

static bool samePhysicalObject(const CandidateReport& a, const CandidateReport& b)
{
    const double centroid_threshold_m = 1.5;
    const double containment_overlap_ratio_threshold = 0.60;

    double dx = a.x_ship - b.x_ship;
    double dy = a.y_ship - b.y_ship;
    double centroid_distance = std::sqrt(dx * dx + dy * dy);

    if (centroid_distance <= centroid_threshold_m) {
        return true;
    }

    double overlap_ratio = aabbOverlapRatioOverSmaller(a, b);
    if (overlap_ratio >= containment_overlap_ratio_threshold) {
        return true;
    }

    if (elongatedContinuityMatch(a, b)) {
        return true;
    }

    return false;
}

static double aabbSeparationDistance2D(
    const CandidateReport& a,
    const CandidateReport& b
)
{
    double gap_x = 0.0;
    double gap_y = 0.0;

    if (a.aabb_max_x < b.aabb_min_x) {
        gap_x = b.aabb_min_x - a.aabb_max_x;
    } else if (b.aabb_max_x < a.aabb_min_x) {
        gap_x = a.aabb_min_x - b.aabb_max_x;
    }

    if (a.aabb_max_y < b.aabb_min_y) {
        gap_y = b.aabb_min_y - a.aabb_max_y;
    } else if (b.aabb_max_y < a.aabb_min_y) {
        gap_y = a.aabb_min_y - b.aabb_max_y;
    }

    return std::sqrt(gap_x * gap_x + gap_y * gap_y);
}

static void appendValidRepresentativePoint(
    std::vector<ShipPointReport>& points,
    const ShipPointReport& point
)
{
    if (point.valid) {
        points.push_back(point);
    }
}

static double representativePointDistance2D(
    const CandidateReport& a,
    const CandidateReport& b
)
{
    std::vector<ShipPointReport> points_a;
    std::vector<ShipPointReport> points_b;

    points_a.reserve(3);
    points_b.reserve(3);

    appendValidRepresentativePoint(points_a, a.single_left_point);
    appendValidRepresentativePoint(points_a, a.single_closest_point);
    appendValidRepresentativePoint(points_a, a.single_right_point);

    appendValidRepresentativePoint(points_b, b.single_left_point);
    appendValidRepresentativePoint(points_b, b.single_closest_point);
    appendValidRepresentativePoint(points_b, b.single_right_point);

    if (points_a.empty() || points_b.empty()) {
        return std::numeric_limits<double>::max();
    }

    double best_distance = std::numeric_limits<double>::max();

    for (const auto& pa : points_a) {
        for (const auto& pb : points_b) {
            double d = shipPointDistance2D(pa, pb);

            if (d < best_distance) {
                best_distance = d;
            }
        }
    }

    return best_distance;
}

static bool sameObjectAssociationForGrouping(
    const CandidateReport& a,
    const CandidateReport& b
)
{

    if (a.sensor_ip == b.sensor_ip) {
        return false;
    }

    if (samePhysicalObject(a, b)) {
        return true;
    }

    const double loose_centroid_threshold_m = 3.0;
    const double loose_aabb_gap_threshold_m = 2.0;
    const double representative_point_threshold_m = 2.0;

    const double elongated_centroid_threshold_m = 5.0;
    const double elongated_aabb_gap_threshold_m = 3.0;
    const double elongated_orientation_threshold_deg = 25.0;
    const double elongated_orientation_threshold_cos =
        std::cos(elongated_orientation_threshold_deg * M_PI / 180.0);

    double dx = a.x_ship - b.x_ship;
    double dy = a.y_ship - b.y_ship;
    double centroid_distance = std::sqrt(dx * dx + dy * dy);

    double aabb_gap = aabbSeparationDistance2D(a, b);

    if (centroid_distance <= loose_centroid_threshold_m &&
        aabb_gap <= loose_aabb_gap_threshold_m) {
        return true;
    }

    double representative_distance = representativePointDistance2D(a, b);

    if (representative_distance <= representative_point_threshold_m &&
        centroid_distance <= elongated_centroid_threshold_m) {
        return true;
    }

    if (isElongated(a) && isElongated(b)) {
        double dot = std::abs(a.axis_x * b.axis_x + a.axis_y * b.axis_y);

        if (dot >= elongated_orientation_threshold_cos &&
            centroid_distance <= elongated_centroid_threshold_m &&
            aabb_gap <= elongated_aabb_gap_threshold_m) {
            return true;
        }
    }

    return false;
}

static bool groupContainsSensor(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& group_indices,
    const std::string& sensor_ip
)
{
    for (size_t idx : group_indices) {
        if (candidates[idx].sensor_ip == sensor_ip) {
            return true;
        }
    }

    return false;
}

static bool indexInGroup(const std::vector<size_t>& group_indices, size_t candidate_idx)
{
    return std::find(group_indices.begin(), group_indices.end(), candidate_idx) != group_indices.end();
}

static bool findClosestOverlapPointBetweenCandidates(
    const CandidateReport& a,
    const CandidateReport& b,
    ShipPointReport& best_point
)
{
    best_point = ShipPointReport();

    if (a.ship_points.empty() || b.ship_points.empty()) {
        return false;
    }

    double best_origin_distance = std::numeric_limits<double>::max();
    double best_pair_distance = std::numeric_limits<double>::max();

    for (const auto& pa : a.ship_points) {
        if (!pa.valid) continue;

        for (const auto& pb : b.ship_points) {
            if (!pb.valid) continue;

            double pair_distance = shipPointDistance2D(pa, pb);

            if (pair_distance > overlap_point_distance_threshold_m) {
                continue;
            }

            double da = distanceFromRearCenter(pa);
            double db = distanceFromRearCenter(pb);

            ShipPointReport candidate_point = (da <= db) ? pa : pb;
            double candidate_origin_distance = std::min(da, db);

            bool better = false;

            if (candidate_origin_distance < best_origin_distance - 1e-6) {
                better = true;
            } else if (std::abs(candidate_origin_distance - best_origin_distance) <= 1e-6 &&
                       pair_distance < best_pair_distance) {
                better = true;
            }

            if (better) {
                best_origin_distance = candidate_origin_distance;
                best_pair_distance = pair_distance;
                best_point = candidate_point;
            }
        }
    }

    return best_point.valid;
}

static bool hasOverlapZone(const CandidateReport& a, const CandidateReport& b)
{
    ShipPointReport unused;
    return findClosestOverlapPointBetweenCandidates(a, b, unused);
}

static bool findClosestOverlapPointForComponent(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& component_indices,
    ShipPointReport& best_point
)
{
    best_point = ShipPointReport();

    if (component_indices.size() < 2) {
        return false;
    }

    double best_origin_distance = std::numeric_limits<double>::max();

    for (size_t i = 0; i < component_indices.size(); ++i) {
        for (size_t j = i + 1; j < component_indices.size(); ++j) {
            ShipPointReport pair_best;

            if (!findClosestOverlapPointBetweenCandidates(
                    candidates[component_indices[i]],
                    candidates[component_indices[j]],
                    pair_best)) {
                continue;
            }

            double d = distanceFromRearCenter(pair_best);

            if (d < best_origin_distance) {
                best_origin_distance = d;
                best_point = pair_best;
            }
        }
    }

    return best_point.valid;
}

static bool isSubsetOfCandidate(
    const CandidateReport& smaller,
    const CandidateReport& larger
)
{
    double smaller_area = candidateAreaForCompleteness(smaller);
    double larger_area = candidateAreaForCompleteness(larger);

    if (larger_area <= 1e-9 || smaller_area <= 1e-9) {
        return false;
    }

    double area_ratio = smaller_area / larger_area;

    if (area_ratio > subset_max_area_ratio_threshold) {
        return false;
    }

    double overlap_min_x = std::max(smaller.aabb_min_x, larger.aabb_min_x);
    double overlap_max_x = std::min(smaller.aabb_max_x, larger.aabb_max_x);
    double overlap_min_y = std::max(smaller.aabb_min_y, larger.aabb_min_y);
    double overlap_max_y = std::min(smaller.aabb_max_y, larger.aabb_max_y);

    double overlap_w = std::max(0.0, overlap_max_x - overlap_min_x);
    double overlap_h = std::max(0.0, overlap_max_y - overlap_min_y);
    double overlap_area = overlap_w * overlap_h;

    double containment_ratio = overlap_area / std::max(smaller_area, 1e-9);

    if (containment_ratio < subset_containment_ratio_threshold) {
        return false;
    }

    double extension_left = std::max(0.0, larger.aabb_min_x - smaller.aabb_min_x);
    double extension_right = std::max(0.0, smaller.aabb_max_x - larger.aabb_max_x);
    double extension_bottom = std::max(0.0, larger.aabb_min_y - smaller.aabb_min_y);
    double extension_top = std::max(0.0, smaller.aabb_max_y - larger.aabb_max_y);

    double max_extension = std::max(
        std::max(extension_left, extension_right),
        std::max(extension_bottom, extension_top)
    );

    return max_extension <= subset_boundary_extension_threshold_m;
}

static size_t chooseLargestCandidateInComponent(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& component_indices
)
{
    size_t best_idx = component_indices[0];

    for (size_t idx : component_indices) {
        double current_area = candidateAreaForCompleteness(candidates[idx]);
        double best_area = candidateAreaForCompleteness(candidates[best_idx]);

        if (current_area > best_area) {
            best_idx = idx;
        } else if (std::abs(current_area - best_area) <= 1e-6 &&
                   candidates[idx].distance_from_sensor < candidates[best_idx].distance_from_sensor) {
            best_idx = idx;
        }
    }

    return best_idx;
}

static bool componentIsFullViewSubsetCase(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& component_indices,
    size_t& full_view_idx
)
{
    if (component_indices.size() < 2) {
        return false;
    }

    full_view_idx = chooseLargestCandidateInComponent(candidates, component_indices);

    for (size_t idx : component_indices) {
        if (idx == full_view_idx) {
            continue;
        }

        if (!isSubsetOfCandidate(candidates[idx], candidates[full_view_idx])) {
            return false;
        }
    }

    return true;
}

static std::vector<ShipPointReport> collectComponentPoints(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& component_indices
)
{
    std::vector<ShipPointReport> points;

    for (size_t idx : component_indices) {
        const auto& cand_points = candidates[idx].ship_points;
        points.insert(points.end(), cand_points.begin(), cand_points.end());
    }

    return points;
}


static Eigen::Vector2d enforceDeterministicAxisSign(Eigen::Vector2d axis)
{
    if (axis.norm() <= 1e-9) {
        return Eigen::Vector2d(1.0, 0.0);
    }

    axis.normalize();

    if (std::abs(axis.x()) >= std::abs(axis.y())) {
        if (axis.x() < 0.0) {
            axis = -axis;
        }
    } else {
        if (axis.y() < 0.0) {
            axis = -axis;
        }
    }

    return axis;
}

static Eigen::Vector2d computeDominantAxisFromPoints(
    const std::vector<ShipPointReport>& points
)
{
    Eigen::Vector2d axis(1.0, 0.0);

    std::vector<Eigen::Vector2d> valid_points;
    valid_points.reserve(points.size());

    for (const auto& p : points) {
        if (p.valid) {
            valid_points.emplace_back(p.x, p.y);
        }
    }

    if (valid_points.size() < 2) {
        return axis;
    }

    Eigen::Vector2d mean(0.0, 0.0);

    for (const auto& p : valid_points) {
        mean += p;
    }

    mean /= static_cast<double>(valid_points.size());

    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();

    for (const auto& p : valid_points) {
        Eigen::Vector2d d = p - mean;
        cov += d * d.transpose();
    }

    cov /= static_cast<double>(valid_points.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);

    if (solver.info() == Eigen::Success) {
        axis = solver.eigenvectors().col(1);

        if (axis.norm() > 1e-9) {
            axis.normalize();
        } else {
            axis = Eigen::Vector2d(1.0, 0.0);
        }
    }

    return enforceDeterministicAxisSign(axis);
}

static double averageZOfPoints(const std::vector<ShipPointReport>& points)
{
    double sum = 0.0;
    int count = 0;

    for (const auto& p : points) {
        if (p.valid) {
            sum += p.z;
            count++;
        }
    }

    if (count <= 0) {
        return 0.0;
    }

    return sum / static_cast<double>(count);
}

static bool selectFusedObjectEndpoints(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& component_indices,
    ShipPointReport& endpoint_a,
    ShipPointReport& endpoint_b
)
{
    endpoint_a = ShipPointReport();
    endpoint_b = ShipPointReport();

    std::vector<ShipPointReport> points = collectComponentPoints(candidates, component_indices);

    if (points.empty()) {
        return false;
    }

    Eigen::Vector2d axis = computeDominantAxisFromPoints(points);
    double avg_z = averageZOfPoints(points);

    const double projection_tie_tolerance_m = 0.05;

    double min_projection = std::numeric_limits<double>::max();
    double max_projection = -std::numeric_limits<double>::max();

    for (const auto& p : points) {
        if (!p.valid) {
            continue;
        }

        double projection = p.x * axis.x() + p.y * axis.y();

        if (!endpoint_a.valid ||
            projection < min_projection - projection_tie_tolerance_m ||
            (std::abs(projection - min_projection) <= projection_tie_tolerance_m &&
             std::abs(p.z - avg_z) < std::abs(endpoint_a.z - avg_z))) {
            min_projection = projection;
            endpoint_a = p;
        }

        if (!endpoint_b.valid ||
            projection > max_projection + projection_tie_tolerance_m ||
            (std::abs(projection - max_projection) <= projection_tie_tolerance_m &&
             std::abs(p.z - avg_z) < std::abs(endpoint_b.z - avg_z))) {
            max_projection = projection;
            endpoint_b = p;
        }
    }

    return endpoint_a.valid && endpoint_b.valid;
}

static std::string buildSingleCandidateNmea(const CandidateReport& cand)
{
    if (cand.single_left_point.valid &&
        cand.single_closest_point.valid &&
        cand.single_right_point.valid) {
        return buildECWALFromSelectedShipPoints(
            "0",
            cand.cluster_point_count,
            cand.single_left_point,
            cand.single_closest_point,
            cand.single_right_point
        );
    }

    if (cand.ship_points.empty()) {
        return "";
    }

    std::vector<size_t> component;
    component.push_back(0);

    std::vector<CandidateReport> fallback_candidates;
    fallback_candidates.push_back(cand);

    ShipPointReport left_point;
    ShipPointReport right_point;

    if (!selectFusedObjectEndpoints(fallback_candidates, component, left_point, right_point)) {
        return "";
    }

    ShipPointReport closest_point;
    double best_distance = std::numeric_limits<double>::max();

    for (const auto& p : cand.ship_points) {
        double d = distanceFromRearCenter(p);
        if (d < best_distance) {
            best_distance = d;
            closest_point = p;
        }
    }

    return buildECWALFromSelectedShipPoints(
        "0",
        cand.cluster_point_count,
        left_point,
        closest_point,
        right_point
    );
}

static std::string buildFusedComponentNmea(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& component_indices
)
{
    if (component_indices.size() < 2) {
        return "";
    }

    ShipPointReport overlap_validation_point;
    if (!findClosestOverlapPointForComponent(candidates, component_indices, overlap_validation_point)) {
        return "";
    }

    ShipPointReport endpoint_a;
    ShipPointReport endpoint_b;

    if (!selectFusedObjectEndpoints(candidates, component_indices, endpoint_a, endpoint_b)) {
        return "";
    }

    std::vector<ShipPointReport> fused_points =
        collectComponentPoints(candidates, component_indices);

    if (fused_points.empty()) {
        return "";
    }

    double axis_x = endpoint_b.x - endpoint_a.x;
    double axis_y = endpoint_b.y - endpoint_a.y;
    double axis_len_sq = axis_x * axis_x + axis_y * axis_y;

    if (axis_len_sq <= 1e-9) {
        return "";
    }

    ShipPointReport closest_physical_point;
    double best_distance = std::numeric_limits<double>::max();

    for (const auto& p : fused_points) {
        if (!p.valid) {
            continue;
        }

        double rel_x = p.x - endpoint_a.x;
        double rel_y = p.y - endpoint_a.y;

        double t = (rel_x * axis_x + rel_y * axis_y) / axis_len_sq;

        if (t <= 0.0 || t >= 1.0) {
            continue;
        }

        double d = distanceFromRearCenter(p);

        if (d < best_distance) {
            best_distance = d;
            closest_physical_point = p;
        }
    }

    if (!closest_physical_point.valid) {
        return "";
    }

    std::size_t total_point_count = 0;

    for (size_t idx : component_indices) {
        total_point_count += candidates[idx].cluster_point_count;
    }

    return buildECWALFromSelectedShipPoints(
        "42",
        total_point_count,
        endpoint_a,
        closest_physical_point,
        endpoint_b
    );
}

static std::vector<std::vector<size_t>> buildOverlapComponents(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& group_indices
)
{
    std::vector<std::vector<size_t>> components;

    if (group_indices.empty()) {
        return components;
    }

    std::map<size_t, size_t> parent;

    for (size_t idx : group_indices) {
        parent[idx] = idx;
    }

    std::function<size_t(size_t)> find_root = [&](size_t x) -> size_t {
        if (parent[x] == x) {
            return x;
        }
        parent[x] = find_root(parent[x]);
        return parent[x];
    };

    auto unite = [&](size_t a, size_t b) {
        size_t ra = find_root(a);
        size_t rb = find_root(b);

        if (ra != rb) {
            parent[rb] = ra;
        }
    };

    for (size_t i = 0; i < group_indices.size(); ++i) {
        for (size_t j = i + 1; j < group_indices.size(); ++j) {
            size_t a = group_indices[i];
            size_t b = group_indices[j];

            if (hasOverlapZone(candidates[a], candidates[b])) {
                unite(a, b);
            }
        }
    }

    std::map<size_t, std::vector<size_t>> grouped;

    for (size_t idx : group_indices) {
        grouped[find_root(idx)].push_back(idx);
    }

    for (auto& item : grouped) {
        components.push_back(item.second);
    }

    return components;
}

static std::vector<FinalNmeaOutput> buildOutputsForComponent(
    const std::vector<CandidateReport>& candidates,
    const std::vector<size_t>& component_indices
)
{
    std::vector<FinalNmeaOutput> outputs;

    if (component_indices.empty()) {
        return outputs;
    }

    if (component_indices.size() == 1) {
        std::string nmea = buildSingleCandidateNmea(candidates[component_indices[0]]);
        if (!nmea.empty()) {
            outputs.push_back(FinalNmeaOutput(nmea, false));
        }
        return outputs;
    }

    std::string fused_nmea = buildFusedComponentNmea(candidates, component_indices);

    if (!fused_nmea.empty()) {
        outputs.push_back(FinalNmeaOutput(fused_nmea, true));
        return outputs;
    }

    size_t full_view_idx = component_indices[0];

    if (componentIsFullViewSubsetCase(candidates, component_indices, full_view_idx)) {
        std::string nmea = buildSingleCandidateNmea(candidates[full_view_idx]);
        if (!nmea.empty()) {
            outputs.push_back(FinalNmeaOutput(nmea, false));
        }
        return outputs;
    }

    for (size_t idx : component_indices) {
        std::string nmea = buildSingleCandidateNmea(candidates[idx]);
        if (!nmea.empty()) {
            outputs.push_back(FinalNmeaOutput(nmea, false));
        }
    }

    return outputs;
}

static void processCandidateBuffer(
    std::vector<CandidateReport>& candidates,
    std::vector<int>& tcp_clients
)
{

    const long long max_candidate_lifetime_ms = 1500;
    const long long time_window_ms = 1000;

    const long long single_sensor_output_delay_ms = 500;

    const long long emitted_key_lifetime_ms =
        max_candidate_lifetime_ms + time_window_ms + 1000;

    static std::map<std::string, long long> recently_emitted_output_keys;

    long long now = nowMillis();

    for (auto it = recently_emitted_output_keys.begin();
         it != recently_emitted_output_keys.end(); ) {
        if (now - it->second > emitted_key_lifetime_ms) {
            it = recently_emitted_output_keys.erase(it);
        } else {
            ++it;
        }
    }

    std::vector<CandidateReport> alive_candidates;
    alive_candidates.reserve(candidates.size());

    for (const auto& cand : candidates) {
        if (now - cand.received_ms < max_candidate_lifetime_ms) {
            alive_candidates.push_back(cand);
        }
    }

    candidates.swap(alive_candidates);

    if (candidates.empty()) {
        return;
    }

    auto countUniqueSensorsInComponent =
        [&](const std::vector<size_t>& component_indices) -> int {
            std::vector<std::string> sensors;

            for (size_t idx : component_indices) {
                if (idx >= candidates.size()) {
                    continue;
                }

                const std::string& sensor_ip = candidates[idx].sensor_ip;

                if (std::find(sensors.begin(), sensors.end(), sensor_ip) == sensors.end()) {
                    sensors.push_back(sensor_ip);
                }
            }

            return static_cast<int>(sensors.size());
        };

    auto youngestCandidateAgeInComponent =
        [&](const std::vector<size_t>& component_indices) -> long long {
            long long youngest_age = std::numeric_limits<long long>::max();

            for (size_t idx : component_indices) {
                if (idx >= candidates.size()) {
                    continue;
                }

                long long age = now - candidates[idx].received_ms;
                if (age < youngest_age) {
                    youngest_age = age;
                }
            }

            if (youngest_age == std::numeric_limits<long long>::max()) {
                return 0;
            }

            return youngest_age;
        };

    auto buildComponentKey =
        [&](const std::vector<size_t>& component_indices) -> std::string {
            std::vector<std::string> parts;
            parts.reserve(component_indices.size());

            for (size_t idx : component_indices) {
                if (idx >= candidates.size()) {
                    continue;
                }

                const CandidateReport& cand = candidates[idx];

                std::ostringstream part;
                part << std::fixed << std::setprecision(3);

                part << cand.sensor_ip
                     << "@ts=" << cand.timestamp_ms
                     << "@rx=" << cand.received_ms
                     << "@cx=" << cand.x_ship
                     << "@cy=" << cand.y_ship
                     << "@aminx=" << cand.aabb_min_x
                     << "@amaxx=" << cand.aabb_max_x
                     << "@aminy=" << cand.aabb_min_y
                     << "@amaxy=" << cand.aabb_max_y
                     << "@cnt=" << cand.cluster_point_count;

                parts.push_back(part.str());
            }

            std::sort(parts.begin(), parts.end());

            std::ostringstream key;
            for (const auto& part : parts) {
                key << "[" << part << "]";
            }

            return key.str();
        };

    for (size_t i = 0; i < candidates.size(); ++i) {
        std::vector<size_t> group_indices;
        group_indices.push_back(i);

        bool expanded = true;
        while (expanded) {
            expanded = false;

            for (size_t j = 0; j < candidates.size(); ++j) {
                if (indexInGroup(group_indices, j)) {
                    continue;
                }

                if (groupContainsSensor(candidates, group_indices, candidates[j].sensor_ip)) {
                    continue;
                }

                bool matches_group = false;

                for (size_t group_idx : group_indices) {
                    if (group_idx >= candidates.size()) {
                        continue;
                    }

                    long long dt = std::llabs(
                        candidates[group_idx].timestamp_ms - candidates[j].timestamp_ms
                    );

                    if (dt > time_window_ms) {
                        continue;
                    }

                    if (sameObjectAssociationForGrouping(candidates[group_idx], candidates[j])) {
                        matches_group = true;
                        break;
                    }
                }

                if (matches_group) {
                    group_indices.push_back(j);
                    expanded = true;
                }
            }
        }

        std::vector<std::vector<size_t>> overlap_components =
            buildOverlapComponents(candidates, group_indices);

        for (const auto& component : overlap_components) {
            if (component.empty()) {
                continue;
            }

            int sensor_count = countUniqueSensorsInComponent(component);

            if (sensor_count <= 1 &&
                youngestCandidateAgeInComponent(component) < single_sensor_output_delay_ms) {
                continue;
            }

            std::vector<FinalNmeaOutput> outputs =
                buildOutputsForComponent(candidates, component);

            if (outputs.empty()) {
                continue;
            }

            std::string component_key = buildComponentKey(component);

            for (const auto& output : outputs) {
                if (output.nmea.empty()) {
                    continue;
                }

                std::string output_key = component_key + "|nmea=" + output.nmea;

                if (recently_emitted_output_keys.find(output_key) !=
                    recently_emitted_output_keys.end()) {
                    continue;
                }

                sendToTcpClients(tcp_clients, output.nmea);

                if (output.print_as_common) {
                    std::cout << cleanNmeaLine(output.nmea) << std::endl;
                }

                recently_emitted_output_keys[output_key] = now;
            }
        }
    }

    std::vector<CandidateReport> remaining;
    remaining.reserve(candidates.size());

    for (const auto& cand : candidates) {
        if (now - cand.received_ms < max_candidate_lifetime_ms) {
            remaining.push_back(cand);
        }
    }

    candidates.swap(remaining);
}

static int runMergerMode()
{
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    int udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (udp_sock < 0) {
        std::cerr << "Error: Failed to create merger UDP status socket: "
                  << std::strerror(errno) << std::endl;
        return 1;
    }

    struct sockaddr_in udp_addr;
    std::memset(&udp_addr, 0, sizeof(udp_addr));
    udp_addr.sin_family = AF_INET;
    udp_addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    udp_addr.sin_port = htons(merger_status_udp_port);

    if (bind(udp_sock, reinterpret_cast<struct sockaddr*>(&udp_addr), sizeof(udp_addr)) < 0) {
        std::cerr << "Error: Failed to bind merger UDP status socket on 127.0.0.1:"
                  << merger_status_udp_port << ": " << std::strerror(errno) << std::endl;
        close(udp_sock);
        return 1;
    }

    int tcp_server = createLoopbackTcpServer(
        merger_final_nmea_tcp_port,
        "merger final NMEA TCP output socket"
    );

    if (tcp_server < 0) {
        close(udp_sock);
        return 1;
    }

    int candidate_tcp_server = createLoopbackTcpServer(
        merger_candidate_tcp_port,
        "merger candidate TCP input socket"
    );

    if (candidate_tcp_server < 0) {
        close(udp_sock);
        close(tcp_server);
        return 1;
    }

    setNonBlocking(udp_sock);

    std::map<std::string, long long> active_sensors;
    std::vector<CandidateReport> candidates;
    std::vector<int> tcp_clients;
    std::vector<CandidateTcpClientState> candidate_tcp_clients;
    int last_sensor_count = 0;

    std::cout << "Merger status UDP input listening on 127.0.0.1:"
              << merger_status_udp_port << std::endl;
    std::cout << "Merger candidate TCP input listening on 127.0.0.1:"
              << merger_candidate_tcp_port << std::endl;
    std::cout << "Merger final NMEA TCP output listening on 127.0.0.1:"
              << merger_final_nmea_tcp_port << std::endl;

    while (merger_running) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(udp_sock, &readfds);
        FD_SET(tcp_server, &readfds);
        FD_SET(candidate_tcp_server, &readfds);

        int max_fd = std::max(udp_sock, std::max(tcp_server, candidate_tcp_server));

        for (const auto& client : candidate_tcp_clients) {
            if (client.fd >= 0) {
                FD_SET(client.fd, &readfds);
                if (client.fd > max_fd) {
                    max_fd = client.fd;
                }
            }
        }

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 100000;

        int ret = select(max_fd + 1, &readfds, nullptr, nullptr, &tv);

        if (ret > 0) {
            if (FD_ISSET(tcp_server, &readfds)) {
                while (true) {
                    int client_fd = accept(tcp_server, nullptr, nullptr);

                    if (client_fd < 0) {
                        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                            std::cerr << "Warning: Failed to accept final NMEA TCP client: "
                                      << std::strerror(errno) << std::endl;
                        }
                        break;
                    }

                    setNonBlocking(client_fd);
                    tcp_clients.push_back(client_fd);
                }
            }

            if (FD_ISSET(candidate_tcp_server, &readfds)) {
                while (true) {
                    int client_fd = accept(candidate_tcp_server, nullptr, nullptr);

                    if (client_fd < 0) {
                        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                            std::cerr << "Warning: Failed to accept candidate TCP client: "
                                      << std::strerror(errno) << std::endl;
                        }
                        break;
                    }

                    setNonBlocking(client_fd);
                    candidate_tcp_clients.emplace_back(client_fd);
                }
            }

            if (FD_ISSET(udp_sock, &readfds)) {
                while (true) {
                    char buffer[4096];
                    ssize_t len = recvfrom(udp_sock, buffer, sizeof(buffer) - 1, 0, nullptr, nullptr);

                    if (len <= 0) {
                        if (len < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                            std::cerr << "Warning: Failed to receive merger UDP status message: "
                                      << std::strerror(errno) << std::endl;
                        }
                        break;
                    }

                    buffer[len] = '\0';
                    std::string msg(buffer);

                    std::vector<std::string> parts;
                    splitPipeMessage(msg, parts);

                    if (parts.size() >= 2 && parts[0] == "HELLO") {
                        updateActiveSensor(active_sensors, parts[1], last_sensor_count);
                    } else if (parts.size() >= 2 && parts[0] == "HEARTBEAT") {
                        updateActiveSensor(active_sensors, parts[1], last_sensor_count);
                    } else if (parts.size() >= 2 && parts[0] == "BYE") {
                        removeSensor(active_sensors, parts[1], last_sensor_count);
                    }
                }
            }

            std::vector<CandidateTcpClientState> alive_candidate_clients;
            alive_candidate_clients.reserve(candidate_tcp_clients.size());

            for (auto& client : candidate_tcp_clients) {
                bool keep_client = true;

                if (client.fd >= 0 && FD_ISSET(client.fd, &readfds)) {
                    keep_client = processCandidateTcpClient(
                        client,
                        active_sensors,
                        last_sensor_count,
                        candidates
                    );
                }

                if (keep_client && client.fd >= 0) {
                    alive_candidate_clients.push_back(std::move(client));
                } else if (client.fd >= 0) {
                    close(client.fd);
                    client.fd = -1;
                }
            }

            candidate_tcp_clients.swap(alive_candidate_clients);
        } else if (ret < 0 && errno != EINTR) {
            std::cerr << "Warning: select() failed in merger mode: "
                      << std::strerror(errno) << std::endl;
        }

        removeTimedOutSensors(active_sensors, last_sensor_count);
        processCandidateBuffer(candidates, tcp_clients);
    }

    for (int fd : tcp_clients) {
        close(fd);
    }

    for (auto& client : candidate_tcp_clients) {
        if (client.fd >= 0) {
            close(client.fd);
            client.fd = -1;
        }
    }

    close(udp_sock);
    close(tcp_server);
    close(candidate_tcp_server);

    return 0;
}

static int runSensorIPMode(const std::string& host, bool draw_box_mode)
{
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    SensorConfig cfg = resolveSensorConfig(host);

    SickScanApiClient laserscannerClient(cfg.launchfile, cfg.host);
    laserscannerClient.setRecordPath(cfg.record_path);
    laserscannerClient.setNMEARecordFlag(false);
    laserscannerClient.setRecordFrequency(4.0);
    laserscannerClient.setDrawBoundingBoxFlag(draw_box_mode);
    laserscannerClient.enableMergerCandidateMode(cfg.host, cfg.x, cfg.y, cfg.yaw_deg);

    laserscannerClient.connect();

    if (!laserscannerClient.isConnected()) {
        std::cerr << "Error: Failed to connect sensor " << cfg.host << "." << std::endl;
        return 1;
    }

    sendMergerStatusMessage("HELLO|" + host);

    std::atomic<bool> heartbeat_running(true);

    std::thread heartbeat_thread([&]() {
        while (heartbeat_running) {
            sendMergerStatusMessage("HEARTBEAT|" + host);
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
    });

    std::this_thread::sleep_for(std::chrono::seconds(15));

    int user_input;
    bool running = true;

    while (running && sensor_mode_running)
    {
        std::cout << "\n---SELECT AN OPTION---" << std::endl;
        std::cout << "\n1: Start Visualization" << std::endl;
        std::cout << "\n2: Stop Visualization" << std::endl;
        std::cout << "\n3: Exit" << std::endl;
        std::cout << "\nEnter value: ";

        if (!readMenuChoice(user_input)) {
            std::cout << "Invalid option. Try again." << std::endl;
            continue;
        }

        switch (user_input)
        {
        case 1:
            laserscannerClient.startVisualization();
            waitUntilVisualizationStops(laserscannerClient);
            break;

        case 2:
            laserscannerClient.stopVisualization();
            std::cout << "\n---VISUALIZER STOPPED---\n\n" << std::endl;
            break;

        case 3:
            laserscannerClient.stopVisualization();
            running = false;
            std::cout << "\n---EXITING---\n\n" << std::endl;
            break;

        default:
            std::cout << "Invalid option. Try again." << std::endl;
            break;
        }

        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    laserscannerClient.stopVisualization();
    laserscannerClient.disconnect();

    heartbeat_running = false;

    if (heartbeat_thread.joinable()) {
        heartbeat_thread.join();
    }

    sendMergerStatusMessage("BYE|" + host);

    return 0;
}

static int runPlaybackMergerMode(const std::string& folder, bool draw_box_mode)
{
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    std::string host = inferSensorHostFromRecordingPath(folder);

    if (host.empty()) {
        std::cerr << "Error: Could not infer sensor IP from recording folder: " << folder << std::endl;
        std::cerr << "Expected folder name containing one of: _90_cloud, _94_cloud, _93_cloud, _97_cloud." << std::endl;
        return 1;
    }

    SensorConfig cfg = resolveSensorConfig(host);
    std::string sync_session_id = derivePlaybackSyncSessionId(folder);

    sendMergerStatusMessage("HELLO|" + cfg.host);

    std::atomic<bool> heartbeat_running(true);

    std::thread heartbeat_thread([&]() {
        while (heartbeat_running) {
            sendMergerStatusMessage("HEARTBEAT|" + cfg.host);
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
    });

    SickScanApiClient laserscannerClient(cfg.launchfile, cfg.host);
    laserscannerClient.setRecordPath(folder);
    laserscannerClient.setNMEARecordFlag(false);
    laserscannerClient.setRecordFrequency(4.0);
    laserscannerClient.setDrawBoundingBoxFlag(draw_box_mode);
    laserscannerClient.enableMergerCandidateMode(cfg.host, cfg.x, cfg.y, cfg.yaw_deg);

    int user_input;
    bool running = true;

    while (running && sensor_mode_running)
    {
        std::cout << "\n---SELECT AN OPTION---" << std::endl;
        std::cout << "1: Playback Recorded Data" << std::endl;
        std::cout << "2: Exit" << std::endl;
        std::cout << "\nEnter value: ";

        if (!readMenuChoice(user_input)) {
            std::cout << "Invalid option. Try again." << std::endl;
            continue;
        }

        switch (user_input)
        {
        case 1:
            laserscannerClient.playbackMergerFromPCD(folder, sync_session_id);
            break;

        case 2:
            running = false;
            std::cout << "\n---VISUALIZER STOPPED---\n\n" << std::endl;
            break;

        default:
            std::cout << "Invalid option. Try again." << std::endl;
            break;
        }

        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    heartbeat_running = false;

    if (heartbeat_thread.joinable()) {
        heartbeat_thread.join();
    }

    sendMergerStatusMessage("BYE|" + cfg.host);

    return 0;
}

static std::vector<OverlapFrameInfo> loadOverlapFrames(const std::string& folder)
{
    std::vector<OverlapFrameInfo> frames;
    std::regex re("pc_(\\d+)_(\\d+)\\.pcd$");

    try {
        for (const auto& entry : fs::directory_iterator(folder)) {
            if (entry.path().extension() == ".pcd") {
                std::string fname = entry.path().filename().string();
                std::smatch match;

                if (std::regex_match(fname, match, re)) {
                    OverlapFrameInfo info;
                    info.frame_index = std::stoi(match[1]);
                    info.elapsed_ms = std::stoll(match[2]);
                    info.path = entry.path().string();
                    frames.push_back(info);
                }
            }
        }
    } catch (...) {
        frames.clear();
    }

    std::sort(frames.begin(), frames.end(),
              [](const OverlapFrameInfo& a, const OverlapFrameInfo& b) {
                  return a.frame_index < b.frame_index;
              });

    return frames;
}

static int findOverlapVectorPositionForFrame(
    const std::vector<OverlapFrameInfo>& frames,
    int frame_index
)
{
    if (frames.empty()) {
        return 0;
    }

    auto it = std::lower_bound(
        frames.begin(),
        frames.end(),
        frame_index,
        [](const OverlapFrameInfo& info, int value) {
            return info.frame_index < value;
        }
    );

    if (it == frames.end()) {
        return static_cast<int>(frames.size()) - 1;
    }

    return static_cast<int>(std::distance(frames.begin(), it));
}

static pcl::PointXYZ transformPointToShip(
    const pcl::PointXYZ& pt,
    const SensorConfig& cfg
)
{
    const double yaw_rad = cfg.yaw_deg * M_PI / 180.0;
    const double cos_yaw = std::cos(yaw_rad);
    const double sin_yaw = std::sin(yaw_rad);

    pcl::PointXYZ out;
    out.x = static_cast<float>(cfg.x + cos_yaw * pt.x - sin_yaw * pt.y);
    out.y = static_cast<float>(cfg.y + sin_yaw * pt.x + cos_yaw * pt.y);
    out.z = pt.z;

    return out;
}

static void addOverlapSensorGeometry(
    pcl::visualization::PCLVisualizer::Ptr& viewer,
    const SensorConfig& cfg
)
{
    std::string suffix = cfg.host;

    const double sensor_sphere_radius = 0.18;
    const double sensor_arrow_length = 1.20;
    const double sensor_text_offset_xy = 0.25;
    const double sensor_text_z = 0.35;
    const double sensor_text_scale = 0.35;

    pcl::PointXYZ origin(
        static_cast<float>(cfg.x),
        static_cast<float>(cfg.y),
        0.0f
    );

    const double yaw_rad = cfg.yaw_deg * M_PI / 180.0;

    pcl::PointXYZ arrow_end(
        static_cast<float>(cfg.x + sensor_arrow_length * std::cos(yaw_rad)),
        static_cast<float>(cfg.y + sensor_arrow_length * std::sin(yaw_rad)),
        0.0f
    );

    std::string sphere_id = "sensor_origin_" + suffix;
    std::string arrow_id = "sensor_arrow_" + suffix;
    std::string text_id = "sensor_text_" + suffix;

    double r = 1.0;
    double g = 1.0;
    double b = 1.0;

    if (cfg.host == "192.168.123.90") {
        r = 0.1; g = 0.3; b = 1.0;
    } else if (cfg.host == "192.168.123.94") {
        r = 0.1; g = 0.8; b = 0.1;
    } else if (cfg.host == "192.168.123.93") {
        r = 1.0; g = 0.1; b = 0.1;
    } else if (cfg.host == "192.168.123.97") {
        r = 0.6; g = 0.2; b = 1.0;
    }

    viewer->addSphere(
        origin,
        sensor_sphere_radius,
        r,
        g,
        b,
        sphere_id
    );

    viewer->addArrow(
        arrow_end,
        origin,
        r,
        g,
        b,
        false,
        arrow_id
    );

    viewer->setShapeRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_LINE_WIDTH,
        1.0,
        arrow_id
    );

    pcl::PointXYZ text_position(
        static_cast<float>(cfg.x + sensor_text_offset_xy),
        static_cast<float>(cfg.y + sensor_text_offset_xy),
        static_cast<float>(sensor_text_z)
    );

    std::string label = cfg.host.substr(cfg.host.find_last_of('.') + 1);

    viewer->addText3D(
        "." + label,
        text_position,
        sensor_text_scale,
        r,
        g,
        b,
        text_id
    );
}

static bool pollOverlapInputLine(std::string& line)
{
    line.clear();

    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(STDIN_FILENO, &readfds);

    struct timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 0;

    int ret = select(STDIN_FILENO + 1, &readfds, nullptr, nullptr, &tv);

    if (ret > 0 && FD_ISSET(STDIN_FILENO, &readfds)) {
        if (std::getline(std::cin, line)) {
            return true;
        }
    }

    return false;
}

static void addOverlapInputPathsFromLine(
    const std::string& line,
    std::deque<std::string>& pending_paths
)
{
    std::stringstream ss(line);
    std::string item;

    while (ss >> item) {
        pending_paths.push_back(item);
    }
}

static int minimumLastFrameAcrossOverlapSensors(
    const std::map<std::string, std::unique_ptr<OverlapSensorState>>& sensors
)
{
    if (sensors.empty()) {
        return 0;
    }

    int min_last = std::numeric_limits<int>::max();

    for (const auto& item : sensors) {
        const auto& sensor = item.second;
        if (!sensor->frames.empty()) {
            min_last = std::min(min_last, sensor->frames.back().frame_index);
        }
    }

    if (min_last == std::numeric_limits<int>::max()) {
        return 0;
    }

    return min_last;
}

static std::string buildPlaybackProgressText(
    int current_frame,
    int total_frames,
    bool paused,
    bool finished
)
{
    int progress_percent = 0;

    if (total_frames > 0) {
        progress_percent = (current_frame * 100) / total_frames;
    }

    std::string status_text = paused ? " (PAUSED)" : " (PLAYING)";

    if (finished) {
        status_text = " (FINISHED)";
    }

    return
        "Progress: " + std::to_string(progress_percent) + "% (" +
        std::to_string(current_frame) + "/" +
        std::to_string(total_frames) + ")" +
        status_text;
}

static bool addOverlapSensor(
    const std::string& folder,
    std::map<std::string, std::unique_ptr<OverlapSensorState>>& sensors,
    int current_frame_number,
    bool draw_box_mode
)


{
    std::string host = inferSensorHostFromRecordingPath(folder);

    if (host.empty()) {
        std::cerr << "Error: Could not infer sensor IP from recording folder: " << folder << std::endl;
        return false;
    }

    if (host != "192.168.123.90" &&
        host != "192.168.123.94" &&
        host != "192.168.123.93" &&
        host != "192.168.123.97") {
        std::cerr << "Error: Overlap playback is limited to ferry sensors .90, .94, .93 and .97." << std::endl;
        return false;
    }

    if (sensors.find(host) != sensors.end()) {
        std::cerr << "Sensor " << host << " is already active in overlap visualizer." << std::endl;
        return false;
    }

    std::vector<OverlapFrameInfo> frames = loadOverlapFrames(folder);
    if (frames.empty()) {
        std::cerr << "Error: No valid PCD frames found in folder: " << folder << std::endl;
        return false;
    }

    SensorConfig cfg = resolveSensorConfig(host);

    std::unique_ptr<OverlapSensorState> sensor(new OverlapSensorState);
    sensor->folder = folder;
    sensor->cfg = cfg;
    sensor->frames = frames;
    sensor->current_vector_position = findOverlapVectorPositionForFrame(sensor->frames, current_frame_number);
    sensor->last_nmea_frame_number = std::numeric_limits<int>::min();
    sensor->next_color_idx = 0;
    sensor->heartbeat_running = true;

    sensor->client.reset(new SickScanApiClient(cfg.launchfile, cfg.host));
    sensor->client->setRecordPath(folder);
    sensor->client->setNMEARecordFlag(false);
    sensor->client->setRecordFrequency(4.0);
    sensor->client->setDrawBoundingBoxFlag(draw_box_mode);
    sensor->client->enableMergerCandidateMode(cfg.host, cfg.x, cfg.y, cfg.yaw_deg);

    sendMergerStatusMessage("HELLO|" + cfg.host);

    std::atomic<bool>* heartbeat_flag = &(sensor->heartbeat_running);
    std::string heartbeat_host = cfg.host;

    sensor->heartbeat_thread = std::thread([heartbeat_flag, heartbeat_host]() {
        while (heartbeat_flag->load() && sensor_mode_running) {
            sendMergerStatusMessage("HEARTBEAT|" + heartbeat_host);
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
    });

    sensors[host] = std::move(sensor);
    return true;
}

static void stopAllOverlapSensors(
    std::map<std::string, std::unique_ptr<OverlapSensorState>>& sensors
)
{
    for (auto& item : sensors) {
        auto& sensor = item.second;
        sensor->heartbeat_running = false;
    }

    for (auto& item : sensors) {
        auto& sensor = item.second;

        if (sensor->heartbeat_thread.joinable()) {
            sensor->heartbeat_thread.join();
        }

        sendMergerStatusMessage("BYE|" + sensor->cfg.host);
    }

    sensors.clear();
}

static bool addLiveOverlapSensor(
    const std::string& host,
    std::map<std::string, std::unique_ptr<LiveOverlapSensorState>>& sensors,
    bool draw_box_mode
)
{
    if (!looksLikePlainIPAddress(host)) {
        std::cerr << "Error: Invalid sensor IP format: " << host << std::endl;
        return false;
    }

    if (!isSupportedFerrySensorHost(host)) {
        std::cerr << "Error: Live overlap is limited to ferry sensors 192.168.123.90, 192.168.123.93, 192.168.123.94 and 192.168.123.97." << std::endl;
        return false;
    }

    if (sensors.find(host) != sensors.end()) {
        std::cerr << "Sensor " << host << " is already active in live overlap visualizer." << std::endl;
        return false;
    }

    SensorConfig cfg = resolveSensorConfig(host);

    std::unique_ptr<LiveOverlapSensorState> sensor(new LiveOverlapSensorState);
    sensor->cfg = cfg;
    sensor->next_color_idx = 0;
    sensor->heartbeat_running = false;
    sensor->connected = false;
    sensor->has_last_processed_cloud_stamp = false;
    sensor->last_processed_cloud_stamp = 0;

    sensor->client.reset(new SickScanApiClient(cfg.launchfile, cfg.host));
    sensor->client->setRecordPath(cfg.record_path);
    sensor->client->setNMEARecordFlag(false);
    sensor->client->setRecordFrequency(4.0);
    sensor->client->setDrawBoundingBoxFlag(draw_box_mode);
    sensor->client->enableMergerCandidateMode(cfg.host, cfg.x, cfg.y, cfg.yaw_deg);

    try {
        sensor->client->connect();
    } catch (...) {
        std::cerr << "Error: Failed to connect live sensor " << cfg.host << "." << std::endl;

        try {
            sensor->client->disconnect();
        } catch (...) {
        }

        return false;
    }

    if (!sensor->client->isConnected()) {
        std::cerr << "Error: Failed to connect live sensor " << cfg.host << "." << std::endl;

        try {
            sensor->client->disconnect();
        } catch (...) {
        }

        return false;
    }

    sensor->connected = true;

    sendMergerStatusMessage("HELLO|" + cfg.host);

    sensor->heartbeat_running = true;
    std::atomic<bool>* heartbeat_flag = &(sensor->heartbeat_running);
    std::string heartbeat_host = cfg.host;

    sensor->heartbeat_thread = std::thread([heartbeat_flag, heartbeat_host]() {
        while (heartbeat_flag->load() && sensor_mode_running) {
            sendMergerStatusMessage("HEARTBEAT|" + heartbeat_host);
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
    });

    sensors[host] = std::move(sensor);

    std::cout << "Added live overlap sensor: " << host << std::endl;
    return true;
}

static void stopAllLiveOverlapSensors(
    std::map<std::string, std::unique_ptr<LiveOverlapSensorState>>& sensors
)
{
    for (auto& item : sensors) {
        auto& sensor = item.second;
        sensor->heartbeat_running = false;
    }

    for (auto& item : sensors) {
        auto& sensor = item.second;

        if (sensor->heartbeat_thread.joinable()) {
            sensor->heartbeat_thread.join();
        }
    }

    for (auto& item : sensors) {
        auto& sensor = item.second;

        sendMergerStatusMessage("BYE|" + sensor->cfg.host);

        if (sensor->client) {
            try {
                sensor->client->disconnect();
            } catch (...) {
            }
        }

        sensor->connected = false;
    }

    sensors.clear();
}

static void processOverlapCloudForDisplayAndMerger(
    pcl::visualization::PCLVisualizer::Ptr& viewer,
    SickScanApiClient& client,
    const SensorConfig& cfg,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& local_cloud,
    std::vector<TrackedCluster>& previous_clusters,
    int& next_color_idx,
    bool draw_box_mode,
    const std::string& cloud_id_prefix,
    bool transmit_nmea
)
{
    if (!local_cloud || local_cloud->empty()) {
        return;
    }

    const int color_count = 5;
    const int color_rgb[color_count][3] = {
        {255, 0, 0},
        {0, 255, 0},
        {0, 100, 255},
        {255, 255, 0},
        {255, 0, 255}
    };

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    colored_cloud->reserve(local_cloud->size());

    for (size_t i = 0; i < local_cloud->size(); ++i) {
        pcl::PointXYZ transformed = transformPointToShip(local_cloud->points[i], cfg);

        pcl::PointXYZRGB pt;
        pt.x = transformed.x;
        pt.y = transformed.y;
        pt.z = transformed.z;
        pt.r = 255;
        pt.g = 255;
        pt.b = 255;
        colored_cloud->push_back(pt);
    }

    pcl::PointIndices::Ptr ground_indices(new pcl::PointIndices);
    std::vector<pcl::PointIndices> cluster_indices;
    client.detectClusters(local_cloud, cluster_indices, ground_indices);

    for (int idx : ground_indices->indices) {
        if (idx >= 0 && idx < static_cast<int>(colored_cloud->points.size())) {
            colored_cloud->points[idx].r = 50;
            colored_cloud->points[idx].g = 50;
            colored_cloud->points[idx].b = 50;
        }
    }

    std::vector<TrackedCluster> current_clusters;

    for (size_t cidx = 0; cidx < cluster_indices.size(); ++cidx) {
        if (cluster_indices[cidx].indices.empty()) continue;

        double cx = 0.0;
        double cy = 0.0;
        double cz = 0.0;

        float min_x = 1e6f;
        float max_x = -1e6f;
        float min_y = 1e6f;
        float max_y = -1e6f;
        float min_z = 1e6f;
        float max_z = -1e6f;

        int valid_count = 0;

        for (int pt_idx : cluster_indices[cidx].indices) {
            if (pt_idx < 0 || pt_idx >= static_cast<int>(local_cloud->points.size())) {
                continue;
            }

            pcl::PointXYZ transformed = transformPointToShip(local_cloud->points[pt_idx], cfg);

            cx += transformed.x;
            cy += transformed.y;
            cz += transformed.z;
            valid_count++;

            if (transformed.x < min_x) min_x = transformed.x;
            if (transformed.x > max_x) max_x = transformed.x;
            if (transformed.y < min_y) min_y = transformed.y;
            if (transformed.y > max_y) max_y = transformed.y;
            if (transformed.z < min_z) min_z = transformed.z;
            if (transformed.z > max_z) max_z = transformed.z;
        }

        if (valid_count <= 0) {
            continue;
        }

        cx /= static_cast<double>(valid_count);
        cy /= static_cast<double>(valid_count);
        cz /= static_cast<double>(valid_count);

        Eigen::Vector3d current_centroid(cx, cy, cz);

        int assigned_color = -1;
        double min_dist = 4.0;

        for (const auto& prev : previous_clusters) {
            double dist = (current_centroid - prev.centroid).norm();

            if (dist < min_dist) {
                min_dist = dist;
                assigned_color = prev.color_idx;
            }
        }

        if (assigned_color == -1) {
            assigned_color = next_color_idx % color_count;
            next_color_idx++;
        }

        current_clusters.push_back({current_centroid, assigned_color});

        for (int pt_idx : cluster_indices[cidx].indices) {
            if (pt_idx >= 0 && pt_idx < static_cast<int>(colored_cloud->points.size())) {
                colored_cloud->points[pt_idx].r = color_rgb[assigned_color][0];
                colored_cloud->points[pt_idx].g = color_rgb[assigned_color][1];
                colored_cloud->points[pt_idx].b = color_rgb[assigned_color][2];
            }
        }

        if (draw_box_mode) {
            std::string cube_id =
                cloud_id_prefix + "_box_" + cfg.host + "_" + std::to_string(cidx);

            viewer->addCube(
                min_x,
                max_x,
                min_y,
                max_y,
                min_z,
                max_z,
                1.0,
                1.0,
                1.0,
                cube_id
            );

            viewer->setShapeRenderingProperties(
                pcl::visualization::PCL_VISUALIZER_REPRESENTATION,
                pcl::visualization::PCL_VISUALIZER_REPRESENTATION_WIREFRAME,
                cube_id
            );

            viewer->setShapeRenderingProperties(
                pcl::visualization::PCL_VISUALIZER_LINE_WIDTH,
                2.0,
                cube_id
            );
        }

        if (transmit_nmea) {
            client.generate_and_transmit_NMEA_for_cluster(
                local_cloud,
                cluster_indices[cidx]
            );
        }
    }

    previous_clusters = current_clusters;

    std::string cloud_id = cloud_id_prefix + "_cloud_" + cfg.host;
    viewer->addPointCloud<pcl::PointXYZRGB>(colored_cloud, cloud_id);
    viewer->setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        1.5,
        cloud_id
    );    
}

static int runLiveOverlapMode(bool draw_box_mode)
{
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    sensor_mode_running = 1;

    std::map<std::string, std::unique_ptr<LiveOverlapSensorState>> sensors;
    std::deque<std::string> pending_hosts;

    pcl::visualization::PCLVisualizer::Ptr viewer(
        new pcl::visualization::PCLVisualizer("LiDAR Live Multi-Sensor Overlap Visualizer")
    );

    viewer->setBackgroundColor(0, 0, 0);
    viewer->addCoordinateSystem(2.0);
    viewer->initCameraParameters();

    std::cout << "\n---ENTER SENSORS TO OVERLAP---" << std::endl;

    while (!viewer->wasStopped() && sensor_mode_running) {
        std::string input_line;

        if (pollOverlapInputLine(input_line)) {
            addOverlapInputPathsFromLine(input_line, pending_hosts);
            std::cout << "\n---ENTER SENSORS TO OVERLAP---" << std::endl;
        }

        while (!pending_hosts.empty()) {
            std::string host = pending_hosts.front();
            pending_hosts.pop_front();

            addLiveOverlapSensor(host, sensors, draw_box_mode);
        }

        viewer->removeAllPointClouds();
        viewer->removeAllShapes();

        for (const auto& item : sensors) {
            addOverlapSensorGeometry(viewer, item.second->cfg);
        }

        for (auto& item : sensors) {
            auto& sensor = item.second;

            if (!sensor->client || !sensor->connected) {
                continue;
            }

            pcl::PointCloud<pcl::PointXYZ>::Ptr local_cloud;

            try {
                local_cloud = sensor->client->readSharedCloud();
            } catch (...) {
                continue;
            }

            if (!local_cloud || local_cloud->empty()) {
                continue;
            }

            std::uint64_t current_stamp = static_cast<std::uint64_t>(local_cloud->header.stamp);

            bool transmit_nmea =
                !sensor->has_last_processed_cloud_stamp ||
                current_stamp != sensor->last_processed_cloud_stamp;

            processOverlapCloudForDisplayAndMerger(
                viewer,
                *(sensor->client),
                sensor->cfg,
                local_cloud,
                sensor->previous_clusters,
                sensor->next_color_idx,
                draw_box_mode,
                "live_overlap",
                transmit_nmea
            );

            if (transmit_nmea) {
                sensor->last_processed_cloud_stamp = current_stamp;
                sensor->has_last_processed_cloud_stamp = true;
            }
        }

        std::string overlay_text =
            "Live Overlap | Active Sensors: " + std::to_string(sensors.size());

        viewer->addText(
            overlay_text,
            10,
            20,
            16,
            1.0,
            1.0,
            1.0,
            "live_overlap_status_text"
        );

        viewer->spinOnce(50);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    stopAllLiveOverlapSensors(sensors);
    viewer->close();

    return 0;
}

static int runOverlapPlaybackMode(bool draw_box_mode)
{
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    sensor_mode_running = 1;

    std::map<std::string, std::unique_ptr<OverlapSensorState>> sensors;
    std::deque<std::string> pending_paths;

    int current_frame_number = 0;
    bool paused = false;

    pcl::visualization::PCLVisualizer::Ptr viewer(
        new pcl::visualization::PCLVisualizer("LiDAR Recorded Multi-Sensor Overlap Visualizer")
    );

    viewer->setBackgroundColor(0, 0, 0);
    viewer->addCoordinateSystem(2.0);
    viewer->initCameraParameters();

    viewer->registerKeyboardCallback([&](const pcl::visualization::KeyboardEvent& event) {
        if (event.keyUp()) {
            if (event.getKeySym() == "space") {
                paused = !paused;
            } else if (event.getKeySym() == "Right") {
                int max_frame = minimumLastFrameAcrossOverlapSensors(sensors);
                int jump = std::max(1, max_frame / 20);
                current_frame_number = std::min(current_frame_number + jump, max_frame);

                for (auto& item : sensors) {
                    item.second->previous_clusters.clear();
                    item.second->last_nmea_frame_number = std::numeric_limits<int>::min();
                }
            } else if (event.getKeySym() == "Left") {
                int max_frame = minimumLastFrameAcrossOverlapSensors(sensors);
                int jump = std::max(1, max_frame / 20);
                current_frame_number = std::max(current_frame_number - jump, 0);

                for (auto& item : sensors) {
                    item.second->previous_clusters.clear();
                    item.second->last_nmea_frame_number = std::numeric_limits<int>::min();
                }
            }
        }
    });

    std::cout << "\n---ENTER SENSORS TO OVERLAP---" << std::endl;

    auto last_frame_time = std::chrono::steady_clock::now();

    while (!viewer->wasStopped() && sensor_mode_running) {
        std::string input_line;
        if (pollOverlapInputLine(input_line)) {
            addOverlapInputPathsFromLine(input_line, pending_paths);
            std::cout << "\n---ENTER SENSORS TO OVERLAP---" << std::endl;
        }

        while (!pending_paths.empty()) {
            std::string folder = pending_paths.front();
            pending_paths.pop_front();

            if (sensors.empty()) {
                current_frame_number = 0;
            }

            addOverlapSensor(folder, sensors, current_frame_number, draw_box_mode);
        }

        viewer->removeAllPointClouds();
        viewer->removeAllShapes();

        for (const auto& item : sensors) {
            addOverlapSensorGeometry(viewer, item.second->cfg);
        }

        for (auto& item : sensors) {
            auto& sensor = item.second;

            if (sensor->frames.empty()) {
                continue;
            }

            sensor->current_vector_position = findOverlapVectorPositionForFrame(
                sensor->frames,
                current_frame_number
            );

            if (sensor->current_vector_position < 0) {
                sensor->current_vector_position = 0;
            }

            if (sensor->current_vector_position >= static_cast<int>(sensor->frames.size())) {
                sensor->current_vector_position = static_cast<int>(sensor->frames.size()) - 1;
            }

            const OverlapFrameInfo& frame_info = sensor->frames[sensor->current_vector_position];

            pcl::PointCloud<pcl::PointXYZ>::Ptr local_cloud(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::io::loadPCDFile(frame_info.path, *local_cloud);

            if (local_cloud->empty()) {
                continue;
            }

            const bool should_transmit_this_frame =
                (sensor->last_nmea_frame_number != frame_info.frame_index);

            if (should_transmit_this_frame) {
                sensor->client->setMergerCandidateTimestampOverride(
                    static_cast<long long>(frame_info.frame_index) * 250LL
                );
            }

            processOverlapCloudForDisplayAndMerger(
                viewer,
                *(sensor->client),
                sensor->cfg,
                local_cloud,
                sensor->previous_clusters,
                sensor->next_color_idx,
                draw_box_mode,
                "overlap",
                should_transmit_this_frame
            );

            if (should_transmit_this_frame) {
                sensor->client->clearMergerCandidateTimestampOverride();
                sensor->last_nmea_frame_number = frame_info.frame_index;
            }
        }

        int total_frames = 0;

        if (!sensors.empty()) {
            total_frames = minimumLastFrameAcrossOverlapSensors(sensors);
        }

        bool finished = false;

        if (!sensors.empty() && current_frame_number >= total_frames) {
            finished = true;
        }

        std::string overlay_text = buildPlaybackProgressText(
            current_frame_number,
            total_frames,
            paused,
            finished
        );

        viewer->addText(
            overlay_text,
            10,
            20,
            16,
            1.0,
            1.0,
            1.0,
            "overlap_status_text"
        );

        viewer->spinOnce(50);

        if (!paused && !sensors.empty()) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_frame_time).count();

            if (elapsed >= 250) {
                int max_frame = minimumLastFrameAcrossOverlapSensors(sensors);

                if (current_frame_number < max_frame) {
                    current_frame_number++;
                }

                last_frame_time = std::chrono::steady_clock::now();
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
    }

    stopAllOverlapSensors(sensors);
    viewer->close();

    return 0;
}

int main(int argc, char **argv)
{
    XInitThreads();

    bool playback_mode = false;
    bool draw_box_mode = false;
    bool merger_mode = false;
    bool ip_sensor_mode = false;
    bool overlap_mode = false;

    std::string ip_sensor_host;
    std::string playback_merger_folder;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--playback") {
            playback_mode = true;
        } else if (arg == "--box") {
            draw_box_mode = true;
        } else if (arg == "--overlap") {
            overlap_mode = true;
        } else if (arg == "--merger") {
            merger_mode = true;

            if ((i + 1) < argc) {
                std::string next_arg = argv[i + 1];

                if (next_arg.rfind("--", 0) != 0) {
                    playback_merger_folder = next_arg;
                    ++i;
                }
            }
        } else if (startsWithIPMode(arg)) {
            ip_sensor_mode = true;
            ip_sensor_host = extractIPFromModeArg(arg);
        }
    }

    if (merger_mode && overlap_mode && playback_mode) {
        return runOverlapPlaybackMode(draw_box_mode);
    }

    if (merger_mode && overlap_mode && !playback_mode) {
        return runLiveOverlapMode(draw_box_mode);
    }

    if (playback_mode && merger_mode) {
        if (playback_merger_folder.empty()) {
            std::cerr << "Error: --playback --merger requires a recording folder path." << std::endl;
            return 1;
        }

        return runPlaybackMergerMode(playback_merger_folder, draw_box_mode);
    }

    if (merger_mode) {
        return runMergerMode();
    }

    if (ip_sensor_mode) {
        return runSensorIPMode(ip_sensor_host, draw_box_mode);
    }

    // // SICK MRS 1000 4 Layer Detection (1)
    std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch";
    std::string host = "192.168.178.41";

    // // SICK MRS 1000 4 Layer Detection (2)
    // std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch";
    // std::string host = "192.168.178.44";

    // // SICK MRS 6000 24 Layer Detection (3)
    // std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_6xxx.launch";
    // std::string host = "192.168.178.43";

    // // SICK MRS 1000 4 Layer Detection (4)
    // std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch";
    // std::string host = "192.168.123.91";

    // // SICK MRS 1000 4 Layer Detection (5)
    // std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch";
    // std::string host = "192.168.123.93";

    // // SICK MRS 1000 4 Layer Detection (6)
    // std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch";
    // std::string host = "192.168.123.94";

    // // SICK MRS 1000 4 Layer Detection (7)
    // std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_1xxx.launch";
    // std::string host = "192.168.123.97";

    // // SICK MRS 6000 24 Layer Detection (8)
    // std::string launchfile = "/home/sukesh/Downloads/workspace/classify/launch/sick_mrs_6xxx.launch";
    // std::string host = "192.168.123.90";

    // std::string record_path = "/home/sukesh/Downloads/workspace/LiRecorder/recording";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/testing";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/live94";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/live90";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/live932";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/live942";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/live90";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/live97";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/lidar4";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/lidar24/inside";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/lidar24/outside";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/kochendorf";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/gundelsheim";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/nekarzimmern";

    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/new1";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/new2";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/new3";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/new4";
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/live/new5";

    // // aF_SuedBoot
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_SuedBoot/lidars_mrs1000_94_cloud";  //EMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_SuedBoot/lidars_mrs6000_90_cloud";  //ERR
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_SuedBoot/lidars_mrs1000_93_cloud";  //SMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_SuedBoot/lidars_mrs1000_97_cloud";  //SMT

    // // aF_NordBoot
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_94_cloud";  //SMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs6000_90_cloud";  //SMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_93_cloud";  //SMT
    std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_NordBoot/lidars_mrs1000_97_cloud";  //SMT*

    // // aF_Boot_Heck
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Heck/lidars_mrs1000_94_cloud";  //EMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Heck/lidars_mrs6000_90_cloud";  //ERR
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Heck/lidars_mrs1000_93_cloud";  //SMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Heck/lidars_mrs1000_97_cloud";  //EMT

    // // aF_Boot_Bug
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Bug/lidars_mrs1000_94_cloud";  //EMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Bug/lidars_mrs6000_90_cloud";  //ERR
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Bug/lidars_mrs1000_93_cloud";  //SMT
    // std::string record_path = "/home/sukesh/Downloads/workspace/recording/aF_Boot_Bug/lidars_mrs1000_97_cloud";  //EMT

    bool nmea_record_flag = true;
    float record_frequency = 4.0;

    SickScanApiClient laserscannerClient(launchfile, host);
    laserscannerClient.setRecordPath(record_path);
    laserscannerClient.setNMEARecordFlag(nmea_record_flag);
    laserscannerClient.setRecordFrequency(record_frequency);
    laserscannerClient.setDrawBoundingBoxFlag(draw_box_mode);

    if (!playback_mode) {
        laserscannerClient.connect();

        if (!laserscannerClient.isConnected()) {
            std::cerr << "Error: Failed to connect default sensor " << host << "." << std::endl;
            return 1;
        }

        std::this_thread::sleep_for(std::chrono::seconds(15));
    }

    int user_input;
    bool running = true;

    while (running)
    {
        std::cout << "\n---SELECT AN OPTION---" << std::endl;

        if (!playback_mode) {
            std::cout << "1: Start Recording" << std::endl;
            std::cout << "2: Stop Recording" << std::endl;
            std::cout << "3: Start Visualization" << std::endl;
            std::cout << "4: Stop Visualization" << std::endl;
            std::cout << "5: Exit" << std::endl;
        } else {
            std::cout << "1: Playback Recorded Data" << std::endl;
            std::cout << "2: Exit" << std::endl;
        }

        std::cout << "\nEnter value: ";

        if (!(std::cin >> user_input)) {
            std::cin.clear();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            std::cout << "Invalid option. Try again." << std::endl;
            continue;
        }

        if (!playback_mode) {
            switch (user_input)
            {
            case 1:
                laserscannerClient.startRecording();
                break;

            case 2:
                laserscannerClient.stopRecording();
                break;

            case 3:
                laserscannerClient.startVisualization();
                waitUntilVisualizationStops(laserscannerClient);
                break;

            case 4:
                laserscannerClient.stopVisualization();
                std::cout << "\n---VISUALIZER STOPPED---\n\n" << std::endl;
                continue;

            case 5:
                laserscannerClient.stopVisualization();
                running = false;
                std::cout << "\n---EXITING---\n\n" << std::endl;
                break;

            default:
                std::cout << "Invalid option. Try again." << std::endl;
                break;
            }
        } else {
            switch (user_input)
            {
            case 1:
                laserscannerClient.playbackFromPCD(record_path);
                break;

            case 2:
                laserscannerClient.stopVisualization();
                running = false;
                std::cout << "\n---VISUALIZER STOPPED---\n\n" << std::endl;
                break;

            default:
                std::cout << "Invalid option. Try again." << std::endl;
                break;
            }
        }

        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    laserscannerClient.stopVisualization();

    if (!playback_mode) {
        laserscannerClient.disconnect();
    }

    return 0;
}