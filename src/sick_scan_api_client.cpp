#include <pcl/console/print.h>
#include <regex>
#include <unistd.h>
#include <termios.h>
#include <filesystem>
#include <Eigen/Dense>
#include <unordered_set>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <sys/file.h>
#include <fcntl.h>

#include <pcl/io/pcd_io.h>
#include <pcl/common/pca.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/surface/convex_hull.h>
#include <pcl/filters/project_inliers.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/radius_outlier_removal.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <cstdio>
#include <chrono>
#include <thread>
#include <mutex>
#include <map>
#include <vector>
#include <string>
#include <functional>
#include <cctype>
#include <cstdint>
#include <cerrno>

#include "nmea_logger.h"
#include "sick_scan_api_client.h"

namespace fs = std::filesystem;

SickScanApiClient *globalPtrApiClient = nullptr;

namespace
{
    static std::mutex g_sick_api_runtime_mutex;
    static int g_sick_api_library_ref_count = 0;
    static std::map<SickScanApiHandle, SickScanApiClient*> g_sick_api_client_by_handle;

    static const double rear_center_x = -19.8120;
    static const double rear_center_y = 0.3374;

    static const std::size_t max_candidate_points_to_transmit = 1500;
    static const std::size_t max_tcp_candidate_frame_bytes = 16u * 1024u * 1024u;

    static const char* merger_candidate_tcp_host = "127.0.0.1";
    static const int merger_candidate_tcp_port = 12350;

    static const int frame_color_count = 5;
    static const char* frame_color_names[frame_color_count] = {
        "Red",
        "Green",
        "Blue",
        "Yellow",
        "Magenta"
    };

    static const int frame_color_rgb[frame_color_count][3] = {
        {255, 0, 0},
        {0, 255, 0},
        {0, 100, 255},
        {255, 255, 0},
        {255, 0, 255}
    };

    struct ClusterFrameStats
    {
        bool valid;
        double cx;
        double cy;
        double cz;
        float min_x;
        float max_x;
        float min_y;
        float max_y;
        float min_z;
        float max_z;

        ClusterFrameStats()
            : valid(false),
              cx(0.0),
              cy(0.0),
              cz(0.0),
              min_x(1e6f),
              max_x(-1e6f),
              min_y(1e6f),
              max_y(-1e6f),
              min_z(1e6f),
              max_z(-1e6f)
        {
        }
    };

    struct PlaybackFrameInfo
    {
        int frame_index;
        long long elapsed_ms;
        std::string path;
    };

    struct PlaybackSyncState
    {
        bool valid;
        std::string session;
        int master_pid;
        long long last_update_ms;
        int frame;
        bool paused;
        long long command_seq;
        std::string command;
        int command_frame;
    };

    static int safeSendFlags()
    {
#ifdef MSG_NOSIGNAL
        return MSG_NOSIGNAL;
#else
        return 0;
#endif
    }

    static void retainSickScanLibrary()
    {
        std::lock_guard<std::mutex> lock(g_sick_api_runtime_mutex);

        if (g_sick_api_library_ref_count == 0) {
            const char *sick_scan_api_lib = "libsick_scan_xd_shared_lib.so";
            SickScanApiLoadLibrary(sick_scan_api_lib);
        }

        g_sick_api_library_ref_count++;
    }

    static void releaseSickScanLibrary()
    {
        std::lock_guard<std::mutex> lock(g_sick_api_runtime_mutex);

        if (g_sick_api_library_ref_count <= 0) {
            g_sick_api_library_ref_count = 0;
            return;
        }

        g_sick_api_library_ref_count--;

        if (g_sick_api_library_ref_count == 0) {
            try {
                SickScanApiUnloadLibrary();
            } catch (...) {
            }
        }
    }

    static void registerSickApiClientForCallback(
        SickScanApiHandle api_handle,
        SickScanApiClient* client
    )
    {
        if (api_handle == nullptr || client == nullptr) {
            return;
        }

        std::lock_guard<std::mutex> lock(g_sick_api_runtime_mutex);
        g_sick_api_client_by_handle[api_handle] = client;
    }

    static void unregisterSickApiClientForCallback(SickScanApiHandle api_handle)
    {
        if (api_handle == nullptr) {
            return;
        }

        std::lock_guard<std::mutex> lock(g_sick_api_runtime_mutex);
        g_sick_api_client_by_handle.erase(api_handle);
    }

    static SickScanApiClient* findSickApiClientForCallback(SickScanApiHandle api_handle)
    {
        std::lock_guard<std::mutex> lock(g_sick_api_runtime_mutex);

        auto it = g_sick_api_client_by_handle.find(api_handle);
        if (it != g_sick_api_client_by_handle.end()) {
            return it->second;
        }

        return nullptr;
    }

    static std::string sanitizeNmeaForCandidate(const std::string& nmea)
    {
        std::string out = nmea;

        while (!out.empty() && (out.back() == '\r' || out.back() == '\n')) {
            out.pop_back();
        }

        return out;
    }

    static bool nearlySameShipPoint(
        const SickScanApiClient::ShipPoint& a,
        const SickScanApiClient::ShipPoint& b
    )
    {
        if (!a.valid || !b.valid) {
            return false;
        }

        return std::abs(a.x - b.x) < 1e-4 &&
               std::abs(a.y - b.y) < 1e-4 &&
               std::abs(a.z - b.z) < 1e-4;
    }

    static void appendUniqueShipPoint(
        std::vector<SickScanApiClient::ShipPoint>& points,
        const SickScanApiClient::ShipPoint& point
    )
    {
        if (!point.valid) {
            return;
        }

        for (const auto& existing : points) {
            if (nearlySameShipPoint(existing, point)) {
                return;
            }
        }

        points.push_back(point);
    }

    static std::vector<SickScanApiClient::ShipPoint> reduceCandidateShipPointsForUdp(
        const std::vector<SickScanApiClient::ShipPoint>& points,
        const SickScanApiClient::ClusterSelectedPoints& selected_points
    )
    {
        std::vector<SickScanApiClient::ShipPoint> reduced;

        appendUniqueShipPoint(reduced, selected_points.left_point_ship);
        appendUniqueShipPoint(reduced, selected_points.closest_point_ship);
        appendUniqueShipPoint(reduced, selected_points.right_point_ship);

        if (points.empty()) {
            return reduced;
        }

        if (points.size() <= max_candidate_points_to_transmit) {
            for (const auto& p : points) {
                appendUniqueShipPoint(reduced, p);
            }

            return reduced;
        }

        std::size_t stride = static_cast<std::size_t>(
            std::ceil(static_cast<double>(points.size()) /
                      static_cast<double>(max_candidate_points_to_transmit))
        );

        if (stride < 1) {
            stride = 1;
        }

        for (std::size_t i = 0; i < points.size(); i += stride) {
            appendUniqueShipPoint(reduced, points[i]);

            if (reduced.size() >= max_candidate_points_to_transmit) {
                break;
            }
        }

        if (!points.empty()) {
            appendUniqueShipPoint(reduced, points.back());
        }

        return reduced;
    }

    static std::string encodeShipPointBlob(
        const std::vector<SickScanApiClient::ShipPoint>& points
    )
    {
        if (points.empty()) {
            return "-";
        }

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3);

        bool first = true;

        for (const auto& p : points) {
            if (!p.valid) {
                continue;
            }

            if (!first) {
                oss << ";";
            }

            oss << p.x << "," << p.y << "," << p.z;
            first = false;
        }

        std::string blob = oss.str();

        if (blob.empty()) {
            return "-";
        }

        return blob;
    }

    static long long playbackNowMillis()
    {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count();
    }

    static std::string sanitizeSyncSession(const std::string& session)
    {
        std::string out;
        out.reserve(session.size());

        for (char c : session) {
            if (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-') {
                out.push_back(c);
            } else {
                out.push_back('_');
            }
        }

        if (out.empty()) {
            out = "default";
        }

        return out;
    }

    static std::string playbackSyncStatePath(const std::string& session)
    {
        return "/tmp/sick_scan_playback_merger_sync_" + sanitizeSyncSession(session) + ".state";
    }

    static std::string playbackSyncLockPath(const std::string& session)
    {
        return "/tmp/sick_scan_playback_merger_sync_" + sanitizeSyncSession(session) + ".lock";
    }

    static PlaybackSyncState defaultPlaybackSyncState(const std::string& session)
    {
        PlaybackSyncState state;
        state.valid = false;
        state.session = session;
        state.master_pid = -1;
        state.last_update_ms = 0;
        state.frame = 0;
        state.paused = false;
        state.command_seq = 0;
        state.command = "NONE";
        state.command_frame = 0;
        return state;
    }

    static bool readPlaybackSyncStateNoLock(
        const std::string& session,
        PlaybackSyncState& state
    )
    {
        state = defaultPlaybackSyncState(session);

        std::ifstream in(playbackSyncStatePath(session));
        if (!in.is_open()) {
            return false;
        }

        std::string line;
        if (!std::getline(in, line)) {
            return false;
        }

        std::vector<std::string> parts;
        std::stringstream ss(line);
        std::string item;

        while (std::getline(ss, item, '|')) {
            parts.push_back(item);
        }

        if (parts.size() < 9) {
            return false;
        }

        if (parts[0] != "PLAYBACK_SYNC") {
            return false;
        }

        try {
            state.valid = true;
            state.session = parts[1];
            state.master_pid = std::stoi(parts[2]);
            state.last_update_ms = std::stoll(parts[3]);
            state.frame = std::stoi(parts[4]);
            state.paused = (std::stoi(parts[5]) != 0);
            state.command_seq = std::stoll(parts[6]);
            state.command = parts[7];
            state.command_frame = std::stoi(parts[8]);
        } catch (...) {
            state = defaultPlaybackSyncState(session);
            return false;
        }

        if (state.session != session) {
            state = defaultPlaybackSyncState(session);
            return false;
        }

        return true;
    }

    static void writePlaybackSyncStateNoLock(
        const std::string& session,
        const PlaybackSyncState& state
    )
    {
        std::string path = playbackSyncStatePath(session);
        std::string temp_path = path + ".tmp." + std::to_string(getpid());

        std::ofstream out(temp_path, std::ios::trunc);
        if (!out.is_open()) {
            return;
        }

        out << "PLAYBACK_SYNC"
            << "|" << session
            << "|" << state.master_pid
            << "|" << state.last_update_ms
            << "|" << state.frame
            << "|" << (state.paused ? 1 : 0)
            << "|" << state.command_seq
            << "|" << state.command
            << "|" << state.command_frame
            << "\n";

        out.close();

        std::rename(temp_path.c_str(), path.c_str());
    }

    static bool withPlaybackSyncLock(
        const std::string& session,
        const std::function<void()>& fn
    )
    {
        std::string lock_path = playbackSyncLockPath(session);
        int fd = open(lock_path.c_str(), O_CREAT | O_RDWR, 0666);

        if (fd < 0) {
            return false;
        }

        if (flock(fd, LOCK_EX) != 0) {
            close(fd);
            return false;
        }

        fn();

        flock(fd, LOCK_UN);
        close(fd);
        return true;
    }

    static PlaybackSyncState readPlaybackSyncState(const std::string& session)
    {
        PlaybackSyncState state = defaultPlaybackSyncState(session);

        withPlaybackSyncLock(session, [&]() {
            readPlaybackSyncStateNoLock(session, state);
        });

        return state;
    }

    static bool isPlaybackSyncStateStale(const PlaybackSyncState& state)
    {
        const long long stale_timeout_ms = 3000;

        if (!state.valid) {
            return true;
        }

        return playbackNowMillis() - state.last_update_ms > stale_timeout_ms;
    }

    static PlaybackSyncState joinPlaybackSyncSession(
        const std::string& session,
        int process_pid,
        bool& is_master
    )
    {
        PlaybackSyncState result = defaultPlaybackSyncState(session);

        withPlaybackSyncLock(session, [&]() {
            PlaybackSyncState state;
            bool has_state = readPlaybackSyncStateNoLock(session, state);

            if (!has_state || isPlaybackSyncStateStale(state)) {
                state = defaultPlaybackSyncState(session);
                state.valid = true;
                state.session = session;
                state.master_pid = process_pid;
                state.last_update_ms = playbackNowMillis();
                state.frame = 0;
                state.paused = false;
                state.command_seq = 0;
                state.command = "NONE";
                state.command_frame = 0;

                writePlaybackSyncStateNoLock(session, state);
                is_master = true;
                result = state;
            } else {
                is_master = (state.master_pid == process_pid);
                result = state;
            }
        });

        return result;
    }

    static void updatePlaybackSyncMasterState(
        const std::string& session,
        int process_pid,
        int frame,
        bool paused,
        long long command_seq
    )
    {
        withPlaybackSyncLock(session, [&]() {
            PlaybackSyncState state;
            bool has_state = readPlaybackSyncStateNoLock(session, state);

            if (!has_state || isPlaybackSyncStateStale(state) || state.master_pid == process_pid) {
                if (!has_state) {
                    state = defaultPlaybackSyncState(session);
                    state.valid = true;
                    state.session = session;
                    state.command_seq = command_seq;
                    state.command = "NONE";
                    state.command_frame = frame;
                }

                state.master_pid = process_pid;
                state.last_update_ms = playbackNowMillis();
                state.frame = frame;
                state.paused = paused;

                if (state.command_seq < command_seq) {
                    state.command_seq = command_seq;
                }

                writePlaybackSyncStateNoLock(session, state);
            }
        });
    }

    static void broadcastPlaybackSyncCommand(
        const std::string& session,
        const std::string& command,
        int command_frame
    )
    {
        withPlaybackSyncLock(session, [&]() {
            PlaybackSyncState state;
            bool has_state = readPlaybackSyncStateNoLock(session, state);

            if (!has_state) {
                state = defaultPlaybackSyncState(session);
                state.valid = true;
                state.session = session;
                state.master_pid = getpid();
                state.frame = std::max(0, command_frame);
                state.paused = false;
                state.command_seq = 0;
            }

            state.last_update_ms = playbackNowMillis();
            state.command_seq++;
            state.command = command;
            state.command_frame = std::max(0, command_frame);

            writePlaybackSyncStateNoLock(session, state);
        });
    }

    static std::vector<PlaybackFrameInfo> loadPlaybackFrames(const std::string& folder)
    {
        std::vector<PlaybackFrameInfo> frames;
        std::regex re("pc_(\\d+)_(\\d+)\\.pcd$");

        try {
            for (const auto& entry : fs::directory_iterator(folder)) {
                if (entry.path().extension() == ".pcd") {
                    std::string fname = entry.path().filename().string();
                    std::smatch match;

                    if (std::regex_match(fname, match, re)) {
                        PlaybackFrameInfo info;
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
                  [](const PlaybackFrameInfo& a, const PlaybackFrameInfo& b) {
                      return a.frame_index < b.frame_index;
                  });

        return frames;
    }

    static int findPlaybackVectorPositionForFrame(
        const std::vector<PlaybackFrameInfo>& frames,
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
            [](const PlaybackFrameInfo& info, int value) {
                return info.frame_index < value;
            }
        );

        if (it == frames.end()) {
            return static_cast<int>(frames.size()) - 1;
        }

        return static_cast<int>(std::distance(frames.begin(), it));
    }

    static pcl::PointCloud<pcl::PointXYZRGB>::Ptr createColoredCloud(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud
    )
    {
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

        if (!cloud) {
            return colored_cloud;
        }

        colored_cloud->reserve(cloud->size());

        for (size_t i = 0; i < cloud->size(); ++i) {
            pcl::PointXYZRGB pt;
            pt.x = cloud->points[i].x;
            pt.y = cloud->points[i].y;
            pt.z = cloud->points[i].z;
            pt.r = 255;
            pt.g = 255;
            pt.b = 255;
            colored_cloud->push_back(pt);
        }

        return colored_cloud;
    }

    static void colorGroundPoints(
        const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& colored_cloud,
        const pcl::PointIndices::Ptr& ground_indices
    )
    {
        if (!colored_cloud || !ground_indices) {
            return;
        }

        for (int idx : ground_indices->indices) {
            if (idx >= 0 && idx < static_cast<int>(colored_cloud->points.size())) {
                colored_cloud->points[idx].r = 50;
                colored_cloud->points[idx].g = 50;
                colored_cloud->points[idx].b = 50;
            }
        }
    }

    static bool computeClusterCentroidAndBounds(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        const pcl::PointIndices& cluster_indices,
        ClusterFrameStats& stats
    )
    {
        stats = ClusterFrameStats();

        if (!cloud || cluster_indices.indices.empty()) {
            return false;
        }

        int valid_count = 0;

        for (int pt_idx : cluster_indices.indices) {
            if (pt_idx < 0 || pt_idx >= static_cast<int>(cloud->points.size())) {
                continue;
            }

            const auto& pt = cloud->points[pt_idx];

            stats.cx += pt.x;
            stats.cy += pt.y;
            stats.cz += pt.z;
            valid_count++;

            if (pt.x < stats.min_x) stats.min_x = pt.x;
            if (pt.x > stats.max_x) stats.max_x = pt.x;
            if (pt.y < stats.min_y) stats.min_y = pt.y;
            if (pt.y > stats.max_y) stats.max_y = pt.y;
            if (pt.z < stats.min_z) stats.min_z = pt.z;
            if (pt.z > stats.max_z) stats.max_z = pt.z;
        }

        if (valid_count <= 0) {
            return false;
        }

        stats.cx /= static_cast<double>(valid_count);
        stats.cy /= static_cast<double>(valid_count);
        stats.cz /= static_cast<double>(valid_count);
        stats.valid = true;

        return true;
    }

    static int assignClusterColor(
        const Eigen::Vector3d& current_centroid,
        const std::vector<TrackedCluster>& previous_clusters,
        int& next_color_idx
    )
    {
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
            assigned_color = next_color_idx % frame_color_count;
            next_color_idx++;
        }

        return assigned_color;
    }

    static void colorClusterPoints(
        const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& colored_cloud,
        const pcl::PointIndices& cluster_indices,
        int assigned_color
    )
    {
        if (!colored_cloud) {
            return;
        }

        if (assigned_color < 0 || assigned_color >= frame_color_count) {
            return;
        }

        for (int pt_idx : cluster_indices.indices) {
            if (pt_idx >= 0 && pt_idx < static_cast<int>(colored_cloud->points.size())) {
                colored_cloud->points[pt_idx].r = frame_color_rgb[assigned_color][0];
                colored_cloud->points[pt_idx].g = frame_color_rgb[assigned_color][1];
                colored_cloud->points[pt_idx].b = frame_color_rgb[assigned_color][2];
            }
        }
    }

    static void drawClusterBoundingBox(
        pcl::visualization::PCLVisualizer::Ptr& viewer,
        const ClusterFrameStats& stats,
        size_t cluster_index,
        bool draw_bounding_box,
        bool set_line_width
    )
    {
        if (!viewer || !draw_bounding_box || !stats.valid) {
            return;
        }

        std::string cube_id = "box_" + std::to_string(cluster_index);

        viewer->addCube(
            stats.min_x,
            stats.max_x,
            stats.min_y,
            stats.max_y,
            stats.min_z,
            stats.max_z,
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

        if (set_line_width) {
            viewer->setShapeRenderingProperties(
                pcl::visualization::PCL_VISUALIZER_LINE_WIDTH,
                2.0,
                cube_id
            );
        }
    }

    static void processClustersForFrame(
        SickScanApiClient& client,
        pcl::visualization::PCLVisualizer::Ptr& viewer,
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
        std::vector<TrackedCluster>& previous_clusters,
        int& next_color_idx,
        bool draw_bounding_box,
        bool set_box_line_width,
        const std::string& title,
        const std::string& footer,
        const std::string& cloud_id
    )
    {
        if (!viewer || !cloud || cloud->empty()) {
            return;
        }

        pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud = createColoredCloud(cloud);

        pcl::PointIndices::Ptr ground_indices(new pcl::PointIndices);
        std::vector<pcl::PointIndices> cluster_indices;
        client.detectClusters(cloud, cluster_indices, ground_indices);

        colorGroundPoints(colored_cloud, ground_indices);

        std::cout << "\n" << title << std::endl;

        std::vector<TrackedCluster> current_clusters;

        for (size_t cidx = 0; cidx < cluster_indices.size(); ++cidx) {
            if (cluster_indices[cidx].indices.empty()) {
                continue;
            }

            ClusterFrameStats stats;
            if (!computeClusterCentroidAndBounds(cloud, cluster_indices[cidx], stats)) {
                continue;
            }

            Eigen::Vector3d current_centroid(stats.cx, stats.cy, stats.cz);

            int assigned_color = assignClusterColor(
                current_centroid,
                previous_clusters,
                next_color_idx
            );

            current_clusters.push_back({current_centroid, assigned_color});

            colorClusterPoints(colored_cloud, cluster_indices[cidx], assigned_color);

            drawClusterBoundingBox(
                viewer,
                stats,
                cidx,
                draw_bounding_box,
                set_box_line_width
            );

            
            double distance = std::sqrt(
                stats.cx * stats.cx +
                stats.cy * stats.cy +
                stats.cz * stats.cz
            );

            std::cout << "[CLUSTER DETECTED] Color: " << frame_color_names[assigned_color]
                      << " | Distance: " << distance << " meters" << std::endl;

            client.generate_and_transmit_NMEA_for_cluster(cloud, cluster_indices[cidx]);
        }

        std::cout << footer << std::endl;

        previous_clusters = current_clusters;

        viewer->addPointCloud<pcl::PointXYZRGB>(colored_cloud, cloud_id);

        viewer->setPointCloudRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
            1.5,
            cloud_id
        );        
    }

    static void renderProgressText(
        pcl::visualization::PCLVisualizer::Ptr& viewer,
        int progress_numerator,
        int total_frames,
        bool is_paused,
        bool is_finished,
        const std::string& optional_frame_text
    )
    {
        if (!viewer) {
            return;
        }

        int progress_percent = total_frames > 0 ? (progress_numerator * 100) / total_frames : 0;

        std::string progress_text = "Progress: " + std::to_string(progress_percent) + "% (" +
                                    std::to_string(progress_numerator) + "/" +
                                    std::to_string(total_frames) + ")";

        if (!optional_frame_text.empty()) {
            progress_text += optional_frame_text;
        }

        std::string status_text = is_paused ? " [PAUSED]" : " [PLAYING]";

        if (is_finished) {
            status_text = " [FINISHED]";
        }

        progress_text += status_text;

        viewer->removeText3D("progress_text");
        viewer->addText(
            progress_text,
            10,
            viewer->getRendererCollection()->GetFirstRenderer()->GetSize()[1] - 30,
            16,
            1.0,
            1.0,
            1.0,
            "progress_text"
        );
    }
}

SickScanApiClient::SickScanApiClient(std::string launchfile, std::string host)
{
    this->host = host;
    this->launchfile = launchfile;
    this->record_path = "/home/sukesh/Downloads/workspace/recording/";
    this->nmea_record_flag = false;
    this->record_frequency = 4.0;
    this->draw_bounding_box_flag = false;

    this->merger_candidate_mode = false;
    this->merger_sensor_ip = "";
    this->merger_sensor_x = 0.0;
    this->merger_sensor_y = 0.0;
    this->merger_sensor_yaw_rad = 0.0;
    this->merger_candidate_tcp_socket = -1;

    this->merger_candidate_timestamp_override_enabled = false;
    this->merger_candidate_timestamp_override_ms = 0;

    apiHandle = nullptr;
    visu_running = false;
    record_running = false;

    shared_cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);

    configureKnownSensorPoseFromHost();

    globalPtrApiClient = this;
}

SickScanApiClient::~SickScanApiClient()
{
    disconnect();
    closeMergerCandidateTcp();

    if (globalPtrApiClient == this) {
        globalPtrApiClient = nullptr;
    }
}

void SickScanApiClient::setNMEARecordFlag(bool flag) { this->nmea_record_flag = flag; }
void SickScanApiClient::setRecordFrequency(float frequency) { this->record_frequency = frequency; }
void SickScanApiClient::setRecordPath(std::string path) { this->record_path = path; }
void SickScanApiClient::setDrawBoundingBoxFlag(bool flag) { this->draw_bounding_box_flag = flag; }

bool SickScanApiClient::isConnected() const
{
    return apiHandle != nullptr;
}

void SickScanApiClient::configureKnownSensorPoseFromHost()
{
    if (host == "192.168.123.90") {
        merger_sensor_x = 17.6678;
        merger_sensor_y = -4.5604;
        merger_sensor_yaw_rad = 0.0 * M_PI / 180.0;
    } else if (host == "192.168.123.94") {
        merger_sensor_x = 17.8429;
        merger_sensor_y = 5.7652;
        merger_sensor_yaw_rad = 45.0 * M_PI / 180.0;
    } else if (host == "192.168.123.93") {
        merger_sensor_x = -19.7627;
        merger_sensor_y = -4.5170;
        merger_sensor_yaw_rad = 225.0 * M_PI / 180.0;
    } else if (host == "192.168.123.97") {
        merger_sensor_x = -19.8613;
        merger_sensor_y = 5.1918;
        merger_sensor_yaw_rad = 135.0 * M_PI / 180.0;
    } else if (host == "192.168.178.41") {
        merger_sensor_x = 0.0;
        merger_sensor_y = 0.175;
        merger_sensor_yaw_rad = 0.0 * M_PI / 180.0;
    } else if (host == "192.168.178.44") {
        merger_sensor_x = 0.0;
        merger_sensor_y = -0.175;
        merger_sensor_yaw_rad = 180.0 * M_PI / 180.0;
    } else if (host == "192.168.178.43") {
        merger_sensor_x = 0.0;
        merger_sensor_y = -0.050;
        merger_sensor_yaw_rad = 0.0 * M_PI / 180.0;
    }
}

void SickScanApiClient::enableMergerCandidateMode(
    const std::string& sensor_ip,
    double sensor_x,
    double sensor_y,
    double sensor_yaw_deg
)
{
    this->merger_candidate_mode = true;
    this->merger_sensor_ip = sensor_ip;
    this->merger_sensor_x = sensor_x;
    this->merger_sensor_y = sensor_y;
    this->merger_sensor_yaw_rad = sensor_yaw_deg * M_PI / 180.0;

    /*
     * Candidate TCP is intentionally connected lazily inside
     * transmitCandidateToMerger(). This avoids startup-order problems when a
     * sensor client is started before the merger candidate TCP server is ready.
     */
}

void SickScanApiClient::disableMergerCandidateMode()
{
    this->merger_candidate_mode = false;
    closeMergerCandidateTcp();
}

void SickScanApiClient::connect()
{
    if (apiHandle != nullptr) {
        return;
    }

    std::string temp = "hostname:=" + this->host;
    int argc = 3;
    char *argv[] = {
        (char *)"sick_scan_api_client",
        (char *)launchfile.c_str(),
        (char *)temp.c_str(),
        nullptr
    };

    retainSickScanLibrary();

    apiHandle = SickScanApiCreate(argc, argv);

    if (apiHandle == nullptr) {
        std::cerr << "Error: SickScanApiCreate failed for host " << this->host << std::endl;
        releaseSickScanLibrary();
        return;
    }

    registerSickApiClientForCallback(apiHandle, this);

    try {
        SickScanApiInitByCli(apiHandle, argc, argv);
        SickScanApiRegisterCartesianPointCloudMsg(apiHandle, &sickPointCloudMsgCallback);
    } catch (...) {
        unregisterSickApiClientForCallback(apiHandle);

        try { SickScanApiRelease(apiHandle); } catch (...) {}

        apiHandle = nullptr;
        releaseSickScanLibrary();
        throw;
    }

    std::this_thread::sleep_for(std::chrono::seconds(10));
}

void SickScanApiClient::disconnect()
{
    stopVisualization();
    stopRecording();

    if (apiHandle != nullptr) {
        SickScanApiHandle handle_to_close = apiHandle;

        try {
            SickScanApiDeregisterCartesianPointCloudMsg(handle_to_close, &sickPointCloudMsgCallback);
        } catch (...) {
        }

        unregisterSickApiClientForCallback(handle_to_close);

        try {
            SickScanApiClose(handle_to_close);
        } catch (...) {
        }

        try {
            SickScanApiRelease(handle_to_close);
        } catch (...) {
        }

        apiHandle = nullptr;
        releaseSickScanLibrary();
    }
}

void SickScanApiClient::startVisualization()
{
    bool expected = false;
    if (!visu_running.compare_exchange_strong(expected, true)) {
        return;
    }

    if (visu_thread.joinable()) {
        visu_thread.join();
    }

    visu_thread = std::thread(&SickScanApiClient::visualizePointCloud, this);
}

void SickScanApiClient::stopVisualization()
{
    visu_running = false;

    if (visu_thread.joinable() && visu_thread.get_id() != std::this_thread::get_id()) {
        visu_thread.join();
    }
}

bool SickScanApiClient::isVisualizationRunning()
{
    return visu_running.load();
}

void SickScanApiClient::startRecording()
{
    bool expected = false;
    if (!record_running.compare_exchange_strong(expected, true)) {
        return;
    }

    if (record_thread.joinable()) {
        record_thread.join();
    }

    if (nmea_record_flag) {
        record_thread = std::thread(&SickScanApiClient::recordPointCloudWithNMEA, this);
    } else {
        record_thread = std::thread(&SickScanApiClient::recordPointCloud, this);
    }

    std::cout << "Recording started" << std::endl;
}

void SickScanApiClient::stopRecording()
{
    bool was_running = record_running.exchange(false);

    if (record_thread.joinable() && record_thread.get_id() != std::this_thread::get_id()) {
        record_thread.join();
    }

    if (was_running) {
        std::cout << "Recording stopped" << std::endl;
    }
}

pcl::PointCloud<pcl::PointXYZ>::Ptr SickScanApiClient::readSharedCloud()
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr output_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    {
        std::lock_guard<std::mutex> lock(cloud_mutex);
        *output_cloud = *shared_cloud;
    }
    return output_cloud;
}

void SickScanApiClient::overWriteSharedCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud)
{
    std::lock_guard<std::mutex> lock(cloud_mutex);
    this->shared_cloud = cloud;
}

void SickScanApiClient::setMergerCandidateTimestampOverride(long long timestamp_ms)
{
    this->merger_candidate_timestamp_override_enabled = true;
    this->merger_candidate_timestamp_override_ms = timestamp_ms;
}

void SickScanApiClient::clearMergerCandidateTimestampOverride()
{
    this->merger_candidate_timestamp_override_enabled = false;
    this->merger_candidate_timestamp_override_ms = 0;
}

SickScanApiClient::ShipPoint SickScanApiClient::transformLocalPointToShip(
    const pcl::PointXYZ& point
) const
{
    const double cos_yaw = std::cos(merger_sensor_yaw_rad);
    const double sin_yaw = std::sin(merger_sensor_yaw_rad);

    double x_ship = merger_sensor_x + cos_yaw * point.x - sin_yaw * point.y;
    double y_ship = merger_sensor_y + sin_yaw * point.x + cos_yaw * point.y;

    return ShipPoint(x_ship, y_ship, point.z);
}

double SickScanApiClient::distance2D(
    const ShipPoint& a,
    const ShipPoint& b
)
{
    if (!a.valid || !b.valid) {
        return std::numeric_limits<double>::max();
    }

    double dx = a.x - b.x;
    double dy = a.y - b.y;

    return std::sqrt(dx * dx + dy * dy);
}

double SickScanApiClient::distanceFromRearCenter(
    const ShipPoint& point
)
{
    if (!point.valid) {
        return std::numeric_limits<double>::max();
    }

    double dx = point.x - rear_center_x;
    double dy = point.y - rear_center_y;

    return std::sqrt(dx * dx + dy * dy);
}

double SickScanApiClient::angleFromRearCenterDeg(
    const ShipPoint& point
)
{
    if (!point.valid) {
        return 0.0;
    }

    double dx = point.x - rear_center_x;
    double dy = point.y - rear_center_y;

    return std::atan2(dy, dx) * 180.0 / M_PI;
}

SickScanApiClient::ClusterSelectedPoints SickScanApiClient::selectSingleClusterPointsFromShipPoints(
    const std::vector<ShipPoint>& ship_points
) const
{
    ClusterSelectedPoints selected;

    if (ship_points.empty()) {
        return selected;
    }

    Eigen::Vector2d axis(1.0, 0.0);
    std::vector<Eigen::Vector2d> valid_points;
    valid_points.reserve(ship_points.size());

    for (const auto& p : ship_points) {
        if (p.valid) {
            valid_points.emplace_back(p.x, p.y);
        }
    }

    if (valid_points.empty()) {
        return selected;
    }

    if (valid_points.size() >= 2) {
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
    }

    double avg_z = 0.0;
    int z_count = 0;

    for (const auto& p : ship_points) {
        if (p.valid) {
            avg_z += p.z;
            z_count++;
        }
    }

    if (z_count > 0) {
        avg_z /= static_cast<double>(z_count);
    }

    const double projection_tie_tolerance_m = 0.05;

    double min_projection = std::numeric_limits<double>::max();
    double max_projection = -std::numeric_limits<double>::max();
    double best_closest_distance = std::numeric_limits<double>::max();

    for (const auto& p : ship_points) {
        if (!p.valid) {
            continue;
        }

        double projection = p.x * axis.x() + p.y * axis.y();

        if (!selected.left_point_ship.valid ||
            projection < min_projection - projection_tie_tolerance_m ||
            (std::abs(projection - min_projection) <= projection_tie_tolerance_m &&
             std::abs(p.z - avg_z) < std::abs(selected.left_point_ship.z - avg_z))) {
            min_projection = projection;
            selected.left_point_ship = p;
        }

        if (!selected.right_point_ship.valid ||
            projection > max_projection + projection_tie_tolerance_m ||
            (std::abs(projection - max_projection) <= projection_tie_tolerance_m &&
             std::abs(p.z - avg_z) < std::abs(selected.right_point_ship.z - avg_z))) {
            max_projection = projection;
            selected.right_point_ship = p;
        }

        double rear_distance = distanceFromRearCenter(p);

        if (!selected.closest_point_ship.valid ||
            rear_distance < best_closest_distance) {
            best_closest_distance = rear_distance;
            selected.closest_point_ship = p;
        }
    }

    selected.valid =
        selected.left_point_ship.valid &&
        selected.closest_point_ship.valid &&
        selected.right_point_ship.valid;

    return selected;
}

std::string SickScanApiClient::buildECWALFromSelectedShipPoints(
    const std::string& source_id,
    std::size_t cluster_point_count,
    const ShipPoint& left_point_ship,
    const ShipPoint& closest_point_ship,
    const ShipPoint& right_point_ship
)
{
    if (!left_point_ship.valid || !closest_point_ship.valid || !right_point_ship.valid) {
        return "";
    }

    double dist1 = distanceFromRearCenter(left_point_ship);
    double angle1 = angleFromRearCenterDeg(left_point_ship);

    double dist2 = distanceFromRearCenter(closest_point_ship);
    double angle2 = angleFromRearCenterDeg(closest_point_ship);

    double dist3 = distanceFromRearCenter(right_point_ship);
    double angle3 = angleFromRearCenterDeg(right_point_ship);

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


//###############################################--CLASSIFICATION LOGIC--######################################################//

void SickScanApiClient::detectClusters(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    std::vector<pcl::PointIndices>& cluster_indices,
    pcl::PointIndices::Ptr& ground_indices)
{
    cluster_indices.clear();

    if (ground_indices) {
        ground_indices->indices.clear();
    }

    if (!cloud || cloud->empty()) return;

    pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr squashed_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    std::vector<int> original_indices;

    const float min_exclusion_radius = 2.0f;
    const float min_exclusion_radius_sq = min_exclusion_radius * min_exclusion_radius;

    for (size_t i = 0; i < cloud->size(); ++i) {
        pcl::PointXYZ pt = cloud->points[i];

        if ((pt.x * pt.x + pt.y * pt.y) < min_exclusion_radius_sq) {
            continue;
        }

        original_indices.push_back(i);
        obstacle_cloud->push_back(pt);

        pt.z *= 0.02f;
        squashed_cloud->push_back(pt);
    }

    if (squashed_cloud->empty()) return;

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(squashed_cloud);

    std::vector<pcl::PointIndices> local_cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(0.80);
    ec.setMinClusterSize(10);
    ec.setMaxClusterSize(100000);
    ec.setSearchMethod(tree);
    ec.setInputCloud(squashed_cloud);
    ec.extract(local_cluster_indices);

    const float max_footprint_diagonal = 20.0f;
    const float min_linear_density = 3.0f;

    for (const auto& local_cluster : local_cluster_indices) {
        float min_x = 1e6, max_x = -1e6, min_y = 1e6, max_y = -1e6;

        for (int local_idx : local_cluster.indices) {
            const auto& pt = obstacle_cloud->points[local_idx];
            if (pt.x < min_x) min_x = pt.x;
            if (pt.x > max_x) max_x = pt.x;
            if (pt.y < min_y) min_y = pt.y;
            if (pt.y > max_y) max_y = pt.y;
        }

        float spread_x = max_x - min_x;
        float spread_y = max_y - min_y;

        float footprint_diagonal = std::sqrt(spread_x * spread_x + spread_y * spread_y);
        float safe_diagonal = std::max(footprint_diagonal, 0.1f);

        int num_points = local_cluster.indices.size();
        float linear_density = static_cast<float>(num_points) / safe_diagonal;

        if (footprint_diagonal <= max_footprint_diagonal && linear_density >= min_linear_density) {
            pcl::PointIndices global_cluster;

            for (int local_idx : local_cluster.indices) {
                global_cluster.indices.push_back(original_indices[local_idx]);
            }

            cluster_indices.push_back(global_cluster);
        }
    }
}


//##################################################--NMEA GENERATOR--####################################################//

std::string SickScanApiClient::buildECWALForCluster(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    const pcl::PointIndices& cluster_indices,
    double& centroid_x,
    double& centroid_y,
    double& centroid_z,
    double& centroid_distance
)
{
    centroid_x = 0.0;
    centroid_y = 0.0;
    centroid_z = 0.0;
    centroid_distance = 0.0;

    if (!cloud || cluster_indices.indices.empty()) return "";

    const std::size_t cluster_point_count = cluster_indices.indices.size();

    double max_angle = -std::numeric_limits<double>::max();
    double min_angle = std::numeric_limits<double>::max();
    double min_distance = std::numeric_limits<double>::max();

    bool have_left = false;
    bool have_right = false;
    bool have_closest = false;

    pcl::PointXYZ left_local;
    pcl::PointXYZ right_local;
    pcl::PointXYZ closest_local;

    int valid_count = 0;

    for (int idx : cluster_indices.indices) {
        if (idx < 0 || idx >= static_cast<int>(cloud->points.size())) {
            continue;
        }

        const pcl::PointXYZ& pt = cloud->points[idx];

        double x = pt.x;
        double y = pt.y;
        double z = pt.z;

        centroid_x += x;
        centroid_y += y;
        centroid_z += z;
        valid_count++;

        double distance = std::sqrt(x * x + y * y);
        double angle = std::atan2(y, x) * (180.0 / M_PI);

        if (!have_left || angle > max_angle) {
            max_angle = angle;
            left_local = pt;
            have_left = true;
        }

        if (!have_right || angle < min_angle) {
            min_angle = angle;
            right_local = pt;
            have_right = true;
        }

        if (!have_closest || distance < min_distance) {
            min_distance = distance;
            closest_local = pt;
            have_closest = true;
        }
    }

    if (valid_count <= 0 || !have_left || !have_right || !have_closest) {
        return "";
    }

    centroid_x /= static_cast<double>(valid_count);
    centroid_y /= static_cast<double>(valid_count);
    centroid_z /= static_cast<double>(valid_count);
    centroid_distance = std::sqrt(centroid_x * centroid_x + centroid_y * centroid_y);

    ShipPoint left_ship = transformLocalPointToShip(left_local);
    ShipPoint closest_ship = transformLocalPointToShip(closest_local);
    ShipPoint right_ship = transformLocalPointToShip(right_local);

    return buildECWALFromSelectedShipPoints(
        "0",
        cluster_point_count,
        left_ship,
        closest_ship,
        right_ship
    );
}

SickScanApiClient::ClusterFootprint SickScanApiClient::buildMergerClusterFootprint(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    const pcl::PointIndices& cluster_indices,
    double centroid_x,
    double centroid_y,
    double centroid_distance
)
{
    ClusterFootprint footprint;
    footprint.valid = false;
    footprint.cluster_point_count = cluster_indices.indices.size();

    footprint.centroid_x_ship = 0.0;
    footprint.centroid_y_ship = 0.0;
    footprint.distance_from_sensor = centroid_distance;

    footprint.aabb_min_x = std::numeric_limits<double>::max();
    footprint.aabb_max_x = -std::numeric_limits<double>::max();
    footprint.aabb_min_y = std::numeric_limits<double>::max();
    footprint.aabb_max_y = -std::numeric_limits<double>::max();
    footprint.aabb_area = 0.0;

    footprint.obb_center_x = 0.0;
    footprint.obb_center_y = 0.0;
    footprint.axis_x = 1.0;
    footprint.axis_y = 0.0;
    footprint.length = 0.0;
    footprint.width = 0.0;

    if (!cloud || cluster_indices.indices.empty()) {
        return footprint;
    }

    double sum_x_ship = 0.0;
    double sum_y_ship = 0.0;
    int valid_count = 0;

    double max_angle = -std::numeric_limits<double>::max();
    double min_angle = std::numeric_limits<double>::max();
    double min_local_distance = std::numeric_limits<double>::max();

    bool have_left = false;
    bool have_right = false;
    bool have_closest = false;

    ShipPoint left_ship;
    ShipPoint right_ship;
    ShipPoint closest_ship;

    footprint.ship_points.reserve(cluster_indices.indices.size());

    for (int idx : cluster_indices.indices) {
        if (idx < 0 || idx >= static_cast<int>(cloud->points.size())) {
            continue;
        }

        const pcl::PointXYZ& pt = cloud->points[idx];
        ShipPoint ship_point = transformLocalPointToShip(pt);

        if (!ship_point.valid) {
            continue;
        }

        footprint.ship_points.push_back(ship_point);

        sum_x_ship += ship_point.x;
        sum_y_ship += ship_point.y;
        valid_count++;

        if (ship_point.x < footprint.aabb_min_x) footprint.aabb_min_x = ship_point.x;
        if (ship_point.x > footprint.aabb_max_x) footprint.aabb_max_x = ship_point.x;
        if (ship_point.y < footprint.aabb_min_y) footprint.aabb_min_y = ship_point.y;
        if (ship_point.y > footprint.aabb_max_y) footprint.aabb_max_y = ship_point.y;

        double local_distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);
        double local_angle = std::atan2(pt.y, pt.x) * (180.0 / M_PI);

        if (!have_left || local_angle > max_angle) {
            max_angle = local_angle;
            left_ship = ship_point;
            have_left = true;
        }

        if (!have_right || local_angle < min_angle) {
            min_angle = local_angle;
            right_ship = ship_point;
            have_right = true;
        }

        if (!have_closest || local_distance < min_local_distance) {
            min_local_distance = local_distance;
            closest_ship = ship_point;
            have_closest = true;
        }
    }

    if (valid_count <= 0) {
        return footprint;
    }

    footprint.centroid_x_ship = sum_x_ship / static_cast<double>(valid_count);
    footprint.centroid_y_ship = sum_y_ship / static_cast<double>(valid_count);

    double aabb_w = std::max(0.0, footprint.aabb_max_x - footprint.aabb_min_x);
    double aabb_h = std::max(0.0, footprint.aabb_max_y - footprint.aabb_min_y);
    footprint.aabb_area = std::max(aabb_w, 0.05) * std::max(aabb_h, 0.05);

    footprint.selected_points.valid = have_left && have_closest && have_right;
    footprint.selected_points.left_point_ship = left_ship;
    footprint.selected_points.closest_point_ship = closest_ship;
    footprint.selected_points.right_point_ship = right_ship;

    const double mean_x = footprint.centroid_x_ship;
    const double mean_y = footprint.centroid_y_ship;

    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();

    if (valid_count >= 2) {
        for (const auto& ship_point : footprint.ship_points) {
            double dx = ship_point.x - mean_x;
            double dy = ship_point.y - mean_y;

            cov(0, 0) += dx * dx;
            cov(0, 1) += dx * dy;
            cov(1, 0) += dx * dy;
            cov(1, 1) += dy * dy;
        }

        cov /= static_cast<double>(valid_count);
    }

    Eigen::Vector2d axis(1.0, 0.0);

    if (valid_count >= 2) {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);

        if (solver.info() == Eigen::Success) {
            axis = solver.eigenvectors().col(1);

            if (axis.norm() > 1e-9) {
                axis.normalize();
            } else {
                axis = Eigen::Vector2d(1.0, 0.0);
            }
        }
    }

    Eigen::Vector2d perp(-axis.y(), axis.x());

    double min_s = std::numeric_limits<double>::max();
    double max_s = -std::numeric_limits<double>::max();
    double min_t = std::numeric_limits<double>::max();
    double max_t = -std::numeric_limits<double>::max();

    for (const auto& ship_point : footprint.ship_points) {
        double s = ship_point.x * axis.x() + ship_point.y * axis.y();
        double t = ship_point.x * perp.x() + ship_point.y * perp.y();

        if (s < min_s) min_s = s;
        if (s > max_s) max_s = s;
        if (t < min_t) min_t = t;
        if (t > max_t) max_t = t;
    }

    footprint.axis_x = axis.x();
    footprint.axis_y = axis.y();
    footprint.length = std::max(0.0, max_s - min_s);
    footprint.width = std::max(0.0, max_t - min_t);

    double center_s = 0.5 * (min_s + max_s);
    double center_t = 0.5 * (min_t + max_t);

    footprint.obb_center_x = center_s * axis.x() + center_t * perp.x();
    footprint.obb_center_y = center_s * axis.y() + center_t * perp.y();

    footprint.valid = true;
    return footprint;
}

void SickScanApiClient::transmitFinalNMEADirect(const std::string& nmea_msg)
{
    static int udp_socket = -1;
    static struct sockaddr_in udp_dest_addr;
    static bool socket_initialized = false;

    if (!socket_initialized) {
        udp_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

        if (udp_socket >= 0) {
            udp_dest_addr.sin_family = AF_INET;
            udp_dest_addr.sin_port = htons(12348);
            inet_pton(AF_INET, "127.0.0.1", &udp_dest_addr.sin_addr);
            socket_initialized = true;
        } else {
            std::cerr << "Error: Failed to create UDP socket for NMEA!" << std::endl;
        }
    }

    if (socket_initialized && udp_socket >= 0) {
        sendto(
            udp_socket,
            nmea_msg.c_str(),
            nmea_msg.length(),
            0,
            (struct sockaddr*)&udp_dest_addr,
            sizeof(udp_dest_addr)
        );
    }
}

bool SickScanApiClient::ensureMergerCandidateTcpConnected()
{
    if (merger_candidate_tcp_socket >= 0) {
        return true;
    }

    int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock < 0) {
        std::cerr << "Error: Failed to create TCP socket for merger candidate output: "
                  << std::strerror(errno) << std::endl;
        return false;
    }

    int one = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(merger_candidate_tcp_port);

    if (inet_pton(AF_INET, merger_candidate_tcp_host, &addr.sin_addr) != 1) {
        std::cerr << "Error: Invalid merger candidate TCP host address: "
                  << merger_candidate_tcp_host << std::endl;
        close(sock);
        return false;
    }

    if (::connect(sock, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "Warning: Could not connect to merger candidate TCP server "
                  << merger_candidate_tcp_host << ":" << merger_candidate_tcp_port
                  << " (" << std::strerror(errno) << ")" << std::endl;
        close(sock);
        return false;
    }

    merger_candidate_tcp_socket = sock;
    return true;
}

void SickScanApiClient::closeMergerCandidateTcp()
{
    if (merger_candidate_tcp_socket >= 0) {
        close(merger_candidate_tcp_socket);
        merger_candidate_tcp_socket = -1;
    }
}

bool SickScanApiClient::sendAllToMergerCandidateTcp(
    const void* data,
    std::size_t byte_count
)
{
    if (byte_count == 0) {
        return true;
    }

    if (data == nullptr) {
        return false;
    }

    if (merger_candidate_tcp_socket < 0) {
        return false;
    }

    const uint8_t* cursor = static_cast<const uint8_t*>(data);
    std::size_t total_sent = 0;

    while (total_sent < byte_count) {
        ssize_t sent = send(
            merger_candidate_tcp_socket,
            cursor + total_sent,
            byte_count - total_sent,
            safeSendFlags()
        );

        if (sent > 0) {
            total_sent += static_cast<std::size_t>(sent);
            continue;
        }

        if (sent < 0 && errno == EINTR) {
            continue;
        }

        std::cerr << "Warning: Failed while sending CAND TCP frame: "
                  << std::strerror(errno) << std::endl;
        return false;
    }

    return true;
}

bool SickScanApiClient::sendLengthPrefixedCandidateToMerger(
    const std::string& candidate_message
)
{
    if (candidate_message.empty()) {
        return false;
    }

    if (candidate_message.size() > max_tcp_candidate_frame_bytes) {
        std::cerr << "Warning: CAND message too large for configured TCP frame limit: "
                  << candidate_message.size() << " bytes, limit "
                  << max_tcp_candidate_frame_bytes << " bytes. Candidate dropped." << std::endl;
        return false;
    }

    if (candidate_message.size() > static_cast<std::size_t>(std::numeric_limits<uint32_t>::max())) {
        std::cerr << "Warning: CAND message exceeds uint32 length prefix limit. Candidate dropped." << std::endl;
        return false;
    }

    uint32_t body_len = static_cast<uint32_t>(candidate_message.size());
    uint32_t body_len_network = htonl(body_len);

    for (int attempt = 0; attempt < 2; ++attempt) {
        if (!ensureMergerCandidateTcpConnected()) {
            return false;
        }

        bool ok =
            sendAllToMergerCandidateTcp(&body_len_network, sizeof(body_len_network)) &&
            sendAllToMergerCandidateTcp(candidate_message.data(), candidate_message.size());

        if (ok) {
            return true;
        }

        closeMergerCandidateTcp();
    }

    return false;
}

void SickScanApiClient::transmitCandidateToMerger(
    const std::string& nmea_msg,
    const ClusterFootprint& footprint
)
{
    if (!merger_candidate_mode) return;
    if (!footprint.valid) return;
    if (!footprint.selected_points.valid) return;

    long long timestamp_ms = 0;

    if (merger_candidate_timestamp_override_enabled) {
        timestamp_ms = merger_candidate_timestamp_override_ms;
    } else {
        timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()
        ).count();
    }

    std::vector<ShipPoint> transmit_points = reduceCandidateShipPointsForUdp(
        footprint.ship_points,
        footprint.selected_points
    );

    std::string point_blob = encodeShipPointBlob(transmit_points);
    std::string clean_nmea = sanitizeNmeaForCandidate(nmea_msg);

    const ShipPoint& left = footprint.selected_points.left_point_ship;
    const ShipPoint& closest = footprint.selected_points.closest_point_ship;
    const ShipPoint& right = footprint.selected_points.right_point_ship;

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3);
    oss << "CAND|"
        << merger_sensor_ip << "|"
        << timestamp_ms << "|"
        << footprint.centroid_x_ship << "|"
        << footprint.centroid_y_ship << "|"
        << footprint.distance_from_sensor << "|"
        << footprint.aabb_min_x << "|"
        << footprint.aabb_max_x << "|"
        << footprint.aabb_min_y << "|"
        << footprint.aabb_max_y << "|"
        << footprint.aabb_area << "|"
        << footprint.obb_center_x << "|"
        << footprint.obb_center_y << "|"
        << footprint.axis_x << "|"
        << footprint.axis_y << "|"
        << footprint.length << "|"
        << footprint.width << "|"
        << footprint.cluster_point_count << "|"
        << left.x << "|"
        << left.y << "|"
        << left.z << "|"
        << closest.x << "|"
        << closest.y << "|"
        << closest.z << "|"
        << right.x << "|"
        << right.y << "|"
        << right.z << "|"
        << point_blob << "|"
        << clean_nmea;

    sendLengthPrefixedCandidateToMerger(oss.str());
}

void SickScanApiClient::generate_and_transmit_NMEA_for_cluster(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    const pcl::PointIndices& cluster_indices)
{
    if (!cloud || cluster_indices.indices.empty()) return;

    double centroid_x = 0.0;
    double centroid_y = 0.0;
    double centroid_z = 0.0;
    double centroid_distance = 0.0;

    std::string nmea_msg = buildECWALForCluster(
        cloud,
        cluster_indices,
        centroid_x,
        centroid_y,
        centroid_z,
        centroid_distance
    );

    if (nmea_msg.empty()) return;

    if (merger_candidate_mode) {
        ClusterFootprint footprint = buildMergerClusterFootprint(
            cloud,
            cluster_indices,
            centroid_x,
            centroid_y,
            centroid_distance
        );

        transmitCandidateToMerger(nmea_msg, footprint);
    } else {
        transmitFinalNMEADirect(nmea_msg);
    }
}


//###############################################--VISUALIZATION--####################################################//

void SickScanApiClient::visualizePointCloud()
{
    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("LiDAR Live Visualizer"));
    viewer->setBackgroundColor(0, 0, 0);
    viewer->addCoordinateSystem(1.0);
    viewer->initCameraParameters();

    std::vector<TrackedCluster> previous_clusters;
    int next_color_idx = 0;

    while (!viewer->wasStopped() && visu_running)
    {
        viewer->removeAllPointClouds();
        viewer->removeAllShapes();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        {
            std::lock_guard<std::mutex> lock(cloud_mutex);
            *cloud = *shared_cloud;
        }

        if (cloud->empty()) {
            viewer->spinOnce(100);
            continue;
        }

        processClustersForFrame(
            *this,
            viewer,
            cloud,
            previous_clusters,
            next_color_idx,
            draw_bounding_box_flag,
            true,
            "--- Live Frame Clusters ---",
            "---------------------------",
            "colored_cloud"
        );

        viewer->spinOnce(100);
    }

    visu_running = false;
    viewer->close();
}

void SickScanApiClient::playbackFromPCD(const std::string& folder)
{
    std::vector<std::pair<int, std::string>> indexed_files;
    std::regex re("pc_(\\d+)_\\d+\\.pcd$");

    for (const auto& entry : fs::directory_iterator(folder)) {
        if (entry.path().extension() == ".pcd") {
            std::string fname = entry.path().filename().string();
            std::smatch match;

            if (std::regex_match(fname, match, re)) {
                int idx = std::stoi(match[1]);
                indexed_files.emplace_back(idx, entry.path().string());
            }
        }
    }

    std::sort(indexed_files.begin(), indexed_files.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });

    if (indexed_files.empty()) return;

    int current_frame = 0;
    bool is_paused = false;
    const int total_frames = static_cast<int>(indexed_files.size());

    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("LiDAR Playback"));
    viewer->setBackgroundColor(0, 0, 0);
    viewer->addCoordinateSystem(1.0);
    viewer->initCameraParameters();

    viewer->registerKeyboardCallback([&](const pcl::visualization::KeyboardEvent& event) {
        if (event.keyUp()) {
            if (event.getKeySym() == "space") {
                is_paused = !is_paused;
            } else if (event.getKeySym() == "Right") {
                int jump = std::max(1, total_frames / 20);
                current_frame = std::min(current_frame + jump, total_frames - 1);
            } else if (event.getKeySym() == "Left") {
                int jump = std::max(1, total_frames / 20);
                current_frame = std::max(current_frame - jump, 0);
            }
        }
    });

    std::vector<TrackedCluster> previous_clusters;
    int next_color_idx = 0;

    auto last_frame_time = std::chrono::steady_clock::now();

    while (!viewer->wasStopped()) {
        viewer->removeAllPointClouds();
        viewer->removeAllShapes();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

        if (current_frame < total_frames) {
            const auto& [idx, path] = indexed_files[current_frame];
            pcl::io::loadPCDFile(path, *cloud);
        }

        if (cloud->empty()) {
            viewer->spinOnce(100);
            continue;
        }

        processClustersForFrame(
            *this,
            viewer,
            cloud,
            previous_clusters,
            next_color_idx,
            draw_bounding_box_flag,
            false,
            "--- Playback Frame Clusters ---",
            "-------------------------------",
            "colored_cloud"
        );

        renderProgressText(
            viewer,
            current_frame,
            total_frames,
            is_paused,
            current_frame >= total_frames - 1,
            ""
        );

        viewer->spinOnce(50);

        if (!is_paused && current_frame < total_frames - 1) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_frame_time).count();

            if (elapsed < 250) {
                std::this_thread::sleep_for(std::chrono::milliseconds(250 - elapsed));
            }

            last_frame_time = std::chrono::steady_clock::now();
            current_frame++;
        }
    }

    viewer->close();
}

void SickScanApiClient::playbackMergerFromPCD(
    const std::string& folder,
    const std::string& sync_session_id
)
{
    std::vector<PlaybackFrameInfo> indexed_files = loadPlaybackFrames(folder);

    if (indexed_files.empty()) {
        return;
    }

    const int total_frames = static_cast<int>(indexed_files.size());
    const int process_pid = static_cast<int>(getpid());

    bool is_master = false;
    PlaybackSyncState start_state = joinPlaybackSyncSession(sync_session_id, process_pid, is_master);

    int current_frame_number = std::max(0, start_state.frame);
    bool is_paused = start_state.paused;
    long long local_command_seq = start_state.command_seq;

    int current_vector_position = findPlaybackVectorPositionForFrame(indexed_files, current_frame_number);

    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("LiDAR Playback Merger"));
    viewer->setBackgroundColor(0, 0, 0);
    viewer->addCoordinateSystem(1.0);
    viewer->initCameraParameters();

    viewer->registerKeyboardCallback([&](const pcl::visualization::KeyboardEvent& event) {
        if (event.keyUp()) {
            PlaybackSyncState latest_state = readPlaybackSyncState(sync_session_id);
            int base_frame = latest_state.valid ? latest_state.frame : current_frame_number;
            int jump = std::max(1, total_frames / 20);

            if (event.getKeySym() == "space") {
                broadcastPlaybackSyncCommand(sync_session_id, "TOGGLE_PAUSE", base_frame);
            } else if (event.getKeySym() == "Right") {
                int target_frame = std::min(base_frame + jump, indexed_files.back().frame_index);
                broadcastPlaybackSyncCommand(sync_session_id, "SEEK", target_frame);
            } else if (event.getKeySym() == "Left") {
                int target_frame = std::max(base_frame - jump, indexed_files.front().frame_index);
                broadcastPlaybackSyncCommand(sync_session_id, "SEEK", target_frame);
            }
        }
    });

    std::vector<TrackedCluster> previous_clusters;
    int next_color_idx = 0;

    auto last_frame_time = std::chrono::steady_clock::now();

    while (!viewer->wasStopped()) {
        PlaybackSyncState state = readPlaybackSyncState(sync_session_id);

        if (!state.valid || isPlaybackSyncStateStale(state)) {
            is_master = true;
            updatePlaybackSyncMasterState(
                sync_session_id,
                process_pid,
                current_frame_number,
                is_paused,
                local_command_seq
            );
            state = readPlaybackSyncState(sync_session_id);
        } else {
            is_master = (state.master_pid == process_pid);
        }

        if (state.valid && state.command_seq > local_command_seq) {
            if (state.command == "TOGGLE_PAUSE") {
                is_paused = !is_paused;
            } else if (state.command == "SEEK") {
                current_frame_number = std::max(indexed_files.front().frame_index,
                                                std::min(state.command_frame, indexed_files.back().frame_index));
                current_vector_position = findPlaybackVectorPositionForFrame(indexed_files, current_frame_number);
                previous_clusters.clear();
            }

            local_command_seq = state.command_seq;
        }

        if (!is_master && state.valid) {
            is_paused = state.paused;

            if (state.frame != current_frame_number) {
                current_frame_number = std::max(indexed_files.front().frame_index,
                                                std::min(state.frame, indexed_files.back().frame_index));
                current_vector_position = findPlaybackVectorPositionForFrame(indexed_files, current_frame_number);
            }
        }

        if (current_vector_position < 0) current_vector_position = 0;
        if (current_vector_position >= total_frames) current_vector_position = total_frames - 1;

        current_frame_number = indexed_files[current_vector_position].frame_index;

        if (is_master) {
            updatePlaybackSyncMasterState(
                sync_session_id,
                process_pid,
                current_frame_number,
                is_paused,
                local_command_seq
            );
        }

        viewer->removeAllPointClouds();
        viewer->removeAllShapes();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

        const PlaybackFrameInfo& frame_info = indexed_files[current_vector_position];
        pcl::io::loadPCDFile(frame_info.path, *cloud);

        if (cloud->empty()) {
            viewer->spinOnce(100);
            continue;
        }

        setMergerCandidateTimestampOverride(static_cast<long long>(frame_info.frame_index) * 250LL);

        processClustersForFrame(
            *this,
            viewer,
            cloud,
            previous_clusters,
            next_color_idx,
            draw_bounding_box_flag,
            false,
            "--- Playback Merger Frame Clusters ---",
            "--------------------------------------",
            "colored_cloud"
        );

        clearMergerCandidateTimestampOverride();

        renderProgressText(
            viewer,
            current_vector_position,
            total_frames,
            is_paused,
            current_vector_position >= total_frames - 1,
            " Frame: " + std::to_string(current_frame_number)
        );

        viewer->spinOnce(50);

        if (!is_paused && current_vector_position < total_frames - 1) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_frame_time).count();

            if (elapsed < 250) {
                std::this_thread::sleep_for(std::chrono::milliseconds(250 - elapsed));
            }

            last_frame_time = std::chrono::steady_clock::now();

            if (is_master) {
                current_vector_position++;
                current_frame_number = indexed_files[current_vector_position].frame_index;

                updatePlaybackSyncMasterState(
                    sync_session_id,
                    process_pid,
                    current_frame_number,
                    is_paused,
                    local_command_seq
                );
            }
        }
    }

    clearMergerCandidateTimestampOverride();
    viewer->close();
}


//###############################################--DATA RECORDING--######################################################//

void SickScanApiClient::recordPointCloud()
{
    auto start_record = std::chrono::high_resolution_clock::now();
    int file_counter = 0;

    while (record_running) {
        auto start_it = std::chrono::high_resolution_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(start_it - start_record);

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = readSharedCloud();

        std::string filename = "pc_" + std::to_string(file_counter++) + "_" + std::to_string(elapsed.count()) + ".pcd";
        pcl::io::savePCDFileASCII(record_path + "/" + filename, *cloud);

        auto end_it = std::chrono::high_resolution_clock::now();
        auto elapsed_it = std::chrono::duration_cast<std::chrono::milliseconds>(end_it - start_it);
        auto iteration_freq = static_cast<int>(1 / record_frequency * 1000);

        if (elapsed_it.count() < iteration_freq) {
            std::this_thread::sleep_for(std::chrono::milliseconds(iteration_freq - elapsed_it.count()));
        }
    }
}

void SickScanApiClient::recordPointCloudWithNMEA()
{
    NmeaLogger nmea_logger(10110);
    nmea_logger.startListeningThread();
    auto start_record = std::chrono::high_resolution_clock::now();

    std::ofstream nmea_file;
    nmea_file.open(record_path + "/nmea.csv");

    auto timestamp_recording_start = std::chrono::duration_cast<std::chrono::milliseconds>(
        start_record.time_since_epoch()
    ).count();

    nmea_file << "timestamp_recording_start:;" << timestamp_recording_start << std::endl;
    nmea_file << "filename;time stamp point cloud;time stamp NMEA ;NMEA string;" << std::endl;

    int file_counter = 0;

    while (record_running) {
        auto start_it = std::chrono::high_resolution_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(start_it - start_record);

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = readSharedCloud();

        std::string filename = "pc_" + std::to_string(file_counter++) + "_" + std::to_string(elapsed.count()) + ".pcd";
        pcl::io::savePCDFileASCII(record_path + "/" + filename, *cloud);

        auto nmea_msgs = nmea_logger.readNmeaMsg();

        nmea_file << filename << ";" << cloud->header.stamp - timestamp_recording_start;
        nmea_file << ";" << nmea_msgs.time_received_GPGGA - timestamp_recording_start << ";" << nmea_msgs.str_GPGGA;
        nmea_file << ";;" << nmea_msgs.time_received_GPVTG - timestamp_recording_start << ";" << nmea_msgs.str_GPVTG;
        nmea_file << ";;" << nmea_msgs.time_received_HEHDT - timestamp_recording_start << ";" << nmea_msgs.str_HEHDT;
        nmea_file << ";;" << nmea_msgs.time_received_EIROT - timestamp_recording_start << ";" << nmea_msgs.str_EIROT;
        nmea_file << std::endl;

        auto end_it = std::chrono::high_resolution_clock::now();
        auto elapsed_it = std::chrono::duration_cast<std::chrono::milliseconds>(end_it - start_it);
        auto iteration_freq = static_cast<int>(1 / record_frequency * 1000);

        if (elapsed_it.count() < iteration_freq) {
            std::this_thread::sleep_for(std::chrono::milliseconds(iteration_freq - elapsed_it.count()));
        }
    }

    nmea_file.close();
}

void SickScanApiClient::sickPointCloudMsgCallback(SickScanApiHandle apiHandle, const SickScanPointCloudMsg *msg)
{
    SickScanApiClient* target_client = findSickApiClientForCallback(apiHandle);

    if (target_client == nullptr || msg == nullptr) {
        return;
    }

    if (msg->width <= 0 || msg->height <= 0) {
        return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    cloud->width = msg->width;
    cloud->height = msg->height;
    cloud->is_dense = msg->is_dense;
    cloud->points.resize(cloud->width * cloud->height);

    auto unix_timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()
    ).count();

    cloud->header.stamp = unix_timestamp;

    std::vector<std::vector<float>> points = SickScanApiClient::sickScanCartesianPointCloudMsgToXYZ(msg);

    if (points.size() < 3 ||
        points[0].size() < cloud->points.size() ||
        points[1].size() < cloud->points.size() ||
        points[2].size() < cloud->points.size()) {
        return;
    }

    for (int i = 0; i < static_cast<int>(cloud->width * cloud->height); i++) {
        cloud->points[i].x = points[0][i];
        cloud->points[i].y = points[1][i];
        cloud->points[i].z = points[2][i];
    }

    target_client->overWriteSharedCloud(cloud);
}

std::vector<std::vector<float>> SickScanApiClient::sickScanCartesianPointCloudMsgToXYZ(const SickScanPointCloudMsg *msg)
{
    std::vector<std::vector<float>> output;

    if (msg == nullptr || msg->width <= 0 || msg->height <= 0) {
        return output;
    }

    int num_fields = msg->fields.size;
    SickScanPointFieldMsg *msg_fields_buffer = msg->fields.buffer;

    if (msg_fields_buffer == nullptr || num_fields <= 0) {
        return output;
    }

    int field_offset_x = -1;
    int field_offset_y = -1;
    int field_offset_z = -1;

    for (int i = 0; i < num_fields; i++) {
        if (strcmp(msg_fields_buffer[i].name, "x") == 0) {
            field_offset_x = msg_fields_buffer[i].offset;
        } else if (strcmp(msg_fields_buffer[i].name, "y") == 0) {
            field_offset_y = msg_fields_buffer[i].offset;
        } else if (strcmp(msg_fields_buffer[i].name, "z") == 0) {
            field_offset_z = msg_fields_buffer[i].offset;
        }
    }

    if (field_offset_x < 0 || field_offset_y < 0 || field_offset_z < 0) {
        return output;
    }

    if (msg->point_step <= 0 || msg->row_step <= 0) {
        return output;
    }

    int cloud_data_buffer_len = msg->row_step * msg->height;

    if (cloud_data_buffer_len <= 0 || msg->data.buffer == nullptr) {
        return output;
    }

    std::vector<uint8_t> cloud_data_buffer(cloud_data_buffer_len);

    for (int i = 0; i < cloud_data_buffer_len; i++) {
        cloud_data_buffer[i] = msg->data.buffer[i];
    }

    const int point_count = msg->width * msg->height;

    std::vector<float> points_x(point_count, 0.0f);
    std::vector<float> points_y(point_count, 0.0f);
    std::vector<float> points_z(point_count, 0.0f);

    int point_idx = 0;

    for (int row_idx = 0; row_idx < msg->height; row_idx++) {
        for (int col_idx = 0; col_idx < msg->width; col_idx++) {
            int cloud_data_idx = row_idx * msg->row_step + col_idx * msg->point_step;

            int x_idx = cloud_data_idx + field_offset_x;
            int y_idx = cloud_data_idx + field_offset_y;
            int z_idx = cloud_data_idx + field_offset_z;

            if (x_idx >= 0 && x_idx + static_cast<int>(sizeof(float)) <= cloud_data_buffer_len) {
                std::memcpy(&points_x[point_idx], &cloud_data_buffer[x_idx], sizeof(float));
            }

            if (y_idx >= 0 && y_idx + static_cast<int>(sizeof(float)) <= cloud_data_buffer_len) {
                std::memcpy(&points_y[point_idx], &cloud_data_buffer[y_idx], sizeof(float));
            }

            if (z_idx >= 0 && z_idx + static_cast<int>(sizeof(float)) <= cloud_data_buffer_len) {
                std::memcpy(&points_z[point_idx], &cloud_data_buffer[z_idx], sizeof(float));
            }

            point_idx++;
        }
    }

    output.push_back(points_x);
    output.push_back(points_y);
    output.push_back(points_z);

    return output;
}