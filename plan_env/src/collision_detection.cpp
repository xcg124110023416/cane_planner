#include <plan_env/collision_detection.h>
#include <plan_env/sdf_map.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace fast_planner;

namespace cane_planner
{
    namespace
    {
        bool projectedCellBlocked(size_t address, const std::vector<uint8_t>& inflated,
            const std::vector<uint8_t>& known, bool require_known)
        {
            return inflated[address] || (require_known && !known[address]);
        }
    }

    CollisionDetection::~CollisionDetection()
    {
    }

    void CollisionDetection::init(ros::NodeHandle &nh, bool occupancy_only, bool use_local_inflated_map)
    {
        ++map_generation_;
        node_ = nh;
        occupancy_only_ = occupancy_only;
        use_local_inflated_map_ = use_local_inflated_map;
        node_.param("Collision/margin", margin_, -1.0);//当机器人与障碍物之间的距离小于 margin_ 时，认为有碰撞风险。
        node_.param("Collision/SliceHeight", slice_height_, -1.0);//它指定了要在哪个高度平面上进行碰撞检测。
        node_.param("Collision/use_static_global_map", use_static_global_map_, false);
        node_.param("Collision/use_static_global_esdf", use_static_global_esdf_, false);
        if (occupancy_only_ && !use_local_inflated_map_ && (!use_static_global_map_ || use_static_global_esdf_))
            throw std::invalid_argument("Planner 3 without ESDF requires an inflated occupancy map");
        node_.param<std::string>("Collision/static_map_pcd", static_map_pcd_, "");
        node_.param("Collision/static_map_min_height", static_map_min_height_, 0.6);
        node_.param("Collision/static_map_max_height", static_map_max_height_, 2.0);
        node_.param("Collision/static_map_inflation", static_map_inflation_, 0.25);
        node_.param("Collision/static_map_min_points_per_cell", static_map_min_points_per_cell_, 2);
        node_.param("Collision/static_map_min_component_cells", static_map_min_component_cells_, 6);
        node_.param("Collision/static_require_known_region", static_require_known_region_, true);
        node_.param("Collision/static_known_use_enclosed_region", static_known_use_enclosed_region_, true);
        node_.param("Collision/static_known_min_height", static_known_min_height_, -0.25);
        node_.param("Collision/static_known_max_height", static_known_max_height_, 0.35);
        node_.param("Collision/static_known_inflation", static_known_inflation_, 0.55);
        node_.param("Collision/static_known_boundary_inflation", static_known_boundary_inflation_, 0.35);
        node_.param("Collision/global_esdf_min_height", global_esdf_min_height_, 0.2);
        node_.param("Collision/global_esdf_max_height", global_esdf_max_height_, 2.0);
        node_.param("Collision/global_esdf_query_min_height", global_esdf_query_min_height_, 0.2);
        node_.param("Collision/global_esdf_query_max_height", global_esdf_query_max_height_, 1.8);
        node_.param("Collision/global_esdf_query_step", global_esdf_query_step_, 0.3);
        node_.param("Collision/global_esdf_inflation", global_esdf_inflation_, 0.2);
        node_.param("Collision/global_esdf_safe_distance", global_esdf_safe_distance_, 0.15);
        node_.param("Collision/global_esdf_min_points_per_cell", global_esdf_min_points_per_cell_, 1);
        node_.param("Collision/global_esdf_visualization_height", global_esdf_visualization_height_, 0.2);
        node_.param("Collision/global_esdf_visualization_stride", global_esdf_visualization_stride_, 2);
        node_.param("Collision/publish_static_map_debug", publish_static_map_debug_, true);
        node_.param<std::string>("Collision/static_map_frame", static_map_frame_, "world");
        if (use_static_global_map_ && publish_static_map_debug_)
        {
            static_map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/static_global_map", 1, true);
            static_map_occupied_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/static_global_occupied", 1, true);
            static_map_inflated_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/static_global_inflated", 1, true);
            static_map_known_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/static_global_known", 1, true);
            if (!occupancy_only_)
                static_map_distance_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/static_global_distance", 1, true);
        }
        if (use_static_global_esdf_ && publish_static_map_debug_)
        {
            global_esdf_occupied_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/global_static_occupied", 1, true);
            global_esdf_slice_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/sdf_map/global_static_esdf_slice", 1, true);
        }
        
        cout << "Collision Detection[18]:margin:" << margin_ << endl;
        cout << "Collision Detection[18]:SliceHeight:" << slice_height_ << endl;
    }
    void CollisionDetection::setMap(shared_ptr<SDFMap> &map)
    {
        ++map_generation_;
        this->sdf_map_ = map;
        resolution_inv_ = 1 / sdf_map_->getResolution();
        static_map_resolution_ = sdf_map_->getResolution();
        static_map_inv_resolution_ = 1.0 / static_map_resolution_;
        if (use_static_global_esdf_)
        {
            loadStaticGlobalESDF();
        }
        else if (use_static_global_map_)
        {
            loadStaticGlobalMap();
        }
        if (occupancy_only_ && !use_local_inflated_map_ && !static_global_map_ready_)
            throw std::runtime_error("Planner 3 without ESDF could not load the static occupancy map");
    }

    int CollisionDetection::staticToAddress(const Eigen::Vector2i &id) const
    {
        return id(0) * static_size_(1) + id(1);
    }

    bool CollisionDetection::isInStaticMap(const Eigen::Vector2i &id) const
    {
        return id(0) >= 0 && id(1) >= 0 && id(0) < static_size_(0) && id(1) < static_size_(1);
    }

    Eigen::Vector2i CollisionDetection::staticPosToIndex(const Eigen::Vector2d &pos) const
    {
        Eigen::Vector2i id;
        id(0) = floor((pos(0) - static_origin_(0)) * static_map_inv_resolution_);
        id(1) = floor((pos(1) - static_origin_(1)) * static_map_inv_resolution_);
        return id;
    }

    int CollisionDetection::globalToAddress(const Eigen::Vector3i &id) const
    {
        return id(0) * global_esdf_size_(1) * global_esdf_size_(2) + id(1) * global_esdf_size_(2) + id(2);
    }

    bool CollisionDetection::isInGlobalESDF(const Eigen::Vector3i &id) const
    {
        return id(0) >= 0 && id(1) >= 0 && id(2) >= 0 &&
               id(0) < global_esdf_size_(0) && id(1) < global_esdf_size_(1) && id(2) < global_esdf_size_(2);
    }

    Eigen::Vector3i CollisionDetection::globalPosToIndex(const Eigen::Vector3d &pos) const
    {
        Eigen::Vector3i id;
        id(0) = floor((pos(0) - global_esdf_origin_(0)) * global_esdf_inv_resolution_);
        id(1) = floor((pos(1) - global_esdf_origin_(1)) * global_esdf_inv_resolution_);
        id(2) = floor((pos(2) - global_esdf_origin_(2)) * global_esdf_inv_resolution_);
        return id;
    }

    void CollisionDetection::loadStaticGlobalESDF()
    {
        static_global_esdf_ready_ = false;
        if (static_map_pcd_.empty())
        {
            ROS_WARN("[Collision] Static global ESDF requested but Collision/static_map_pcd is empty.");
            return;
        }

        Eigen::Vector3d map_origin_3d, map_size_3d;
        sdf_map_->getRegion(map_origin_3d, map_size_3d);
        global_esdf_resolution_ = sdf_map_->getResolution();
        global_esdf_inv_resolution_ = 1.0 / global_esdf_resolution_;
        global_esdf_origin_ = map_origin_3d;
        for (int i = 0; i < 3; ++i)
            global_esdf_size_(i) = std::max(1, static_cast<int>(std::ceil(map_size_3d(i) * global_esdf_inv_resolution_)));

        const int buffer_size = global_esdf_size_(0) * global_esdf_size_(1) * global_esdf_size_(2);
        global_esdf_occupied_.assign(buffer_size, 0);
        global_esdf_inflated_.assign(buffer_size, 0);
        global_esdf_distance_.assign(buffer_size, std::numeric_limits<float>::infinity());
        std::vector<uint16_t> hit_count(buffer_size, 0);

        pcl::PointCloud<pcl::PointXYZ> cloud;
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(static_map_pcd_, cloud) < 0)
        {
            ROS_ERROR("[Collision] Failed to load static global ESDF map: %s", static_map_pcd_.c_str());
            return;
        }

        int kept_points = 0;
        int occupied_cells = 0;
        for (const auto &pt : cloud.points)
        {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
                continue;
            if (pt.z < global_esdf_min_height_ || pt.z > global_esdf_max_height_)
                continue;
            Eigen::Vector3i id = globalPosToIndex(Eigen::Vector3d(pt.x, pt.y, pt.z));
            if (!isInGlobalESDF(id))
                continue;
            const int adr = globalToAddress(id);
            if (hit_count[adr] < std::numeric_limits<uint16_t>::max())
                hit_count[adr]++;
            kept_points++;
        }

        for (int adr = 0; adr < buffer_size; ++adr)
        {
            if (hit_count[adr] >= global_esdf_min_points_per_cell_)
            {
                global_esdf_occupied_[adr] = 1;
                occupied_cells++;
            }
        }

        inflateGlobalESDFOccupancy();
        computeGlobalESDF();
        static_global_esdf_ready_ = true;
        if (occupied_cells < 50)
        {
            ROS_WARN("[Collision] Static global ESDF has very few occupied cells (%d). A* may ignore the map; check height filters or global_esdf_min_points_per_cell.",
                     occupied_cells);
        }
        ROS_WARN("[Collision] Loaded static global ESDF %s: points=%zu, used_points=%d, occ_cells=%d, grid=%dx%dx%d, z=[%.2f, %.2f], inflation=%.2fm, safe=%.2fm, min_hits=%d",
                 static_map_pcd_.c_str(), cloud.size(), kept_points, occupied_cells,
                 global_esdf_size_(0), global_esdf_size_(1), global_esdf_size_(2),
                 global_esdf_min_height_, global_esdf_max_height_, global_esdf_inflation_,
                 global_esdf_safe_distance_, global_esdf_min_points_per_cell_);
        publishStaticGlobalESDF();
    }

    void CollisionDetection::inflateGlobalESDFOccupancy()
    {
        const int step = std::max(0, static_cast<int>(std::ceil(global_esdf_inflation_ * global_esdf_inv_resolution_)));
        for (int ix = 0; ix < global_esdf_size_(0); ++ix)
        {
            for (int iy = 0; iy < global_esdf_size_(1); ++iy)
            {
                for (int iz = 0; iz < global_esdf_size_(2); ++iz)
                {
                    Eigen::Vector3i occ_id(ix, iy, iz);
                    if (!global_esdf_occupied_[globalToAddress(occ_id)])
                        continue;
                    for (int dx = -step; dx <= step; ++dx)
                    {
                        for (int dy = -step; dy <= step; ++dy)
                        {
                            for (int dz = -step; dz <= step; ++dz)
                            {
                                if (std::sqrt(dx * dx + dy * dy + dz * dz) * global_esdf_resolution_ >
                                    global_esdf_inflation_ + 1e-6)
                                    continue;
                                Eigen::Vector3i id(ix + dx, iy + dy, iz + dz);
                                if (!isInGlobalESDF(id))
                                    continue;
                                global_esdf_inflated_[globalToAddress(id)] = 1;
                            }
                        }
                    }
                }
            }
        }
    }

    void CollisionDetection::computeGlobalESDF()
    {
        const int nx = global_esdf_size_(0);
        const int ny = global_esdf_size_(1);
        const int nz = global_esdf_size_(2);
        const float inf = 1e20f;
        std::vector<float> tmp1(global_esdf_distance_.size(), inf);
        std::vector<float> tmp2(global_esdf_distance_.size(), inf);

        auto edt_1d = [](int n, const auto &get_val, const auto &set_val)
        {
            std::vector<int> v(n);
            std::vector<float> z(n + 1);
            int k = 0;
            v[0] = 0;
            z[0] = -std::numeric_limits<float>::infinity();
            z[1] = std::numeric_limits<float>::infinity();
            for (int q = 1; q < n; ++q)
            {
                float s;
                do
                {
                    const int vk = v[k];
                    s = ((get_val(q) + q * q) - (get_val(vk) + vk * vk)) / (2.0f * q - 2.0f * vk);
                    if (s <= z[k])
                        --k;
                } while (k >= 0 && s <= z[k]);
                ++k;
                v[k] = q;
                z[k] = s;
                z[k + 1] = std::numeric_limits<float>::infinity();
            }
            k = 0;
            for (int q = 0; q < n; ++q)
            {
                while (z[k + 1] < q)
                    ++k;
                const float d = q - v[k];
                set_val(q, d * d + get_val(v[k]));
            }
        };

        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y)
                edt_1d(nz,
                       [&](int z)
                       {
                           return global_esdf_inflated_[globalToAddress(Eigen::Vector3i(x, y, z))] ? 0.0f : inf;
                       },
                       [&](int z, float val)
                       {
                           tmp1[globalToAddress(Eigen::Vector3i(x, y, z))] = val;
                       });

        for (int x = 0; x < nx; ++x)
            for (int z = 0; z < nz; ++z)
                edt_1d(ny,
                       [&](int y)
                       {
                           return tmp1[globalToAddress(Eigen::Vector3i(x, y, z))];
                       },
                       [&](int y, float val)
                       {
                           tmp2[globalToAddress(Eigen::Vector3i(x, y, z))] = val;
                       });

        for (int y = 0; y < ny; ++y)
            for (int z = 0; z < nz; ++z)
                edt_1d(nx,
                       [&](int x)
                       {
                           return tmp2[globalToAddress(Eigen::Vector3i(x, y, z))];
                       },
                       [&](int x, float val)
                       {
                           global_esdf_distance_[globalToAddress(Eigen::Vector3i(x, y, z))] =
                               global_esdf_resolution_ * std::sqrt(val);
                       });
    }

    double CollisionDetection::getGlobalESDFDistance3D(const Eigen::Vector3d &pos) const
    {
        if (!static_global_esdf_ready_)
            return std::numeric_limits<double>::infinity();
        Eigen::Vector3i id = globalPosToIndex(pos);
        if (!isInGlobalESDF(id))
            return 0.0;
        return global_esdf_distance_[globalToAddress(id)];
    }

    void CollisionDetection::publishStaticGlobalESDF() const
    {
        if (!static_global_esdf_ready_ || !publish_static_map_debug_)
            return;

        auto make_cloud = [&](sensor_msgs::PointCloud2 &msg, int point_count)
        {
            msg.header.stamp = ros::Time::now();
            msg.header.frame_id = static_map_frame_;
            msg.height = 1;
            msg.width = point_count;
            msg.is_bigendian = false;
            msg.is_dense = true;
            sensor_msgs::PointCloud2Modifier modifier(msg);
            modifier.setPointCloud2Fields(
                4,
                "x", 1, sensor_msgs::PointField::FLOAT32,
                "y", 1, sensor_msgs::PointField::FLOAT32,
                "z", 1, sensor_msgs::PointField::FLOAT32,
                "intensity", 1, sensor_msgs::PointField::FLOAT32);
            modifier.resize(point_count);
        };

        if (global_esdf_occupied_pub_)
        {
            int point_count = 0;
            for (const auto occ : global_esdf_inflated_)
                if (occ)
                    point_count++;
            sensor_msgs::PointCloud2 msg;
            make_cloud(msg, point_count);
            sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
            sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
            sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
            sensor_msgs::PointCloud2Iterator<float> iter_i(msg, "intensity");
            for (int ix = 0; ix < global_esdf_size_(0); ++ix)
                for (int iy = 0; iy < global_esdf_size_(1); ++iy)
                    for (int iz = 0; iz < global_esdf_size_(2); ++iz)
                    {
                        Eigen::Vector3i id(ix, iy, iz);
                        if (!global_esdf_inflated_[globalToAddress(id)])
                            continue;
                        *iter_x = global_esdf_origin_(0) + (ix + 0.5) * global_esdf_resolution_;
                        *iter_y = global_esdf_origin_(1) + (iy + 0.5) * global_esdf_resolution_;
                        *iter_z = global_esdf_origin_(2) + (iz + 0.5) * global_esdf_resolution_;
                        *iter_i = 100.0f;
                        ++iter_x; ++iter_y; ++iter_z; ++iter_i;
                    }
            global_esdf_occupied_pub_.publish(msg);
        }

        if (global_esdf_slice_pub_)
        {
            const int z_id = globalPosToIndex(Eigen::Vector3d(0, 0, global_esdf_visualization_height_))(2);
            if (z_id < 0 || z_id >= global_esdf_size_(2))
                return;
            const int stride = std::max(1, global_esdf_visualization_stride_);
            const int point_count = ((global_esdf_size_(0) + stride - 1) / stride) *
                                    ((global_esdf_size_(1) + stride - 1) / stride);
            sensor_msgs::PointCloud2 msg;
            make_cloud(msg, point_count);
            sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
            sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
            sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
            sensor_msgs::PointCloud2Iterator<float> iter_i(msg, "intensity");
            for (int ix = 0; ix < global_esdf_size_(0); ix += stride)
                for (int iy = 0; iy < global_esdf_size_(1); iy += stride)
                {
                    Eigen::Vector3i id(ix, iy, z_id);
                    *iter_x = global_esdf_origin_(0) + (ix + 0.5) * global_esdf_resolution_;
                    *iter_y = global_esdf_origin_(1) + (iy + 0.5) * global_esdf_resolution_;
                    *iter_z = global_esdf_visualization_height_;
                    *iter_i = std::min(5.0f, global_esdf_distance_[globalToAddress(id)]);
                    ++iter_x; ++iter_y; ++iter_z; ++iter_i;
                }
            global_esdf_slice_pub_.publish(msg);
        }
    }

    void CollisionDetection::inflateStaticMask(const std::vector<uint8_t> &src, std::vector<uint8_t> &dst, double radius) const
    {
        dst.assign(src.size(), 0);
        const int inflate_step = std::max(0, static_cast<int>(std::ceil(radius * static_map_inv_resolution_)));
        for (int ix = 0; ix < static_size_(0); ++ix)
        {
            for (int iy = 0; iy < static_size_(1); ++iy)
            {
                Eigen::Vector2i src_id(ix, iy);
                if (!src[staticToAddress(src_id)])
                    continue;
                for (int dx = -inflate_step; dx <= inflate_step; ++dx)
                {
                    for (int dy = -inflate_step; dy <= inflate_step; ++dy)
                    {
                        Eigen::Vector2i dst_id(ix + dx, iy + dy);
                        if (!isInStaticMap(dst_id))
                            continue;
                        if (std::hypot(dx, dy) * static_map_resolution_ <= radius + 1e-6)
                            dst[staticToAddress(dst_id)] = 1;
                    }
                }
            }
        }
    }

    void CollisionDetection::removeSmallStaticComponents()
    {
        if (static_map_min_component_cells_ <= 1)
            return;

        std::vector<uint8_t> visited(static_occupied_.size(), 0);
        std::vector<int> component;
        std::queue<Eigen::Vector2i> q;
        static const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
        static const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

        for (int ix = 0; ix < static_size_(0); ++ix)
        {
            for (int iy = 0; iy < static_size_(1); ++iy)
            {
                Eigen::Vector2i seed(ix, iy);
                int seed_adr = staticToAddress(seed);
                if (!static_occupied_[seed_adr] || visited[seed_adr])
                    continue;

                component.clear();
                visited[seed_adr] = 1;
                q.push(seed);
                while (!q.empty())
                {
                    Eigen::Vector2i cur = q.front();
                    q.pop();
                    component.push_back(staticToAddress(cur));
                    for (int k = 0; k < 8; ++k)
                    {
                        Eigen::Vector2i nid(cur(0) + dx[k], cur(1) + dy[k]);
                        if (!isInStaticMap(nid))
                            continue;
                        int n_adr = staticToAddress(nid);
                        if (!static_occupied_[n_adr] || visited[n_adr])
                            continue;
                        visited[n_adr] = 1;
                        q.push(nid);
                    }
                }

                if (static_cast<int>(component.size()) < static_map_min_component_cells_)
                {
                    for (const int adr : component)
                        static_occupied_[adr] = 0;
                }
            }
        }
    }

    void CollisionDetection::computeKnownRegionFromBoundary()
    {
        std::vector<uint8_t> boundary;
        inflateStaticMask(static_occupied_, boundary, static_known_boundary_inflation_);

        std::vector<uint8_t> outside(static_occupied_.size(), 0);
        std::queue<Eigen::Vector2i> q;
        auto try_push = [&](const Eigen::Vector2i &id)
        {
            if (!isInStaticMap(id))
                return;
            const int adr = staticToAddress(id);
            if (outside[adr] || boundary[adr])
                return;
            outside[adr] = 1;
            q.push(id);
        };

        for (int ix = 0; ix < static_size_(0); ++ix)
        {
            try_push(Eigen::Vector2i(ix, 0));
            try_push(Eigen::Vector2i(ix, static_size_(1) - 1));
        }
        for (int iy = 0; iy < static_size_(1); ++iy)
        {
            try_push(Eigen::Vector2i(0, iy));
            try_push(Eigen::Vector2i(static_size_(0) - 1, iy));
        }

        static const int dx[4] = {1, -1, 0, 0};
        static const int dy[4] = {0, 0, 1, -1};
        while (!q.empty())
        {
            Eigen::Vector2i cur = q.front();
            q.pop();
            for (int k = 0; k < 4; ++k)
                try_push(Eigen::Vector2i(cur(0) + dx[k], cur(1) + dy[k]));
        }

        for (int i = 0; i < static_cast<int>(static_known_inflated_.size()); ++i)
        {
            if (!outside[i])
                static_known_inflated_[i] = 1;
        }
    }

    void CollisionDetection::loadStaticGlobalMap()
    {
        static_global_map_ready_ = false;
        if (static_map_pcd_.empty())
        {
            ROS_WARN("[Collision] Static global map requested but Collision/static_map_pcd is empty.");
            return;
        }

        Eigen::Vector3d map_origin_3d, map_size_3d;
        sdf_map_->getRegion(map_origin_3d, map_size_3d);
        static_origin_ << map_origin_3d(0), map_origin_3d(1);
        static_size_(0) = ceil(map_size_3d(0) * static_map_inv_resolution_);
        static_size_(1) = ceil(map_size_3d(1) * static_map_inv_resolution_);
        const int buffer_size = static_size_(0) * static_size_(1);
        static_occupied_.assign(buffer_size, 0);
        static_inflated_.assign(buffer_size, 0);
        static_known_.assign(buffer_size, 0);
        static_known_inflated_.assign(buffer_size, 0);
        static_distance_.clear();
        std::vector<uint16_t> hit_count(buffer_size, 0);
        std::vector<uint16_t> known_hit_count(buffer_size, 0);

        pcl::PointCloud<pcl::PointXYZ> cloud;
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(static_map_pcd_, cloud) < 0)
        {
            ROS_ERROR("[Collision] Failed to load static global map: %s", static_map_pcd_.c_str());
            return;
        }
        if (occupancy_only_ && cloud.empty())
            return;

        int kept_points = 0;
        int known_points = 0;
        for (const auto &pt : cloud.points)
        {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
                continue;
            Eigen::Vector2i id = staticPosToIndex(Eigen::Vector2d(pt.x, pt.y));
            if (!isInStaticMap(id))
                continue;
            const int adr = staticToAddress(id);
            if (pt.z >= static_known_min_height_ && pt.z <= static_known_max_height_)
            {
                if (known_hit_count[adr] < std::numeric_limits<uint16_t>::max())
                    known_hit_count[adr]++;
                known_points++;
            }
            if (pt.z >= static_map_min_height_ && pt.z <= static_map_max_height_)
            {
                if (hit_count[adr] < std::numeric_limits<uint16_t>::max())
                    hit_count[adr]++;
                kept_points++;
            }
        }

        int known_cells = 0;
        for (int i = 0; i < buffer_size; ++i)
        {
            if (known_hit_count[i] > 0)
            {
                static_known_[i] = 1;
                known_cells++;
            }
        }

        int occupied_cells = 0;
        for (int i = 0; i < buffer_size; ++i)
        {
            if (hit_count[i] >= static_map_min_points_per_cell_)
            {
                static_occupied_[i] = 1;
                occupied_cells++;
            }
        }

        removeSmallStaticComponents();
        occupied_cells = 0;
        for (const auto occupied : static_occupied_)
        {
            if (occupied)
                occupied_cells++;
        }
        inflateStaticMask(static_occupied_, static_inflated_, static_map_inflation_);
        inflateStaticMask(static_known_, static_known_inflated_, static_known_inflation_);
        if (static_known_use_enclosed_region_)
            computeKnownRegionFromBoundary();

        if (!occupancy_only_) {
            static_distance_.assign(buffer_size, std::numeric_limits<float>::infinity());
            computeStaticDistanceField();
        }
        static_global_map_ready_ = true;
        ROS_WARN("[Collision] Loaded projected 2D static %s %s: points=%zu, obs_points=%d, obs_cells=%d, known_points=%d, known_cells=%d, grid=%dx%d, obs_z=[%.2f, %.2f], known_z=[%.2f, %.2f], obs_inflation=%.2fm, known_required=%d, known_inflation=%.2fm, boundary_inflation=%.2fm, enclosed_known=%d, min_hits=%d, min_component=%d",
                 occupancy_only_ ? "occupancy" : "ESDF", static_map_pcd_.c_str(), cloud.size(), kept_points, occupied_cells, known_points, known_cells,
                 static_size_(0), static_size_(1), static_map_min_height_, static_map_max_height_,
                 static_known_min_height_, static_known_max_height_, static_map_inflation_, static_require_known_region_,
                 static_known_inflation_, static_known_boundary_inflation_, static_known_use_enclosed_region_,
                 static_map_min_points_per_cell_, static_map_min_component_cells_);
        publishStaticGlobalMap();
    }

    void CollisionDetection::publishStaticGlobalMap() const
    {
        if (!static_global_map_ready_ || !publish_static_map_debug_ || !static_map_pub_)
            return;

        auto publish_cloud = [&](const ros::Publisher &pub, const std::vector<uint8_t> &mask, double z,
                                 float occupied_intensity, bool inflated_only)
        {
            if (!pub)
                return;

            int point_count = 0;
            for (int i = 0; i < static_cast<int>(mask.size()); ++i)
            {
                if (!mask[i])
                    continue;
                if (inflated_only && static_occupied_[i])
                    continue;
                point_count++;
            }

            sensor_msgs::PointCloud2 msg;
            msg.header.stamp = ros::Time::now();
            msg.header.frame_id = static_map_frame_;
            msg.height = 1;
            msg.width = point_count;
            msg.is_bigendian = false;
            msg.is_dense = true;

            sensor_msgs::PointCloud2Modifier modifier(msg);
            modifier.setPointCloud2Fields(
                4,
                "x", 1, sensor_msgs::PointField::FLOAT32,
                "y", 1, sensor_msgs::PointField::FLOAT32,
                "z", 1, sensor_msgs::PointField::FLOAT32,
                "intensity", 1, sensor_msgs::PointField::FLOAT32);
            modifier.resize(point_count);

            sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
            sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
            sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
            sensor_msgs::PointCloud2Iterator<float> iter_i(msg, "intensity");

            for (int ix = 0; ix < static_size_(0); ++ix)
            {
                for (int iy = 0; iy < static_size_(1); ++iy)
                {
                    Eigen::Vector2i id(ix, iy);
                    const int adr = staticToAddress(id);
                    if (!mask[adr])
                        continue;
                    if (inflated_only && static_occupied_[adr])
                        continue;

                    *iter_x = static_cast<float>(static_origin_(0) + (ix + 0.5) * static_map_resolution_);
                    *iter_y = static_cast<float>(static_origin_(1) + (iy + 0.5) * static_map_resolution_);
                    *iter_z = static_cast<float>(z);
                    *iter_i = static_occupied_[adr] ? occupied_intensity : 30.0f;
                    ++iter_x;
                    ++iter_y;
                    ++iter_z;
                    ++iter_i;
                }
            }

            pub.publish(msg);
        };

        publish_cloud(static_map_pub_, static_inflated_, 0.08, 100.0f, false);
        publish_cloud(static_map_known_pub_, static_known_inflated_, 0.04, 20.0f, false);
        publish_cloud(static_map_occupied_pub_, static_occupied_, 0.10, 100.0f, false);
        publish_cloud(static_map_inflated_pub_, static_inflated_, 0.12, 30.0f, true);

        if (static_map_distance_pub_)
        {
            const int stride = 2;
            const float max_visual_dist = 3.0f;
            const int nx = (static_size_(0) + stride - 1) / stride;
            const int ny = (static_size_(1) + stride - 1) / stride;

            sensor_msgs::PointCloud2 msg;
            msg.header.stamp = ros::Time::now();
            msg.header.frame_id = static_map_frame_;
            msg.height = 1;
            msg.width = nx * ny;
            msg.is_bigendian = false;
            msg.is_dense = true;

            sensor_msgs::PointCloud2Modifier modifier(msg);
            modifier.setPointCloud2Fields(
                4,
                "x", 1, sensor_msgs::PointField::FLOAT32,
                "y", 1, sensor_msgs::PointField::FLOAT32,
                "z", 1, sensor_msgs::PointField::FLOAT32,
                "intensity", 1, sensor_msgs::PointField::FLOAT32);
            modifier.resize(msg.width);

            sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
            sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
            sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
            sensor_msgs::PointCloud2Iterator<float> iter_i(msg, "intensity");

            for (int ix = 0; ix < static_size_(0); ix += stride)
            {
                for (int iy = 0; iy < static_size_(1); iy += stride)
                {
                    Eigen::Vector2i id(ix, iy);
                    const int adr = staticToAddress(id);
                    const float dist = std::isfinite(static_distance_[adr])
                                           ? std::min(static_distance_[adr], max_visual_dist)
                                           : max_visual_dist;

                    *iter_x = static_cast<float>(static_origin_(0) + (ix + 0.5) * static_map_resolution_);
                    *iter_y = static_cast<float>(static_origin_(1) + (iy + 0.5) * static_map_resolution_);
                    *iter_z = 0.02f;
                    *iter_i = dist;
                    ++iter_x;
                    ++iter_y;
                    ++iter_z;
                    ++iter_i;
                }
            }

            static_map_distance_pub_.publish(msg);
        }
    }

    void CollisionDetection::computeStaticDistanceField()
    {
        struct QueueNode
        {
            float dist;
            Eigen::Vector2i id;
            bool operator<(const QueueNode &other) const { return dist > other.dist; }
        };

        std::priority_queue<QueueNode> queue;
        for (int ix = 0; ix < static_size_(0); ++ix)
        {
            for (int iy = 0; iy < static_size_(1); ++iy)
            {
                Eigen::Vector2i id(ix, iy);
                const int adr = staticToAddress(id);
                if (static_occupied_[adr])
                {
                    static_distance_[adr] = 0.0f;
                    queue.push({0.0f, id});
                }
            }
        }

        static const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
        static const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
        while (!queue.empty())
        {
            QueueNode cur = queue.top();
            queue.pop();
            const int cur_adr = staticToAddress(cur.id);
            if (cur.dist > static_distance_[cur_adr] + 1e-6f)
                continue;

            for (int k = 0; k < 8; ++k)
            {
                Eigen::Vector2i nid(cur.id(0) + dx[k], cur.id(1) + dy[k]);
                if (!isInStaticMap(nid))
                    continue;
                const float step = static_map_resolution_ * ((k < 4) ? 1.0f : 1.41421356f);
                const float nd = cur.dist + step;
                const int n_adr = staticToAddress(nid);
                if (nd < static_distance_[n_adr])
                {
                    static_distance_[n_adr] = nd;
                    queue.push({nd, nid});
                }
            }
        }
    }

    // 修改后的 3D 碰撞检测函数
bool CollisionDetection::isTraversable(double x, double y) {
    const double distance = getCollisionDistance(Eigen::Vector2d(x, y));
    return distance > 0.0 && distance >= margin_;
}

    bool CollisionDetection::isTraversable(Eigen::Vector3d pos)
    {
        double dis = sdf_map_->getDistance(pos);
        if (dis <= margin_)
        {
            return false;
        }
        else
        {
            return true;
        }
    }

    double CollisionDetection::getCollisionDistance(Eigen::Vector2d pos)
    {
        if (occupancy_only_) return 0.0;
        const double foot_z = slice_height_ - 0.8;
        const double head_z = slice_height_ + 0.8;
        const double check_step = 0.3;
        double min_dist = std::numeric_limits<double>::infinity();
        for (double z = foot_z; z <= head_z + 1e-6; z += check_step)
        {
            min_dist = std::min(min_dist,
                                sdf_map_->getDistance(Eigen::Vector3d(pos(0), pos(1), z)));
        }
        min_dist = std::min(min_dist,
                            sdf_map_->getDistance(Eigen::Vector3d(pos(0), pos(1), head_z)));
        return min_dist;
    }

    CollisionDetection::MapRevision CollisionDetection::staticMapRevisionUnlocked() const
    {
        if (use_local_inflated_map_) return {map_generation_, sdf_map_->localInflationRevision()};
        return {map_generation_, !hasStaticGlobalMap() && sdf_map_ ? sdf_map_->distanceRevision() : 0};
    }

    CollisionDetection::MapRevision CollisionDetection::getStaticMapRevision() const
    {
        auto lock = !hasStaticGlobalMap() && sdf_map_ ? sdf_map_->lockDistanceMap() : std::unique_lock<std::mutex>();
        return staticMapRevisionUnlocked();
    }

    bool CollisionDetection::getStaticCorridorGrid(
        const Eigen::Vector2d& lower, const Eigen::Vector2d& upper,
        Eigen::Vector2d& origin, double& resolution, Eigen::Vector2i& size,
        std::vector<uint8_t>& blocked, std::string& reason, MapRevision* revision,
        const ObservationWindow* observation, Eigen::AlignedBox2i* observed_cells)
    {
        auto lock = !hasStaticGlobalMap() && sdf_map_ ? sdf_map_->lockDistanceMap() : std::unique_lock<std::mutex>();
        blocked.clear();
        reason = "INVALID_GRID_REQUEST";
        if (!lower.allFinite() || !upper.allFinite() ||
            (upper.array() <= lower.array()).any() ||
            lower.cwiseAbs().maxCoeff() > 10000. || upper.cwiseAbs().maxCoeff() > 10000.) return false;
        Eigen::Vector2d base, extent;
        const bool projected = usesProjectedStaticMap();
        if (observation && !projected && !use_local_inflated_map_) {
            reason = "OBSERVATION_REQUIRES_OCCUPANCY_MAP";
            return false;
        }
        if (static_global_esdf_ready_) {
            resolution = global_esdf_resolution_;
            base = global_esdf_origin_.head<2>();
            extent = resolution * global_esdf_size_.head<2>().cast<double>();
            if ((global_esdf_size_.array() <= 0).any() ||
                global_esdf_distance_.size() != static_cast<size_t>(global_esdf_size_.x()) * global_esdf_size_.y() * global_esdf_size_.z()) {
                reason = "INVALID_ESDF_DATA"; return false;
            }
        } else if (projected) {
            resolution = static_map_resolution_;
            base = static_origin_;
            extent = resolution * static_size_.cast<double>();
            if ((static_size_.array() <= 0).any() ||
                static_inflated_.size() != static_cast<size_t>(static_size_.x()) * static_size_.y() ||
                (static_require_known_region_ && static_known_inflated_.size() != static_inflated_.size())) {
                reason = "INVALID_STATIC_DATA"; return false;
            }
        } else {
            if (!sdf_map_) { reason = "MAP_UNAVAILABLE"; return false; }
            if (use_local_inflated_map_ && !sdf_map_->localInflationRevision()) {
                reason = "LOCAL_INFLATED_MAP_UNAVAILABLE";
                return false;
            }
            Eigen::Vector3d o, e; sdf_map_->getRegion(o, e);
            base = o.head<2>(); extent = e.head<2>(); resolution = sdf_map_->getResolution();
        }
        if (!base.allFinite() || !extent.allFinite() || !std::isfinite(resolution) || resolution < .01) return false;
        const Eigen::Vector2d lo = lower.cwiseMax(base), hi = upper.cwiseMin(base + extent);
        if ((hi.array() <= lo.array()).any()) { reason = "OUT_OF_MAP"; return false; }
        Eigen::Vector2i first = ((lo-base)/resolution).array().floor().cast<int>();
        Eigen::Vector2i last = ((hi-base)/resolution).array().ceil().cast<int>();
        Eigen::Vector2i observed_first = first, observed_last = last;
        if (observation) {
            const auto& window = observation->bounds;
            if (!window.min().allFinite() || !window.max().allFinite()) return false;
            const Eigen::Vector2d window_lo = window.min().cwiseMax(base);
            const Eigen::Vector2d window_hi = window.max().cwiseMin(base + extent);
            if ((window_hi.array() <= window_lo.array()).any()) {
                reason = "OBSERVATION_OUT_OF_MAP";
                return false;
            }
            // Only whole cells inside the observation window carry map data.
            if (projected) last = last.cwiseMin(static_size_);
            observed_first = first.cwiseMax((((window_lo-base)/resolution).array()-1e-9).ceil().cast<int>().matrix());
            observed_last = last.cwiseMin((((window_hi-base)/resolution).array()+1e-9).floor().cast<int>().matrix());
        }
        if (use_local_inflated_map_) {
            const auto observed = sdf_map_->localInflationBounds();
            observed_first = observed_first.cwiseMax(observed.min());
            observed_last = observed_last.cwiseMin(observed.max());
        }
        if (observation || use_local_inflated_map_) {
            if ((observed_last.array() <= observed_first.array()).any()) {
                reason = "OBSERVATION_EMPTY";
                return false;
            }
            if (!observation || !observation->allow_unknown) {
                first = observed_first;
                last = observed_last;
            }
        }
        size = last-first; origin = base+resolution*first.cast<double>();
        if ((size.array() <= 0).any() || resolution*size.maxCoeff()>100. ||
            static_cast<int64_t>(size.x())*size.y()>1000000) { reason = "GRID_BUDGET"; return false; }
        blocked.assign(static_cast<size_t>(size.x())*size.y(), observation && observation->allow_unknown ? 0 : 1);
        if (use_local_inflated_map_) {
            for (int y = observed_first.y(); y < observed_last.y(); ++y)
                for (int x = observed_first.x(); x < observed_last.x(); ++x)
                    blocked[(y - first.y()) * size.x() + x - first.x()] = sdf_map_->isInflatedColumn(x, y);
        } else if (projected) {
            // The crop already aligns with the source cells. Read their masks directly.
            // Keep any padding from rounding at the upper boundary blocked.
            const Eigen::Vector2i in_map = observed_last.cwiseMin(static_size_);
            const size_t source_stride = static_size_.y();
            for (int y = observed_first.y(); y < in_map.y(); ++y) {
                size_t source = observed_first.x() * source_stride + y;
                const size_t row = (y - first.y()) * size.x();
                for (int x = observed_first.x(); x < in_map.x(); ++x, source += source_stride) {
                    blocked[row + x - first.x()] = projectedCellBlocked(source, static_inflated_,
                        static_known_inflated_, static_require_known_region_);
                }
            }
        } else {
            // ESDF queries at cell centers retain each backend's vertical samples and margin.
            for (int y=0; y<size.y(); ++y) for (int x=0; x<size.x(); ++x) {
                const Eigen::Vector2d p = origin+resolution*Eigen::Vector2d(x+.5,y+.5);
                const bool free = static_global_esdf_ready_
                    ? isStaticTraversable(p.x(), p.y()) : isTraversable(p.x(), p.y());
                blocked[y*size.x()+x] = free ? 0 : 1;
            }
        }
        if (observed_cells && observation) {
            *observed_cells = Eigen::AlignedBox2i(observed_first - first, observed_last - first);
        }
        if (revision) *revision = staticMapRevisionUnlocked();
        reason = "OK"; return true;
    }

    bool CollisionDetection::isStaticTraversable(double x, double y) const
    {
        if (static_global_esdf_ready_)
        {
            double min_dist = std::numeric_limits<double>::infinity();
            const double step = std::max(global_esdf_resolution_, global_esdf_query_step_);
            for (double z = global_esdf_query_min_height_; z <= global_esdf_query_max_height_ + 1e-6; z += step)
            {
                Eigen::Vector3d pos(x, y, z);
                Eigen::Vector3i id = globalPosToIndex(pos);
                if (!isInGlobalESDF(id))
                    return false;
                min_dist = std::min(min_dist, static_cast<double>(global_esdf_distance_[globalToAddress(id)]));
            }
            return min_dist > 0.0 && min_dist >= global_esdf_safe_distance_;
        }
        if (!static_global_map_ready_)
            return true;
        Eigen::Vector2i id = staticPosToIndex(Eigen::Vector2d(x, y));
        if (!isInStaticMap(id))
            return false;
        return !projectedCellBlocked(staticToAddress(id), static_inflated_,
            static_known_inflated_, static_require_known_region_);
    }

    double CollisionDetection::getStaticCollisionDistance(Eigen::Vector2d pos)
    {
        if (static_global_esdf_ready_)
        {
            double min_dist = std::numeric_limits<double>::infinity();
            const double step = std::max(global_esdf_resolution_, global_esdf_query_step_);
            for (double z = global_esdf_query_min_height_; z <= global_esdf_query_max_height_ + 1e-6; z += step)
            {
                min_dist = std::min(min_dist, getGlobalESDFDistance3D(Eigen::Vector3d(pos(0), pos(1), z)));
            }
            return min_dist;
        }
        if (occupancy_only_) return 0.0;
        if (!static_global_map_ready_)
            return getCollisionDistance(pos);
        Eigen::Vector2i id = staticPosToIndex(pos);
        if (!isInStaticMap(id))
            return 0.0;
        return static_distance_[staticToAddress(id)];
    }

    int CollisionDetection::countStaticTraversableAround(const Eigen::Vector2d &pos, double radius) const
    {
        if (static_global_esdf_ready_)
        {
            const int step = std::max(1, static_cast<int>(std::ceil(radius * global_esdf_inv_resolution_)));
            int count = 0;
            for (int dx = -step; dx <= step; ++dx)
            {
                for (int dy = -step; dy <= step; ++dy)
                {
                    if (std::hypot(dx, dy) * global_esdf_resolution_ > radius)
                        continue;
                    const double x = pos(0) + dx * global_esdf_resolution_;
                    const double y = pos(1) + dy * global_esdf_resolution_;
                    if (isStaticTraversable(x, y))
                        count++;
                }
            }
            return count;
        }
        if (!static_global_map_ready_)
            return 0;
        Eigen::Vector2i center = staticPosToIndex(pos);
        const int step = std::max(1, static_cast<int>(std::ceil(radius * static_map_inv_resolution_)));
        int count = 0;
        for (int dx = -step; dx <= step; ++dx)
        {
            for (int dy = -step; dy <= step; ++dy)
            {
                Eigen::Vector2i id(center(0) + dx, center(1) + dy);
                if (!isInStaticMap(id))
                    continue;
                if (std::hypot(dx, dy) * static_map_resolution_ > radius)
                    continue;
                const int adr = staticToAddress(id);
                if (static_require_known_region_ && !static_known_inflated_[adr])
                    continue;
                if (static_inflated_[adr] == 0)
                    count++;
            }
        }
        return count;
    }

    void CollisionDetection::getSurroundDistance(Eigen::Vector2d pts[2][2][2], double dists[2][2][2])
    {
        Eigen::Vector3d pts_temp[2][2][2];
        for (int x = 0; x < 2; x++)
            for (int y = 0; y < 2; y++)
                for (int z = 0; z < 2; z++)
                {
                    pts_temp[x][y][z](0) = pts[x][y][z](0);
                    pts_temp[x][y][z](1) = pts[x][y][z](1);
                    // TODO:this should changle to slice_height_list_;
                    pts_temp[x][y][z](2) = 0.6;

                    dists[x][y][z] = sdf_map_->getDistance(pts_temp[x][y][z]);
                }
    }

    CollisionDetection::ConvexFootprint2D CollisionDetection::makeConvexFootprint2D(
        const std::vector<Eigen::Vector2d> &rel_poly)
    {
        ConvexFootprint2D fp;
        if (rel_poly.size() < 3)
            return fp;
        Eigen::Vector2d lo(std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::infinity());
        Eigen::Vector2d hi(-std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity());
        double max_r2 = 0.0;
        for (const auto &v : rel_poly)
        {
            if (!v.allFinite())
                return ConvexFootprint2D{};
            lo = lo.cwiseMin(v);
            hi = hi.cwiseMax(v);
            max_r2 = std::max(max_r2, v.squaredNorm());
        }
        fp.min_rel = lo;
        fp.max_rel = hi;
        fp.max_radius = std::sqrt(max_r2);
        fp.axes.reserve(rel_poly.size());
        for (size_t i = 0; i < rel_poly.size(); ++i)
        {
            const Eigen::Vector2d edge = rel_poly[(i + 1) % rel_poly.size()] - rel_poly[i];
            const double len = edge.norm();
            if (len < 1e-9)
                continue;
            const Eigen::Vector2d n(-edge.y() / len, edge.x() / len);
            double pmin = std::numeric_limits<double>::infinity();
            double pmax = -pmin;
            for (const auto &v : rel_poly)
            {
                const double proj = n.dot(v);
                pmin = std::min(pmin, proj);
                pmax = std::max(pmax, proj);
            }
            fp.axes.push_back({n, pmin, pmax});
        }
        return fp;
    }

    bool CollisionDetection::ConvexFootprint2D::intersectsAABB(
        const Eigen::Vector2d &com,
        const Eigen::Vector2d &box_center,
        const Eigen::Vector2d &box_half) const
    {
        constexpr double kEps = 1e-9;
        // Exact axis-aligned separating axes (world X and Y).
        if (com.x() + max_rel.x() < box_center.x() - box_half.x() - kEps ||
            com.x() + min_rel.x() > box_center.x() + box_half.x() + kEps ||
            com.y() + max_rel.y() < box_center.y() - box_half.y() - kEps ||
            com.y() + min_rel.y() > box_center.y() + box_half.y() + kEps)
        {
            return false;
        }
        // Complete SAT over convex polygon edge normals.
        for (const auto &ax : axes)
        {
            const double c_proj = ax.normal.dot(com);
            const double b_proj = ax.normal.dot(box_center);
            const double b_ext = std::abs(ax.normal.x()) * box_half.x() +
                                 std::abs(ax.normal.y()) * box_half.y();
            if (c_proj + ax.max_proj < b_proj - b_ext - kEps ||
                c_proj + ax.min_proj > b_proj + b_ext + kEps)
            {
                return false;
            }
        }
        return true;
    }

    void CollisionDetection::ensureLocalRaw2DCache() const
    {
        if (!sdf_map_ || static_global_esdf_ready_ || static_global_map_ready_)
            return;
        auto lock = sdf_map_->lockDistanceMap();
        const uint64_t rev = sdf_map_->distanceRevision();
        if (raw_2d_cache_gen_ == map_generation_ && raw_2d_cache_rev_ == rev && !raw_2d_occ_.empty())
            return;

        Eigen::Vector3d ori, sz;
        sdf_map_->getRegion(ori, sz);
        const double res = sdf_map_->getResolution();
        const int nx = std::max(1, static_cast<int>(std::ceil(sz.x() / res)));
        const int ny = std::max(1, static_cast<int>(std::ceil(sz.y() / res)));
        const double foot_z = slice_height_ - 0.8;
        const double head_z = slice_height_ + 0.8;
        Eigen::Vector3i id_lo, id_hi;
        sdf_map_->posToIndex(Eigen::Vector3d(ori.x(), ori.y(), foot_z), id_lo);
        sdf_map_->posToIndex(Eigen::Vector3d(ori.x(), ori.y(), head_z), id_hi);
        sdf_map_->boundIndex(id_lo);
        sdf_map_->boundIndex(id_hi);
        const int iz0 = id_lo.z();
        const int iz1 = id_hi.z();

        raw_2d_nx_ = nx;
        raw_2d_ny_ = ny;
        raw_2d_res_ = res;
        raw_2d_inv_res_ = 1.0 / res;
        raw_2d_origin_ = ori.head<2>();
        raw_2d_occ_.assign(static_cast<size_t>(nx) * static_cast<size_t>(ny), 0);

        for (int ix = 0; ix < nx; ++ix)
        {
            const size_t row = static_cast<size_t>(ix) * static_cast<size_t>(ny);
            for (int iy = 0; iy < ny; ++iy)
            {
                for (int iz = iz0; iz <= iz1; ++iz)
                {
                    const Eigen::Vector3i id(ix, iy, iz);
                    if (sdf_map_->getInflateOccupancy(id) == 1 &&
                        sdf_map_->getOccupancy(id) == fast_planner::SDFMap::OCCUPIED)
                    {
                        raw_2d_occ_[row + static_cast<size_t>(iy)] = 1;
                        break;
                    }
                }
            }
        }
        raw_2d_cache_gen_ = map_generation_;
        raw_2d_cache_rev_ = rev;
    }

    void CollisionDetection::refreshUninflatedStaticCache() const
    {
        ensureLocalRaw2DCache();
    }

    bool CollisionDetection::isStaticDiskFreeUninflated(const Eigen::Vector2d &center, double radius) const
    {
        if (!center.allFinite() || !std::isfinite(radius) || radius < 0.0)
            return false;
        if (static_global_esdf_ready_ || static_global_map_ready_)
            return false; // Conservative fallback to exact polygon check
        if (!sdf_map_)
            return false;
        if (raw_2d_cache_gen_ != map_generation_ || raw_2d_occ_.empty())
            ensureLocalRaw2DCache();

        const Eigen::Vector2d lo = center - Eigen::Vector2d::Constant(radius);
        const Eigen::Vector2d hi = center + Eigen::Vector2d::Constant(radius);
        const Eigen::Vector2d upper = raw_2d_origin_ + raw_2d_res_ * Eigen::Vector2d(raw_2d_nx_, raw_2d_ny_);
        if (lo.x() <= raw_2d_origin_.x() + 1e-4 || lo.y() <= raw_2d_origin_.y() + 1e-4 ||
            hi.x() >= upper.x() - 1e-4 || hi.y() >= upper.y() - 1e-4)
        {
            return false;
        }
        const int ix0 = std::max(0, static_cast<int>(std::floor((lo.x() - raw_2d_origin_.x()) * raw_2d_inv_res_)));
        const int iy0 = std::max(0, static_cast<int>(std::floor((lo.y() - raw_2d_origin_.y()) * raw_2d_inv_res_)));
        const int ix1 = std::min(raw_2d_nx_ - 1, static_cast<int>(std::floor((hi.x() - raw_2d_origin_.x()) * raw_2d_inv_res_)));
        const int iy1 = std::min(raw_2d_ny_ - 1, static_cast<int>(std::floor((hi.y() - raw_2d_origin_.y()) * raw_2d_inv_res_)));
        for (int ix = ix0; ix <= ix1; ++ix)
        {
            const size_t row = static_cast<size_t>(ix) * static_cast<size_t>(raw_2d_ny_);
            for (int iy = iy0; iy <= iy1; ++iy)
            {
                if (raw_2d_occ_[row + static_cast<size_t>(iy)])
                    return false;
            }
        }
        return true;
    }

    bool CollisionDetection::isStaticFootprintFreeUninflated(
        const Eigen::Vector2d &com,
        const ConvexFootprint2D &footprint) const
    {
        if (!com.allFinite() || !footprint.valid())
            return false;
        const Eigen::Vector2d lo = com + footprint.min_rel;
        const Eigen::Vector2d hi = com + footprint.max_rel;

        if (static_global_esdf_ready_)
        {
            const double res = global_esdf_resolution_;
            const Eigen::Vector2d half(0.5 * res, 0.5 * res);
            const Eigen::Vector2d origin = global_esdf_origin_.head<2>();
            const Eigen::Vector2d upper = origin + res * global_esdf_size_.head<2>().cast<double>();
            if (lo.x() < origin.x() || lo.y() < origin.y() || hi.x() > upper.x() || hi.y() > upper.y())
                return false;
            const int ix0 = std::max(0, static_cast<int>(std::floor((lo.x() - origin.x()) * global_esdf_inv_resolution_)));
            const int iy0 = std::max(0, static_cast<int>(std::floor((lo.y() - origin.y()) * global_esdf_inv_resolution_)));
            const int ix1 = std::min(global_esdf_size_(0) - 1, static_cast<int>(std::floor((hi.x() - origin.x()) * global_esdf_inv_resolution_)));
            const int iy1 = std::min(global_esdf_size_(1) - 1, static_cast<int>(std::floor((hi.y() - origin.y()) * global_esdf_inv_resolution_)));
            const int iz0 = std::max(0, static_cast<int>(std::floor((global_esdf_query_min_height_ - global_esdf_origin_(2)) * global_esdf_inv_resolution_)));
            const int iz1 = std::min(global_esdf_size_(2) - 1, static_cast<int>(std::floor((global_esdf_query_max_height_ - global_esdf_origin_(2)) * global_esdf_inv_resolution_)));
            for (int ix = ix0; ix <= ix1; ++ix)
            {
                const double cx = origin.x() + (ix + 0.5) * res;
                for (int iy = iy0; iy <= iy1; ++iy)
                {
                    bool occ = false;
                    for (int iz = iz0; iz <= iz1; ++iz)
                    {
                        if (global_esdf_occupied_[globalToAddress(Eigen::Vector3i(ix, iy, iz))])
                        {
                            occ = true;
                            break;
                        }
                    }
                    if (!occ)
                        continue;
                    const double cy = origin.y() + (iy + 0.5) * res;
                    if (footprint.intersectsAABB(com, Eigen::Vector2d(cx, cy), half))
                        return false;
                }
            }
            return true;
        }

        if (static_global_map_ready_)
        {
            const double res = static_map_resolution_;
            const Eigen::Vector2d half(0.5 * res, 0.5 * res);
            const Eigen::Vector2d upper = static_origin_ + res * static_size_.cast<double>();
            if (lo.x() < static_origin_.x() || lo.y() < static_origin_.y() || hi.x() > upper.x() || hi.y() > upper.y())
                return false;
            const int ix0 = std::max(0, static_cast<int>(std::floor((lo.x() - static_origin_.x()) * static_map_inv_resolution_)));
            const int iy0 = std::max(0, static_cast<int>(std::floor((lo.y() - static_origin_.y()) * static_map_inv_resolution_)));
            const int ix1 = std::min(static_size_(0) - 1, static_cast<int>(std::floor((hi.x() - static_origin_.x()) * static_map_inv_resolution_)));
            const int iy1 = std::min(static_size_(1) - 1, static_cast<int>(std::floor((hi.y() - static_origin_.y()) * static_map_inv_resolution_)));
            for (int ix = ix0; ix <= ix1; ++ix)
            {
                const double cx = static_origin_.x() + (ix + 0.5) * res;
                for (int iy = iy0; iy <= iy1; ++iy)
                {
                    const int adr = staticToAddress(Eigen::Vector2i(ix, iy));
                    const bool blocked = static_occupied_[adr] || (static_require_known_region_ && !static_known_inflated_[adr]);
                    if (!blocked)
                        continue;
                    const double cy = static_origin_.y() + (iy + 0.5) * res;
                    if (footprint.intersectsAABB(com, Eigen::Vector2d(cx, cy), half))
                        return false;
                }
            }
            return true;
        }

        if (!sdf_map_)
            return false;
        if (raw_2d_cache_gen_ != map_generation_ || raw_2d_occ_.empty())
            ensureLocalRaw2DCache();

        const Eigen::Vector2d upper = raw_2d_origin_ + raw_2d_res_ * Eigen::Vector2d(raw_2d_nx_, raw_2d_ny_);
        if (lo.x() <= raw_2d_origin_.x() + 1e-4 || lo.y() <= raw_2d_origin_.y() + 1e-4 ||
            hi.x() >= upper.x() - 1e-4 || hi.y() >= upper.y() - 1e-4)
        {
            return false;
        }

        const int ix0 = std::max(0, static_cast<int>(std::floor((lo.x() - raw_2d_origin_.x()) * raw_2d_inv_res_)));
        const int iy0 = std::max(0, static_cast<int>(std::floor((lo.y() - raw_2d_origin_.y()) * raw_2d_inv_res_)));
        const int ix1 = std::min(raw_2d_nx_ - 1, static_cast<int>(std::floor((hi.x() - raw_2d_origin_.x()) * raw_2d_inv_res_)));
        const int iy1 = std::min(raw_2d_ny_ - 1, static_cast<int>(std::floor((hi.y() - raw_2d_origin_.y()) * raw_2d_inv_res_)));
        const Eigen::Vector2d half(0.5 * raw_2d_res_, 0.5 * raw_2d_res_);

        for (int ix = ix0; ix <= ix1; ++ix)
        {
            const size_t row = static_cast<size_t>(ix) * static_cast<size_t>(raw_2d_ny_);
            const double cx = raw_2d_origin_.x() + (ix + 0.5) * raw_2d_res_;
            for (int iy = iy0; iy <= iy1; ++iy)
            {
                if (!raw_2d_occ_[row + static_cast<size_t>(iy)])
                    continue;
                const double cy = raw_2d_origin_.y() + (iy + 0.5) * raw_2d_res_;
                if (footprint.intersectsAABB(com, Eigen::Vector2d(cx, cy), half))
                    return false;
            }
        }
        return true;
    }

} // namespace cane_planner
