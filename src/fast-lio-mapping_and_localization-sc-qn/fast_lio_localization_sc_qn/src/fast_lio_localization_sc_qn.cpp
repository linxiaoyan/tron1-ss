#include "fast_lio_localization_sc_qn.h"
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
FastLioLocalizationScQn::FastLioLocalizationScQn(const ros::NodeHandle &n_private):
    nh_(n_private)
{
    ////// ROS params
    // temp vars, only used in constructor
    std::string saved_map_path;
    double map_match_hz;
    MapMatcherConfig mm_config;
    auto &gc = mm_config.gicp_config_;
    auto &lgc = mm_config.local_gicp_config_;
    auto &qc = mm_config.quatro_config_;
    // get params
    /* basic */
    nh_.param<std::string>("/basic/map_frame", map_frame_, "map");
    nh_.param<std::string>("/basic/saved_map", saved_map_path, "/home/mason/kitti.bag");
    nh_.param<double>("/basic/map_match_hz", map_match_hz, 1.0);
    nh_.param<double>("/basic/visualize_voxel_size", voxel_res_, 1.0);
    /* keyframe */
    nh_.param<double>("/keyframe/keyframe_threshold", keyframe_dist_thr_, 1.0);
    nh_.param<int>("/keyframe/num_submap_keyframes", mm_config.num_submap_keyframes_, 5);
    /* match */
    nh_.param<double>("/match/scancontext_max_correspondence_distance",
                      mm_config.scancontext_max_correspondence_distance_,
                      100.0);
    nh_.param<double>("/match/quatro_nano_gicp_voxel_resolution", mm_config.voxel_res_, 0.3);
    /* nano */
    nh_.param<int>("/nano_gicp/thread_number", gc.nano_thread_number_, 0);
    nh_.param<double>("/nano_gicp/icp_score_threshold", gc.icp_score_thr_, 10.0);
    nh_.param<int>("/nano_gicp/correspondences_number", gc.nano_correspondences_number_, 15);
    nh_.param<double>("/nano_gicp/max_correspondence_distance", gc.max_corr_dist_, 0.01);
    nh_.param<int>("/nano_gicp/max_iter", gc.nano_max_iter_, 32);
    nh_.param<double>("/nano_gicp/transformation_epsilon", gc.transformation_epsilon_, 0.01);
    nh_.param<double>("/nano_gicp/euclidean_fitness_epsilon", gc.euclidean_fitness_epsilon_, 0.01);
    nh_.param<int>("/nano_gicp/ransac/max_iter", gc.nano_ransac_max_iter_, 5);
    nh_.param<double>("/nano_gicp/ransac/outlier_rejection_threshold", gc.ransac_outlier_rejection_threshold_, 1.0);
    /* local nano_gicp（局部持续跟踪阶段专用：默认收紧距离与评分阈值以抵抗动态货物干扰） */
    nh_.param<int>("/local_nano_gicp/thread_number", lgc.nano_thread_number_, gc.nano_thread_number_);
    nh_.param<double>("/local_nano_gicp/icp_score_threshold", lgc.icp_score_thr_, 0.35);
    nh_.param<int>("/local_nano_gicp/correspondences_number", lgc.nano_correspondences_number_, 15);
    nh_.param<double>("/local_nano_gicp/max_correspondence_distance", lgc.max_corr_dist_, 1.5);
    nh_.param<int>("/local_nano_gicp/max_iter", lgc.nano_max_iter_, 32);
    nh_.param<double>("/local_nano_gicp/transformation_epsilon", lgc.transformation_epsilon_, 0.01);
    nh_.param<double>("/local_nano_gicp/euclidean_fitness_epsilon", lgc.euclidean_fitness_epsilon_, 0.01);
    nh_.param<int>("/local_nano_gicp/ransac/max_iter", lgc.nano_ransac_max_iter_, 30);
    nh_.param<double>("/local_nano_gicp/ransac/outlier_rejection_threshold", lgc.ransac_outlier_rejection_threshold_, 0.4);
    /* local tracking safety gate & 3-DoF constraint（局部跟踪安全门控与平地约束） */
    nh_.param<bool>("/local_tracking/enforce_2d_correction", enforce_2d_local_correction_, true);
    nh_.param<double>("/local_tracking/max_trans_xy", local_max_trans_xy_, 0.5);
    nh_.param<double>("/local_tracking/max_trans_z", local_max_trans_z_, 0.2);
    nh_.param<double>("/local_tracking/max_tilt_deg", local_max_tilt_deg_, 5.0);
    nh_.param<double>("/local_tracking/max_yaw_deg", local_max_yaw_deg_, 15.0);
    nh_.param<bool>("/local_tracking/enable_auto_relocalization", enable_auto_relocalization_, false);
    nh_.param<int>("/local_tracking/max_failure_count", max_local_failure_count_, 40);
    /* quatro */
    nh_.param<bool>("/quatro/enable", mm_config.enable_quatro_, false);
    nh_.param<bool>("/quatro/optimize_matching", qc.use_optimized_matching_, true);
    nh_.param<double>("/quatro/distance_threshold", qc.quatro_distance_threshold_, 30.0);
    nh_.param<int>("/quatro/max_correspondences", qc.quatro_max_num_corres_, 200);
    nh_.param<double>("/quatro/fpfh_normal_radius", qc.fpfh_normal_radius_, 0.02);
    nh_.param<double>("/quatro/fpfh_radius", qc.fpfh_radius_, 0.04);
    nh_.param<bool>("/quatro/estimating_scale", qc.estimat_scale_, false);
    nh_.param<double>("/quatro/noise_bound", qc.noise_bound_, 0.25);
    nh_.param<double>("/quatro/rotation/gnc_factor", qc.rot_gnc_factor_, 0.25);
    nh_.param<double>("/quatro/rotation/rot_cost_diff_threshold", qc.rot_cost_diff_thr_, 0.25);
    nh_.param<int>("/quatro/rotation/num_max_iter", qc.quatro_max_iter_, 50);
    temp_keyframe_dist_thr_ = keyframe_dist_thr_ ;
    keyframe_dist_thr_ = 0.1;
    ////// Matching init
    map_matcher_ = std::make_shared<MapMatcher>(mm_config);

    ////// Load map
    loadMap(saved_map_path);

    ////// ROS things
    raw_odom_path_.header.frame_id = map_frame_;
    corrected_odom_path_.header.frame_id = map_frame_;
    // publishers
    odom_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/ori_odom", 10, true);
    path_pub_ = nh_.advertise<nav_msgs::Path>("/ori_path", 10, true);
    corrected_odom_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/corrected_odom", 10, true);
    corrected_path_pub_ = nh_.advertise<nav_msgs::Path>("/corrected_path", 10, true);
    corrected_current_pcd_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/corrected_current_pcd", 10, true);
    map_match_pub_ = nh_.advertise<visualization_msgs::Marker>("/map_match", 10, true);
    realtime_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/pose_stamped", 10);
    pubMapOdom = nh_.advertise<nav_msgs::Odometry> ("/odom", 10);
    saved_map_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/saved_map", 10, true);
    relocation_status_pub_ = nh_.advertise<std_msgs::Bool>("/relocation_status", 10, true);
    publishRelocationStatus(false);
    debug_src_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/src", 10);
    debug_dst_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/dst", 10);
    debug_coarse_aligned_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/coarse_aligned_quatro", 10);
    debug_fine_aligned_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/fine_aligned_nano_gicp", 10);
    // subscribers
    sub_odom_ = std::make_shared<message_filters::Subscriber<nav_msgs::Odometry>>(nh_, "/Odometry", 10);
    sub_pcd_ = std::make_shared<message_filters::Subscriber<sensor_msgs::PointCloud2>>(nh_, "/cloud_registered", 10);
    sub_odom_pcd_sync_ = std::make_shared<message_filters::Synchronizer<odom_pcd_sync_pol>>(odom_pcd_sync_pol(10), *sub_odom_, *sub_pcd_);
    sub_odom_pcd_sync_->registerCallback(boost::bind(&FastLioLocalizationScQn::odomPcdCallback, this, _1, _2));
    // Timers at the end
    match_timer_ = nh_.createTimer(ros::Duration(1 / map_match_hz), &FastLioLocalizationScQn::matchingTimerFunc, this);
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/livox/lidar_filter1", 1); 
    ROS_WARN("Main class, starting node...");

    {
        transform_base_pose = Eigen::Matrix4d::Identity();
        transform_base_pose << 1,0,0,0,
                               0,-1,0,0,
                               0,0,-1,0,
                               0,0,0,1;
    }
}

void FastLioLocalizationScQn::odomPcdCallback(const nav_msgs::OdometryConstPtr &odom_msg, const sensor_msgs::PointCloud2ConstPtr &pcd_msg)
{
    PosePcd current_frame = PosePcd(*odom_msg, *pcd_msg, current_keyframe_idx_); // to be checked if keyframe or not
    //// 1. realtime pose = last TF * odom（加锁读取全局修正矩阵，避免多线程读写撕裂）
    Eigen::Matrix4d current_corrected_tf;
    {
        std::lock_guard<std::mutex> lock(tf_mutex_);
        current_corrected_tf = last_corrected_TF_;
    }
    current_frame.pose_corrected_eig_ = current_corrected_tf * current_frame.pose_eig_;
    auto temp_pose_corrected_eig_ = transform_base_pose * current_frame.pose_corrected_eig_ * transform_base_pose.inverse();
    geometry_msgs::PoseStamped current_pose_stamped_ = poseEigToPoseStamped(temp_pose_corrected_eig_, map_frame_);
    
    realtime_pose_pub_.publish(current_pose_stamped_);
    

    // 仅在首次重定位完成后，将关键帧距离阈值从初始 0.1m 恢复为配置值（如 0.4m），加快前期重定位速度
    if (first_relocation_success.load())
    {
        keyframe_dist_thr_ = temp_keyframe_dist_thr_;
    }

    //if(first_relocation_success)
    {
        // 从完整 3D 旋转矩阵中解析纯航向角 yaw 并重新构造单位四元数，
        // 修复原代码直接截断 Quaternion(0, 0, qz, qw) 未归一化导致倾斜时航向畸变或 TF 告警的问题
        tf::Matrix3x3 rot_mat_2d;
        tf::matrixEigenToTF(temp_pose_corrected_eig_.block<3, 3>(0, 0), rot_mat_2d);
        double roll_2d = 0.0, pitch_2d = 0.0, yaw_2d = 0.0;
        rot_mat_2d.getRPY(roll_2d, pitch_2d, yaw_2d);
        tf::Quaternion yaw_quat = tf::createQuaternionFromYaw(yaw_2d);

        tf::Transform transform;
        transform.setOrigin(tf::Vector3(temp_pose_corrected_eig_(0, 3), temp_pose_corrected_eig_(1, 3), 0.0));
        transform.setRotation(yaw_quat);

        broadcaster_.sendTransform(tf::StampedTransform(transform,
                                                    odom_msg->header.stamp,
                                                    map_frame_,
                                                    "body"));

        odomAftMapped.pose.pose.position = current_pose_stamped_.pose.position;
        odomAftMapped.pose.pose.position.z = 0.0;
        // 同步使用归一化后的纯 Yaw 四元数填充 /odom 姿态
        tf::quaternionTFToMsg(yaw_quat, odomAftMapped.pose.pose.orientation);
        odomAftMapped.header.stamp = odom_msg->header.stamp;
        odomAftMapped.header.frame_id = map_frame_;
        odomAftMapped.child_frame_id = "body";
        pubMapOdom.publish(odomAftMapped);



        
        // 创建过滤后的点云
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ptr = current_frame.pcd_.makeShared();

        sensor_msgs::PointCloud2 output_cloud;
        pcl::toROSMsg(*cloud_ptr, output_cloud);
        // output_cloud.header = input_cloud->header;
        Eigen::Matrix4d pose_corrected_eig_ = Eigen::Matrix4d::Identity();
        auto msg = pclToPclRos(transformPcd(*cloud_ptr, transform_base_pose), "body");
        msg.header.stamp = odom_msg->header.stamp;
        msg.header.frame_id ="body";
        pub_.publish(msg);
    }
    
    // pub current scan in corrected pose frame
    corrected_current_pcd_pub_.publish(pclToPclRos(transformPcd(current_frame.pcd_, transform_base_pose * current_frame.pose_corrected_eig_), map_frame_));

    if (!is_initialized_) //// init only once
    {
        // 1. save first keyframe
        {
            std::lock_guard<std::mutex> lock(keyframes_mutex_);
            last_keyframe_ = current_frame;
        }
        current_keyframe_idx_++;
        //// 2. vis
        {
            std::lock_guard<std::mutex> lock(vis_mutex_);
            updateOdomsAndPaths(current_frame);
        }
        is_initialized_ = true;
    }
    else
    {
        //// 1. check if keyframe
        if (checkIfKeyframe(current_frame, last_keyframe_))
        {
            // 2. if so, save
            {
                std::lock_guard<std::mutex> lock(keyframes_mutex_);
                last_keyframe_ = current_frame;
            }
            current_keyframe_idx_++;
            //// 3. vis
            {
                std::lock_guard<std::mutex> lock(vis_mutex_);
                updateOdomsAndPaths(current_frame);
            }
        }
    }
    return;
}

void FastLioLocalizationScQn::matchingTimerFunc(const ros::TimerEvent &event)
{
    // 按 map_match_hz 周期持续上报当前重定位状态（配合 latch，确保新订阅者与状态监控都能及时获取）
    publishRelocationStatus(first_relocation_success.load());

    if (!is_initialized_)
    {
        return;
    }
	
	
    //// 1. copy not processed keyframes
    high_resolution_clock::time_point t1_ = high_resolution_clock::now();
    PosePcd last_keyframe_copy;
    {
        std::lock_guard<std::mutex> lock(keyframes_mutex_);
        last_keyframe_copy = last_keyframe_;
        last_keyframe_.processed_ = true;
    }
    if (last_keyframe_copy.idx_ == 0 || last_keyframe_copy.processed_)
    {
        return; // already processed or initial keyframe
    }

    static int count_failure = 0;
    RegistrationOutput reg_output;
    const bool is_local_tracking = first_relocation_success.load();
    if (!is_local_tracking)
    {
        //// 2. 全局首次重定位分支：ScanContext 候选帧召回 + Quatro 粗配准 + Nano-GICP 精配准
        int closest_keyframe_idx = map_matcher_->fetchClosestKeyframeIdx(last_keyframe_copy, saved_map_from_bag_);
        if (closest_keyframe_idx < 0)
        {
            return; // if no matched candidate
        }
        reg_output = map_matcher_->performMapMatcher(last_keyframe_copy,
                                                     saved_map_from_bag_,
                                                     closest_keyframe_idx);

        // 全局重定位增加极端侧翻防御：平地场景下 Z 轴倾斜角超过 25° 必然为错误配准，直接剔除
        if (reg_output.is_valid_)
        {
            const double cos_tilt = std::max(-1.0, std::min(1.0, reg_output.pose_between_eig_(2, 2)));
            const double tilt_deg = std::acos(cos_tilt) * 180.0 / M_PI;
            if (tilt_deg > 25.0)
            {
                ROS_WARN("[GlobalReloc Gate] Reject flipped global match! tilt=%.2fdeg > 25.0deg.", tilt_deg);
                reg_output.is_valid_ = false;
            }
        }
    }
    else
    {
        //// 2. 局部持续跟踪分支：基于当前估计位置在地图 KD-Tree 中找最近关键帧，构建局部子图并做紧凑型 Nano-GICP
        pcl::PointXYZI search_pt;
        search_pt.x = last_keyframe_copy.pose_corrected_eig_(0, 3);
        search_pt.y = last_keyframe_copy.pose_corrected_eig_(1, 3);
        search_pt.z = last_keyframe_copy.pose_corrected_eig_(2, 3);
        search_pt.intensity = 0.0;
        std::vector<int> nearest_indices;
        std::vector<float> nearest_sqr_dists;
        if (kdtree.nearestKSearch(search_pt, 1, nearest_indices, nearest_sqr_dists) <= 0 || nearest_indices.empty())
        {
            ROS_WARN_THROTTLE(2.0, "[LocalTracking] KD-Tree search returned no nearest keyframe.");
            return;
        }

        // [关键修复] 最后一个参数显式传 false，确保局部跟踪真正拼接前后 num_submap_keyframes 帧的 3D 子图，
        // 避免原先误传 enable_quatro_=true 导致退化为单帧匹配、在死胡同/货位变化时极易配准失败的问题
        const auto &[src_cloud, dst_cloud] = map_matcher_->setSrcAndDstCloud(last_keyframe_copy,
                                                                             saved_map_from_bag_,
                                                                             nearest_indices.front(),
                                                                             map_matcher_->config_.num_submap_keyframes_,
                                                                             map_matcher_->config_.voxel_res_,
                                                                             false);
        // 使用局部跟踪专用 localIcpAlignment（收紧了最大对应距离、RANSAC 外点阈值与得分阈值）
        reg_output = map_matcher_->localIcpAlignment(src_cloud, dst_cloud);

        // 对局部 GICP 结果执行安全门控与平地 3-DoF 投影，防止死胡同/货位变化将位姿拉偏或侧翻
        if (reg_output.is_valid_)
        {
            if (!validateAndConstrainLocalCorrection(last_keyframe_copy.pose_corrected_eig_,
                                                     reg_output.pose_between_eig_))
            {
                reg_output.is_valid_ = false;
            }
        }
        std::cerr << "-------------------submap matches------------------" << std::endl;
    }

    //// 3. handle corrected results
    if (reg_output.is_valid_) // TF the pose with the result of match
    {
        count_failure = 0;
        ROS_INFO("\033[1;32mMap matching accepted. Score: %.3f\033[0m", reg_output.score_);
        
        if (!first_relocation_success.load())
        {
            tf_pose_vec.push_back(reg_output.pose_between_eig_.block<3, 1>(0, 3));
        
            if (tf_pose_vec.size() >= 2)
            {
                if (0.2 > (tf_pose_vec[1] - tf_pose_vec[0]).norm())
                {
                    ROS_INFO("\033[loopclouse success]");
                    relocate_success_flag = true;
                    tf_pose_vec.clear();
                    tf_pose_vec.resize(0);
                }
                else
                {
                    ROS_INFO("\033[reject loopclouse]");
                    std::cout << "first = " << tf_pose_vec[0] << " second = " << tf_pose_vec[1] << std::endl;
                    tf_pose_vec.erase(tf_pose_vec.begin());
                }
            }
        }

        if (relocate_success_flag)
        {
            {
                std::lock_guard<std::mutex> lock(tf_mutex_);
                last_corrected_TF_ = reg_output.pose_between_eig_ * last_corrected_TF_; // update TF
            }
            // 先更新修正变换矩阵再上报重定位成功，保证订阅者收到 true 时位姿与 TF 已对齐
            if (!first_relocation_success.exchange(true))
            {
                publishRelocationStatus(true);
            }
            Eigen::Matrix4d TFed_pose = reg_output.pose_between_eig_ * last_keyframe_copy.pose_corrected_eig_;
            // correct poses in vis data
            {
                auto temp_pose_eig_ = transform_base_pose * TFed_pose * transform_base_pose.inverse();
                std::lock_guard<std::mutex> lock(vis_mutex_);
                if (last_keyframe_copy.idx_ >= 0 &&
                    static_cast<size_t>(last_keyframe_copy.idx_) < corrected_odoms_.points.size() &&
                    static_cast<size_t>(last_keyframe_copy.idx_) < corrected_odom_path_.poses.size())
                {
                    corrected_odoms_.points[last_keyframe_copy.idx_] = pcl::PointXYZ(temp_pose_eig_(0, 3), temp_pose_eig_(1, 3), temp_pose_eig_(2, 3));
                    corrected_odom_path_.poses[last_keyframe_copy.idx_] = poseEigToPoseStamped(temp_pose_eig_, map_frame_);
                }
            }
        }
    }
    else
    {
        count_failure++;
        // 对称仓库默认关闭中途自动退回全图重定位（enable_auto_relocalization_ = false），
        // 避免在死胡同/货位变化区域连续跳过匹配后触发全图 ScanContext 盲搜导致跨通道错误跳转；
        // 跳过匹配期间机器人将直接依赖带 IMU 的 FAST-LIO 里程计平稳驶出局部退化区域。
        if (enable_auto_relocalization_ && count_failure >= max_local_failure_count_)
        {
            ROS_WARN("[LocalTracking] Consecutive failures reached %d, resetting to global relocalization!", count_failure);
            relocate_success_flag = false;
            first_relocation_success.store(false);
            publishRelocationStatus(false);
            count_failure = 0;
        }
        else if (is_local_tracking)
        {
            ROS_WARN("[LocalTracking] Match skipped/failed (score=%.3f, failures=%d). Relying on FAST-LIO odom.",
                     reg_output.score_, count_failure);
        }
    }
    high_resolution_clock::time_point t2_ = high_resolution_clock::now();

    debug_src_pub_.publish(pclToPclRos(map_matcher_->getSourceCloud(), map_frame_));
    debug_dst_pub_.publish(pclToPclRos(map_matcher_->getTargetCloud(), map_frame_));
    debug_coarse_aligned_pub_.publish(pclToPclRos(map_matcher_->getCoarseAlignedCloud(), map_frame_));
    debug_fine_aligned_pub_.publish(pclToPclRos(map_matcher_->getFinalAlignedCloud(), map_frame_));

    // publish odoms and paths
    {
        std::lock_guard<std::mutex> lock(vis_mutex_);
        corrected_odom_pub_.publish(pclToPclRos(corrected_odoms_, map_frame_));
        corrected_path_pub_.publish(corrected_odom_path_);
    }
    odom_pub_.publish(pclToPclRos(raw_odoms_, map_frame_));
    path_pub_.publish(raw_odom_path_);
    // publish saved map
    if (saved_map_vis_switch_ && saved_map_pub_.getNumSubscribers() > 0)
    {
        saved_map_pub_.publish(pclToPclRos(transformPcd(saved_map_pcd_,transform_base_pose), map_frame_));
        saved_map_vis_switch_ = false;
    }
    if (!saved_map_vis_switch_ && saved_map_pub_.getNumSubscribers() == 0)
    {
        saved_map_vis_switch_ = true;
    }
    high_resolution_clock::time_point t3_ = high_resolution_clock::now();
    ROS_INFO("Matching: %.1fms, vis: %.1fms",
             duration_cast<microseconds>(t2_ - t1_).count() / 1e3,
             duration_cast<microseconds>(t3_ - t2_).count() / 1e3);
    return;
}

void FastLioLocalizationScQn::publishRelocationStatus(bool status)
{
    std_msgs::Bool status_msg;
    status_msg.data = status;
    relocation_status_pub_.publish(status_msg);
}

void FastLioLocalizationScQn::updateOdomsAndPaths(const PosePcd &pose_pcd_in)
{
    auto temp_pose_eig_ = transform_base_pose * pose_pcd_in.pose_eig_ * transform_base_pose.inverse();
    auto temp_pose_corrected_eig_ = transform_base_pose * pose_pcd_in.pose_corrected_eig_ * transform_base_pose.inverse();
    raw_odoms_.points.emplace_back(temp_pose_eig_(0, 3),
                               temp_pose_eig_(1, 3),
                               temp_pose_eig_(2, 3));
    corrected_odoms_.points.emplace_back(temp_pose_corrected_eig_(0, 3),
                                         temp_pose_corrected_eig_(1, 3),
                                         temp_pose_corrected_eig_(2, 3));
    raw_odom_path_.poses.emplace_back(poseEigToPoseStamped(temp_pose_eig_, map_frame_));
    corrected_odom_path_.poses.emplace_back(poseEigToPoseStamped(temp_pose_corrected_eig_, map_frame_));
    return;
}

visualization_msgs::Marker FastLioLocalizationScQn::getMatchMarker(const std::vector<std::pair<pcl::PointXYZ, pcl::PointXYZ>> &match_xyz_pairs)
{
    visualization_msgs::Marker edges_;
    edges_.type = 5u;
    edges_.scale.x = 0.2f;
    edges_.header.frame_id = map_frame_;
    edges_.pose.orientation.w = 1.0f;
    edges_.color.r = 1.0f;
    edges_.color.g = 1.0f;
    edges_.color.b = 1.0f;
    edges_.color.a = 1.0f;
    for (size_t i = 0; i < match_xyz_pairs.size(); ++i)
    {
        geometry_msgs::Point p_, p2_;
        p_.x = match_xyz_pairs[i].first.x;
        p_.y = match_xyz_pairs[i].first.y;
        p_.z = match_xyz_pairs[i].first.z;
        p2_.x = match_xyz_pairs[i].second.x;
        p2_.y = match_xyz_pairs[i].second.y;
        p2_.z = match_xyz_pairs[i].second.z;
        edges_.points.push_back(p_);
        edges_.points.push_back(p2_);
    }
    return edges_;
}

bool FastLioLocalizationScQn::checkIfKeyframe(const PosePcd &pose_pcd_in, const PosePcd &latest_pose_pcd)
{
    return keyframe_dist_thr_ < (latest_pose_pcd.pose_corrected_eig_.block<3, 1>(0, 3) - pose_pcd_in.pose_corrected_eig_.block<3, 1>(0, 3)).norm();
}

bool FastLioLocalizationScQn::validateAndConstrainLocalCorrection(const Eigen::Matrix4d &pose_before,
                                                                  Eigen::Matrix4d &pose_between) const
{
    // 1. 计算本次局部 GICP 纠偏后，机器人在地图坐标系下的实际新位姿
    //    注意：不能直接对 pose_between 的平移列做阈值判断，因为 pose_between 是绕地图原点的左乘变换；
    //    当机器人远离地图原点（例如 50m）时，即使仅修正 2° 航向角，其平移列也会因杠杆效应放大到约 2m。
    //    因此必须用 (pose_after - pose_before) 评估机器人本体真实的位移跳变。
    const Eigen::Matrix4d pose_after = pose_between * pose_before;
    const Eigen::Vector3d delta_pos = pose_after.block<3, 1>(0, 3) - pose_before.block<3, 1>(0, 3);
    const double delta_xy = std::hypot(delta_pos.x(), delta_pos.y());
    const double delta_z = std::abs(delta_pos.z());

    // 2. 通过旋转矩阵 R_delta(2,2) 直接计算 Z 轴倾斜角（无欧拉角万向节锁，能直接拦截 90° 侧翻配准）
    //    纯航向旋转时 R_delta(2,2) == 1.0 (tilt = 0°)；发生 90° 侧翻时 R_delta(2,2) ≈ 0.0 (tilt = 90°)
    const Eigen::Matrix3d rot_delta = pose_between.block<3, 3>(0, 0);
    const double cos_tilt = std::max(-1.0, std::min(1.0, rot_delta(2, 2)));
    const double tilt_deg = std::acos(cos_tilt) * 180.0 / M_PI;

    // 3. 在小倾斜角下安全提取纯航向角增量 d_yaw
    const double delta_yaw_rad = std::atan2(rot_delta(1, 0), rot_delta(0, 0));
    const double delta_yaw_deg = std::abs(delta_yaw_rad) * 180.0 / M_PI;

    // 4. 安全门控检查：任一维度超限则判定为异常配准（如死胡同货位变化导致 GICP 误吸附），
    //    直接拒收本次结果，沿用 FAST-LIO（激光+IMU）里程计推算，宁可跳过也不接受错误纠偏
    if (delta_xy > local_max_trans_xy_ ||
        delta_z > local_max_trans_z_ ||
        tilt_deg > local_max_tilt_deg_ ||
        delta_yaw_deg > local_max_yaw_deg_)
    {
        ROS_WARN("[LocalTracking Gate] Reject abnormal GICP correction! "
                 "d_xy=%.3fm (max %.2f), d_z=%.3fm (max %.2f), "
                 "tilt=%.2fdeg (max %.1f), d_yaw=%.2fdeg (max %.1f). Keep FAST-LIO odom.",
                 delta_xy, local_max_trans_xy_,
                 delta_z, local_max_trans_z_,
                 tilt_deg, local_max_tilt_deg_,
                 delta_yaw_deg, local_max_yaw_deg_);
        return false;
    }

    // 5. 平地 3-DoF 约束投影：仅保留 (x, y, yaw) 修正，强制置零 Roll/Pitch/Z 轴纠偏增量，
    //    防止微小倾斜误差累乘进 last_corrected_TF_，彻底杜绝 3D 位姿侧翻
    if (enforce_2d_local_correction_)
    {
        const Eigen::Matrix3d rot_yaw = Eigen::AngleAxisd(delta_yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        Eigen::Vector3d pos_after_2d = pose_after.block<3, 1>(0, 3);
        pos_after_2d.z() = pose_before(2, 3); // 保持原 Z 高度不变（dz = 0）

        // 反算等价左乘矩阵 T_2d，使其作用在 pose_before 上时旋转为 rot_yaw * R_before、位置为 pos_after_2d
        Eigen::Matrix4d pose_between_2d = Eigen::Matrix4d::Identity();
        pose_between_2d.block<3, 3>(0, 0) = rot_yaw;
        pose_between_2d.block<3, 1>(0, 3) = pos_after_2d - rot_yaw * pose_before.block<3, 1>(0, 3);
        pose_between = pose_between_2d;
    }

    return true;
}

void FastLioLocalizationScQn::loadMap(const std::string &saved_map_path)
{
    rosbag::Bag bag;

    bag.open(saved_map_path, rosbag::bagmode::Read);

    rosbag::View view1(bag, rosbag::TopicQuery("/keyframe_pcd"));
    rosbag::View view2(bag, rosbag::TopicQuery("/keyframe_pose"));
    std::vector<sensor_msgs::PointCloud2> load_pcd_vec;
    std::vector<geometry_msgs::PoseStamped> load_pose_vec;
    for (const rosbag::MessageInstance &pcd_msg : view1)
    {
        sensor_msgs::PointCloud2::ConstPtr pcd_msg_ptr = pcd_msg.instantiate<sensor_msgs::PointCloud2>();
        if (pcd_msg_ptr != nullptr)
        {
            load_pcd_vec.push_back(*pcd_msg_ptr);
        }
    }
    for (const rosbag::MessageInstance &pose_msg : view2)
    {
        geometry_msgs::PoseStamped::ConstPtr pose_msg_ptr = pose_msg.instantiate<geometry_msgs::PoseStamped>();
        if (pose_msg_ptr != nullptr)
        {
            load_pose_vec.push_back(*pose_msg_ptr);
        }
    }
    if (load_pcd_vec.size() != load_pose_vec.size())
    {
        ROS_ERROR("WRONG BAG FILE!!!!!");
    }
    for (size_t i = 0; i < load_pose_vec.size(); ++i)
    {
        saved_map_from_bag_.push_back(PosePcdReduced(load_pose_vec[i], load_pcd_vec[i], i));
        saved_map_pcd_ += transformPcd(saved_map_from_bag_[i].pcd_, saved_map_from_bag_[i].pose_eig_);
        map_matcher_->updateScancontext(saved_map_from_bag_[i].pcd_); // note: update scan context for loop candidate detection
    }

    pose_cloud.reset(new pcl::PointCloud<pcl::PointXYZI>) ;
    for (const auto& item : saved_map_from_bag_) {
        pcl::PointXYZI pt;
        pt.x = item.pose_eig_(0,3);
        pt.y = item.pose_eig_(1,3);
        pt.z = item.pose_eig_(2,3);
        pt.intensity = static_cast<float>(pose_cloud->size());  // 用 intensity 存 index
        pose_cloud->push_back(pt);
    }
    kdtree.setInputCloud(pose_cloud);

    saved_map_pcd_ = *voxelizePcd(saved_map_pcd_, voxel_res_);
    bag.close();
    return;
}
