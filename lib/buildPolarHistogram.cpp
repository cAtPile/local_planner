void LocalPlanner::buildPolarHistogram() {
    // 1. 初始化极坐标扇区
    polar_sectors.clear();
    float sector_angle = 2 * M_PI / vfh_params.sector_count;  // 每个扇区的角度(rad)
    
    for (int i = 0; i < vfh_params.sector_count; ++i) {
        PolarSector sector;
        sector.index = i;
        sector.angle_min = -M_PI + i * sector_angle;  // 角度范围: -π ~ π
        sector.angle_max = -M_PI + (i + 1) * sector_angle;
        sector.obstacle_density = 0.0f;
        sector.is_safe = false;
        polar_sectors.push_back(sector);
    }

    // 2. 处理点云数据，计算每个扇区的障碍物密度
    if (obstacle_cloud.empty()) {
        ROS_WARN_THROTTLE(1.0, "No obstacle points received, histogram is empty");
        return;
    }

    // 获取当前位置作为原点
    Eigen::Vector3f current_pos(
        current_pose.pose.position.x,
        current_pose.pose.position.y,
        current_pose.pose.position.z
    );

    for (const auto& point : obstacle_cloud) {
        // 转换为 Eigen 向量便于计算
        Eigen::Vector3f obs_point(point.x, point.y, point.z);
        Eigen::Vector3f rel_pos = obs_point - current_pos;  // 障碍物相对当前位置的坐标

        // 过滤超出传感器范围或过近的点
        float distance = rel_pos.norm();
        if (distance < vfh_params.min_sensor_range || distance > vfh_params.max_sensor_range) {
            continue;
        }

        // 过滤高度差过大的点（只关注水平面上的障碍物）
        if (fabs(rel_pos.z()) > vfh_params.safety_radius) {
            continue;
        }

        // 计算障碍物在水平面上的方向角（相对于机体坐标系x轴）
        float angle = atan2(rel_pos.y(), rel_pos.x());  // 范围: -π ~ π

        // 计算障碍物距离权重（越近权重越大）
        float distance_weight = 1.0f - (distance / vfh_params.max_sensor_range);

        // 找到对应的扇区并累加障碍物密度
        int sector_idx = findSectorIndex(angle);
        if (sector_idx >= 0 && sector_idx < vfh_params.sector_count) {
            // 密度累加：基础值100 * 距离权重，确保近距离障碍物影响更大
            polar_sectors[sector_idx].obstacle_density += 100.0f * distance_weight;
        }
    }

    // 3. 平滑直方图（减少噪声影响）
    std::vector<float> smoothed_densities(vfh_params.sector_count, 0.0f);
    for (int i = 0; i < vfh_params.sector_count; ++i) {
        // 每个扇区的密度由自身和相邻扇区加权平均得到
        int prev = (i - 1 + vfh_params.sector_count) % vfh_params.sector_count;
        int next = (i + 1) % vfh_params.sector_count;
        
        smoothed_densities[i] = 
            (1 - 2 * vfh_params.smoothing_factor) * polar_sectors[i].obstacle_density +
            vfh_params.smoothing_factor * (polar_sectors[prev].obstacle_density + polar_sectors[next].obstacle_density);
    }

    // 4. 标记安全扇区（密度低于阈值）
    for (int i = 0; i < vfh_params.sector_count; ++i) {
        polar_sectors[i].obstacle_density = smoothed_densities[i];
        polar_sectors[i].is_safe = (smoothed_densities[i] < vfh_params.histogram_threshold);
    }

    // 5. 发布直方图用于可视化（可选）
    // 这里可以将histogram数据转换为可视化消息发布
    ROS_DEBUG("Histogram built: %d sectors processed", vfh_params.sector_count);
}

// 辅助函数：根据角度找到对应的扇区索引
int LocalPlanner::findSectorIndex(float angle_rad) {
    // 确保角度在 [-π, π] 范围内
    angle_rad = fmod(angle_rad + M_PI, 2 * M_PI) - M_PI;
    if (angle_rad < -M_PI) angle_rad += 2 * M_PI;

    float sector_angle = 2 * M_PI / vfh_params.sector_count;
    int index = static_cast<int>((angle_rad + M_PI) / sector_angle);
    
    // 边界检查
    if (index < 0) return 0;
    if (index >= vfh_params.sector_count) return vfh_params.sector_count - 1;
    return index;
}
