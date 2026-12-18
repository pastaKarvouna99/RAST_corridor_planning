//
// Created by clarence on 2021/4/12.
//

#include "rclcpp/rclcpp.hpp"
#include "dsp_map/dsp_map.h"
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include "gazebo_msgs/msg/model_states.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <queue>
#include "std_msgs/msg/float32_multi_array.hpp"
#include <map>
#include <cmath>
#include <geometry_msgs/msg/point.hpp>

using namespace std;

DSPMap my_map;

queue<double> pose_att_time_queue;
queue<Eigen::Vector3d> uav_position_global_queue;
queue<Eigen::Quaternionf> uav_att_global_queue;

const unsigned int MAX_POINT_NUM = 5000;
float point_clouds[MAX_POINT_NUM*3];

float x_min = -MAP_LENGTH_VOXEL_NUM * VOXEL_RESOLUTION / 2;
float x_max = MAP_LENGTH_VOXEL_NUM * VOXEL_RESOLUTION / 2;
float y_min = -MAP_WIDTH_VOXEL_NUM * VOXEL_RESOLUTION / 2;
float y_max = MAP_WIDTH_VOXEL_NUM * VOXEL_RESOLUTION / 2;
float z_min = -MAP_HEIGHT_VOXEL_NUM * VOXEL_RESOLUTION / 2;
float z_max = MAP_HEIGHT_VOXEL_NUM * VOXEL_RESOLUTION / 2;

rclcpp::Node::SharedPtr n;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr map_center_pub;
rclcpp::Publisher<gazebo_msgs::msg::ModelStates>::SharedPtr gazebo_model_states_pub;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr future_risk_pub;
rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr future_risk_full_array_pub;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr current_marker_pub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr fov_pub;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cluster_status_pub;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cluster_velocity_pub;
gazebo_msgs::msg::ModelStates ground_truth_model_states;

Eigen::Vector3d uav_position_global;
Eigen::Quaternionf uav_att_global;

float res = 0.15;  // Smaller res will get better tracking result but is slow.
bool state_locked = false;
double max_differentiated_current_a = 3.0;

bool rviz_map_center_locked = false;

bool position_received = false;


void actorPublish(const vector<Eigen::Vector3d> &actors)
{

    if(actors.empty()) return;

    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker marker;

    marker.header.frame_id = "map";
    marker.header.stamp = n->now();
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.ns = "actors";

    marker.scale.x = 0.4;
    marker.scale.y = 0.4;
    marker.scale.z = 1.7;
    marker.color.a = 0.6;
    marker.color.r = 0.3;
    marker.color.g = 0.3;
    marker.color.b = 0.9;

    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

    for(int i=0; i<actors.size(); ++i)
    {
        marker.id = i;
        marker.pose.position.x = actors[i].x();
        marker.pose.position.y = actors[i].y();
        marker.pose.position.z = actors[i].z();
        marker_array.markers.push_back(marker);
    }

    current_marker_pub->publish(marker_array);
}


static void rotateVectorByQuaternion(geometry_msgs::msg::Point &vector, Eigen::Quaternionf att)
{
    //Lazy. Use Eigen directly
    Eigen::Quaternionf ori_vector_quaternion, vector_quaternion;
    ori_vector_quaternion.w() = 0;
    ori_vector_quaternion.x() = vector.x;
    ori_vector_quaternion.y() = vector.y;
    ori_vector_quaternion.z() = vector.z;

    vector_quaternion = att * ori_vector_quaternion * att.inverse();
    vector.x = vector_quaternion.x();
    vector.y = vector_quaternion.y();
    vector.z = vector_quaternion.z();
}


void showFOV(Eigen::Vector3d &position, Eigen::Quaternionf &att, double angle_h, double angle_v, double length){
    geometry_msgs::msg::Point p_cam;
    p_cam.x = 0;
    p_cam.y = 0;
    p_cam.z = 0;

    geometry_msgs::msg::Point p1, p2, p3, p4;

    const double h = length * tan(angle_h / 2.0);
    const double v = length * tan(angle_v / 2.0);

    p1.x = length;
    p1.y = h;
    p1.z = v;

    p2.x = length;
    p2.y = -h;
    p2.z = v;

    p3.x = length;
    p3.y = h;
    p3.z = -v;

    p4.x = length;
    p4.y = -h;
    p4.z = -v;

    rotateVectorByQuaternion(p1, att);
    rotateVectorByQuaternion(p2, att);
    rotateVectorByQuaternion(p3, att);
    rotateVectorByQuaternion(p4, att);

    visualization_msgs::msg::Marker fov;
    fov.header.frame_id = "map";
    fov.header.stamp = n->now();

    // Update FOV position
    fov.pose.position.x = position.x();
    fov.pose.position.y = position.y();
    fov.pose.position.z = position.z();
    fov.pose.orientation.w = 1.0;

    fov.action = visualization_msgs::msg::Marker::ADD;
    fov.ns = "lines_and_points";
    fov.id = 999;
    fov.type = 4;

    fov.scale.x = 0.1;
    fov.scale.y = 0.1;
    fov.scale.z = 0.1;

    fov.color.r = 0.8;
    fov.color.g = 0.5;
    fov.color.b = 0.5;
    fov.color.a = 0.8;
    fov.lifetime = rclcpp::Duration::from_seconds(0.0);

    fov.points.push_back(p1);
    fov.points.push_back(p2);
    fov.points.push_back(p_cam);
    fov.points.push_back(p4);
    fov.points.push_back(p3);
    fov.points.push_back(p_cam);
    fov.points.push_back(p1);
    fov.points.push_back(p3);
    fov.points.push_back(p4);
    fov.points.push_back(p2);
    fov_pub->publish(fov);
}

int inRange(float &low, float &high, float &x)
{
    if(x > low && x < high){
        return 1;
    }else{
        return 0;
    }
}

void colorAssign(int &r, int &g, int &b, float v, float value_min=0.f, float value_max=1.f, int reverse_color=0)
{
    v = std::max(v, value_min);
    v = std::min(v, value_max);

    float v_range = value_max - value_min;
    int value = floor((v - value_min) / v_range * 240); // Mapping 0~1.0 to 0~240
    value = std::min(value, 240);

    if(reverse_color){
        value = 240 - value;
    }

    int section = value / 60;
    float float_key = (value % 60) / (float)60 * 255;
    int key = floor(float_key);
    int nkey = 255 - key;

    switch(section) {
        case 0: // G increase
            r = 255;
            g = key;
            b = 0;
            break;
        case 1: // R decrease
            r = nkey;
            g = 255;
            b = 0;
            break;
        case 2: // B increase
            r = 0;
            g = 255;
            b = key;
            break;
        case 3: // G decrease
            r = 0;
            g = nkey;
            b = 255;
            break;
        case 4:
            r = 0;
            g = 0;
            b = 255;
            break;
        default: // White
            r = 255;
            g = 255;
            b = 255;
    }

}

void publishClusterVelocities(
    const pcl::PointCloud<pcl::PointXYZINormal>& cloud,
    const std_msgs::msg::Header& header)
{
    struct ClusterData {
        Eigen::Vector3d position_sum =
            Eigen::Vector3d::Zero();

        Eigen::Vector3d velocity =
            Eigen::Vector3d::Zero();

        int count = 0;
    };

    std::map<float, ClusterData> clusters;

    for(const auto& p : cloud){

        // Ignore points explicitly classified as static.
        if(p.intensity <= 0.f)
            continue;

        // Ignore invalid or unmatched velocity estimates.
        if(!std::isfinite(p.normal_x) ||
           !std::isfinite(p.normal_y) ||
           !std::isfinite(p.normal_z))
            continue;

        Eigen::Vector3d velocity(
            p.normal_x,
            p.normal_y,
            p.normal_z
        );

        // DSP rejects velocities above 5 m/s.
        // This also excludes the -10000 sentinel values.
        if(velocity.norm() > 5.01)
            continue;

        auto& cluster = clusters[p.intensity];

        cluster.position_sum += Eigen::Vector3d(
            p.x, p.y, p.z
        );

        cluster.velocity = velocity;
        cluster.count++;
    }

    visualization_msgs::msg::MarkerArray markers;

    // Remove arrows from the previous observation.
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header = header;
    clear_marker.action =
        visualization_msgs::msg::Marker::DELETEALL;

    markers.markers.push_back(clear_marker);

    int id = 0;

    for(const auto& entry : clusters){

        const auto& cluster = entry.second;

        double speed = cluster.velocity.norm();

        // Visualization threshold only.
        if(speed < 0.1)
            continue;

        Eigen::Vector3d centroid =
            cluster.position_sum / cluster.count;

        // Arrow length corresponds to one second of motion.
        Eigen::Vector3d endpoint =
            centroid + cluster.velocity;

        visualization_msgs::msg::Marker arrow;

        arrow.header = header;
        arrow.ns = "cluster_velocities";
        arrow.id = id++;

        arrow.type =
            visualization_msgs::msg::Marker::ARROW;

        arrow.action =
            visualization_msgs::msg::Marker::ADD;

        arrow.pose.orientation.w = 1.0;

        geometry_msgs::msg::Point start;
        start.x = centroid.x();
        start.y = centroid.y();
        start.z = centroid.z();

        geometry_msgs::msg::Point end;
        end.x = endpoint.x();
        end.y = endpoint.y();
        end.z = endpoint.z();

        arrow.points.push_back(start);
        arrow.points.push_back(end);

        arrow.scale.x = 0.06;  // Shaft diameter
        arrow.scale.y = 0.14;  // Head diameter
        arrow.scale.z = 0.18;  // Head length

        arrow.color.r = 1.0;
        arrow.color.g = 0.1;
        arrow.color.b = 0.1;
        arrow.color.a = 1.0;

        markers.markers.push_back(arrow);
    }

    cluster_velocity_pub->publish(markers);
}

pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>());
geometry_msgs::msg::PoseStamped map_pose_global;
void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
{
    if(!position_received){
        return;
    }

    /// Simple synchronizer
    Eigen::Vector3d uav_position = uav_position_global;
    Eigen::Quaternionf uav_att = uav_att_global;

    static Eigen::Quaternionf quad_last_popped(-10.f, -10.f, -10.f, -10.f);
    static Eigen::Vector3d position_last_popped(-10000.f, -10000.f, -10000.f);
    static double last_popped_time = 0.0;

    rclcpp::Rate loop_rate(500);
    while(state_locked){
        loop_rate.sleep();
    }
    state_locked = true;

    while(!pose_att_time_queue.empty()){   //Synchronize pose by queue
        double time_stamp_pose = pose_att_time_queue.front();
        if(time_stamp_pose >= rclcpp::Time(cloud->header.stamp).seconds()){
            uav_att = uav_att_global_queue.front();
            uav_position = uav_position_global_queue.front();

            // linear interpolation
            if(quad_last_popped.x() >= -1.f){
                double time_interval_from_last_time = time_stamp_pose - last_popped_time;
                double time_interval_cloud = rclcpp::Time(cloud->header.stamp).seconds() - last_popped_time;
                double factor = time_interval_cloud / time_interval_from_last_time;
                uav_att = quad_last_popped.slerp(factor, uav_att);
                uav_position = position_last_popped * (1.0 - factor) + uav_position*factor;
            }

            RCLCPP_INFO_THROTTLE(
                n->get_logger(),
                *n->get_clock(),
                3000,
                "cloud mismatch time = %lf",
                rclcpp::Time(cloud->header.stamp).seconds() - time_stamp_pose
            );

            break;
        }

        quad_last_popped = uav_att_global_queue.front();
        position_last_popped = uav_position_global_queue.front();
        last_popped_time = time_stamp_pose;

        pose_att_time_queue.pop();
        uav_att_global_queue.pop();
        uav_position_global_queue.pop();
    }
    state_locked = false;
    // Camera extrinsic translation in the UAV body frame.
    const Eigen::Vector3d camera_offset_body(
        0.18, 0.0, -0.08
    );

    // Camera position in world coordinates.
    const Eigen::Vector3d camera_position =
        uav_position +
        uav_att.cast<double>() * camera_offset_body;

    /// Point cloud process
    double this_time = rclcpp::Time(cloud->header.stamp).seconds();

    // convert cloud to pcl form
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*cloud, *cloud_in);

    // down-sample for all
    pcl::VoxelGrid<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud_in);
    sor.setLeafSize(res, res, res);
    sor.filter(*cloud_filtered);

    int useful_point_num = 0;
    for(int i=0; i<cloud_filtered->width; i++){
        float x = cloud_filtered->points.at(i).z;
        float y = -cloud_filtered->points.at(i).x;
        float z = -cloud_filtered->points.at(i).y;

        // Reject invalid points and points behind the camera.
        if(!std::isfinite(x) ||
            !std::isfinite(y) ||
            !std::isfinite(z) ||
            x <= 0.f)
        {
            continue;
        }

        // Match DSP's internal observation pyramid boundaries.
        const float horizontal_angle = std::atan2(y, x);
        const float vertical_angle = std::atan2(z, x);

        constexpr float deg_to_rad =
            3.14159265358979323846f / 180.f;

        if(std::abs(horizontal_angle) >= half_fov_h * deg_to_rad ||
            std::abs(vertical_angle) >= half_fov_v * deg_to_rad)
        {
            continue;
        }

        if(inRange(x_min, x_max, x) && inRange(y_min, y_max, y) && inRange(z_min, z_max, z))
        {
            point_clouds[useful_point_num*3] = x;
            point_clouds[useful_point_num*3+1] = y;
            point_clouds[useful_point_num*3+2] = z;
            ++ useful_point_num;

            if(useful_point_num >= MAX_POINT_NUM){
                break;
            }
        }
    }

    /// Update
    clock_t start1, finish1;
    start1 = clock();

    std::cout << "uav_position="<<uav_position.x() <<", "<<uav_position.y()<<", "<<uav_position.z()<<endl;

    if(!my_map.update(useful_point_num, 3, point_clouds,
                  camera_position.x(), camera_position.y(),
                  camera_position.z(), this_time,
                  uav_att.w(), uav_att.x(),
                  uav_att.y(), uav_att.z())){
        return;
    }

    /// Display update time
    finish1 = clock();
    double duration1 = (double)(finish1 - start1) / CLOCKS_PER_SEC;
    printf( "****** Map update time %f seconds\n", duration1);

    static double total_time = 0.0;
    static int update_times = 0;

    total_time += duration1;
    update_times ++;
    printf( "****** Map avg time %f seconds\n \n", total_time / update_times);


    /// Get occupancy status
    clock_t start2, finish2;   start2 = clock();

    int occupied_num=0;
    pcl::PointCloud<pcl::PointXYZ> cloud_to_publish;
    sensor_msgs::msg::PointCloud2 cloud_to_pub_transformed;
    static float risk_maps[VOXEL_NUM][RISK_MAP_NUMBER];

    my_map.getOccupancyMapWithRiskMaps(occupied_num, cloud_to_publish, &risk_maps[0][0], 0.2); //0.25

    if(!rviz_map_center_locked){
        for(auto &p : cloud_to_publish){
            p.x += camera_position.x();
            p.y += camera_position.y();
            p.z += camera_position.z();
        }
    }


    /// Publish future status with multi-array
    std_msgs::msg::Float32MultiArray future_risk_array_msg;
    std_msgs::msg::MultiArrayDimension future_risk_array_dimension;
    future_risk_array_dimension.size = VOXEL_NUM;
    future_risk_array_dimension.stride = RISK_MAP_NUMBER;
    future_risk_array_msg.layout.dim.push_back(future_risk_array_dimension);


    future_risk_array_msg.data.reserve(VOXEL_NUM*RISK_MAP_NUMBER + 3);
    for(int i=0; i<VOXEL_NUM; ++i){
        for(int j=0; j<RISK_MAP_NUMBER; ++j){
            future_risk_array_msg.data.push_back(risk_maps[i][j]);
        }
    }

    future_risk_array_msg.data.push_back(camera_position.x());
    future_risk_array_msg.data.push_back(camera_position.y());
    future_risk_array_msg.data.push_back(camera_position.z());

    future_risk_full_array_pub->publish(future_risk_array_msg);


    finish2 = clock();
    double duration2 = (double)(finish2 - start2) / CLOCKS_PER_SEC;
    printf( "****** Map publish time %f seconds\n \n", duration2);


    /// Publish Point cloud and center position
    pcl::toROSMsg(cloud_to_publish, cloud_to_pub_transformed);
    cloud_to_pub_transformed.header.frame_id = "map";
    cloud_to_pub_transformed.header.stamp = cloud->header.stamp;
    cloud_pub->publish(cloud_to_pub_transformed);

    map_pose_global.header.stamp = cloud_to_pub_transformed.header.stamp;
    map_pose_global.pose.position.x = camera_position.x();
    map_pose_global.pose.position.y = camera_position.y();
    map_pose_global.pose.position.z = camera_position.z();
    map_pose_global.pose.orientation.x = uav_att.x();
    map_pose_global.pose.orientation.y = uav_att.y();
    map_pose_global.pose.orientation.z = uav_att.z();
    map_pose_global.pose.orientation.w = uav_att.w();
    map_center_pub->publish(map_pose_global);


    /// Publish future risk status of one layer
    pcl::PointCloud<pcl::PointXYZRGB> future_risk_cloud;

    static const int z_index_to_show =
        MAP_HEIGHT_VOXEL_NUM / 2 - 1;

    for(int j=0; j<MAP_WIDTH_VOXEL_NUM; ++j){
        for(int i=0; i<MAP_LENGTH_VOXEL_NUM; ++i){

            int index_this =
                z_index_to_show *
                MAP_WIDTH_VOXEL_NUM *
                MAP_LENGTH_VOXEL_NUM
                + j * MAP_LENGTH_VOXEL_NUM + i;

            for(int n=0; n<RISK_MAP_NUMBER; ++n){

                pcl::PointXYZRGB p_this;

                float x_offset = (float)n * 12.f;

                my_map.getVoxelPositionFromIndexPublic(
                    index_this,
                    p_this.x,
                    p_this.y,
                    p_this.z
                );

                p_this.x += x_offset;

                float weight_this = risk_maps[index_this][n];

                int r, g, b;
                colorAssign(r, g, b, weight_this, 0.f, 0.1f, 1);

                p_this.r = r;
                p_this.g = g;
                p_this.b = b;

                future_risk_cloud.push_back(p_this);
            }
        }
    }

    sensor_msgs::msg::PointCloud2 cloud_future_transformed;

    pcl::toROSMsg(
        future_risk_cloud,
        cloud_future_transformed
    );

    cloud_future_transformed.header.frame_id = "map";
    cloud_future_transformed.header.stamp = cloud->header.stamp;

    future_risk_pub->publish(cloud_future_transformed);

    /// Publish clustered points for visualization

    pcl::PointCloud<pcl::PointXYZINormal> cluster_cloud;

    my_map.getKMClusterResult(cluster_cloud);

    sensor_msgs::msg::PointCloud2 cluster_msg;

    pcl::toROSMsg(cluster_cloud, cluster_msg);

    cluster_msg.header.frame_id = "map";
    cluster_msg.header.stamp = cloud->header.stamp;

    cluster_status_pub->publish(cluster_msg);
    publishClusterVelocities(
        cluster_cloud,
        cluster_msg.header
    );
}


static void split(const string& s, vector<string>& tokens, const string& delimiters = " ")
{
    string::size_type lastPos = s.find_first_not_of(delimiters, 0);
    string::size_type pos = s.find_first_of(delimiters, lastPos);
    while (string::npos != pos || string::npos != lastPos) {
        tokens.push_back(s.substr(lastPos, pos - lastPos));
        lastPos = s.find_first_not_of(delimiters, pos);
        pos = s.find_first_of(delimiters, lastPos);
    }
}


// Line 496
void simObjectStateCallback(
    const gazebo_msgs::msg::ModelStates& msg)
{
    ground_truth_model_states = msg;

    vector<Eigen::Vector3d> actor_visualization_points;

    for(int i=0; i<msg.name.size(); ++i)
    {
        vector<string> name_splited;
        split(msg.name[i], name_splited, "_");
        if(name_splited[0] == "actor"){
            Eigen::Vector3d p;

            if(rviz_map_center_locked){
                p.x() = msg.pose[i].position.x - uav_position_global.x();
                p.y() = msg.pose[i].position.y - uav_position_global.y();
                p.z() = msg.pose[i].position.z - uav_position_global.z();
            }else{
                p.x() = msg.pose[i].position.x;
                p.y() = msg.pose[i].position.y;
                p.z() = msg.pose[i].position.z;
            }

            actor_visualization_points.push_back(p);
        }
    }
    actorPublish(actor_visualization_points);
    gazebo_model_states_pub->publish(ground_truth_model_states);
}

void simPoseCallback(const geometry_msgs::msg::PoseStamped &msg)
{
    if(!state_locked)
    {
        state_locked = true;
        uav_position_global.x() = msg.pose.position.x;
        uav_position_global.y() = msg.pose.position.y;
        uav_position_global.z() = msg.pose.position.z;

        uav_att_global.x() = msg.pose.orientation.x;
        uav_att_global.y() = msg.pose.orientation.y;
        uav_att_global.z() = msg.pose.orientation.z;
        uav_att_global.w() = msg.pose.orientation.w;

        uav_position_global_queue.push(uav_position_global);
        uav_att_global_queue.push(uav_att_global);
        pose_att_time_queue.push(rclcpp::Time(msg.header.stamp).seconds());
//        ROS_INFO("Pose updated");

        position_received = true;
    }

    state_locked = false;

    Eigen::Vector3d camera_position =
        uav_position_global +
        uav_att_global.cast<double>() *
        Eigen::Vector3d(0.18, 0.0, -0.08);

    showFOV(
        camera_position,
        uav_att_global,
        half_fov_h * 2.0 * M_PI / 180.0,
        half_fov_v * 2.0 * M_PI / 180.0,
        5.0
    );
}


float localization_stddev = 0.f;
float observation_stddev = 0.05f;
void getParameterList(const rclcpp::Node::SharedPtr& nh) {
    rviz_map_center_locked = nh->declare_parameter(
        "rviz_map_center_locked", rviz_map_center_locked);

    localization_stddev = nh->declare_parameter(
        "localization_stddev", localization_stddev);

    observation_stddev = nh->declare_parameter(
        "observation_stddev", observation_stddev);
}


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    n = rclcpp::Node::make_shared("map_sim_example");
        getParameterList(n);

    /// Initialize map
    my_map.setPredictionVariance(0.05, 0.05);  //0.1, 0.1
    my_map.setObservationStdDev(observation_stddev);
    my_map.setLocalizationStdDev(localization_stddev);

    my_map.setNewBornParticleNumberofEachPoint(20); //30
    my_map.setNewBornParticleWeight(0.0001); //0.01
    DSPMap::setOriginalVoxelFilterResolution(res);

    auto cloud_group = n->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    auto pose_group = n->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    auto object_group = n->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions cloud_options;
    cloud_options.callback_group = cloud_group;

    rclcpp::SubscriptionOptions pose_options;
    pose_options.callback_group = pose_group;

    rclcpp::SubscriptionOptions object_options;
    object_options.callback_group = object_group;

    auto object_states_sub =
        n->create_subscription<gazebo_msgs::msg::ModelStates>(
            "/gazebo/model_states",
            rclcpp::QoS(1),
            simObjectStateCallback,
            object_options);

    auto point_cloud_sub =
        n->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera_front/depth/points",
            rclcpp::QoS(1),
            cloudCallback,
            cloud_options);

    auto pose_sub =
        n->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/mavros/local_position/pose",
            rclcpp::QoS(1),
            simPoseCallback,
            pose_options);

    const auto latched_qos = rclcpp::QoS(1).transient_local();
    const auto regular_qos = rclcpp::QoS(1);

    cloud_pub = n->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/my_map/cloud_ob", latched_qos);

    map_center_pub = n->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/my_map/map_center", latched_qos);

    gazebo_model_states_pub = n->create_publisher<gazebo_msgs::msg::ModelStates>(
        "/my_map/model_states", latched_qos);

    future_risk_pub = n->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/my_map/future_risk", latched_qos);

    future_risk_full_array_pub = n->create_publisher<std_msgs::msg::Float32MultiArray>(
        "/my_map/future_risk_full_array", latched_qos);

    cluster_status_pub = n->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/my_map/cluster_status", latched_qos);

    cluster_velocity_pub = n->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/my_map/cluster_velocities", latched_qos);

    current_marker_pub = n->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/visualization_marker", regular_qos);

    fov_pub = n->create_publisher<visualization_msgs::msg::Marker>(
        "/visualization_fov", regular_qos);


    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 3);
    executor.add_node(n);
    executor.spin();
    rclcpp::shutdown();

    return 0;
}
