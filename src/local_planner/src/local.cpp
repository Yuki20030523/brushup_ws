// Copyright 2016 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <functional>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/bool.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include <tf2/convert.h>
#include "geometry_msgs/msg/twist_stamped.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <chrono>
#include <iostream>

extern "C" {
#include "gng.h"
};
#include "rnd.h"
#include "malloc.h"
#include "parameter.h"
#include "controller.h"
#include "pathplanning.h"

using std::placeholders::_1;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr g_pub_gng_node;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_gng_edge;

//add
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_global_route_edge;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_route_edge;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_obs_edge;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_dwa_edge;
rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_vel;
rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_subgoal_node;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr startnode;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr subgoal;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_untra_edge;
rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gng_time;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_global_goal_;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_untra_nodes_global_;


rclcpp::Node::SharedPtr node;
rclcpp::Node::SharedPtr edge_node;
//add
rclcpp::Node::SharedPtr cmd_vel_node;
rclcpp::Node::SharedPtr untra_node;

//local
//add
robot_parameter crawler;
sensor_parameter sensor_p;
double robo_pos[3] = { 0 };
int waypoint_mode = 0;//0:off

namespace GngProperty {
    // 実行中に変更しない値は constexpr (定数) として定義
    static constexpr int TRAVERSABLE  = 5; // tra_property
    static constexpr int PASSABLE     = 6; // pass_property
}

std::vector<int> Position_node_detection(struct gng* net, int property) {

	int label = 0;
	std::vector<int>current_robot_position(2, 0);
	double min_score = 1000000.0;
	int search_node = -1;

	const double front_vx = 1.0;
	const double front_vy = 0.0;

	//const double angle_threshold_cos = cos(90.0 * M_PI / 180.0);

	for (int i = 0; i < net->node_n; i++) {
		//if(fabs(net->node[i][2]) > 0.1) break;
		double dx = net->node[i][0];
		double dy = net->node[i][1];
		double dis = sqrt(dx*dx + dy*dy);

		if (dis < 0.001 || dis > 2.0) continue;

		double nx = dx / dis;
		double ny = dy / dis;

		double dot = nx * front_vx + ny * front_vy;

		//if (dot < angle_threshold_cos) continue;// 左右90度以内（

		double score = dis / dot;
		
		if(min_score > score){
			min_score = score;
			search_node = i;
		}
	}

	if(search_node != -1){

		int property_info = 0;

		if(property == GngProperty::TRAVERSABLE){
			property_info = net->traversability_property[search_node];
		}else if(property == GngProperty::PASSABLE){
			property_info = net->passable_property[search_node];
		}

		if(property_info == 1 /*&& fabs(net->node[search_node][2]) < 0.1*/){
			current_robot_position[0] = search_node+1;
			current_robot_position[1] = net->cluster2[property][search_node]+1;
		}else{
			search_node = -1;
		}
	}

	return current_robot_position;
}

struct FitResult {
    double deg;
    double a;
    double b;
};

//経路列を直線フィティングし、進行方向の角度を求める
FitResult  Fit_linear(struct gng* net, double Input[30][3], int pathcount) {
	double sum_x = 0;
	double sum_y = 0;
	double sum_x2 = 0;
	double sum_y2 = 0;
	double sum_xy = 0;

	for (int i = 0; i < pathcount; i++) {
		sum_x += Input[i][1];
		sum_y += -Input[i][0];
		sum_xy += -Input[i][0] * Input[i][1];	
		sum_x2 += Input[i][1] * Input[i][1];
		sum_y2 += Input[i][0] * Input[i][0];
	}

	double denominator = (pathcount * sum_x2 - sum_x * sum_x);
	double a = 0;
	double b = 0;

	if (fabs(denominator) < 1e-9) {
        a = 999.0;    // 垂直な直線として扱う
        b = sum_y / (double)pathcount; // 平均的な高さにするなど、暫定的な処理
    } else {
        a = (pathcount * sum_xy - sum_x * sum_y) / denominator;
        b = (sum_x2 * sum_y - sum_xy * sum_x) / denominator;
    }

	double deg = atan2(a,1) * 180 / M_PI;

	if (deg < 0) deg = 180 + deg;

	FitResult result;
    result.deg = deg;
    result.a = a;
    result.b = b;

	return {deg, a, b};
}

//車体前方に通行不可ノードがないか判定
int Judge_advance(struct gng* net, int label) {

	int flag = 0;

	for (int i = 0; i < net->node_n; i++) {
		if (net->traversability_property[i] == 0) {
			if (net->node[i][1] <= (crawler.width / 2) && -(crawler.width / 2) <= net->node[i][1]) {
				flag++;
			}
		}
		if (flag > 0) {
			break;
		}
	}
	return flag;
}

// degを用いてファジィ推論を行い、outpに速度指令を格納//outputを左右反転
void Output(struct gng* net, double outp[2], double deg) {
	double det = 1;
	fuzzyinf_PassableAreaTrace(det, deg, outp);
}

// サブゴールの座標を探す
std::vector<double>Target_node(struct gng* net, int property, int label) {

	std::vector<double> search_target_pos(3);
	int flag = 0;
	double dis = 0;
	double target[3];

	double mindis = -1.0;
	double maxdis = 0;
	int tno_node = net->cluster_num[property][label];
	int search_node_num = -1;

	for(int i = 0; i< tno_node; i++){
		int node_num = net->cluster[property][label][i];
		if(net->contour_pos[node_num] == 1 && net->contour_pass[node_num] == 1){
			dis = 0;
			for (int k = 0; k < 3; k++) {
				if (k == 1) continue;
				dis += net->node[node_num][k] * net->node[node_num][k];
			}
			if (dis > maxdis) {
				maxdis = dis;
				search_node_num = node_num;
			}
		}
	}

	if(search_node_num != -1){
		for (int l = 0; l < 3; l++) {
			search_target_pos[l] = net->node[search_node_num][l];
			target[l] = net->node[search_node_num][l];
		}
	}

	return search_target_pos;
}

// 未使用
int Avoid(struct gng* net, int flag) {

	double avoid_thv;

	int node_num_left = 0;
	int node_num_right = 0;
	int node_num_left2 = 0;
	int node_num_right2 = 0;

	int use = 0;

	int flag_info = 0;

	for (int i = 0; i < net->node_n; i++) {
		if(flag == 0 || flag == 1 || flag == 2 || flag == 3){
			if(net->node[i][0] < avoid_thv){//thv=閾値(threshold)
				flag_info = net->passable_property[i];
			}
		}else{
			if(net->node[i][0] < (avoid_thv + 0.2)){
				flag_info = net->traversability_property[i];
			}
		}

		if(flag_info == 1){
			if (net->node[i][1] <= 0) {
				node_num_right++;
			}else{
				node_num_left++;
			}
		}
		// if(flag_info == 0){
		// 	if (net->node[i][1] <= 0) {
		// 		node_num_right--;
		// 	}else{
		// 		node_num_left--;
		// 	}
		// }
	}

	printf("L:%d, R:%d\n", node_num_left, node_num_right);

	if (node_num_right > node_num_left) {
		return -1;
	}
	else if(node_num_right < node_num_left) {
		return 1;
	}
	else {
		return 0;
	}
}

int Avoid_global(struct gng*net, int global_waypoint[20]){

	int node_num_left = 0;
	int node_num_right = 0;
	int step = 4;
	for(int i = 0; i<step; i++){
		if(net->node[global_waypoint[i]][1] <= 0){
			node_num_right++;
		}
		else{
			node_num_left++;
		}
	}


	if (node_num_right >= node_num_left) {
		return -1;//right
	}
	// else if(node_num_right < node_num_left) {
	// 	return 1;//left
	// }
}

double global_sg_topic[3];
double global_sg_node[3];
double goal_position[3] = {0};
double global_goal_position[3] = {0};
double goal_topic_position[3] = {0};
double waypoint_position[3];
int rot_inst_flag;
int avoid_inst_flag;
bool global_env;
int move_flag = 0;
int goal_flag = 0;
int sim_flag = 0;

std::vector<std::vector<double>> global_points;
std::vector<std::vector<double>> global_points_topic;
int global_points_size=20;
int global_waypoint_mode=0;

class LocalPlanner : public rclcpp::Node
{
public:
	std::string gng_main_frame_id;
	std::string gng_crop_frame_id;
	std::string pointCloudTopic;
	double gng_crop_min_x;
	double gng_crop_max_x;
	double gng_crop_min_y;
	double gng_crop_max_y;
	double gng_crop_min_z;
	double gng_crop_max_z;
	double robot_size;

public:
  LocalPlanner()
  : Node("local_planner")
  {

	declare_parameter("pointCloudTopic", "/cloud_registered");
	get_parameter("pointCloudTopic", pointCloudTopic);
	gng_main_frame_id = this->declare_parameter<std::string>("gng_main_frame_id","map");
	gng_crop_frame_id = this->declare_parameter<std::string>("gng_crop_frame_id","map_body");
	gng_crop_min_x = this->declare_parameter<double>("gng_crop_min_x", 0.2);
	gng_crop_max_x = this->declare_parameter<double>("gng_crop_max_x", 2.0);
	gng_crop_min_y = this->declare_parameter<double>("gng_crop_min_y", -2.0);
	gng_crop_max_y = this->declare_parameter<double>("gng_crop_max_y", 2.0);
	gng_crop_min_z = this->declare_parameter<double>("gng_crop_min_z", -1.0);
	gng_crop_max_z = this->declare_parameter<double>("gng_crop_max_z", 1.0);
	robot_size = this->declare_parameter<double>("robot_size", 0.5);
	this->declare_parameter("w_F1", 0.0);
    this->declare_parameter("w_F2", 1.0);
    this->declare_parameter("w_F3", 0.0);
    this->declare_parameter("w_F4", 1.1);

	w_F1_ = this->get_parameter("w_F1").as_double();
    w_F2_ = this->get_parameter("w_F2").as_double();
    w_F3_ = this->get_parameter("w_F3").as_double();
    w_F4_ = this->get_parameter("w_F4").as_double();

	printf("pointCloudTopic: %s\n", pointCloudTopic.c_str());
	printf("gng_main_frame_id: %s\n", gng_main_frame_id.c_str());
	printf("gng_crop_frame_id: %s\n", gng_crop_frame_id.c_str());
	printf("gng_crop_min_x: %lf\n", gng_crop_min_x);
	printf("gng_crop_max_x: %lf\n", gng_crop_max_x);
	printf("gng_crop_min_y: %lf\n", gng_crop_min_y);		
	printf("gng_crop_max_y: %lf\n", gng_crop_max_y);
	printf("gng_crop_min_z: %lf\n", gng_crop_min_z);
	printf("gng_crop_max_z: %lf\n", gng_crop_max_z);



	subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        pointCloudTopic, 10, std::bind(&LocalPlanner::topic_callback, this, _1));

	global_route_subscription_ = this->create_subscription<visualization_msgs::msg::Marker>(
      "/Global_Route", 10, std::bind(&LocalPlanner::global_route_topic_callback, this, _1));

	// goal_subscription_ = this->create_subscription<visualization_msgs::msg::Marker>(
    //   "Goal_from_Local_View", 10, std::bind(&LocalPlanner::goal_topic_callback, this, _1));

	rot_inst_subscription_ = this->create_subscription<std_msgs::msg::Int16>(
      "rotate_inst", 10, std::bind(&LocalPlanner::rot_inst_topic_callback, this, _1));

	judge_env_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "environment", 10, std::bind(&LocalPlanner::judge_env_topic_callback, this, _1));  
	
	avoid_inst_subscription_ = this->create_subscription<std_msgs::msg::Int16>(
      "avoid_inst", 10, std::bind(&LocalPlanner::avoid_inst_topic_callback, this, _1));

	// way_point_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    // 	"/move_base_simple/goal", 10, std::bind(&LocalPlanner::way_point_topic_callback, this, _1));

	global_goal_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
		"/move_base_simple/goal", 10, std::bind(&LocalPlanner::goal_pose_topic_callback, this, _1));

    node = rclcpp::Node::make_shared("Node_Pos_to_pointcloud2");
    edge_node = rclcpp::Node::make_shared("Edge_marker");
	untra_node = rclcpp::Node::make_shared("untra_to_map");
    g_pub_gng_node = node->create_publisher<sensor_msgs::msg::PointCloud2>("gng_node", rclcpp::QoS(10));
	pub_gng_edge = edge_node->create_publisher<visualization_msgs::msg::Marker>("gng_edge", 10);
	pub_global_route_edge = this->create_publisher<visualization_msgs::msg::Marker>("Global_Route_from_Local_View", 10);
	pub_route_edge = this->create_publisher<visualization_msgs::msg::Marker>("route_edge", 10);
	pub_obs_edge = this->create_publisher<visualization_msgs::msg::Marker>("obs_edge", 10);
	pub_dwa_edge = this->create_publisher<visualization_msgs::msg::Marker>("dwa_edge", 10);
	pub_cmd_vel = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel_auto", 10);
	pub_subgoal_node = this->create_publisher<geometry_msgs::msg::Vector3>("subgoal_node", rclcpp::QoS(10));
	startnode = this->create_publisher<visualization_msgs::msg::Marker>("start_node", 10);
	subgoal = this->create_publisher<visualization_msgs::msg::Marker>("subgoal", 10);
	pub_untra_edge = untra_node->create_publisher<visualization_msgs::msg::Marker>("untra_edge", 10);
	pub_global_goal_ = this->create_publisher<visualization_msgs::msg::Marker>("global_goal", rclcpp::QoS(10));
	gng_time = this->create_publisher<std_msgs::msg::Float64>("gng_time", 10);
	pub_untra_nodes_global_ = this->create_publisher<visualization_msgs::msg::Marker>("untra_nodes_map", 10);
	init_genrand((unsigned long)time(NULL));

	tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

	auto cmd_vel_msg = geometry_msgs::msg::TwistStamped();
	cmd_vel_msg.header.stamp = this->now();
	cmd_vel_msg.header.frame_id = "base_link";
	cmd_vel_msg.twist.linear.x = 0.0;
	cmd_vel_msg.twist.angular.z = 0.0; 
	pub_cmd_vel->publish(cmd_vel_msg);

	// パラメータ変更時のコールバック関数
	param_callback_handle_ = this->add_on_set_parameters_callback(
		[this](const std::vector<rclcpp::Parameter> &parameters) {
			rcl_interfaces::msg::SetParametersResult result;
			result.successful = true;
			for (const auto &param : parameters) {
				if (param.get_name() == "w_F1") w_F1_ = param.as_double();
				if (param.get_name() == "w_F2") w_F2_ = param.as_double();
				if (param.get_name() == "w_F3") w_F3_ = param.as_double();
				if (param.get_name() == "w_F4") w_F4_ = param.as_double();

				RCLCPP_INFO(this->get_logger(), "Parameter %s changed to %f", 
							param.get_name().c_str(), param.as_double());
			}
			return result;
		});
  }

//   std::string pointCloudTopic;
//   std::string gngViewFrame;
~LocalPlanner()
  {
	auto stop_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
	stop_msg->header.stamp = this->now();
	stop_msg->header.frame_id = "base_link";
	stop_msg->twist.linear.x = 0.0;
	stop_msg->twist.angular.z = 0.0; 
	pub_cmd_vel->publish(*stop_msg);

  }

private:

  double w_F1_, w_F2_, w_F3_, w_F4_;
  OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  //RVizのマーカー生成用のヘルパ関数
  visualization_msgs::msg::Marker create_marker(int type, std::string ns, int id, float r, float g, float b, float scale_val) const
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = gng_crop_frame_id;
    m.header.stamp = this->now();
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;

	m.scale.x = scale_val;
    m.scale.y = scale_val;
    m.scale.z = scale_val;

    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = 1.0;

    m.pose.orientation.w = 1.0;

    return m;
  }

  //グローバル経路の受信
  void global_route_topic_callback(const visualization_msgs::msg::Marker::SharedPtr msg) const
  {
	global_points.resize(msg->points.size(), std::vector<double>(3, 0.0));
	global_points_topic.resize(msg->points.size(), std::vector<double>(3, 0.0));
	
	int p_ct=0;
	for (int i= 0; i<msg->points.size(); i++){
		global_points_topic[i][0] = msg->points[i].x;
		global_points_topic[i][1] = msg->points[i].y;
		global_points_topic[i][2] = msg->points[i].z;
		p_ct++;

	}
	global_points_size = p_ct;
	global_waypoint_mode = 1;

  }

  void rot_inst_topic_callback(const std_msgs::msg::Int16::SharedPtr msg) const
  {
	rot_inst_flag = msg->data;
  }

  void avoid_inst_topic_callback(const std_msgs::msg::Int16::SharedPtr msg) const
  {
	avoid_inst_flag = msg->data;
  }

  void judge_env_topic_callback(const std_msgs::msg::Bool::SharedPtr msg) const
  {
	global_env = msg->data;//true:known false:un
  }

  //グローバル目標の受信//move_flagをon
  void goal_pose_topic_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) const
  {

	goal_topic_position[0] = msg->pose.position.x;
	goal_topic_position[1] = msg->pose.position.y;
	goal_topic_position[2] = msg->pose.position.z;

	visualization_msgs::msg::Marker global_goal_marker;
	global_goal_marker.header.frame_id = gng_main_frame_id;
	// global_goal_marker.header.stamp = this->now();
	global_goal_marker.ns = "sphere";
	global_goal_marker.id = 0;
	global_goal_marker.type = visualization_msgs::msg::Marker::SPHERE;
	global_goal_marker.action = visualization_msgs::msg::Marker::ADD;
	global_goal_marker.scale.x = 0.3;
	global_goal_marker.scale.y = 0.3;
	global_goal_marker.scale.z = 0.3;
	global_goal_marker.color.a = 1.0;
	global_goal_marker.color.r = 1.0;
	global_goal_marker.color.g = 0.0;
	global_goal_marker.color.b = 0.0;
	global_goal_marker.pose.position.x = goal_topic_position[0];
	global_goal_marker.pose.position.y = goal_topic_position[1];
	global_goal_marker.pose.position.z = 0.1;
	global_goal_marker.pose.orientation.x = 0.0;
	global_goal_marker.pose.orientation.y = 0.0;
	global_goal_marker.pose.orientation.z = 0.0;
	global_goal_marker.pose.orientation.w = 1.0;
	pub_global_goal_->publish(global_goal_marker);

	printf("Subscribe goal position %f, %f\n",goal_topic_position[0],goal_topic_position[1]);
	move_flag = 1;	
  }
  void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) const
  {
	// 1. 関数開始時の時刻を取得
	auto callback_start = std::chrono::system_clock::now();

	//受信点群からローカル処理フレームへの変換
	geometry_msgs::msg::TransformStamped gng_crop_tf_stamp;
	std::string targetFrameRel= gng_crop_frame_id;
	std::string sourceFrameRel= msg->header.frame_id.c_str();
	try {
		gng_crop_tf_stamp = tf_buffer_->lookupTransform(
		targetFrameRel, sourceFrameRel,
		tf2::TimePointZero);	
	} catch (const tf2::TransformException & ex) {
		RCLCPP_INFO(
		this->get_logger(), "Could not transform %s to %s: %s",
		sourceFrameRel.c_str(), targetFrameRel.c_str(), ex.what());
		return;
	}
	tf2::Quaternion gng_crop_quat(
		gng_crop_tf_stamp.transform.rotation.x,
		gng_crop_tf_stamp.transform.rotation.y,
		gng_crop_tf_stamp.transform.rotation.z,
		gng_crop_tf_stamp.transform.rotation.w
	);
	tf2::Matrix3x3 gng_crop_mat33(gng_crop_quat);

	//グローバル座標におけるゴールと経路点からローカル処理フレームへの変換
	geometry_msgs::msg::TransformStamped tf_stamp;
	targetFrameRel= gng_crop_frame_id;
	sourceFrameRel= gng_main_frame_id;
	try {
		tf_stamp = tf_buffer_->lookupTransform(
		targetFrameRel, sourceFrameRel,
		tf2::TimePointZero);	
	} catch (const tf2::TransformException & ex) {
		RCLCPP_INFO(
		this->get_logger(), "Could not transform %s to %s: %s",
		sourceFrameRel.c_str(), targetFrameRel.c_str(), ex.what());
		return;
	}
	tf2::Quaternion quat(
		tf_stamp.transform.rotation.x,
		tf_stamp.transform.rotation.y,
		tf_stamp.transform.rotation.z,
		tf_stamp.transform.rotation.w
	);
	tf2::Matrix3x3 mat33(quat);

	if (move_flag == 1){
		global_goal_position[0] = goal_topic_position[0]*mat33[0][0] + goal_topic_position[1]*mat33[0][1] + goal_topic_position[2]*mat33[0][2] + tf_stamp.transform.translation.x;
		global_goal_position[1] = goal_topic_position[0]*mat33[1][0] + goal_topic_position[1]*mat33[1][1] + goal_topic_position[2]*mat33[1][2] + tf_stamp.transform.translation.y;
		global_goal_position[2] = 0.0;
	}

	if (move_flag == 1){
		global_sg_node[0] = global_sg_topic[0]*mat33[0][0] + global_sg_topic[1]*mat33[0][1] + global_sg_topic[2]*mat33[0][2] + tf_stamp.transform.translation.x;
		global_sg_node[1] = global_sg_topic[0]*mat33[1][0] + global_sg_topic[1]*mat33[1][1] + global_sg_topic[2]*mat33[1][2] + tf_stamp.transform.translation.y;
		global_sg_node[2] = 0.0;

		printf("\n[Received Next Target Point]\n");
		printf("Frame ID: %s\n", msg->header.frame_id.c_str());
		printf("X: %f, Y: %f, Z: %f\n", global_sg_node[0], global_sg_node[1], global_sg_node[2]);
		printf("---------------------------\n");
	}

	if (global_waypoint_mode == 1){
		auto global_route_lines = visualization_msgs::msg::Marker();
		// global_route_lines.header.stamp = edge_node->now();
		global_route_lines.header.frame_id = gng_crop_frame_id;//gngViewFrame
		global_route_lines.ns = "global_route_lines";
		global_route_lines.id = 0;
		global_route_lines.type = visualization_msgs::msg::Marker::LINE_STRIP;
		global_route_lines.action =  visualization_msgs::msg::Marker::ADD;
		
		global_route_lines.scale.x = 0.05;
		global_route_lines.color.a = 1.0;
		global_route_lines.color.r = 0.0;
		global_route_lines.color.g = 0.0;
		global_route_lines.color.b = 0.6;

		if (global_waypoint_mode == 1 && global_points.size() >= (size_t)global_points_size){
			for(int i = 0; i< global_points_size; i++){
				geometry_msgs::msg::Point u;
				global_points[i][0] = global_points_topic[i][0]*mat33[0][0] + global_points_topic[i][1]*mat33[0][1] + global_points_topic[i][2]*mat33[0][2] + tf_stamp.transform.translation.x;	
				global_points[i][1] = global_points_topic[i][0]*mat33[1][0] + global_points_topic[i][1]*mat33[1][1] + global_points_topic[i][2]*mat33[1][2] + tf_stamp.transform.translation.y;
				global_points[i][2] = 0.0;
				u.x = global_points[i][0];
				u.y = global_points[i][1];
				u.z = 0.1;
				global_route_lines.points.push_back(u);
			}
		} else {
			return; 
		}
		pub_global_route_edge->publish(global_route_lines);
	}

	//ロボット座標からグローバル座標への変換
	geometry_msgs::msg::TransformStamped tf_stamp_robot;
	targetFrameRel= gng_main_frame_id;
	sourceFrameRel= gng_crop_frame_id;
	try {
		tf_stamp_robot = tf_buffer_->lookupTransform(
		targetFrameRel, sourceFrameRel,
		tf2::TimePointZero);	
	} catch (const tf2::TransformException & ex) {
		RCLCPP_INFO(
		this->get_logger(), "Could not transform %s to %s: %s",
		sourceFrameRel.c_str(), targetFrameRel.c_str(), ex.what());
		return;
	}
	tf2::Quaternion quat_robot(
		tf_stamp_robot.transform.rotation.x,
		tf_stamp_robot.transform.rotation.y,
		tf_stamp_robot.transform.rotation.z,
		tf_stamp_robot.transform.rotation.w
	);
	tf2::Matrix3x3 gng_main_mat33(quat_robot);

    static int init_flag = 1;
	static struct gng* net = NULL;
    static double **pointcloud_data;
    int data_size = 0;
    	
    if(init_flag == 1){
		double robot_sq = robot_size * robot_size * 0.25; 
        net = init_gng(robot_sq); //GNGの初期化
        net->weight[0] = 1;//x
        net->weight[1] = 1;//y
        net->weight[2] = 1;//z
        net->weight[3] = 0;//r
        net->weight[4] = 0;//g
        net->weight[5] = 0;//b
        init_flag = 0;
        pointcloud_data = malloc2d_double(640 * 576, LDIM);
        std::cout << "Node number = " << net->node_n << std::endl;
    }

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
	sensor_msgs::PointCloud2Iterator<float> iter_i(*msg, "intensity"); 


	double pitch = 0.0;

    for(unsigned int i = 0; iter_x != iter_x.end(); ++i,++iter_x, ++iter_y, ++iter_z, ++iter_i)
    {
      if(*iter_x != 0 || *iter_y != 0 || *iter_z != 0){
			float x, y, z;
			x = *iter_x;
			y = *iter_y;
			z = *iter_z;
			
			pointcloud_data[data_size][0] = x * gng_crop_mat33[0][0] + y * gng_crop_mat33[0][1] + z * gng_crop_mat33[0][2] + gng_crop_tf_stamp.transform.translation.x;
			pointcloud_data[data_size][1] = x * gng_crop_mat33[1][0] + y * gng_crop_mat33[1][1] + z * gng_crop_mat33[1][2] + gng_crop_tf_stamp.transform.translation.y;
			pointcloud_data[data_size][2] = x * gng_crop_mat33[2][0] + y * gng_crop_mat33[2][1] + z * gng_crop_mat33[2][2] + gng_crop_tf_stamp.transform.translation.z;	

			if (pointcloud_data[data_size][0] < gng_crop_min_x ) continue;
			if (pointcloud_data[data_size][0] > gng_crop_max_x ) continue;
			if (pointcloud_data[data_size][1] < gng_crop_min_y ) continue;
			if (pointcloud_data[data_size][1] > gng_crop_max_y ) continue;
			if (pointcloud_data[data_size][2] < gng_crop_min_z ) continue;
			if (pointcloud_data[data_size][2] > gng_crop_max_z ) continue;

      		data_size++;
      	}
    }

	printf("data_size: %d\n", data_size);
	// fclose(fp);

	//GNG知覚システム
  	std::chrono::system_clock::time_point gng_proc_start, gng_proc_end;
	gng_proc_start = std::chrono::system_clock::now();
	if(data_size != 0){
        for (int i = 0; i < 20; i++){
            gng_main(net, pointcloud_data, data_size, pitch);
        }
		gng_proc_end = std::chrono::system_clock::now();
		gng_clustering(net, GngProperty::TRAVERSABLE);
		gng_clustering(net, GngProperty::PASSABLE);
		gng_clustering(net, 1);
		gng_clustering(net, 2);
    }

	//gng_proc_end = std::chrono::system_clock::now();
	double gng_proc_time = static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(gng_proc_end - gng_proc_start).count() / 1000.0);
	
	std::cout << "Processing time = " << gng_proc_time << " [ms]" << std::endl;
  	std::cout << "Data size =" << data_size << ", Node number = " << net->node_n << std::endl;
    std::shared_ptr<sensor_msgs::msg::PointCloud2> node2_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();

	auto gng_time_topic = std_msgs::msg::Float64();

	gng_time_topic.data = gng_proc_time;
	printf("%lf\n", gng_proc_time);

	node2_msg->header.frame_id= gng_crop_frame_id;
    node2_msg->height=1;
	node2_msg->is_dense=false;
	node2_msg->is_bigendian=false;
	node2_msg->width=net->node_n;
	node2_msg->fields.clear();
	node2_msg->fields.reserve(1);
	node2_msg->data.resize(net->node_n);

	sensor_msgs::PointCloud2Modifier pcd_modifier(*node2_msg);
    pcd_modifier.setPointCloud2FieldsByString(2, "xyz","rgb");
	sensor_msgs::PointCloud2Iterator<float> iter_pub_x(*node2_msg, "x");
	sensor_msgs::PointCloud2Iterator<float> iter_pub_y(*node2_msg, "y");
	sensor_msgs::PointCloud2Iterator<float> iter_pub_z(*node2_msg, "z");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_r(*node2_msg, "r");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_g(*node2_msg, "g");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_b(*node2_msg, "b");

	auto edge_lines = visualization_msgs::msg::Marker();
	// edge_lines.header.stamp = edge_node->now();
    edge_lines.header.frame_id = gng_crop_frame_id;
    edge_lines.ns = "edge_lines";
    edge_lines.id = 0;
    edge_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge_lines.action =  visualization_msgs::msg::Marker::ADD;
	edge_lines.scale.x = 0.005;
    edge_lines.color.a = 1.0;
    edge_lines.color.r = 0.6;
    edge_lines.color.g = 0.6;
    edge_lines.color.b = 0.6;

	auto route_lines = visualization_msgs::msg::Marker();
	// route_lines.header.stamp = this->now();
    route_lines.header.frame_id = gng_crop_frame_id;
    route_lines.ns = "edge_lines";
    route_lines.id = 0;
    route_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    route_lines.action =  visualization_msgs::msg::Marker::ADD;
	route_lines.scale.x = 0.1;
    route_lines.color.a = 1.0;
    route_lines.color.r = 1.0;
    route_lines.color.g = 1.0;
    route_lines.color.b = 0.0;

	auto dwa_lines = visualization_msgs::msg::Marker();
	// dwa_lines.header.stamp = this->now();
    dwa_lines.header.frame_id = gng_crop_frame_id;
    dwa_lines.ns = "dwa_lines";
    dwa_lines.id = 0;
    dwa_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    dwa_lines.action =  visualization_msgs::msg::Marker::ADD;
	dwa_lines.scale.x = 0.1;
    dwa_lines.color.a = 1.0;
    dwa_lines.color.r = 0.0;
    dwa_lines.color.g = 0.0;
    dwa_lines.color.b = 1.0;

	auto obs_lines = visualization_msgs::msg::Marker();
	// obs_lines.header.stamp = this->now();
    obs_lines.header.frame_id = gng_crop_frame_id;
    obs_lines.ns = "obs_lines";
    obs_lines.id = 0;
    obs_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    obs_lines.action =  visualization_msgs::msg::Marker::ADD;
	obs_lines.scale.x = 0.1;
    obs_lines.color.a = 1.0;
    obs_lines.color.r = 1.0;
    obs_lines.color.g = 0.7;
    obs_lines.color.b = 0.0;

	//startnode
	visualization_msgs::msg::Marker marker_s;
    marker_s.header.frame_id = gng_crop_frame_id;
    // marker_s.header.stamp = this->now();
    marker_s.ns = "sphere";
    marker_s.id = 0;
    marker_s.type = visualization_msgs::msg::Marker::SPHERE;
    marker_s.action = visualization_msgs::msg::Marker::ADD;
    marker_s.scale.x = 0.15;
	marker_s.scale.y = 0.15;
	marker_s.scale.z = 0.15;
    marker_s.color.a = 1.0;

	//subgoal
	visualization_msgs::msg::Marker marker;
    marker.header.frame_id = gng_crop_frame_id;
    // marker.header.stamp = this->now();
    marker.ns = "sphere";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = marker.scale.y = marker.scale.z = 0.2;
    marker.color.a = 1.0;

	//untra
	auto untra_edge_lines = visualization_msgs::msg::Marker();
	// untra_edge_lines.header.stamp = untra_node->now();
    untra_edge_lines.header.frame_id = gng_crop_frame_id;
    untra_edge_lines.ns = "edge_lines";
    untra_edge_lines.id = 0;
    untra_edge_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    untra_edge_lines.action =  visualization_msgs::msg::Marker::ADD;
	untra_edge_lines.scale.x = 0.005;
    untra_edge_lines.color.a = 1.0;
    untra_edge_lines.color.r = 1.0;
    untra_edge_lines.color.g = 0.0;
    untra_edge_lines.color.b = 0.0;

	//local
	static int sg_node[2];//start,goal
	static double route[GNGN][3] = { 0 };
	static double Bezier_route[10][2] = { 0 };
	static int nodenum[GNGN] = { 0 };
	int pathcount = -1;

	double outp[2] = { 0 };//motor 0:R,1:L
	double turn_vel = 0.3;
	std::vector<double>motor_output(2);//motor 0:R 1:L
	double Input_dijk[10][3] = { 0 };
	int cal_size = 10;
	double input_dwa[30][2] = { 0 };
	int input_size = 0;
	std::vector<double> targetPos(3);
	double deg = 0;
	int flag = 0;
	int st_flag = 0;
	static double twist_inst[2] = {0};//linear angular
	auto cmd_vel_msg = geometry_msgs::msg::TwistStamped();
	int tra_label = -1;
	int pass_label = -1;
	//保存用
	int final_subgoal_id = -1;
	double b_f1 = 0, b_f2 = 0, b_f3 = 0, b_f4 = 0, b_total = 0;
	double b_x = 0, b_y = 0;


	int global_waypoint[20];

	if (net->node_n > 2) {
		
		std::vector<int> roboPos_tra;
		roboPos_tra = Position_node_detection(net, GngProperty::TRAVERSABLE);
		
		if (!roboPos_tra.empty()) {
			std::vector<int> roboPos_pass(2);

			tra_label = roboPos_tra[1] - 1;//roboPos_tra[1]:クラスタリング番号
			roboPos_pass = Position_node_detection(net, GngProperty::PASSABLE);

			if (tra_label != -1 && !roboPos_pass.empty()) {
				pass_label = roboPos_pass[1] - 1;

				if(pass_label != -1){

					st_flag = Judge_advance(net, pass_label);//車体前方に通行不可ノードがないか判定

					//こっちしか使ってない
					if(waypoint_mode == 0){
						for(int i = 0; i<3; i++)
							goal_position[i] = global_goal_position[i];

						//printf("Mode: Auto\n");
					//使ってない
					}else if(waypoint_mode == 1){
						for(int i = 0; i<3; i++)
							goal_position[i] = waypoint_position[i];
						//printf("Mode: Manual\n");
					}

					int env = select_node(sg_node, goal_position, robo_pos, net, pass_label);
					
					sg_node[0] = roboPos_pass[0] - 1;
					int global_label = 0;

					//ここから

					if(global_waypoint_mode == 1){

						int best_subgoal_node = -1;
						double min_total_cost = -1.0;

						double global_goal_x = global_points[global_points_size - 1][0];
						double global_goal_y = global_points[global_points_size - 1][1];

						double dx_g = global_goal_position[0] - net->node[sg_node[0]][0];
						double dy_g = global_goal_position[1] - net->node[sg_node[0]][1];
						double theta_goal = atan2(dy_g, dx_g);

						for(int i = 0; i < net->node_n; i++){

    						if(net->contour_pass[i] == 0 || net->passable_property[i] == 0)continue;				

							double F1_cost = (net->node[i][0] - net->node[sg_node[0]][0]) * (net->node[i][0] - net->node[sg_node[0]][0]) + (net->node[i][1] - net->node[sg_node[0]][1]) * (net->node[i][1] - net->node[sg_node[0]][1]);
							F1_cost = F1_cost / 4.21;//正規化
        
        					double min_dis_to_global_path_sq = -1.0;
        					for(int l = 0; l < global_points_size; l++){
            					if (global_points[l][0] == 0 && global_points[l][1]==0 &&global_points[l][2]==0) continue;

            					double dis_sq = 0;
            					for (int j = 0; j < 2; j++) {
                					dis_sq += (net->node[i][j] - global_points[l][j]) * (net->node[i][j] - global_points[l][j]);
            					}
            					if(min_dis_to_global_path_sq < 0.0 || dis_sq < min_dis_to_global_path_sq){
                					min_dis_to_global_path_sq = dis_sq;
            					}
        					}
        					double F2_cost = min_dis_to_global_path_sq / 2.25;//正規化

        					//グローバル経路がたまにおかしな経路を計画するのでその時の補助
							double F3_cost = 0;
							double dx_i = net->node[i][0] - net->node[sg_node[0]][0];
							double dy_i = net->node[i][1] - net->node[sg_node[0]][1];

							if (dx_i*dx_i + dy_i*dy_i < 0.0025) continue;

							double theta_node = atan2(dy_i, dx_i);

							double diff_theta = theta_goal - theta_node;

							while (diff_theta > M_PI)  diff_theta -= 2.0 * M_PI;
							while (diff_theta < -M_PI) diff_theta += 2.0 * M_PI;

							F3_cost = fabs(diff_theta) / M_PI;//正規化

							double F4_cost = net->node[i][0] - net->node[sg_node[0]][0];

							if(F4_cost >= 2.0){
								F4_cost = 0.0;
							}else if(F4_cost <= 0.0){
								F4_cost = 1.0;
							}else{
								F4_cost = (2.0 - F4_cost) / 2.0;
							}

							printf("w_F1_, w_F2_, w_F3_, w_F4_: %lf, %lf, %lf, %lf\n", w_F1_, w_F2_, w_F3_, w_F4_);
        
        					double total_cost = w_F1_ * F1_cost + w_F2_ * F2_cost + w_F3_ * F3_cost + w_F4_ * F4_cost; 

							FILE *fp_combined = fopen("trajectory_with_every_node_cost.csv", "a");
							if (fp_combined != nullptr) {
								fprintf(fp_combined, "X[m], %.4f, Y[m], %.4f, F1cost, %.4f, F2cost, %.4f, F3cost, %.4f, F4cost, %.4f, total, %.4f\n",
									net->node[i][0], net->node[i][1], 
									F1_cost, F2_cost, F3_cost, F4_cost, 
									total_cost
								);
								fclose(fp_combined);
							}

        					if(best_subgoal_node == -1 || total_cost < min_total_cost){
            					min_total_cost = total_cost;
            					best_subgoal_node = i;

								// 評価値を保存
								final_subgoal_id = i;
								b_f1 = F1_cost;
								b_f2 = F2_cost;
								b_f3 = F3_cost;
								b_f4 = F4_cost;
								b_total = total_cost;
								b_x = net->node[i][0]; 
								b_y = net->node[i][1];
        					}	
						}

						FILE *fp_finished = fopen("trajectory_with_every_node_cost.csv", "a");
						if (fp_finished != nullptr) {
							fprintf(fp_finished, "finished if\n");
							fclose(fp_finished);
						}

						if (best_subgoal_node != -1) {
    						sg_node[1] = best_subgoal_node;
						} else {
    						sg_node[1] = global_waypoint[global_points_size - 1];
						}
					}
					
					//ここまで

					printf("Start_node: num[%d], label: num[%d], local_pos[%lf,%lf,%lf]\n", sg_node[0], net->cluster2[GngProperty::PASSABLE][sg_node[0]], net->node[sg_node[0]][0],net->node[sg_node[0]][1],net->node[sg_node[0]][2]);
					printf("Target_node: num[%d], label: num[%d], local_pos[%lf,%lf,%lf]\n", sg_node[1], net->cluster2[GngProperty::PASSABLE][sg_node[1]], net->node[sg_node[1]][0],net->node[sg_node[1]][1],net->node[sg_node[1]][2]);

					if (sg_node[0] != -1 && sg_node[1] != -1) {
						marker_s.pose.position.x = net->node[sg_node[0]][0];
						marker_s.pose.position.y = net->node[sg_node[0]][1];
						marker_s.pose.position.z = net->node[sg_node[0]][2];
						marker_s.color.r = 0.0;
						marker_s.color.g = 1.0;
						marker_s.color.b = 0.0;

						if(env == 0){//known	
							marker.color.r = 0.0;
							marker.color.g = 1.0;
							marker.color.b = 1.0;
						}else{//unknown
							marker.color.r = 1.0;
							marker.color.g = 0.0;
							marker.color.b = 0.0;
						}
						marker.pose.position.x = net->node[sg_node[1]][0];
						marker.pose.position.y = net->node[sg_node[1]][1];
						marker.pose.position.z = net->node[sg_node[1]][2];
						double det = 0;
						for (int i = 0; i < 3; i++) {
							if (i == 2)continue;
							det += (net->node[sg_node[0]][i] - net->node[sg_node[1]][i]) * (net->node[sg_node[0]][i] - net->node[sg_node[1]][i]);
						}
						pathcount = calc_dijkstra(sg_node[0], sg_node[1], 10, net, route, nodenum, GngProperty::PASSABLE);
					}

					if (pathcount != -1) {
						if(sim_flag == 0){
							for(int u = 1; u< pathcount; u++){

								for(int i = 0; i< net->node_n; i++){
									if( i != nodenum[u-1] && net->edge[nodenum[u-1]][i] == 1 && net->passable_property[i] == 0){
										
									}
								}

								geometry_msgs::msg::Point R;
								R.x = net->node[nodenum[u-1]][0];
								R.y = net->node[nodenum[u-1]][1];
								R.z = net->node[nodenum[u-1]][2] + 0.03;
								route_lines.points.push_back(R);
								R.x = net->node[nodenum[u]][0];
								R.y = net->node[nodenum[u]][1];
								R.z = net->node[nodenum[u]][2] + 0.03;
								route_lines.points.push_back(R);

								
							}

							int actual_copy_size = (pathcount < cal_size) ? pathcount : cal_size;
							
							if (actual_copy_size > 1) { 
								for (int i = 0; i < actual_copy_size; i++) {
									for (int j = 0; j < 3; j++) {
										if (j == 2) {
											Input_dijk[i][j] = 0;
										} else {
											Input_dijk[i][j] = route[pathcount - 1 - i][j];
										}
									}
								}
								//FitResult result = Fit_linear(net, Input_dijk, actual_copy_size);
								//double deg = result.deg;
								//printf("Local subgoal deg: %lf\n", deg);
							}

							double Input_astar[10][3] = {0};
							int global_fit_size = 5;

							int actual_size = (int)global_points.size();
							if (actual_size > global_fit_size) actual_size = global_fit_size;

							//printf("\nbefore Input_astar\n");

							if (actual_size > 1) {
								for (int i = 0; i < actual_size; i++) {
									Input_astar[i][0] = global_points[i][0];
									Input_astar[i][1] = global_points[i][1];
									Input_astar[i][2] = 0.0;
								}
							}

							//printf("\nafter Input_astar\n");

							FitResult result = Fit_linear(net, Input_dijk, actual_copy_size);
							double deg = result.deg;
							printf("Local subgoal deg: %lf\n", deg);

							//Output(net, outp, deg);
							//motor_output[0] = outp[1];
							//motor_output[1] = outp[0];


							if (move_flag != 0) {
								bool obs_nearby = false;
								const double SEARCH_RADIUS_SQ = 0.2 * 0.2;

								for (int j = 0; j < actual_size; j++) {
									for (int i = 0; i < net->node_n; i++) {

										double dx = net->node[i][0] - Input_astar[j][0];
        								double dy = net->node[i][1] - Input_astar[j][1];
        								double dist_sq = dx * dx + dy * dy;

										if (dist_sq <= SEARCH_RADIUS_SQ) {
											if (net->passable_property[i] == 0) {
												obs_nearby = true;
												break; 
											}
										}
									}
									if (obs_nearby) break;
								}

								if (!obs_nearby) {
									FitResult result = Fit_linear(net, Input_astar, actual_size);
									if (std::isnan(result.deg)) {
										deg = atan2(global_sg_node[1], global_sg_node[0]) * 180.0 / M_PI + 90.0;
									} else {
										deg = result.deg;
									}

									route_lines.action = visualization_msgs::msg::Marker::DELETE;
									marker_s.action = visualization_msgs::msg::Marker::DELETE;
									marker.action = visualization_msgs::msg::Marker::DELETE;

									pub_route_edge->publish(route_lines);
									startnode->publish(marker_s);
									subgoal->publish(marker);
								} else {
									//printf("\n[Local Mode]\n");

									pub_route_edge->publish(route_lines);
									startnode->publish(marker_s);
									subgoal->publish(marker);
								}
							}

							Output(net, outp, deg);
							motor_output[0] = outp[1];
							motor_output[1] = outp[0];
						}
					}
					else{
						flag = 1; //path detection failure
					}
				}
				else {
					flag = 2; //passlabel detection failure
				}
			}
			else{
				flag = 3; //tralabel detection failure
			}
		}
		else{
			flag = 5; //freeze
		}

		if(rot_inst_flag != 0){//
			//flag = 4;
		}

		//printf("flag : %d\n", flag);

		double goal_dis = 0;
		int turn = 0;
			
		if(sim_flag == 0){
			if (move_flag != 0) {
				if(flag == 2 || flag == 3 || flag == 5){
					printf("flag %d\n", flag);
					//障害物回避の際にモータ出力値を上書き
					turn = Avoid(net,flag);//local
					turn = Avoid_global(net, global_waypoint);//global
				}
				if(flag == 4){
					//turn = rot_inst_flag;//global
				}
				if (turn == 1) {//left
					motor_output[0] = turn_vel;
					motor_output[1] = -turn_vel;
				}
				else if (turn == -1) {//right
					motor_output[0] = -turn_vel;
					motor_output[1] = turn_vel;
				}
			}

			for(int i = 0 ; i< 2; i++){
				goal_dis += global_goal_position[i]*global_goal_position[i];
			}
			//printf("Distance to goal: %lf\n", sqrt(goal_dis));
			if(goal_dis < 0.25){
				goal_flag = 1;
				move_flag = 0;
			}

			motor_output[0] *= 0.5;
			motor_output[1] *= 0.5;

			double dec = 0.8;
			if(motor_output[0] == 0 && motor_output[1] == 0){
				motor_output[0] *= dec;
				motor_output[1] *= dec;
			}

			cmd_vel_msg.header.stamp = this->now();
			cmd_vel_msg.header.frame_id = "base_link";
			cmd_vel_msg.twist.linear.x = ( motor_output[0] + motor_output[1] );
			cmd_vel_msg.twist.linear.x *= 0.5;
			cmd_vel_msg.twist.angular.z = ( motor_output[0] - motor_output[1] ) / ( -2.0 * 0.2261 );
			cmd_vel_msg.twist.angular.z *= 0.5;//def0.3 
			if(move_flag == 0){
				cmd_vel_msg.twist.linear.x = 0.0;
				cmd_vel_msg.twist.angular.z = 0.0;
			}

			printf("Control value: %f, %f\n",cmd_vel_msg.twist.linear.x,cmd_vel_msg.twist.angular.z);
			pub_cmd_vel->publish(cmd_vel_msg);
		}
		
	}

	for(unsigned int i = 0; i < net->node_n; ++i,++iter_pub_x, ++iter_pub_y, ++iter_pub_z,++iter_pub_r, ++iter_pub_g, ++iter_pub_b){  
        //int untra_flag = 0;
		
		if (net->traversability_property[i] == 1) {
			if(net->passable_property[i] == 1){
				if(net->contour_pos[i] == 1 && net->cluster2[GngProperty::PASSABLE][i] == pass_label){
					*iter_pub_r = 255;
                    *iter_pub_g = 255;
                    *iter_pub_b = 0;
				}else if(net->contour_pos[i] == 1){
					*iter_pub_r = 255;
                    *iter_pub_g = 255;
                    *iter_pub_b = 255;
				}else{
					//continue;
                    *iter_pub_r = 0;
                    *iter_pub_g = 255;
                    *iter_pub_b = 0;

					for(int j = 0; j<20; j++){
						if(i == global_waypoint[j]){
							*iter_pub_r = 0;
                			*iter_pub_g = 0;
                			// *iter_pub_b = 255*0.5*(j+1);
							*iter_pub_b = 255;
						}
					}
				}
            }else{
				*iter_pub_r = 0;
                *iter_pub_g = 0;
                *iter_pub_b = 0;
				//untra_flag = 1;    
			}    	
		}else{
			*iter_pub_r = 255;
            *iter_pub_g = 0;
            *iter_pub_b = 150;
			//if(net->contour[i] == 1){
			//	untra_flag = 1;
			//}
		}

		float x, y, z;

		x = (float)net->node[i][0];
		y = (float)net->node[i][1];
		z = (float)net->node[i][2];

		*iter_pub_x = x;
		*iter_pub_y = y;
		*iter_pub_z = z;

		if(i != net->node_n -1){
			int search_flag = 0;
			for(unsigned int j=i+1;j<net->node_n;j++){
				// if(net->passedge[i][j] == 1){
				if((net->cedge[i][j])*(net->pedge[i][j])==1){
					geometry_msgs::msg::Point p;
					p.x = *iter_pub_x;
					p.y = *iter_pub_y;
					p.z = *iter_pub_z;
					edge_lines.points.push_back(p);
					x = (float)net->node[j][0];//-0.575;
					y = (float)net->node[j][1];
					z = (float)net->node[j][2];
					p.x = x;
					p.y = y;
					p.z = z;
					
					edge_lines.points.push_back(p);
				}
			}
		}		
    }
	printf("moveflag: %d\n", move_flag);

    g_pub_gng_node->publish(*node2_msg);
	pub_gng_edge->publish(edge_lines);
	//pub_route_edge->publish(route_lines);
	pub_obs_edge->publish(obs_lines);
	pub_dwa_edge->publish(dwa_lines);
	//startnode->publish(marker_s);
	//subgoal->publish(marker);
	gng_time->publish(gng_time_topic);

	FILE *fp_combined = fopen("trajectory_with_eval.csv", "a");
	if (fp_combined != nullptr) {
		fprintf(fp_combined, "g_x, %.4f, g_y, %.4f, id, %d, l_x, %.4f, l_y, %.4f, F1, %.4f, F2, %.4f, F3, %.4f, F4, %.4f, total, %.4f\n", 
			tf_stamp_robot.transform.translation.x, tf_stamp_robot.transform.translation.y,
			final_subgoal_id,
			b_x, b_y,
			b_f1, b_f2, b_f3, b_f4,
			b_total
		);
		fclose(fp_combined);
	}

  // 2. 関数終了時の時刻を取得
  auto callback_end = std::chrono::system_clock::now();

  // 3. 差分を計算 (ミリ秒単位)
  double callback_duration = std::chrono::duration_cast<std::chrono::microseconds>(callback_end - callback_start).count() / 1000.0;

  printf("Total topic_callback time: %.3f [ms]", callback_duration);

  }
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr global_route_subscription_;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr goal_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr rot_inst_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr judge_env_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr avoid_inst_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr way_point_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr global_goal_subscription_;

   // use_tf
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalPlanner>());
  rclcpp::shutdown();
  return 0;
}
