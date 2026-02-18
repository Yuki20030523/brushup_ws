#include <functional>
#include <memory>
#include <time.h>
#include <stdlib.h>
#include <csignal>
#include <iostream>
#include <stdio.h>
#include <fstream> 
#include <chrono>    
#include <iomanip>   
#include <sstream> 
#include <filesystem>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include <tf2/convert.h>

#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include <opencv2/opencv.hpp>

#include <thread>
#include <atomic>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h> 


// extern "C" {
	#include "cae.h"
// }

#include "rnd.h"
#include "malloc.h"
#include "parameter.h"
#include "pathplanning.h"
#include "controller.h"

using std::placeholders::_1;
robot_parameter climber;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr g_pub_gng_node;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_gng_edge;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr g_pub_gng_node2;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_gng_edge2;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr g_pub_gng_node3;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_gng_edge3;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_route_edge;
// rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel;
rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_vel;
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_image_publisher_;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr startnode;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr goalnode;
rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr atc_time_publisher_;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_demo_goalpoint1;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_demo_goalpoint2;

rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_global_route;
// rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr g_pub_gng_node4;
// rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr g_pub_gng_node5;
// rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pub_gng_edge4;
// rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pub_gng_edge5;

rclcpp::Node::SharedPtr node;
rclcpp::Node::SharedPtr node2;
rclcpp::Node::SharedPtr node3;
rclcpp::Node::SharedPtr edge_node;
rclcpp::Node::SharedPtr edge_node2;
rclcpp::Node::SharedPtr edge_node3;
rclcpp::Node::SharedPtr cmd_vel_node;
rclcpp::Node::SharedPtr untra_node;
// rclcpp::Node::SharedPtr node4;

int pos_property = 0;
int normal_property = 1;
int through_property = 2;
int pass_property = 3;
int topic_callback_count = 0;
int modified_total = 0;

double transformation_angle(double theta1)
{
	double err_a;

	if (fabs(theta1) > 180) {
		err_a = fabs(theta1) - 180.0;
		if (theta1 > 0) {
			theta1 = -180.0;
			theta1 += err_a;
		}
		else {
			theta1 = 180.0;
			theta1 -= err_a;
		}
	}

	return theta1;
}

std::vector<int> Position_node_detection(struct cae* net, double robo_pos[], double robo_yaw, int property) {

	int label = 0;
	std::vector<int>current_robot_position(2, 0);
	double min_score = 1000000.0;
	int search_node = -1;

	double yaw_rad = robo_yaw * M_PI / 180.0;
	double front_vx = cos(yaw_rad);
	double front_vy = sin(yaw_rad);

	const double angle_threshold_cos = cos(30.0 * M_PI / 180.0);
	
	for (int i = 0; i < net->node_num; i++) {
		int c = net->cluster_label[PASS][i];
		int n = net->label_num[PASS][c];

		// クラスタ内のノード数が少なすぎる場合
		if(n < 2){
			continue;
		}

		double dis_z = net->node[i][2] - robo_pos[2];
		if(dis_z > net->V_thres_){
			continue;
		}
		
		double dx = net->node[i][0] - robo_pos[0];
		double dy = net->node[i][1] - robo_pos[1];
		double dis = sqrt(dx*dx + dy*dy);

		if (dis < 0.001 || dis > 2.0) continue;

		double nx = dx / dis;
		double ny = dy / dis;
		double dot = nx * front_vx + ny * front_vy;

		if (dot < angle_threshold_cos) continue;// 左右30度以内

		double score = dis / dot; 

		if(min_score > score){
			min_score = score;
			search_node = i;
		}
	}

	if(search_node != -1){
		int property_info = 0;
		if(property == through_property){
			property_info = net->through_property[search_node];
		}
		else if(property == pass_property){
			property_info = net->pass_property[search_node];
		}

		if(property_info == 1){
			current_robot_position[0] = search_node+1;
			current_robot_position[1] = net->cluster_label[property][search_node]+1;
		}
	}

	return current_robot_position;
}

std::vector<int> Goal_node_detection(struct cae* net, double goal_pos[], int property, int start_label) {

	int label = 0;
	std::vector<int>current_goal_position(3); // 0: node number, 1: cluster label, 2: subgoal flag
	double mindis = 10000000;
	int search_node = -1;
	int subgoal_flag = 1;

	printf("subgoal_flag: %d\n", subgoal_flag);
	for (int i = 0; i < net->node_num; i++) {
		double dis = 0.0;
		int c = net->cluster_label[PASS][i];
		int n = net->label_num[PASS][c];

		// クラスタ内のノード数が少なすぎる場合
		if(n < 2){
			continue;
		}
		
		if(net->cluster_label[property][i] != start_label){
			continue;
		}
		
		dis += calculate_euclid_dis(net->node[i], goal_pos, 2);

		if(subgoal_flag == 0 && dis > 1.0*1.0){
			continue;
		}
		
		if(dis < 1.0*1.0 && net->pass_property[i] == 1 && net->cluster_label[property][i] == start_label){
			subgoal_flag = 0;
		}
		
		if(subgoal_flag == 0 && mindis > dis && net->pass_property[i] == 1){
			mindis = dis;
			search_node = i;
		}
		else if(subgoal_flag == 1 && mindis > dis && net->pass_property[i] == 1 && net->contour[i] == 1){
			int connect_untra_edge_flag = 0;
			for(int j=0; j<net->edge_ct[i]; j++){
				if(net->pass_property[net->edge_set[i][j]] == 0){
					connect_untra_edge_flag = 1;
					break;
				}
			}
			if(connect_untra_edge_flag == 0){
				mindis = dis;
				search_node = i;
			}
		}
	}

	if(search_node != -1){
		int property_info = 0;
		if(property == through_property){
			property_info = net->through_property[search_node];
		}
		else if(property == pass_property){
			property_info = net->pass_property[search_node];
		}
		if(property_info == 1){
			current_goal_position[0] = search_node+1;
			current_goal_position[1] = net->cluster_label[property][search_node]+1;
			current_goal_position[2] = subgoal_flag;
		}
	}


	return current_goal_position;
}


int time_count = 0;
std::chrono::system_clock::time_point des_time;
int turn_flag = 0;
int init_finish = 0;
int c_label = 0;
double current_loc_data[3];
double prev_loc_data[3];
double robot_position[3];
double robot_quat[4];
double yaw;
double yaw360;
double start_yaw;
double goal_position[3];
double previous_goal_position[3];
int goal_clicked = -1;
int sub_goal_arrival_flag = 1;
int main_goal_flag = 0;
int previous_goal_node = MAX_CAE_NODES;
int first_goal_setting_flag = 1;


class pointcloud_subscriber : public rclcpp::Node
{
public:
  // use_tf
  std::string gng_main_frame_id;
  std::string gng_crop_frame_id;
  double gng_crop_min_x;
  double gng_crop_max_x;
  double gng_crop_min_y;
  double gng_crop_max_y;
  double gng_crop_min_z;
  double gng_crop_max_z;
  mutable bool is_slam_ready_ = false; //SLAM準備完了フラグ
  bool use_superodom_ = false; // superodomを使用するかどうかのフラグ

  double vigi_param;
// int max_layer;
  std::string home_dir_member_; // ホームディレクトリを保持するメンバー変数を追加
  std::string log_file_name_process_time_; // 全体処理時間ログファイル名
  std::string log_file_name_atc_time_; // ATC処理時間専用のログファイル名

  // モード管理用のフラグ (初期状態は停止: false)
  std::atomic<bool> is_mlatc_enabled{false};
  std::thread pipe_thread_;

public:
  pointcloud_subscriber()
  : Node("pointcloud_subscriber")
  {
	
	declare_parameter("pointCloudTopic", "/cloud_registered");
    get_parameter("pointCloudTopic", pointCloudTopic);

	// ATC parameters
	vigi_param = this->declare_parameter<double>("vigi_param", 0.3);
	// max_layer = this->declare_parameter<int>("max_layer", 2);
	use_superodom_ = this->declare_parameter<bool>("use_superodom", false); // パラメータを宣言

	// use_tf
	// gng_main_frame_id = this->declare_parameter<std::string>("gng_main_frame_id","odom");
	// gng_crop_frame_id = this->declare_parameter<std::string>("gng_crop_frame_id","base_footprint");
	gng_main_frame_id = this->declare_parameter<std::string>("gng_main_frame_id","map");
	gng_crop_frame_id = this->declare_parameter<std::string>("gng_crop_frame_id","map_body");
	gng_crop_min_x = this->declare_parameter<double>("gng_crop_min_x", -999.9);
	gng_crop_max_x = this->declare_parameter<double>("gng_crop_max_x", 999.9);
	gng_crop_min_y = this->declare_parameter<double>("gng_crop_min_y", -999.9);
	gng_crop_max_y = this->declare_parameter<double>("gng_crop_max_y", 999.9);
	gng_crop_min_z = this->declare_parameter<double>("gng_crop_min_z", -999.9);
	gng_crop_max_z = this->declare_parameter<double>("gng_crop_max_z", 1.0);

	std::cout << gng_main_frame_id << std::endl;

	// ログファイル名をコンストラクタで一度だけ生成
    auto now = std::chrono::system_clock::now();
    auto in_time_t_for_log = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss_for_log; // 変数名を変更
    ss_for_log << std::put_time(std::localtime(&in_time_t_for_log), "%Y%m%d_%H%M%S");
    std::string date_str  = ss_for_log.str();
    const char* home_env = std::getenv("HOME");
    if (home_env != nullptr) {
        home_dir_member_ = std::string(home_env); // メンバー変数に格納
    } else {
        RCLCPP_WARN(this->get_logger(), "HOME environment variable not set. Using current directory for logs.");
        home_dir_member_ = "."; // フォールバックとしてカレントディレクトリを使用
    }
    std::string log_file_path_process_time = home_dir_member_ + "/moovo_ws/data/process_time/"; // メンバー変数を使用
    log_file_name_process_time_ = log_file_path_process_time + "all_proc_time_" + date_str  + ".log";

	// ATC処理時間専用のログファイル名を設定
    std::string log_file_path_atc_time = home_dir_member_ + "/moovo_ws/data/process_time/";
    log_file_name_atc_time_ = log_file_path_atc_time + "atc_proc_time_" + date_str + ".log";


	// rclcpp::QoS qos_settings{rclcpp::KeepAll()};
	// qos_settings.reliability(rclcpp::ReliabilityPolicy::Reliable);

	goal_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
		"/move_base_simple/goal", 10, std::bind(&pointcloud_subscriber::goal_topic_callback, this, _1));

	//SLAM同期完了トピックを購読するSubscription
    sync_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
        "/sync_status", 10, std::bind(&pointcloud_subscriber::sync_callback, this, _1));

    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    //   "livox/lidar", 10, std::bind(&pointcloud_subscriber::topic_callback, this, _1));
	  pointCloudTopic, 10, std::bind(&pointcloud_subscriber::topic_callback, this, _1));
	 	// pointCloudTopic, qos_settings, std::bind(&pointcloud_subscriber::topic_callback, this, _1));


	//camera_Angle = this->declare_parameter<double>("camera_Angle", RGBD_CAMERA_ANGLE);
    node = rclcpp::Node::make_shared("Node_Pos_to_pointcloud2");
	node2 = rclcpp::Node::make_shared("Node_Pos_to_pointcloud22");
	node3 = rclcpp::Node::make_shared("Node_Pos_to_pointcloud23");
    edge_node = rclcpp::Node::make_shared("Edge_marker");
	edge_node2 = rclcpp::Node::make_shared("Edge_marker2");
	edge_node3 = rclcpp::Node::make_shared("Edge_marker3");
    cmd_vel_node = rclcpp::Node::make_shared("trobot_controller");
	untra_node = rclcpp::Node::make_shared("untraversability_nodes");

    g_pub_gng_node = node->create_publisher<sensor_msgs::msg::PointCloud2>("atc_node", rclcpp::QoS(10));
	pub_gng_edge = edge_node->create_publisher<visualization_msgs::msg::Marker>("atc_edge", 10);
	g_pub_gng_node2 = node2->create_publisher<sensor_msgs::msg::PointCloud2>("atc_node2", rclcpp::QoS(10));
	pub_gng_edge2 = edge_node2->create_publisher<visualization_msgs::msg::Marker>("atc_edge2", 10);
	g_pub_gng_node3 = node3->create_publisher<sensor_msgs::msg::PointCloud2>("atc_node3", rclcpp::QoS(10));
	pub_gng_edge3 = edge_node3->create_publisher<visualization_msgs::msg::Marker>("atc_edge3", 10);
	pub_cmd_vel = cmd_vel_node->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel_auto", 10);
	pub_route_edge = edge_node->create_publisher<visualization_msgs::msg::Marker>("route_edge_global", 10);
	startnode = edge_node->create_publisher<visualization_msgs::msg::Marker>("start_node_global", 10);
	goalnode = edge_node->create_publisher<visualization_msgs::msg::Marker>("goal_node_global", 10);
	pub_demo_goalpoint1 = edge_node->create_publisher<visualization_msgs::msg::Marker>("demo_goalpoint_1", 10);
	pub_demo_goalpoint2 = edge_node->create_publisher<visualization_msgs::msg::Marker>("demo_goalpoint_2", 10);

	pub_global_route = this->create_publisher<visualization_msgs::msg::Marker>("Global_Route", 10);
	
	depth_image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image", 10);

	next_target_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("next_target_point", 10);
	next_target_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("next_target_marker", 10);

	// node4 = rclcpp::Node::make_shared("Node_Pos_to_pointcloud24");
	// g_pub_gng_node4 = node4->create_subscription<sensor_msgs::msg::PointCloud2>("gng_node4", 10, std::bind(&pointcloud_subscriber::topic_callback, this, _1));

	// use_tf
	tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

	atc_time_publisher_ = this->create_publisher<std_msgs::msg::Float64>("atc_processing_time", 10);

    RCLCPP_INFO(this->get_logger(), "PointCloud Subscriber Node has been started.");

	init_genrand((unsigned long)time(NULL));

	// パイプ監視スレッドの開始
	pipe_thread_ = std::thread(&pointcloud_subscriber::pipe_loop, this);
    RCLCPP_INFO(this->get_logger(), "Pipe listener started. Use 'echo t > /tmp/mlatc_pipe' to toggle mode.");
    

  }

  // デストラクタでスレッドをクリーンアップ
  ~pointcloud_subscriber() {
  	if (pipe_thread_.joinable()) {
		pipe_thread_.detach(); 
	}
  }


  std::string pointCloudTopic;
//   std::string gngViewFrame;
  

private:
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr next_target_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr next_target_marker_pub_;



  	//SLAM同期完了トピックのコールバック関数
  	void sync_callback(const std_msgs::msg::Bool::SharedPtr msg) const
  {
      if (msg->data && !is_slam_ready_) {
          RCLCPP_INFO(this->get_logger(), "\033[1;34mSLAM is synchronized. Starting ATC processing.\033[0m");
          is_slam_ready_ = true;
      }
  }

	void goal_topic_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) const
  {
	goal_position[0] = msg->pose.position.x; 
	goal_position[1] = msg->pose.position.y;
	goal_position[2] = 0.0;//msg->pose.position.z
	goal_clicked = 1;
	first_goal_setting_flag = 0;
  }

  // 別ターミナルからの命令を待機するループ
  void pipe_loop() {
	std::string pipe_path = "/tmp/mlatc_pipe";

	while (rclcpp::ok()) {
		std::ifstream pipe(pipe_path);
		std::string input = "";

		// パイプに書き込みがあるまでここで待機
		if (pipe >> input) {
			// 文字列が空でないことを確認し、完全に一致するかチェック
			if (!input.empty()) {
				if (input == "t" || input == "T") {
					is_mlatc_enabled = !is_mlatc_enabled;
					RCLCPP_INFO(this->get_logger(), "Mode Switched by Pipe: %s", 
						is_mlatc_enabled ? "ON" : "OFF");
				}
			}
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(200));
	}
  }

  void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) const
  {

	//SLAMの準備ができていなければ処理を中断
	if (use_superodom_) {
		if (!is_slam_ready_) {
			RCLCPP_INFO_ONCE(this->get_logger(), "Waiting for SLAM synchronization signal...");
			return;
		}
		else{
			RCLCPP_INFO_ONCE(this->get_logger(), "SLAM is ready. Processing point cloud data.");
		}
	}

	// Callback全体の処理時間計測開始
    std::chrono::steady_clock::time_point callback_start_time, callback_end_time;
    callback_start_time = std::chrono::steady_clock::now();

	//robot_position --------
    geometry_msgs::msg::TransformStamped t;
	// t = tf_buffer_->lookupTransform(gng_main_frame_id, gng_crop_frame_id, tf2::TimePointZero, tf2::durationFromSec(1.0));
	try {
		t = tf_buffer_->lookupTransform(gng_main_frame_id, gng_crop_frame_id, tf2::TimePointZero, tf2::durationFromSec(1.0));
	} catch (const tf2::TransformException &ex) {
		RCLCPP_ERROR(this->get_logger(), "Transform lookup failed: %s", ex.what());
		return;
	}
    robot_position[0] = t.transform.translation.x;
    robot_position[1] = t.transform.translation.y;
    robot_position[2] = t.transform.translation.z;
	robot_quat[0] = t.transform.rotation.w;
	robot_quat[1] = t.transform.rotation.x;
	robot_quat[2] = t.transform.rotation.y;
	robot_quat[3] = t.transform.rotation.z;

	yaw = atan2(2.0 * (robot_quat[1]*robot_quat[2] + robot_quat[0]*robot_quat[3]), robot_quat[0]*robot_quat[0] + robot_quat[1]*robot_quat[1] - robot_quat[2]*robot_quat[2] - robot_quat[3]*robot_quat[3]);
	yaw = yaw * (180 / M_PI);

	printf("Robot Position: %f, %f, %f\n", robot_position[0], robot_position[1], robot_position[2]);
	yaw360 = yaw;
	if(yaw < 0){
		yaw360 = 360 + yaw;
	}
	printf("Robot Yaw: %lf\n", yaw360);

    // use_tf
	// gng_main用(odom→LiDAR座標)
	geometry_msgs::msg::TransformStamped gng_main_tf_stamp;
	std::string fromFrameRel= gng_main_frame_id;
	std::string toFrameRel= msg->header.frame_id.c_str();
	try {
		gng_main_tf_stamp = tf_buffer_->lookupTransform(
		fromFrameRel, toFrameRel,
		tf2::TimePointZero);	
	} catch (const tf2::TransformException & ex) {
		RCLCPP_INFO(
		this->get_logger(), "Could not transform %s to %s: %s",
		fromFrameRel.c_str(), toFrameRel.c_str(), ex.what());
		return;
	}
	tf2::Quaternion gng_main_quat(
		gng_main_tf_stamp.transform.rotation.x,
		gng_main_tf_stamp.transform.rotation.y,
		gng_main_tf_stamp.transform.rotation.z,
		gng_main_tf_stamp.transform.rotation.w
	);
	tf2::Matrix3x3 gng_main_mat33(gng_main_quat);
	
	// use_tf
	// gng_crop用(base_footprint→LiDAR座標)
	geometry_msgs::msg::TransformStamped gng_crop_tf_stamp;
	fromFrameRel= gng_crop_frame_id;
	toFrameRel= msg->header.frame_id.c_str();
	try {
		gng_crop_tf_stamp = tf_buffer_->lookupTransform(
		fromFrameRel, toFrameRel,
		tf2::TimePointZero);	
	} catch (const tf2::TransformException & ex) {
		RCLCPP_INFO(
		this->get_logger(), "Could not transform %s to %s: %s",
		fromFrameRel.c_str(), toFrameRel.c_str(), ex.what());
		return;
	}
	tf2::Quaternion gng_crop_quat(
		gng_crop_tf_stamp.transform.rotation.x,
		gng_crop_tf_stamp.transform.rotation.y,
		gng_crop_tf_stamp.transform.rotation.z,
		gng_crop_tf_stamp.transform.rotation.w
	);
	tf2::Matrix3x3 gng_crop_mat33(gng_crop_quat);

	
    static int init_flag = 1;
	static struct ml_atc *ml_net = NULL;
	// static struct cae* net = NULL;	//1st layer
	// static struct cae* net2 = NULL;	//2nd layer
	// static struct cae* net3 = NULL;	//3rd layer
    static double **pointcloud_data;
    int data_size = 0;
    	
    if(init_flag == 1){
		ml_net = (struct ml_atc*)malloc(sizeof(struct ml_atc));
		ml_net->net = initialize_cae(vigi_param);
		
		ml_net->parent = NULL;
		ml_net->child = NULL;
		ml_net->layer_num = 0;

		ml_net->net->search_radius = vigi_param;
		
		struct ml_atc* lower_layer = ml_net; 

		const int max_layer = MAX_LAYER;
		const double alpha = 5; // parameter

		double pow_alpha = 1;
		double sum_V_thres_ = vigi_param;
		for(int i = 1; i < max_layer; i++){
			struct ml_atc* r = (struct ml_atc*)malloc(sizeof(struct ml_atc));
			pow_alpha *= alpha;
			r->net = initialize_cae(pow_alpha*vigi_param);
			sum_V_thres_ += pow_alpha * vigi_param;
			r->net->search_radius = sum_V_thres_;
			
			r->layer_num = i;
			r->child = lower_layer;
			r->parent = NULL;
			lower_layer->parent = r;
			lower_layer = r;
		}
		
        init_flag = 0;
        pointcloud_data = malloc2d_double(640 * 576, DIM);
        // std::cout << "Node number = " << net->node_num << std::endl;
    }

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
	sensor_msgs::PointCloud2Iterator<float> iter_i(*msg, "intensity"); 
    
	const double c_r = cos(trobot_param.angle_y);
    const double s_r = sin(trobot_param.angle_y);
	double d_coeff = 0.0;

    for(unsigned int i = 0; iter_x != iter_x.end(); ++i,++iter_x, ++iter_y, ++iter_z, ++iter_i)
    {
        if(*iter_x != 0 || *iter_y != 0 || *iter_z != 0){
			float x, y, z;
			x = *iter_x;
			y = *iter_y;
			z = *iter_z;
			double dis = sqrt(x*x+y*y+z*z);

			// use_tf
			// 有効点群の範囲制限(gng_crop_frame_id座標系から見たとき)
			double crop_frame_pcd_x = x*gng_crop_mat33[0][0]+y*gng_crop_mat33[0][1]+z*gng_crop_mat33[0][2]+gng_crop_tf_stamp.transform.translation.x;
			double crop_frame_pcd_y = x*gng_crop_mat33[1][0]+y*gng_crop_mat33[1][1]+z*gng_crop_mat33[1][2]+gng_crop_tf_stamp.transform.translation.y;
			double crop_frame_pcd_z = x*gng_crop_mat33[2][0]+y*gng_crop_mat33[2][1]+z*gng_crop_mat33[2][2]+gng_crop_tf_stamp.transform.translation.z;
			if(crop_frame_pcd_x < gng_crop_min_x) continue;
			if(crop_frame_pcd_x > gng_crop_max_x) continue;
			if(crop_frame_pcd_y < gng_crop_min_y) continue;
			if(crop_frame_pcd_y > gng_crop_max_y) continue;
			if(crop_frame_pcd_z < gng_crop_min_z) continue;
			if(crop_frame_pcd_z > gng_crop_max_z) continue;
			// 有効点群の座標変換(gng_main_frame_id座標系から見たとき)
			pointcloud_data[data_size][0] = x*gng_main_mat33[0][0]+y*gng_main_mat33[0][1]+z*gng_main_mat33[0][2]+gng_main_tf_stamp.transform.translation.x;
            pointcloud_data[data_size][1] = x*gng_main_mat33[1][0]+y*gng_main_mat33[1][1]+z*gng_main_mat33[1][2]+gng_main_tf_stamp.transform.translation.y;
            pointcloud_data[data_size][2] = x*gng_main_mat33[2][0]+y*gng_main_mat33[2][1]+z*gng_main_mat33[2][2]+gng_main_tf_stamp.transform.translation.z;
			if(DIM > 3) pointcloud_data[data_size][3] = (double)*iter_i/dis;
            data_size++;
        }
    }

	// ATC知覚システム
	static int count = 0;
	static int data_count = 0;

    // std::chrono::system_clock::time_point gng_proc_start, gng_proc_end;
	// gng_proc_start = std::chrono::system_clock::now();
	
	std::chrono::steady_clock::time_point start, end;
	start = std::chrono::steady_clock::now();


    if(data_size != 0){
		ml_net->net->V_thres_ = vigi_param;

		//フラグの状態に応じて呼び出しと表示を切り替え
		if (is_mlatc_enabled) {
			// cae_main(ml_net->net, pointcloud_data, data_size, 0);	//1st layer learning
			mlatc_main(ml_net, pointcloud_data, data_size, robot_position, yaw);	//1st layer learning
			//mlatc_main(ml_net->child, ml_net->net->node, ml_net->net->node_num);	//2nd layer learning
			std::cout << "MLATC:on" << std::endl;
		} else {
			std::cout << "MLATC:off" << std::endl;
		}

		topological_clustering(ml_net->net, TRA);
		topological_clustering(ml_net->net, PASS);

		// printf("V_thres_ = %f\n", ml_net->net->V_thres_);
		count++;
	}
	
	// struct cae* net3 = ml_net->parent->parent->net;
	struct cae* net2 = ml_net->parent->net;
	struct cae* net = ml_net->net;

	end = std::chrono::steady_clock::now();
	double atc_proc_time = static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(end - start).count() / 1000.0);
	
	// gng_proc_end = std::chrono::system_clock::now();
	// double atc_proc_time = static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(gng_proc_end - gng_proc_start).count() / 1000.0);

	data_count += data_size;

	std::cout << "Processing time = " << atc_proc_time << " [ms]" << std::endl;
    std::cout << "Data size =" << data_count << ", Node number = " << net->node_num << std::endl;
	

	// ATC処理時間のログファイルへの書き出し処理（一括処理用）
    std::ofstream atc_time_log_file(log_file_name_atc_time_, std::ios::app); 
    if (atc_time_log_file.is_open()) {
        atc_time_log_file << atc_proc_time << std::endl; 
        atc_time_log_file.close(); // 書き込み後すぐにファイルを閉じる
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to open log file for appending: %s", log_file_name_atc_time_.c_str());
    }


	// ATC処理時間のパブリッシュ（リアルタイム用）
	auto time_msg = std_msgs::msg::Float64();
    time_msg.data = atc_proc_time;
    atc_time_publisher_->publish(time_msg);


	//rvizへの表示
	std::shared_ptr<sensor_msgs::msg::PointCloud2> node2_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
	node2_msg->header.frame_id=gng_main_frame_id;
	 //node2_msg->header.frame_id="base_link";
    node2_msg->height=1;
	node2_msg->is_dense=false;
	node2_msg->is_bigendian=false;
	node2_msg->width=net->node_num;
	node2_msg->fields.clear();
	node2_msg->fields.reserve(1);
	node2_msg->data.resize(net->node_num);

	sensor_msgs::PointCloud2Modifier pcd_modifier(*node2_msg);
    //pcd_modifier.setPointCloud2FieldsByString(1, "xyz");
    pcd_modifier.setPointCloud2FieldsByString(2, "xyz","rgb");

	sensor_msgs::PointCloud2Iterator<float> iter_pub_x(*node2_msg, "x");
	sensor_msgs::PointCloud2Iterator<float> iter_pub_y(*node2_msg, "y");
	sensor_msgs::PointCloud2Iterator<float> iter_pub_z(*node2_msg, "z");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_r(*node2_msg, "r");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_g(*node2_msg, "g");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_b(*node2_msg, "b");

	auto edge_lines = visualization_msgs::msg::Marker();
	edge_lines.header.stamp = edge_node->now();
    edge_lines.header.frame_id = gng_main_frame_id;
	//edge_lines.header.frame_id = "base_link";
    edge_lines.ns = "edge_lines";
    edge_lines.id = 0;
    edge_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge_lines.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	// edge_lines.scale.x = 0.1;
	edge_lines.scale.x = 0.01;
    
    edge_lines.color.a = 1.0;
    edge_lines.color.r = 0.0;
    edge_lines.color.g = 1.0;
    edge_lines.color.b = 0.0;

	std::shared_ptr<sensor_msgs::msg::PointCloud2> node2_msg2 = std::make_shared<sensor_msgs::msg::PointCloud2>();
	node2_msg2->header.frame_id=gng_main_frame_id;
	 //node2_msg->header.frame_id="base_link";
    node2_msg2->height=1;
	node2_msg2->is_dense=false;
	node2_msg2->is_bigendian=false;
	node2_msg2->width=net2->node_num;
	node2_msg2->fields.clear();
	node2_msg2->fields.reserve(1);
	node2_msg2->data.resize(net2->node_num);

	sensor_msgs::PointCloud2Modifier pcd_modifier2(*node2_msg2);
    //pcd_modifier.setPointCloud2FieldsByString(1, "xyz");
    pcd_modifier2.setPointCloud2FieldsByString(2, "xyz","rgb");

	sensor_msgs::PointCloud2Iterator<float> iter_pub_x2(*node2_msg2, "x");
	sensor_msgs::PointCloud2Iterator<float> iter_pub_y2(*node2_msg2, "y");
	sensor_msgs::PointCloud2Iterator<float> iter_pub_z2(*node2_msg2, "z");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_r2(*node2_msg2, "r");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_g2(*node2_msg2, "g");
    sensor_msgs::PointCloud2Iterator<int8_t> iter_pub_b2(*node2_msg2, "b");

	auto edge_lines2 = visualization_msgs::msg::Marker();
	edge_lines2.header.stamp = edge_node2->now();
    edge_lines2.header.frame_id = gng_main_frame_id;
	//edge_lines.header.frame_id = "base_link";
    edge_lines2.ns = "edge_lines";
    edge_lines2.id = 0;
    edge_lines2.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge_lines2.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	edge_lines2.scale.x = 0.01;
	// edge_lines.scale.x = 0.01;
    edge_lines2.color.a = 1.0;
    edge_lines2.color.r = 1.0;
    edge_lines2.color.g = 1.0;
    edge_lines2.color.b = 1.0;

	// startnode マーカーの定義と基本設定
    auto start_marker = visualization_msgs::msg::Marker();
    start_marker.header.stamp = this->now(); 
    start_marker.header.frame_id = gng_main_frame_id;
    start_marker.ns = "start_node_robot";         
    start_marker.id = 0;                          
    start_marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    start_marker.action = visualization_msgs::msg::Marker::ADD;

    // OBJファイルのパスを指定
    start_marker.mesh_resource = "file://" + home_dir_member_ + "/Outdoor_ws/data/obj/CLIMBER01.obj";

    start_marker.scale.x = 0.02;
    start_marker.scale.y = 0.02;
    start_marker.scale.z = 0.02;

    // 色を設定 (OBJファイルに色情報が含まれていない場合や、mesh_use_embedded_materials=falseの場合)
    // start_marker.color.a = 1.0; // 不透明度
    // start_marker.color.r = 1.0; // 例: 黄色
    // start_marker.color.g = 1.0;
    // start_marker.color.b = 0.0;
	start_marker.mesh_use_embedded_materials = true; // OBJファイルに埋め込まれたマテリアルを使用する場合


	auto goal_marker = visualization_msgs::msg::Marker();
    goal_marker.header.stamp = this->now(); 
    goal_marker.header.frame_id = gng_main_frame_id;
    goal_marker.ns = "goal_node_flag";         
    goal_marker.id = 0;                          
    goal_marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    goal_marker.action = visualization_msgs::msg::Marker::ADD;

    // OBJファイルのパスを指定
    // goal_marker.mesh_resource = "file:///home/toda/ozaki_data/obj/CLIMBER01.obj";

    goal_marker.scale.x = 0.1;
    goal_marker.scale.y = 0.1;
    goal_marker.scale.z = 0.1;

    // 色を設定 (OBJファイルに色情報が含まれていない場合や、mesh_use_embedded_materials=falseの場合)
    // goal_marker.color.a = 1.0; // 不透明度
    // goal_marker.color.r = 1.0; // 例: 黄色
    // goal_marker.color.g = 1.0;
    // goal_marker.color.b = 0.0;
	goal_marker.mesh_use_embedded_materials = true; // OBJファイルに埋め込まれたマテリアルを使用する場合

	//demo_goalpoint_1
	// auto demogoal1_marker = visualization_msgs::msg::Marker();
    // demogoal1_marker.header.stamp = this->now();
	// demogoal1_marker.header.frame_id = gng_main_frame_id;
    // demogoal1_marker.ns = "sphere";
    // demogoal1_marker.id = 0;
    // demogoal1_marker.type = visualization_msgs::msg::Marker::SPHERE;
    // demogoal1_marker.action = visualization_msgs::msg::Marker::ADD;
	// demogoal1_marker.color.a = 1.0; // 不透明度
    // demogoal1_marker.color.r = 1.0; // 例: 黄色
    // demogoal1_marker.color.g = 1.0;
    // demogoal1_marker.color.b = 0.0;
    // demogoal1_marker.scale.x = demogoal1_marker.scale.y = demogoal1_marker.scale.z = 0.5;

	//demo_goalpoint_2
	// auto demogoal2_marker = visualization_msgs::msg::Marker();
    // demogoal2_marker.header.stamp = this->now();
	// demogoal2_marker.header.frame_id = gng_main_frame_id;
    // demogoal2_marker.ns = "sphere";
    // demogoal2_marker.id = 0;
    // demogoal2_marker.type = visualization_msgs::msg::Marker::SPHERE;
    // demogoal2_marker.action = visualization_msgs::msg::Marker::ADD;
	// demogoal2_marker.color.a = 1.0; // 不透明度
    // demogoal2_marker.color.r = 0.0; // 例: 黄色
    // demogoal2_marker.color.g = 1.0;
    // demogoal2_marker.color.b = 1.0;
    // demogoal2_marker.scale.x = demogoal2_marker.scale.y = demogoal2_marker.scale.z = 0.5;

	//route
	auto route_lines = visualization_msgs::msg::Marker(); //pathplaning
	route_lines.header.stamp = edge_node->now();
    route_lines.header.frame_id = gng_main_frame_id;
    route_lines.ns = "edge_lines";
    route_lines.id = 0;
    // route_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
	route_lines.type = visualization_msgs::msg::Marker::LINE_STRIP;
    route_lines.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	route_lines.scale.x = 0.1;
    route_lines.color.a = 1.0;
    route_lines.color.r = 1.0;
    route_lines.color.g = 0.7;
    route_lines.color.b = 0.0;

	
	for(unsigned int i = 0; i < net->node_num; ++i,++iter_pub_x, ++iter_pub_y, ++iter_pub_z,
											++iter_pub_r, ++iter_pub_g, ++iter_pub_b){
            
		*iter_pub_r = 255;
		*iter_pub_g = 255;
		*iter_pub_b = 255;

		// if (net->through_property[i] == 1) {
		if (net->pass_property[i] == 1) {
			
			if (net->unsafe_proximity_dist[i] < 10000000) { // INFでない場合
				// 距離が1に近いほど濃い緑(0,128,0)、遠いほど白(255,255,255)に近づく
				// 例として、最大距離を10と仮定して線形に変化させる
				const int max_dist = 5;
				double ratio = std::min(1.0, (double)(net->unsafe_proximity_dist[i] - 1) / (max_dist - 1));
				
				*iter_pub_r = (int)(0 + ratio * (255 - 0));
				*iter_pub_g = (int)(128 + ratio * (255 - 128));
				*iter_pub_b = (int)(0 + ratio * (255 - 0));
			}
			else {
				// 危険が見つからなかったノードは青
				*iter_pub_r = 0;
				*iter_pub_g = 0;
				*iter_pub_b = 255;
			}
			
		}else{
		    *iter_pub_r = 255;
		    *iter_pub_g = 0;
		    *iter_pub_b = 0;
		}

		if(net->freeArea_property[i] == 1){
			if(net->pass_property[i] == 0){
				*iter_pub_r = 255;
				*iter_pub_g = 0;
				*iter_pub_b = 100;
			}
			else{
				*iter_pub_r = 255;
				*iter_pub_g = 0;
				*iter_pub_b = 255;
			}
		}

		if (net->contour[i] == 1) {
			*iter_pub_r = 255;
			*iter_pub_g = 255;
			*iter_pub_b = 0;
		}

		// int c = net->cluster_label[TRA][i];
		// int n = net->label_num[TRA][c];
		int c = net->cluster_label[PASS][i];
		int n = net->label_num[PASS][c];
		float x, y, z;

		// if(n > 100){
			// init_genrand((unsigned long)c);
			// *iter_pub_r = (int)(rnd()*255.0);
			// *iter_pub_g = (int)(rnd()*255.0);
			// *iter_pub_b = (int)(rnd()*255.0);//(int)(net->node[i][10]*255.0);
			x = (float)net->node[i][0];
			y = (float)net->node[i][1];
			z = (float)net->node[i][2];//-trobot_param.camera_height;
		// }else{
		// 	*iter_pub_r = 0;
		// 	*iter_pub_g = 0;
		// 	*iter_pub_b = 0;
		// 	x = 100000;
		// 	y = 100000;
		// 	z = 100000;
		// } 


		*iter_pub_x = x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
		*iter_pub_y = y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
		*iter_pub_z = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];

		if(i != net->node_num -1){
			for(unsigned int j=0;j<net->edge_ct[i];j++){
				int k = net->edge_set[i][j];
				if(k != -1 /*&& n > 100*/){
					geometry_msgs::msg::Point p;
					p.x = *iter_pub_x;
					p.y = *iter_pub_y;
					p.z = *iter_pub_z;
					edge_lines.points.push_back(p);
					x = (float)net->node[k][0];
					y = (float)net->node[k][1];
					z = (float)net->node[k][2];//-trobot_param.camera_height;
					p.x = x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
					p.y = y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
					p.z = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];
					edge_lines.points.push_back(p);
				}
			}
		}
    }

	auto edge_lines3 = visualization_msgs::msg::Marker();
	edge_lines3.header.stamp = edge_node3->now();
    edge_lines3.header.frame_id = gng_main_frame_id;
	//edge_lines.header.frame_id = "base_link";
    edge_lines3.ns = "edge_lines";
    edge_lines3.id = 0;
    edge_lines3.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge_lines3.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	edge_lines3.scale.x = 0.05;
	// edge_lines.scale.x = 0.01;
    
    edge_lines3.color.a = 1.0;
    edge_lines3.color.r = 1.0;
    edge_lines3.color.g = 1.0;
    edge_lines3.color.b = 1.0;

	for(unsigned int i = 0; i < net2->node_num; ++i,++iter_pub_x2, ++iter_pub_y2, ++iter_pub_z2,
											++iter_pub_r2, ++iter_pub_g2, ++iter_pub_b2){
            
		*iter_pub_r2 = 255;
		*iter_pub_g2 = 0;
		*iter_pub_b2 = 0;

		float x, y, z;
		x = (float)net2->node[i][0];
		y = (float)net2->node[i][1];
		z = (float)net2->node[i][2]+5.0;//-trobot_param.camera_height;


		*iter_pub_x2 = x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
		*iter_pub_y2 = y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
		*iter_pub_z2 = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];

		for(int j = 0; j < net2->child_count[i]; j++){
			int index = net2->child_node[i][j];

			geometry_msgs::msg::Point p;
			p.x = *iter_pub_x2;
			p.y = *iter_pub_y2;
			p.z = *iter_pub_z2;
			edge_lines2.points.push_back(p);
			x = (float)net->node[index][0];
			y = (float)net->node[index][1];
			z = (float)net->node[index][2];//-trobot_param.camera_height;
			p.x = x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
			p.y = y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
			p.z = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];
			edge_lines2.points.push_back(p);
		}


		
		if(i != net2->node_num -1){
			for(unsigned int j=0;j<net2->edge_ct[i];j++){
				int k = net2->edge_set[i][j];
				if(k != -1){
					geometry_msgs::msg::Point p;
					p.x = *iter_pub_x2;
					p.y = *iter_pub_y2;
					p.z = *iter_pub_z2;
					edge_lines3.points.push_back(p);
					x = (float)net2->node[k][0];
					y = (float)net2->node[k][1];
					z = (float)net2->node[k][2]+5.0;//-trobot_param.camera_height;
					p.x = x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
					p.y = y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
					p.z = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];
					edge_lines3.points.push_back(p);
				}
			}
		}
    }

	static int sg_node[2] = { -1 };// sg_node[0] = start, sg_node[1] = goal
	static double route[MAX_CAE_NODES][3] = { 0 };
	static int nodenum[MAX_CAE_NODES] = { 0 };
	static double trace_route[100][3] = { 0 };
	int cal_size = 10;
	double Input_dijk[cal_size][3];
	double outp[2] = { 0.0, 0.0 };//motor 0:L,1:R
	double motor_output[2] = {0.0, 0.0};	//motor 0:L 1:R
	double pre_motor_output[2] = {0.0, 0.0};	//motor 0:L 1:R
	double turn_vel = trobot_param.velocity;
	int pathcount = -1;
	int through_label = -1;
	int path_detection = 0; // 0:failure pathplaning   1:success pathplanning
	int startnode_detection = 0; // 0:failure startnode detection   1:success startnode detection
	auto cmd_vel_msg = geometry_msgs::msg::TwistStamped();



	if (net->node_num > 2){

		std::vector<int> roboPos_through;
		roboPos_through = Position_node_detection(net, robot_position, yaw, pass_property);
		
		if (!roboPos_through.empty()) {
			
			through_label = roboPos_through[1] - 1;

			std::vector<int> goalPos_through;
			goalPos_through = Goal_node_detection(net, goal_position, pass_property, through_label);

			if(through_label != -1){

				startnode_detection = 1;

				int subgoal_flag = goalPos_through[2];

				int start_label = through_label;
				int goal_label = goalPos_through[1] - 1;
				
				sg_node[0] = roboPos_through[0] - 1;

				if(subgoal_flag == 0){
					sg_node[1] = goalPos_through[0] - 1;
					main_goal_flag = 1;
				}
				else{										//subgoalを毎度変更
					sg_node[1] = goalPos_through[0] - 1;
					main_goal_flag = 0;
				}
				// else if((subgoal_flag == 1 && main_goal_flag == 1 /*(sub_goal_arrival_flag == 1 || main_goal_flag == 1)*/)
				// 	||  ((goal_position[0] != previous_goal_position[0] || goal_position[1] != previous_goal_position[1]) && first_goal_setting_flag == 0)
				// 	||  (start_label != net->cluster_label[pass_property][sg_node[1]])){
				// 	sg_node[1] = goalPos_through[0] - 1;
				// 	sub_goal_arrival_flag = 0;
				// 	main_goal_flag = 0;
				// }

				previous_goal_position[0] = goal_position[0];
				previous_goal_position[1] = goal_position[1];

				//start_node
				start_marker.pose.position.x = net->node[sg_node[0]][0];
				start_marker.pose.position.y = net->node[sg_node[0]][1];
				start_marker.pose.position.z = net->node[sg_node[0]][2];
				start_marker.pose.orientation.w = robot_quat[0];
				start_marker.pose.orientation.x = robot_quat[1];
				start_marker.pose.orientation.y = robot_quat[2];
				start_marker.pose.orientation.z = robot_quat[3];

				//demo_goalpoint
				// demogoal1_marker.pose.position.x = 3.09;
				// demogoal1_marker.pose.position.y = -10.5;
				// demogoal1_marker.pose.position.z = 0.0;

				// demogoal2_marker.pose.position.x = -7.25;
				// demogoal2_marker.pose.position.y = -10.5;
				// demogoal2_marker.pose.position.z = 0.0;


				printf("sg_node[0](start), sg_node[1](goal): %d, %d\n",sg_node[0], sg_node[1]);
				printf("start_label, goal_label: %d, %d\n",start_label, goal_label);

				if (sg_node[0] != -1 && sg_node[1] != -1 ) {
					// printf("start_node_position: x: %lf, y: %lf, z: %lf\n", net->node[sg_node[0]][0],net->node[sg_node[0]][1],net->node[sg_node[0]][2]);
					// printf("goal_node_position: x: %lf, y: %lf, z: %lf\n", net->node[sg_node[1]][0],net->node[sg_node[1]][1],net->node[sg_node[1]][2]);
					// printf("goal_position: x: %lf, y: %lf, z: %lf\n", goal_position[0], goal_position[1], goal_position[2]);
					if(goal_position[2] == 0 && goal_clicked == 1){
						if(start_label == goal_label){
							if(subgoal_flag == 0){
								//goal_node
								goal_marker.pose.position.x = net->node[sg_node[1]][0];
								goal_marker.pose.position.y = net->node[sg_node[1]][1];
								goal_marker.pose.position.z = net->node[sg_node[1]][2];
								goal_marker.mesh_resource = "file://" + home_dir_member_ + "/Outdoor_ws/data/obj/Goal.obj";
								// goal_marker.color.a = 1.0;
								// goal_marker.color.r = 0.0;
								// goal_marker.color.g = 1.0;
								// goal_marker.color.b = 1.0;

								pathcount = calc_astar(sg_node[0], sg_node[1], 0, net, route, nodenum, start_label, goal_label, modified_total);
								path_detection = 1; // main goal
							}
							else if(subgoal_flag == 1){
								//sub goal_node
								goal_marker.pose.position.x = net->node[sg_node[1]][0];
								goal_marker.pose.position.y = net->node[sg_node[1]][1];
								goal_marker.pose.position.z = net->node[sg_node[1]][2];
								goal_marker.mesh_resource = "file://" + home_dir_member_ + "/Outdoor_ws/data/obj/SubGoal.obj";
								// goal_marker.color.a = 1.0;
								// goal_marker.color.r = 1.0;
								// goal_marker.color.g = 0.0;
								// goal_marker.color.b = 0.5;

								
								pathcount = calc_astar(sg_node[0], sg_node[1], 0, net, route, nodenum, start_label, goal_label, modified_total);
								path_detection = 2; // sub goal
							}
							else{
								printf("Can't find Sub_Goal\n");
							}
						}
					}
			
				}

					printf("pathcount = %d\n", pathcount);
					
					if(pathcount > 1){ // 点が2つ以上ないと線は描画できない
                        // 平滑化された経路(route配列)の座標を直接マーカーに追加する
                        // route配列はゴールからスタートの逆順なので、pathcount-1から逆順にループ
						auto route_lines_global = visualization_msgs::msg::Marker();
						route_lines_global.header.stamp = this->now();
						route_lines_global.header.frame_id = gng_main_frame_id;
						route_lines_global.ns = "global_route_lines";
						route_lines_global.id = 0;
						route_lines_global.type = visualization_msgs::msg::Marker::LINE_STRIP;
						route_lines_global.action =  visualization_msgs::msg::Marker::ADD;
						route_lines_global.scale.x = 0.05;
						route_lines_global.color.a = 1.0;
						route_lines_global.color.r = 0.0;
						route_lines_global.color.g = 0.0;
						route_lines_global.color.b = 1.0;
                        for (int i = pathcount - 1; i >= 0; i--) {
                            geometry_msgs::msg::Point p;
                            p.x = route[i][0];
                            p.y = route[i][1];
                            p.z = route[i][2];
                            route_lines.points.push_back(p);
							route_lines_global.points.push_back(p);
                        }
						pub_global_route->publish(route_lines_global);
                    }

					if(pathcount != -1){
						// for (int u = 1; u < pathcount; ++u) { // 全てのノードを確認
						// 	if (u < pathcount) {
						// 		geometry_msgs::msg::Point R1, R2;

						// 		// 始点
						// 		R1.x = net->node[nodenum[u - 1]][0];
						// 		R1.y = net->node[nodenum[u - 1]][1];
						// 		R1.z = net->node[nodenum[u - 1]][2];

						// 		// 終点
						// 		R2.x = net->node[nodenum[u]][0];
						// 		R2.y = net->node[nodenum[u]][1];
						// 		R2.z = net->node[nodenum[u]][2];

						// 		// ペアを追加
						// 		route_lines.points.push_back(R1);
						// 		route_lines.points.push_back(R2);
						// 	}
						// }

						
						for (int i = 0; i < cal_size; i++) { // Input_dijk[0][j]: start node
							for (int j = 0; j < 3; j++) {
								if (j == 2) {
									Input_dijk[i][j] = 0;
								}
								else {
									Input_dijk[i][j] = route[pathcount - 1 - i][j];
								}
							}
						}

						double t_theta;
						double xe, ye;

						xe = Input_dijk[1][0] - net->node[sg_node[0]][0];
						ye = Input_dijk[1][1] - net->node[sg_node[0]][1];

						t_theta = 180.0 * atan2(ye, xe) / M_PI - yaw;

						if (pathcount > 1) {
							auto next_point_msg = geometry_msgs::msg::PointStamped();
							next_point_msg.header.stamp = this->now();
							next_point_msg.header.frame_id = gng_main_frame_id;
							next_point_msg.point.x = Input_dijk[4][0];
							next_point_msg.point.y = Input_dijk[4][1];
							next_point_msg.point.z = Input_dijk[4][2];

							next_target_pub_->publish(next_point_msg);

							auto sphere_marker = visualization_msgs::msg::Marker();
							sphere_marker.header = next_point_msg.header;
							sphere_marker.ns = "next_target";
							sphere_marker.id = 99;
							sphere_marker.type = visualization_msgs::msg::Marker::SPHERE;
							sphere_marker.action = visualization_msgs::msg::Marker::ADD;

							sphere_marker.pose.position = next_point_msg.point;
							sphere_marker.pose.orientation.w = 1.0;

							sphere_marker.scale.x = 0.2;
							sphere_marker.scale.y = 0.2;
							sphere_marker.scale.z = 0.2;

							sphere_marker.color.r = 0.0;
							sphere_marker.color.g = 0.0;
							sphere_marker.color.b = 1.0;
							sphere_marker.color.a = 1.0;

							next_target_marker_pub_->publish(sphere_marker);

						}
						// ozaki_control ----------------------
						
						t_theta = transformation_angle(t_theta);

						// printf("t_theta: %lf\n", t_theta);
						
						motor_control_ozaki(t_theta, outp);

						if(pre_motor_output[0] == - outp[0] && pre_motor_output[1] == - outp[1]){
							outp[0] = pre_motor_output[0];
							outp[1] = pre_motor_output[1];
						}
						
						int risk_flag = 0;
						// for(int i=0; i<net->node_num; i++){ 
						// 	for(int l1=0;l1<net->edge_ct[s1];l1++)
						// 	if(net->edge_set[i][nodenum[pathcount - 1]] == 1 || net->edge_set[nodenum[pathcount - 1]][i] == 1   // nodenum[pathcount - 1]:start
						// 	|| net->edge_set[i][nodenum[pathcount - 2]] == 1 || net->edge_set[nodenum[pathcount - 2]][i] == 1){
						// 		if(net->pass_property[i] == 0){
						// 			risk_flag = 1;
						// 			break;
						// 		}
						// 	}
						// }
						for(int l1=0;l1<net->edge_ct[nodenum[pathcount - 1]];l1++){
							if(net->pass_property[net->edge_set[nodenum[pathcount - 1]][l1]] == 0){
								risk_flag = 1;
								break;
							}
						}
						if(risk_flag == 0){
							for(int l2=0;l2<net->edge_ct[nodenum[pathcount - 2]];l2++){
								if(net->pass_property[net->edge_set[nodenum[pathcount - 1]][l2]] == 0){
									risk_flag = 1;
									break;
								}
							}
						}

						// if(risk_flag == 1){
							motor_output[0] = outp[0];
							motor_output[1] = outp[1];
						// }
						// else{
						// 	if(outp[0] < 0){
						// 		motor_output[0] = outp[0] - 1;
						// 	}
						// 	else{
						// 		motor_output[0] = outp[0] + 1;
						// 	}
						// 	if(outp[1] < 0){
						// 		motor_output[1] = outp[1] - 1;
						// 	}
						// 	else{
						// 		motor_output[1] = outp[1] + 1;
						// 	}
						// }

					}
					else{
						path_detection = 0;
					}
			}
			else{
				startnode_detection = 0;
			}
		}
		else{

		}

		// printf("click goal: %d\n", goal_clicked);
		printf("startnode_detection: %d\n", startnode_detection);
		printf("path_detection: %d\n", path_detection);

		double robot_goal_dis = 0;
		double sg_node_dis = 0;

		if (goal_position[2] == 0 && goal_clicked == 1) {
			
			if(sg_node[0] != -1 && sg_node[1] != -1){
				for(int i = 0 ; i< 3; i++){
					robot_goal_dis += (goal_position[i] - robot_position[i])*(goal_position[i] - robot_position[i]);
					sg_node_dis += (net->node[sg_node[0]][i] - net->node[sg_node[1]][i])*(net->node[sg_node[0]][i] - net->node[sg_node[1]][i]);
				}
				if(sqrt(sg_node_dis) <  0.5 || sqrt(robot_goal_dis) < 0.5){
					if(path_detection == 1){
						motor_output[0] = 0;
						motor_output[1] = 0;
						printf("Goal Arrival!!!\n");
					}
					else if(path_detection == 2){
						if(sg_node[1] == previous_goal_node){
							motor_output[0] = 0;
							motor_output[1] = 0;
						}
						else{
						}
						previous_goal_node = sg_node[1];
						sub_goal_arrival_flag = 1;
					}
				}


				// if(fabs(motor_output[0]) == fabs(motor_output[1])){
				// 	rotate_flag = 1;
				// }

				// cmd_vel_msg.linear.x = motor_output[1];//right
				// cmd_vel_msg.linear.z = motor_output[0];//left

				// cmd_vel_msg.twist.linear.x = motor_output[1];//right
				// cmd_vel_msg.twist.angular.z = motor_output[0];//left

				const double MAX_LINEAR_VELOCITY = 0.3;  // [m/s]
				const double MAX_ANGULAR_VELOCITY = 0.3; // [rad/s]
				const double WHEEL_BASE = 0.35;           // [m]
				double left_wheel_vel = motor_output[0] * MAX_LINEAR_VELOCITY;
				double right_wheel_vel = motor_output[1] * MAX_LINEAR_VELOCITY;

				cmd_vel_msg.twist.linear.x = (right_wheel_vel + left_wheel_vel) / 2.0;
				double calculated_angular_z = (right_wheel_vel - left_wheel_vel) / WHEEL_BASE;

				cmd_vel_msg.twist.angular.z = std::clamp(calculated_angular_z, -MAX_ANGULAR_VELOCITY, MAX_ANGULAR_VELOCITY);

			}
		}

		// path_distance
		double pathdis = 0;
		for(int d = pathcount-1; d>0; d--){
			pathdis += sqrt((route[d][0] - route[d-1][0])*(route[d][0] - route[d-1][0]) + (route[d][1] - route[d-1][1])*(route[d][1] - route[d-1][1]) + (route[d][2] - route[d-1][2])*(route[d][2] - route[d-1][2]));
		}

		// printf("distance to Goal = %lf\n", sqrt(robot_goal_dis));
		// printf("distance to sg_node.Goal = %lf\n", sqrt(sg_node_dis));
		// printf("routedis: %lf\n", pathdis);
		printf("motor output [L: %lf,R: %lf]\n", motor_output[0], motor_output[1]);

		
	}

	
	// Callback全体の処理時間計測終了
    callback_end_time = std::chrono::steady_clock::now();
    double total_callback_proc_time = static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(callback_end_time - callback_start_time).count() / 1000.0);

    std::cout << "Total topic_callback Processing time = " << total_callback_proc_time << " [ms]" << std::endl;

	std::ofstream all_time_log_file(log_file_name_process_time_, std::ios::app); 
    if (all_time_log_file.is_open()) {
        all_time_log_file << total_callback_proc_time << std::endl; 
        all_time_log_file.close(); // 書き込み後すぐにファイルを閉じる
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to open log file for appending: %s", log_file_name_process_time_.c_str());
    }

	pub_route_edge->publish(route_lines);
	startnode->publish(start_marker);
	g_pub_gng_node->publish(*node2_msg);
	pub_gng_edge->publish(edge_lines);
	g_pub_gng_node2->publish(*node2_msg2);
	pub_gng_edge2->publish(edge_lines2);
	pub_gng_edge3->publish(edge_lines3);
	// g_pub_gng_node3->publish(*node2_msg3);
	goalnode->publish(goal_marker);
	// pub_demo_goalpoint1->publish(demogoal1_marker);
	// pub_demo_goalpoint2->publish(demogoal2_marker);
	//pub_cmd_vel->publish(cmd_vel_msg);

	// if((fabs(motor_output[0] - pre_motor_output[0])*100 > double(1/40)*100) || (fabs(motor_output[1] - pre_motor_output[1])*100 > double(1/40)*100)){
	// 	pub_cmd_vel->publish(cmd_vel_msg);
	// 	// printf("send cmd_vel!!\n");
	// }
	// else if(motor_output[0] == -turn_vel || motor_output[1] == turn_vel || motor_output[0] == turn_vel || motor_output[1] == -turn_vel || motor_output[0] == 0 || motor_output[1] == 0){
	// 	pub_cmd_vel->publish(cmd_vel_msg);
	// 	// printf("send cmd_vel!!\n");
	// }

	topic_callback_count++;

	printf("=========================================================================\n");

  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sync_subscription_;
  robot_parameter trobot_param;
  double camera_Angle;
  
  // use_tf
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pointcloud_subscriber>());
  rclcpp::shutdown();
  return 0;
}