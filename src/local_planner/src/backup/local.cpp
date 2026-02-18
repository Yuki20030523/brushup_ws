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
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel;
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel2;
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel3;
rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_subgoal_node;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr startnode;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr subgoal;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_untra_edge;
rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gng_time;

rclcpp::Node::SharedPtr node;
rclcpp::Node::SharedPtr edge_node;
//add
rclcpp::Node::SharedPtr cmd_vel_node;
rclcpp::Node::SharedPtr untra_node;

robot_parameter trobot_param;
double camera_Angle = -45.0;//238.0:uekara45
double RGBD_CAMERA_ANGLE;

//local
//add
int tra_label = -1;
int pass_label = -1;
robot_parameter crawler;
sensor_parameter sensor_p;
double Robo_CurrentHeight;
int c_property = 0;
int tra_property = 5;
int pass_property = 6;
double robo_pos[3] = { 0 };
double arrival_dis = 50.0 * 50.0;
double sensor_limit_min = 0.6;
int waypoint_mode = 0;//0:off
double avoid_thv;

void transpose_Matrix(double T1[3][3], double T2[3][3])
{
    int i,j;
    for(i=0;i<3;i++){
        for(j=0;j<3;j++){
            T2[i][j] = T1[j][i];
        }
    }
    
}

void product_matrix(double A[3][3], double B[3][3], double C[3][3])
{
    int i,j,k;
    for(i=0;i<3;i++)
        for(j=0;j<3;j++)
            C[i][j] = 0;
    
    for(i=0;i<3;i++){
        for(j=0;j<3;j++){
            for(k=0;k<3;k++){
                C[i][j] += A[i][k]*B[k][j];
            }
        }
    }
}

std::vector<double>detection_range_cal(struct gng*net){

	std::vector<double>range(4);
	double mindis_x = -1.0;
	double maxdis_x = 0;
	double maxdis_y_r = 0;
	double maxdis_y_l = 0;
	
	for(int i = 0; i < net->node_n; i++){
		if(net->node[i][0] > maxdis_x){
			maxdis_x = net->node[i][0];
		}
		if(net->node[i][0] < mindis_x || mindis_x < 0){
			mindis_x = net->node[i][0];
		}
		if(net->node[i][1] > maxdis_y_l){
			maxdis_y_l = net->node[i][1];
		}
		if(net->node[i][1] < maxdis_y_r){
			maxdis_y_r = net->node[i][1];
		}
	}

	range[0] = mindis_x;
	range[1] = maxdis_x;
	range[2] = maxdis_y_r;
	range[3] = maxdis_y_l;

	return range;
}

std::vector<int> Position_node_detection(struct gng* net, double robo_height, int property) {

	int label = 0;
	std::vector<int>current_robot_position(2);
	double mindis = 1.0 * 1.0;
	int search_node = -1;

	for (int i = 0; i < net->node_n; i++) {
		//if(fabs(net->node[i][2]) > 0.1) break;
		double dis = 0.0;
		
		for(int j = 0; j <3; j++){
			dis += net->node[i][j]*net->node[i][j];
		}
		
		if(mindis > dis){
			mindis = dis;
			search_node = i;
		}
	}

	if(search_node != -1){
		int property_info = 0;
		if(property == tra_property){
			property_info = net->traversability_property[search_node];
		}else if(property == pass_property){
			property_info = net->passable_property[search_node];
		}
		if(property_info == 1 && fabs(net->node[search_node][2]) < 0.03){
			current_robot_position[0] = search_node+1;
			current_robot_position[1] = net->cluster2[property][search_node]+1;
		}else{
			search_node = -1;
		}
	}

	return current_robot_position;
}

int nearest_obs(struct gng* net) {

	double mindis = -1.0;
	int search_label = -1;
	int node = -1;

	for (int i = 0; i < net->node_n; i++) {
		if(net->traversability_property[i] == 0 && net->node[i][1] <= (crawler.width / 2000) && -(crawler.width / 2000) <= net->node[i][1]){
			int label = net->cluster2[tra_property][i];
			if(net->cluster_num[tra_property][label] > 2){
				double dis = 0;
				for(int j = 0; j<3; j++){
					if(j == 2)continue;
					
					dis += (net->node[i][j]) * (net->node[i][j]);
				}
				if(mindis > dis || mindis < 0){
					mindis = dis;
					node = i;
					search_label = label;
				}
			}
		}
	}

	return search_label;
}

double nearest_obs_cogdis(struct gng*net){

	int label = nearest_obs(net);

	if(label != -1){
		double cog_xdis = net->cluster_cog[tra_property][label][0];
		return cog_xdis;
	}
	return 10;
}

int cal_best_fit(struct gng*net, double path[41][100][2], double input_dwa[30][2], int input_size, double subgoal_pos[3], int obs_num, double obs_position[100][3], int waypoint[30]){

	double fit_var_goal = 0;
	double min_fit_var = -1.0;
	int best_num;
	double a = 1;//weight
	int dispose = 0;
	
	for(int i = 0; i < 41; i++){
		double mindis = -1.0;
		int goal_cal_flag = 0;
		double mindis_goal = -1.0;
		int cast_flag = 0;
		double fit_var = 0;

		for(int l = 0; l<2; l++){
			fit_var += (path[i][99][l] - subgoal_pos[l]) * (path[i][99][l] - subgoal_pos[l]);
		}
		//printf("dwa[%d] pos: %lf var:%lf\n", i, path[i][99][0], fit_var);

		for(int j = 0; j<100; j++){
			if(waypoint[0] == 0){
				if(cast_flag == 1) break;
				for(int k = 0; k < net->cluster_ct[tra_property]; k++){
					if(net->traversability_property[net->cluster[tra_property][k][0]] == 0){
						for(int l = 0; l < net->cluster_num[tra_property][k]; l++){
							double dis = 0;
							for(int m = 0; m<2; m++){
								dis += (path[i][j][m] - net->node[net->cluster[tra_property][k][l]][m]) * (path[i][j][m] - net->node[net->cluster[tra_property][k][l]][m]);
							}
							//printf("dwa[%d] k[%d] dis[%lf]\n", i, j, dis);
							if(sqrt(dis) < 0.3){
								cast_flag = 1;
								//printf("cast [%d]\n", i);
								dispose++;
								break;
							}
						}
					}
					
				}
			}else{
				double dis = 0;
				for(int k = 0 ; k<2;k++){
					dis += (path[i][j][k] - net->node[waypoint[0]][k]) * (path[i][j][k] - net->node[waypoint[0]][k]);
				}
				if(dis < mindis || mindis < 0){
					mindis = dis;
				}
			}
		}
		if(waypoint[0] == 0){
			if((fit_var < min_fit_var && cast_flag == 0) || min_fit_var < 0){
				min_fit_var = fit_var;
				best_num = i;
			}
		}else{
			if(mindis < min_fit_var || min_fit_var < 0){
				min_fit_var = mindis;
				best_num = i;
			}
		}
	}
	//printf("disp[%d]\n", dispose);
	return best_num;
}

void dwa_calculate(struct gng* net, double twist_inst[2], double wheel_dia, double body_width, double velocity_x, double fit_path[100][2], double input_dwa[30][2], int input_size, double subgoal_pos[3], int obs_num, double obs_position[100][3], int st_flag, int waypoint[30]){
	
	double path[41][100][2] = {0};
	double time = 0.03;
	int i = 0;
	double max_yawrate = 25;
	double max_angular = 0;

	double devide =  max_yawrate*2*0.025;
	double angular = -max_yawrate;

	for(int i  = 0; i< 41; i++){
		double ang = angular;
		double real_ang = 0;
		for(int j = 1; j < 100; j++){
			real_ang = real_ang + (ang*time*M_PI/180*0.5);
			path[i][j][0] = path[i][j-1][0] + velocity_x*time*cos(real_ang);
			path[i][j][1] = path[i][j-1][1] + velocity_x*time*sin(real_ang);
		}
		angular += devide;
	}

	int num = cal_best_fit(net, path, input_dwa, input_size, subgoal_pos, obs_num, obs_position, waypoint);
	
	if(st_flag == 0){
		num = 20;
	}

	for(int i = 0; i< 100; i++){
		for(int j = 0; j < 2; j++){
			fit_path[i][j] = path[num][i][j];
		}
	}

	twist_inst[0] = velocity_x;
	twist_inst[1] = (num*devide - max_yawrate)*M_PI/180;
}

double Fit_linear(struct gng* net, double Input[30][3], int pathcount, double trace_route[30][3]) {
	double sum_x = 0;
	double sum_y = 0;
	double sum_x2 = 0;
	double sum_y2 = 0;
	double sum_xy = 0;

	double a = 0;
	double b = 0;

	double x_1 = 0;
	double z_1 = -200;
	double a_2 = 0;
	double b_2 = 0;

	for (int i = 0; i < pathcount; i++) {
		sum_x += Input[i][1];
		sum_y += -Input[i][0];
		sum_xy += -Input[i][0] * Input[i][1];	
		sum_x2 += Input[i][1] * Input[i][1];
		sum_y2 += Input[i][0] * Input[i][0];
	}

	a = (pathcount * sum_xy - sum_x * sum_y) / (pathcount * sum_x2 - sum_x*sum_x);
	b = (sum_x2 * sum_y - sum_xy * sum_x) / (pathcount * sum_x2 - sum_x * sum_x);

	for (int i = 0; i < 10; i++) {
		trace_route[i][0] = Input[i][0];
		trace_route[i][1] = a * Input[i][0] + b;
	}

	//dis
	double dis = fabs(z_1 - b) / sqrt(1 + a * a);
	double deg = atan2(a,1) * 180 / M_PI;
	//std::cout << "learn" << a << std::endl; 
	if (deg < 0) {
		deg = 180 + deg;
	}

	return deg;
}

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

void Output(struct gng* net, double outp[2], double deg) {
	double det = 1;
	fuzzyinf_PassableAreaTrace(det, deg, outp);
	double a = outp[0];
	outp[0] = outp[1];
	outp[1] = a;
}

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

std::vector<int> get_candidatenode_numberinfo(struct gng*net, int property, int robot_label, int state){
	
	std::vector<int>candidate_node;
	int contour_info;
	int property_info;

	if(state == 2){
		for(int i = 0; i< net->node_n; i++){
			
			if(property == pass_property){
				contour_info = net->contour_pass[i];
				property_info = net->passable_property[i];
			}else if(property == tra_property){
				contour_info = net->contour[i];
				property_info = net->traversability_property[i];
			}

			if(contour_info == 1 && property_info == 1 && net->contour_pos[i] == 1){
				candidate_node.push_back(i);
			}
			
		}
	}else{
		for(int i = 0; i< net->node_n; i++){
			if(net->cluster2[property][i] == robot_label){
				if(property == pass_property){
					contour_info = net->contour_pass[i];
					property_info = net->passable_property[i];
				}else if(property == tra_property){
					contour_info = net->contour[i];
					property_info = net->traversability_property[i];
				}

				if(contour_info == 1 && property_info == 1 && net->contour_pos[i] == 1){
					candidate_node.push_back(i);
				}
			}
		}
	}
	return candidate_node;
}

int Avoid(struct gng* net, int flag) {

	int node_num_left = 0;
	int node_num_right = 0;
	int node_num_left2 = 0;
	int node_num_right2 = 0;

	int use = 0;

	int flag_info = 0;

	for (int i = 0; i < net->node_n; i++) {
		if(flag == 0 || flag == 1 || flag == 2 || flag == 3){
			if(net->node[i][0] < avoid_thv){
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

	if (node_num_right >= node_num_left) {
		return -1;
	}
	else if(node_num_right < node_num_left) {
		return 1;
	}
	else if(node_num_right == node_num_left){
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
	else if(node_num_right < node_num_left) {
		return 1;//left
	}
}

//latest
// int Avoid(struct gng* net, int flag, double centerline, int property, int robo_label, int state) {

// 	int node_num_left = 0;
// 	int node_num_right = 0;
// 	int node_num_left2 = 0;
// 	int node_num_right2 = 0;
// 	int use = 0;
// 	int flag_info;
// 	double dis = 0;
// 	double mindis = -1;
// 	int tra_avoid_node;

// 	std::vector<int>candidate_node = get_candidatenode_numberinfo(net, property, robo_label, state);
// 	std::vector<int>candidate_label;

// 	if(!candidate_node.empty()){

// 		for(int i = 0; i<candidate_node.size(); i++){
// 			printf("-%d,", candidate_node[i]);
// 			if(net->node[candidate_node[i]][0] < -centerline){//get label of distant contour
// 				int target = net->cluster2[property][candidate_node[i]];
// 				bool found = std::find(candidate_label.begin(), candidate_label.end(), target) != candidate_label.end();
// 				if(found != true){
// 					candidate_label.push_back(target);
// 				}
// 			}
// 		}
// 		printf("\n");

// 		printf("label\n");
// 		for(int i = 0; i< candidate_label.size(); i++){
// 			printf("%d\n", candidate_label[i]);
// 		}

// 		int second_dir_node;

// 		for(int i = 0; i<candidate_node.size(); i++){
// 			if(net->node[candidate_node[i]][0] < -centerline){
// 				int target = net->cluster2[property][candidate_node[i]];
// 				bool found = std::find(candidate_label.begin(), candidate_label.end(), target) != candidate_label.end();
// 				if(found == true){// 
// 					if (net->node[candidate_node[i]][1] >= 0) {
// 						node_num_right++;
// 					}else{
// 						node_num_left++;
// 					}
// 				}
// 				double dis = 0;
// 				for(int j = 0; j<3; j++){
// 					if(j == 2)continue;
// 					dis += (net->node[candidate_node[i]][j])*(net->node[candidate_node[i]][j]);
// 				}
// 				if(mindis > dis || mindis < 0){
// 					mindis = dis;
// 					second_dir_node = candidate_node[i];
// 				}
// 			}
// 		}

// 		if(node_num_right*node_num_left != 0 || (node_num_right == 0 && node_num_left == 0)){
// 			if(net->node[second_dir_node][1] >= 0){
// 				node_num_right = 1000;
// 			}else{
// 				node_num_left = 1000;
// 			}
// 		}

// 		printf("right: %d left: %d\n", node_num_right, node_num_left);
// 	}else{

// 		for (int i = 0; i < net->node_n; i++) {
// 			if(flag == 0 || flag == 1 || flag == 2){
// 				flag_info = net->passable_property[i];
// 				if(net->node[i][0] > -0.6)
// 					flag_info = 0;
				
// 				if(flag_info == 1){
// 					if (net->node[i][1] >= 0) {
// 						node_num_right++;
// 					}else{
// 						node_num_left++;
// 					}
// 				}
// 			}
// 			else{
// 				if(net->traversability_property[i] == 0){
// 					dis = 0;
// 					for(int j = 0; j <3; j++){
// 						if(j == 2) continue;
// 						dis += (net->node[i][j]) * (net->node[i][j]);
// 					}
// 					if(mindis > dis || mindis < 0){
// 						mindis = dis;
// 						tra_avoid_node = i;
// 						use = 1;
// 					}
// 				}					
// 			}	
// 		}
// 	}

// 	if(use == 0){
// 		if (node_num_right <= node_num_left) {
// 			return -1;
// 		}
// 		else if(node_num_right > node_num_left) {
// 			return 1;
// 		}
// 		else if(node_num_right == node_num_left){
// 			return 0;
// 		}
// 	}else{
// 		double dir = net->cluster_cog[tra_property][net->cluster2[tra_property][tra_avoid_node]][1];
// 		if(dir >= 0){
// 			return 1;//left
// 		}
// 		else{
// 			return -1;
// 		}
// 	}
// }

double current_yaw_angle;
double prev_yaw_angle;
double trans[3];
double current_loc_data[3];
double current_acc_data[3];
double current_gyro_data[3];
double prev_loc_data[3];
double goal_position[3] = {0};
double global_goal_position[3] = {0};
double waypoint_position[3];
int rot_inst_flag;
int avoid_inst_flag;
bool global_env;
double camera_rad;
double camera_height;
int move_flag = 0;
int goal_flag = 0;
int sim_flag = 0;
int mode = 0;

int pre_state;
int state;//0:init 1: move 2:avoid 3: goal 4:

double global_points[20][3]={0};
int global_points_size=20;

class LocalPlanner : public rclcpp::Node
{
public:
  LocalPlanner()
  : Node("local_planner")
  {

	double tmp[3][3];
	trobot_param.rot[0][0] = 1.0,trobot_param.rot[0][1] = 0.0,trobot_param.rot[0][2] = 0.0;
	trobot_param.rot[1][0] = 0.0,trobot_param.rot[1][1] = 1.0,trobot_param.rot[1][2] = 0.0;
	trobot_param.rot[2][0] = 0.0,trobot_param.rot[2][1] = 0.0,trobot_param.rot[2][2] = 1.0;
	
	declare_parameter("angle_z", RGBD_CAMERA_ANGLE);
    get_parameter("angle_z", trobot_param.angle_z);
	trobot_param.angle_z = M_PI*trobot_param.angle_z/180.0;
	double tmpz[3][3];
	tmpz[0][0] = cos(trobot_param.angle_z), tmpz[0][1] = -sin(trobot_param.angle_z), tmpz[0][2] = 0.0;
	tmpz[1][0] = sin(trobot_param.angle_z), tmpz[1][1] = cos(trobot_param.angle_z), tmpz[1][2] = 0.0;
	tmpz[2][0] = 0.0, tmpz[2][1] = 0.0, tmpz[2][2] = 1.0;

	printf("%f, %f, %f\n",trobot_param.angle_x,trobot_param.angle_y,trobot_param.angle_z);

	declare_parameter("angle_y", RGBD_CAMERA_ANGLE);
    get_parameter("angle_y", trobot_param.angle_y);
	trobot_param.angle_y = M_PI*trobot_param.angle_y/180.0;
	
	double tmpy[3][3];
	tmpy[0][0] = cos(trobot_param.angle_y), tmpy[0][1] = 0.0, tmpy[0][2] = sin(trobot_param.angle_y);
	tmpy[1][0] = 0.0, tmpy[1][1] = 1.0, tmpy[1][2] = 0.0;
	tmpy[2][0] = -sin(trobot_param.angle_y), tmpy[2][1] = 0.0, tmpy[2][2] = cos(trobot_param.angle_y);

	product_matrix(tmpz, tmpy, tmp);

	declare_parameter("angle_x", RGBD_CAMERA_ANGLE);
    get_parameter("angle_x", trobot_param.angle_x);
	trobot_param.angle_x = M_PI*trobot_param.angle_x/180.0;
	double tmpx[3][3];
	tmpx[0][0] = 1.0, tmpx[0][1] = 0.0, tmpx[0][2] = 0.0;
	tmpx[1][0] = 0.0, tmpx[1][1] = cos(trobot_param.angle_x), tmpx[1][2] = -sin(trobot_param.angle_x);
	tmpx[2][0] = 0.0, tmpx[2][1] = sin(trobot_param.angle_x), tmpx[2][2] = cos(trobot_param.angle_x);

	product_matrix(tmp, tmpx, trobot_param.rot);
	transpose_Matrix(trobot_param.rot, trobot_param.rot_t);

	declare_parameter("camera_height", 0.0);
    get_parameter("camera_height", trobot_param.camera_height);
	printf("%f\n",trobot_param.camera_height);

	declare_parameter("sim", 0);
	sim_flag  = get_parameter("sim").as_int();

	declare_parameter("mode", 0);
	mode  = get_parameter("mode").as_int();

	declare_parameter("avoid_min_x", 0.0);
	get_parameter("avoid_min_x", avoid_thv);

	declare_parameter("robot_size", 0.0);
	get_parameter("robot_size", trobot_param.width);

	declare_parameter("max_velocity", 0.0);
	get_parameter("max_velocity", trobot_param.max_velocity);

	// subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    //     "/camera/custom_camera/custom_points", 10, std::bind(&MinimalSubscriber::topic_callback, this, _1));
	subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/livox/lidar", 10, std::bind(&LocalPlanner::topic_callback, this, _1));
	current_robot_pos_subscription_ = this->create_subscription<geometry_msgs::msg::Vector3>(
      "roboPos", 10, std::bind(&LocalPlanner::pos_topic_callback, this, _1));

	global_route_subscription_ = this->create_subscription<visualization_msgs::msg::Marker>(
      "/Global_Route", 10, std::bind(&LocalPlanner::global_route_topic_callback, this, _1));

	goal_subscription_ = this->create_subscription<visualization_msgs::msg::Marker>(
      "Goal_from_Local_View", 10, std::bind(&LocalPlanner::goal_topic_callback, this, _1));

	rot_inst_subscription_ = this->create_subscription<std_msgs::msg::Int16>(
      "rotate_inst", 10, std::bind(&LocalPlanner::rot_inst_topic_callback, this, _1));

	judge_env_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "environment", 10, std::bind(&LocalPlanner::judge_env_topic_callback, this, _1));  
	
	avoid_inst_subscription_ = this->create_subscription<std_msgs::msg::Int16>(
      "avoid_inst", 10, std::bind(&LocalPlanner::avoid_inst_topic_callback, this, _1));

	imu_subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "imu_plugin/out", rclcpp::SensorDataQoS(), std::bind(&LocalPlanner::imu_topic_callback, this, _1));

	way_point_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    	"/move_base_simple/goal", 10, std::bind(&LocalPlanner::way_point_topic_callback, this, _1));

    node = rclcpp::Node::make_shared("Node_Pos_to_pointcloud2");
    edge_node = rclcpp::Node::make_shared("Edge_marker");
	untra_node = rclcpp::Node::make_shared("untra_to_map");
    g_pub_gng_node = node->create_publisher<sensor_msgs::msg::PointCloud2>("gng_node", rclcpp::QoS(10));
	pub_gng_edge = edge_node->create_publisher<visualization_msgs::msg::Marker>("gng_edge", 10);
	pub_global_route_edge = this->create_publisher<visualization_msgs::msg::Marker>("Global_Route_from_Local_View", 10);
	pub_route_edge = this->create_publisher<visualization_msgs::msg::Marker>("route_edge", 10);
	pub_obs_edge = this->create_publisher<visualization_msgs::msg::Marker>("obs_edge", 10);
	pub_dwa_edge = this->create_publisher<visualization_msgs::msg::Marker>("dwa_edge", 10);
	pub_cmd_vel = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
	pub_cmd_vel2 = this->create_publisher<geometry_msgs::msg::Twist>("/first_robot/front_wheel/cmd_vel", 10);
	pub_cmd_vel3 = this->create_publisher<geometry_msgs::msg::Twist>("/first_robot/rear_wheel/cmd_vel", 10);
	pub_subgoal_node = this->create_publisher<geometry_msgs::msg::Vector3>("subgoal_node", rclcpp::QoS(10));
	startnode = this->create_publisher<visualization_msgs::msg::Marker>("start_node", 10);
	subgoal = this->create_publisher<visualization_msgs::msg::Marker>("subgoal", 10);
	pub_untra_edge = untra_node->create_publisher<visualization_msgs::msg::Marker>("untra_edge", 10);
	gng_time = this->create_publisher<std_msgs::msg::Float64>("gng_time", 10);
	init_genrand((unsigned long)time(NULL));

	auto cmd_vel_msg = geometry_msgs::msg::Twist();
	cmd_vel_msg.linear.x = 0.0;
	cmd_vel_msg.angular.z = 0.0; 
	pub_cmd_vel->publish(cmd_vel_msg);
  }

  std::string pointCloudTopic;
  std::string gngViewFrame;

private:

  void pos_topic_callback(const geometry_msgs::msg::Vector3::SharedPtr msg) const
  {
	current_loc_data[0] = msg->x;
	current_loc_data[1] = msg->y;
	current_loc_data[2] = msg->z;//angle
  }
  void global_route_topic_callback(const visualization_msgs::msg::Marker::SharedPtr msg) const
  {
	//printf("---------%lf\n", current_loc_data[2]);
	float ms = sin(current_loc_data[2] * M_PI / 180.0);
	float mc = cos(current_loc_data[2] * M_PI / 180.0);

	auto global_route_lines = visualization_msgs::msg::Marker();
	global_route_lines.header.stamp = edge_node->now();
    global_route_lines.header.frame_id = "map";//gngViewFrame
    global_route_lines.ns = "global_route_lines";
    global_route_lines.id = 0;
    global_route_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    global_route_lines.action =  visualization_msgs::msg::Marker::ADD;
	
	global_route_lines.scale.x = 0.005;
    global_route_lines.color.a = 1.0;
    global_route_lines.color.r = 0.0;
    global_route_lines.color.g = 0.0;
    global_route_lines.color.b = 0.6;

	int p_ct=0;
	for(int i= 0; i<20; i++){
		for(int j = 0; j<3;j++){
			global_points[i][j] = 0;
		}
	}
	for(int i = msg->points.size()-1; i>0; i-=2){
		// if(msg->points.size() - i < 6) break;
		geometry_msgs::msg::Point u;
		float x = msg->points[i-1].x;
		float y = msg->points[i-1].y;
		float z = msg->points[i-1].z;
		u.x = x * mc + y * ms;
		u.y = -x * ms + y * mc;
		u.z = z;
		global_route_lines.points.push_back(u);
		x = msg->points[i].x;
		y = msg->points[i].y;
		z = msg->points[i].z;
		u.x = x * mc + y * ms;
		u.y = -x * ms + y * mc;
		u.z = z;
		global_route_lines.points.push_back(u);	
		
		global_points[p_ct][0] = -x;
		global_points[p_ct][1] = -y;
		global_points[p_ct][2] = z;
		p_ct++;
	}
	pub_global_route_edge->publish(global_route_lines);
  }
  void goal_topic_callback(const visualization_msgs::msg::Marker::SharedPtr msg) const
  {
	if(waypoint_mode == 0){
		global_goal_position[0] = -msg->pose.position.x;
		global_goal_position[1] = -msg->pose.position.y;
		global_goal_position[2] = 0.0;
		printf("Subscribe goal position %f, %f\n",global_goal_position[0],global_goal_position[1]);
		// if(msg->pose.position.z == 1)
			move_flag = 1;
	}
  }
  void way_point_topic_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) const
  {
	waypoint_mode = 1;
    waypoint_position[0] = -msg->pose.position.x;//(msg->point.x*cos(90*M_PI/180) - msg->point.y*sin(90*M_PI/180))*maprate_2;
    waypoint_position[1] = -msg->pose.position.y;//(msg->point.x*sin(90*M_PI/180) + msg->point.y*cos(90*M_PI/180))*maprate_2;
    waypoint_position[2] = 0.0; 
	
	if(fabs(msg->pose.position.x) < 0.5 && fabs(msg->pose.position.y) < 0.5){
		waypoint_mode = 0;
	}
	move_flag = 1;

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
  void imu_topic_callback(const sensor_msgs::msg::Imu::SharedPtr msg) const
  {
	current_acc_data[0] = msg->angular_velocity.x;
	current_acc_data[1] = msg->angular_velocity.y;
	current_acc_data[2] = msg->angular_velocity.z;

	current_gyro_data[0] = msg->linear_acceleration.x;
	current_gyro_data[1] = msg->linear_acceleration.y;
	current_gyro_data[2] = msg->linear_acceleration.z;
  }
  void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) const
  {
    static int init_flag = 1;
	static struct gng* net = NULL;
    static double **pointcloud_data;
    int data_size = 0;
    	
    if(init_flag == 1){
		double robot_size = trobot_param.width * trobot_param.width * 0.25; 
        net = init_gng(robot_size); //GNGの初期化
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
	//sensor_msgs::PointCloud2Iterator<int8_t> iter_r(*msg, "intensity");
	//sensor_msgs::PointCloud2Iterator<int8_t> iter_g(*msg, "g");
	//sensor_msgs::PointCloud2Iterator<int8_t> iter_b(*msg, "b");
	//sensor_msgs::PointCloud2Iterator<float> iter_i(*msg, "intensity"); 

    double pitch = atan2(-current_acc_data[0],(sqrt(current_acc_data[1]*current_acc_data[1]+current_acc_data[2]*current_acc_data[2])));

	pitch = 0.0;

	double p_c = cos(-pitch);
	double p_s = sin(-pitch);

    for(unsigned int i = 0; iter_x != iter_x.end(); ++i,++iter_x, ++iter_y, ++iter_z/*, iter_i*/)
    {
      if(*iter_x != 0 || *iter_y != 0 || *iter_z != 0){
			//if(*iter_z > 1.0) continue;
			//point.xyz[0] = -point_cloud_image_data[3 * i + 0];
			//point.xyz[1] = -(point_cloud_image_data[3 * i + 1]* c_r + point_cloud_image_data[3 * i + 2]*s_r + crawler.camera_height;
			//point.xyz[2] = -point_cloud_image_data[3 * i + 1] * s_r + point_cloud_image_data[3 * i + 2]*c_r;
			float x, y, z;
			x = *iter_x;
			y = *iter_y;
			z = *iter_z;
			
			/****************Original*****************
			float limit_y = -x;
			//if(limit_y > 1.5 || limit_y < -1.5) continue;
			float limit_z = -(-y*s_r+z*c_r-camera_height);
			if(limit_z > 0.5) continue;
			float limit_x = -(y*c_r+z*s_r-0.10);
			if(limit_x > 3.0 || limit_x < 0.20) continue;
			
      		pointcloud_data[data_size][0] = limit_x*p_c + limit_z*p_s;
			pointcloud_data[data_size][1] = limit_y;
			pointcloud_data[data_size][2] = -limit_x*p_s + limit_z*p_c;
			******************************************/

			pointcloud_data[data_size][0] = x*trobot_param.rot[0][0]+y*trobot_param.rot[0][1]+z*trobot_param.rot[0][2];
            pointcloud_data[data_size][1] = x*trobot_param.rot[1][0]+y*trobot_param.rot[1][1]+z*trobot_param.rot[1][2];
            pointcloud_data[data_size][2] = x*trobot_param.rot[2][0]+y*trobot_param.rot[2][1]+z*trobot_param.rot[2][2]+trobot_param.camera_height;
			// if(pointcloud_data[data_size][0] < 0.2) continue;
			if(pointcloud_data[data_size][0] > 2.0) continue;
			if(pointcloud_data[data_size][2] > 1.0) continue;
			if(fabs(pointcloud_data[data_size][1]) > 1.5) continue;

			//def
			//pointcloud_data[data_size][0] = y*c_r+z*s_r;
			//pointcloud_data[data_size][1] = x;
			//pointcloud_data[data_size][2] = -y*s_r+z*c_r+trobot_param.camera_height;
     		//pointcloud_data[data_size][3] = (double)*iter_i/255.0;//*invSqrt(x*x+y*y+z*z);
			//if(pointcloud_data[data_size][0] > 4.0 || pointcloud_data[data_size][2] > 1.0) continue;
	
            // pointcloud_data[data_size][4] = (double)*iter_i/255.0;
            // pointcloud_data[data_size][5] = (double)*iter_i/255.0;
      		data_size++;
      	}
    }
	// fclose(fp);

	//GNG知覚システム
  	std::chrono::system_clock::time_point gng_proc_start, gng_proc_end;
	gng_proc_start = std::chrono::system_clock::now();
	if(data_size != 0){
        for (int i = 0; i < 20; i++){
            gng_main(net, pointcloud_data, data_size, pitch);
        }
		gng_proc_end = std::chrono::system_clock::now();
		gng_clustering(net, tra_property);//���s�\���N���X�^�����O
		gng_clustering(net, pass_property);
		gng_clustering(net, 1);
		gng_clustering(net, 2);
    }
	//gng_proc_end = std::chrono::system_clock::now();
	double gng_proc_time = static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(gng_proc_end - gng_proc_start).count() / 1000.0);
	
	//std::cout << "Processing time = " << gng_proc_time << " [ms]" << std::endl;
  	//std::cout << "Data size =" << data_size << ", Node number = " << net->node_n << std::endl;
    std::shared_ptr<sensor_msgs::msg::PointCloud2> node2_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();

	auto gng_time_topic = std_msgs::msg::Float64();

	gng_time_topic.data = gng_proc_time;
	printf("%lf\n", gng_proc_time);

	node2_msg->header.frame_id="base_footprint";//gngViewFrame
    node2_msg->height=1;
	node2_msg->is_dense=false;
	node2_msg->is_bigendian=false;
	node2_msg->width=net->node_n;
	node2_msg->fields.clear();
	node2_msg->fields.reserve(1);
	node2_msg->data.resize(net->node_n);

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
    edge_lines.header.frame_id = "base_footprint";//gngViewFrame
    edge_lines.ns = "edge_lines";
    edge_lines.id = 0;
    edge_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge_lines.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	edge_lines.scale.x = 0.005;
    edge_lines.color.a = 1.0;
    edge_lines.color.r = 0.6;
    edge_lines.color.g = 0.6;
    edge_lines.color.b = 0.6;

	auto route_lines = visualization_msgs::msg::Marker();
	route_lines.header.stamp = this->now();
    route_lines.header.frame_id = "base_footprint";//gngViewFrame
    route_lines.ns = "edge_lines";
    route_lines.id = 0;
    route_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    route_lines.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	route_lines.scale.x = 0.1;
	// edge_lines.scale.x = 0.0025;
    route_lines.color.a = 1.0;
    route_lines.color.r = 1.0;
    route_lines.color.g = 1.0;
    route_lines.color.b = 0.0;

	auto dwa_lines = visualization_msgs::msg::Marker();
	dwa_lines.header.stamp = this->now();
    dwa_lines.header.frame_id = "base_footprint";//gngViewFrame
    dwa_lines.ns = "dwa_lines";
    dwa_lines.id = 0;
    dwa_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    dwa_lines.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	dwa_lines.scale.x = 0.1;
	// edge_lines.scale.x = 0.0025;
    dwa_lines.color.a = 1.0;
    dwa_lines.color.r = 0.0;
    dwa_lines.color.g = 0.0;
    dwa_lines.color.b = 1.0;

	auto obs_lines = visualization_msgs::msg::Marker();
	obs_lines.header.stamp = this->now();
    obs_lines.header.frame_id = "base_footprint";//gngViewFrame
    obs_lines.ns = "obs_lines";
    obs_lines.id = 0;
    obs_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    obs_lines.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	obs_lines.scale.x = 0.1;
	// edge_lines.scale.x = 0.0025;
    obs_lines.color.a = 1.0;
    obs_lines.color.r = 1.0;
    obs_lines.color.g = 0.7;
    obs_lines.color.b = 0.0;

	//startnode
	visualization_msgs::msg::Marker marker_s;
    marker_s.header.frame_id = "base_footprint";
    marker_s.header.stamp = this->now();
    marker_s.ns = "sphere";
    marker_s.id = 0;
    marker_s.type = visualization_msgs::msg::Marker::SPHERE;
    marker_s.action = visualization_msgs::msg::Marker::ADD;
    marker_s.scale.x = 0.1;
	marker_s.scale.y = 0.1;
	marker_s.scale.z = 0.1;
    marker_s.color.a = 1.0;
    //marker_s.lifetime = rclcpp::Duration(0.0);

	//subgoal
	visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "base_footprint";
    marker.header.stamp = this->now();
    marker.ns = "sphere";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = marker.scale.y = marker.scale.z = 0.1;
    marker.color.a = 1.0;

	//untra
	auto untra_edge_lines = visualization_msgs::msg::Marker();
	untra_edge_lines.header.stamp = untra_node->now();
    untra_edge_lines.header.frame_id = "base_footprint";//gngViewFrame
    untra_edge_lines.ns = "edge_lines";
    untra_edge_lines.id = 0;
    untra_edge_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    untra_edge_lines.action =  visualization_msgs::msg::Marker::ADD;
	//edge_lines.pose.orientation.w = 1.0;
	untra_edge_lines.scale.x = 0.005;
	// edge_lines.scale.x = 0.0025;
    untra_edge_lines.color.a = 1.0;
    untra_edge_lines.color.r = 1.0;
    untra_edge_lines.color.g = 0.0;
    untra_edge_lines.color.b = 0.0;

	//local
	static int sg_node[2];//start,goal
	static double route[GNGN][3] = { 0 };
	static double Bezier_route[10][2] = { 0 };
	static int nodenum[GNGN] = { 0 };
	static double trace_route[100][3] = { 0 };
	int pathcount = -1;
	const double ac = 0.00;

	double outp[2] = { 0 };//motor 0:R,1:L
	double turn_vel = crawler.velocity;
	static int count_for_end = 0;
	std::vector<double>motor_output(2);//motor 0:R 1:L
	static std::vector<double>pre_motor_output(2);//motor 0:R 1:L
	double Input_dijk[10][3] = { 0 };
	int cal_size = 10;
	double input_dwa[30][2] = { 0 };
	int input_size = 0;
	std::vector<double> targetPos(3);
	double deg = 0;
	int flag = 0;
	int st_flag = 0;
	static double twist_inst[2] = {0};//linear angular
	auto subgoal_node_msg = geometry_msgs::msg::Vector3();
	auto cmd_vel_msg = geometry_msgs::msg::Twist();

	int global_waypoint[20];

	if (net->node_n > 2) {
		
		std::vector<int> roboPos_tra;
		roboPos_tra = Position_node_detection(net, Robo_CurrentHeight, tra_property);//���{�b�g���݈ʒu tra
		
		if (!roboPos_tra.empty()) {
			std::vector<int> roboPos_pass(2);

			tra_label = roboPos_tra[1] - 1;
			roboPos_pass = Position_node_detection(net, Robo_CurrentHeight, pass_property);// ���݈ʒu pass

			if (tra_label != -1 && !roboPos_pass.empty()) {
				pass_label = roboPos_pass[1] - 1;

				if(pass_label != -1){

					st_flag = Judge_advance(net, pass_label);
	
					// if(mode == 0){
					// 	std::vector<double>pre_targetPos = targetPos;
					// 	targetPos = Target_node(net, pass_property, pass_label);	//20231012
					// 	for (int i = 0; i < 3; i++) {
					// 		goal_position[i] = ac * pre_targetPos[i] + (1 - ac) * targetPos[i];
					// 	}
					// }

					if(waypoint_mode == 0){
						for(int i = 0; i<3; i++)
							goal_position[i] = global_goal_position[i];
						printf("Mode: Auto\n");
					}else if(waypoint_mode == 1){
						for(int i = 0; i<3; i++)
							goal_position[i] = waypoint_position[i];
						printf("Mode: Manual\n");
					}
					int env = select_node(sg_node, goal_position, robo_pos, net, pass_label);
					
					sg_node[0] = roboPos_pass[0] - 1;

					if(waypoint_mode == 0){
						//global_waypoint 
						double mindis;
						for(int l = 0; l<20; l++){
							mindis = -1.0;
							//printf("%lf\n",global_points[l][0]);
							if(global_points[l][0] == global_points[l][1]){
								global_points_size = l-1;
								break;
							}
							for(int i = 0; i<net->node_n; i++){
								if(net->cluster2[pass_property][i] == pass_label && net->passable_property[i] == 1 && (net->contour_pos[i] == 1 || net->contour_pass[i] == 0)){
									double dis = 0;
									for (int j = 0; j < 3; j++) { 
										if (j == 2) continue;
										dis += (net->node[i][j] - global_points[l][j]) * (net->node[i][j] - global_points[l][j]);
									}
									if(dis < mindis || mindis < 0.0){
										mindis = dis;
										global_waypoint[l] = i;
									}
								}
							}
						}
						//sg_node[1] = global_waypoint[global_points_size];
					}

					printf("Start_node: num[%d], label: num[%d], local_pos[%lf,%lf,%lf]\n", sg_node[0], net->cluster2[pass_property][sg_node[0]], net->node[sg_node[0]][0],net->node[sg_node[0]][1],net->node[sg_node[0]][2]);
					printf("Target_node: num[%d], label: num[%d], local_pos[%lf,%lf,%lf]\n", sg_node[1], net->cluster2[pass_property][sg_node[1]], net->node[sg_node[1]][0],net->node[sg_node[1]][1],net->node[sg_node[1]][2]);

					if (sg_node[0] != -1 && sg_node[1] != -1) {
						marker_s.pose.position.x = -net->node[sg_node[0]][0];//(current_loc_data[1] + net->node[sg_node[0]][0])*c3 - (current_loc_data[0] + net->node[sg_node[0]][1])*s3;//net->node[sg_node[1]][0];
						marker_s.pose.position.y = -net->node[sg_node[0]][1];//(current_loc_data[1] + net->node[sg_node[0]][0])*s3 + (current_loc_data[0] + net->node[sg_node[0]][1])*c3;//net->node[sg_node[1]][1];
						marker_s.pose.position.z = net->node[sg_node[0]][2];//0.0;//net->node[sg_node[1]][2] - trobot_param.camera_height;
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
						marker.pose.position.x = -net->node[sg_node[1]][0];//(current_loc_data[1] + net->node[sg_node[1]][0])*c3 - (current_loc_data[0] + net->node[sg_node[1]][1])*s3;//net->node[sg_node[1]][0];
						marker.pose.position.y = -net->node[sg_node[1]][1];//(current_loc_data[1] + net->node[sg_node[1]][0])*s3 + (current_loc_data[0] + net->node[sg_node[1]][1])*c3;//net->node[sg_node[1]][1];
						marker.pose.position.z = net->node[sg_node[1]][2];//0.0;//net->node[sg_node[1]][2] - trobot_param.camera_height;
						// marker.pose.position.x = (net->node[sg_node[1]][0]-0.575)*trobot_param.rot_t[0][0]+net->node[sg_node[1]][1]*trobot_param.rot_t[0][1]+(net->node[sg_node[1]][2]-trobot_param.camera_height)*trobot_param.rot_t[0][2];
						// marker.pose.position.y = (net->node[sg_node[1]][0]-0.575)*trobot_param.rot_t[1][0]+net->node[sg_node[1]][1]*trobot_param.rot_t[1][1]+(net->node[sg_node[1]][2]-trobot_param.camera_height)*trobot_param.rot_t[1][2];
						// marker.pose.position.z = (net->node[sg_node[1]][0]-0.575)*trobot_param.rot_t[2][0]+net->node[sg_node[1]][1]*trobot_param.rot_t[2][1]+(net->node[sg_node[1]][2]-trobot_param.camera_height)*trobot_param.rot_t[2][2];
						double det = 0;
						for (int i = 0; i < 3; i++) {
							if (i == 2)continue;
							det += (net->node[sg_node[0]][i] - net->node[sg_node[1]][i]) * (net->node[sg_node[0]][i] - net->node[sg_node[1]][i]);
						}
						// pathcount = calc_dijkstra(sg_node[0], sg_node[1], 0, net, route, nodenum);
						pathcount = calc_dijkstra(sg_node[0], sg_node[1], 10, net, route, nodenum, pass_property);
					}

					if (pathcount != -1) {
						if(sim_flag == 0){
							for(int u = 1; u< pathcount; u++){

								for(int i = 0; i< net->node_n; i++){
									if( i != nodenum[u-1] && net->edge[nodenum[u-1]][i] == 1 && net->passable_property[i] == 0){
										
									}
								}

								geometry_msgs::msg::Point R;
								//route[u][0] = (current_loc_data[1] + route[u][0])*cos(current_loc_data[2]*M_PI/180) - (current_loc_data[0] + route[u][1])*sin(current_loc_data[2]*M_PI/180); 
								//route[u][0] = (current_loc_data[1] + route[u][0])*sin(current_loc_data[2]*M_PI/180) + (current_loc_data[0] + route[u][1])*cos(current_loc_data[2]*M_PI/180); 
								
								R.x = -net->node[nodenum[u-1]][0];//(net->node[nodenum[u]][0] + current_loc_data[1])*c3 - (net->node[nodenum[u]][1] + current_loc_data[0])*s3;
								R.y = -net->node[nodenum[u-1]][1];//(net->node[nodenum[u]][0] + current_loc_data[1])*s3 + (net->node[nodenum[u]][1] + current_loc_data[0])*c3;
								R.z = net->node[nodenum[u-1]][2] + 0.03;
								// R.x = (net->node[nodenum[u-1]][0]-0.575)*trobot_param.rot_t[0][0]+net->node[nodenum[u-1]][1]*trobot_param.rot_t[0][1]+(net->node[nodenum[u-1]][2]-trobot_param.camera_height)*trobot_param.rot_t[0][2];
								// R.y = (net->node[nodenum[u-1]][0]-0.575)*trobot_param.rot_t[1][0]+net->node[nodenum[u-1]][1]*trobot_param.rot_t[1][1]+(net->node[nodenum[u-1]][2]-trobot_param.camera_height)*trobot_param.rot_t[1][2];
								// R.z = (net->node[nodenum[u-1]][0]-0.575)*trobot_param.rot_t[2][0]+net->node[nodenum[u-1]][1]*trobot_param.rot_t[2][1]+(net->node[nodenum[u-1]][2]-trobot_param.camera_height)*trobot_param.rot_t[2][2];
								route_lines.points.push_back(R);
								R.x = -net->node[nodenum[u]][0];//(net->node[nodenum[u]][0] + current_loc_data[1])*c3 - (net->node[nodenum[u]][1] + current_loc_data[0])*s3;
								R.y = -net->node[nodenum[u]][1];//(net->node[nodenum[u]][0] + current_loc_data[1])*s3 + (net->node[nodenum[u]][1] + current_loc_data[0])*c3;
								R.z = net->node[nodenum[u]][2] + 0.03;
								// R.x = (net->node[nodenum[u]][0]-0.575)*trobot_param.rot_t[0][0]+net->node[nodenum[u]][1]*trobot_param.rot_t[0][1]+(net->node[nodenum[u]][2]-trobot_param.camera_height)*trobot_param.rot_t[0][2];
								// R.y = (net->node[nodenum[u]][0]-0.575)*trobot_param.rot_t[1][0]+net->node[nodenum[u]][1]*trobot_param.rot_t[1][1]+(net->node[nodenum[u]][2]-trobot_param.camera_height)*trobot_param.rot_t[1][2];
								// R.z = (net->node[nodenum[u]][0]-0.575)*trobot_param.rot_t[2][0]+net->node[nodenum[u]][1]*trobot_param.rot_t[2][1]+(net->node[nodenum[u]][2]-trobot_param.camera_height)*trobot_param.rot_t[2][2];
								route_lines.points.push_back(R);

								
							}	
							for (int i = 0; i < cal_size; i++) {
								for (int j = 0; j < 3; j++) {
									if (j == 2) {
										Input_dijk[i][j] = 0;
									}
									else {
										Input_dijk[i][j] = route[pathcount - 1 - i][j];
									}
								}
							}
							deg = Fit_linear(net, Input_dijk, cal_size, trace_route);
							Output(net, outp, deg);
							motor_output[0] = outp[1];
							motor_output[1] = outp[0];//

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
					turn = Avoid(net,flag);//local
					//turn = Avoid_global(net, global_waypoint);//global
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
			printf("Distance to goal: %lf\n", sqrt(goal_dis));
			if(goal_dis < 0.4){
				goal_flag = 1;
				move_flag = 0;
			}

			//LR
			
			// cmd_vel_msg.linear.x = motor_output[0];
			// cmd_vel_msg.linear.z = motor_output[1];
			// printf("Control value: R:%f, L:%f\n",cmd_vel_msg.linear.x,cmd_vel_msg.linear.z);
			// printf("Diff Control value: R:%f, L:%f\n", fabs(motor_output[0]-pre_motor_output[0]),fabs(motor_output[1]-pre_motor_output[1]));

			//twist
			//printf("vel:%lf\n", trobot_param.max_velocity);
			motor_output[0] *= 0.5;//trobot_param.max_velocity;//def 0.4
			motor_output[1] *= 0.5;//trobot_param.max_velocity;

			double dec = 0.8;
			if(motor_output[0] == 0 && motor_output[1] == 0){
				motor_output[0] = pre_motor_output[0] * dec;
				motor_output[1] = pre_motor_output[1] * dec;
			}

			pre_motor_output[0] = motor_output[0];
			pre_motor_output[1] = motor_output[1];

			cmd_vel_msg.linear.x = motor_output[0]+motor_output[1];
			cmd_vel_msg.linear.x *= 0.5;
			cmd_vel_msg.angular.z = (motor_output[0]-motor_output[1])/(2.0*0.2261);
			cmd_vel_msg.angular.z *= 0.4;//def0.3 
			if(move_flag == 0){
				cmd_vel_msg.linear.x = 0.0;
				cmd_vel_msg.angular.z = 0.0;
			}
			printf("Control value: %f, %f\n",cmd_vel_msg.linear.x,cmd_vel_msg.angular.z);
			
			pub_cmd_vel->publish(cmd_vel_msg);

				// if(move_flag != 0){
				// 	if(fabs(motor_output[0] - pre_motor_output[0]) > 0.01 || fabs(motor_output[1] - pre_motor_output[1]) > 0.01){
				// 		pub_cmd_vel->publish(cmd_vel_msg);
				// 		printf("Send cmd_vel!!\n");
				// 	}
				// 	else if(fabs(motor_output[0]) == turn_vel || fabs(motor_output[1]) == turn_vel || motor_output[0] == 0 || motor_output[1] == 0){
				// 		pub_cmd_vel->publish(cmd_vel_msg);
				// 		printf("Send cmd_vel!!\n");
				// 	}	
				// }

				// pre_motor_output[0] = motor_output[0];
				// pre_motor_output[1] = motor_output[1];
			}
		
	}

	// for(int i = 0; i<net->cluster_ct[pass_property]; i++){	
	// 	printf("label_num [%d] %d\n", i, net->cluster_num[pass_property][i]);
	// 	int count_ = 0;
	// 	for(int j = 0; j < net->cluster_num[pass_property][i]; j++){
	// 		if(net->passable_property[net->cluster[pass_property][i][j]] == 0){
	// 			count_++;
	// 		}
	// 	}
	// 	printf("0 %d\n", count_);
	// }

	for(unsigned int i = 0; i < net->node_n; ++i,++iter_pub_x, ++iter_pub_y, ++iter_pub_z,++iter_pub_r, ++iter_pub_g, ++iter_pub_b){  
        //int untra_flag = 0;
		
		if (net->traversability_property[i] == 1) {
			if(net->passable_property[i] == 1){
				if(net->contour_pos[i] == 1 && net->cluster2[pass_property][i] == pass_label){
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
                			*iter_pub_b = 255*0.5*(j+1);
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
		// *iter_pub_x = x;
        // *iter_pub_y = y;
        // *iter_pub_z = z;
		// x = (float)net->node[i][0]-0.575;
		// y = (float)net->node[i][1];
		// z = (float)net->node[i][2]-trobot_param.camera_height;
		// *iter_pub_x = x*c_r-z*s_r;
		// *iter_pub_y = y;
		// *iter_pub_z = x*s_r+z*c_r;

		*iter_pub_x = -x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
		*iter_pub_y = -y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
		*iter_pub_z = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];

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
					z = (float)net->node[j][2];//-trobot_param.camera_height;
					p.x = -x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
					p.y = -y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
					p.z = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];
					
					edge_lines.points.push_back(p);
				}
				// if(net->passedge[i][j] == 1 && net->passable_property[j] == 0 && net->contour_pass[i]*net->contour_pass[j] == 1){
				// 	geometry_msgs::msg::Point up;
				// 	up.x = -(float)net->node[i][0];//-0.575;
				// 	up.y = -(float)net->node[i][1];
				// 	up.z = (float)net->node[i][2];
				// 	untra_edge_lines.points.push_back(up);
				// 	x = (float)net->node[j][0];//-0.575;
				// 	y = (float)net->node[j][1];
				// 	z = (float)net->node[j][2];//-trobot_param.camera_height;
				// 	up.x = -x;//x*trobot_param.rot_t[0][0]+y*trobot_param.rot_t[0][1]+z*trobot_param.rot_t[0][2];
				// 	up.y = -y;//x*trobot_param.rot_t[1][0]+y*trobot_param.rot_t[1][1]+z*trobot_param.rot_t[1][2];
				// 	up.z = z;//x*trobot_param.rot_t[2][0]+y*trobot_param.rot_t[2][1]+z*trobot_param.rot_t[2][2];
				// 	untra_edge_lines.points.push_back(up);				
				// }
			}
		}		
    }
	printf("moveflag: %d\n", move_flag);
    g_pub_gng_node->publish(*node2_msg);
	pub_gng_edge->publish(edge_lines);
	// pub_subgoal_node->publish(*subgoal_msg);
	pub_route_edge->publish(route_lines);
	pub_obs_edge->publish(obs_lines);
	pub_dwa_edge->publish(dwa_lines);
	// pub_subgoal_node->publish(subgoal_node_msg);
	startnode->publish(marker_s);
	subgoal->publish(marker);
	//pub_untra_edge->publish(untra_edge_lines);
	gng_time->publish(gng_time_topic);
	//goal->publish(marker2);

  }
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr current_robot_pos_subscription_;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr global_route_subscription_;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr goal_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr global_goal_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr rot_inst_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr judge_env_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr avoid_inst_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr way_point_subscription_;
  
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalPlanner>());
  rclcpp::shutdown();
  return 0;
}
