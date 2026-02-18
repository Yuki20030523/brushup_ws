#pragma once
#include <math.h>

class robot_parameter {
public:
	double wheel_dia = 150;
	double width = 400;//mm
	double length = 500;
	double height = 700;
	//double camera_height = 595;//kt
	double camera_height = 0.55;//rs
	//double camera_depth = 150;//kt
	double camera_depth = 100;//rs
	//double angle_x = (M_PI * 45) / 180;//kinect
	double angle_x = 0/180.0*M_PI;//RS
	double angle_y = 0/180.0*M_PI;//RS
	double angle_z = 0/180.0*M_PI;//RS
	double rot[3][3];
	double rot_t[3][3];

	double velocity = 0.35;//�ԗ����x 
	double max_velocity = 0.5;//�ԗ����x 

	double z_limit = 400.0;//��Q��������� //def500
	int passable_nodenum = 6;//��Q���N���X�^�̔���ȂǗp

	int leftsiderun_flag = 0;//0:off 1:on
	int ClusterCogTraceRun_flag = 1;//���s�\�N���X�^�d�S�̒Ǐ]
	//int ObstacleAvoidanceFuzzyRun_flag = 1;//��Q���N���X�^�ɑ΂��Ẵt�@�W�B���䑖�s

	int kt_data = 0;
	int rs_data = 0;
	int change_direction = -1;//�N���[���i�s�������]�p(1 or -1)

};
/*
class sensor_parameter {//kt
public:
	double space = 150;
	double space_start = 300;
	int space_num = 5;
	double z_limit = 2500;

};*/

class sensor_parameter {//rs
public:
	double space = 125;
	double space_start = 300;
	int space_num = 5;
	double z_limit = 2500;

};
