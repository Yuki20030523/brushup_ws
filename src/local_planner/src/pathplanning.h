#pragma once

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#define _USE_MATH_DEFINES
#include <math.h>

extern "C"{
#include "gng.h"
};

extern double COST[GNGN]; 

int dijkstra(int start, int goal, struct gng* net);
int search_path2(int s, int g, struct gng* net, double route[GNGN][3], int nodenum[GNGN]);
int calc_dijkstra(int r1, int g1, double a, struct gng* net, double route[GNGN][3], int nodenum[GNGN], int property);
int select_node(int sg_node[], double targetpos[], double robo_pos[], struct gng* net, int robot_position_label);
int select_node_tra(int sg_node[], double targetpos[], double robo_pos[], struct gng* net, int robot_position_label);
