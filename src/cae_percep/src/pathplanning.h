#pragma once

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#define _USE_MATH_DEFINES
#include <math.h>

// extern "C"{
#include "cae.h"
// };

int dijkstra(int start, int goal, struct cae* net);
int search_path2(int start, int goal, struct cae* net, double route[MAX_CAE_NODES][3], int nodenum[MAX_CAE_NODES]);
int calc_astar(int start, int goal, double a, struct cae* net, double route[MAX_CAE_NODES][3], int nodenum[MAX_CAE_NODES], int start_label, int goal_label, int modified_total);
void route_safety(struct cae* net, double route[MAX_CAE_NODES][3], int nodenum[MAX_CAE_NODES], int pathcount, int start_label, int goal_label, int modified_count);
int select_node(int sg_node[], double targetpos[], double robo_pos[], struct cae* net, int robot_position_label, int sub_gaol_flag);

