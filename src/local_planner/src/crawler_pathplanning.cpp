
#include "pathplanning.h"
#include "parameter.h"

#define TRUE 1
#define FALSE 0
#define INF 10000000

double DIST[GNGN][GNGN];
double COST[GNGN];
int PATH[GNGN];
int USED[GNGN];

double pathdis = 0;    //�v�悵���o�H����
int nextnode;
//double route[GNGN][3] = { 0 };
int nodenum[GNGN] = { 0 };
//int r1, g1;
//int pathcount = 0;

int dijkstra(int start, int goal, struct gng* net)
{
    int target = 0;
    double min; 

    COST[start] = 0;

    while (1) {

        /* ���m��̒����狗�����ł��������n�_��I��ŁA���̒n�_�̍ŏ������Ƃ��Ċm�� */
        min = INF;
        for (int i = 0; i < net->node_n; i++) {
            if (!USED[i] && min > COST[i]) {
                min = COST[i];
                target = i;
            }
        }
        /* �S�Ă̒n�_�̍ŒZ�o�H���m�� */
        if (target == goal)
            return COST[goal];

        /* ���m�肵���ꏊ����u���ڂȂ����Ă���v���u���m��́v�n�_�Ɋւ��āA
        ���m�肵���ꏊ���o�R�����ꍇ�̋������v�Z���A���܂ł̋���������������Ώ��������܂��B */

        for (int j = 0; j < net->node_n; j++) {
            if (COST[j] > DIST[target][j] + COST[target]) {
                COST[j] = DIST[target][j] + COST[target];
                PATH[j] = target;
            }
        }

        USED[target] = TRUE;
        if (min == INF) {
            return COST[goal];
        }
    }
}

int search_path2(int s, int g, struct gng* net, double route[GNGN][3], int nodenum[GNGN])
{
    int y = PATH[g];
    int prex;

    int pathcount = 2;

    double x1, y1, xx, yy;

    x1 = (float)(net->node[g][0]);
    y1 = (float)(net->node[g][2]);
    xx = (float)(net->node[y][0]);
    yy = (float)(net->node[y][2]);

    pathdis = sqrt((xx - x1) * (xx - x1) + (yy - y1) * (yy - y1));

    if (y == s) {
        nextnode = g;
    }
    //cvLine(gngImage, rpt6, rpt7, cv::Scalar(0, 0, 255), 4, 8);


    route[0][0] = net->node[g][0];
    route[0][1] = net->node[g][1];
    route[0][2] = net->node[g][2];
    nodenum[0] = g;
    route[1][0] = net->node[y][0];
    route[1][1] = net->node[y][1];
    route[1][2] = net->node[y][2];
    nodenum[1] = y;

    pathcount = 2;

    prex = y;

    while (y != s)
    {
        y = PATH[y];

        if (PATH[prex] == s) {
            nextnode = prex;
        }

        x1 = (float)(net->node[prex][0]);
        y1 = (float)(net->node[prex][1]);
        xx = (float)(net->node[y][0]);
        yy = (float)(net->node[y][1]);

        pathdis += sqrt((xx - x1) * (xx - x1) + (yy - y1) * (yy - y1));

        route[pathcount][0] = net->node[y][0];
        route[pathcount][1] = net->node[y][1];
        route[pathcount][2] = net->node[y][2];
        nodenum[pathcount] = y;

        prex = y;
        pathcount++;
    }

    route[pathcount][0] = net->node[s][0];
    route[pathcount][1] = net->node[s][1];
    route[pathcount][2] = net->node[s][2];
    nodenum[pathcount] = s;

    return pathcount;
}

int calc_dijkstra(int r1, int g1, double a, struct gng* net, double route[GNGN][3], int nodenum[GNGN], int property) {//�ڐG����p

    robot_parameter crawler;
    static int t = 0;
    int pathcount = -1;
    double robot_size = 0;
    int no_flag = 0;
    double dis = 0.0;

    for (int i = 0; i < net->node_n; i++) {
        COST[i] = INF;
        USED[i] = FALSE;
        PATH[i] = -1;
        for (int j = i+1; j < net->node_n; j++){
            DIST[i][j] = INF;
            DIST[j][i] = INF;
        }
    }

    if (t == 0) {

        // �����l(�G�b�W�̏d��)�ݒ�
        for (int i = 0; i < net->node_n-1; i++) {
            for (int j = i+1; j < net->node_n; j++) {

                if(property == 5){
                    if (i == j) {
                        DIST[i][j] = 0;
                        DIST[j][i] = 0;
                    }
                    else if (net->pedge[i][j] == 1 && net->traversability_property[i] == 1 && net->traversability_property[j] == 1) {                          
                        //DIST[i][j] = 1;//path cost by pedge
                        double nodedis = ((net->node[j][0] - net->node[i][0]) * (net->node[j][0] - net->node[i][0]) + (net->node[j][1] - net->node[i][1]) * (net->node[j][1] - net->node[i][1]));
                        DIST[i][j] = nodedis;
                        DIST[j][i] = nodedis;
                    }
                    else {
                        DIST[i][j] = INF;
                        DIST[j][i] = INF;
                    }
                }

                if(property == 6){
                    if (i == j) {
                        DIST[i][j] = 0;
                        DIST[j][i] = 0;
                    }
                    else if (net->passedge[i][j] == 1 && net->passable_property[i] == 1 && net->passable_property[j] == 1) {
                        //DIST[i][j] = 1;
                        double nodedis = ((net->node[j][0] - net->node[i][0]) * (net->node[j][0] - net->node[i][0]) + (net->node[j][1] - net->node[i][1]) * (net->node[j][1] - net->node[i][1]));
                        DIST[i][j] = nodedis;//path cost by pedge
                        DIST[j][i] = nodedis;
                        if(net->contour_pass[i] == 1 || net->contour_pass[j] == 1){
                            DIST[i][j] += a;
                        }
                    }
                    else {
                        DIST[i][j] = INF;
                        DIST[j][i] = INF;
                    }
                }
            }
        }
        dijkstra(r1, g1, net);
    }
    if (PATH[g1] != -1) {
        pathcount = search_path2(r1, g1, net, route, nodenum);
    }
    return pathcount;
}

/*
int calc_dijkstra(int r1, int g1, double a, struct gng* net, double route[GNGN][3]) {

    static int t = 0;
    int pathcount = -1;

    for (int i = 0; i < net->node_n; i++) {
        COST[i] = INF;
        USED[i] = FALSE;
        PATH[i] = -1;
        for (int j = 0; j < net->node_n; j++)
            DIST[i][j] = INF;
    }

    if (t == 0) {

        // �����l(�G�b�W�̏d��)�ݒ�
        for (int i = 0; i < net->node_n; i++) {
            for (int j = 0; j < net->node_n; j++) {

                if (i == j) {
                    DIST[i][j] = 0;
                }
                else if (net->pedge[i][j] == 1) {

                    double risk = 0;
                    double risk_i = 0;
                    double risk_j = 0;
                    int k = 0;
                    int num_i = 0;
                    int num_j = 0;
                    //double risk_degree = 0;
                    double risk_situation = 0;
                    double risk_cur = 0;
                    double nodedis = sqrt((net->node[j][0] - net->node[i][0]) * (net->node[j][0] - net->node[i][0]) + (net->node[j][1] - net->node[i][1]) * (net->node[j][1] - net->node[i][1]) + (net->node[j][2] - net->node[i][2]) * (net->node[j][2] - net->node[i][2]));
                    

                    for (k = 0; k < net->node_n; k++) {
                        if (net->edge[i][k] == 1 && k != j) {
                            risk_i += net->degree[k];
                            num_i++;
                        }

                        if (net->edge[j][k] == 1 && k != i) {
                            risk_j += net->degree[k];
                            num_j++;
                        }

                    }

                    risk_cur = net->cur[i] + net->cur[j];

                    risk_situation = risk_i / num_i + risk_j / num_j;

                    //risk = net->degree[i] + net->degree[j] + fabs(net->lean[i] - net->lean[j]) / 2 + risk_situation;

                    risk = net->degree[i] + net->degree[j] + risk_situation;

                    //risk = net->degree[i] + net->degree[j] + risk_situation + risk_cur;

                    DIST[i][j] = nodedis + a * risk;//path cost by pedge

                }
                else {
                    DIST[i][j] = INF;
                }
            }
        }

        dijkstra(r1, g1, net);
    }
    if (PATH[g1] != -1) {
        pathcount = search_path2(r1, g1, net, route);
    }

    return pathcount;
}
*/
int subflag = 1;
int select_node(int sg_node[], double targetpos[], double robo_pos[], struct gng* net, int robot_position_label_pass, double global_across[]) {

    //���{�b�g�ʒu�̃m�[�h�I��
    double mindis, dis;
    int i, j;
    //int tra_property = 5;
    int property = 6;

    mindis = -1;
    //sg_node[0] = -1;
    //robopos

    /*
    for (i = 0; i < net->node_n; i++) {
        if (net->cluster2[property][i] == robot_position_label_pass && net->contour_passability[i] == 1) {
            if (net->node[i][1] < 0.05 && net->node[i][1] > -0.05 && net->node[i][0] < 0.5) {
                dis = 0;
                for (int j = 0; j < 3; j++) {
                    if (j == 2)continue;
                    dis += (net->node[i][j] - robo_pos[j]) * (net->node[i][j] - robo_pos[j]);
                }
                if (dis < mindis || mindis < 0) {
                    mindis = dis;
                    sg_node[0] = i;
                }
            }
        }
    }*/
    
    /*
    for (i = 0; i < net->node_n; i++) {
        if (net->cluster2[tra_property][i] == robot_position_label && net->passable_property[i] == 0) {
            dis = 0;
            for (int j = 0; j < 3; j++) {
                if (j == 1) continue;
                dis += (net->node[i][j] - targetpos[j]) * (net->node[i][j] - targetpos[j]);
            }
            if (dis < mindis || mindis < 0) {
                mindis = dis;
                sg_node[1] = i;
            }
        }
    }*/

    //goal
    int flag = 0;//0:known 1:un
    int searchpath_flag = 0;
    mindis = -1;

    for(int i = 0; i<net->node_n; i++){
        dis = 0;
        for (int j = 0; j < 3; j++) { 
           if (j == 2) continue;
           dis += (net->node[i][j] - targetpos[j]) * (net->node[i][j] - targetpos[j]);
        }

        if(dis < mindis || mindis < 0.0){
            mindis = dis;
            sg_node[1] = i;
        }
    }
    //printf("-----mindis %lf\n", sqrt(mindis));
    if(mindis < 0.1*0.1){
        flag = 0;//known
    }else{
        flag = 1;//unknown
        for(int i = 0; i<3; i++){
            targetpos[i] = global_across[i];
        }
    }

    if(flag == 1){
        searchpath_flag == 2;
    }
    else if(net->cluster2[property][sg_node[1]] == robot_position_label_pass && net->passable_property[sg_node[1]] == 1){
        searchpath_flag = 1;
    }
    else if(net->passable_property[sg_node[1]] == 1){
        searchpath_flag = 2;
    }
    else if(net->passable_property[sg_node[1]] != 1){
        int nearnode_goal;
        mindis = -1.0;
        for(int i = 0; i<net->node_n; i++){
            if(net->passable_property[i] == 1 && net->contour_pass[i] == 1){
                dis = 0;
                for (int j = 0; j < 3; j++) { 
                    if (j == 2) continue;
                    dis += (net->node[i][j] - net->node[sg_node[1]][j]) * (net->node[i][j] - net->node[sg_node[1]][j]);
                }
                if(dis < mindis || mindis < 0.0){
                    mindis = dis;
                    nearnode_goal = i;
                }
            }
        }
        int label_g = net->cluster2[property][nearnode_goal];
        if(label_g == robot_position_label_pass){
            sg_node[1] = nearnode_goal;
            searchpath_flag = 3;
        }else{
            searchpath_flag = 2;
        }
    }

    if(searchpath_flag == 1){

    }
    else if(searchpath_flag == 3){

    }
    else{
        mindis = -1.0;
        for (i = 0; i < net->node_n; i++) {
            if (net->cluster2[property][i] == robot_position_label_pass && net->passable_property[i] == 1) {
                if (net->contour_pos[i] == 1) {
                    dis = 0;
                    for (int j = 0; j < 3; j++) {
                    if (j == 2) continue;
                        dis += (net->node[i][j] - targetpos[j]) * (net->node[i][j] - targetpos[j]);
                    }
                    if (dis < mindis || mindis < 0) {
                        mindis = dis;
                        sg_node[1] = i;
                    }
                }
            }
        }
    }
    
    //printf("goal_nodenum: %d pass_info : %d flag : %d pathflag : %d\n", sg_node[1], net->passable_property[sg_node[1]], flag, searchpath_flag);
    
    return flag;
}

int select_node_tra(int sg_node[], double targetpos[], double robo_pos[], struct gng* net, int robot_position_label_tra) {

    //���{�b�g�ʒu�̃m�[�h�I��
    double mindis, dis;
    int i, j;
    //int tra_property = 5;
    int property = 5;

    mindis = -1;
    //sg_node[0] = -1;
    //robopos

    //goal
    int flag = 0;//0:known 1:un
    mindis = -1;

    for(int i = 0; i<net->node_n; i++){
        dis = 0;
        for (int j = 0; j < 3; j++) { 
           if (j == 2) continue;
           dis += (net->node[i][j] - targetpos[j]) * (net->node[i][j] - targetpos[j]);
        }

        if(dis < mindis || mindis < 0.0){
            mindis = dis;
            sg_node[1] = i;
        }
    }
    //printf("mindis = %lf\n", mindis);
    if(mindis < 0.3*0.3){
        mindis = -1.0;
        if(net->passable_property[sg_node[1]] == 0){
            sg_node[1] = -1;
            for(int i = 0; i< net->cluster_num[property][robot_position_label_tra]; i++){
                int node_num = net->cluster[property][robot_position_label_tra][i];
                if(net->traversability_property[node_num] == 1){
                    dis = 0;
                    for (int j = 0; j < 3; j++) { 
                        if (j == 2) continue;
                        dis += (net->node[node_num][j] - targetpos[j]) * (net->node[node_num][j] - targetpos[j]);
                    }
                    if(dis < mindis || mindis < 0.0){
                        mindis = dis;
                        sg_node[1] = node_num;
                    }
                }
            }
            /*
            for(int i = 0; i<net->node_n; i++){
                if(net->passable_property[i] == 1){
                    dis = 0;
                    for (int j = 0; j < 3; j++) { 
                        if (j == 2) continue;
                        dis += (net->node[i][j] - net->node[sg_node[1]][j]) * (net->node[i][j] - net->node[sg_node[1]][j]);
                    }
                    if(dis < mindis || mindis < 0.0){
                        mindis = dis;
                        sg_node[1] = i;
                    }
                }
            }
            */
        }
    }
    else{//unknown
    flag = 1;
    mindis = -1.0;
        for (i = 0; i < net->node_n; i++) {
            if (net->cluster2[property][i] == robot_position_label_tra && net->traversability_property[i] == 1) {
                if (net->contour_pos[i] == 1) {
                    dis = 0;
                    for (int j = 0; j < 3; j++) {
                    if (j == 2) continue;
                        dis += (net->node[i][j] - targetpos[j]) * (net->node[i][j] - targetpos[j]);
                    }
                    if (dis < mindis || mindis < 0) {
                        mindis = dis;
                        sg_node[1] = i;
                    }
                }
            }
        }
    }

    //if(robot_position_label_pass > 1){
    //    sg_node[1] = -1;
    //}
    return flag;
}