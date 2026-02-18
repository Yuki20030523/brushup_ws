#include "parameter.h"
#include <stdio.h>
#include "cae.h"
#include "pathplanning.h"

#define TRUE 1
#define FALSE 0
#define INF 10000000

// double DIST[MAX_CAE_NODES][MAX_CAE_NODES];
double DIST[MAX_CAE_NODES][MAX_EDGE];
double COST[MAX_CAE_NODES];
int PATH[MAX_CAE_NODES];
int USED[MAX_CAE_NODES];


double pathdis = 0;    //計画した経路距離
int nextnode;
//double route[MAX_CAE_NODES][3] = { 0 };
int nodenum[MAX_CAE_NODES] = { 0 };
//int r1, g1;
//int pathcount = 0;

int dijkstra(int start, int goal, struct cae* net)
{
    int target = 0;
    double min;

    COST[start] = 0;

    while (1) {

        /* 未確定の中から距離が最も小さい地点を選んで、その地点の最小距離として確定 */
        min = INF;
        for (int i = 0; i < net->node_num; i++) {
            if (!USED[i] && min > COST[i]) {
                min = COST[i];
                target = i;
            }
        }
        /* 全ての地点の最短経路が確定 */
        if (target == goal){
            return COST[goal];
        }
        /* 今確定した場所から「直接つながっている」かつ「未確定の」地点に関して、今確定した場所を経由した場合の距離を計算し、今までの距離よりも小さければ書き直す */

        // for (int j = 0; j < net->node_num; j++) {
        //     if (COST[j] > DIST[target][j] + COST[target]) {
        //         COST[j] = DIST[target][j] + COST[target];
        //         PATH[j] = target;
        //     }
        // }

        for(int k = 0; k < net->edge_ct[target]; k++){
            if (COST[net->edge_set[target][k]] > DIST[target][k] + COST[target]) {
                COST[net->edge_set[target][k]] = DIST[target][k] + COST[target];
                PATH[net->edge_set[target][k]] = target;
            }
        }

        USED[target] = TRUE;

        if (min == INF) {
            return COST[goal];
        }
    }
}

double heuristic(int node, int goal, struct cae* net) {
    // ユークリッド距離
    double dx = net->node[node][0] - net->node[goal][0];
    double dy = net->node[node][1] - net->node[goal][1];
    return dx*dx + dy*dy;
}

int astar(int start, int goal, struct cae* net) {
    double min;
    int target = -1;
    COST[start] = 0;
    while (1) {
        min = INF;
        target = -1;
        // f(n) = g(n) + h(n) で最小のノードを探す
        for (int i = 0; i < net->node_num; i++) {
            if (!USED[i]) {
                double fn = COST[i] + heuristic(i, goal, net);
                if (fn < min) {
                    min = fn;
                    target = i;
                }
            }
        }
        if (target == -1 || COST[goal] < INF) break;
        if (target == goal) return COST[goal];
        for (int k = 0; k < net->edge_ct[target]; k++) {
            int neighbor = net->edge_set[target][k];
            double tentative_g = COST[target] + DIST[target][k];
            if (tentative_g < COST[neighbor]) {
                COST[neighbor] = tentative_g;
                PATH[neighbor] = target;
            }
        }
        USED[target] = TRUE;
    }
    return COST[goal];
}


// int search_path2(int start, int goal, struct cae* net, double route[MAX_CAE_NODES][3], int nodenum[MAX_CAE_NODES]) //?
// {
//     int y = PATH[goal];
//     int prex;

//     int pathcount = 2;

//     double x1, y1, xx, yy;

//     x1 = (float)(net->node[goal][0]);
//     y1 = (float)(net->node[goal][1]);
//     xx = (float)(net->node[y][0]);
//     yy = (float)(net->node[y][1]);

//     pathdis = sqrt((xx - x1) * (xx - x1) + (yy - y1) * (yy - y1));

//     if (y == start) {
//         nextnode = goal;
//     }
//     //cvLine(gngImage, rpt6, rpt7, cv::Scalar(0, 0, 255), 4, 8);


//     route[0][0] = net->node[goal][0];
//     route[0][1] = net->node[goal][1];
//     route[0][2] = net->node[goal][2];
//     nodenum[0] = goal;
//     route[1][0] = net->node[y][0];
//     route[1][1] = net->node[y][1];
//     route[1][2] = net->node[y][2];
//     nodenum[1] = y;

//     pathcount = 2;

//     prex = y;

//     while (y != start)
//     {
//         y = PATH[y];

//         if (PATH[prex] == start) {
//             nextnode = prex;
//         }

//         x1 = (float)(net->node[prex][0]);
//         y1 = (float)(net->node[prex][1]);
//         xx = (float)(net->node[y][0]);
//         yy = (float)(net->node[y][1]);

//         pathdis += sqrt((xx - x1) * (xx - x1) + (yy - y1) * (yy - y1));

//         route[pathcount][0] = net->node[y][0];
//         route[pathcount][1] = net->node[y][1];
//         route[pathcount][2] = net->node[y][2];
//         nodenum[pathcount] = y;

//         prex = y;
//         pathcount++;
//     }

//     route[pathcount][0] = net->node[start][0];
//     route[pathcount][1] = net->node[start][1];
//     route[pathcount][2] = net->node[start][2];
//     nodenum[pathcount] = start;

//     return pathcount;
// }

int search_path2(int start, int goal, struct cae* net, double route[MAX_CAE_NODES][3], int nodenum[MAX_CAE_NODES])
{
    // グローバル変数を初期化
    pathdis = 0.0;

    // 経路が見つからなかった場合、またはゴール自体が不正な場合
    if (PATH[goal] == -1 && goal != start) {
        return -1;
    }

    int curr = goal;
    int count = 0;

    // ゴールからスタートまでPATHをたどり、経路を逆順に格納する
    // countが配列サイズを超えないように、また無限ループを防ぐために回数もチェック
    while (count < MAX_CAE_NODES) {
        // 配列にノード情報を格納
        route[count][0] = net->node[curr][0];
        route[count][1] = net->node[curr][1];
        route[count][2] = net->node[curr][2];
        nodenum[count] = curr;
        count++;

        // スタートに到達したらループを正常に抜ける
        if (curr == start) {
            break;
        }

        // 次のノードへ
        curr = PATH[curr];

        // 経路が途切れていたらループを抜ける
        if (curr == -1) {
            return -1; // 経路復元失敗
        }
    }

    // ループが正常に終了したかチェック (スタートまで到達したか)
    if (curr != start) {
        return -1; // 経路復元失敗
    }

    // 経路距離の計算
    for (int i = 0; i < count - 1; i++) {
        double x1 = route[i][0];
        double y1 = route[i][1];
        double x2 = route[i+1][0];
        double y2 = route[i+1][1];
        pathdis += sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
    }

    // 次に進むべきノード(nextnode)を設定
    // 経路はゴールからスタートの逆順なので、スタートの次に来るノードは最後から2番目
    if (count > 1) {
        nextnode = nodenum[count - 2];
    } else {
        nextnode = goal;
    }

    return count; // 経路上のノード数を返す
}

void smooth_path(const double in_path[MAX_CAE_NODES][3], int pathcount, double out_path[MAX_CAE_NODES][3]){
    if (pathcount < 3){
        // 点が少なすぎて平滑化できない場合は，元の経路をコピー 
        for (int i = 0; i < pathcount; i++){
            out_path[i][0] = in_path[i][0];
            out_path[i][1] = in_path[i][1];
            out_path[i][2] = in_path[i][2];
        }
        return;
    }

    static double forward_path[MAX_CAE_NODES][3];
    for (int i = 0; i < pathcount; i++){
        // 経路はゴールからスタートの逆順で格納されているため，反転させる
        int forward_index = pathcount - 1 - i;
        forward_path[i][0] = in_path[forward_index][0];
        forward_path[i][1] = in_path[forward_index][1];
        forward_path[i][2] = in_path[forward_index][2];
    }

    // 平滑化後の経路を格納する別の一時記憶
    static double smoothed_forward_path[MAX_CAE_NODES][3];

    // 平滑化 (移動平均)
    // 始点はそのままコピー
    smoothed_forward_path[0][0] = forward_path[0][0];
    smoothed_forward_path[0][1] = forward_path[0][1];
    smoothed_forward_path[0][2] = forward_path[0][2];

    // 中間点を平滑化 (自分自身と前後の点の平均を取る)
    for (int i = 1; i < pathcount - 1; i++) {
        smoothed_forward_path[i][0] = (forward_path[i - 1][0] + forward_path[i][0] + forward_path[i + 1][0]) / 3.0;
        smoothed_forward_path[i][1] = (forward_path[i - 1][1] + forward_path[i][1] + forward_path[i + 1][1]) / 3.0;
        smoothed_forward_path[i][2] = (forward_path[i - 1][2] + forward_path[i][2] + forward_path[i + 1][2]) / 3.0;
    }

    // 終点はそのままコピー
    int last_index = pathcount - 1;
    smoothed_forward_path[last_index][0] = forward_path[last_index][0];
    smoothed_forward_path[last_index][1] = forward_path[last_index][1];
    smoothed_forward_path[last_index][2] = forward_path[last_index][2];

    // 結果を逆順に戻して出力配列を格納 
    for (int i = 0; i < pathcount; i++){
        int reverse_index = pathcount - 1 - i;
        out_path[i][0] = smoothed_forward_path[reverse_index][0];
        out_path[i][1] = smoothed_forward_path[reverse_index][1];
        out_path[i][2] = smoothed_forward_path[reverse_index][2];
    }

}

int calc_astar(int start, int goal, double a, struct cae* net, double route[MAX_CAE_NODES][3], int nodenum[MAX_CAE_NODES], int start_label, int goal_label, int modified_total) {

    robot_parameter crawler;
    static int t = 0;
    int pathcount = -1;
    double robot_size = 0;
    int no_flag = 0;
    double dis = 0.0;
    int max_proximity = 10;

    int c;

    for (int i = 0; i < MAX_CAE_NODES; i++) {
        COST[i] = INF;
        USED[i] = FALSE;
        PATH[i] = -1;
    }
    for (int i = 0; i < net->node_num; i++) {
        for (int j = 0; j < MAX_EDGE; j++){
            DIST[i][j] = INF;

        }
    }
    // --------------------

    if (t == 0) {

        for (int i = 0; i < net->node_num; i++) {
            if(net->pass_property[i] == 0){
                continue;
            }
            for (int j = 0; j < net->edge_ct[i]; j++) {
                if(net->pass_property[net->edge_set[i][j]] == 0){
                    continue;
                }

                if (start_label == goal_label && net->passedge_set[i][j] != -1) {
                    DIST[i][j] = 0;
                    for(int m = 0; m < 3; m++){
                        DIST[i][j] += (net->node[i][m] - net->node[net->passedge_set[i][j]][m])*(net->node[i][m] - net->node[net->passedge_set[i][j]][m]);
                    }
                    // 輪郭ノード、または危険なノードの近くであればコストを上げる
                    if((net->unsafe_proximity_dist[i] != 10000000 || net->unsafe_proximity_dist[net->passedge_set[i][j]] != 10000000) 
                        && net->unsafe_proximity_dist[i] < max_proximity && net->unsafe_proximity_dist[net->passedge_set[i][j]] < max_proximity){
                        // DIST[i][j] += (50.0*(max_proximity - net->unsafe_proximity_dist[i])); // ペナルティコスト
                        DIST[i][j] += 100.0 / net->unsafe_proximity_dist[i]; // ペナルティコスト
                    }
                    else if(net->contour[i] == 1 || net->contour[net->passedge_set[i][j]] == 1){
                        DIST[i][j] += 100; // ペナルティコスト
                    }
                    
                }
                else {
                    DIST[i][j] = INF;
                }
                
            }
        }

        
        // dijkstra(start, goal, net);
        astar(start, goal, net);

        if (PATH[goal] != -1){
            // 元の経路を計算 
            pathcount = search_path2(start, goal, net, route, nodenum);

            // 平滑化 
            if (pathcount > 0){
                static double smoothed_route[MAX_CAE_NODES][3] = { 0 };
                for(int i=0; i<pathcount; ++i) {
                smoothed_route[i][0] = 0.0;
                smoothed_route[i][1] = 0.0;
                smoothed_route[i][2] = 0.0;
                }
                smooth_path(route, pathcount, smoothed_route);

                // 平滑化された経路を元の経路に上書き 
                for (int i = 0; i < pathcount; i++){
                    route[i][0] = smoothed_route[i][0];
                    route[i][1] = smoothed_route[i][1];
                    route[i][2] = smoothed_route[i][2];
                }

                // デバッグ用-走行不可能なノードに接触している回数が何回かカウント用
                int modified_count = 0;

                route_safety(net, route, nodenum, pathcount, start_label, goal_label, modified_count);

                modified_total += modified_count;
                
                printf("modified_count: %d\n", modified_count);
                printf("modified_total: %d\n", modified_total);

            }
        }
    }

    return pathcount;
}

void route_safety(struct cae* net, double route[MAX_CAE_NODES][3], int nodenum[MAX_CAE_NODES], int pathcount, int start_label, int goal_label, int modified_count) {
    // 点が2つ未満の経路はチェック不要
    if (pathcount < 2) {
        return;
    }

    // ロボットの車体幅から対角線の長さを計算
    double ROBOT_DIAGONAL = sqrt(ROBOT_WIDTH * ROBOT_WIDTH + ROBOT_DEPTH * ROBOT_DEPTH);
    double safety_distance = ROBOT_DIAGONAL / 2.0; // 安全距離は対角線の半分

    // 平滑化前の元の経路を一時的に保存する配列
    static double original_route[MAX_CAE_NODES][3];
    for (int i = 0; i < pathcount; i++) {
        original_route[i][0] = net->node[nodenum[i]][0];
        original_route[i][1] = net->node[nodenum[i]][1];
        original_route[i][2] = net->node[nodenum[i]][2];
    }

    // 作業用の経路配列。まず平滑化後の経路をコピーする。
    static double working_route[MAX_CAE_NODES][3];
    for (int i = 0; i < pathcount; i++) {
        working_route[i][0] = route[i][0];
        working_route[i][1] = route[i][1];
        working_route[i][2] = route[i][2];
    }

    // 各点が元の位置に戻されたかを記録するフラグ配列 
    static bool is_reverted[MAX_CAE_NODES];
    for (int i = 0; i < pathcount; i++) {
        is_reverted[i] = false;
    }

    // 変更がなくなるまで、繰り返し安全チェックを行う
    while (true) {
        bool path_was_modified = false;

        // 安全な経路を確保するための処理
        for (int i = 0; i < pathcount - 1; i++) {
            // 線分P1->P2を定義 (P1はworking_route[i+1], P2はworking_route[i])
            double p1_x = working_route[i + 1][0];
            double p1_y = working_route[i + 1][1];
            double p2_x = working_route[i][0];
            double p2_y = working_route[i][1];
            // この線分に関連する元のノードは nodenum[i] と nodenum[i+1]
            // 両方のノードの隣接ノードをチェック対象とする
            int original_nodes_to_check[2] = {nodenum[i], nodenum[i+1]};

            for (int k = 0; k < 2; k++) {
                int original_node_idx = original_nodes_to_check[k];

                // 平滑化前のノードに接続されている隣接ノードを探索
                for (int j = 0; j < net->edge_ct[original_node_idx]; j++){
                    int neighbor = net->edge_set[original_node_idx][j];

                    // 隣接ノードが走行不可能化チェック 
                    if (net->through_property[neighbor] == 0){
                        double q_x = net->node[neighbor][0];
                        double q_y = net->node[neighbor][1];

                        // --- 線分と点の最短距離を計算 ---
                        double dx = p2_x - p1_x;
                        double dy = p2_y - p1_y;

                        // ベクトルP1->P2とP1->Qの内積を計算し、射影tを求める
                        double t = ((q_x - p1_x) * dx + (q_y - p1_y) * dy) / (dx * dx + dy * dy);

                        double closest_x, closest_y;
                        if (t < 0.0) { // 最短点がP1の外側にある場合、P1が最短点
                            closest_x = p1_x;
                            closest_y = p1_y;
                        } else if (t > 1.0) { // 最短点がP2の外側にある場合、P2が最短点
                            closest_x = p2_x;
                            closest_y = p2_y;
                        } else { // 最短点が線分上にある場合
                            closest_x = p1_x + t * dx;
                            closest_y = p1_y + t * dy;
                        }

                        // 走行不可能ノードと線分の最短距離の2乗を計算
                        double distance_squared = (q_x - closest_x) * (q_x - closest_x) + (q_y - closest_y) * (q_y - closest_y);
                    
                        // 距離がロボットの半径より小さい場合，平滑化前の経路に戻す
                        // 余裕をもってロボットの半径の1.1倍の値を採用
                        if (distance_squared < safety_distance * safety_distance * 1.1 * 1.1) {
                            // working_route[i][0] = original_route[i][0];
                            // working_route[i][1] = original_route[i][1];
                            // working_route[i][2] = original_route[i][2];

                            // working_route[i+1][0] = original_route[i+1][0];
                            // working_route[i+1][1] = original_route[i+1][1];
                            // working_route[i+1][2] = original_route[i+1][2];
                            
                            // path_was_modified = true;
                            // modified_count++; // 変更があった場合はカウントを増やす

                            if (!is_reverted[i]) {
                                working_route[i][0] = original_route[i][0];
                                working_route[i][1] = original_route[i][1];
                                working_route[i][2] = original_route[i][2];
                                is_reverted[i] = true;
                                path_was_modified = true;
                                modified_count++;
                            }
                            if (!is_reverted[i+1]) {
                                working_route[i+1][0] = original_route[i+1][0];
                                working_route[i+1][1] = original_route[i+1][1];
                                working_route[i+1][2] = original_route[i+1][2];
                                is_reverted[i+1] = true;
                                path_was_modified = true;
                            }
                        }
                    }
                }
            }
        }

        // 変更がなければループを抜ける
        if (!path_was_modified) {
            break;
        }
    }

    // 安全性が確保された作業用経路を、最終的な経路として上書き
    for (int i = 0; i < pathcount; i++) {
        route[i][0] = working_route[i][0];
        route[i][1] = working_route[i][1];
        route[i][2] = working_route[i][2];
    }
}

int subflag = 1;
int select_node(int sg_node[], double targetpos[], double robo_pos[], struct cae* net , int robot_position_label, int sub_goal_flag) {

    double mindis, dis;
    int i, j;
    int through_property = 2;
    int pass_property = 3;
    

    mindis = -1;

    //strat
    for (i = 0; i < net->node_num; i++) {
        if ( (fabs(net->node[i][0] - robo_pos[0])* fabs(net->node[i][0] - robo_pos[0]) + fabs(net->node[i][1] - robo_pos[1])*fabs(net->node[i][1] - robo_pos[1])) < 1.0*1.0) {
            if(net->pass_property[i] == 1){
                dis = 0;
                for (int j = 0; j < 3; j++) {
                    //if (j == 2)continue;
                    dis += (net->node[i][j] - robo_pos[j]) * (net->node[i][j] - robo_pos[j]);
                }
                if (dis < mindis || mindis < 0) {
                    mindis = dis;
                    sg_node[0] = i;
                }
            }
        }
    }

    
    int flag = 0;//0:known 1:un
    mindis = 100;

    //goal
    if(sub_goal_flag == 0){ //main goal
        // printf("main goal\n");
        for (i = 0; i < net->node_num; i++) {
            if(net->pass_property[i] == 1){
                dis = 0;
                for (int j = 0; j < 3; j++) {
                    if (j == 2)continue;
                    dis += (net->node[i][j] - targetpos[j]) * (net->node[i][j] - targetpos[j]);
                }
                if (dis < mindis) {
                    mindis = dis;
                    sg_node[1] = i;
                }
            }
        }
    }
    else{ //sub goal
        // printf("sub goal\n");
        for (i = 0; i < net->node_num; i++) {
            if(net->pass_property[i] == 1 && robot_position_label == net->cluster_label[pass_property][i]){
                int flag = 0;
                for(int j = 0; j < net->node_num; j++){
                    if(net->pass_property[j] == 0){
                        dis = 0;
                        for (int k = 0; k < 3; k++) {
                            if (k == 2)continue;
                            dis += (net->node[i][k] - net->node[j][k]) * (net->node[i][k] - net->node[j][k]);
                        }
                        if (dis < START_PER*START_PER) {
                            flag = 1;
                            break;
                        }
                    }
                }

                if(flag == 1)
                    continue;

                if(flag == 0){
                    dis = 0;
                    for (int l = 0; l < 3; l++) {
                        if (l == 2)continue;
                        dis += (net->node[i][l] - targetpos[l]) * (net->node[i][l] - targetpos[l]);
                    }
                    if (dis < mindis) {
                        mindis = dis;
                        sg_node[1] = i;
                    }
                }
            }
        }
    }

    if(mindis < 1.0*1.0){
    } 
    else{//unknown
        flag = 1;
    }
    return flag; 
}