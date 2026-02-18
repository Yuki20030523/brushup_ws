#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <cmath>
#include <math.h>
#include <vector>
#include "cae.h"

extern "C" {
    #include "pca.h"
};

double uni_rnd() 
{
    return ((double)rand()+1.0)/((double)RAND_MAX+2.0);
}

double **malloc2d_double_array(int x, int y)
{
	double **a;
	int i;
	a = (double **)malloc(sizeof(double *)*(x+1));
	a[0] = (double *)malloc(sizeof(double)*(y+1)*(x+1));
	for(i=1;i<(x+1);i++) a[i] = a[0] + i*(y+1);
	memset(a[0], 0,sizeof(*a[0]));
	return a;
}

//2次元配列の初期化
int **malloc2d_int_array(int x, int y)
{
	int **a;
	int i;
	a = (int **)malloc(sizeof(int *)*(x+1));
	a[0] = (int *)malloc(sizeof(int)*(y+1)*(x+1));
	for(i=1;i<(x+1);i++) a[i] = a[0] + i*(y+1);
	memset(a[0], 0,sizeof(*a[0]));
	return a;
}

float Q_rsqrt( float number )
{
    long i;
    float x2, y;
    const float threehalfs = 1.5F;

    x2 = number * 0.5F;
    y  = number;
    i  = * ( long * ) &y;                       // evil floating point bit level hacking
    i  = 0x5f3759df - ( i >> 1 );               // what the fuck? 
    y  = * ( float * ) &i;
    y  = y * ( threehalfs - ( x2 * y * y ) );   // 1st iteration
//	y  = y * ( threehalfs - ( x2 * y * y ) ); // 2nd iteration, this can be removed

    return y;
}

void bubble_sort_ang(double array[], const int vct)
{
    int i,j;
    double temp;
    
    for(i=0;i<vct-1;i++){
        for(j=vct-1;j>i;j--){
            if(array[j] < array[j-1]){
                temp = array[j];
                array[j] = array[j-1];
                array[j-1] = temp;
            }
        }
    }
}

int judge_contour(double vx[], double vy[], double ang[], double pos[], int vct)
{
    int i;
    double sx, sy;
    double ta;
    
    sx = pos[0], sy = pos[1];
    for(i=0;i<vct;i++){
        ta = atan2((double)(vy[i]-sy), (double)(vx[i]-sx));
        ang[i] = (ta/M_PI)*180.0;
        if(ang[i] < 0)
            ang[i] = 360.0 - fabs(ang[i]);
    }
    
    bubble_sort_ang(ang, vct);
    
    double judge = fabs(360 - ang[vct-1] + ang[0]);
    
    if(judge >= 135.0){
        return  1;
    }
    for(int k=0;k<vct-1;k++){
        judge = fabs(ang[k+1] - ang[k]);
        if(judge >= 135.0){
            return 1;
        }
    }
    
    return 0;
}

/**
 * Calculates the CIM between two vectors.
 * 
 * @param v1 Pointer to the first vector.
 * @param v2 Pointer to the second vector.
 * @param sigma The standard deviation used in the CIM calculation.
 * @return The CIM value between the two vectors.
 */
double calculate_cim(double *v1, double *v2, double sigma)
{
    double c[DIM];
    double mean_c = 0.0;

    for(int i=0;i<DIM;i++){
        c[i] = (float)exp(-(v1[i]-v2[i])*(v1[i]-v2[i])/(2.0*sigma*sigma));
        mean_c += c[i];
    }

    return (double)sqrt(1.0- mean_c/(double)DIM);
}


/**
 * @brief Calculates the Euclidean distance between two vectors.
 * 
 * @param v1 Pointer to the first vector.
 * @param v2 Pointer to the second vector.
 * @return The Euclidean distance between the two vectors.
 */
double calculate_euclid_dis(double *v1, double *v2, int dim)
{
    double dis = 0.0;

    for(int i=0;i<dim;i++){
        dis += (v1[i]-v2[i])*(v1[i]-v2[i]);
    }

    return dis;
    // return sqrt(dis);
}


/**
 * @brief Deletes a node from the cae structure. 
 * 
 * This function removes a node from the cae structure and updates the edges and other properties accordingly.
 * 
 * @param layer Pointer to the cae structure.
 * @param del_num The index of the node to be deleted.
 */
int node_delete(struct ml_atc *layer, int del_num)
{
    struct cae *net = layer->net;
    int l;
    int last_num = net->node_num-1;
	static int del_list[MAX_CAE_NODES];
	int del_ct = 0;

    if(layer->parent != NULL){
        struct cae* parent_net = layer->parent->net;
        int parent_id = parent_net->parent_no[del_num];
        int last_parent_id = parent_net->parent_no[last_num];
        parent_net->parent_no[del_num] = last_parent_id;
        parent_net->parent_no[last_num] = -1;

        for(int i=0;i<parent_net->child_count[parent_id];i++){
           if(parent_net->child_node[parent_id][i] == del_num){
                for(int j=i;j<parent_net->child_count[parent_id]-1;j++){
                    parent_net->child_node[parent_id][j] = parent_net->child_node[parent_id][j+1];
                }
                parent_net->child_count[parent_id]--;
                break;
            }               
        }
        for(int i=0;i<parent_net->child_count[last_parent_id];i++){
            if(parent_net->child_node[last_parent_id][i] == last_num){
                for(int j=i;j<parent_net->child_count[last_parent_id]-1;j++){
                    parent_net->child_node[last_parent_id][j] = parent_net->child_node[last_parent_id][j+1];
                }
                parent_net->child_node[last_parent_id][parent_net->child_count[last_parent_id] - 1] = del_num;

                break;
            }
        }

    }


    for(int i=0;i<DIM;i++){
        net->node[del_num][i] = net->node[last_num][i];
        net->node[last_num][i] = 0.0;
        net->normal_vec[del_num][i] = net->normal_vec[last_num][i];
        net->normal_vec[last_num][i] = 0.0;
    }
    
	for(int l=0;l<net->edge_ct[del_num];l++){
        if(net->edge_ct[del_num] == 0){
            printf("edge_ct is 0\n");
        }
		int i=net->edge_set[del_num][l];
        // 削除されるエッジがpedgeだった場合、相手側のカウントを減らす
        if (net->pedge_set[del_num][l] != -1) {
            net->pedge_ct[i]--;
        }
        // 削除されるエッジがpassedgeだった場合、相手側のカウントを減らす
        if (net->passedge_set[del_num][l] != -1) {
            net->passedge_ct[i]--;
        }
		int flag = 1;
		for(int k=0;k<net->edge_ct[i]-1;k++){
			if(net->edge_set[i][k] == del_num){
				flag = 0;
			}
			if(flag == 0){
				net->edge_set[i][k] = net->edge_set[i][k+1];
				net->nedge_set[i][k] = net->nedge_set[i][k+1];
				net->pedge_set[i][k] = net->pedge_set[i][k+1];
                net->passedge_set[i][k] = net->passedge_set[i][k+1];

				net->age_set[i][k] = net->age_set[i][k+1];
			}
		}
		
		net->edge_ct[i]--;
    
		if(net->edge_ct[i] == 0){
			del_list[del_ct] = i;
            del_ct++;
		}
	}

	for(int l=0;l<net->edge_ct[last_num];l++){
		int i=net->edge_set[last_num][l];
		
		net->edge_set[del_num][l] = i;
		net->nedge_set[del_num][l] = net->nedge_set[last_num][l];
		net->pedge_set[del_num][l] = net->pedge_set[last_num][l];
        net->passedge_set[del_num][l] = net->passedge_set[last_num][l];
		net->age_set[del_num][l] = net->age_set[last_num][l];
		for(int m=0;m<net->edge_ct[i];m++){
			if(net->edge_set[i][m] == last_num){
				net->edge_set[i][m] = del_num;
				net->age_set[i][m] = net->age_set[last_num][l];

				if(net->nedge_set[i][m] == last_num){
					net->nedge_set[i][m] = del_num;
				}else{
					net->nedge_set[i][m] = -1;
				}

				if(net->pedge_set[i][m] == last_num){
					net->pedge_set[i][m] = del_num;
				}else{
					net->pedge_set[i][m] = -1;
				}

                if(net->passedge_set[i][m] == last_num){
                    net->passedge_set[i][m] = del_num;
                }else{
                    net->passedge_set[i][m] = -1;
                }

				break;
			}
		}
	}

	net->contour[del_num] = net->contour[last_num];
    net->contour[last_num] = 0;
    
    net->edge_ct[del_num] = net->edge_ct[last_num];
    net->edge_ct[last_num] = 0;

    net->pedge_ct[del_num] = net->pedge_ct[last_num];
    net->pedge_ct[last_num] = 0;

    net->passedge_ct[del_num] = net->passedge_ct[last_num];
    net->passedge_ct[last_num] = 0;

    net->winning_count[del_num] = net->winning_count[last_num];
    net->winning_count[last_num] = 0;

    net->through_property[del_num] = net->through_property[last_num];
    net->through_property[last_num] = 0;

    net->pass_property[del_num] = net->pass_property[last_num];
    net->pass_property[last_num] = 0;
    
    for(l=0;l<NOP;l++){
        net->cluster_label[l][del_num] = net->cluster_label[l][last_num];
        net->cluster_label[l][last_num] = 0;
    }
        
    net->node_num--;

	// for(int i=del_ct - 1;i>=0;i--){
	// 	node_delete(net, del_list[i]);
	// }

    return del_ct + 1;

}

void detection_sensorArea(struct cae *net, double **pointcloud_data, int data_size, double robot_position[], double yaw){

    double c_n = cos(yaw * (M_PI / 180));
    double s_n = sin(yaw * (M_PI / 180));

    int y_min, y_max;
    int x_min, x_max;

    net->sensor_limit[0][0] = 1000; //x_min
    net->sensor_limit[1][0] = 1000; //y_min
    // net->sensor_limit[2][0] = 1000; //z_min

    net->sensor_limit[0][1] = -1000; //x_max
    net->sensor_limit[1][1] = -1000; //y_max
    // net->sensor_limit[2][1] = -1000; //z_max

    for(int i=0; i<data_size; i++){
        double r_x = (pointcloud_data[i][0] - robot_position[0])*c_n + (pointcloud_data[i][1] - robot_position[1])*s_n;
        double r_y = (pointcloud_data[i][1] - robot_position[1])*c_n + (robot_position[0] - pointcloud_data[i][0])*s_n;
        double r_z = pointcloud_data[i][2] - robot_position[2];
        
        if(r_x < net->sensor_limit[0][0] && r_y < ROBOT_WIDTH/2 && r_y > -ROBOT_WIDTH/2 && r_z < 0.05){
            net->sensor_limit[0][0] = r_x;
            x_min = i;
        }
        if(r_y < net->sensor_limit[1][0]){
            net->sensor_limit[1][0] = r_y;
            y_min = i;
        }
        // if(r_z < net->sensor_limit[2]){
        //     net->sensor_limit[2] = r_z;
        // }

        if(r_x > net->sensor_limit[0][1]){
            net->sensor_limit[0][1] = r_x;
            x_max = i;
        }
        if(r_y > net->sensor_limit[1][1]){
            net->sensor_limit[1][1] = r_y;
            y_max = i;
        }
        // if(r_z > net->sensor_limit[2]){
        //     net->sensor_limit[2] = r_z;
        // }
    }

    printf("sensor_limit_Xmin:%f\n",net->sensor_limit[0][0]);
    printf("sensor_limit_Ymin:%f\n",net->sensor_limit[1][0]);
    printf("sensor_limit_Xmax:%f\n",net->sensor_limit[0][1]);
    printf("sensor_limit_Ymax:%f\n",net->sensor_limit[1][1]);

}


void detection_freeArea(struct cae *net, double** pointcloud_data, int data_size, double robot_position[], double yaw)
{
    double thv_theta = M_PI/6.0; //方位角閾値
    double thv_phy = M_PI/36.0; //仰角閾値
    double c_n = cos(yaw * (M_PI / 180));
    double s_n = sin(yaw * (M_PI / 180));
    int div_ct = 6; //方位角分割数（取得する近接点の数）
    int proximal_point[div_ct];
    double proximal_position[div_ct][3];
    double min_dis[div_ct];

    for(int i=0; i<MAX_CAE_NODES; i++){ //initialize
        net->freeArea_property[i] = 0;
    }
    
    for(int i=0; i<div_ct; i++){ //initialize
        proximal_point[i] = -1;
        proximal_position[i][0] = -100;
        min_dis[i] = 1000;
    }

    double div_theta[div_ct];
    for(int i=0; i<data_size; i++){

        double r_x = (pointcloud_data[i][0] - robot_position[0])*c_n + (pointcloud_data[i][1] - robot_position[1])*s_n;
        double r_y = (robot_position[0] - pointcloud_data[i][0])*s_n + (pointcloud_data[i][1] - robot_position[1])*c_n;
        double r_z = pointcloud_data[i][2] - robot_position[2];
        double r_theta = atan2(r_x, r_y);
        double r_phy = atan2(r_z, sqrt(r_x*r_x + r_y*r_y));
        double dis = calculate_euclid_dis(pointcloud_data[i], robot_position, 2);

        
        if(r_x > net->sensor_limit[0][0] && r_phy > thv_phy){  
        // if(r_x > START_PER && r_phy > thv_phy){
            for(int j=1; j<div_ct+1; j++){
                if(r_theta < (M_PI*(double)j/(double)div_ct) && r_theta > (M_PI*(double)(j - 1)/(double)div_ct) && dis < min_dis[j-1]) {
                    min_dis[j-1] = dis;
                    proximal_point[j-1] = i;
                    div_theta[j-1] = r_theta;
                    break;
                }
            }
        }

    }
    


    for(int k=0; k<div_ct; k++){
        if(proximal_point[k] == -1){
            continue;
        }

        // printf("proximal_point[%d]:%d\n",k ,proximal_point[k]);
        // printf("proximal_x[%d]:%f\n",k ,pointcloud_data[proximal_point[k]][0]);
        // printf("proximal_y[%d]:%f\n",k ,pointcloud_data[proximal_point[k]][1]);
        // printf("div_theta[%d]:%f\n",k ,div_theta[k]);

        for(int l=0; l<2; l++){
            double dis_2d = calculate_euclid_dis(pointcloud_data[proximal_point[k]], robot_position, 2);
            proximal_position[k][l] = (pointcloud_data[proximal_point[k]][l] - robot_position[l])/sqrt(dis_2d);
            // proximal_position[k][l] = (pointcloud_data[proximal_point[k]][l] - robot_position[l])/sqrt(min_dis[k]);
            // printf("proximal_position[%d][%d]:%f\n",k,l,proximal_position[k][l]);
        }
    }

    
    // double rot_node[net->node_num][2];
    std::vector<std::vector<double>> rot_node(net->node_num, std::vector<double>(2));
    for(int i=0; i<net->node_num; i++){
        int freeArea_flag = 0;
        rot_node[i][0] = (net->node[i][0] - robot_position[0])*c_n + (net->node[i][1] - robot_position[1])*s_n;
        rot_node[i][1] = (robot_position[0] - net->node[i][0])*s_n + (net->node[i][1] - robot_position[1])*c_n;

        
        if(rot_node[i][0] > net->sensor_limit[0][0]){
        // if(rot_node[i][0] > START_PER){
            for(int j=0; j<div_ct; j++){
                if(proximal_position[j][0] == -100 || proximal_point[j] == -1){
                    continue;
                }
 
                double inner_product = 0;
                for(int k=0; k<2; k++){
                    inner_product += proximal_position[j][k] * (pointcloud_data[proximal_point[j]][k] - net->node[i][k]);
                }
     

                if(inner_product > 0){

                }
                else if(inner_product <= 0){
                    freeArea_flag = 1;
                    break;
                }

            }
        }
        else{
            freeArea_flag = 1;
        }

        if(freeArea_flag == 0){
            net->freeArea_node[net->freeArea_ct] = i;
            net->freeArea_property[i] = 1;
            net->freeArea_ct++;
        }

    }

}


void compare_pointcloud_node(struct cae* net, double** pointcloud, int data_size, double robot_position[], double yaw){

    double c_n = cos(yaw * (M_PI / 180));
    double s_n = sin(yaw * (M_PI / 180));
    float limit_x;
    float limit_y;
    double dis_thv = 0.25;
    
    for(int i=0; i<net->freeArea_ct; i++){

        if(net->freeArea_node[i] == -1){
            continue;
        }

        int delete_flag = 0;

        limit_x = (net->node[net->freeArea_node[i]][0] - robot_position[0])*c_n + (net->node[net->freeArea_node[i]][1] - robot_position[1])*s_n;
        limit_y = (robot_position[0] - net->node[net->freeArea_node[i]][0])*s_n + (net->node[net->freeArea_node[i]][1] - robot_position[1])*c_n;

        
        if(limit_x < net->sensor_limit[0][1] && limit_x > net->sensor_limit[0][0] && limit_y < net->sensor_limit[1][1] && limit_y > net->sensor_limit[1][0]){
        // if(limit_x > net->sensor_limit[0][0]){
        // if(limit_x > START_PER){
            for(int j=0; j<data_size; j++){

                double dis = sqrt(calculate_euclid_dis(pointcloud[j], net->node[net->freeArea_node[i]], DIM));

                if(dis < dis_thv){
                    delete_flag = 1;
                    break;
                }
            }
        }
        else{
            delete_flag = 1;
        }
        
        
        if(delete_flag == 0 && net->pass_property[net->freeArea_node[i]] == 0){
            net->delete_list[net->delete_ct] = net->freeArea_node[i];
            net->delete_ct++;
        }
    }

}



/**
 * @brief Initializes a cae structure with the given threshold value.
 * 
 * This function allocates memory for the cae structure and its associated arrays.
 * It sets the initial values for various parameters and arrays.
 * 
 * @param V_thres The threshold value for the cae structure.
 * @return A pointer to the initialized cae structure.
 */
struct cae* initialize_cae(double V_thres)
{
	int i, j;
	struct cae* net = NULL;
	if (net == NULL)
		net = (struct cae*)malloc(sizeof(struct cae));

	net->node = malloc2d_double_array(MAX_CAE_NODES, DIM);
    net->normal_vec = malloc2d_double_array(MAX_CAE_NODES, DIM);
    net->winning_count = (int*)malloc(sizeof(int)*MAX_CAE_NODES);
	net->edge_ct = (int*)malloc(sizeof(int) * MAX_CAE_NODES);
    net->pedge_ct = (int*)malloc(sizeof(int) * MAX_CAE_NODES);
    net->passedge_ct = (int*)malloc(sizeof(int) * MAX_CAE_NODES);
    

    net->edge_set = malloc2d_int_array(MAX_CAE_NODES, 20);
	net->nedge_set = malloc2d_int_array(MAX_CAE_NODES, 20);
	net->pedge_set = malloc2d_int_array(MAX_CAE_NODES, 20);
    net->passedge_set = malloc2d_int_array(MAX_CAE_NODES, 20);

	net->age_set = malloc2d_int_array(MAX_CAE_NODES, 20);

    net->parent_no = (int*)malloc(sizeof(int)*MAX_CAE_NODES);
    net->child_node = malloc2d_int_array(MAX_CAE_NODES, 1000);
    net->child_count = (int*)malloc(sizeof(int) * MAX_CAE_NODES);
    // net->div_mat_= malloc2d_double_array(MAX_CAE_NODES, MAX_CAE_NODES);

	for (i = 0; i < MAX_CAE_NODES; i++) {
        net->winning_count[i] = 1;
        net->delete_list[i] = -1;
        net->freeArea_node[i] = -1;
		net->edge_ct[i] = 0;
        net->pedge_ct[i] = 0;
        net->passedge_ct[i] = 0;
        net->age_set[i][0] = 0;
        net->parent_no[i] = -1;
        net->child_count[i] = 0;
        net->through_property[i] = -1;
        net->pass_property[i] = -1;
        net->unsafe_proximity_dist[i] = 10000000;
	}

    net->node_num=0;
    net->V_thres_= V_thres;
    net->sigma=1.0;
    net->n_init_data_=200;
    net->n_active_nodes_=-1;
    net->div_threshold_=1.0e-6;
    net->div_lambda_=-1;
    net->lifetime_d_edge_=0;
    net->n_deleted_edge_=0;
    net->delete_ct = 0;
    net->freeArea_ct = 0;

    net->nthv = 0.998;
	return net;
}

int qssort_compare_double(const void* a, const void* b) {
    return (*(double*)a - *(double*)b);
}

int qssort_compare_int(const void* a, const void* b) {
    return (*(int*)a - *(int*)b);
}

/**
 * @brief Adds a node to the given cae network.
 * 
 * This function adds a node to the cae network by copying the values from the given array `v` to the `node` array of the network.
 * It also initializes the `winning_count` of the new node to 0.
 * 
 * @param net Pointer to the cae network structure.
 * @param v Pointer to the array containing the values to be copied to the new node.
 */
void add_node(struct cae *net, double *v){

    int i;
    for(i=0;i<DIM;i++){
        net->node[net->node_num][i] = v[i];
    }
    net->winning_count[net->node_num] = 1;
    net->node_num++;
}

void topological_feature_extraction(struct cae*net, int s1, int s2, int ect, int learn_flag){
    double vx_s1[100],vy_s1[100], vz_s1[100];
    double pos_s1[3];
    int ct_s1=0;
    int cct_s1=0;
    double vx_s2[100],vy_s2[100];
    double pos_s2[2];
    int ct_s2=0;
    int cct_s2=0;
    double ang[100];

    const double c1 = cos(MAXANGLE*M_PI/180.0);
    if (fabs(net->normal_vec[s1][2]) > c1) {
        net->through_property[s1] = 1;

        // ===== ここから pass_property の更新処理 =====

        // 基準: through_property == 0 のノードからのユークリッド距離
        net->pass_property[s1] = 1; // 初期値は安全とする
        {
            // BFSで最も近い走行不可ノードを探し、距離で判定
            std::vector<int> queue;
            queue.push_back(s1);
            std::vector<bool> visited(net->node_num, false);
            visited[s1] = true;
            int head = 0;
            int searched_node_count = 0;
            bool unsafe_found = false;
            
            // 環境変数からthv_passを読み込む
            double thv_pass = ROBOT_WIDTH / 2.0; // デフォルト値
            const char* thv_pass_env_str = getenv("CAE_THV_PASS");
            if (thv_pass_env_str != NULL) {
                thv_pass = atof(thv_pass_env_str);
            }
            int max_search_nodes = 50;  // 最大探索ノード数．0にすれば通過可能性を無効化．

            while(head < queue.size() && searched_node_count < max_search_nodes){
                int u = queue[head++];
                searched_node_count++;

                for(int i = 0; i < net->edge_ct[u]; ++i){
                    int v = net->edge_set[u][i];
                    if(!visited[v]){
                        visited[v] = true;
                        
                        // 走行不可(through_property==0)のノードを見つける
                        if(net->through_property[v] == 0 && net->pedge_ct[v] > 0){
                            double dis = calculate_euclid_dis(net->node[s1], net->node[v], 2);
                            if(dis < thv_pass){
                                net->pass_property[s1] = 0; // 危険と判定
                            }
                            unsafe_found = true;
                            break; // 最も近いものを見つけたら探索終了
                        }
                        queue.push_back(v);
                    }
                }
                if(unsafe_found) break;
            }
        }
        // ===== ここまで =====

    }else{
        net->through_property[s1] = 0;
        net->pass_property[s1] = 0;
    }

    // 危険範囲の更新処理
    if(net->pass_property[s1] == 1){
        // unsafe_proximity_dist の決定 ---
        // 基準: pass_property == 0 のノードからのホップ数
        net->unsafe_proximity_dist[s1] = 10000000; // INFで初期化
        
        // BFSで最も近い危険ノード(pass_property==0)を探す
        std::vector<int> queue;
        queue.push_back(s1);
        std::vector<bool> visited(net->node_num, false);
        visited[s1] = true;
        std::vector<int> distance(net->node_num, 0);
        int head = 0;
        int searched_node_count = 0;
        bool unsafe_found = false;
        int max_search_nodes = 50; // 最大探索ノード数．0にすれば危険範囲を無効化．

        while(head < queue.size() && searched_node_count < max_search_nodes){
            int u = queue[head++];
            searched_node_count++;

            for(int i = 0; i < net->edge_ct[u]; ++i){
                int v = net->edge_set[u][i];
                if(!visited[v]){
                    visited[v] = true;
                    distance[v] = distance[u] + 1;

                    // 危険(pass_property==0)なノードを見つける
                    if(net->pass_property[v] == 0 && net->passedge_ct[v] > 0){
                        net->unsafe_proximity_dist[s1] = distance[v];
                        unsafe_found = true;
                        break; // 最も近いものを見つけたら探索終了
                    }
                    queue.push_back(v);
                }
            }
            if(unsafe_found) break;
        }
        
    }else{
        net->unsafe_proximity_dist[s1] = 0; // 危険ノードが見つからなかった場合はINF
    }

    for(int l1=0;l1<net->edge_ct[s1];l1++){
        if(net->edge_set[s1][l1] == s2){
            bool old_pedge_valid = (net->pedge_set[s1][l1] != -1);
            if(net->through_property[s1] == net->through_property[s2]){
                net->pedge_set[s1][l1] = s2;
                if (!old_pedge_valid) net->pedge_ct[s1]++;
            }else{
                net->pedge_set[s1][l1] = -1;
                if (old_pedge_valid) net->pedge_ct[s1]--;
            }
            bool old_passedge_valid = (net->passedge_set[s1][l1] != -1);
            if(net->pass_property[s1] == net->pass_property[s2]){
                net->passedge_set[s1][l1] = s2;
                if (!old_passedge_valid) net->passedge_ct[s1]++;
            }else{
                net->passedge_set[s1][l1] = -1;
                if (old_passedge_valid) net->passedge_ct[s1]--;
            }
            break;
        }
    }
    for(int l2=0;l2<net->edge_ct[s2];l2++){
        if(net->edge_set[s2][l2] == s1){
            bool old_pedge_valid = (net->pedge_set[s2][l2] != -1);
            if(net->through_property[s1] == net->through_property[s2]){
                net->pedge_set[s2][l2] = s1;
                if (!old_pedge_valid) net->pedge_ct[s2]++;
            }else{
                net->pedge_set[s2][l2] = -1;
                if (old_pedge_valid) net->pedge_ct[s2]--;
            }
            bool old_passedge_valid = (net->passedge_set[s2][l2] != -1);
            if(net->pass_property[s1] == net->pass_property[s2]){
                net->passedge_set[s2][l2] = s1;
                if (!old_passedge_valid) net->passedge_ct[s2]++;
            }else{
                net->passedge_set[s2][l2] = -1;
                if (old_passedge_valid) net->passedge_ct[s2]--;
            }
            break;
        }
    }


    if(ect <= 2){
        pos_s1[0] = net->node[s1][0];
        pos_s1[1] = net->node[s1][1];
        pos_s1[2] = net->node[s1][2];
    }else{
        pos_s1[0] = net->node[s1][0];
        pos_s1[1] = net->node[s1][1];
        pos_s1[2] = net->node[s1][2];
        // pos_s1[0] = net->node[s1][0]*sup_vec[0] + net->node[s1][1]*sup_vec[1] + net->node[s1][2]*sup_vec[2];
        // pos_s1[1] = net->node[s1][0]*sup_vec[3] + net->node[s1][1]*sup_vec[4] + net->node[s1][2]*sup_vec[5];
    }
    pos_s2[0] = net->node[s2][0];
    pos_s2[1] = net->node[s2][1];
    
    for(int l1=0;l1<net->edge_ct[s1];l1++){
        int i=net->edge_set[s1][l1];
        if(net->pedge_set[s1][l1] != -1){
            if(net->through_property[s1] != net->through_property[i]){
                net->pedge_set[s1][l1] = -1;
                for(int l2=0;l2<net->edge_ct[i];l2++){
                    if(net->edge_set[i][l2] == s1){
                        net->pedge_set[i][l2] = -1;
                        break;
                    }
                }
            }
            // else{
            //     if(ect <= 2){
            //         vx_s1[ct_s1] = net->node[i][0];
            //         vy_s1[ct_s1] = net->node[i][1];
            //         vz_s1[ct_s1] = net->node[i][2];
            //     }else{
            //         vx_s1[ct_s1] = net->node[i][0];
            //         vy_s1[ct_s1] = net->node[i][1];
            //         vz_s1[ct_s1] = net->node[i][2];
            //         // vx_s1[ct_s1] = net->node[i][0]*sup_vec[0] + net->node[i][1]*sup_vec[1] + net->node[i][2]*sup_vec[2];
            //         // vy_s1[ct_s1] = net->node[i][0]*sup_vec[3] + net->node[i][1]*sup_vec[4] + net->node[i][2]*sup_vec[5];
            //     }
            //     if(net->contour[i] == 0)
            //         cct_s1++;
            //     ct_s1++;
            // }
        }
        if(net->passedge_set[s1][l1] != -1){
            if(net->pass_property[s1] != net->pass_property[i]){
                net->passedge_set[s1][l1] = -1;
                for(int l2=0;l2<net->edge_ct[i];l2++){
                    if(net->edge_set[i][l2] == s1){
                        net->passedge_set[i][l2] = -1;
                        break;
                    }
                }
            }else{
                if(ect <= 2){
                    vx_s1[ct_s1] = net->node[i][0];
                    vy_s1[ct_s1] = net->node[i][1];
                    vz_s1[ct_s1] = net->node[i][2];
                }else{
                    vx_s1[ct_s1] = net->node[i][0];
                    vy_s1[ct_s1] = net->node[i][1];
                    vz_s1[ct_s1] = net->node[i][2];
                    // vx_s1[ct_s1] = net->node[i][0]*sup_vec[0] + net->node[i][1]*sup_vec[1] + net->node[i][2]*sup_vec[2];
                    // vy_s1[ct_s1] = net->node[i][0]*sup_vec[3] + net->node[i][1]*sup_vec[4] + net->node[i][2]*sup_vec[5];
                }
                if(net->contour[i] == 0)
                    cct_s1++;
                ct_s1++;
            }
        }
    }

    for (int l1 = 0; l1 < net->edge_ct[s2]; l1++) {
        int i = net->edge_set[s2][l1];
        // if (net->pedge_set[s2][l1] != -1) {
        if (net->passedge_set[s2][l1] != -1) {
            vx_s2[ct_s2] = net->node[i][0];
            vy_s2[ct_s2] = net->node[i][1];
            if (net->contour[i] == 0)
                cct_s2++;
            ct_s2++;
        }
    }
    
    net->contour[s1] = judge_contour(vx_s1, vy_s1, ang, pos_s1, ct_s1);
    // net->contour[s2] = judge_contour(vx_s2, vy_s2, ang, pos_s2, ct_s2);
    // if(cct_s1 == ct_s1 && net->through_property[s1] == 0)
    if(cct_s1 == ct_s1 && net->pass_property[s1] == 0)
        net->contour[s1] = 0;
    // if(cct_s2 == ct_s2 && net->through_property[s2] == 0)   //1001
    //     net->contour[s2] = 0;
    
    net->degree[s1] = 0; // cost calculation
    net->degree[s1] = (1 - net->normal_vec[s1][2]) / (1 - cos(MAXANGLE * M_PI / 180.0));//
    //net->degree[k] = (acos(net->node[k][7]) * 180 / M_PI) / MAXANGLE ;
    if (net->degree[s1] > 1) {
        net->degree[s1] = 99.0;
    }
}

/**
 * Learns the CAE network.
 * 
 * This function updates the CAE network based on the input data vector.
 * It calculates the distances between the input vector and the nodes in the network,
 * and determines the winning and second-winning nodes.
 * If the winning node's distance exceeds a threshold, a new node is added to the network.
 * Otherwise, the winning node is updated and the edges and ages of the network are adjusted.
 * 
 * @param net Pointer to the CAE network structure.
 * @param v Pointer to the input data vector.
 */
void learn_cae_network(struct cae* net, double* v, int dnum, int layer_flag){
    int i,j;
    int s1, s2;
	double mindis, mindis2, * dis=NULL;
    dis = (double*)malloc(sizeof(double) * net->node_num);

    mindis = 0;
    
	// dis[0] = calculate_cim(net->node[0], v, net->sigma);
	// dis[1] = calculate_cim(net->node[1], v, net->sigma);
    dis[0] = calculate_euclid_dis(net->node[0], v, DIM);
	dis[1] = calculate_euclid_dis(net->node[1], v, DIM);
	
	if (dis[0] < dis[1]) {
		mindis = dis[0];
		s1 = 0;
		mindis2 = dis[1];
		s2 = 1;
	}
	else {
		mindis = dis[1];
		s1 = 1;
		mindis2 = dis[0];
		s2 = 0;
	}

    
	for (i = 2; i < net->node_num; i++) {
		// dis[i] = calculate_cim(net->node[i], v, net->sigma);
        dis[i] = calculate_euclid_dis(net->node[i], v, DIM);
		if (dis[i] < mindis) {
			mindis2 = mindis;
			s2 = s1;
			mindis = dis[i];
			s1 = i;
		}
		else if (dis[i] < mindis2) {
			mindis2 = dis[i];
			s2 = i;
		}
	}

 
    // for (i = 2; i < net->node_num; i++) {
	// 	// dis[i] = calculate_cim(net->node[i], v, net->sigma);
    //     if(fabs(v[0] - net->node[i][0]) < net->V_thres_ ){
    //         if(fabs(v[1] - net->node[i][1]) < net->V_thres_ ){
    //             if(fabs(v[2] - net->node[i][2]) < net->V_thres_ ){
    //                 dis[i] = calculate_euclid_dis(net->node[i], v, DIM);
	
    //                  if (dis[i] < mindis) {
    //                     mindis2 = mindis;
    //                     s2 = s1;
    //                     mindis = dis[i];
    //                     s1 = i;
    //                 }
    //                 else if (dis[i] < mindis2) {
    //                     mindis2 = dis[i];
    //                     s2 = i;
    //                 }
    //             }
    //         }
           
    //     }
	// }

    if(layer_flag == 1){
        net->parent_no[dnum] = s1;
	}
    
    if(net->V_thres_*net->V_thres_ < mindis){
        free(dis);
        if(net->node_num >= MAX_CAE_NODES){
            return;
        }
        add_node(net, v);
        // update_sigma(net);
    }else{
        static int age_list[MAX_CAE_NODES];
        static int age_list_sorted[MAX_CAE_NODES];
        static int edge_list[MAX_CAE_NODES];
        int age_list_count = 0;
        int ect=0;
        double s_ele[10000][3];
        double cog[3];
        double r;
        double dis1;
        double ev1[3];
        double sup_vec[6];
        
        net->winning_count[s1]++;
        for(int i=0;i<DIM;i++){
            // net->node[s1][i] += (v[i] - net->node[s1][i]) / (double)(10.0 * net->winning_count[s1]);
            net->node[s1][i] += (v[i] - net->node[s1][i]) / (double)(1.0 * net->winning_count[s1]);
        }

        for(int c=0;c<3;c++){
            cog[c] = net->node[s1][c];
            s_ele[ect][c] = net->node[s1][c];
        }
        ect = 1;
        for(int l1=0;l1<net->edge_ct[s1];l1++){
            int i = net->edge_set[s1][l1];
            net->age_set[s1][l1]++;
            for(int l2=0;l2<net->edge_ct[i];l2++){
                if(net->edge_set[i][l2] == s1){
                    net->age_set[i][l2]++;
                    break;
                }
            }

            age_list[age_list_count] = net->age_set[s1][l1];
            age_list_sorted[age_list_count] = net->age_set[s1][l1];
            edge_list[age_list_count] = i;
            age_list_count++;

            if(net->V_thres_*net->V_thres_ >= dis[i]){
                for(int j=0;j<DIM;j++){
                    // net->node[i][j] += (v[j] - net->node[i][j]) / (double)(100.0 * net->winning_count[i]);
                    net->node[i][j] += (v[j] - net->node[i][j]) / (double)(10.0 * net->winning_count[i]);
                }
            }

            for(int c=0;c<3;c++){
                s_ele[ect][c] = net->node[i][c];
                cog[c] += net->node[i][c];
            }
            ect++;
        }
        free(dis);
        if(net->V_thres_*net->V_thres_ >= mindis2){
            int edge_flag = 0;
            for(int j=0;j<net->edge_ct[s2];j++){
				if(net->edge_set[s2][j] == s1){
                    edge_flag = 1;
                    break;
                }
            }

            if(edge_flag == 0){
                net->edge_set[s1][net->edge_ct[s1]] = s2;
                net->edge_set[s2][net->edge_ct[s2]] = s1;
                net->age_set[s1][net->edge_ct[s1]] = 1;
		        net->age_set[s2][net->edge_ct[s2]] = 1;
                net->edge_ct[s1]++;
                net->edge_ct[s2]++;
                age_list[age_list_count] = 1;
                age_list_sorted[age_list_count] = 1;
                edge_list[age_list_count] = s2;
                age_list_count++;
                for(int j=0;j<DIM;j++){
                    // net->node[s2][j] += (v[j] - net->node[s2][j]) / (double)(100.0 * net->winning_count[s2]);
                    net->node[s2][j] += (v[j] - net->node[s2][j]) / (double)(10.0 * net->winning_count[s2]);
                }
                for(int c=0;c<3;c++){
                    s_ele[ect][c] = net->node[s2][c];
                    cog[c] += net->node[s2][c];
                }
                ect++;
            }
        
            double dis = 0.0;
            for(i=0;i<3;i++){
                dis += net->normal_vec[s1][i]*net->normal_vec[s2][i];
            }
            
            for(int l1=0;l1<net->edge_ct[s1];l1++){
                if(net->edge_set[s1][l1] == s2){
                    if(fabs(dis) > net->nthv){
                        net->nedge_set[s1][l1] = s2;
                    }else{
                        net->nedge_set[s1][l1] = -1;
                    }
                    break;
                }
            }
            for(int l2=0;l2<net->edge_ct[s2];l2++){
                if(net->edge_set[s2][l2] == s1){
                    if(fabs(dis) > net->nthv){
                        net->nedge_set[s2][l2] = s1;
                    }else{
                        net->nedge_set[s2][l2] = -1;
                    }
                    break;
                }
            }
        }
        
        if(ect > 2){
            for(j=0;j<3;j++)
                cog[j] /= (double)ect;

            r = pca(s_ele, cog, ect, ev1, sup_vec);

            if(ev1[1] < 0){
                for(j=0;j<3;j++)
                    ev1[j] *= -1.0;
            }

            dis1 = (double)Q_rsqrt((float)(ev1[0]*ev1[0] + ev1[1]*ev1[1] + ev1[2]*ev1[2]));
            for(j=0;j<3;j++){
                net->normal_vec[s1][j] = ev1[j]/dis1;
            }
        }else{
            for(j=0;j<3;j++){
                net->normal_vec[s1][j] = 0.0;
            }
        }
        
        qsort(age_list_sorted, DIM, sizeof(int), qssort_compare_int);
        int age_median;
        if (age_list_count % 2 == 0) {
           age_median =  (age_list_sorted[age_list_count/2-1] + age_list_sorted[age_list_count/2])/ 2;
        }else {
            age_median =  age_list_sorted[age_list_count/2];
        }

        int *q1_list = NULL;
        int q1_list_count = 0;
        int *q3_list = NULL;
        int q3_list_count = 0;
        q1_list = (int*)malloc(sizeof(int) * age_list_count);
        q3_list = (int*)malloc(sizeof(int) * age_list_count);

        for(int i=0;i<age_list_count;i++){
            if(age_list_sorted[i] < age_median){
                q1_list[q1_list_count] = age_list_sorted[i];
                q1_list_count++;
            }else if(age_list_sorted[i] > age_median){
                q3_list[q3_list_count] = age_list_sorted[i];
                q3_list_count++;
            }
        }

        if(q1_list_count !=0 && q3_list_count != 0){
            int q1;
            int q3;
            if (q1_list_count % 2 == 0) {
                q1 =  (q1_list[q1_list_count/2-1] + q1_list[q1_list_count/2])/ 2;
            }else {
                q1 =  q1_list[q1_list_count/2];
            }

            if (q3_list_count % 2 == 0) {
                q3 =  (q3_list[q3_list_count/2-1] + q3_list[q3_list_count/2])/ 2;
            }else {
                q3 =  q3_list[q3_list_count/2];
            }

            double omega_edge = (double)q3 + (1.0 * ((double)q3 - (double)q1));
            double ratio = (double)net->n_deleted_edge_ / (double)(net->n_deleted_edge_ + age_list_count);
            net->edge_deletion_threshold = net->lifetime_d_edge_ * ratio + omega_edge * (1.0 - ratio);

            int sum_delete_age = 0;
            for(int i=0;i<age_list_count;i++){
                if(age_list[i] > net->edge_deletion_threshold){
                    int flag = 1;
                    int j = edge_list[i];
                    for(int k=0;k<net->edge_ct[j]-1;k++){
                        if(net->edge_set[j][k] == s1){
                            flag = 0;
                        }
                        if(flag == 0){
                            net->edge_set[j][k] = net->edge_set[j][k+1];
                            net->nedge_set[j][k] = net->nedge_set[j][k+1];
                            net->pedge_set[j][k] = net->pedge_set[j][k+1];

                            net->age_set[j][k] = net->age_set[j][k+1];
                        }
                    }
                    flag = 1;
                    for(int k=0;k<net->edge_ct[s1]-1;k++){
                        if(net->edge_set[s1][k] == j){
                            flag = 0;
                        }
                        if(flag == 0){
                            net->edge_set[s1][k] = net->edge_set[s1][k+1];
                            net->nedge_set[s1][k] = net->nedge_set[s1][k+1];
                            net->pedge_set[s1][k] = net->pedge_set[s1][k+1];

                            net->age_set[s1][k] = net->age_set[s1][k+1];
                        }
                    }
                    net->edge_ct[s1]--;
                    net->edge_ct[edge_list[i]]--;

                    sum_delete_age += age_list[i];
                    net->n_deleted_edge_++;
                }
            }

            int numerator = net->n_deleted_edge_ * net->lifetime_d_edge_ + sum_delete_age;
            if (net->n_deleted_edge_ != 0) {
                net->lifetime_d_edge_ = numerator / net->n_deleted_edge_;
            } else {
                net->lifetime_d_edge_ = 0;
            }
        }
        free(q1_list);
        free(q3_list);
        
        topological_feature_extraction(net, s1, s2, ect, 0);
    }
}

void fix_parent(struct cae *parent_net, double *v, int update_id, const int winner[], int size){
    int parent_id = parent_net->parent_no[update_id];
    double mindis = calculate_euclid_dis(parent_net->node[parent_id], v, DIM);
    
    for(int i = 0; i < size; i++){
        if(winner[i] == -1 || winner[i] >= parent_net->node_num){ // ★変更){
            break;
        }
        double dis2 = calculate_euclid_dis(parent_net->node[winner[i]], v, DIM);
        if(mindis > dis2){
            parent_id = winner[i];
            mindis = dis2;
        }
    }

    // if(mindis > parent_net->V_thres_ * parent_net->V_thres_){
    //     add_node(parent_net, v);
    //     parent_id = parent_net->node_num - 1;
    // }

    if(parent_id != parent_net->parent_no[update_id]){
        for(int i = 0; i < parent_net->child_count[parent_net->parent_no[update_id]]; i++){
            if(parent_net->child_node[parent_net->parent_no[update_id]][i] == update_id){
                parent_net->child_count[parent_net->parent_no[update_id]]--;
                for(int j = i; j < parent_net->child_count[parent_net->parent_no[update_id]]; j++){
                    parent_net->child_node[parent_net->parent_no[update_id]][j] = parent_net->child_node[parent_net->parent_no[update_id]][j+1];
                }
                break;
            }
        }
        parent_net->parent_no[update_id] = parent_id;
        parent_net->child_node[parent_id][parent_net->child_count[parent_id]] = update_id;
        parent_net->child_count[parent_id]++;
    }
}


void fix_child(struct cae *net, double* v, int dnum, int updated_id){
    int parent_id = net->parent_no[dnum];
    double dis = calculate_euclid_dis(net->node[parent_id], v, DIM);
    double dis2 = calculate_euclid_dis(net->node[updated_id], v, DIM);
    if(dis > dis2){
        for(int i = 0; i < net->child_count[parent_id]; i++){
            if(net->child_node[parent_id][i] == dnum){
                net->child_count[parent_id]--;
                for(int j = i; j < net->child_count[parent_id]; j++){
                    net->child_node[parent_id][j] = net->child_node[parent_id][j+1];
                }
                break;
            }
        }
        net->parent_no[dnum] = updated_id;
        net->child_node[updated_id][net->child_count[updated_id]] = dnum;
        net->child_count[updated_id]++;
    }
}


void add_child(struct cae *net, int dnum, int updated_id){
    if(net->parent_no[dnum] == -1){
        net->parent_no[dnum] = updated_id;
        net->child_node[updated_id][net->child_count[updated_id]] = dnum;
        net->child_count[updated_id]++;
    } 
    // else if(net->parent_no[dnum] != updated_id){
    //     for(int i = 0; i < net->child_count[net->parent_no[dnum]]; i++){
    //         if(net->child_node[net->parent_no[dnum]][i] == dnum){
    //             net->child_count[net->parent_no[dnum]]--;
    //             for(int j = i; j < net->child_count[net->parent_no[dnum]]; j++){
    //                 net->child_node[net->parent_no[dnum]][j] = net->child_node[net->parent_no[dnum]][j+1];
    //             }
    //             break;
    //         }
    //     }
    //     net->parent_no[dnum] = updated_id;
    //     net->child_node[updated_id][net->child_count[updated_id]] = dnum;
    //     net->child_count[updated_id]++;
    // }
}

void sort_dis_list(int *indices, double *distances, int size) {
    for (int i = 0; i < size - 1; i++) {
        for (int j = i + 1; j < size; j++) {
            if (distances[i] > distances[j]) {

                double temp_dis = distances[i];
                distances[i] = distances[j];
                distances[j] = temp_dis;

                int temp_index = indices[i];
                indices[i] = indices[j];
                indices[j] = temp_index;
            }
        }
    }
}

void hierarchical_NNS2(struct ml_atc* top_layer, double* v, int k, int* winner, double* winner_dis) {
    struct ml_atc* current_layer = top_layer;
    struct cae* current_net = NULL;
    struct cae* upper_net = NULL;
    for (int i = top_layer->layer_num; i >= 0; i--) {
        // 最上層の処理
        if (i == top_layer->layer_num) {
            current_net = current_layer->net;
            
            for(int j = 0; j < k; j++) {
                winner[i * k + j] = -1;
                winner_dis[i * k + j] = std::numeric_limits<double>::max();
            }

            for (int j = 0; j < current_net->node_num; j++) {
                double dis = calculate_euclid_dis(current_net->node[j], v, DIM);
                // if (current_net->sum_V_thres_ * current_net->sum_V_thres_ < dis) {
                //     continue;
                // }
                for (int x = 0; x < k; x++) {
                    if (dis < winner_dis[i * k + x]) {
                        for (int y = k - 1; y > x; y--) {
                            winner_dis[i * k + y] = winner_dis[i * k + y - 1];
                            winner[i * k + y] = winner[i * k + y - 1];
                        }
                        winner_dis[i * k + x] = dis;
                        winner[i * k + x] = j;
                        break;
                    }
                }
            }
        } 
        // 他の層の処理
        else {
            upper_net = current_net;
            if (current_layer->child == NULL) {
                return;
            }
            current_layer = current_layer->child;
            current_net = current_layer->net;
            int k_t = 0;
            int temp_indices[k];
            double temp_distances[k];
            for (int j = 0; j < k; j++) {
                int index2 = winner[(i + 1) * k + j];
                if(index2 == -1) {
                    break;
                }
                for (int m = 0; m < upper_net->child_count[index2]; m++) {
                    int index = upper_net->child_node[index2][m];
                    double dis = calculate_euclid_dis(current_net->node[index], v, DIM);
                    // 探索範囲の制限
                    if (current_net->search_radius * current_net->search_radius < dis) {
                        continue;
                    }
                    temp_indices[k_t] = index;
                    temp_distances[k_t] = dis;
                    k_t++;
                }
            }
            if(k_t != 0){
                sort_dis_list(temp_indices, temp_distances, k_t);
            }

            // k個以内の近傍をwinnerとwinner_disに反映
            for (int t = 0; t < k_t; t++) {
                winner[i * k + t] = temp_indices[t];
                winner_dis[i * k + t] = temp_distances[t];
            }
            for(int t = k_t; t < k; t++){
                winner[i * k + t] = -1;
                winner_dis[i * k + t] = std::numeric_limits<double>::max();
            }
        }

    }
}

// 階層型ATC
void learn_mlatc_network(struct ml_atc* layer, double* v, int dnum, double** pointcloud_data, int data_size, double robot_position[], double yaw, int learn_flag){

    int i,j;
    int s1, s2;
    double dis_s1, dis_s2;
    double mindis, mindis2, dis;
    struct cae* net = layer->net;
    int layer_flag = layer->layer_num;

    static struct ml_atc* top_layer = layer;
    static int max_layers = top_layer->layer_num;
       
    const int k = 12; // 探索点数
    static int winner[MAX_LAYER * k];
    static double winner_dis[MAX_LAYER * k];

    if(learn_flag == 1 /* && net->edge_deletion_threshold < 1500*/){
        detection_sensorArea(net, pointcloud_data, data_size, robot_position, yaw);
    }


    if(layer_flag == 0){ 
        hierarchical_NNS2(top_layer, v, k, winner, winner_dis);
    }
    
    s1 = winner[layer_flag * k];
    s2 = winner[layer_flag * k + 1];
    
    dis_s1 = winner_dis[layer_flag * k];
    dis_s2 = winner_dis[layer_flag * k + 1];
    

    if(net->V_thres_*net->V_thres_ < dis_s1){
        if(net->node_num >= MAX_CAE_NODES){
            return;
        }

        int add_flag = 0;
        if(net->node_num > 100 && v[2] > 0.5 && v[2] < 0.65){
            double dis = calculate_euclid_dis(v, robot_position, 2);
            if(dis < 0.1*0.1){
                // livoxのケーブル検知を防ぐ
            }
            else{
                add_node(net, v);
                add_flag = 1;
            }
        }
        else{
            add_node(net, v);
            add_flag = 1;
        }

        // add_node(net, v);
        
        if(net->node_num == 2 && top_layer->parent != NULL){
            max_layers++;
            top_layer = top_layer->parent;
            add_node(top_layer->net, net->node[0]);
            add_child(top_layer->net, 0, 0);
            winner[(max_layers) * k] = 0;
            winner_dis[(max_layers)* k] = dis_s1;
            winner[(max_layers) * k + 1] = -1;
            winner_dis[(max_layers)* k + 1] = std::numeric_limits<double>::max();
        }

        if(layer_flag != 0 && add_flag == 1){
            add_child(net, dnum, net->node_num-1);
        }    
        if(layer_flag != max_layers && add_flag == 1){
            learn_mlatc_network(layer->parent, net->node[net->node_num-1], net->node_num-1, pointcloud_data, data_size, robot_position, yaw, 0);
        }

    }else{
        if (s1 < 0 || s1 >= net->node_num) { // s1が不正な値(-1など)または範囲外なら　// ★追加
            // printf("Winner node is invalid (%d). Skipping update.\n", s1);
            return; // この回の学習処理を中断して関数を抜ける
        }
        static int age_list[MAX_CAE_NODES];
        static int age_list_sorted[MAX_CAE_NODES];
        static int edge_list[MAX_CAE_NODES];
        // int age_list[MAX_CAE_NODES];
        // int age_list_sorted[MAX_CAE_NODES];
        // int edge_list[MAX_CAE_NODES];
        int age_list_count = 0;
        int ect=0;
        double s_ele[10000][3];
        double cog[3];
        double r;
        double dis1;
        double ev1[3];
        double sup_vec[6];
        
        net->winning_count[s1]++;
        for(int i=0;i<DIM;i++){
            // net->node[s1][i] += std::round((v[i] - net->node[s1][i]) / (double)(10.0 * net->winning_count[s1])*10000.0) / 10000.0;
            net->node[s1][i] += std::round((v[i] - net->node[s1][i]) / (double)(1.0 * net->winning_count[s1])*10000.0) / 10000.0;
        }
        

        if(layer_flag != 0){
            add_child(net, dnum, s1);            
        }
       
     
       for(int c=0;c<3;c++){
            cog[c] = net->node[s1][c];
            s_ele[ect][c] = net->node[s1][c];
        }
        ect = 1;

        int blind_flag = 0;
        if(net->edge_deletion_threshold < 1500){
            double c_n = cos(yaw * (M_PI / 180));
            double s_n = sin(yaw * (M_PI / 180));
            double blind_dis = (net->node[s1][0] - robot_position[0])*c_n + (net->node[s1][1] - robot_position[1])*s_n;
            if(blind_dis < net->sensor_limit[0][0] && blind_dis > 0){
                blind_flag = 1;
            }
        }

        for(int l1=0;l1<net->edge_ct[s1];l1++){
                int i = net->edge_set[s1][l1];
            // if(blind_flag == 0){
                net->age_set[s1][l1]++;
                for(int l2=0;l2<net->edge_ct[i];l2++){
                    if(net->edge_set[i][l2] == s1){
                        net->age_set[i][l2]++;
                        break;
                    }
                }

                age_list[age_list_count] = net->age_set[s1][l1];
                age_list_sorted[age_list_count] = net->age_set[s1][l1];
                edge_list[age_list_count] = i;
                age_list_count++;
            // }

            if(net->V_thres_*net->V_thres_ >= calculate_euclid_dis(net->node[i], v, DIM)){
                for(int j=0;j<DIM;j++){
                    // net->node[i][j] += std::round((v[j] - net->node[i][j]) / (double)(100.0 * net->winning_count[i])*10000.0)/10000.0;
                    net->node[i][j] += std::round((v[j] - net->node[i][j]) / (double)(10.0 * net->winning_count[i])*10000.0)/10000.0;
                }        
            }

            for(int c=0;c<3;c++){
                s_ele[ect][c] = net->node[i][c];
                cog[c] += net->node[i][c];
            }
            ect++;
        }

        if(net->V_thres_*net->V_thres_ >= dis_s2){
            if (s2 < 0 || s2 >= net->node_num) { // s2が不正な値(-1など)または範囲外なら　// ★追加
                // printf("Winner node s2 is invalid (%d). Skipping update.\n", s2);
                return; // この回の学習処理を中断して関数を抜ける
            }
            int edge_flag = 0;
            for(int j=0;j<net->edge_ct[s2];j++){
				if(net->edge_set[s2][j] == s1){
                    edge_flag = 1;
                    break;
                }
            }

            if(edge_flag == 0){
                net->edge_set[s1][net->edge_ct[s1]] = s2;
                net->edge_set[s2][net->edge_ct[s2]] = s1;
                net->age_set[s1][net->edge_ct[s1]] = 1;
		        net->age_set[s2][net->edge_ct[s2]] = 1;
                net->edge_ct[s1]++;
                net->edge_ct[s2]++;
                age_list[age_list_count] = 1;
                age_list_sorted[age_list_count] = 1;
                edge_list[age_list_count] = s2;
                age_list_count++;

                for(int j=0;j<DIM;j++){
                    // net->node[s2][j] += std::round((v[j] - net->node[s2][j]) / (double)(100.0 * net->winning_count[s2])*10000.0)/10000.0;
                    net->node[s2][j] += std::round((v[j] - net->node[s2][j]) / (double)(10.0 * net->winning_count[s2])*10000.0)/10000.0;
                }
                for(int c=0;c<3;c++){
                    s_ele[ect][c] = net->node[s2][c];
                    cog[c] += net->node[s2][c];
                }
                ect++;

            }
        
            double dis = 0.0;
            for(i=0;i<3;i++){
                dis += net->normal_vec[s1][i]*net->normal_vec[s2][i];
            }
            
            for(int l1=0;l1<net->edge_ct[s1];l1++){
                if(net->edge_set[s1][l1] == s2){
                    if(fabs(dis) > net->nthv){
                        net->nedge_set[s1][l1] = s2;
                    }else{
                        net->nedge_set[s1][l1] = -1;
                    }
                    break;
                }
            }
            for(int l2=0;l2<net->edge_ct[s2];l2++){
                if(net->edge_set[s2][l2] == s1){
                    if(fabs(dis) > net->nthv){
                        net->nedge_set[s2][l2] = s1;
                    }else{
                        net->nedge_set[s2][l2] = -1;
                    }
                    break;
                }
            }
        }

        if(ect > 2){
            for(j=0;j<3;j++)
                cog[j] /= (double)ect;

            r = pca(s_ele, cog, ect, ev1, sup_vec);

            if(ev1[1] < 0){
                for(j=0;j<3;j++)
                    ev1[j] *= -1.0;
            }

            dis1 = (double)Q_rsqrt((float)(ev1[0]*ev1[0] + ev1[1]*ev1[1] + ev1[2]*ev1[2]));
            for(j=0;j<3;j++){
                net->normal_vec[s1][j] = ev1[j]/dis1;
            }
        }else{
            for(j=0;j<3;j++){ 
                net->normal_vec[s1][j] = 0.0;
            }
        }

        qsort(age_list_sorted, DIM, sizeof(int), qssort_compare_int);
        //  std::sort(age_list_sorted, age_list_sorted + age_list_count);
       
        int age_median;
        if (age_list_count % 2 == 0) {
           age_median =  (age_list_sorted[age_list_count/2-1] + age_list_sorted[age_list_count/2])/ 2;
        }else {
            age_median =  age_list_sorted[age_list_count/2];
        }


        int *q1_list = NULL;
        int q1_list_count = 0;
        int *q3_list = NULL;
        int q3_list_count = 0;
        q1_list = (int*)malloc(sizeof(int) * age_list_count);
        q3_list = (int*)malloc(sizeof(int) * age_list_count);

        for(int i=0;i<age_list_count;i++){
            if(age_list_sorted[i] < age_median){
                q1_list[q1_list_count] = age_list_sorted[i];
                q1_list_count++;
            }else if(age_list_sorted[i] > age_median){
                q3_list[q3_list_count] = age_list_sorted[i];
                q3_list_count++;
            }
        }
        
        if(q1_list_count != 0 && q3_list_count != 0){ 
            int q1;
            int q3;
            if (q1_list_count % 2 == 0) {
                q1 =  (q1_list[q1_list_count/2-1] + q1_list[q1_list_count/2])/ 2;
            }else {
                q1 =  q1_list[q1_list_count/2];
            }

            if (q3_list_count % 2 == 0) {
                q3 =  (q3_list[q3_list_count/2-1] + q3_list[q3_list_count/2])/ 2;
            }else {
                q3 =  q3_list[q3_list_count/2];
            }

            double omega_edge = (double)q3 + (1.0 * ((double)q3 - (double)q1));
            double ratio = (double)net->n_deleted_edge_ / (double)(net->n_deleted_edge_ + age_list_count);
            net->edge_deletion_threshold = net->lifetime_d_edge_ * ratio + omega_edge * (1.0 - ratio);


            int sum_delete_age = 0;
            for(int i=0;i<age_list_count;i++){
                if(age_list[i] > net->edge_deletion_threshold){
                    
                    // int flag = 1;
                    // int j = edge_list[i];
                    // for(int k=0;k<net->edge_ct[j]-1;k++){
                    //     if(net->edge_set[j][k] == s1){
                    //         flag = 0;
                    //     }
                    //     if(flag == 0){
                    //         net->edge_set[j][k] = net->edge_set[j][k+1];
                    //         net->nedge_set[j][k] = net->nedge_set[j][k+1];
                    //         net->pedge_set[j][k] = net->pedge_set[j][k+1];
                    //         net->age_set[j][k] = net->age_set[j][k+1];
                    //     }
                    // }
                    // flag = 1;
                    // for(int k=0;k<net->edge_ct[s1]-1;k++){
                    //     if(net->edge_set[s1][k] == j){
                    //         flag = 0;
                    //     }
                    //     if(flag == 0){
                    //         net->edge_set[s1][k] = net->edge_set[s1][k+1];
                    //         net->nedge_set[s1][k] = net->nedge_set[s1][k+1];
                    //         net->pedge_set[s1][k] = net->pedge_set[s1][k+1];
                    //         net->age_set[s1][k] = net->age_set[s1][k+1];
                    //     }
                    // }
                    // net->edge_ct[s1]--;
                    // net->edge_ct[edge_list[i]]--;
                               
                    int j = edge_list[i];
                    bool was_pedge = false;
                    bool was_passedge = false;
                    for(int k=0; k<net->edge_ct[s1]; ++k){
                        if(net->edge_set[s1][k] == j){
                            if(net->pedge_set[s1][k] != -1) was_pedge = true;
                            if(net->passedge_set[s1][k] != -1) was_passedge = true;
                            break;
                        }
                    }

                    for(int k=0;k<net->edge_ct[j];k++){
                        if(net->edge_set[j][k] == s1){
                            for(int l=k;l<net->edge_ct[j]-1;l++){
                                net->edge_set[j][l] = net->edge_set[j][l+1];
                                net->nedge_set[j][l] = net->nedge_set[j][l+1];
                                net->pedge_set[j][l] = net->pedge_set[j][l+1];
                                net->passedge_set[j][l] = net->passedge_set[j][l+1];
                                net->age_set[j][l] = net->age_set[j][l+1];
                            }
                            net->edge_ct[j]--;
                            break;
                        }
                    }
                    for(int k=0;k<net->edge_ct[s1];k++){
                        if(net->edge_set[s1][k] == j){
                            for(int l=k;l<net->edge_ct[s1];l++){
                                net->edge_set[s1][l] = net->edge_set[s1][l+1];
                                net->nedge_set[s1][l] = net->nedge_set[s1][l+1];
                                net->pedge_set[s1][l] = net->pedge_set[s1][l+1];
                                net->passedge_set[s1][l] = net->passedge_set[s1][l+1];
                                net->age_set[s1][l] = net->age_set[s1][l+1];
                            }
                            net->edge_ct[s1]--;
                            break;
                        }
                    }
                    if (was_pedge) {
                        net->pedge_ct[s1]--;
                        net->pedge_ct[j]--;
                    }
                    if (was_passedge) {
                        net->passedge_ct[s1]--;
                        net->passedge_ct[j]--;
                    }
                    sum_delete_age += age_list[i];
                    net->n_deleted_edge_++;
                }
            }
            int numerator = net->n_deleted_edge_ * net->lifetime_d_edge_ + sum_delete_age;
            if (net->n_deleted_edge_ != 0) {
                net->lifetime_d_edge_ = numerator / net->n_deleted_edge_;
            } else {
                net->lifetime_d_edge_ = 0;
            }
        }

        free(q1_list);
        free(q3_list);

        //走行可能判定
        if(layer_flag == 0){
            if (s2 != -1 || s2 < net->node_num) { // ★変更
                topological_feature_extraction(net, s1, s2, ect, learn_flag); 
            }
        }

        if(layer_flag != max_layers){
            fix_parent(layer->parent->net, net->node[s1], s1, &winner[(layer_flag + 1) * k], k);
            for(int i = 0; i < net->edge_ct[s1]; i++){
                if(layer->parent->net->parent_no[s1] != layer->parent->net->parent_no[net->edge_set[s1][i]]){
                    fix_parent(layer->parent->net, net->node[net->edge_set[s1][i]], net->edge_set[s1][i], &winner[(layer_flag + 1) * k], k);
                }
            }
        }      
    }

    if(layer_flag == 0 && net->node_num > 2 && learn_flag == 2){

        for(int j=0; j<net->freeArea_ct; j++){ //initialize
            net->freeArea_node[j] = -1;
        }
        net->freeArea_ct = 0; //initialize
        
        detection_freeArea(net, pointcloud_data, data_size, robot_position, yaw);

        printf("freeArea_ct:%d\n",net->freeArea_ct);
        
        compare_pointcloud_node(net, pointcloud_data, data_size, robot_position, yaw);
        printf("freeArea_delete_ct:%d\n",net->delete_ct);

        int sum_free_del_ct = 0;
        int del_ct_once = 0;
        // if(rotate_flag == 0){
        if(net->delete_ct > 0){   
            for(int i=net->delete_ct-1;i>=0;i--){
                // printf("delete_list:%d\n",net->delete_list[i]);
                if(net->delete_list[i] != -1){
                    del_ct_once = node_delete(layer, net->delete_list[i]); //ノード削除
                    sum_free_del_ct += del_ct_once;
                }
            }
        }
        // }

        int sum_alone_del_ct = 0;
        del_ct_once = 0;
        

        for(int i=net->node_num-1;i>=0;i--){
            int c = net->cluster_label[POS][i];
		    int n = net->label_num[POS][c];
            if(net->edge_ct[i] == 0 // 孤立ノード
                /*|| (n > 100 && net->pedge_ct[i] == 0)*/){ // 走行不可能ノードのノイズ
                del_ct_once = node_delete(layer, i); 
                sum_alone_del_ct += del_ct_once;
            }
        }

        int all_delete_ct = sum_free_del_ct + sum_alone_del_ct;

        printf("Delete_ct:%d\n",all_delete_ct);

        for(int j=0; j<net->delete_ct; j++){ //initialize
            net->delete_list[j] = -1;
        }
        net->delete_ct = 0; //initialize
    }

}

/**
 * Clusters the CAE network.
 * 
 * This function assigns labels to nodes in the CAE network based on their connectivity.
 * It uses a clustering algorithm to group connected nodes together.
 * 
 * @param net Pointer to the CAE network structure.
 */
void topological_clustering(struct cae* net, int property)
{
	int i,j;
	int edge_info;
	int *check;
	int check_num = 0;
	int  cl_no = 0;
	int *queue;
	int queue_num = 0;
	check = (int*)malloc(sizeof(int)*net->node_num);
	queue = (int*)malloc(sizeof(int)*net->node_num);
	for(i=0;i<net->node_num;i++){
		check[i] = 0;
        net->label_num[property][i] = 0;
	}

	for(i=0;i<net->node_num;i++){
		if(check[i] == 0){
			queue[queue_num++] = i;
			check[i] = 1;
			net->cluster_label[property][i] = cl_no;
            net->label_num[property][cl_no]++;
			
			while(queue_num > 0){
				int n = queue[queue_num-1];
				queue_num--;
				for(int t=0;t<net->edge_ct[n];t++){
					j = net->edge_set[n][t];
					if(check[j] == 1) continue;
					if (property == POS){
						edge_info = 1;
					}else if (property == NOR){
						if(net->nedge_set[n][t] != -1){
							edge_info = 1;
						}else{
							edge_info = -1;
						}
					}else if (property == TRA){
						if(net->pedge_set[n][t] != -1){
							edge_info = 1;
						}else{
							edge_info = -1;
						}
					}else if (property == PASS){
                        if(net->passedge_set[n][t] != -1){
                            edge_info = 1;
                        }else{
                            edge_info = -1;
                        }
                    }

					if (edge_info == 1) {
						queue[queue_num++] = j;
						check[j] = 1;
						net->cluster_label[property][j] = cl_no;
                        net->label_num[property][cl_no]++;
					}
				}
			}
			cl_no++;
		}
	}
    net->cluster_num[property] = cl_no;
	free(queue);
	free(check);
}


/**
 * @brief Performs the main operation of the CAE network.
 * 
 * This function initializes the CAE network if necessary and then performs the learning and clustering steps.
 * 
 * @param net Pointer to the CAE network structure.
 * @param v Pointer to the input data.
 * @param dmax Maximum number of input data.
 */
void cae_main(struct cae* net, double** v, int dmax, int layer_flag)
{
    int t;
	const int Iteration_Num = 4000;
    if(net->node_num == 0){
        printf("Initialization Start:%d\n",net->n_init_data_);
        while(net->node_num < 2){
            while ((t = (int)((double)(dmax)*uni_rnd())) == dmax);
            add_node(net, v[t]);
        }
        // update_sigma(net);
        printf("Initialization End:%d\n",net->node_num);
    }

	for (int i1 = 0; i1 < Iteration_Num; i1++) {
        
        while ((t = (int)((double)(dmax)*uni_rnd())) == dmax); 
        learn_cae_network(net, v[t], t, layer_flag);
	}

    // cluster_cae_network(net);
}

void mlatc_main(struct ml_atc* layer, double** v, int dmax, double robot_position[], double yaw)
{
    int t;
	const int Iteration_Num = 4000;
    struct cae* net = layer->net;
    // if(net->node_num == 0){
    //     printf("Initialization Start:%d\n",net->n_init_data_);
    //     // while(net->node_num < 2){
    //         while ((t = (int)((double)(dmax)*uni_rnd())) == dmax);
    //         add_node(net, v[t]);
    //     // }
    //     // update_sigma(net);
    //     printf("Initialization End:%d\n",net->node_num);
    // }

	for (int i1 = 0; i1 < Iteration_Num; i1++) {
        while ((t = (int)((double)(dmax)*uni_rnd())) == dmax); 
        if(i1 == 0){
            learn_mlatc_network(layer, v[t], t, v, dmax, robot_position, yaw, 1);
        }
        if(i1 == Iteration_Num - 1){
            learn_mlatc_network(layer, v[t], t, v, dmax, robot_position, yaw, 2);
        }
        else{
            learn_mlatc_network(layer, v[t], t, v, dmax, robot_position, yaw, 0);
        }
        
	}

    // cluster_cae_network(net);
}