#ifndef CAE_H
#define CAE_H
#define MAX_CAE_NODES 2000000	//最大ノード数
#define MAX_EDGE 1000	//最大エッジ数
#define DIM 3		//ベクトルの次元数
#define MAXANGLE 15.0
#define MAX_LAYER 6
#define ROBOT_WIDTH 0.55
#define ROBOT_DEPTH 0.8
#define ROBOT_HEIGHT 0.8
#define START_PER 0.7//センサ知覚開始位置

#define NOP 4
enum PROPERTY{
	POS,
	NOR,
	TRA,
    PASS
};

struct cae {

	double** node;		//ノード用配列
	double** normal_vec;        //法線ベクトル用配列
    int** edge_set;		//エッジ用配列
	int** nedge_set;		//エッジ用配列（法線情報）
	int** pedge_set;    //エッジ用配列（走行可能判定情報）
    int** passedge_set;    //エッジ用配列（通過可能判定情報）

    int** age_set;		//エッジの年齢用配列
	
    int *winning_count;	//各ノードの勝利回数
	int* edge_ct;        //エッジの個数カウント用
    int* pedge_ct;        //走行可能エッジの個数カウント用
    int* passedge_ct;   //通過可能エッジの個数カウント用
	int node_num;					//現在のノード数

    int *parent_no;        //親ノード番号
    int** child_node;       //子ノード番号
    int* child_count;       //子ノード数
    int cluster_label[NOP][MAX_CAE_NODES];
    int cluster_num[NOP];
    int label_num[NOP][MAX_CAE_NODES];

    int freeArea_ct;
    int freeArea_node[MAX_CAE_NODES]; //自由領域ノード
    int freeArea_property[MAX_CAE_NODES]; //自由領域ノードの特性　1:領域内 0:領域外
    int delete_ct;
    int delete_list[MAX_CAE_NODES];

    double sensor_limit[3][2]; //点群データのセンサ範囲　sensor_limit[0][0]:x_min, sensor_limit[0][1]:x_max

	double V_thres_;
    double sigma;
    int n_init_data_;
    int n_active_nodes_;
    double **div_mat_;
    double div_threshold_;
    double div_lambda_;
    int lifetime_d_edge_;
    int n_deleted_edge_;
    double edge_deletion_threshold;

    double nthv;
    int through_property[MAX_CAE_NODES];
    int pass_property[MAX_CAE_NODES];
    int unsafe_proximity_dist[MAX_CAE_NODES]; //近接距離の安全性判定用配列
    int contour[MAX_CAE_NODES];        //輪郭
    double degree[MAX_CAE_NODES];
    int exploratory_ct;
    int exploratory_node[MAX_CAE_NODES]; //探索ノード
    int exploratory_property[MAX_CAE_NODES]; //探索ノードの特性　1:探索ノード 0:非探索ノード


    double search_radius;
   
};

struct ml_atc{
    struct cae* net;
    struct ml_atc* parent;
    struct ml_atc* child;
    int layer_num;

    static int max_layer;   
};

struct cae* initialize_cae(double V_thres);
void cae_main(struct cae* net, double** v, int dmax, int layer_flag);
void mlatc_main(struct ml_atc* layer, double** v, int dmax, double robot_position[], double yaw);
void topological_clustering(struct cae* net, int property);
int node_delete(struct ml_atc *layer, int del_num);
double calculate_euclid_dis(double *v1, double *v2, int dim);

#endif // CAE_H