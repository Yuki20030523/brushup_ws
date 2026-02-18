/*
*  controller.cpp
*  slam
*
*  Created by Yuichiro Toda on 16/07/12 and modified by Wei Hong on 12/7/17.
*  Copyright 2012 首都大学東京. All rights reserved.
*
*/
//#include "pch.h"
#include "controller.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define _USE_MATH_DEFINES
#include <math.h>
#include <time.h>

void motor_control_ozaki(double t_theta, double outp[]) {

    // 安全のため、入力角度を[-180, 180]の範囲に正規化
    while (t_theta > 180.0) t_theta -= 360.0;
    while (t_theta < -180.0) t_theta += 360.0;

    const double PIVOT_THRESHOLD = 90.0;
    const double MAX_SPEED = 0.5;

    // 大きな角度誤差(>90度)の場合は、その場旋回（ピボットターン）
    if (fabs(t_theta) > PIVOT_THRESHOLD) {
        // 真後ろを向くようなケースでは、旋回方向をどちらか一方に固定する。
        // これにより、±180°の境界で旋回方向が反転するのを防ぐ。
        // ここでは、常に左へピボットターンするように統一します。
        outp[0] = -MAX_SPEED; // 左ホイール逆転
        outp[1] = MAX_SPEED;  // 右ホイール正転
    }
    // 中程度の角度誤差(<=90度)の場合は、前進しながら旋回
    else {
        double base_speed = 0.5;
        // PIVOT_THRESHOLDで割ることで、-90〜90度の範囲を-1〜1の範囲に正規化
        double turn_effort = 0.5 * (t_theta / PIVOT_THRESHOLD);

        outp[0] = base_speed - turn_effort;
        outp[1] = base_speed + turn_effort;

        // 出力が-1.0から1.0の範囲に収まるようにクリップ
        outp[0] = fmax(-1.0, fmin(1.0, outp[0]));
        outp[1] = fmax(-1.0, fmin(1.0, outp[1]));
    }
}

/*ファジィ推論IF-THENルール↓*/

double calmemf_rumba(int r_num, double det, double t_theta) {
	double tlw = 1.0;//total weight 総合の重み(初期化)
	int i;
	// double ptrg = 0.3;
	// double ptrg2 = 1.0;
	double ptrg = 0.3; 
	double ptrg2 = 2.0;
	double t_rad;

	const int frif1[RULENUM4][MEMNUM1] = {
		{ 0,0 }, // rule 0	turn left & Short to goal
		{ 0,1 }, // rule 1	l & MS
		{ 0,2 }, // rule 2	l & M
		{ 0,3 }, // rule 3	l & ML
		{ 0,4 }, // rule 4	l & Long to goal
		{ 1,0 }, // rule 5	turn right & S
		{ 1,1}, // rule 6	r & MS
		{ 1,2 }, // rule 7	r & M
		{ 1,3 }, // rule 8	r & ML
		{ 1,4 } //rule 9	r & L
	};//          fuzzy reference if文7


	// angle ------------------------------------------------------------
	// turn left
	i = 0;
	t_rad = M_PI*t_theta / 180.0;
	if (frif1[r_num][i] == 0) {
		if (t_rad > M_PI / 2)
			tlw *= 1.0;
		else
			tlw *= exp((-(t_rad - M_PI / 2)*(t_rad - M_PI / 2)) / 2.0);
	}
	// turn right
	else if (frif1[r_num][i] == 1) {
		if (t_rad <-M_PI / 2)
			tlw *= 1.0;
		else
			tlw *= exp((-(t_rad + M_PI / 2)*(t_rad + M_PI / 2)) / 2.0);
	}


	// distance ---------------------------------------------------------
	// S
	i = 1;
	if (frif1[r_num][i] == 0) {
		if (det>-ptrg2)
			tlw *= exp(-(det + ptrg2)*(det + ptrg2) / 0.0045);	// mobir 0.0045
	}
	// MS
	else if (frif1[r_num][i] == 1) {
		tlw *= exp(-(det + ptrg)*(det + ptrg) / 0.002);
	}
	// M
	else if (frif1[r_num][i] == 2) {
		tlw *= exp(-det*det / 0.0002);
	}
	// ML
	else if (frif1[r_num][i] == 3) {
		tlw *= exp(-(det - ptrg)*(det - ptrg) / 0.002);
	}
	// L
	else if (frif1[r_num][i] == 4) {
		if (det< ptrg2)
			tlw *= exp(-(det - ptrg2)*(det - ptrg2) / 0.0045);
	}

	return tlw;
}


void fuzzyinf_rumba(double det, double t_theta, double outp[])//ファジィ推論 OK
{
	double f[RULENUM4];
	int i, j;

	const double frth1[RULENUM4][CTRLNUM] = {
		{ -0.3,0.3 }, // rule 0	P & S
		{-0.8,0.8},// rule 1	P & MS
		{ 0.5,0.5 },// rule 2	P & M
		{ 0.2, 0.75},// rule 3	P & ML
		{ 0.0,1.0},// rule 4	P & L

		{ 0.3,-0.3 }, // rule 5	N & S
		{0.8,-0.8}, // rule 6	N & MS
		{ 0.5,0.5 },   // rule 7	N & M
		{ 0.75, 0.2}, // rule 8	N & ML
		{ 1.0, 0.0 }// rule 9	N & L

	};  //fuzzy reference for文 {右車輪, 左車輪}
	for (i = 0; i<CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		outp[i] = 0;//outp[it][ib][ic]=0;	// init outputs
	}

	double tlw = 0.0;

	for (j = 0; j<RULENUM4; j++) {//for (ir=0;ir<10;ir++){
		f[j] = calmemf_rumba(j, det, t_theta);//各ルールの適応度 f[ir]= calmemf3(it,ib,ir);
		for (i = 0; i<CTRLNUM; i++)
			outp[i] += f[j] * frth1[j][i];
		tlw += f[j];
	}

	for (i = 0; i<CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		if (tlw > 0)
			outp[i] = /*MAX_OUTPUT*/outp[i] / tlw;//total weightで正規化 outp[it][ib][ic] = outp[it][ib][ic]/tlw;
		// printf("%lf,", outp[i]);
	}
	// printf("\n");
}


double calmemf_PassableAreaTrace(int r_num, double det, double t_theta) {
	double tlw = 1.0;//total weight 総合の重み(初期化)
	int i;//memnum
	double t_rad;
	//det /= 1000;

	const int frif1[RULENUM3][MEMNUM3] = {

		{ 0,0 }, //rule 0 Lturn
		{ 1,0 }, //rule 1 L
		{ 2,0 }, //N
		{ 3,0 }, //R
		{ 4,0 }, //Rturn
	};      //fuzzy reference if文

	// angle ------------------------------------------------------------

	i = 0;
	if (frif1[r_num][i] == 0) {// Lturn
		if (t_theta < 0)
			tlw *= 1.0;
		else if (0 <= t_theta && t_theta <= 45)
			tlw *= -t_theta/45.0 + 1.0;
		else 
			tlw *= 0.01;		
	}
	else if (frif1[r_num][i] == 1) {// L
		if (0 <= t_theta && t_theta <= 45)
			tlw *= t_theta/45;
		else if (45 < t_theta && t_theta <= 90)
			tlw *= -t_theta/45 + 2.0;
		else 
			tlw *= 0.01;
	}
	else if (frif1[r_num][i] == 2) {// N
		if (45 <= t_theta && t_theta <= 90)
			tlw *= t_theta / 45 - 1.0;
		else if (90 < t_theta && t_theta <= 135)
			tlw *= -t_theta / 45 + 3.0;
		else
			tlw *= 0.01;
	}
	else if (frif1[r_num][i] == 3) {// R
		if (90 <= t_theta && t_theta <= 135)
			tlw *= t_theta / 45 - 2.0;
		else if (135 < t_theta && t_theta <= 180)
			tlw *= -t_theta / 45 + 4.0;
		else
			tlw *= 0.01;
	}
	else if (frif1[r_num][i] == 4) {//Rturn
		if (t_theta > 180)
			tlw *= 1.0;
		else if (135 <= t_theta && t_theta <= 180)
			tlw *= t_theta / 45.0 - 3.0;
		else
			tlw *= 0.01;
	}

	//tlw *= 1.0;

	// distance ---------------------------------------------------------
	
	
	return tlw;
}

void fuzzyinf_PassableAreaTrace(double det, double t_theta, double outp[])//
{
	double f[RULENUM3];
	int i, j;

	const double frth1[RULENUM3][CTRLNUM] = {

		{ 0.0,1.0 }, // rule 0	Lturn
		{ 0.2,0.75 }, // rule 1	L
		{ 0.5,0.5 }, // rule 2	Neutral
		{ 0.75,0.2 }, // rule 3	R
		{ 1.0,0.0 } // rule 4　Rturn	

		//def
		// { 0.0,1.0 }, // rule 0	Lturn
		// { 0.2,0.75 }, // rule 1	L
		// { 0.5,0.5 }, // rule 2	Neutral
		// { 0.75,0.2 }, // rule 3	R
		// { 1.0,0.0 } // rule 4　Rturn	

	};     //fuzzy reference for文 {右車輪, 左車輪}


	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		outp[i] = 0;//outp[it][ib][ic]=0;	// init outputs
	}

	double tlw = 0.0; //total weight

	for (j = 0; j < RULENUM3; j++) {//for (ir=0;ir<10;ir++){
		f[j] = calmemf_PassableAreaTrace(j, det, t_theta);//各ルールの適応度 f[ir]= calmemf4(it,ib,ir);
		for (i = 0; i < CTRLNUM; i++)
			outp[i] += f[j] * frth1[j][i];
		tlw += f[j];
		//printf("%lf,", f[j]);
	}

	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		if (tlw > 0)
			outp[i] = /*MAX_OUTPUT*/outp[i] / tlw;//total weightで正規化 outp[it][ib][ic] = outp[it][ib][ic]/tlw;
		//printf("%lf,", outp[i]);
	}
	//printf("\n");
}

double calmemf3(int r_num, double det, double t_theta) {
	double tlw = 1.0;//total weight 総合の重み(初期化)
	int i;
	double ptrg = 0.3,//def 0.3
		ptrg2 = 0.5;//def 1.0
	double t_rad;

	const int frif1[RULENUM][MEMNUM1] = {
		
		{ 0,0 }, //rule 0 N&S
		{ 1,0 }, //rule 1 P&S

	};      //fuzzy reference if文


	  // angle ------------------------------------------------------------
	  // Negative
	i = 0;

	t_rad = M_PI*t_theta / 180.0;
	if (frif1[r_num][i] == 0) {
		if (t_rad < (5 * M_PI) / 12)
			tlw *= 1.0;
		else if ((5 * M_PI) / 12 <= t_rad && t_rad <= (21 * M_PI) / 36)
			tlw *= -(6 / M_PI) * t_rad + 3.5;
		else if (t_rad > (21* M_PI)/36)
			tlw *= 0.1;
		
			//tlw *= exp((-(t_rad + M_PI / 6)*(t_rad + M_PI / 6)) / 0.2); //分散2.0から0.2に変更
	}
	// Positive
	else if (frif1[r_num][i] == 1) {
		if (t_rad > (7 * M_PI) / 12)
			tlw *= 1.0;
		else if (t_rad < (17* M_PI)/36)
			tlw *= 0.1;
		else if((7*M_PI)/12 >= t_rad && t_rad >= (17*M_PI)/36)
			tlw *= (6 / M_PI) * t_rad - 2.5;
			//tlw *= exp((-(t_rad - M_PI / 6)*(t_rad - M_PI / 6)) / 0.2); //分散2.0から0.2に変更
	}

	// distance ---------------------------------------------------------
	
	//S
	if (frif1[r_num][i] == 0) {
		//if( fabs(det) < ptrg)
		//tlw *= exp(-det*det / 0.0002);
		tlw *= 1.0;
	}
	

	return tlw;
}


void fuzzyinf3(double det, double t_theta, double outp[])//ファジィ推論 OK  //-trace用
{
	double f[RULENUM_];
	int i, j;

	const double frth1[RULENUM_][CTRLNUM] = {
		
		{ 1.0,0.0 }, // rule 0	左後方遠い
		{ 0.0,1.0 }, // rule 1	左後方近い
		
		/*
		{ 0.0,0.0}, // rule 0	左後方遠い
		{ 0.0,0.0 }, // rule 1	左後方近い
		{ 0.0,0.0 }, // rule 2	左至近距離
		{ 0.0,0.0 }, // rule 3	左前方近い
		{ 0.0,-0.0 }, // rule 4	左前方遠い
		{ 0.0,-0.0 }, // rule 5	右後方遠い
		{ 0.0,-0.0 }, // rule 6	右後方近い
		{ 0.0,0.0 }, // rule 7	右至近距離
		{ 0.7,0.7 }, // rule 8	右前方近い
		{ -0.9,0.9 }  //rule 9	右前方遠い*/


	};     //fuzzy reference for文 {右車輪, 左車輪}


	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		outp[i] = 0;//outp[it][ib][ic]=0;	// init outputs
	}

	double tlw = 0.0; //total weight

	for (j = 0; j < RULENUM_; j++) {//for (ir=0;ir<10;ir++){
		f[j] = calmemf3(j, det, t_theta);//各ルールの適応度 f[ir]= calmemf4(it,ib,ir);
		for (i = 0; i < CTRLNUM; i++)
			outp[i] += f[j] * frth1[j][i];
		tlw += f[j];
	}

	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		if (tlw > 0)
			outp[i] = /*MAX_OUTPUT*/outp[i] / tlw;//total weightで正規化 outp[it][ib][ic] = outp[it][ib][ic]/tlw;
		//printf("%lf,", outp[i]);
	}
	//printf("\n");
}


double calmemf_ClusterCogTrace(int r_num, double det, double t_theta) {
	double tlw = 1.0;//total weight 総合の重み(初期化)
	int i;
	double ptrg = 0.7,//def 0.3
		ptrg2 = 1.2;//def 1.0
	double t_rad;
	//det /= 1000;

	const int frif1[RULENUM2][MEMNUM2] = {

		{ 0,0 }, //rule 0 N&S
		{ 1,0 }, //rule 1 P&S
		{ 0,1 }, //N&L
		{ 1,1 }  //P&L
	};      //fuzzy reference if文

	// angle ------------------------------------------------------------

	/*i = 0;
	// Negative
	if (frif1[r_num][i] == 0) {
		if (t_theta > 100)
			tlw *= 1.0;
		else if (80 <= t_theta && t_theta <= 100)
			tlw *= 0.5;
		else if (t_theta < 80)
			tlw *= 0.001;
	}

	// Positive
	else if (frif1[r_num][i] == 1) {
		if (t_theta < 80)
			tlw *= 1.0;
		else if (100 >= t_theta && t_theta >= 80)
			tlw *= 0.5;
		else if (t_theta > 100)
			tlw *= 0.001;
	}
	*/
	
	// Negative
	i = 0;
	// Negative
	if (frif1[r_num][i] == 0) {
		if (t_theta > 120)
			tlw *= 1.0;
		else if (60 <= t_theta && t_theta <= 120)
			tlw *= (0.5 / 30) * t_theta - 1.0;
		else if (t_theta < 60)
			tlw *= 0.001;
	}

	// Positive
	else if (frif1[r_num][i] == 1) {
		if (t_theta < 60)
			tlw *= 1.0;
		else if (120 >= t_theta && t_theta >= 60)
			tlw *= -(0.5 / 30) * t_theta + 2.0;
		else if (t_theta > 120)
			tlw *= 0.001;
	}
	
	// distance ---------------------------------------------------------
	/*
	//S
	if (frif1[r_num][i] == 0) {
		if (fabs(det) < ptrg)
			tlw *= 1.0;
		else
			tlw *= 0.001;
	}//L
	else if (frif1[r_num][i] == 1) {
		if (fabs(det) >= ptrg)
			tlw *= 1.0;
		else
			tlw *= 0.001;
	}
	*/

	return tlw;
}

void fuzzyinf_ClusterCogTrace(double det, double t_theta, double outp[])//-trace用
{
	double f[RULENUM2];
	int i, j;

	const double frth1[RULENUM2][CTRLNUM] = {

		{ 0.8,0.0 }, // rule 0	
		{ 0.0,0.8 }, // rule 1	
		{ 0.6,0.4 }, // rule 0	
		{ 0.4,0.6 } // rule 1	
		//{0.5,0.7}, // rule 2　
		//{ 0.7,0.5 }, // rule 3	

		/*{ 0.0,-0.0 }, // rule 4	左前方遠い
		{0.0,-0.0}, // rule 5	右後方遠い
		{ 0.0,-0.0 }, // rule 6	右後方近い
		{ 0.0,0.0 }, // rule 7	右至近距離
		{ 0.7,0.7 }, // rule 8	右前方近い
		{ -0.9,0.9 }  //rule 9	右前方遠い*/


	};     //fuzzy reference for文 {右車輪, 左車輪}


	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		outp[i] = 0;//outp[it][ib][ic]=0;	// init outputs
	}

	double tlw = 0.0; //total weight

	for (j = 0; j < RULENUM2; j++) {//for (ir=0;ir<10;ir++){
		f[j] = calmemf_ClusterCogTrace(j, det, t_theta);//各ルールの適応度 f[ir]= calmemf4(it,ib,ir);
		for (i = 0; i < CTRLNUM; i++)
			outp[i] += f[j] * frth1[j][i];
		tlw += f[j];
	}

	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		if (tlw > 0)
			outp[i] = /*MAX_OUTPUT*/outp[i] / tlw;//total weightで正規化 outp[it][ib][ic] = outp[it][ib][ic]/tlw;
		//printf("%lf,", outp[i]);
	}
	//printf("\n");
}


double calmemf_ObstacleAvoidance(int r_num, double det, double t_theta) {
	double tlw = 1.0;//total weight 総合の重み(初期化)
	int i;
	double ptrg = 0.6,//def 0.3
		ptrg2 = 1.2;//def 1.0
	double t_rad;
	//det /= 1000;

	const int frif1[RULENUM1][MEMNUM1] = {

		{ 0,0 }, //rule 0 N&S
		{ 1,0 }, //rule 1 P&S
		{ 0,1 }, //N&M
		{ 1,1 }, //P&M
		{ 0,2 }, //N&L
		{ 1,2 }  //P&L
	};      //fuzzy reference if文

	// angle ------------------------------------------------------------
	
	i = 0;
	// Negative
	if (frif1[r_num][i] == 0) {
		if (t_theta > 100)
			tlw *= 1.0;
		else if (80 <= t_theta && t_theta <= 100)
			tlw *= 0.5;
		else if (t_theta < 80)
			tlw *= 0.001;
	}

	// Positive
	else if (frif1[r_num][i] == 1) {
		if (t_theta < 80)
			tlw *= 1.0;
		else if (100 >= t_theta && t_theta >= 80)
			tlw *= 0.5;
		else if (t_theta > 100)
			tlw *= 0.001;
	}

	/*
	// Negative
	i = 0;
	// Negative
	if (frif1[r_num][i] == 0) {
		if (t_theta > 120)
			tlw *= 1.0;
		else if (60 <= t_theta && t_theta <= 120)
			tlw *= (0.5 / 30) * t_theta - 1.0;
		else if (t_theta < 60)
			tlw *= 0.001;
	}

	// Positive
	else if (frif1[r_num][i] == 1) {
		if (t_theta < 60)
			tlw *= 1.0;
		else if (120 >= t_theta && t_theta >= 60)
			tlw *= -(0.5 / 30) * t_theta + 2.0;
		else if (t_theta > 120)
			tlw *= 0.001;
	}
	*/
	// distance ---------------------------------------------------------

	//S
	if (frif1[r_num][i] == 0) {
		if (fabs(det) < ptrg)
			tlw *= 1.0;
		else
			tlw *= 0.001;
	}//M
	else if (frif1[r_num][i] == 1) {
		if (fabs(det) > ptrg && fabs(det) < ptrg2) {
			tlw *= 1.0;
		}
		else {
			tlw *= 0.001;
		}
	}//L
	else if (frif1[r_num][i] == 2) {
		if (fabs(det) > ptrg2)
			tlw *= 1.0;
		else
			tlw *= 0.001;
	}


	return tlw;
}

void fuzzyinf_ObstacleAvoidance(double det, double t_theta, double outp[])//
{
	double f[RULENUM1];
	int i, j;

	const double frth1[RULENUM1][CTRLNUM] = {

		{ 0.0,1.0 }, // rule 0	def 0 0.8
		{ 1.0,0.0 }, // rule 1	
		{ 0.3,0.7 }, // rule 0	def 0.3 0.6
		{ 0.7,0.3 }, // rule 1	
		{ 0.5,0.6 }, // rule 2　def 0.5 0.7
		{ 0.6,0.5 }, // rule 3	

		/*{ 0.0,-0.0 }, // rule 4	左前方遠い	
		{0.0,-0.0}, // rule 5	右後方遠い
		{ 0.0,-0.0 }, // rule 6	右後方近い
		{ 0.0,0.0 }, // rule 7	右至近距離
		{ 0.7,0.7 }, // rule 8	右前方近い
		{ -0.9,0.9 }  //rule 9	右前方遠い*/


	};     //fuzzy reference for文 {右車輪, 左車輪}


	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		outp[i] = 0;//outp[it][ib][ic]=0;	// init outputs
	}

	double tlw = 0.0; //total weight

	for (j = 0; j < RULENUM1; j++) {//for (ir=0;ir<10;ir++){
		f[j] = calmemf_ObstacleAvoidance(j, det, t_theta);//各ルールの適応度 f[ir]= calmemf4(it,ib,ir);
		for (i = 0; i < CTRLNUM; i++)
			outp[i] += f[j] * frth1[j][i];
		tlw += f[j];
	}

	for (i = 0; i < CTRLNUM; i++) {//for (ic=0;ic<cntl;ic++)
		if (tlw > 0)
			outp[i] = /*MAX_OUTPUT*/outp[i] / tlw;//total weightで正規化 outp[it][ib][ic] = outp[it][ib][ic]/tlw;
		//printf("%lf,", outp[i]);
	}
	//printf("\n");
}


double cal_weight(int r_num, double mu[]) {
	const int frif[RULENUM][MEMNUM] = { { 0,0,0,0,0 }/*1*/,{ 0,0,1,1,0 }/*2*/ ,{ 0,1,1,0,0 }/*3*/ ,{ 0,0,1,0,0 }/*4*/,{ 0,1,0,1,0 }/*5*/,{ 0,0,0,1,0 }/*6*/ ,{ 0,1,0,0,0 }/*7*/ ,{ 1,1,0,1,1 }/*8*/, 
										{ 1,1,0,0,0 }/*9*/, { 0,0,0,1,1 }/*10*/, { 1,0,0,0,0 }/*11*/, { 0,0,0,0,1 }/*12*/ ,{ 1,0,0,0,1 }/*13*/,{ 1,1,0,0,1 }/*14*/ ,{ 1,0,0,1,1 }/*15*/, { 0,1,1,1,0 }/*16*/ };
	



	double tlw = 1.0;//total weight 総合の重み(初期化)
	double x[MEMNUM];//メンバシップ関数の適応度
	for (int i = 0; i<MEMNUM; i++)
	{
		x[i] = 0;//各センサの適応度
		if (frif[r_num][i] == 0)
			x[i] = mu[i] + 0.001;
		else
			x[i] = 1.0 - mu[i] + 0.001;
		tlw *= x[i];//発火度 どんどん掛け算してくれる(総合の重み)
	}
	return tlw;
}


void fuzzy_inf(int min[], double outp[])//ファジィ推論
{
	//const double frth[RULENUM][CTRLNUM] = {{50,50}/*1*/,{50,-50}/*2*/,{-50,50}/*3*/,{-50,50}/*4*/,{50,-50}/*5*/,{50,-50}/*6*/,{-50,50}};//fuzzy reference for文
	//crawler [left, right]
	const double frth[RULENUM][CTRLNUM] = { { 0.6,0.6 }/*1*/,{ -1.8,1.0}/*2*/,{ 1.0,-1.8}/*3*/,{ 0.6,0.6 }/*4*/,{ 0.6,0.6 }/*5*/,{ 0.6,0.6 }/*6*/,{ 0.6,0.6 }/*7*/,{ 0.6,0.6 }/*8*/,
											{ 0.6,0.6 }/*9*/,{ 0.6,0.6}/*10*/, { 0.6,0.6 }/*11*/,{ 0.6,0.6 }/*12*/,{ 0.6,0.6 }/*13*/,{ 0.6,0.6 }/*14*/,{ 0.6,0.6 }/*15*/,{ -1.8,1.5 }/*16*/ };//fuzzy reference for文
	
	double f[RULENUM];
	double tlw = 0.0;
	double mu[5];//μ
	outp[0] = 0;//出力初期か
	outp[1] = 0;//出力初期か
	for (int i = 0; i<5; i++) {
		
		if (min[i] > MAXRANGE)
			mu[i] = 1.0;
		else
			mu[i] = (double)min[i] / (double)MAXRANGE;
	}

	for (int i = 0; i<RULENUM; i++) {
		f[i] = cal_weight(i, mu);
		tlw += f[i];
	}

	for (int i = 0; i<CTRLNUM; i++) {
		for (int j = 0; j<RULENUM; j++) {
			outp[i] += f[j] * frth[j][i];
		}
	}

	for (int i = 0; i<CTRLNUM; i++) {
		if (tlw > 0)
			outp[i] = outp[i] / tlw;
	}
}


double calmemf(int m, double *sdt)   	//  Fuzzy inference of rule m 
{
	int i;
	double	x[MEMF + 1],	// Fitness of membership function
		tlw;		// total weights

	const int frif[RULE + 1][MEMF + 1] = {	// Fuzzy Rules if parts (premise)
											//Collision Avoidance using　LRF
											//0,1,2,3,4
		{ 0,0,0,0,0 },	//Rule1:
		{ 1,0,0,0,0 },	//Rule2:
		{ 0,1,0,0,0 },	//Rule3:
		{ 0,0,1,0,0 },	//Rule4:
		{ 0,0,0,1,0 },	//Rule5:
		{ 0,0,0,0,1 },	//Rule6:
	};


	tlw = 1.0;
	for (i = 0; i<MEMF; i++) {
		x[i] = 0;
		if (frif[m][i] == 0)
			x[i] = sdt[i] / MAX_LRF_DISTANCE;
		else if (frif[m][i] == 1)
			x[i] = (MAX_LRF_DISTANCE - sdt[i]) / MAX_LRF_DISTANCE;
		tlw *= x[i];
	}
	return(tlw);
}

void fuzzyinf(double *sdt, double *outp)   	// Fuzzy inference  
{
	int		i, j;		// h: behavior No.
	double	f[RULE],
		tlw;		// total output, total weight 

	const double frth[RULE + 1][CNTL + 1] = {	// Fuzzy Rules then parts (conclusions)
		{ 0.6,   0.6 },	//Rule1:
		{ 0.8,   0.2 },	//Rule2:
		{ 0.5,  -0.5 },	//Rule3:
		{ -0.5,  -0.5 },	//Rule4:
		{ -0.5,   0.5 },	//Rule5:
		{ 0.2,   0.8 },	//Rule6:
	};

	for (j = 0; j<CNTL; j++)
		outp[j] = 0;	// init outputs

	tlw = 0;

	for (i = 0; i<RULE; i++) {
		f[i] = calmemf(i, sdt);
		tlw += f[i];
	}


	for (j = 0; j<CNTL; j++)
		for (i = 0; i<RULE; i++) {
			outp[j] += f[i] * frth[i][j];
		}

	for (j = 0; j<CNTL; j++) {
		if (tlw>0) {
			outp[j] /= tlw;
		}
		//outp[j] *= MAX_OUTPUT;
		if (outp[j] > MAX_OUTPUT)
			outp[j] = MAX_OUTPUT;
		//printf("%lf,", outp[j]);
	}
	//printf("\n");
}

double calmemf_leftsiderun(int r_num, double det, double t_theta) {
	double tlw = 1.0;//total weight 総合の重み(初期化)
	int i;
	double ptrg = 0.35,//def 0.3 車体の幅約40cm
		ptrg2 = 1.0;//def 1.0
	double t_rad;

	const int frif1[RULENUM1][MEMNUM1] = {

		{ 0,0 }, //rule 0 N&L
		{ 1,0 }, //rule 1 P&L
		//{ 0,1 }, //rule 0 N&S
		//{ 1,1 }, //rule 1 P&S

	};      //fuzzy reference if文


	  // angle ------------------------------------------------------------
	  
	i = 0;
	// Negative
	if (frif1[r_num][i] == 0) {
		if (t_theta > 110)
			tlw *= 1.0;
		else if (70 <= t_theta && t_theta <= 110)
			tlw *= 0.5;
		else if (t_theta < 70)
			tlw *= 0.001;
	}
	
	// Positive
	else if (frif1[r_num][i] == 1) {
		if (t_theta < 70)
			tlw *= 1.0;
		else if (110 >= t_theta && t_theta >= 70)
			tlw *= 0.5;
		else if (t_theta > 110)
			tlw *= 0.001;
	}


	// distance ---------------------------------------------------------
	
	/*
	//遠い
	if (frif1[r_num][i] == 0) {
		if (fabs(det) < ptrg)
			tlw *= 0.01;
		//else if (fabs(det) >= ptrg)
		//	tlw *= 0.5 / (ptrg2 - ptrg) * det + (1/6);
	}
	//近い
	if (frif1[r_num][i] == 1) {
		if (fabs(det) < ptrg)
			//tlw *= exp(-det*det / 0.0002);
			tlw *= 1.0;
		else if (fabs(det) >= ptrg)
			tlw *= 0.01;
	}*/

	return tlw;
}

//=========================================================================
// Multi-objective behaviour control------------------------------
// #define BEHVNUM 2 // Number of Behaviour

// double	cdng;		// Current degree of danger
// double	wgt[BEHVNUM],	// Weight
// dw[BEHVNUM][BEHVNUM];	// Update Matrix


// void init_mobc()
// {
// 	int ib, is;

// 	double init_dw[2][2] = {
// 		// CA   TTT
// 		{ 1.0,  0.0 },  // si[0]
// 		{ 0.0,  1.0 }   // si[1]
// 	};

	

// 	for (ib = 0; ib<BEHVNUM; ib++)
// 		for (is = 0; is<BEHVNUM; is++)
// 			dw[ib][is] = init_dw[ib][is];

// 	for (ib = 0; ib<BEHVNUM; ib++)
// 		wgt[ib] = 1 / 2.0;
// }
//===================================================================================
// void Update_wgt(double wgt2[], double si[BEHVNUM])											//重みアップデート
// {
// 	int ib, is;
// 	double dwgt, wgtn;

// 	//更新式計算
// 	for (ib = 0; ib<BEHVNUM; ib++) {
// 		dwgt = 0.0;
// 		for (is = 0; is<BEHVNUM; is++) {
// 			dwgt += dw[ib][is] * si[is];
// 		}
// 		wgt[ib] = wgt[ib] * 1.0 + dwgt;		//係数 = dwgt反映比率調整
// 	}

// 	//忘却＋スケール調整

// 	wgtn = 0.0;
// 	for (ib = 0; ib<BEHVNUM; ib++)
// 		wgtn += wgt[ib];
// 	for (ib = 0; ib < BEHVNUM; ib++) {
// 		wgt[ib] /= wgtn;
// 		wgt2[ib] = wgt[ib];
// 	}
		

// }
//===================================================================================
// void cal_outp(double outp[CTRLNUM], double toutp[BEHVNUM][CTRLNUM])
// {
// 	int ib, ic;
// 	double Sw, Swb;

// 	Sw = 0.0;
// 	for (ib = 0; ib<BEHVNUM; ib++)
// 		Sw += wgt[ib];
// 	for (ic = 0; ic<CTRLNUM; ic++) {
// 		Swb = 0.0;
// 		for (ib = 0; ib<BEHVNUM; ib++)
// 			Swb += wgt[ib] * toutp[ib][ic];
// 		outp[ic] = Swb / Sw;

// 	}
// }

