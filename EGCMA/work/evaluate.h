#ifndef GENERATEDATA_H
#define GENERATEDATA_H
#include <vector>
#include <tuple>
#include <iostream>
#include <vector>
#include <algorithm>
#include <numeric>
#include <random>
#include <ctime>
#include<fstream>
#include"Graph.h"
using namespace std;
typedef struct {
	int id;
	int start_index_x;
	int start_index_y;
	int end_index_x;
	int end_index_y;
	int appear_time;
	int starttime;
	int endtime;
	int robotid;
	int status;
}task;
typedef struct{
	int id;
	int index_x;
	int index_y;
}robot;
tuple<vector<vector<task>>,vector<int>, int> makeAssign(vector<vector<task>> robotSchedule, vector<int> sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g);
#endif
