#ifndef TABU_INCLUDED
#define TABU_INCLUDED

#include <vector>
#include "Graph.h"
#include "evaluate.h"
#include <ctime>
#include <map>
#include <numeric>
using namespace std;
extern vector<vector<int>> distancematric_robot_to_task;
extern vector<vector<int>> distancematric_taskend_to_taskstart;
extern vector<int> distancematric_taskself;
extern mt19937 rng;
static const std::string ITER_PATH = "iterator.txt";
void CasesGen(int map_size, vector<task>& task_info, vector<robot>& robot_info);
int distance(int x1, int y1, int x2, int y2);
int calcostbyrobot(vector<task> robotschedule, vector<robot> robot);
tuple<vector<vector<task>>, vector<int>, int>  ejection(vector<vector<task>>robotSchedule, vector<int> sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g, vector<vector<int>> population);
tuple<vector<vector<task>>, vector<int>, int>  vnd(vector<vector<task>>& robotSchedule, vector<int>& sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g);
tuple<vector<vector<task>>, vector<int>, int> GraphConfResolLS(Graph& g, vector<int>& c, int k, int maxIterations, int verbose, int** neighbors,  vector<vector<task>>&robotSchedule,vector<task>&task_info,vector<robot>&robot_info, vector<vector<int>> population);

#endif
