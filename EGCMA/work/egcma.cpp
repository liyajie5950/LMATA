#include<iostream>
#include"egcma.h"
#include <vector>
#include <algorithm>
#include <numeric>
#include <random>
#include <ctime>
#include<fstream>
#include<chrono>
using namespace std;
extern double numConfChecks;
int global_best = INT_MAX;
vector<vector<task>> global_robotSchedule;
vector<int> global_population;

const double CROSSOVER_RATE = 0.8; 
bool compareTasks(const task& task1, const task& task2) {
	return task1.appear_time < task2.appear_time;
}
void makeAdjList(int** neighbors, Graph& g)
{
	//Makes the adjacency list corresponding to G
	for (int i = 0; i < g.n; i++) {
		neighbors[i] = new int[g.n + 1];
		neighbors[i][0] = 0;
	}
	for (int i = 0; i < g.n; i++) {
		for (int j = 0; j < g.n; j++) {
			if (g[i][j] && i != j) {
				neighbors[i][++neighbors[i][0]] = j;
			}
		}
	}
}
void replace(vector<vector<int>>& population, vector<int>& parents, vector<int>& osp, vector<int>& popCosts, Graph& g, int oCost)
{
	int toDie = -1, i, max = INT_MIN;
	for (i = 0; i < parents.size(); i++) {
		if (popCosts[parents[i]] > max) {
			max = popCosts[parents[i]];
			toDie = parents[i];
		}
	}
	population[toDie] = osp;
	popCosts[toDie] = oCost;
}
vector<int> randomIndividual1(int taskCount, int robotCount) {
	vector<int> ind(taskCount);
	uniform_int_distribution<int> dist(1, robotCount);
	for (int i = 0; i < taskCount; ++i) {
		ind[i] = dist(rng);
	}
	return ind;
}
vector<int> egcma(vector<task> task_info, vector<robot>&robot_info, Graph& g,int maxChecks)
{
	auto start = chrono::high_resolution_clock::now();

	int map_size = 15;

	int i, k, popSize = 10, maxIterations = 16, verbose = 5, randomSeed = 1, constructiveAlg = 1, targetCols = robot_info.size(), xOverType = 2;
	bool solFound = false, doKempeMutation = false, measuringDiversity = false;
	vector<int> parents;
	vector<int> ariv;
	string t = "graph.txt";
	if (xOverType == 3) parents.resize(4);
	else parents.resize(2);
	if (xOverType == 2) doKempeMutation = true;
	maxIterations = maxIterations * g.n;
	int** neighbors = new int* [g.n];
	makeAdjList(neighbors, g);
	numConfChecks = 0;
	vector<vector<int>> population(popSize, vector<int>(g.n));
	vector<int> popCosts(popSize);
	vector<int> osp(g.n), bestColouring(g.n);
	for (i = 0; i < popSize; i++) {
		for (int& num : popCosts) {
			num = INT_MAX;
		}

		uniform_int_distribution<int> dist(1, robot_info.size());
			for (int j = 0; j < g.n; j++) {
				if (task_info[j].status == 2) {
					task_info[j].robotid = dist(rng) - 1;
					population[i][j] = dist(rng);
				}
				else {
					population[i][j] = task_info[j].robotid + 1;
				}
			}

		vector<vector<task>> robotSchedule(robot_info.size());
		vector<task> sortedTasks = task_info;
		sort(sortedTasks.begin(), sortedTasks.end(), compareTasks);
		for (const task& taskss : sortedTasks) {
			int robotId = taskss.robotid;
			robotSchedule[robotId].push_back(taskss);
		}
		
		auto tempresult = GraphConfResolLS(g, population[i], targetCols, maxIterations, 0, neighbors, robotSchedule, task_info, robot_info, population);
		robotSchedule = get<0>(tempresult);
		population[i] = get<1>(tempresult);
		popCosts[i] = get<2>(tempresult);
		if (popCosts[i] < global_best)
		{
			global_best = popCosts[i];
			global_robotSchedule = robotSchedule;
			global_population = population[i];
		}

		if (numConfChecks >= maxChecks) {
			for (int j = 0; j < g.n; j++) osp[j] = global_population[j];
			break;
		}
	}

	int rIts = 0, oCost = 1, best = INT_MAX;
	auto end = chrono::high_resolution_clock::now();
	chrono::duration<double> elapsed = end - start;
	while (numConfChecks < maxChecks) {
		auto end2 = chrono::high_resolution_clock::now();
		uniform_real_distribution<double> crossdist(0.0, 1.0);
		doCrossover(xOverType, osp, parents, g, targetCols, population, task_info);
		for (int i = 0; i < task_info.size(); i++) {
			task_info[i].robotid = osp[i] - 1;
		}
		vector<vector<task>> robotSchedule(robot_info.size());
		vector<task> sortedTasks = task_info;
		sort(sortedTasks.begin(), sortedTasks.end(), compareTasks);
		for (const task& taskss : sortedTasks) {
			int robotId = taskss.robotid;
			robotSchedule[robotId].push_back(taskss);
		}
		auto oresult = GraphConfResolLS(g, osp, targetCols, maxIterations, 0, neighbors, robotSchedule, task_info, robot_info, population);
		oCost = get<2>(oresult);
		osp = get<1>(oresult);
		robotSchedule = get<0>(oresult);
		if (oCost < global_best)
		{
			global_best = oCost;
			global_robotSchedule = robotSchedule;
			global_population = osp;
		}
		replace(population, parents, osp, popCosts, g, oCost);
		rIts++;
	}
	for (int i = 0; i < g.n; i++) {
		task_info[i].robotid = global_population[i] - 1;
		bestColouring[i] = global_population[i] - 1;
	}

	ofstream solStrm;
	solStrm.open("solution.txt");
	solStrm << g.n << "\n";
	cout << g.n << endl;
	for (int i = 0; i < g.n; i++) {
		solStrm << bestColouring[i] << "\n"; 
		cout<< bestColouring[i] <<" ";
	}
	cout << endl;
	solStrm.close();
	return bestColouring;
}