#include "Graph.h"
#include "inputGraph.h"
#include "GraphConfResolLS.h"
#include "makesolution.h"
#include "xover.h"
#include "diversity.h"
#include "evaluate.h"
#include "egcma.h"
#include <string.h>
#include <iostream>
#include <stdlib.h>
#include <fstream>
#include <stdio.h>
#include <time.h>
#include <limits.h>
#include <vector>
#include <iomanip>
#include <algorithm>
#include <chrono>
using namespace std;
#ifdef _MSC_VER
#define strtoull(x, y, z) _strtoui64(x, y, z)
#endif
vector<task> task_info;
vector<robot> robot_info;

int makespan = 0;
int cost = 0;
int ASS = INT_MIN;

double numConfChecks;

int main(int argc, char** argv) {

	int map_size = 15;

	CasesGen(map_size, task_info, robot_info);
	Graph g;
	
	int i, k, popSize = 10, maxIterations = 16, verbose = 5, randomSeed = 1, constructiveAlg = 1, targetCols = robot_info.size(), xOverType = 2;
	bool solFound = false, doKempeMutation = false, measuringDiversity = false;
	unsigned long long maxChecks = 10000;
	vector<int> parents;
	vector<int> ariv;
	string t = "graph.txt";
	inputDimacsGraph(g, t.c_str());
	
	int** neighbors = new int* [g.n];
	makeAdjList(neighbors, g);

	vector<int> solu;
	auto start = std::chrono::high_resolution_clock::now();
	solu = egcma(task_info, robot_info, g, maxChecks);
	auto end = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double> elapsed = end - start;

	std::ofstream timeFile("runtime\\runtime.txt", std::ios::app);
	if (timeFile.is_open()) {
		timeFile << "\nExecution Time: " << std::fixed << std::setprecision(4)
			<< elapsed.count() << " seconds" << std::endl;
		timeFile.close();
	}
	if (solu.size() == task_info.size()) {
		for (size_t i = 0; i < task_info.size(); ++i) {
			task_info[i].robotid = solu[i]; 
		}
	}
	else {
		std::cerr << "Error: Solution size mismatch!" << std::endl;
	}

	int m = robot_info.size();
	std::vector<int> mi(m, 0);
	for (const auto& t : task_info) {
		if (t.robotid >= 0 && t.robotid < m) {
			mi[t.robotid]++;
		}
	}
	double totalTasks = std::accumulate(mi.begin(), mi.end(), 0.0);
	double mu = totalTasks / m;

	double sumAbsoluteDeviation = 0.0;
	for (int i = 0; i < m; ++i) {
		sumAbsoluteDeviation += std::abs(mi[i] - mu);
	}
	double f2 = sumAbsoluteDeviation / m;

	std::ofstream loadFile("load\\load_balance.txt", std::ios::app);
	if (loadFile.is_open()) {
		loadFile << "\nf2_t: " << std::fixed << std::setprecision(4) << f2;
		loadFile << std::endl;
		loadFile.close();
	}

	return 0;
}