#include "GraphConfResolLS.h"
#include "manipulateArrays.h"
#include <iostream>
#include <stdlib.h>
#include <algorithm>
#include<chrono>
#include<fstream>
using namespace std;
vector<vector<int>> distancematric_robot_to_task;
vector<vector<int>> distancematric_taskend_to_taskstart;
vector<int> distancematric_taskself;
int neicounter = 0;
extern double numConfChecks;
static double lastRecordedCheck = -1;
static int lastRecordedBest = -1;
mt19937 rng(time(0));
bool comparetasks(const task& task1, const task& task2) {
	return task1.appear_time < task2.appear_time;
}

void CasesGen(int map_size, vector<task>& task_info, vector<robot>& robot_info) {

	string file = "task.txt";
	ifstream IN;
	IN.open(file);

	// Read total and completed tasks info

	int num_task, completed_tasks, pending_tasks;
	IN >> num_task;
	IN >> completed_tasks;
	IN >> pending_tasks;

	task_info.clear();
	task_info.resize(num_task);

	for (int i = 0; i < num_task; i++) {
		IN >> task_info[i].id >> task_info[i].appear_time >> task_info[i].start_index_x >> task_info[i].start_index_y >> task_info[i].end_index_x >> task_info[i].end_index_y;
		task_info[i].robotid = -1; 
		task_info[i].status = 2;
	}
	IN.close();
	if (completed_tasks != 0) {
		ifstream solFile("solution.txt");

		if (solFile.is_open()) {
			int tempcompleted;
			solFile >> tempcompleted;
			for (int i = 0; i < completed_tasks; i++) {
				int  robotId;
				solFile >> robotId;
				task_info[i].robotid = robotId;
				task_info[i].status = 1;
			}
			solFile.close();
		}
	}

	string file1 = "robot.txt";
	ifstream IN1;
	IN1.open(file1);
	int num_agents;
	IN1 >> num_agents;
	robot_info.resize(num_agents);
	for (int i = 0; i < num_agents; i++) {
		IN1 >> robot_info[i].id >> robot_info[i].index_x >> robot_info[i].index_y;
	}
	distancematric_robot_to_task.resize(num_agents, vector<int>(num_task, 0));
	distancematric_taskend_to_taskstart.resize(num_task, vector<int>(num_task, 0));
	distancematric_taskself.resize(num_task);
	for (int i = 0; i < num_agents; i++)
	{
		for (int j = 0; j < num_task; j++)
		{
			distancematric_robot_to_task[i][j] = distance(robot_info[i].index_x, robot_info[i].index_y, task_info[j].start_index_x, task_info[j].start_index_y);
		}
	}
	for (int i = 0; i < num_task; i++)
	{
		for (int j = 0; j < num_task; j++)
		{
			distancematric_taskend_to_taskstart[i][j] = distance(task_info[i].end_index_x, task_info[i].end_index_y, task_info[j].start_index_x, task_info[j].start_index_y);
			distancematric_taskself[i] = distance(task_info[i].start_index_x, task_info[i].start_index_y, task_info[i].end_index_x, task_info[i].end_index_y);
		}
	}
}

int calcostbyrobot(vector<task> robotupdataSchedule, vector<robot> robot_info) {
	int cost = 0;
	for (int j = 0; j < robotupdataSchedule.size(); ++j) {
		if (j == 0) {
			robotupdataSchedule[j].starttime = distance(robotupdataSchedule[j].start_index_x, robotupdataSchedule[j].start_index_y, robot_info[robotupdataSchedule[j].robotid].index_x, robot_info[robotupdataSchedule[j].robotid].index_y);
			robotupdataSchedule[j].endtime = robotupdataSchedule[j].starttime + distance(robotupdataSchedule[j].start_index_x, robotupdataSchedule[j].start_index_y, robotupdataSchedule[j].end_index_x, robotupdataSchedule[j].end_index_y);
			cost += robotupdataSchedule[j].endtime;
		}
		else {
			robotupdataSchedule[j].starttime = robotupdataSchedule[j - 1].endtime + distance(robotupdataSchedule[j - 1].end_index_x, robotupdataSchedule[j - 1].end_index_y, robotupdataSchedule[j].start_index_x, robotupdataSchedule[j].start_index_y);
			robotupdataSchedule[j].endtime = robotupdataSchedule[j].starttime + distance(robotupdataSchedule[j].start_index_x, robotupdataSchedule[j].start_index_y, robotupdataSchedule[j].end_index_x, robotupdataSchedule[j].end_index_y);
			int total = distance(robotupdataSchedule[j - 1].end_index_x, robotupdataSchedule[j - 1].end_index_y, robotupdataSchedule[j].start_index_x, robotupdataSchedule[j].start_index_y) + distance(robotupdataSchedule[j].start_index_x, robotupdataSchedule[j].start_index_y, robotupdataSchedule[j].end_index_x, robotupdataSchedule[j].end_index_y);
			cost += total;
		}
	}
	return cost;
}
tuple<vector<vector<task>>, vector<int>, int> ejection(vector<vector<task>> robotSchedule, vector<int> sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g, vector<vector<int>> population) {
	vector<vector<task>> robotupdataSchedule = robotSchedule;
	vector<task> overtimeTasks;
	int cost = 0;
	map<vector<int>, int> confusion;

	for (const auto& pop : population) {
		confusion[pop]++;
	}

	int totalPopulation = population.size();
	double ejection_rate = confusion[sol] / (population.size());
	uniform_real_distribution<double> ejectionDist(0.0, 1.0);

	map<int, int> colorConfusion;
	for (const auto& sol_elem : sol) {
		colorConfusion[sol_elem]++;
	}
	int totalTasks = sol.size();
	map<int, double> robotProb;
	for (const auto& entry : colorConfusion) {
		robotProb[entry.first] = static_cast<double>(entry.second) / totalTasks;
	}
	double colorPerplexity = 0.0;
	for (const auto& entry : robotProb) {
		if (entry.second > 0) {
			colorPerplexity -= entry.second * log(entry.second);
		}
	}
	colorPerplexity = exp(colorPerplexity);

	if (ejectionDist(rng) < ejection_rate) {
		for (int i = 0; i < robotupdataSchedule.size(); ++i) {
			if (robotupdataSchedule[i].size() != 0) {
				for (int j = 0; j < robotupdataSchedule[i].size(); j++) {
					if (robotupdataSchedule[i][j].status != 2) {
						continue;
					}
					if (j == 0) {
						robotupdataSchedule[i][j].starttime = distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robot_info[robotupdataSchedule[i][j].robotid].index_x, robot_info[robotupdataSchedule[i][j].robotid].index_y);
						task_info[robotupdataSchedule[i][j].id].starttime = robotupdataSchedule[i][j].starttime;
						robotupdataSchedule[i][j].endtime = robotupdataSchedule[i][j].starttime + distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robotupdataSchedule[i][j].end_index_x, robotupdataSchedule[i][j].end_index_y);
						task_info[robotupdataSchedule[i][j].id].endtime = robotupdataSchedule[i][j].endtime;
						cost += task_info[robotupdataSchedule[i][j].id].endtime;
						if (colorConfusion[robotupdataSchedule[i][j].robotid] > colorPerplexity) {
							if (robotupdataSchedule[i][j].status != 2) {
								continue;
							}
							task overtime_task = robotupdataSchedule[i][j];
							overtimeTasks.push_back(overtime_task);
							robotupdataSchedule[i].erase(robotupdataSchedule[i].begin() + j);
							j--;
							break;
						}
					}
					else {
						robotupdataSchedule[i][j].starttime = robotupdataSchedule[i][j - 1].endtime + distance(robotupdataSchedule[i][j - 1].end_index_x, robotupdataSchedule[i][j - 1].end_index_y, robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y);
						task_info[robotupdataSchedule[i][j].id].starttime = robotupdataSchedule[i][j].starttime;
						robotupdataSchedule[i][j].endtime = robotupdataSchedule[i][j].starttime + distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robotupdataSchedule[i][j].end_index_x, robotupdataSchedule[i][j].end_index_y);
						task_info[robotupdataSchedule[i][j].id].endtime = robotupdataSchedule[i][j].endtime;
						cost += distance(robotupdataSchedule[i][j - 1].end_index_x, robotupdataSchedule[i][j - 1].end_index_y, robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y) + distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robotupdataSchedule[i][j].end_index_x, robotupdataSchedule[i][j].end_index_y);
						if (colorConfusion[robotupdataSchedule[i][j].robotid] > colorPerplexity) {
							task overtime_task = robotupdataSchedule[i][j];
							overtimeTasks.push_back(overtime_task);
							robotupdataSchedule[i].erase(robotupdataSchedule[i].begin() + j);
							j--;
							break;
						}
					}
				}
			}
		}

		for (task& overtime_task : overtimeTasks) {
			bool reassigned = false;
			int minCost = INT_MAX;
			int bestPosition = -1;
			int bestRobot = -1;

			for (int k = 0; k < robot_info.size(); ++k) {
				bool conflict = false;
				for (auto& scheduledTask : robotupdataSchedule[k]) {
					if (g[overtime_task.id][scheduledTask.id]) {
						conflict = true;
						break;
					}
				}

				if (!conflict) {
					for (int pos = 0; pos <= robotupdataSchedule[k].size(); ++pos) {

						vector<task> tempSchedule = robotupdataSchedule[k];
						tempSchedule.insert(tempSchedule.begin() + pos, overtime_task);
						int tempcost = calcostbyrobot(tempSchedule, robot_info);
						vector<int> tempSol = sol;
						tempSol[overtime_task.id] = k + 1;
						int tempConfusion = confusion[tempSol];

						if (tempcost < minCost || (tempcost == minCost && tempConfusion < confusion[sol])) {
							minCost = tempcost;
							bestPosition = pos;
							bestRobot = k;
						}
					}
				}
			}

			if (bestRobot != -1) {
				robotupdataSchedule[bestRobot].insert(robotupdataSchedule[bestRobot].begin() + bestPosition, overtime_task);
				reassigned = true;
				sol[overtime_task.id] = bestRobot + 1;
			}
			else {
				int rndRobotIdx;
				do {
					rndRobotIdx = rand() % robot_info.size();
				} while (rndRobotIdx == overtime_task.robotid);

				vector<int> positions(robotupdataSchedule[rndRobotIdx].size() + 1);
				iota(positions.begin(), positions.end(), 0);
				random_shuffle(positions.begin(), positions.end());

				robotupdataSchedule[rndRobotIdx].insert(robotupdataSchedule[rndRobotIdx].begin() + positions[0], overtime_task);
				sol[overtime_task.id] = rndRobotIdx + 1;
			}
		}
	}
	auto data = makeAssign(robotupdataSchedule, sol, task_info, robot_info, g);
	robotupdataSchedule = get<0>(data);
	sol = get<1>(data);
	cost = get<2>(data);
	return make_tuple(robotupdataSchedule, sol, cost);
}

bool relocate(vector<vector<task>>& robotSchedule, vector<int>& sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g) {
	bool isImproved = false;
	int bestCostDecrease = 0;
	auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
	int old_cost = get<2>(data);

	vector<vector<task>> bestRobotSchedule;
	vector<int> bestSol;

	for (size_t i = 0; i < robotSchedule.size(); ++i) {
		for (size_t j = 0; j < robotSchedule[i].size(); ++j) {
			if (robotSchedule[i][j].status == 2) {
				continue;
			}
			task currentTask = robotSchedule[i][j];
			robotSchedule[i].erase(robotSchedule[i].begin() + j);

			for (size_t k = 0; k < robotSchedule.size(); ++k) {
				for (size_t l = 0; l <= robotSchedule[k].size(); ++l) {
					robotSchedule[k].insert(robotSchedule[k].begin() + l, currentTask);

					auto newData = makeAssign(robotSchedule, sol, task_info, robot_info, g);
					int new_cost = get<2>(newData);
					numConfChecks--;
					numConfChecks += (4.0 / sol.size());

					if (new_cost < old_cost) {
						int costDecrease = old_cost - new_cost;
						if (costDecrease > bestCostDecrease) {
							bestCostDecrease = costDecrease;
							isImproved = true;
							old_cost = new_cost;
							bestRobotSchedule = robotSchedule;
							bestSol = sol;
							return isImproved;
						}
					}
					robotSchedule[k].erase(robotSchedule[k].begin() + l);
				}
			}
			robotSchedule[i].insert(robotSchedule[i].begin() + j, currentTask);
		}
	}
	if (isImproved) {
		robotSchedule = bestRobotSchedule;
		sol = bestSol;
	}
	else neicounter++;
	return isImproved;
}

bool swap(vector<vector<task>>& robotSchedule, vector<int>& sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g) {
	bool improved = false;
	auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
	int oldCost = get<2>(data);

	for (int i = 0; i < robotSchedule.size(); ++i) {
		for (int j = 0; j < robotSchedule[i].size(); ++j) {
			if (robotSchedule[i][j].status != 2) continue;
			for (int k = i; k < robotSchedule.size(); ++k) {
				int startL = (k == i) ? j + 1 : 0;
				for (int l = startL; l < robotSchedule[k].size(); ++l) {
					if (robotSchedule[k][l].status != 2) continue;
					task temp = robotSchedule[i][j];
					robotSchedule[i][j] = robotSchedule[k][l];
					robotSchedule[k][l] = temp;

					auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
					int newCost = get<2>(data);
					numConfChecks--;
					numConfChecks += (4.0 / sol.size());
					if (newCost < oldCost) {
						improved = true;
						oldCost = newCost;
					}
					else {
						temp = robotSchedule[i][j];
						robotSchedule[i][j] = robotSchedule[k][l];
						robotSchedule[k][l] = temp;
					}
				}
			}
		}
		if (improved) break;
		else neicounter++;
	}
	return improved;
}
bool tryRelocateTasks(vector<task>& movedTasks, vector<vector<task>>& robotSchedule, vector<task>& task_info, vector<robot>& robot_info, Graph& g, int& oldCost, vector<int>& sol) {
	bool foundImprovement = false;
	for (int otherRobotIdx = 0; otherRobotIdx < robotSchedule.size(); ++otherRobotIdx) {
		for (int insertPos = 0; insertPos <= robotSchedule[otherRobotIdx].size(); ++insertPos) {
			robotSchedule[otherRobotIdx].insert(robotSchedule[otherRobotIdx].begin() + insertPos, movedTasks.begin(), movedTasks.end());

			auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
			int newCost = get<2>(data);
			numConfChecks--;
			numConfChecks += (4.0 / sol.size());

			if (newCost < oldCost) {
				oldCost = newCost;
				foundImprovement = true;
				break;
			}
			else {
				robotSchedule[otherRobotIdx].erase(robotSchedule[otherRobotIdx].begin() + insertPos, robotSchedule[otherRobotIdx].begin() + insertPos + movedTasks.size());
			}
		}

		if (foundImprovement) {
			break;
		}
	}

	return foundImprovement;
}
bool moverelocate(vector<vector<task>>& robotSchedule, vector<int>& sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g) {
	bool improved = false;
	auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
	int oldCost = get<2>(data);
	for (int robotIdx = 0; robotIdx < robotSchedule.size(); ++robotIdx) {
		if (robotSchedule[robotIdx].size() < 2) {
			continue;
		}
		for (int taskIdx = 0; taskIdx < robotSchedule[robotIdx].size() - 1; ++taskIdx) {
			if (robotSchedule[robotIdx][taskIdx].status != 2 ||
				robotSchedule[robotIdx][taskIdx + 1].status != 2) {
				continue;
			}
			vector<task> movedTasks = { robotSchedule[robotIdx][taskIdx], robotSchedule[robotIdx][taskIdx + 1] };
			robotSchedule[robotIdx].erase(robotSchedule[robotIdx].begin() + taskIdx, robotSchedule[robotIdx].begin() + taskIdx + 2);

			bool relocateSuccess = tryRelocateTasks(movedTasks, robotSchedule, task_info, robot_info, g, oldCost, sol);
			if (relocateSuccess) {
				improved = true;
				auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
				oldCost = get<2>(data);
				numConfChecks--;
				numConfChecks += (4.0 / sol.size());
				break;
			}
			else {
				robotSchedule[robotIdx].insert(robotSchedule[robotIdx].begin() + taskIdx, movedTasks.begin(), movedTasks.end());
			}
		}
		if (improved) break;
		else neicounter++;
	}
	return improved;
}

bool arcmoverelocate(vector<vector<task>>& robotSchedule, vector<int>& sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g) {
	bool improved = false;
	auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
	int oldCost = get<2>(data);

	for (int i = 0; i < robotSchedule.size(); ++i) {
		if (robotSchedule[i].size() < 2) continue;
		for (int j = 0; j < robotSchedule[i].size() - 1; ++j) {
			if (robotSchedule[i][j].status != 2 || robotSchedule[i][j + 1].status != 2) {
				continue;
			}
			for (int k = 0; k < robotSchedule.size(); ++k) {
				if (robotSchedule[k].size() < 2) continue;
				for (int l = 0; j != l && l < robotSchedule[k].size() - 1; ++l) {
					if (robotSchedule[k][l].status != 2 || robotSchedule[k][l + 1].status != 2) {
						continue;
					}
					swap(robotSchedule[i][j], robotSchedule[k][l]);
					swap(robotSchedule[i][j + 1], robotSchedule[k][l + 1]);

					auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
					int newCost = get<2>(data);
					if (newCost < oldCost) {
						oldCost = newCost;
						improved = true;
						break;
					}
					else {
						swap(robotSchedule[i][j], robotSchedule[k][l]);
						swap(robotSchedule[i][j + 1], robotSchedule[k][l + 1]);
					}
				}
				if (improved) break;
			}
			if (improved) break;
		}
		if (improved) break;
		else neicounter++;
	}
	return improved;
}



tuple<vector<vector<task>>, vector<int>, int>  vnd(vector<vector<task>>& robotSchedule, vector<int>& sol, vector<task>& task_info, vector<robot>& robot_info, Graph& g) {
	int neimax = 4;
	neicounter = 0;
	while (neicounter < neimax) {
		neicounter = 0;
		if (relocate(robotSchedule, sol, task_info, robot_info, g)) continue;
		if (swap(robotSchedule, sol, task_info, robot_info, g)) continue;
		if (moverelocate(robotSchedule, sol, task_info, robot_info, g)) continue;
		if (arcmoverelocate(robotSchedule, sol, task_info, robot_info, g)) continue;
	}
	auto data = makeAssign(robotSchedule, sol, task_info, robot_info, g);
	robotSchedule = get<0>(data);
	sol = get<1>(data);
	int cost = get<2>(data);
	return make_tuple(robotSchedule, sol, cost);
}

tuple<vector<vector<task>>, vector<int>, int> GraphConfResolLS(Graph& g, vector<int>& c, int k, int maxIterations, int verbose, int** neighbors, vector<vector<task>>& robotSchedule, vector<task>& task_info, vector<robot>& robot_info, vector<vector<int>> population)
{
	auto start = std::chrono::high_resolution_clock::now(); 
	int** nodesByColor; // Arrays of nodes for each color
	int* nbcPosition;   // Position of each node in the above array
	int** conflicts;   // Number of conflicts for each color and node
	int** tabuStatus;  // Tabu status for each node and color
	int* nodesInConflict = new int[g.n + 1];
	int* confPosition = new int[g.n];

	long totalIterations = 0;
	int incVerbose = 0;
	int totalConflicts = 0;
	int total_best = 0;
	if (verbose == 1) incVerbose = 10000;
	if (verbose == 2) incVerbose = 100;
	if (verbose > 2) incVerbose = 1;
	int nextVerbose = incVerbose;

	int tabuTenure = 5; 

	int local_best = INT_MAX;
	vector<int> local_population;
	vector<vector<task>> local_robotSchedule;
	auto result1 = vnd(robotSchedule, c, task_info, robot_info, g);
	c = get<1>(result1);
	auto result = ejection(robotSchedule, c, task_info, robot_info, g, population);
	vector<vector<task>> robotupdataSchedule = get<0>(result);
	vector<int> population1 = get<1>(result);
	c = population1;
	int old_cost = get<2>(result);
	if (old_cost < local_best)
	{
		local_best = old_cost;
		local_robotSchedule = robotupdataSchedule;
		local_population = population1;
	}
	
	initializeArrays(nodesByColor, conflicts, tabuStatus, nbcPosition, g, c, k);

	nodesInConflict[0] = 0;
	for (int i = 0; i < g.n; i++) {
		if (conflicts[c[i]][i] > 0) {
			totalConflicts += conflicts[c[i]][i];
			nodesInConflict[(confPosition[i] = ++nodesInConflict[0])] = i;
		}
	}
	totalConflicts /= 2;

	int bestSolutionValue = totalConflicts; // Number of conflicts

	if (bestSolutionValue == 0) {
		return make_tuple(local_robotSchedule, local_population, local_best);
	}

	int minSolutionValue = g.n;
	int maxSolutionValue = 0;
	while (totalIterations < maxIterations) {
		totalIterations++;
		int nc = nodesInConflict[0];

		int bestNode = -1, bestColor = -1, bestValue = g.n * g.n, iterator_best = INT_MAX;
		vector<vector<task>> ite_robotSchdule;
		vector<int> ite_population;
		int numBest = 0;

		// Try for every node in conflict
		for (int iNode = 1; iNode <= nodesInConflict[0]; iNode++) {
			int node = nodesInConflict[iNode];
			if (task_info[node].status == 1) continue;
			// to move it to every color except its existing one
			for (int color = 1; color <= k; color++) {
				if ((color != c[node]) && ((color - 1) != (c[node] - 1))) {
					int newValue = totalConflicts + conflicts[color][node] - conflicts[c[node]][node];
					task* taskToMove = nullptr;
					
					vector<vector<task>> robotupdataScheduletemp = robotupdataSchedule;
					vector<int> temp_c = c;
					if (robotupdataScheduletemp[c[node] - 1].size() == 1) break;
					if (taskToMove != nullptr) {
						auto& currentList = robotupdataScheduletemp[c[node] - 1];
						auto it = std::find_if(currentList.begin(), currentList.end(),
							[taskToMove](const task& t) { return &t == taskToMove; });
						auto& newList = robotupdataScheduletemp[color - 1];
						newList.push_back(std::move(*taskToMove));

						sort(robotupdataScheduletemp[color - 1].begin(), robotupdataScheduletemp[color - 1].end(), comparetasks);
						if (it != currentList.end()) {
							currentList.erase(it);
						}
					}

					temp_c[node] = color;
				
					auto new_result1 = vnd(robotupdataScheduletemp, temp_c, task_info, robot_info, g);
					robotupdataScheduletemp = get<0>(result1);
					temp_c = get<1>(result1);

					auto new_result = ejection(robotupdataScheduletemp, temp_c, task_info, robot_info, g, population);
					vector<vector<task>>new_robotSchdule = get<0>(new_result);
					vector<int> new_sol = get<1>(new_result);
					int new_cost = get<2>(new_result);
					
					if (newValue <= bestValue && color != c[node] && new_cost <= iterator_best) {
						if (newValue < bestValue && new_cost < iterator_best) {
							numBest = 0;
						}
						// Only consider the move if it is not tabu or leads to a new very best solution seen globally.
						if (tabuStatus[node][color] < totalIterations || (newValue < bestSolutionValue) || (new_cost < local_best)) {
							// Select the nth move with probability 1/n
							if ((rand() % (numBest + 1)) == 0) {//r.getInt(0,numBest)==0) {
								bestNode = node;
								bestColor = color;
								bestValue = newValue;
								local_best = new_cost;
								local_robotSchedule = new_robotSchdule;
								local_population = new_sol;
							}
							numBest++;  // Count the number of considered movess
						}
					}
				}
			}
		}

		// If no non tabu moves have been found, take any random move
		if (bestNode == -1) {
			
			vector<int> movableNodes;
			for (int i = 1; i <= nodesInConflict[0]; i++) {
				int n = nodesInConflict[i];
				if (task_info[n].status == 2) movableNodes.push_back(n);
			}

			if (!movableNodes.empty()) {
				bestNode = movableNodes[rand() % movableNodes.size()];
			}else {
				vector<int> allStatus2Nodes;
				for (int i = 0; i < g.n; i++) {
					if (task_info[i].status == 2) {
						allStatus2Nodes.push_back(i);
					}
				}

				if (!allStatus2Nodes.empty()) {
					bestNode = allStatus2Nodes[rand() % allStatus2Nodes.size()];
				}
				else {
					return make_tuple(local_robotSchedule, local_population, local_best);
				}
			}
			
			while ((bestColor = (rand() % k) + 1) == c[bestNode]) { /*numConfChecks++;*/ }
			
			task* taskToMove = nullptr;
			
			vector<vector<task>> robotupdataScheduletemp = robotupdataSchedule;
			vector<int> ctemp = c;
			if (robotupdataScheduletemp[c[bestNode] - 1].size() == 1) break;

			for (auto& task : robotupdataScheduletemp[c[bestNode] - 1]) {
				if (task.id == bestNode) {
					taskToMove = &task;
					break;
				}
			}
			if (taskToMove != nullptr) {
				auto& currentList = robotupdataScheduletemp[c[bestNode] - 1];
				auto it = std::find_if(currentList.begin(), currentList.end(),
					[taskToMove](const task& t) { return &t == taskToMove; });
				auto& newList = robotupdataScheduletemp[bestColor - 1];

				newList.push_back(move(*taskToMove)); 

				sort(robotupdataScheduletemp[bestColor - 1].begin(), robotupdataScheduletemp[bestColor - 1].end(), comparetasks);
				if (it != currentList.end()) {
					currentList.erase(it);
				}
			}
			
			ctemp[bestNode] = bestColor;
			auto iterator_result1 = vnd(robotupdataScheduletemp, ctemp, task_info, robot_info, g);
			robotupdataScheduletemp = get<0>(iterator_result1);
			ctemp = get<1>(iterator_result1);
			iterator_best = get<2>(iterator_result1);
			auto iterator_result = ejection(robotupdataScheduletemp, ctemp, task_info, robot_info, g, population);
			ite_robotSchdule = get<0>(iterator_result);
			ite_population = get<1>(iterator_result);
			iterator_best = get<2>(iterator_result);
			if (iterator_best < local_best) {
				local_best = iterator_best;
				local_population = ite_population;
				local_robotSchedule = ite_robotSchdule;
			}
			auto now = std::chrono::high_resolution_clock::now(); 
			std::chrono::duration<double> elapsed = now - start;
			if (elapsed.count() >= 3.0) {
				return make_tuple(local_robotSchedule, local_population, local_best);
			}
			bestValue = totalConflicts + conflicts[bestColor][bestNode] - conflicts[c[bestNode]][bestNode];
		}

		int tTenure = tabuTenure;

		task* taskToMove = nullptr;
		moveNodeToColorForTabu(bestNode, bestColor, g, c, nodesByColor, conflicts, nbcPosition, neighbors, nodesInConflict, confPosition, tabuStatus, totalIterations, tTenure);
		for (auto& task : robotSchedule[c[bestNode] - 1]) {
			if (task.id == bestNode) {
				taskToMove = &task;
				break;
			}
		}

		if (taskToMove != nullptr) {
			auto& currentList = robotSchedule[c[bestNode] - 1];
			auto it = std::find_if(currentList.begin(), currentList.end(),
				[taskToMove](const task& t) { return &t == taskToMove; });
			task_info[it->id].robotid = bestColor - 1;
			auto& newList = robotSchedule[bestColor - 1];

			newList.push_back(move(*taskToMove));

			sort(robotSchedule[bestColor - 1].begin(), robotSchedule[bestColor - 1].end(), comparetasks);
			if (it != currentList.end()) {
				currentList.erase(it);
			}
		}
		c[bestNode] = bestColor;
		task_info[bestNode].robotid = bestColor - 1;
		totalConflicts = bestValue;
		tabuTenure = (int)(0.6 * nc) + (rand() % 10);

		if ((totalConflicts < bestSolutionValue) && (iterator_best < local_best)) {
			bestSolutionValue = totalConflicts;
			local_best = iterator_best;
			local_robotSchedule = ite_robotSchdule;
			local_population = ite_population;

			if (bestSolutionValue == 0) {
				break;
			}
			minSolutionValue = g.n * g.n;
			maxSolutionValue = 0;
			nextVerbose = totalIterations;
		}

		if (totalIterations == nextVerbose && incVerbose) {
			nextVerbose += incVerbose;
		}

	}

	freeArrays(nodesByColor, conflicts, tabuStatus, nbcPosition, k, g.n);
	delete[] nodesInConflict;
	delete[] confPosition;
	return make_tuple(local_robotSchedule, local_population, local_best);
}




