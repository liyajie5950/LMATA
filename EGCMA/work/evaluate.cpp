#include "evaluate.h"
#include "Graph.h"
#include <iostream>
#include <fstream>
#include <cstring>
#include <string>
#include <stdlib.h>
#include <vector>
#include <cstdlib>
#include <algorithm>

using namespace std;
extern double numConfChecks;
static double lastRecordedCheck = -1;
static int lastRecordedBest = -1;
int distance(int x1,int y1,int x2,int y2)
{
    return abs(x1 - x2) + abs(y1 - y2);
}

tuple<vector<vector<task>>,vector<int>, int>  makeAssign(vector<vector<task>> robotSchedule, vector<int> sol, vector<task>& task_info, vector<robot>& robot_info,Graph &g) {
	vector <vector<task>> robotupdataSchedule(robot_info.size());
	vector<bool> assign(robot_info.size(), false);
	int cost = 0;
	for (int i = 0; i < robotSchedule.size(); ++i) {

		if (robotSchedule[i].size() != 0) {
			vector<int> s2_indices;
			for (size_t j = 0; j < robotSchedule[i].size(); ++j) {
				if (robotSchedule[i][j].status == 2) {
					s2_indices.push_back(j);
				}
			}
			if (s2_indices.empty()) continue;

			int minDistance = INT_MAX;
			int closestRobotIdx = -1;
				for (int j = 0; j < robot_info.size(); ++j) {
					if (!assign[j]) {
						int distances = distance(robotSchedule[i][s2_indices[0]].start_index_x, robotSchedule[i][s2_indices[0]].start_index_y, robot_info[j].index_x, robot_info[j].index_y);
						if (distances < minDistance) {
							minDistance = distances;
							closestRobotIdx = j;
						}
					}
				}
				if (closestRobotIdx != -1) {
					for (int idx : s2_indices) {
						task& t2 = robotSchedule[i][idx];
						t2.robotid = robot_info[closestRobotIdx].id;
						task_info[t2.id].robotid = robot_info[closestRobotIdx].id;
						sol[t2.id] = robot_info[closestRobotIdx].id + 1;
						robotupdataSchedule[robot_info[closestRobotIdx].id].push_back(t2);
					}
				}
				assign[closestRobotIdx] = true;
			}
		}
	for (int i = 0; i < robotupdataSchedule.size(); ++i) {
		if (robotupdataSchedule.size() != 0) {
			for (int j = 0; j < robotupdataSchedule[i].size(); j++) {
				if (j == 0) {
					robotupdataSchedule[i][j].starttime = distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robot_info[robotupdataSchedule[i][j].robotid].index_x, robot_info[robotupdataSchedule[i][j].robotid].index_y);
					task_info[robotupdataSchedule[i][j].id].starttime = robotupdataSchedule[i][j].starttime;
					robotupdataSchedule[i][j].endtime = robotupdataSchedule[i][j].starttime + distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robotupdataSchedule[i][j].end_index_x, robotupdataSchedule[i][j].end_index_y);
					task_info[robotupdataSchedule[i][j].id].endtime = robotupdataSchedule[i][j].endtime;
					cost += task_info[robotupdataSchedule[i][j].id].endtime;
				}
				else {
						robotupdataSchedule[i][j].starttime = robotupdataSchedule[i][j - 1].endtime + distance(robotupdataSchedule[i][j - 1].end_index_x, robotupdataSchedule[i][j - 1].end_index_y, robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y);
						task_info[robotupdataSchedule[i][j].id].starttime = robotupdataSchedule[i][j].starttime;
						robotupdataSchedule[i][j].endtime = robotupdataSchedule[i][j].starttime + distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robotupdataSchedule[i][j].end_index_x, robotupdataSchedule[i][j].end_index_y);
						task_info[robotupdataSchedule[i][j].id].endtime = robotupdataSchedule[i][j].endtime;
						cost += distance(robotupdataSchedule[i][j - 1].end_index_x, robotupdataSchedule[i][j - 1].end_index_y, robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y) + distance(robotupdataSchedule[i][j].start_index_x, robotupdataSchedule[i][j].start_index_y, robotupdataSchedule[i][j].end_index_x, robotupdataSchedule[i][j].end_index_y);
				}
			}
		}
	}
	int conflictnum = 0;
	for (int i = 0; i < sol.size() - 1; i++) {
		for (int j = i + 1; j < sol.size(); j++) {
			if ((sol[i] == sol[j]) && g[i][j])
				conflictnum++;
		}
	}
	cost += conflictnum * 900;
	numConfChecks++;
	return make_tuple(robotupdataSchedule,sol,cost);
}



   