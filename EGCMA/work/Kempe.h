#ifndef PETURB_H
#define PETURB_H

#include "Graph.h"
#include"evaluate.h"
#include <iostream>
#include <stdlib.h>
#include <iomanip>
#include <vector>

using namespace std;

void doRandomPeturbation(vector<int>& osp, int k, Graph& g, vector<task>& task_info);

#endif
