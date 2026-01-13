#ifndef XOVER_INCLUDED
#define XOVER_INCLUDED

#include "Graph.h"
#include "evaluate.h"
#include "GraphConfResolLS.h"
#include "hungarian.h"
#include "Kempe.h"
#include <iostream>
#include <limits.h>
#include <stdlib.h>
#include <float.h>
#include <vector>
#include <random>
#include <vector>
#include <algorithm>
#include <numeric>
#include <random>
#include <ctime>
#include <fstream>

using namespace std;

void doCrossover(int xOverType, vector<int>& osp, vector<int>& parents, Graph& g, int k, vector<vector<int> >& population, vector<task>& task_info);

#endif