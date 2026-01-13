#pragma once
#include"evaluate.h"
#include "Graph.h"
#include "inputGraph.h"
#include "GraphConfResolLS.h"
#include "makesolution.h"
#include "xover.h"
#include "diversity.h"
#include <string.h>
#include <iostream>
#include <stdlib.h>
#include <fstream>
#include <stdio.h>
#include <time.h>
#include <limits.h>
#include <vector>
#include <iomanip>
#include<algorithm>
vector<int> egcma(vector<task> tasks, vector<robot>&robots, Graph& g,int maxchecks);
void makeAdjList(int** neighbors, Graph& g);
