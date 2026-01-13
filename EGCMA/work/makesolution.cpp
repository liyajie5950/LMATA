#include "makesolution.h"

int ASSIGNED = INT_MIN;
inline
void swap(int& a, int& b) {
	int temp;
	temp = a; a = b; b = temp;
}
inline
bool colourIsFeasible(int v, vector< vector<int> >& sol, int c, vector<int>& colNode, vector< vector<int> >& adjList, Graph& g)
{
	int i;
	if (sol[c].size() > adjList[v].size()) {
		for (i = 0; i < adjList[v].size(); i++) {
			if (colNode[adjList[v][i]] == c) return false;
		}
		return true;
	}
	else {
		//check if any vertices in colour c are adjacent to v
		for (i = 0; i < sol[c].size(); i++) {
			if (g[v][sol[c][i]]) return false;
		}
		return true;
	}
}
inline
void assignAColourDSatur(bool& foundColour, vector< vector<int> >& candSol, vector<int>& permutation, int nodePos, vector<int>& satDeg, Graph& g, vector<int>& colNode, vector< vector<int> >& adjList)
{
	int i, j, c = 0, v = permutation[nodePos];
	bool alreadyAdj;

	while (c < candSol.size() && !foundColour) {
		//check if colour c is feasible for vertex v
		if (colourIsFeasible(v, candSol, c, colNode, adjList, g)) {
			foundColour = true;
			candSol[c].push_back(v);
			colNode[v] = c;
			for (i = 0; i < satDeg.size(); i++) {
				if (g[v][permutation[i]]) {
					alreadyAdj = false;
					j = 0;
					while (j < candSol[c].size() - 1 && !alreadyAdj) {
						if (g[candSol[c][j]][permutation[i]]) alreadyAdj = true;
						j++;
					}
					if (!alreadyAdj)
						satDeg[i]++;
				}
			}
		}
		c++;
	}
}
inline
void greedyCol(vector< vector<int> >& candSol, vector<int>& colNode, Graph& g, vector< vector<int> >& adjList)
{
	int i, r, j;
	vector<int> a(g.n);
	for (i = 0; i < g.n; i++) a[i] = i;
	for (i = g.n - 1; i >= 0; i--) {
		r = rand() % (i + 1);
		swap(a[i], a[r]);
	}

	candSol.clear();
	candSol.push_back(vector<int>());
	candSol[0].push_back(a[0]);
	colNode[a[0]] = 0;

	for (i = 1; i < g.n; i++) {
		for (j = 0; j < candSol.size(); j++) {
			if (colourIsFeasible(a[i], candSol, j, colNode, adjList, g)) {
				candSol[j].push_back(a[i]);
				colNode[a[i]] = j;
				break;
			}
		}
		if (j >= candSol.size()) {
			candSol.push_back(vector<int>());
			candSol.back().push_back(a[i]);
			colNode[a[i]] = candSol.size() - 1;
		}
	}
}
inline
void DSaturCol(vector< vector<int> >& candSol, vector<int>& colNode, Graph& g, vector< vector<int> >& adjList)
{
	int i, j, r;
	bool foundColour;

	vector<int> permutation(g.n);
	for (i = 0; i < g.n; i++)permutation[i] = i;
	for (i = permutation.size() - 1; i >= 0; i--) {
		r = rand() % (i + 1);
		swap(permutation[i], permutation[r]);
	}
	for (i = (permutation.size() - 1); i >= 0; i--) {
		for (j = 1; j <= i; j++) {
			if (adjList[permutation[j - 1]].size() > adjList[permutation[j]].size()) {
				swap(permutation[j - 1], permutation[j]);
			}
		}
	}

	vector<int> satDeg(permutation.size(), 0);

	candSol.clear();
	candSol.push_back(vector<int>());
	for (i = 0; i < colNode.size(); i++) colNode[i] = INT_MIN;

	candSol[0].push_back(permutation.back());
	colNode[permutation.back()] = 0;
	permutation.pop_back();
	satDeg.pop_back();
	for (i = 0; i < satDeg.size(); i++) {
		if (g[candSol[0][0]][permutation[i]]) {
			satDeg[i]++;
		}
	}

	int nodePos = 0, maxSat;
	while (!permutation.empty()) {
		maxSat = INT_MIN;
		for (i = 0; i < satDeg.size(); i++) {
			if (satDeg[i] >= maxSat) {
				maxSat = satDeg[i];
				nodePos = i;
			}
		}
		foundColour = false;
		assignAColourDSatur(foundColour, candSol, permutation, nodePos, satDeg, g, colNode, adjList);
		if (!foundColour) {
			candSol.push_back(vector<int>());
			candSol.back().push_back(permutation[nodePos]);
			colNode[permutation[nodePos]] = candSol.size() - 1;
			for (i = 0; i < permutation.size(); i++) {
				if (g[permutation[nodePos]][permutation[i]]) {
					satDeg[i]++;
				}
			}
		}
		permutation.erase(permutation.begin() + nodePos);
		satDeg.erase(satDeg.begin() + nodePos);
	}
}
int generateInitialK(Graph& g, int alg, vector<int>& bestColouring) {
	int i, j;

	vector< vector<int> > candSol, adjList(g.n, vector<int>());
	vector<int> colNode(g.n, INT_MAX);
	for (i = 0; i < g.n; i++) {
		for (j = 0; j < g.n; j++) {
			if (g[i][j] && i != j) {
				adjList[i].push_back(j);
			}
		}
	}

	if (alg == 1) DSaturCol(candSol, colNode, g, adjList);
	else greedyCol(candSol, colNode, g, adjList);
	for (i = 0; i < candSol.size(); i++) for (j = 0; j < candSol[i].size(); j++) bestColouring[candSol[i][j]] = i;
	return candSol.size();
}

inline
void updateColOptions(vector< vector<bool> >& availCols, vector<int>& numColOptions, Graph& g, int v, int col)
{
	int i;
	numColOptions[v] = ASSIGNED;
	for (i = 0; i < g.n; i++) {
		if (numColOptions[i] != ASSIGNED) {
			if (availCols[i][col] && g[i][v]) {
				availCols[i][col] = false;
				numColOptions[i]--;
			}
		}
	}
}
inline
bool coloursAvailable(vector<int>& colOptions)
{
	int i;
	for (i = 0; i < colOptions.size(); i++) {
		if (colOptions[i] >= 1)
			return true;
	}
	return false;
}
inline
int chooseNextNode(vector<int>& colOptions)
{
	int i;
	int minOptions = INT_MAX;
	vector<int> a;
	for (i = 0; i < colOptions.size(); i++) {
		if (colOptions[i] != ASSIGNED) {
			if (colOptions[i] >= 1) {
				if (colOptions[i] < minOptions) {
					a.clear();
					a.push_back(i);
					minOptions = colOptions[i];
				}
				else if (colOptions[i] == minOptions) {
					a.push_back(i);
				}
			}
		}
	}
	int x = rand() % a.size();
	return(a[x]);
}
inline
int assignToColour(vector< vector<bool> >& availCols, vector< vector<int> >& candSol, int k, int v)
{
	int c = 0;
	while (c < k) {
		if (availCols[v][c]) {
			candSol[c].push_back(v);
			return c;
		}
		c++;
	}
	return(-1);
}
void makeInitSolution(Graph& g, vector<int>& sol, int k, int verbose)
{
	int i, v, j, c;

	vector<int> numColOptions(g.n, k);
	vector< vector<bool> > availCols(g.n, vector<bool>(k, true));

	vector< vector<int> > candSol(k, vector<int>());

	v = rand() % g.n;
	c = assignToColour(availCols, candSol, k, v);
	updateColOptions(availCols, numColOptions, g, v, c);
	while (coloursAvailable(numColOptions)) {
		v = chooseNextNode(numColOptions);
		c = assignToColour(availCols, candSol, k, v);
		updateColOptions(availCols, numColOptions, g, v, c);
	}

	for (i = 0; i < g.n; i++) {
		if (numColOptions[i] == 0) {
			candSol[rand() % k].push_back(i);
		}
	}

	for (i = 0; i < k; i++) {
		for (j = 0; j < candSol[i].size(); j++) {
			sol[candSol[i][j]] = i + 1;
		}
	}
}

