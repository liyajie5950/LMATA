#include "manipulateArrays.h"

void initializeArrays(int**& nodesByColor, int**& conflicts, int**& tabuStatus, int*& nbcPosition, Graph& g, vector<int>& c, int k) {

	int n = g.n;

	nodesByColor = new int* [k + 1];
	conflicts = new int* [k + 1];
	for (int i = 0; i <= k; i++) {
		nodesByColor[i] = new int[n + 1];
		nodesByColor[i][0] = 0;
		conflicts[i] = new int[n + 1];
		for (int j = 0; j <= n; j++) {
			conflicts[i][j] = 0;
		}
	}

	tabuStatus = new int* [n];
	for (int i = 0; i < n; i++) {
		tabuStatus[i] = new int[k + 1];
		for (int j = 0; j <= k; j++) {
			tabuStatus[i][j] = 0;
		}
	}

	nbcPosition = new int[n];

	for (int i = 0; i < n; i++) {
		nodesByColor[c[i]][(nbcPosition[i] = ++nodesByColor[c[i]][0])] = i;
	}

	for (int i = 0; i < n; i++) {
		for (int j = 0; j < n; j++) {
			if (g[i][j] && i != j) {
				conflicts[c[j]][i]++;
			}
		}
	}
}

void moveNodeToColorForTabu(int bestNode, int bestColor, Graph& g, vector<int>& c, int** nodesByColor, int** conflicts, int* nbcPosition, int** neighbors,
	int* nodesInConflict, int* confPosition, int** tabuStatus, long totalIterations, int tabuTenure)
{
	int oldColor = c[bestNode];

	if (conflicts[oldColor][bestNode] && !(conflicts[bestColor][bestNode])) {
		confPosition[nodesInConflict[nodesInConflict[0]]] = confPosition[bestNode];
		nodesInConflict[confPosition[bestNode]] = nodesInConflict[nodesInConflict[0]--];
	}
	else {  
		if (!(conflicts[oldColor][bestNode]) && conflicts[bestColor][bestNode]) {
			nodesInConflict[(confPosition[bestNode] = ++nodesInConflict[0])] = bestNode;
		}
	}

	for (int i = 1; i <= neighbors[bestNode][0]; i++) {
		int nb = neighbors[bestNode][i];
		if ((--conflicts[oldColor][nb]) == 0 && c[nb] == oldColor) {

			confPosition[nodesInConflict[nodesInConflict[0]]] = confPosition[nb];
			nodesInConflict[confPosition[nb]] = nodesInConflict[nodesInConflict[0]--];
		}

		if ((++conflicts[bestColor][nb]) == 1 && c[nb] == bestColor) {

			nodesInConflict[(confPosition[nb] = ++nodesInConflict[0])] = nb;
		}
	}

	tabuStatus[bestNode][oldColor] = totalIterations + tabuTenure;
}

void freeArrays(int**& nodesByColor, int**& conflicts, int**& tabuStatus, int*& nbcPosition, int k, int n)
{
	for (int i = 0; i <= k; i++) {
		delete[] nodesByColor[i];
		delete[] conflicts[i];
	}
	for (int i = 0; i < n; i++) {
		delete[] tabuStatus[i];
	}
	delete[] nodesByColor;
	delete[] conflicts;
	delete[] tabuStatus;
	delete[] nbcPosition;
}




