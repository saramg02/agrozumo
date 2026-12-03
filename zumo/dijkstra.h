// dijkstra.h - Camino de menor costo en un grafo chico (matriz de costos)
#ifndef DIJKSTRA_H
#define DIJKSTRA_H

#define DIJ_MAX_NODOS 16
#define DIJ_SIN_ARISTA (-1.0f)

// costo[i][j] = costo de ir de i a j, o DIJ_SIN_ARISTA si no hay camino directo.
// Llena camino[] con los nodos de origen a destino y devuelve cuantos son
// (0 si no hay camino). total = costo del camino.
int dijkstra(int n, float costo[DIJ_MAX_NODOS][DIJ_MAX_NODOS],
             int origen, int destino, int camino[DIJ_MAX_NODOS], float *total);

#endif
