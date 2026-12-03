// dijkstra.c - Dijkstra simple, O(n^2), suficiente para unos cuantos nodos
//
// 1) dist[origen] = 0 y los demas infinito.
// 2) Se toma el nodo no visitado con menor dist y se marca visitado.
// 3) Para cada vecino: si dist[u] + costo(u, v) < dist[v], se actualiza y se
//    guarda que se llego a v desde u (previo[v] = u).
// 4) Al final se reconstruye el camino del destino hacia atras con previo[].
#include "dijkstra.h"
#include <stdbool.h>

#define INF 1e30f

int dijkstra(int n, float costo[DIJ_MAX_NODOS][DIJ_MAX_NODOS],
             int origen, int destino, int camino[DIJ_MAX_NODOS], float *total) {
    float dist[DIJ_MAX_NODOS];
    int previo[DIJ_MAX_NODOS];
    bool visitado[DIJ_MAX_NODOS];

    for (int i = 0; i < n; i++) {
        dist[i] = INF;
        previo[i] = -1;
        visitado[i] = false;
    }
    dist[origen] = 0.0f;

    for (int k = 0; k < n; k++) {
        // nodo no visitado mas cercano
        int u = -1;
        for (int i = 0; i < n; i++)
            if (!visitado[i] && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0 || dist[u] >= INF) break;   // los que quedan no se alcanzan
        visitado[u] = true;
        if (u == destino) break;

        // relajar vecinos
        for (int v = 0; v < n; v++) {
            if (costo[u][v] < 0.0f || visitado[v]) continue;
            float d = dist[u] + costo[u][v];
            if (d < dist[v]) {
                dist[v] = d;
                previo[v] = u;
            }
        }
    }

    if (dist[destino] >= INF) return 0;

    // reconstruir de atras hacia adelante y voltear
    int tmp[DIJ_MAX_NODOS], m = 0;
    for (int v = destino; v != -1 && m < DIJ_MAX_NODOS; v = previo[v]) tmp[m++] = v;
    for (int i = 0; i < m; i++) camino[i] = tmp[m - 1 - i];
    if (total) *total = dist[destino];
    return m;
}
