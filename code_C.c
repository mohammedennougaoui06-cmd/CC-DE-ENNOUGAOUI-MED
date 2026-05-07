#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <time.h>

/* Représente un drone avec son identifiant et ses coordonnées 3D */
struct Drone {
    int   id;
    float x;
    float y;
    float z;
};

/* Stocke les deux drones les plus proches et la distance qui les sépare */
struct ResultatPaire {
    int   id_drone_a;
    int   id_drone_b;
    float distance;
};

/* Retourne le carré de la distance entre deux drones (évite sqrt à chaque comparaison) */
static inline float dist2(const struct Drone *a, const struct Drone *b)
{
    float dx = a->x - b->x;
    float dy = a->y - b->y;
    float dz = a->z - b->z;
    return dx*dx + dy*dy + dz*dz;
}

/* Fusionne deux moitiés triées du tableau de pointeurs en une seule séquence ordonnée */
static void fusion(struct Drone **arr, struct Drone **tmp, int g, int m, int d)
{
    int i = g, j = m + 1, k = g;
    for (int l = 0; l <= d - g; l++)
        *(tmp + g + l) = *(arr + g + l);
    while (i <= m && j <= d) {
        if ((*(tmp + i))->x <= (*(tmp + j))->x)
            *(arr + k++) = *(tmp + i++);
        else
            *(arr + k++) = *(tmp + j++);
    }
    while (i <= m)
        *(arr + k++) = *(tmp + i++);
}

/* Tri fusion récursif : divise le tableau en deux, trie chaque moitié, puis fusionne */
static void tri(struct Drone **arr, struct Drone **tmp, int g, int d)
{
    if (g >= d) return;
    int m = g + (d - g) / 2;
    tri(arr, tmp, g, m);
    tri(arr, tmp, m + 1, d);
    fusion(arr, tmp, g, m, d);
}

/* Point d'entrée du tri : alloue le tampon auxiliaire, lance le tri, libère le tampon */
static int trier(struct Drone **arr, int n)
{
    struct Drone **tmp = malloc((size_t)n * sizeof(struct Drone *));
    if (!tmp) return -1;
    tri(arr, tmp, 0, n - 1);
    free(tmp);
    return 0;
}

/*
 * Trouve la paire de drones la plus proche en O(n log n).
 * Après le tri par X, on maintient une fenêtre glissante :
 * si l'écart horizontal seul dépasse déjà dmin, le drone est écarté.
 */
static void paire_proche(struct Drone **arr, int n, struct ResultatPaire *res)
{
    float dmin2 = FLT_MAX;
    int   debut = 0;
    res->id_drone_a = (*(arr + 0))->id;
    res->id_drone_b = (*(arr + 1))->id;

    for (int i = 1; i < n; i++) {
        struct Drone *di = *(arr + i);

        /* Évince les drones trop éloignés sur X pour être candidats */
        while (debut < i) {
            float dx = di->x - (*(arr + debut))->x;
            if (dx * dx >= dmin2) debut++;
            else break;
        }

        /* Compare avec les drones restants dans la fenêtre active */
        for (int j = debut; j < i; j++) {
            float d2 = dist2(di, *(arr + j));
            if (d2 < dmin2) {
                dmin2 = d2;
                res->id_drone_a = di->id;
                res->id_drone_b = (*(arr + j))->id;
            }
        }
    }
    res->distance = sqrtf(dmin2);
}

int main(void)
{
    const int N = 10000;
    srand((unsigned int)time(NULL));

    /* Allocation de l'entrepôt continu des N drones sur le tas */
    struct Drone *essaim = malloc((size_t)N * sizeof(struct Drone));
    if (!essaim) return EXIT_FAILURE;

    /* Tableau de pointeurs vers chaque drone, utilisé pour le tri */
    struct Drone **ptrs = malloc((size_t)N * sizeof(struct Drone *));
    if (!ptrs) { free(essaim); return EXIT_FAILURE; }

    /* Génération des positions aléatoires via arithmétique de pointeurs */
    struct Drone *c = essaim;
    for (int i = 0; i < N; i++, c++) {
        c->id = i;
        c->x  = (float)(rand() % 10000000) / 1000.0f;
        c->y  = (float)(rand() % 10000000) / 1000.0f;
        c->z  = (float)(rand() %  3000000) / 1000.0f;
    }

    /* Initialisation du tableau de pointeurs */
    for (int i = 0; i < N; i++)
        *(ptrs + i) = essaim + i;

    /* Tri par coordonnée X — O(n log n) */
    if (trier(ptrs, N) != 0) { free(ptrs); free(essaim); return EXIT_FAILURE; }

    /* Détection de la paire critique */
    struct ResultatPaire res = {0, 0, 0.0f};
    paire_proche(ptrs, N, &res);

    printf("Drone A : #%d\n", res.id_drone_a);
    printf("Drone B : #%d\n", res.id_drone_b);
    printf("Distance: %.4f m\n", res.distance);

    free(ptrs);
    free(essaim);
    return EXIT_SUCCESS;
}
