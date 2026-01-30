/*
 * l1pf.h - L1 Path Finder v1.0
 *
 * Single-header C99 library for L1 (Manhattan distance) pathfinding on 2D grids.
 * Uses visibility graphs, BSP trees, and A* with landmark heuristics.
 *
 * USAGE:
 *   In ONE C/C++ file, define L1PF_IMPLEMENTATION before including:
 *     #define L1PF_IMPLEMENTATION
 *     #include "l1pf.h"
 *
 *   In all other files, just include normally:
 *     #include "l1pf.h"
 *
 * CONFIGURATION (define before including):
 *   L1PF_STATIC            - Make all functions static (for multiple instances)
 *   L1PF_MALLOC(sz)        - Custom allocator (default: malloc)
 *   L1PF_REALLOC(p, sz)    - Custom reallocator (default: realloc)
 *   L1PF_FREE(p)           - Custom deallocator (default: free)
 *   L1PF_ASSERT(x)         - Custom assertion (default: assert)
 *   L1PF_NUM_LANDMARKS     - Number of landmarks for heuristic (default: 16)
 *
 * EXAMPLE:
 *   // Create a 10x10 grid with some obstacles
 *   uint8_t grid[100] = {0};
 *   grid[5 * 10 + 3] = 1;  // obstacle at (5, 3)
 *
 *   l1pf_planner* planner = l1pf_create();
 *   l1pf_init(planner, l1pf_grid_from_u8(grid, 10, 10));
 *
 *   l1pf_path path;
 *   l1pf_path_init(&path);
 *   double dist = l1pf_search(planner, 9, 9, 0, 0, &path);
 *
 *   if (dist < L1PF_INFINITY) {
 *       printf("Path found with distance %.0f\n", dist);
 *       for (int i = 0; i < path.count; i++) {
 *           printf("  (%d, %d)\n", path.coords[i*2], path.coords[i*2+1]);
 *       }
 *   }
 *
 *   l1pf_path_free(&path);
 *   l1pf_destroy(planner);
 *
 * LICENSE:
 *   Public domain (or MIT license if required). See end of file for details.
 */

#ifndef L1PF_H_INCLUDED
#define L1PF_H_INCLUDED

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * SECTION 1: CONFIGURATION AND PORTABILITY
 * ============================================================================ */

#include <stddef.h>
#include <stdint.h>
#include <math.h>

/* C99 stdbool for C, native bool for C++ */
#ifndef __cplusplus
#include <stdbool.h>
#endif

/* Number of landmarks for heuristic computation */
#ifndef L1PF_NUM_LANDMARKS
#define L1PF_NUM_LANDMARKS 16
#endif

/* Infinity value for unreachable paths */
#define L1PF_INFINITY HUGE_VAL

/* API decoration */
#ifdef L1PF_STATIC
#define L1PF_API static
#else
#define L1PF_API extern
#endif

/* Internal function decoration */
#define L1PF_INTERNAL static

/* Inline hint */
#if defined(_MSC_VER)
#define L1PF_INLINE __inline
#else
#define L1PF_INLINE inline
#endif

/* Force inline for hot paths */
#if defined(_MSC_VER)
#define L1PF_ALWAYS_INLINE __forceinline
#elif defined(__GNUC__) || defined(__clang__)
#define L1PF_ALWAYS_INLINE __attribute__((always_inline)) inline
#else
#define L1PF_ALWAYS_INLINE inline
#endif

/* Restrict pointer hint */
#if defined(_MSC_VER)
#define L1PF_RESTRICT __restrict
#elif defined(__GNUC__) || defined(__clang__)
#define L1PF_RESTRICT __restrict__
#else
#define L1PF_RESTRICT
#endif

/* Branch prediction hints */
#if defined(__GNUC__) || defined(__clang__)
#define L1PF_LIKELY(x)   __builtin_expect(!!(x), 1)
#define L1PF_UNLIKELY(x) __builtin_expect(!!(x), 0)
#else
#define L1PF_LIKELY(x)   (x)
#define L1PF_UNLIKELY(x) (x)
#endif

/* ============================================================================
 * SECTION 2: PUBLIC API TYPES
 * ============================================================================ */

/* Opaque planner context */
typedef struct l1pf_planner l1pf_planner;

/* Grid accessor callback: returns non-zero if cell (x,y) is an obstacle */
typedef int (*l1pf_grid_get_fn)(void* user_data, int x, int y);

/* Grid view (non-owning reference to grid data) */
typedef struct l1pf_grid {
    int width;
    int height;
    l1pf_grid_get_fn get;
    void* user_data;
} l1pf_grid;

/* Path result */
typedef struct l1pf_path {
    int* coords;      /* [x0, y0, x1, y1, ...] from target to source */
    int count;        /* Number of waypoints */
    int capacity;     /* Allocated capacity */
} l1pf_path;

/* Error codes */
typedef enum l1pf_result {
    L1PF_OK = 0,
    L1PF_ERROR_OUT_OF_MEMORY = -1,
    L1PF_ERROR_INVALID_ARGUMENT = -2
} l1pf_result;

/* ============================================================================
 * SECTION 3: PUBLIC API FUNCTIONS
 * ============================================================================ */

/* --- Planner lifecycle --- */

/* Create a new planner. Returns NULL on allocation failure. */
L1PF_API l1pf_planner* l1pf_create(void);

/* Initialize planner from grid. Must be called before search. */
L1PF_API l1pf_result l1pf_init(l1pf_planner* planner, l1pf_grid grid);

/* Destroy planner and free all memory. */
L1PF_API void l1pf_destroy(l1pf_planner* planner);

/* --- Pathfinding --- */

/*
 * Search for shortest path from (source_x, source_y) to (target_x, target_y).
 * Returns path distance, or L1PF_INFINITY if no path exists.
 * If out_path is non-NULL, fills it with waypoint coordinates.
 */
L1PF_API double l1pf_search(
    l1pf_planner* planner,
    int target_x, int target_y,
    int source_x, int source_y,
    l1pf_path* out_path
);

/* --- Path management --- */

/* Initialize an empty path structure. */
L1PF_API void l1pf_path_init(l1pf_path* path);

/* Free path memory. */
L1PF_API void l1pf_path_free(l1pf_path* path);

/* Clear path for reuse (keeps allocated memory). */
L1PF_API void l1pf_path_clear(l1pf_path* path);

/* Reserve capacity for path coordinates.
 * For zero-allocation search, call this before l1pf_search with sufficient capacity.
 * Typical capacity: 2 * max_waypoints (each waypoint needs x and y). */
L1PF_API l1pf_result l1pf_path_reserve(l1pf_path* path, int capacity);

/* --- Grid utilities --- */

/*
 * Create grid view from uint8_t array (column-major: data[x * height + y]).
 * Non-zero values are treated as obstacles.
 */
L1PF_API l1pf_grid l1pf_grid_from_u8(const uint8_t* data, int width, int height);

/*
 * Create grid view from uint8_t array (row-major: data[y * width + x]).
 * Non-zero values are treated as obstacles.
 */
L1PF_API l1pf_grid l1pf_grid_from_u8_rowmajor(const uint8_t* data, int width, int height);

/* --- Query functions (for debugging/visualization) --- */

/* Returns number of visibility graph vertices. */
L1PF_API int l1pf_vertex_count(const l1pf_planner* planner);

/* Returns number of corners detected. */
L1PF_API int l1pf_corner_count(const l1pf_planner* planner);

/* Returns number of landmarks. */
L1PF_API int l1pf_landmark_count(const l1pf_planner* planner);

/* Get corner position by index. Returns 0 on success, -1 on invalid index. */
L1PF_API int l1pf_get_corner(const l1pf_planner* planner, int index, int* out_x, int* out_y);

/* Get vertex position by index. Returns 0 on success, -1 on invalid index. */
L1PF_API int l1pf_get_vertex(const l1pf_planner* planner, int index, int* out_x, int* out_y);

/* Get landmark position by index. Returns 0 on success, -1 on invalid index. */
L1PF_API int l1pf_get_landmark(const l1pf_planner* planner, int index, int* out_x, int* out_y);

/* Get number of edges for vertex at given index. */
L1PF_API int l1pf_vertex_edge_count(const l1pf_planner* planner, int vertex_index);

/* Get edge endpoint for vertex. Returns 0 on success, -1 on invalid index. */
L1PF_API int l1pf_get_vertex_edge(const l1pf_planner* planner, int vertex_index,
                                   int edge_index, int* out_x, int* out_y);

#ifdef __cplusplus
}
#endif

#endif /* L1PF_H_INCLUDED */

/* ============================================================================
 * IMPLEMENTATION
 * ============================================================================ */

#ifdef L1PF_IMPLEMENTATION

#include <stdlib.h>
#include <string.h>
#include <assert.h>

/* Custom allocators */
#ifndef L1PF_MALLOC
#define L1PF_MALLOC(sz) malloc(sz)
#endif
#ifndef L1PF_REALLOC
#define L1PF_REALLOC(p, sz) realloc(p, sz)
#endif
#ifndef L1PF_FREE
#define L1PF_FREE(p) free(p)
#endif
#ifndef L1PF_ASSERT
#define L1PF_ASSERT(x) assert(x)
#endif

/* ============================================================================
 * SECTION 4: INTERNAL DATA STRUCTURES
 * ============================================================================ */

/* Forward declarations */
typedef struct l1pf__vertex l1pf__vertex;
typedef struct l1pf__node l1pf__node;

/* Static constant array of INT_MAX for fast landmark_dist reset.
 * Using memcpy from this constant array is faster than a loop of 16 stores
 * because memcpy can be optimized to a few SIMD instructions. */
static const int l1pf__int_max_array[L1PF_NUM_LANDMARKS] = {
    INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX,
    INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX,
    INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX,
    INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX
};

/* --- Dynamic Array --- */
typedef struct l1pf__array {
    void* data;
    size_t count;
    size_t capacity;
    size_t elem_size;
} l1pf__array;

/* --- Vertex (heap node + graph vertex) --- */
struct l1pf__vertex {
    /* Coordinates */
    int x, y;

    /* Heap key (all L1 distances are integers)
     * weight uses 16:16 fixed point: upper 16 bits = f-value, lower 16 bits = heuristic
     * This orders by f-value with tie-breaking by heuristic.
     * g-value can be recovered as: g = (weight >> 16) - (weight & 0xFFFF) */
    int weight;

    /* Pairing heap pointers */
    l1pf__vertex* left;
    l1pf__vertex* right;
    l1pf__vertex* parent;

    /* Search state */
    int state;
    int component;
    uint32_t vertex_generation;  /* Generation counter for lazy state clearing */
    l1pf__vertex* pred;

    /* Adjacency list - indices into global edge pool */
    size_t edge_start;  /* Start index in edge pool */
    size_t edge_count;  /* Number of edges */

    /* Landmark distances (L1 distances are always integers) */
    int landmark[L1PF_NUM_LANDMARKS];
};

/* --- Vertex Pool (contiguous array for zero-allocation search) --- */
typedef struct l1pf__vertex_pool {
    l1pf__vertex* vertices;    /* Contiguous array of all vertices */
    size_t count;              /* Number of vertices in use */
    size_t capacity;           /* Allocated capacity */
} l1pf__vertex_pool;

/* --- Edge Pool (contiguous array for zero-allocation search) --- */
typedef struct l1pf__edge_pool {
    l1pf__vertex** edges;      /* Contiguous array of edge pointers */
    size_t count;              /* Number of edges in use */
    size_t capacity;           /* Allocated capacity */
} l1pf__edge_pool;

/* --- Node Pool (contiguous array of BSP nodes) --- */
typedef struct l1pf__node_pool {
    struct l1pf__node* nodes;  /* Contiguous array of nodes */
    size_t count;              /* Number of nodes in use */
    size_t capacity;           /* Allocated capacity */
} l1pf__node_pool;

/* --- Pointer Array Pool (for vertex pointer arrays in BSP tree) --- */
typedef struct l1pf__ptr_pool {
    l1pf__vertex** data;       /* Contiguous array of vertex pointers */
    size_t count;              /* Number of pointers in use */
    size_t capacity;           /* Allocated capacity */
} l1pf__ptr_pool;

/* --- Bucket Pool (for BSP buckets) --- */
typedef struct l1pf__bucket_pool {
    struct l1pf__bucket* buckets;  /* Contiguous array of buckets */
    size_t count;                  /* Number of buckets in use */
    size_t capacity;               /* Allocated capacity */
} l1pf__bucket_pool;

/* --- Hash Table Entry --- */
typedef struct l1pf__map_entry {
    int x, y;
    l1pf__vertex* vertex;
    uint32_t hash;
    bool occupied;
} l1pf__map_entry;

/* --- Vertex Map (hash table) --- */
typedef struct l1pf__vertex_map {
    l1pf__map_entry* entries;
    size_t capacity;
    size_t count;
} l1pf__vertex_map;

/* --- Corner (2D point) --- */
typedef struct l1pf__corner {
    int x, y;
} l1pf__corner;

/* --- Contour Segment --- */
typedef struct l1pf__segment {
    int start;
    int end;
    int direction;
    int height;
    bool visited;
    struct l1pf__segment* next;
    struct l1pf__segment* prev;
} l1pf__segment;

/* --- Contour Vertex --- */
typedef struct l1pf__contour_vertex {
    int x, y;
    l1pf__segment* segment;
    int orientation;
} l1pf__contour_vertex;

/* --- BSP Bucket (uses indices into ptr_pool) --- */
typedef struct l1pf__bucket {
    int y0, y1;
    l1pf__vertex* top;
    l1pf__vertex* bottom;
    /* Indices into ptr_pool for vertex pointer arrays */
    size_t left_start, left_count;
    size_t right_start, right_count;
    size_t on_start, on_count;
} l1pf__bucket;

/* --- BSP Tree Node (uses indices into pools) --- */
struct l1pf__node {
    int x;
    bool is_leaf;

    /* For internal nodes - indices into bucket_pool */
    size_t buckets_start, buckets_count;
    l1pf__node* left_child;
    l1pf__node* right_child;

    /* For leaf nodes - indices into ptr_pool */
    size_t verts_start, verts_count;
};

/* --- Geometry Context --- */
typedef struct l1pf__geometry {
    l1pf__array corners;  /* array of l1pf__corner */
    int* integral_image;
    int width;
    int height;
} l1pf__geometry;

/* --- Edge Pair (for construction phase) --- */
typedef struct l1pf__edge_pair {
    l1pf__vertex* u;
    l1pf__vertex* v;
} l1pf__edge_pair;

/* --- Graph Context --- */
typedef struct l1pf__graph {
    l1pf__vertex_pool vertex_pool;
    l1pf__edge_pool edge_pool;
    l1pf__array verts;      /* array of l1pf__vertex* (for iteration) */
    l1pf__array landmarks;  /* array of l1pf__vertex* */

    /* Temporary storage during construction (freed after finalize) */
    l1pf__array pending_edges;  /* array of l1pf__edge_pair */
    bool finalized;             /* true after edges are frozen */

    l1pf__vertex* target;
    l1pf__vertex* to_visit;
    l1pf__vertex* last_s;
    l1pf__vertex* last_t;

    int src_x, src_y;
    int dst_x, dst_y;
    int landmark_dist[L1PF_NUM_LANDMARKS];  /* L1 distances are always integers */
} l1pf__graph;

/* --- Main Planner Structure --- */
struct l1pf_planner {
    l1pf__geometry geometry;
    l1pf__graph graph;
    l1pf__vertex_map vertex_map;
    l1pf__node* root;
    l1pf__vertex* nil;  /* Sentinel node */

    /* BSP tree memory pools (all pre-allocated during init) */
    l1pf__node_pool node_pool;      /* Pool for BSP nodes */
    l1pf__bucket_pool bucket_pool;  /* Pool for BSP buckets */
    l1pf__ptr_pool ptr_pool;        /* Pool for vertex pointer arrays */

    /* Grid reference for stabbing queries */
    l1pf_grid grid;

    /* Generation counter for lazy state clearing (O(1) instead of O(visited)) */
    uint32_t generation;
};

/* ============================================================================
 * SECTION 5: DYNAMIC ARRAY IMPLEMENTATION
 * ============================================================================ */

L1PF_INTERNAL void l1pf__array_init(l1pf__array* arr, size_t elem_size) {
    arr->data = NULL;
    arr->count = 0;
    arr->capacity = 0;
    arr->elem_size = elem_size;
}

L1PF_INTERNAL void l1pf__array_free(l1pf__array* arr) {
    if (arr->data) {
        L1PF_FREE(arr->data);
        arr->data = NULL;
    }
    arr->count = 0;
    arr->capacity = 0;
}

L1PF_INTERNAL int l1pf__array_reserve(l1pf__array* arr, size_t capacity) {
    if (capacity <= arr->capacity) return 0;

    void* new_data = L1PF_REALLOC(arr->data, capacity * arr->elem_size);
    if (!new_data) return -1;

    arr->data = new_data;
    arr->capacity = capacity;
    return 0;
}

/* Push element onto array.
 * Inlined because it's called hundreds of times during preprocessing
 * and the function body is a simple bounds check + memcpy. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE int l1pf__array_push(l1pf__array* arr, const void* elem) {
    if (arr->count >= arr->capacity) {
        /* Growth factor 1.5x, but ensure at least +1 to handle small capacities
         * where capacity/2 truncates to 0 due to integer division */
        size_t new_cap = arr->capacity < 2 ? 8 : arr->capacity + arr->capacity / 2;
        if (l1pf__array_reserve(arr, new_cap) != 0) return -1;
    }
    memcpy((char*)arr->data + arr->count * arr->elem_size, elem, arr->elem_size);
    arr->count++;
    return 0;
}

/* Get element at index from array.
 * Inlined because it's called thousands of times in tight loops during
 * preprocessing and visibility checks. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE void* l1pf__array_get(l1pf__array* arr, size_t index) {
    L1PF_ASSERT(index < arr->count);
    return (char*)arr->data + index * arr->elem_size;
}

/* Get const element at index from array.
 * Inlined for same reasons as l1pf__array_get. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE const void* l1pf__array_get_const(const l1pf__array* arr, size_t index) {
    L1PF_ASSERT(index < arr->count);
    return (const char*)arr->data + index * arr->elem_size;
}

/* Typed array helper */
#define L1PF__ARRAY_GET_T(arr, index, type) \
    (*(type*)l1pf__array_get((arr), (index)))

/* ============================================================================
 * SECTION 6: VERTEX AND EDGE POOL IMPLEMENTATION
 * ============================================================================ */

L1PF_INTERNAL void l1pf__vertex_pool_init(l1pf__vertex_pool* pool) {
    pool->vertices = NULL;
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL void l1pf__vertex_pool_free(l1pf__vertex_pool* pool) {
    if (pool->vertices) {
        L1PF_FREE(pool->vertices);
        pool->vertices = NULL;
    }
    pool->count = 0;
    pool->capacity = 0;
}

/* Pre-allocate vertex pool with known capacity (call during init) */
L1PF_INTERNAL int l1pf__vertex_pool_reserve(l1pf__vertex_pool* pool, size_t capacity) {
    if (capacity <= pool->capacity) return 0;

    l1pf__vertex* new_verts = (l1pf__vertex*)L1PF_REALLOC(
        pool->vertices, capacity * sizeof(l1pf__vertex));
    if (!new_verts) return -1;

    /* Initialize new vertices - use memcpy for landmark array
     * which is faster than individual stores (vectorizes to SIMD) */
    for (size_t i = pool->capacity; i < capacity; i++) {
        memset(&new_verts[i], 0, sizeof(l1pf__vertex));
        memcpy(new_verts[i].landmark, l1pf__int_max_array, sizeof(l1pf__int_max_array));
    }

    pool->vertices = new_verts;
    pool->capacity = capacity;
    return 0;
}

/* Allocate next vertex from pool (no malloc during search).
 * Inlined because it's called during vertex creation in preprocessing. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__vertex_pool_alloc(l1pf__vertex_pool* pool, l1pf__vertex* nil) {
    if (L1PF_UNLIKELY(pool->count >= pool->capacity)) {
        /* Grow capacity - this only happens during init, not search */
        size_t new_cap = pool->capacity == 0 ? 64 : pool->capacity * 2;
        if (l1pf__vertex_pool_reserve(pool, new_cap) != 0) return NULL;
    }

    l1pf__vertex* v = &pool->vertices[pool->count++];

    /* Initialize heap pointers to NIL */
    v->left = nil;
    v->right = nil;
    v->parent = nil;

    return v;
}

/* Edge pool functions */
L1PF_INTERNAL void l1pf__edge_pool_init(l1pf__edge_pool* pool) {
    pool->edges = NULL;
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL void l1pf__edge_pool_free(l1pf__edge_pool* pool) {
    if (pool->edges) {
        L1PF_FREE(pool->edges);
        pool->edges = NULL;
    }
    pool->count = 0;
    pool->capacity = 0;
}

/* Pre-allocate edge pool with known capacity */
L1PF_INTERNAL int l1pf__edge_pool_reserve(l1pf__edge_pool* pool, size_t capacity) {
    if (capacity <= pool->capacity) return 0;

    l1pf__vertex** new_edges = (l1pf__vertex**)L1PF_REALLOC(
        pool->edges, capacity * sizeof(l1pf__vertex*));
    if (!new_edges) return -1;

    pool->edges = new_edges;
    pool->capacity = capacity;
    return 0;
}

/* ============================================================================
 * SECTION 6B: BSP TREE MEMORY POOLS
 * ============================================================================ */

/* Node pool functions */
L1PF_INTERNAL void l1pf__node_pool_init(l1pf__node_pool* pool) {
    pool->nodes = NULL;
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL void l1pf__node_pool_free(l1pf__node_pool* pool) {
    if (pool->nodes) {
        L1PF_FREE(pool->nodes);
        pool->nodes = NULL;
    }
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL int l1pf__node_pool_reserve(l1pf__node_pool* pool, size_t capacity) {
    if (capacity <= pool->capacity) return 0;

    l1pf__node* new_nodes = (l1pf__node*)L1PF_REALLOC(
        pool->nodes, capacity * sizeof(l1pf__node));
    if (!new_nodes) return -1;

    pool->nodes = new_nodes;
    pool->capacity = capacity;
    return 0;
}

/* Allocate next node from pool - callers must initialize all fields.
 * Inlined because it's called only in l1pf__make_leaf and l1pf__make_tree,
 * and the function body is trivial (bounds check + pointer arithmetic). */
L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__node* l1pf__node_pool_alloc(l1pf__node_pool* pool) {
    if (pool->count >= pool->capacity) return NULL;  /* No growth allowed */
    return &pool->nodes[pool->count++];
}

/* Bucket pool functions */
L1PF_INTERNAL void l1pf__bucket_pool_init(l1pf__bucket_pool* pool) {
    pool->buckets = NULL;
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL void l1pf__bucket_pool_free(l1pf__bucket_pool* pool) {
    if (pool->buckets) {
        L1PF_FREE(pool->buckets);
        pool->buckets = NULL;
    }
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL int l1pf__bucket_pool_reserve(l1pf__bucket_pool* pool, size_t capacity) {
    if (capacity <= pool->capacity) return 0;

    l1pf__bucket* new_buckets = (l1pf__bucket*)L1PF_REALLOC(
        pool->buckets, capacity * sizeof(l1pf__bucket));
    if (!new_buckets) return -1;

    pool->buckets = new_buckets;
    pool->capacity = capacity;
    return 0;
}

/* Allocate next bucket from pool - callers must initialize all fields.
 * Inlined because it's called only in l1pf__make_tree's bucket creation loop,
 * and the function body is trivial (bounds check + pointer arithmetic). */
L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__bucket* l1pf__bucket_pool_alloc(l1pf__bucket_pool* pool) {
    if (pool->count >= pool->capacity) return NULL;  /* No growth allowed */
    return &pool->buckets[pool->count++];
}

/* Pointer pool functions (for vertex pointer arrays) */
L1PF_INTERNAL void l1pf__ptr_pool_init(l1pf__ptr_pool* pool) {
    pool->data = NULL;
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL void l1pf__ptr_pool_free(l1pf__ptr_pool* pool) {
    if (pool->data) {
        L1PF_FREE(pool->data);
        pool->data = NULL;
    }
    pool->count = 0;
    pool->capacity = 0;
}

L1PF_INTERNAL int l1pf__ptr_pool_reserve(l1pf__ptr_pool* pool, size_t capacity) {
    if (capacity <= pool->capacity) return 0;

    l1pf__vertex** new_data = (l1pf__vertex**)L1PF_REALLOC(
        pool->data, capacity * sizeof(l1pf__vertex*));
    if (!new_data) return -1;

    pool->data = new_data;
    pool->capacity = capacity;
    return 0;
}

/* Allocate a slice of pointers from the pool, returns start index.
 * Inlined because it's called during bucket construction and is trivial. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE size_t l1pf__ptr_pool_alloc_slice(l1pf__ptr_pool* pool, size_t count) {
    if (pool->count + count > pool->capacity) return (size_t)-1;
    size_t start = pool->count;
    pool->count += count;
    return start;
}

/* ============================================================================
 * SECTION 7: HASH TABLE IMPLEMENTATION
 * ============================================================================ */

/* Hash coordinate pair using golden ratio mixing.
 * Inlined because it's called on every hash table lookup. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE uint32_t l1pf__hash_coord(int x, int y) {
    uint32_t h = (uint32_t)x;
    h ^= (uint32_t)y * 0x9e3779b9u + (h << 6) + (h >> 2);
    return h;
}

L1PF_INTERNAL void l1pf__vertex_map_init(l1pf__vertex_map* map) {
    map->entries = NULL;
    map->capacity = 0;
    map->count = 0;
}

L1PF_INTERNAL void l1pf__vertex_map_free(l1pf__vertex_map* map) {
    if (map->entries) {
        L1PF_FREE(map->entries);
        map->entries = NULL;
    }
    map->capacity = 0;
    map->count = 0;
}

L1PF_INTERNAL int l1pf__vertex_map_resize(l1pf__vertex_map* map, size_t new_capacity) {
    l1pf__map_entry* new_entries = (l1pf__map_entry*)L1PF_MALLOC(
        new_capacity * sizeof(l1pf__map_entry));
    if (!new_entries) return -1;

    /* Clear new entries */
    for (size_t i = 0; i < new_capacity; i++) {
        new_entries[i].occupied = false;
    }

    /* Rehash existing entries using power-of-2 masking */
    if (map->entries) {
        size_t new_mask = new_capacity - 1;
        for (size_t i = 0; i < map->capacity; i++) {
            if (map->entries[i].occupied) {
                uint32_t hash = map->entries[i].hash;
                size_t idx = hash & new_mask;
                while (new_entries[idx].occupied) {
                    idx = (idx + 1) & new_mask;
                }
                new_entries[idx] = map->entries[i];
            }
        }
        L1PF_FREE(map->entries);
    }

    map->entries = new_entries;
    map->capacity = new_capacity;
    return 0;
}

/* Get vertex from hash map by coordinates.
 * Inlined because it's called on every vertex lookup during preprocessing.
 * Uses power-of-2 masking instead of modulo for faster index computation. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__vertex_map_get(l1pf__vertex_map* map, int x, int y) {
    if (map->capacity == 0) return NULL;

    uint32_t hash = l1pf__hash_coord(x, y);
    size_t mask = map->capacity - 1;  /* Power-of-2 mask */
    size_t idx = hash & mask;

    while (map->entries[idx].occupied) {
        if (map->entries[idx].hash == hash &&
            map->entries[idx].x == x &&
            map->entries[idx].y == y) {
            return map->entries[idx].vertex;
        }
        idx = (idx + 1) & mask;
    }

    return NULL;
}

/* Set vertex in hash map by coordinates.
 * Inlined because it's called on every vertex creation during preprocessing.
 * Uses power-of-2 masking instead of modulo for faster index computation. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE int l1pf__vertex_map_set(l1pf__vertex_map* map, int x, int y, l1pf__vertex* v) {
    /* Resize if load factor > 70% (unlikely with pre-allocation) */
    if (L1PF_UNLIKELY(map->count * 10 >= map->capacity * 7)) {
        size_t new_cap = map->capacity == 0 ? 64 : map->capacity * 2;
        if (l1pf__vertex_map_resize(map, new_cap) != 0) return -1;
    }

    uint32_t hash = l1pf__hash_coord(x, y);
    size_t mask = map->capacity - 1;  /* Power-of-2 mask */
    size_t idx = hash & mask;

    while (map->entries[idx].occupied) {
        if (map->entries[idx].hash == hash &&
            map->entries[idx].x == x &&
            map->entries[idx].y == y) {
            /* Update existing */
            map->entries[idx].vertex = v;
            return 0;
        }
        idx = (idx + 1) & mask;
    }

    /* Insert new */
    map->entries[idx].x = x;
    map->entries[idx].y = y;
    map->entries[idx].vertex = v;
    map->entries[idx].hash = hash;
    map->entries[idx].occupied = true;
    map->count++;
    return 0;
}

/* ============================================================================
 * SECTION 8: PAIRING HEAP OPERATIONS
 * ============================================================================ */

L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__heap_link(
    l1pf__vertex* a, l1pf__vertex* b)
{
    l1pf__vertex* al = a->left;
    b->right = al;
    al->parent = b;
    b->parent = a;
    a->left = b;
    a->right = a->parent;  /* NIL */
    return a;
}

L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__heap_merge(
    l1pf__vertex* a, l1pf__vertex* b, l1pf__vertex* nil)
{
    if (L1PF_UNLIKELY(a == nil)) return b;
    if (L1PF_UNLIKELY(b == nil)) return a;

    if (a->weight < b->weight) {
        return l1pf__heap_link(a, b);
    } else {
        return l1pf__heap_link(b, a);
    }
}

/* Fast merge for heap_pop - caller guarantees both a and b are not nil */
L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__heap_merge_nonnull(
    l1pf__vertex* a, l1pf__vertex* b)
{
    if (a->weight < b->weight) {
        return l1pf__heap_link(a, b);
    } else {
        return l1pf__heap_link(b, a);
    }
}

L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__heap_push(
    l1pf__vertex* root, l1pf__vertex* node, l1pf__vertex* nil)
{
    if (L1PF_UNLIKELY(root == nil)) return node;

    /* In A* search, new nodes typically have higher weight than the min */
    if (L1PF_LIKELY(root->weight < node->weight)) {
        l1pf__vertex* l = root->left;
        node->right = l;
        l->parent = node;
        node->parent = root;
        root->left = node;
        return root;
    } else {
        l1pf__vertex* l = node->left;
        root->right = l;
        l->parent = root;
        root->parent = node;
        node->left = root;
        return node;
    }
}

L1PF_INTERNAL l1pf__vertex* l1pf__heap_pop(l1pf__vertex* root, l1pf__vertex* nil) {
    l1pf__vertex* p = root->left;
    root->left = nil;

    if (L1PF_UNLIKELY(p == nil)) return nil;

    l1pf__vertex* q = p->right;
    if (L1PF_UNLIKELY(q == nil)) {
        p->parent = nil;
        return p;
    }

    l1pf__vertex* r = q->right;
    if (L1PF_UNLIKELY(r == nil)) {
        l1pf__vertex* result;
        if (p->weight < q->weight) {
            l1pf__vertex* pl = p->left;
            q->right = pl;
            pl->parent = q;
            q->parent = p;
            p->left = q;
            result = p;
        } else {
            l1pf__vertex* ql = q->left;
            p->right = ql;
            ql->parent = p;
            p->parent = q;
            q->left = p;
            result = q;
        }
        result->right = nil;
        result->parent = nil;
        return result;
    }

    /* Special case: exactly 3 children (common case) */
    l1pf__vertex* s = r->right;
    if (L1PF_UNLIKELY(s == nil)) {
        /* Merge p,q first, then merge result with r */
        l1pf__vertex* pq = l1pf__heap_merge_nonnull(p, q);
        l1pf__vertex* result = l1pf__heap_merge(pq, r, nil);
        result->right = nil;
        result->parent = nil;
        return result;
    }

    /* General case: 4+ children - two-pass pairing with nil-check elision */
    root = p;
    for (;;) {
        q = root->right;
        if (q == nil) break;

        p = root;
        r = q->right;
        /* Both p and q are known non-nil here - use fast merge */
        l1pf__vertex* tail = l1pf__heap_merge_nonnull(p, q);
        root = tail;

        for (;;) {
            p = r;
            q = r->right;
            if (q == nil) break;
            r = q->right;
            /* Both p and q are known non-nil here - use fast merge */
            tail = tail->right = l1pf__heap_merge_nonnull(p, q);
        }
        tail->right = nil;
        if (p != nil) {
            p->right = root;
            root = p;
        }
    }
    root->parent = nil;
    return root;
}

L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__heap_decrease_key(
    l1pf__vertex* root, l1pf__vertex* p, l1pf__vertex* nil)
{
    l1pf__vertex* q = p->parent;
    if (L1PF_LIKELY(q->weight < p->weight)) {
        return root;
    }

    l1pf__vertex* r = p->right;
    r->parent = q;
    if (q->left == p) {
        q->left = r;
    } else {
        q->right = r;
    }

    if (root->weight <= p->weight) {
        l1pf__vertex* l = root->left;
        l->parent = p;
        p->right = l;
        root->left = p;
        p->parent = root;
        return root;
    } else {
        l1pf__vertex* l = p->left;
        root->right = l;
        l->parent = root;
        p->left = root;
        root->parent = p;
        p->right = nil;
        p->parent = nil;
        return p;
    }
}

/* ============================================================================
 * SECTION 9: GEOMETRY - INTEGRAL IMAGE AND STABBING QUERIES
 * ============================================================================ */

L1PF_INTERNAL void l1pf__geometry_init(l1pf__geometry* g) {
    l1pf__array_init(&g->corners, sizeof(l1pf__corner));
    g->integral_image = NULL;
    g->width = 0;
    g->height = 0;
}

L1PF_INTERNAL void l1pf__geometry_free(l1pf__geometry* g) {
    l1pf__array_free(&g->corners);
    if (g->integral_image) {
        L1PF_FREE(g->integral_image);
        g->integral_image = NULL;
    }
    g->width = 0;
    g->height = 0;
}

/* Phase 1: Create grid buffer with 0/1 values from grid.get (single pass)
 * This buffer is used for contour extraction before converting to integral image */
L1PF_INTERNAL int l1pf__geometry_create_grid_buffer(
    l1pf__geometry* g, l1pf_grid grid)
{
    int w = grid.width;
    int h = grid.height;

    g->width = w;
    g->height = h;
    g->integral_image = (int*)L1PF_MALLOC((size_t)w * (size_t)h * sizeof(int));
    if (!g->integral_image) return -1;

    int* img = g->integral_image;

    /* Fill buffer with 0/1 values - single pass through grid.get */
    for (int x = 0; x < w; x++) {
        int* col = img + x * h;
        for (int y = 0; y < h; y++) {
            col[y] = grid.get(grid.user_data, x, y) ? 1 : 0;
        }
    }

    return 0;
}

/* Phase 2: Compute integral image sums in-place from 0/1 buffer */
L1PF_INTERNAL void l1pf__geometry_compute_integral_sums(l1pf__geometry* g)
{
    int w = g->width;
    int h = g->height;
    int* img = g->integral_image;

    /* Cumulative sum along y (column-wise) */
    for (int x = 0; x < w; x++) {
        int* col = img + x * h;
        for (int y = 1; y < h; y++) {
            col[y] += col[y - 1];
        }
    }

    /* Cumulative sum along x - iterate column-wise for better cache locality */
    for (int x = 1; x < w; x++) {
        int* curr_col = img + x * h;
        int* prev_col = img + (x - 1) * h;
        for (int y = 0; y < h; y++) {
            curr_col[y] += prev_col[y];
        }
    }
}

/* Returns true if box contains an obstacle.
 * Directly computes indices with clamping done once per unique coordinate. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE bool l1pf__stab_box(
    const l1pf__geometry* g, int ax, int ay, int bx, int by)
{
    const int* img = g->integral_image;
    int w = g->width;
    int h = g->height;

    /* Compute lo/hi coordinates */
    int lox = (ax < bx ? ax : bx) - 1;  /* subtract 1 for integral image query */
    int loy = (ay < by ? ay : by) - 1;
    int hix = ax > bx ? ax : bx;
    int hiy = ay > by ? ay : by;

    /* Clamp each coordinate once */
    int cx0 = lox < 0 ? 0 : (lox >= w ? w - 1 : lox);
    int cx1 = hix < 0 ? 0 : (hix >= w ? w - 1 : hix);
    int cy0 = loy < 0 ? 0 : (loy >= h ? h - 1 : loy);
    int cy1 = hiy < 0 ? 0 : (hiy >= h ? h - 1 : hiy);

    /* Compute column offsets once */
    int col0 = cx0 * h;
    int col1 = cx1 * h;

    /* Read 4 values with pre-computed indices */
    int v00 = img[col0 + cy0];
    int v01 = img[col0 + cy1];
    int v10 = img[col1 + cy0];
    int v11 = img[col1 + cy1];

    /* Apply masks for out-of-bounds (x < 0 or y < 0 means value is 0) */
    int mx0 = ~(lox >> 31);  /* 0 if lox < 0, -1 otherwise */
    int my0 = ~(loy >> 31);  /* 0 if loy < 0, -1 otherwise */

    v00 &= mx0 & my0;        /* (lox, loy) - both can be negative */
    v01 &= mx0;              /* (lox, hiy) - only lox can be negative */
    v10 &= my0;              /* (hix, loy) - only loy can be negative */
    /* v11 always valid since hix >= 0 and hiy >= 0 */

    return (v00 - v01 - v10 + v11) > 0;
}

/* Horizontal ray stabbing - optimized for horizontal line queries */
L1PF_INTERNAL L1PF_ALWAYS_INLINE bool l1pf__stab_ray(
    const l1pf__geometry* g, int vx, int vy, int x)
{
    const int* img = g->integral_image;
    int w = g->width;
    int h = g->height;

    /* Compute lo/hi x coordinates */
    int lox = (vx < x ? vx : x) - 1;
    int hix = vx > x ? vx : x;
    int y0 = vy - 1;
    int y1 = vy;

    /* Clamp each unique coordinate once */
    int cx0 = lox < 0 ? 0 : (lox >= w ? w - 1 : lox);
    int cx1 = hix < 0 ? 0 : (hix >= w ? w - 1 : hix);
    int cy0 = y0 < 0 ? 0 : (y0 >= h ? h - 1 : y0);
    int cy1 = y1 >= h ? h - 1 : y1;  /* y1 = vy >= 0 always for valid corners */

    /* Compute column offsets once */
    int col0 = cx0 * h;
    int col1 = cx1 * h;

    /* Read 4 values */
    int v00 = img[col0 + cy0];
    int v01 = img[col0 + cy1];
    int v10 = img[col1 + cy0];
    int v11 = img[col1 + cy1];

    /* Apply masks for negative coordinates */
    int mx0 = ~(lox >> 31);
    int my0 = ~(y0 >> 31);

    v00 &= mx0 & my0;
    v01 &= mx0;
    v10 &= my0;

    return (v00 - v01 - v10 + v11) > 0;
}

/* Single tile stabbing - highly optimized for single cell queries */
L1PF_INTERNAL L1PF_ALWAYS_INLINE bool l1pf__stab_tile(
    const l1pf__geometry* g, int x, int y)
{
    const int* img = g->integral_image;
    int h = g->height;

    /* For a single tile at (x,y), we query corners (x-1,y-1), (x-1,y), (x,y-1), (x,y) */
    int x0 = x - 1;
    int y0 = y - 1;

    /* x and y are always valid (in bounds) for corner queries.
     * x0 and y0 might be -1 if x=0 or y=0. */
    int cx0 = x0 < 0 ? 0 : x0;
    int cy0 = y0 < 0 ? 0 : y0;

    /* Column offsets */
    int col0 = cx0 * h;
    int col1 = x * h;

    /* Read 4 values */
    int v00 = img[col0 + cy0];
    int v01 = img[col0 + y];
    int v10 = img[col1 + cy0];
    int v11 = img[col1 + y];

    /* Apply masks */
    int mx0 = ~(x0 >> 31);
    int my0 = ~(y0 >> 31);

    v00 &= mx0 & my0;
    v01 &= mx0;
    v10 &= my0;

    return (v00 - v01 - v10 + v11) > 0;
}

/* ============================================================================
 * SECTION 10: GEOMETRY - CONTOUR EXTRACTION
 * ============================================================================ */

/* Orientation test using integer arithmetic (matches robust-orientation sign convention).
 * Returns positive if (a, b, c) are counter-clockwise, negative if clockwise, zero if collinear.
 * Uses int64_t to avoid overflow for coordinates up to ~30 bits. */
L1PF_INTERNAL L1PF_INLINE int64_t l1pf__orient2d(
    int ax, int ay, int bx, int by, int cx, int cy)
{
    return (int64_t)(by - ay) * (cx - ax) - (int64_t)(bx - ax) * (cy - ay);
}

/* Comparator for corners by (x, y) */
L1PF_INTERNAL int l1pf__compare_corner_xy(const void* a, const void* b) {
    const l1pf__corner* ca = (const l1pf__corner*)a;
    const l1pf__corner* cb = (const l1pf__corner*)b;
    if (ca->x != cb->x) return ca->x - cb->x;
    return ca->y - cb->y;
}

/* Comparator for corners by (y, x) */
L1PF_INTERNAL int l1pf__compare_corner_yx(const void* a, const void* b) {
    const l1pf__corner* ca = (const l1pf__corner*)a;
    const l1pf__corner* cb = (const l1pf__corner*)b;
    if (ca->y != cb->y) return ca->y - cb->y;
    return ca->x - cb->x;
}

/* Comparator for contour vertices */
L1PF_INTERNAL int l1pf__compare_contour_vertex(const void* a, const void* b) {
    const l1pf__contour_vertex* va = (const l1pf__contour_vertex*)a;
    const l1pf__contour_vertex* vb = (const l1pf__contour_vertex*)b;
    if (va->x != vb->x) return va->x - vb->x;
    if (va->y != vb->y) return va->y - vb->y;
    return va->orientation - vb->orientation;
}

/* Get parallel contours (port of contour-2d)
 * Uses pre-filled buffer instead of grid.get for performance.
 * Buffer is stored column-major: buffer[x * buf_height + y] */
L1PF_INTERNAL int l1pf__get_parallel_contours(
    int n, int m,
    const int* buffer, int buf_height,
    bool transposed,
    int direction,
    l1pf__array* contours)  /* array of l1pf__segment */
{
    /* Buffer accessor based on transposition.
     * Not transposed: GET_CELL(i, j) accesses (i, j) = buffer[i * buf_height + j]
     * Transposed: GET_CELL(i, j) accesses (j, i) = buffer[j * buf_height + i] */
    #define GET_CELL(i, j) (transposed ? \
        buffer[(j) * buf_height + (i)] : \
        buffer[(i) * buf_height + (j)])

    bool a, b;
    int x0;

    /* Scan top row */
    a = false;
    x0 = 0;
    for (int j = 0; j < m; j++) {
        b = GET_CELL(0, j) != 0;
        if (b == a) continue;
        if (a) {
            l1pf__segment seg = {x0, j, direction, 0, false, NULL, NULL};
            if (l1pf__array_push(contours, &seg) != 0) return -1;
        }
        if (b) x0 = j;
        a = b;
    }
    if (a) {
        l1pf__segment seg = {x0, m, direction, 0, false, NULL, NULL};
        if (l1pf__array_push(contours, &seg) != 0) return -1;
    }

    /* Scan center rows */
    for (int i = 1; i < n; i++) {
        a = false;
        b = false;
        x0 = 0;
        bool c, d;

        for (int j = 0; j < m; j++) {
            c = GET_CELL(i - 1, j) != 0;
            d = GET_CELL(i, j) != 0;
            if (c == a && d == b) continue;

            if (a != b) {
                l1pf__segment seg;
                if (a) {
                    seg.start = j; seg.end = x0;
                } else {
                    seg.start = x0; seg.end = j;
                }
                seg.direction = direction;
                seg.height = i;
                seg.visited = false;
                seg.prev = NULL;
                seg.next = NULL;
                if (l1pf__array_push(contours, &seg) != 0) return -1;
            }
            if (c != d) x0 = j;
            a = c;
            b = d;
        }

        if (a != b) {
            l1pf__segment seg;
            if (a) {
                seg.start = m; seg.end = x0;
            } else {
                seg.start = x0; seg.end = m;
            }
            seg.direction = direction;
            seg.height = i;
            seg.visited = false;
            seg.prev = NULL;
            seg.next = NULL;
            if (l1pf__array_push(contours, &seg) != 0) return -1;
        }
    }

    /* Scan bottom row */
    a = false;
    x0 = 0;
    for (int j = 0; j < m; j++) {
        b = GET_CELL(n - 1, j) != 0;
        if (b == a) continue;
        if (a) {
            l1pf__segment seg;
            seg.start = j;
            seg.end = x0;
            seg.direction = direction;
            seg.height = n;
            seg.visited = false;
            seg.prev = NULL;
            seg.next = NULL;
            if (l1pf__array_push(contours, &seg) != 0) return -1;
        }
        if (b) x0 = j;
        a = b;
    }
    if (a) {
        l1pf__segment seg;
        seg.start = m;
        seg.end = x0;
        seg.direction = direction;
        seg.height = n;
        seg.visited = false;
        seg.prev = NULL;
        seg.next = NULL;
        if (l1pf__array_push(contours, &seg) != 0) return -1;
    }

    #undef GET_CELL
    return 0;
}

/* Get vertices from segments */
L1PF_INTERNAL int l1pf__get_contour_vertices(
    l1pf__array* contours,
    int direction,
    l1pf__array* vertices)  /* array of l1pf__contour_vertex */
{
    size_t n = contours->count;
    if (l1pf__array_reserve(vertices, n * 2) != 0) return -1;

    for (size_t i = 0; i < n; i++) {
        l1pf__segment* h = (l1pf__segment*)l1pf__array_get(contours, i);
        l1pf__contour_vertex v0, v1;

        if (direction == 0) {
            v0.x = h->start; v0.y = h->height; v0.segment = h; v0.orientation = 0;
            v1.x = h->end; v1.y = h->height; v1.segment = h; v1.orientation = 1;
        } else {
            v0.x = h->height; v0.y = h->start; v0.segment = h; v0.orientation = 0;
            v1.x = h->height; v1.y = h->end; v1.segment = h; v1.orientation = 1;
        }

        if (l1pf__array_push(vertices, &v0) != 0) return -1;
        if (l1pf__array_push(vertices, &v1) != 0) return -1;
    }

    return 0;
}

/* Walk contour loop */
L1PF_INTERNAL int l1pf__walk_contour(
    l1pf__segment* start,
    l1pf__array* result)  /* array of l1pf__corner (x, y) */
{
    l1pf__segment* v = start;

    while (!v->visited) {
        v->visited = true;
        l1pf__corner pt;
        if (v->direction) {
            pt.x = v->height;
            pt.y = v->end;
        } else {
            pt.x = v->start;
            pt.y = v->height;
        }
        if (l1pf__array_push(result, &pt) != 0) return -1;
        v = v->prev;
    }

    return 0;
}

/* Extract all contour loops from grid buffer (no grid.get calls) */
L1PF_INTERNAL int l1pf__get_contours(
    const int* buffer, int width, int height,
    l1pf__array* loops,  /* array of l1pf__array (each is array of l1pf__corner) */
    l1pf__array* h_segments,
    l1pf__array* v_segments)
{
    int n = height;  /* transposed */
    int m = width;

    /* Get horizontal contours (transposed grid) */
    if (l1pf__get_parallel_contours(n, m, buffer, height, true, 0, h_segments) != 0)
        return -1;

    /* Get vertical contours (double transposed = transposed m,n) */
    if (l1pf__get_parallel_contours(m, n, buffer, height, false, 1, v_segments) != 0)
        return -1;

    /* Get vertices from segments */
    l1pf__array h_verts, v_verts;
    l1pf__array_init(&h_verts, sizeof(l1pf__contour_vertex));
    l1pf__array_init(&v_verts, sizeof(l1pf__contour_vertex));

    if (l1pf__get_contour_vertices(h_segments, 0, &h_verts) != 0) goto fail;
    if (l1pf__get_contour_vertices(v_segments, 1, &v_verts) != 0) goto fail;

    /* Sort vertices */
    qsort(h_verts.data, h_verts.count, sizeof(l1pf__contour_vertex),
          l1pf__compare_contour_vertex);
    qsort(v_verts.data, v_verts.count, sizeof(l1pf__contour_vertex),
          l1pf__compare_contour_vertex);

    /* Glue horizontal and vertical vertices */
    {
    size_t nv = h_verts.count;
    for (size_t i = 0; i < nv; i++) {
        l1pf__contour_vertex* h = (l1pf__contour_vertex*)l1pf__array_get(&h_verts, i);
        l1pf__contour_vertex* v = (l1pf__contour_vertex*)l1pf__array_get(&v_verts, i);

        if (h->orientation) {
            h->segment->next = v->segment;
            v->segment->prev = h->segment;
        } else {
            h->segment->prev = v->segment;
            v->segment->next = h->segment;
        }
    }
    }

    /* Walk loops */
    for (size_t i = 0; i < h_segments->count; i++) {
        l1pf__segment* seg = (l1pf__segment*)l1pf__array_get(h_segments, i);
        if (!seg->visited) {
            l1pf__array loop;
            l1pf__array_init(&loop, sizeof(l1pf__corner));
            if (l1pf__walk_contour(seg, &loop) != 0) {
                l1pf__array_free(&loop);
                goto fail;
            }
            if (l1pf__array_push(loops, &loop) != 0) {
                l1pf__array_free(&loop);
                goto fail;
            }
        }
    }

    l1pf__array_free(&h_verts);
    l1pf__array_free(&v_verts);
    return 0;

fail:
    l1pf__array_free(&h_verts);
    l1pf__array_free(&v_verts);
    return -1;
}

/* Extract corners from contours using pre-filled grid buffer (no grid.get calls) */
L1PF_INTERNAL int l1pf__extract_corners(l1pf__geometry* g)
{
    l1pf__array loops;
    l1pf__array h_segments, v_segments;
    const int* buffer = g->integral_image;  /* Still contains 0/1 values at this point */
    int width = g->width;
    int height = g->height;

    l1pf__array_init(&loops, sizeof(l1pf__array));
    l1pf__array_init(&h_segments, sizeof(l1pf__segment));
    l1pf__array_init(&v_segments, sizeof(l1pf__segment));

    if (l1pf__get_contours(buffer, width, height, &loops, &h_segments, &v_segments) != 0) {
        goto fail;
    }

    /* Extract corners from loops */
    for (size_t li = 0; li < loops.count; li++) {
        l1pf__array* polygon = (l1pf__array*)l1pf__array_get(&loops, li);
        int n = (int)polygon->count;
        if (n < 3) continue;

        for (size_t i = 0; i < (size_t)n; i++) {
            l1pf__corner* a = (l1pf__corner*)l1pf__array_get(polygon, (i + (size_t)n - 1) % (size_t)n);
            l1pf__corner* b = (l1pf__corner*)l1pf__array_get(polygon, i);
            l1pf__corner* c = (l1pf__corner*)l1pf__array_get(polygon, (i + 1) % (size_t)n);

            /* Check orientation (matches JS: orient(a, b, c) > 0) */
            if (l1pf__orient2d(a->x, a->y, b->x, b->y, c->x, c->y) > 0) {
                /* Calculate offset */
                int diff0 = (b->x - a->x != 0) ? (b->x - a->x) : (b->x - c->x);
                int diff1 = (b->y - a->y != 0) ? (b->y - a->y) : (b->y - c->y);

                int sign0 = (diff0 > 0) ? 1 : ((diff0 < 0) ? -1 : 0);
                int sign1 = (diff1 > 0) ? 1 : ((diff1 < 0) ? -1 : 0);

                int ox = b->x + (sign0 < 0 ? sign0 : 0);
                int oy = b->y + (sign1 < 0 ? sign1 : 0);

                /* Check bounds and that cell is not obstacle (read from buffer) */
                if (ox >= 0 && ox < width &&
                    oy >= 0 && oy < height &&
                    !buffer[ox * height + oy]) {
                    l1pf__corner corner = {ox, oy};
                    if (l1pf__array_push(&g->corners, &corner) != 0) goto fail;
                }
            }
        }
    }

    /* Remove duplicates */
    if (g->corners.count > 0) {
        qsort(g->corners.data, g->corners.count, sizeof(l1pf__corner),
              l1pf__compare_corner_xy);

        /* Unique in place */
        size_t write = 0;
        for (size_t read = 0; read < g->corners.count; read++) {
            l1pf__corner* curr = (l1pf__corner*)l1pf__array_get(&g->corners, read);
            if (write == 0) {
                write++;
            } else {
                l1pf__corner* prev = (l1pf__corner*)l1pf__array_get(&g->corners, write - 1);
                if (curr->x != prev->x || curr->y != prev->y) {
                    if (write != read) {
                        *(l1pf__corner*)l1pf__array_get(&g->corners, write) = *curr;
                    }
                    write++;
                }
            }
        }
        g->corners.count = write;
    }

    /* Cleanup */
    for (size_t i = 0; i < loops.count; i++) {
        l1pf__array_free((l1pf__array*)l1pf__array_get(&loops, i));
    }
    l1pf__array_free(&loops);
    l1pf__array_free(&h_segments);
    l1pf__array_free(&v_segments);
    return 0;

fail:
    for (size_t i = 0; i < loops.count; i++) {
        l1pf__array_free((l1pf__array*)l1pf__array_get(&loops, i));
    }
    l1pf__array_free(&loops);
    l1pf__array_free(&h_segments);
    l1pf__array_free(&v_segments);
    return -1;
}

/* ============================================================================
 * SECTION 11: GRAPH IMPLEMENTATION
 * ============================================================================ */

L1PF_INTERNAL void l1pf__graph_init(l1pf__graph* g) {
    l1pf__vertex_pool_init(&g->vertex_pool);
    l1pf__edge_pool_init(&g->edge_pool);
    l1pf__array_init(&g->verts, sizeof(l1pf__vertex*));
    l1pf__array_init(&g->landmarks, sizeof(l1pf__vertex*));
    l1pf__array_init(&g->pending_edges, sizeof(l1pf__edge_pair));
    g->finalized = false;
    g->target = NULL;
    g->to_visit = NULL;
    g->last_s = NULL;
    g->last_t = NULL;
    g->src_x = g->src_y = 0;
    g->dst_x = g->dst_y = 0;
    /* Fast reset using memcpy from static constant array (see l1pf__int_max_array) */
    memcpy(g->landmark_dist, l1pf__int_max_array, sizeof(g->landmark_dist));
}

L1PF_INTERNAL void l1pf__graph_free(l1pf__graph* g) {
    l1pf__vertex_pool_free(&g->vertex_pool);
    l1pf__edge_pool_free(&g->edge_pool);
    l1pf__array_free(&g->verts);
    l1pf__array_free(&g->landmarks);
    l1pf__array_free(&g->pending_edges);
}

/* Create a new vertex in the graph.
 * Inlined because it's called during vertex creation in preprocessing. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__graph_create_vertex(
    l1pf__graph* g, int x, int y, l1pf__vertex* nil)
{
    l1pf__vertex* v = l1pf__vertex_pool_alloc(&g->vertex_pool, nil);
    if (!v) return NULL;

    v->x = x;
    v->y = y;
    v->edge_start = 0;
    v->edge_count = 0;

    if (l1pf__array_push(&g->verts, &v) != 0) return NULL;
    return v;
}

/* Queue edge for later processing (called during construction).
 * Inlined because it's called thousands of times during visibility graph construction. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE void l1pf__graph_add_edge(l1pf__graph* g, l1pf__vertex* u, l1pf__vertex* v) {
    l1pf__edge_pair pair = {u, v};
    l1pf__array_push(&g->pending_edges, &pair);
    /* Count edges for later allocation */
    u->edge_count++;
    v->edge_count++;
}

/* Finalize graph: convert pending edges to contiguous storage */
L1PF_INTERNAL int l1pf__graph_finalize(l1pf__graph* g) {
    if (g->finalized) return 0;

    /* Calculate total edges (each pair contributes 2 directed edges) */
    size_t total_edges = 0;
    for (size_t i = 0; i < g->verts.count; i++) {
        l1pf__vertex* v = L1PF__ARRAY_GET_T(&g->verts, i, l1pf__vertex*);
        total_edges += v->edge_count;
    }

    /* Reserve edge pool */
    if (l1pf__edge_pool_reserve(&g->edge_pool, total_edges) != 0) return -1;

    /* Compute edge_start offsets (prefix sum) */
    size_t offset = 0;
    for (size_t i = 0; i < g->verts.count; i++) {
        l1pf__vertex* v = L1PF__ARRAY_GET_T(&g->verts, i, l1pf__vertex*);
        v->edge_start = offset;
        offset += v->edge_count;
        v->edge_count = 0;  /* Reset for filling phase */
    }

    /* Fill edges from pending pairs */
    for (size_t i = 0; i < g->pending_edges.count; i++) {
        l1pf__edge_pair* pair = (l1pf__edge_pair*)l1pf__array_get(&g->pending_edges, i);
        l1pf__vertex* u = pair->u;
        l1pf__vertex* v = pair->v;

        /* Add v to u's adjacency list */
        g->edge_pool.edges[u->edge_start + u->edge_count++] = v;
        /* Add u to v's adjacency list */
        g->edge_pool.edges[v->edge_start + v->edge_count++] = u;
    }
    g->edge_pool.count = total_edges;

    /* Free temporary storage */
    l1pf__array_free(&g->pending_edges);
    g->finalized = true;

    return 0;
}

/* Heuristic function with landmark distances (pure integer arithmetic) */
L1PF_INTERNAL L1PF_ALWAYS_INLINE int l1pf__heuristic(
    const int* L1PF_RESTRICT tdist,
    int tx, int ty,
    const l1pf__vertex* node)
{
    int pi = abs(node->x - tx) + abs(node->y - ty);
    const int* L1PF_RESTRICT nd = node->landmark;

    /* Manual unroll for L1PF_NUM_LANDMARKS = 16 */
    #define L1PF__IMAX(a, b) ((a) > (b) ? (a) : (b))
    #define L1PF__IMAX4(a, b, c, d) L1PF__IMAX(L1PF__IMAX(a, b), L1PF__IMAX(c, d))

    int m0 = tdist[0] - nd[0];
    int m1 = tdist[1] - nd[1];
    int m2 = tdist[2] - nd[2];
    int m3 = tdist[3] - nd[3];
    pi = L1PF__IMAX(pi, L1PF__IMAX4(m0, m1, m2, m3));

    m0 = tdist[4] - nd[4];
    m1 = tdist[5] - nd[5];
    m2 = tdist[6] - nd[6];
    m3 = tdist[7] - nd[7];
    pi = L1PF__IMAX(pi, L1PF__IMAX4(m0, m1, m2, m3));

    m0 = tdist[8] - nd[8];
    m1 = tdist[9] - nd[9];
    m2 = tdist[10] - nd[10];
    m3 = tdist[11] - nd[11];
    pi = L1PF__IMAX(pi, L1PF__IMAX4(m0, m1, m2, m3));

    m0 = tdist[12] - nd[12];
    m1 = tdist[13] - nd[13];
    m2 = tdist[14] - nd[14];
    m3 = tdist[15] - nd[15];
    pi = L1PF__IMAX(pi, L1PF__IMAX4(m0, m1, m2, m3));

    #undef L1PF__IMAX4
    #undef L1PF__IMAX

    return pi;
}

/* Find connected components */
L1PF_INTERNAL int l1pf__graph_find_components(
    l1pf__graph* g,
    l1pf__array* components)  /* array of l1pf__array (each is array of l1pf__vertex*) */
{
    size_t n = g->verts.count;

    for (size_t i = 0; i < n; i++) {
        l1pf__vertex* v = L1PF__ARRAY_GET_T(&g->verts, i, l1pf__vertex*);
        v->component = -1;
    }

    for (size_t i = 0; i < n; i++) {
        l1pf__vertex* root = L1PF__ARRAY_GET_T(&g->verts, i, l1pf__vertex*);
        if (root->component >= 0) continue;

        int label = (int)components->count;
        root->component = label;

        l1pf__array component;
        l1pf__array_init(&component, sizeof(l1pf__vertex*));
        if (l1pf__array_push(&component, &root) != 0) {
            l1pf__array_free(&component);
            return -1;
        }

        size_t ptr = 0;
        while (ptr < component.count) {
            l1pf__vertex* v = L1PF__ARRAY_GET_T(&component, ptr, l1pf__vertex*);
            ptr++;

            for (size_t j = 0; j < v->edge_count; j++) {
                l1pf__vertex* u = g->edge_pool.edges[v->edge_start + j];
                if (u->component >= 0) continue;
                u->component = label;
                if (l1pf__array_push(&component, &u) != 0) {
                    l1pf__array_free(&component);
                    return -1;
                }
            }
        }

        if (l1pf__array_push(components, &component) != 0) {
            l1pf__array_free(&component);
            return -1;
        }
    }

    return 0;
}

/* Comparator for vertex pointer sorting by (x, y) */
L1PF_INTERNAL int l1pf__compare_vertex_ptr_xy(const void* a, const void* b) {
    l1pf__vertex* const* pa = (l1pf__vertex* const*)a;
    l1pf__vertex* const* pb = (l1pf__vertex* const*)b;
    const l1pf__vertex* va = *pa;
    const l1pf__vertex* vb = *pb;
    if (va->x != vb->x) return va->x - vb->x;
    return va->y - vb->y;
}

/* Find landmarks for a component using farthest point sampling */
L1PF_INTERNAL int l1pf__graph_find_landmarks(
    l1pf__graph* g,
    l1pf__array* component,  /* array of l1pf__vertex* */
    l1pf__vertex* nil)
{
    size_t n = component->count;

    /* Sort by (x, y) */
    qsort(component->data, n, sizeof(l1pf__vertex*), l1pf__compare_vertex_ptr_xy);

    l1pf__vertex* v = L1PF__ARRAY_GET_T(component, n / 2, l1pf__vertex*);

    /* Track minimum distance to any landmark (for farthest point sampling).
     * No initialization needed - first iteration always overwrites all values. */
    int* min_dist = (int*)L1PF_MALLOC(n * sizeof(int));
    if (!min_dist) return -1;

    for (int k = 0; k < L1PF_NUM_LANDMARKS; k++) {
        v->weight = 0;
        if (l1pf__array_push(&g->landmarks, &v) != 0) {
            L1PF_FREE(min_dist);
            return -1;
        }

        /* Dijkstra from v (pure integer arithmetic) */
        l1pf__vertex* to_visit = v;
        while (to_visit != nil) {
            v = to_visit;
            v->state = 2;
            to_visit = l1pf__heap_pop(to_visit, nil);

            int w = (int)v->weight;  /* For Dijkstra, weight = distance (no heuristic) */
            int vx = v->x;
            int vy = v->y;

            for (size_t ei = 0; ei < v->edge_count; ei++) {
                l1pf__vertex* u = g->edge_pool.edges[v->edge_start + ei];
                int ustate = u->state;
                if (ustate == 2) continue;

                int d = w + abs(vx - u->x) + abs(vy - u->y);
                if (ustate == 0) {
                    u->state = 1;
                    u->weight = d;
                    to_visit = l1pf__heap_push(to_visit, u, nil);
                } else if (d < (int)u->weight) {
                    u->weight = d;
                    to_visit = l1pf__heap_decrease_key(to_visit, u, nil);
                }
            }
        }

        /* Update landmark distances and find farthest vertex for next landmark */
        int farthest_d = 0;
        if (k == 0) {
            /* First iteration: just assign (no previous min_dist values) */
            for (size_t i = 0; i < n; i++) {
                l1pf__vertex* u = L1PF__ARRAY_GET_T(component, i, l1pf__vertex*);
                u->state = 0;
                int uw = (int)u->weight;
                u->landmark[k] = uw;
                min_dist[i] = uw;
                if (uw > farthest_d) {
                    v = u;
                    farthest_d = uw;
                }
            }
        } else {
            /* Subsequent iterations: update min and find farthest */
            for (size_t i = 0; i < n; i++) {
                l1pf__vertex* u = L1PF__ARRAY_GET_T(component, i, l1pf__vertex*);
                u->state = 0;
                int uw = (int)u->weight;
                u->landmark[k] = uw;
                if (uw < min_dist[i]) min_dist[i] = uw;
                if (min_dist[i] > farthest_d) {
                    v = u;
                    farthest_d = min_dist[i];
                }
            }
        }
    }

    L1PF_FREE(min_dist);
    return 0;
}

/* Initialize graph (find components and landmarks) */
L1PF_INTERNAL int l1pf__graph_init_components(l1pf__graph* g, l1pf__vertex* nil) {
    l1pf__array components;
    l1pf__array_init(&components, sizeof(l1pf__array));

    if (l1pf__graph_find_components(g, &components) != 0) {
        l1pf__array_free(&components);
        return -1;
    }

    for (size_t i = 0; i < components.count; i++) {
        l1pf__array* comp = (l1pf__array*)l1pf__array_get(&components, i);
        if (l1pf__graph_find_landmarks(g, comp, nil) != 0) {
            for (size_t j = 0; j < components.count; j++) {
                l1pf__array_free((l1pf__array*)l1pf__array_get(&components, j));
            }
            l1pf__array_free(&components);
            return -1;
        }
    }

    /* Free component arrays but keep landmarks */
    for (size_t i = 0; i < components.count; i++) {
        l1pf__array_free((l1pf__array*)l1pf__array_get(&components, i));
    }
    l1pf__array_free(&components);

    return 0;
}

/* ============================================================================
 * SECTION 12: BSP TREE CONSTRUCTION
 * ============================================================================ */

#define L1PF__LEAF_CUTOFF 64
#define L1PF__BUCKET_SIZE 32

/* Forward declarations */
L1PF_INTERNAL l1pf__node* l1pf__make_tree(
    l1pf_planner* p,
    l1pf__array* corners,
    int x0, int x1);

/* Get or create vertex for corner.
 * Inlined because it's called many times during preprocessing. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE l1pf__vertex* l1pf__get_or_create_vertex(
    l1pf_planner* p, int x, int y)
{
    l1pf__vertex* v = l1pf__vertex_map_get(&p->vertex_map, x, y);
    if (v) return v;

    v = l1pf__graph_create_vertex(&p->graph, x, y, p->nil);
    if (!v) return NULL;

    if (l1pf__vertex_map_set(&p->vertex_map, x, y, v) != 0) return NULL;
    return v;
}

/* Make leaf node */
L1PF_INTERNAL l1pf__node* l1pf__make_leaf(
    l1pf_planner* p,
    l1pf__array* corners)
{
    l1pf__node* node = l1pf__node_pool_alloc(&p->node_pool);
    if (!node) return NULL;

    size_t n = corners->count;

    node->is_leaf = true;
    node->left_child = NULL;
    node->right_child = NULL;
    node->buckets_start = 0;
    node->buckets_count = 0;

    /* Allocate slice from ptr_pool for vertices */
    node->verts_start = l1pf__ptr_pool_alloc_slice(&p->ptr_pool, n);
    if (node->verts_start == (size_t)-1) return NULL;
    node->verts_count = n;

    /* Create vertices and store in ptr_pool.
     * Use direct pointer for corners to avoid array_get overhead. */
    l1pf__corner* corner_data = (l1pf__corner*)corners->data;
    l1pf__vertex** pool_data = &p->ptr_pool.data[node->verts_start];
    for (size_t i = 0; i < n; i++) {
        l1pf__vertex* v = l1pf__get_or_create_vertex(p, corner_data[i].x, corner_data[i].y);
        if (!v) return NULL;
        pool_data[i] = v;
    }

    /* O(n^2) visibility edges using direct pointers */
    for (size_t i = 0; i < n; i++) {
        l1pf__corner* u = &corner_data[i];
        l1pf__vertex* uv = pool_data[i];

        for (size_t j = 0; j < i; j++) {
            l1pf__corner* v = &corner_data[j];
            if (!l1pf__stab_box(&p->geometry, u->x, u->y, v->x, v->y)) {
                l1pf__graph_add_edge(&p->graph, uv, pool_data[j]);
            }
        }
    }

    return node;
}

/* Partition structure */
typedef struct l1pf__partition {
    l1pf__array left;   /* array of l1pf__corner */
    l1pf__array right;  /* array of l1pf__corner */
    l1pf__array on;     /* array of l1pf__corner */
    l1pf__array vis;    /* array of l1pf__corner */
} l1pf__partition;

L1PF_INTERNAL void l1pf__partition_init(l1pf__partition* part) {
    l1pf__array_init(&part->left, sizeof(l1pf__corner));
    l1pf__array_init(&part->right, sizeof(l1pf__corner));
    l1pf__array_init(&part->on, sizeof(l1pf__corner));
    l1pf__array_init(&part->vis, sizeof(l1pf__corner));
}

L1PF_INTERNAL void l1pf__partition_free(l1pf__partition* part) {
    l1pf__array_free(&part->left);
    l1pf__array_free(&part->right);
    l1pf__array_free(&part->on);
    l1pf__array_free(&part->vis);
}

/* Make partition */
L1PF_INTERNAL int l1pf__make_partition(
    l1pf_planner* p,
    int x,
    l1pf__array* corners,
    l1pf__partition* result)
{
    /* Pre-reserve arrays to avoid realloc during partitioning.
     * Estimate: each corner goes to either left, right, or on. */
    size_t n = corners->count;
    if (n > 0) {
        l1pf__array_reserve(&result->left, n / 2 + 1);
        l1pf__array_reserve(&result->right, n / 2 + 1);
        l1pf__array_reserve(&result->on, n / 4 + 1);
        l1pf__array_reserve(&result->vis, n / 4 + 1);
    }

    /* Partition corners - use direct pointer access */
    l1pf__corner* corner_data = (l1pf__corner*)corners->data;
    size_t nc = corners->count;
    for (size_t i = 0; i < nc; i++) {
        l1pf__corner* c = &corner_data[i];

        if (!l1pf__stab_ray(&p->geometry, c->x, c->y, x)) {
            if (l1pf__array_push(&result->on, c) != 0) return -1;
        }

        if (c->x < x) {
            if (l1pf__array_push(&result->left, c) != 0) return -1;
        } else if (c->x > x) {
            if (l1pf__array_push(&result->right, c) != 0) return -1;
        }
    }

    /* Sort 'on' by (y, x) */
    qsort(result->on.data, result->on.count, sizeof(l1pf__corner),
          l1pf__compare_corner_yx);

    /* Build vis list */
    l1pf__array rem;
    l1pf__array_init(&rem, sizeof(l1pf__corner));

    for (size_t i = 0; i < result->on.count; ) {
        int l = x;
        int r = x;
        int y = ((l1pf__corner*)l1pf__array_get(&result->on, i))->y;

        /* Collect left points */
        while (i < result->on.count) {
            l1pf__corner* c = (l1pf__corner*)l1pf__array_get(&result->on, i);
            if (c->y != y || c->x >= x) break;
            l = c->x;
            i++;
        }
        if (l < x) {
            l1pf__corner pt = {l, y};
            if (l1pf__array_push(&result->vis, &pt) != 0) {
                l1pf__array_free(&rem);
                return -1;
            }
        }

        /* Collect on points (exactly at x) */
        while (i < result->on.count) {
            l1pf__corner* c = (l1pf__corner*)l1pf__array_get(&result->on, i);
            if (c->y != y || c->x != x) break;
            if (l1pf__array_push(&rem, c) != 0) {
                l1pf__array_free(&rem);
                return -1;
            }
            if (l1pf__array_push(&result->vis, c) != 0) {
                l1pf__array_free(&rem);
                return -1;
            }
            i++;
        }

        /* Collect right points */
        if (i < result->on.count) {
            l1pf__corner* c = (l1pf__corner*)l1pf__array_get(&result->on, i);
            if (c->y == y) {
                r = c->x;
                i++;
                while (i < result->on.count) {
                    c = (l1pf__corner*)l1pf__array_get(&result->on, i);
                    if (c->y != y) break;
                    i++;
                }
            }
        }
        if (r > x) {
            l1pf__corner pt = {r, y};
            if (l1pf__array_push(&result->vis, &pt) != 0) {
                l1pf__array_free(&rem);
                return -1;
            }
        }
    }

    /* Replace on with rem */
    l1pf__array_free(&result->on);
    result->on = rem;

    return 0;
}

/* Make bucket */
L1PF_INTERNAL int l1pf__make_bucket(
    l1pf_planner* p,
    l1pf__array* corners,  /* visible corners for this bucket */
    int x,
    l1pf__bucket* result)
{
    l1pf__array left, right, on;
    l1pf__corner* first;
    l1pf__corner* last;
    l1pf__corner steiner0 = {0, 0}, steiner1 = {0, 0};
    bool has_steiner0 = false, has_steiner1 = false;
    size_t i, j;
    l1pf__corner* c;
    l1pf__corner* u;
    l1pf__corner* v_corner;
    l1pf__vertex* uv;
    l1pf__vertex* vv;
    bool found;
    l1pf__corner tmp;

    l1pf__array_init(&left, sizeof(l1pf__corner));
    l1pf__array_init(&right, sizeof(l1pf__corner));
    l1pf__array_init(&on, sizeof(l1pf__corner));

    /* Split corners */
    for (i = 0; i < corners->count; i++) {
        c = (l1pf__corner*)l1pf__array_get(corners, i);
        if (c->x < x) {
            if (l1pf__array_push(&left, c) != 0) goto fail;
        } else if (c->x > x) {
            if (l1pf__array_push(&right, c) != 0) goto fail;
        } else {
            if (l1pf__array_push(&on, c) != 0) goto fail;
        }
    }

    first = (l1pf__corner*)l1pf__array_get(corners, 0);
    last = (l1pf__corner*)l1pf__array_get(corners, corners->count - 1);
    result->y0 = first->y;
    result->y1 = last->y;
    result->top = NULL;
    result->bottom = NULL;

    /* Add Steiner vertices if needed */

    if (!l1pf__stab_tile(&p->geometry, x, result->y0)) {
        /* Check if already in 'on' */
        found = false;
        for (i = 0; i < on.count; i++) {
            c = (l1pf__corner*)l1pf__array_get(&on, i);
            if (c->x == x && c->y == result->y0) {
                found = true;
                break;
            }
        }
        steiner0.x = x;
        steiner0.y = result->y0;
        if (!found) {
            tmp = steiner0;
            /* Insert at beginning */
            if (l1pf__array_reserve(&on, on.count + 1) != 0) goto fail;
            memmove((char*)on.data + sizeof(l1pf__corner),
                    on.data, on.count * sizeof(l1pf__corner));
            *(l1pf__corner*)on.data = tmp;
            on.count++;

            /* Ensure vertex exists */
            if (!l1pf__get_or_create_vertex(p, x, result->y0)) goto fail;
        }
        has_steiner0 = true;
    }

    if (!l1pf__stab_tile(&p->geometry, x, result->y1)) {
        found = false;
        for (i = 0; i < on.count; i++) {
            c = (l1pf__corner*)l1pf__array_get(&on, i);
            if (c->x == x && c->y == result->y1) {
                found = true;
                break;
            }
        }
        steiner1.x = x;
        steiner1.y = result->y1;
        if (!found) {
            if (l1pf__array_push(&on, &steiner1) != 0) goto fail;
            if (!l1pf__get_or_create_vertex(p, x, result->y1)) goto fail;
        }
        has_steiner1 = true;
    }

    /* Pre-create all vertices to avoid redundant hash lookups in visibility loops.
     * This reduces hash lookups from O(left*right + on*(left+right)) to O(left+right+on). */
    l1pf__array left_verts, right_verts, on_verts;
    l1pf__array_init(&left_verts, sizeof(l1pf__vertex*));
    l1pf__array_init(&right_verts, sizeof(l1pf__vertex*));
    l1pf__array_init(&on_verts, sizeof(l1pf__vertex*));

    for (i = 0; i < left.count; i++) {
        c = (l1pf__corner*)l1pf__array_get(&left, i);
        l1pf__vertex* lv = l1pf__get_or_create_vertex(p, c->x, c->y);
        if (!lv || l1pf__array_push(&left_verts, &lv) != 0) {
            l1pf__array_free(&left_verts);
            l1pf__array_free(&right_verts);
            l1pf__array_free(&on_verts);
            goto fail;
        }
    }
    for (i = 0; i < right.count; i++) {
        c = (l1pf__corner*)l1pf__array_get(&right, i);
        l1pf__vertex* rv = l1pf__get_or_create_vertex(p, c->x, c->y);
        if (!rv || l1pf__array_push(&right_verts, &rv) != 0) {
            l1pf__array_free(&left_verts);
            l1pf__array_free(&right_verts);
            l1pf__array_free(&on_verts);
            goto fail;
        }
    }
    for (i = 0; i < on.count; i++) {
        c = (l1pf__corner*)l1pf__array_get(&on, i);
        l1pf__vertex* ov = l1pf__get_or_create_vertex(p, c->x, c->y);
        if (!ov || l1pf__array_push(&on_verts, &ov) != 0) {
            l1pf__array_free(&left_verts);
            l1pf__array_free(&right_verts);
            l1pf__array_free(&on_verts);
            goto fail;
        }
    }

    /* Bipartite visibility edges (using cached vertex pointers).
     * Use direct pointer iteration to avoid array_get overhead in tight loops. */
    {
        l1pf__corner* left_corners = (l1pf__corner*)left.data;
        l1pf__corner* right_corners = (l1pf__corner*)right.data;
        l1pf__corner* on_corners = (l1pf__corner*)on.data;
        l1pf__vertex** left_vertices = (l1pf__vertex**)left_verts.data;
        l1pf__vertex** right_vertices = (l1pf__vertex**)right_verts.data;
        l1pf__vertex** on_vertices = (l1pf__vertex**)on_verts.data;

        for (i = 0; i < left.count; i++) {
            u = &left_corners[i];
            uv = left_vertices[i];

            for (j = 0; j < right.count; j++) {
                v_corner = &right_corners[j];
                if (!l1pf__stab_box(&p->geometry, u->x, u->y, v_corner->x, v_corner->y)) {
                    vv = right_vertices[j];
                    l1pf__graph_add_edge(&p->graph, uv, vv);
                }
            }
        }

        for (i = 0; i < on.count; i++) {
            u = &on_corners[i];
            uv = on_vertices[i];

            for (j = 0; j < left.count; j++) {
                v_corner = &left_corners[j];
                if (!l1pf__stab_box(&p->geometry, u->x, u->y, v_corner->x, v_corner->y)) {
                    vv = left_vertices[j];
                    l1pf__graph_add_edge(&p->graph, uv, vv);
                }
            }

            for (j = 0; j < right.count; j++) {
                v_corner = &right_corners[j];
                if (!l1pf__stab_box(&p->geometry, u->x, u->y, v_corner->x, v_corner->y)) {
                    vv = right_vertices[j];
                    l1pf__graph_add_edge(&p->graph, uv, vv);
                }
            }
        }
    }

    /* Connect vertical edges in 'on' */
    if (on.count > 1) {
        l1pf__corner* on_corners = (l1pf__corner*)on.data;
        l1pf__vertex** on_vertices = (l1pf__vertex**)on_verts.data;
        for (i = 1; i < on.count; i++) {
            u = &on_corners[i - 1];
            v_corner = &on_corners[i];
            if (!l1pf__stab_box(&p->geometry, u->x, u->y, v_corner->x, v_corner->y)) {
                uv = on_vertices[i - 1];
                vv = on_vertices[i];
                l1pf__graph_add_edge(&p->graph, uv, vv);
            }
        }
    }

    /* Build result bucket using cached vertex pointers (no additional hash lookups) */
    {
        size_t left_idx, right_idx, on_idx;

        /* All vertices were pre-created, so counts match array sizes */
        size_t left_actual = left_verts.count;
        size_t right_actual = right_verts.count;
        size_t on_actual = on_verts.count;

        /* Allocate slices from ptr_pool */
        left_idx = l1pf__ptr_pool_alloc_slice(&p->ptr_pool, left_actual);
        right_idx = l1pf__ptr_pool_alloc_slice(&p->ptr_pool, right_actual);
        on_idx = l1pf__ptr_pool_alloc_slice(&p->ptr_pool, on_actual);

        if ((left_actual > 0 && left_idx == (size_t)-1) ||
            (right_actual > 0 && right_idx == (size_t)-1) ||
            (on_actual > 0 && on_idx == (size_t)-1)) {
            l1pf__array_free(&left_verts);
            l1pf__array_free(&right_verts);
            l1pf__array_free(&on_verts);
            goto fail;
        }

        result->left_start = left_idx;
        result->left_count = left_actual;
        result->right_start = right_idx;
        result->right_count = right_actual;
        result->on_start = on_idx;
        result->on_count = on_actual;

        /* Copy cached vertex pointers directly to ptr_pool (no hash lookups needed) */
        for (i = 0; i < left_actual; i++) {
            p->ptr_pool.data[left_idx + i] = *(l1pf__vertex**)l1pf__array_get(&left_verts, i);
        }
        for (i = 0; i < right_actual; i++) {
            p->ptr_pool.data[right_idx + i] = *(l1pf__vertex**)l1pf__array_get(&right_verts, i);
        }
        for (i = 0; i < on_actual; i++) {
            p->ptr_pool.data[on_idx + i] = *(l1pf__vertex**)l1pf__array_get(&on_verts, i);
        }
    }

    /* Get Steiner vertices from cached on_verts array if possible */
    if (has_steiner0) {
        /* steiner0 is at the beginning of on array (we inserted it at position 0) */
        result->top = *(l1pf__vertex**)l1pf__array_get(&on_verts, 0);
    }
    if (has_steiner1) {
        /* steiner1 is at the end of on array */
        result->bottom = *(l1pf__vertex**)l1pf__array_get(&on_verts, on_verts.count - 1);
    }

    l1pf__array_free(&left_verts);
    l1pf__array_free(&right_verts);
    l1pf__array_free(&on_verts);
    l1pf__array_free(&left);
    l1pf__array_free(&right);
    l1pf__array_free(&on);
    return 0;

fail:
    l1pf__array_free(&left);
    l1pf__array_free(&right);
    l1pf__array_free(&on);
    return -1;
}

/* Make BSP tree recursively */
L1PF_INTERNAL l1pf__node* l1pf__make_tree(
    l1pf_planner* p,
    l1pf__array* corners,
    int x0, int x1)
{
    if (corners->count == 0) return NULL;

    if ((int)corners->count < L1PF__LEAF_CUTOFF) {
        return l1pf__make_leaf(p, corners);
    }

    /* Partition by median x */
    l1pf__corner* mid = (l1pf__corner*)l1pf__array_get(corners, corners->count / 2);
    int x = mid->x;

    l1pf__partition part;
    l1pf__partition_init(&part);

    if (l1pf__make_partition(p, x, corners, &part) != 0) {
        l1pf__partition_free(&part);
        return NULL;
    }

    l1pf__node* node = l1pf__node_pool_alloc(&p->node_pool);
    if (!node) {
        l1pf__partition_free(&part);
        return NULL;
    }

    node->x = x;
    node->is_leaf = false;
    node->verts_start = 0;
    node->verts_count = 0;

    node->left_child = l1pf__make_tree(p, &part.left, x0, x);
    node->right_child = l1pf__make_tree(p, &part.right, x, x1);

    /* Record start of buckets for THIS node (after recursive calls,
     * so we don't include child buckets in our range) */
    size_t buckets_start = p->bucket_pool.count;

    /* Create vertices for partition.on - use direct pointer access */
    l1pf__corner* on_data = (l1pf__corner*)part.on.data;
    for (size_t i = 0; i < part.on.count; i++) {
        l1pf__get_or_create_vertex(p, on_data[i].x, on_data[i].y);
    }

    /* Build buckets - reuse bucket_corners array to avoid repeated alloc/free */
    l1pf__corner last_steiner = {0, 0};
    bool has_last_steiner = false;
    l1pf__array bucket_corners;
    l1pf__array_init(&bucket_corners, sizeof(l1pf__corner));

    /* Use direct pointer access for vis array */
    l1pf__corner* vis_data = (l1pf__corner*)part.vis.data;
    size_t vis_count = part.vis.count;

    for (size_t i = 0; i < vis_count; ) {
        size_t v0 = i;
        size_t v1 = i + L1PF__BUCKET_SIZE - 1;
        if (v1 >= vis_count) v1 = vis_count - 1;

        /* Extend to include all points at same y */
        while (v1 + 1 < vis_count) {
            if (vis_data[v1].y != vis_data[v1 + 1].y) break;
            v1++;
        }
        v1++;
        i = v1;

        /* Clear and fill bucket_corners from vis[v0:v1] */
        bucket_corners.count = 0;
        for (size_t j = v0; j < v1; j++) {
            l1pf__array_push(&bucket_corners, &vis_data[j]);
        }

        /* Allocate bucket from pool (no memset - l1pf__make_bucket initializes all fields) */
        l1pf__bucket* bb = l1pf__bucket_pool_alloc(&p->bucket_pool);
        if (!bb) {
            l1pf__array_free(&bucket_corners);
            l1pf__partition_free(&part);
            return NULL;
        }

        if (l1pf__make_bucket(p, &bucket_corners, x, bb) != 0) {
            l1pf__array_free(&bucket_corners);
            l1pf__partition_free(&part);
            return NULL;
        }

        /* Connect to previous Steiner */
        if (has_last_steiner && bb->top) {
            if (!l1pf__stab_box(&p->geometry,
                               last_steiner.x, last_steiner.y,
                               bb->top->x, bb->top->y)) {
                l1pf__vertex* sv1 = l1pf__vertex_map_get(&p->vertex_map,
                    last_steiner.x, last_steiner.y);
                if (sv1 && bb->top) {
                    l1pf__graph_add_edge(&p->graph, sv1, bb->top);
                }
            }
        }

        if (bb->bottom) {
            last_steiner.x = bb->bottom->x;
            last_steiner.y = bb->bottom->y;
            has_last_steiner = true;
        }
    }
    l1pf__array_free(&bucket_corners);

    /* Record bucket range for this node */
    node->buckets_start = buckets_start;
    node->buckets_count = p->bucket_pool.count - buckets_start;

    l1pf__partition_free(&part);
    return node;
}

/* ============================================================================
 * SECTION 13: SEARCH IMPLEMENTATION
 * ============================================================================ */

/* Lazy vertex state reset using generation counter.
 * Instead of walking all visited vertices after each search,
 * we check the generation and reset on first access. O(1) per search. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE void l1pf__ensure_vertex_fresh(
    l1pf__vertex* v,
    l1pf__vertex* nil,
    uint32_t generation)
{
    if (v->vertex_generation != generation) {
        v->state = 0;
        v->left = nil;
        v->right = nil;
        v->parent = nil;
        v->vertex_generation = generation;
    }
}

/* Connect a single vertex to query point (no allocation).
 * Inlined because it's called directly in l1pf__connect_nodes (4 times) and
 * inside l1pf__connect_ptr_slice which is called 6 times. This function is
 * in the query hot path - every search calls it for each visible vertex. */
L1PF_INTERNAL L1PF_ALWAYS_INLINE void l1pf__connect_vertex(
    l1pf_planner* p,
    l1pf__vertex* v,
    bool target,
    int x, int y)
{
    /* NULL vertices are rare - only from uninitialized bucket top/bottom pointers */
    if (L1PF_UNLIKELY(!v)) return;
    /* Visibility test: BSP tree typically provides visible vertices */
    if (l1pf__stab_box(&p->geometry, v->x, v->y, x, y)) return;

    /* Lazy state reset using generation counter */
    l1pf__ensure_vertex_fresh(v, p->nil, p->generation);

    if (target) {
        /* Add to target set */
        if ((v->state & 1) == 0) {
            v->state |= 1;
            p->graph.last_t = v;

            /* Update landmark distances (integer arithmetic) */
            int d = abs(v->x - p->graph.dst_x) + abs(v->y - p->graph.dst_y);
            for (int j = 0; j < L1PF_NUM_LANDMARKS; j++) {
                int new_dist = v->landmark[j] + d;
                if (new_dist < p->graph.landmark_dist[j]) {
                    p->graph.landmark_dist[j] = new_dist;
                }
            }
        }
    } else {
        /* Add to source set */
        if ((v->state & 2) == 0) {
            int h = l1pf__heuristic(p->graph.landmark_dist,
                p->graph.dst_x, p->graph.dst_y, v);
            int d = abs(p->graph.src_x - v->x) + abs(p->graph.src_y - v->y);
            v->weight = ((d + h) << 16) | (h & 0xFFFF);
            v->state |= 2;
            v->pred = NULL;
            p->graph.to_visit = l1pf__heap_push(p->graph.to_visit, v, p->nil);
            p->graph.last_s = v;
        }
    }
}

/* Connect slice of vertices from ptr_pool to query point.
 * Inlined because it's called 6 times in l1pf__connect_nodes and the
 * function body is trivial (loop wrapper around l1pf__connect_vertex). */
L1PF_INTERNAL L1PF_ALWAYS_INLINE void l1pf__connect_ptr_slice(
    l1pf_planner* p,
    size_t start, size_t count,
    bool target,
    int x, int y)
{
    for (size_t i = 0; i < count; i++) {
        l1pf__vertex* v = p->ptr_pool.data[start + i];
        l1pf__connect_vertex(p, v, target, x, y);
    }
}

/* Connect query point to BSP tree */
L1PF_INTERNAL void l1pf__connect_nodes(
    l1pf_planner* p,
    l1pf__node* node,
    bool target,
    int x, int y)
{
    while (node) {
        if (node->is_leaf) {
            l1pf__connect_ptr_slice(p, node->verts_start, node->verts_count,
                                    target, x, y);
            break;
        }

        /* Search buckets */
        int idx = -1;
        for (size_t i = 0; i < node->buckets_count; i++) {
            l1pf__bucket* b = &p->bucket_pool.buckets[node->buckets_start + i];
            if (b->y0 <= y) {
                idx = (int)i;
            } else {
                break;
            }
        }

        if (idx >= 0) {
            l1pf__bucket* bb = &p->bucket_pool.buckets[node->buckets_start + (size_t)idx];
            if (y < bb->y1) {
                /* Inside bucket */
                if (node->x >= x) {
                    l1pf__connect_ptr_slice(p, bb->right_start, bb->right_count,
                                            target, x, y);
                }
                if (node->x <= x) {
                    l1pf__connect_ptr_slice(p, bb->left_start, bb->left_count,
                                            target, x, y);
                }
                l1pf__connect_ptr_slice(p, bb->on_start, bb->on_count,
                                        target, x, y);
            } else {
                /* Between buckets - connect to single vertices (no allocation) */
                l1pf__connect_vertex(p, bb->bottom, target, x, y);
                if ((size_t)(idx + 1) < node->buckets_count) {
                    l1pf__bucket* next = &p->bucket_pool.buckets[
                        node->buckets_start + (size_t)idx + 1];
                    l1pf__connect_vertex(p, next->top, target, x, y);
                }
            }
        } else {
            /* Connect to top of first bucket (no allocation) */
            if (node->buckets_count > 0) {
                l1pf__bucket* first = &p->bucket_pool.buckets[node->buckets_start];
                l1pf__connect_vertex(p, first->top, target, x, y);
            }
        }

        /* Descend tree */
        if (node->x > x) {
            node = node->left_child;
        } else if (node->x < x) {
            node = node->right_child;
        } else {
            break;
        }
    }
}

/* Run A* search */
L1PF_INTERNAL double l1pf__search(l1pf_planner* p, l1pf_path* out_path) {
    l1pf__vertex* nil = p->nil;
    l1pf__graph* g = &p->graph;

    double dist = L1PF_INFINITY;

    /* Check if S and T are in same component */
    if (g->last_s && g->last_t && g->last_s->component == g->last_t->component) {
        int tx = g->dst_x;
        int ty = g->dst_y;

        l1pf__vertex* to_visit = g->to_visit;

        while (to_visit != nil) {
            l1pf__vertex* node = to_visit;
            int nx = node->x;
            int ny = node->y;
            /* Recover g-value from weight: g = f - h = (weight >> 16) - (weight & 0xFFFF) */
            int d = (node->weight >> 16) - (node->weight & 0xFFFF);

            if (L1PF_UNLIKELY(node->state == 3)) {
                /* Connected to target */
                dist = d + abs(tx - nx) + abs(ty - ny);
                g->target->pred = node;
                break;
            }

            node->state = 4;  /* Closed */
            to_visit = l1pf__heap_pop(to_visit, nil);

            for (size_t ei = 0; ei < node->edge_count; ei++) {
                l1pf__vertex* v = g->edge_pool.edges[node->edge_start + ei];

                /* Lazy state reset using generation counter */
                l1pf__ensure_vertex_fresh(v, nil, p->generation);

                int state = v->state;
                /* Closed vertices are rare in A* with good heuristics */
                if (L1PF_UNLIKELY(state == 4)) continue;

                int vd = d + abs(nx - v->x) + abs(ny - v->y);

                /* First-time visits are more common than re-visits */
                if (L1PF_LIKELY(state < 2)) {
                    int vh = l1pf__heuristic(g->landmark_dist, tx, ty, v);
                    v->state |= 2;
                    v->weight = ((vd + vh) << 16) | (vh & 0xFFFF);
                    v->pred = node;
                    to_visit = l1pf__heap_push(to_visit, v, nil);
                } else {
                    /* Relaxation is rare - extract h from weight, compare f-values */
                    int vh = v->weight & 0xFFFF;
                    int new_f = vd + vh;
                    if (L1PF_UNLIKELY(new_f < (v->weight >> 16))) {
                        v->weight = (new_f << 16) | vh;
                        v->pred = node;
                        to_visit = l1pf__heap_decrease_key(to_visit, v, nil);
                    }
                }
            }
        }
    }

    /* Extract path if found */
    if (out_path && dist < L1PF_INFINITY) {
        int prev_x, prev_y;
        l1pf__vertex* head;
        int needed_points;

        l1pf_path_clear(out_path);

        /* First pass: count needed points for allocation */
        prev_x = g->dst_x;
        prev_y = g->dst_y;
        needed_points = 1;  /* target point */

        head = g->target->pred;
        while (head) {
            if (prev_x != head->x && prev_y != head->y) {
                needed_points++;  /* intermediate L-turn point */
            }
            if (prev_x != head->x || prev_y != head->y) {
                needed_points++;  /* vertex point */
            }
            prev_x = head->x;
            prev_y = head->y;
            head = head->pred;
        }

        /* Add source points */
        if (prev_x != g->src_x && prev_y != g->src_y) {
            needed_points++;
        }
        if (prev_x != g->src_x || prev_y != g->src_y) {
            needed_points++;
        }

        /* Allocate once if needed (backward compatibility for non-preallocated paths) */
        if (out_path->capacity < needed_points * 2) {
            int new_cap = needed_points * 2;
            int* new_coords = (int*)L1PF_REALLOC(out_path->coords, (size_t)new_cap * sizeof(int));
            if (!new_coords) {
                /* Allocation failed - return distance but no path */
                goto cleanup;
            }
            out_path->coords = new_coords;
            out_path->capacity = new_cap;
        }

        /* Second pass: fill in path with inline collinear removal.
         * When adding a point, if it's collinear with the previous two points
         * (same x or same y), overwrite the last point instead of adding. */
        prev_x = g->dst_x;
        prev_y = g->dst_y;

        /* Add first point (target) */
        out_path->coords[out_path->count++] = prev_x;
        out_path->coords[out_path->count++] = prev_y;

        /* Helper macro: add point with collinear removal.
         * Remove middle point B if A, B, C are collinear AND monotonic
         * (i.e., B is strictly between A and C, so going A→B→C is same as A→C).
         * Keep removing until no more can be removed. */
        #define L1PF__PATH_ADD(px, py) do { \
            int _px = (px), _py = (py); \
            while (out_path->count >= 4) { \
                int ax = out_path->coords[out_path->count - 4]; \
                int ay = out_path->coords[out_path->count - 3]; \
                int bx = out_path->coords[out_path->count - 2]; \
                int by = out_path->coords[out_path->count - 1]; \
                /* Check if collinear AND monotonic (B is between A and C) */ \
                int dominated = 0; \
                if (ax == bx && bx == _px) { \
                    /* Vertical line: check if by is between ay and _py */ \
                    dominated = (ay <= by && by <= _py) || (ay >= by && by >= _py); \
                } else if (ay == by && by == _py) { \
                    /* Horizontal line: check if bx is between ax and _px */ \
                    dominated = (ax <= bx && bx <= _px) || (ax >= bx && bx >= _px); \
                } \
                if (dominated) { \
                    out_path->count -= 2; /* remove dominated middle point */ \
                } else { \
                    break; \
                } \
            } \
            out_path->coords[out_path->count++] = _px; \
            out_path->coords[out_path->count++] = _py; \
        } while(0)

        /* Path extraction */
        head = g->target->pred;
        while (head) {
            if (prev_x != head->x && prev_y != head->y) {
                /* Need intermediate point for L-shaped turn */
                L1PF__PATH_ADD(head->x, prev_y);
            }

            if (prev_x != head->x || prev_y != head->y) {
                L1PF__PATH_ADD(head->x, head->y);
            }

            prev_x = head->x;
            prev_y = head->y;
            head = head->pred;
        }

        /* Add source if needed */
        if (prev_x != g->src_x && prev_y != g->src_y) {
            L1PF__PATH_ADD(g->src_x, prev_y);
        }
        if (prev_x != g->src_x || prev_y != g->src_y) {
            L1PF__PATH_ADD(g->src_x, g->src_y);
        }

        #undef L1PF__PATH_ADD
    }

cleanup:

    /* Reset state - generation counter handles vertex state lazily */
    g->to_visit = nil;
    g->last_s = NULL;
    g->last_t = NULL;

    /* Fast reset using memcpy from static constant array (see l1pf__int_max_array) */
    memcpy(g->landmark_dist, l1pf__int_max_array, sizeof(g->landmark_dist));

    return dist;
}

/* ============================================================================
 * SECTION 14: GRID UTILITIES
 * ============================================================================ */

/* Internal grid data for uint8_t arrays */
typedef struct l1pf__u8_grid {
    const uint8_t* data;
    int width;
    int height;
} l1pf__u8_grid;

L1PF_INTERNAL int l1pf__u8_grid_get_colmajor(void* user_data, int x, int y) {
    l1pf__u8_grid* g = (l1pf__u8_grid*)user_data;
    if (x < 0 || x >= g->width || y < 0 || y >= g->height) return 0;
    return g->data[x * g->height + y] != 0;
}

L1PF_INTERNAL int l1pf__u8_grid_get_rowmajor(void* user_data, int x, int y) {
    l1pf__u8_grid* g = (l1pf__u8_grid*)user_data;
    if (x < 0 || x >= g->width || y < 0 || y >= g->height) return 0;
    return g->data[y * g->width + x] != 0;
}

/* Static storage for grid accessors (one per thread if needed) */
L1PF_INTERNAL l1pf__u8_grid l1pf__grid_storage_colmajor;
L1PF_INTERNAL l1pf__u8_grid l1pf__grid_storage_rowmajor;

/* ============================================================================
 * SECTION 15: PUBLIC API IMPLEMENTATION
 * ============================================================================ */

L1PF_API l1pf_planner* l1pf_create(void) {
    l1pf_planner* p = (l1pf_planner*)L1PF_MALLOC(sizeof(l1pf_planner));
    if (!p) return NULL;

    memset(p, 0, sizeof(l1pf_planner));

    /* Create NIL sentinel */
    p->nil = (l1pf__vertex*)L1PF_MALLOC(sizeof(l1pf__vertex));
    if (!p->nil) {
        L1PF_FREE(p);
        return NULL;
    }

    memset(p->nil, 0, sizeof(l1pf__vertex));
    p->nil->x = INT32_MAX;
    p->nil->y = INT32_MAX;
    p->nil->weight = INT32_MIN;
    p->nil->left = p->nil;
    p->nil->right = p->nil;
    p->nil->parent = p->nil;

    l1pf__geometry_init(&p->geometry);
    l1pf__graph_init(&p->graph);
    l1pf__vertex_map_init(&p->vertex_map);
    l1pf__node_pool_init(&p->node_pool);
    l1pf__bucket_pool_init(&p->bucket_pool);
    l1pf__ptr_pool_init(&p->ptr_pool);
    p->root = NULL;

    return p;
}

L1PF_API l1pf_result l1pf_init(l1pf_planner* p, l1pf_grid grid) {
    if (!p) return L1PF_ERROR_INVALID_ARGUMENT;

    p->grid = grid;

    /* Phase 1: Create grid buffer with 0/1 values (single pass through grid.get) */
    if (l1pf__geometry_create_grid_buffer(&p->geometry, grid) != 0) {
        return L1PF_ERROR_OUT_OF_MEMORY;
    }

    /* Phase 2: Extract corners using buffer (no grid.get calls) */
    if (l1pf__extract_corners(&p->geometry) != 0) {
        return L1PF_ERROR_OUT_OF_MEMORY;
    }

    /* Phase 3: Convert buffer to integral image (in-place cumulative sums) */
    l1pf__geometry_compute_integral_sums(&p->geometry);

    /* Pre-allocate all pools to avoid reallocation during BSP construction.
     * This is critical because realloc can move memory, invalidating pointers.
     * Estimates based on corner count (n):
     * - Vertices: 3n + 1 (corners + steiner points + target)
     * - BSP nodes: 2n (worst case for balanced tree)
     * - Buckets: 2n (each partition can have multiple buckets)
     * - Pointers: 8n (each corner in multiple arrays)
     */
    {
        size_t n = p->geometry.corners.count;
        size_t estimated_vertices = n * 3 + 1;
        size_t estimated_nodes = n * 2 + 16;
        size_t estimated_buckets = n * 2 + 16;
        size_t estimated_ptrs = n * 8 + 64;

        if (estimated_vertices < 64) estimated_vertices = 64;
        if (estimated_nodes < 16) estimated_nodes = 16;
        if (estimated_buckets < 16) estimated_buckets = 16;
        if (estimated_ptrs < 64) estimated_ptrs = 64;

        if (l1pf__vertex_pool_reserve(&p->graph.vertex_pool, estimated_vertices) != 0) {
            return L1PF_ERROR_OUT_OF_MEMORY;
        }
        if (l1pf__node_pool_reserve(&p->node_pool, estimated_nodes) != 0) {
            return L1PF_ERROR_OUT_OF_MEMORY;
        }
        if (l1pf__bucket_pool_reserve(&p->bucket_pool, estimated_buckets) != 0) {
            return L1PF_ERROR_OUT_OF_MEMORY;
        }
        if (l1pf__ptr_pool_reserve(&p->ptr_pool, estimated_ptrs) != 0) {
            return L1PF_ERROR_OUT_OF_MEMORY;
        }

        /* Pre-allocate pending_edges array.
         * Edge count is typically O(V*sqrt(V)) for visibility graphs. */
        size_t estimated_edges = n * 8 + 64;
        if (l1pf__array_reserve(&p->graph.pending_edges, estimated_edges) != 0) {
            return L1PF_ERROR_OUT_OF_MEMORY;
        }

        /* Pre-allocate vertex map to avoid rehashing during construction.
         * Use power-of-2 capacity for fast masking. */
        size_t map_capacity = (estimated_vertices * 10 / 7) + 16;
        /* Round up to next power of 2 */
        map_capacity--;
        map_capacity |= map_capacity >> 1;
        map_capacity |= map_capacity >> 2;
        map_capacity |= map_capacity >> 4;
        map_capacity |= map_capacity >> 8;
        map_capacity |= map_capacity >> 16;
        map_capacity++;
        if (l1pf__vertex_map_resize(&p->vertex_map, map_capacity) != 0) {
            return L1PF_ERROR_OUT_OF_MEMORY;
        }
    }

    /* Create target vertex */
    p->graph.target = l1pf__vertex_pool_alloc(&p->graph.vertex_pool, p->nil);
    if (!p->graph.target) return L1PF_ERROR_OUT_OF_MEMORY;
    p->graph.to_visit = p->nil;

    /* Build BSP tree */
    p->root = l1pf__make_tree(p, &p->geometry.corners, INT32_MIN, INT32_MAX);

    /* Finalize graph: convert pending edges to contiguous storage */
    if (l1pf__graph_finalize(&p->graph) != 0) {
        return L1PF_ERROR_OUT_OF_MEMORY;
    }

    /* Initialize graph (find components, landmarks) */
    if (l1pf__graph_init_components(&p->graph, p->nil) != 0) {
        return L1PF_ERROR_OUT_OF_MEMORY;
    }

    return L1PF_OK;
}

L1PF_API void l1pf_destroy(l1pf_planner* p) {
    if (!p) return;

    l1pf__geometry_free(&p->geometry);
    l1pf__graph_free(&p->graph);
    l1pf__vertex_map_free(&p->vertex_map);

    /* BSP tree is stored in pools - just free the pools */
    l1pf__node_pool_free(&p->node_pool);
    l1pf__bucket_pool_free(&p->bucket_pool);
    l1pf__ptr_pool_free(&p->ptr_pool);
    p->root = NULL;

    if (p->nil) {
        L1PF_FREE(p->nil);
    }

    L1PF_FREE(p);
}

L1PF_API double l1pf_search(
    l1pf_planner* p,
    int target_x, int target_y,
    int source_x, int source_y,
    l1pf_path* out_path)
{
    if (!p) return L1PF_INFINITY;

    /* Degenerate case: same point */
    if (target_x == source_x && target_y == source_y) {
        if (!l1pf__stab_box(&p->geometry, target_x, target_y, source_x, source_y)) {
            if (out_path) {
                l1pf_path_clear(out_path);
                /* Allocate once if needed, then no more allocations */
                if (out_path->capacity < 2) {
                    out_path->coords = (int*)L1PF_REALLOC(out_path->coords, 2 * sizeof(int));
                    if (out_path->coords) out_path->capacity = 2;
                }
                if (out_path->coords && out_path->capacity >= 2) {
                    out_path->coords[0] = source_x;
                    out_path->coords[1] = source_y;
                    out_path->count = 2;
                }
            }
            return 0.0;
        }
        return L1PF_INFINITY;
    }

    /* Easy case: direct connection */
    if (!l1pf__stab_box(&p->geometry, target_x, target_y, source_x, source_y)) {
        if (out_path) {
            l1pf_path_clear(out_path);
            int need = (source_x != target_x && source_y != target_y) ? 6 : 4;
            /* Allocate once if needed */
            if (out_path->capacity < need) {
                out_path->coords = (int*)L1PF_REALLOC(out_path->coords, (size_t)need * sizeof(int));
                if (out_path->coords) out_path->capacity = need;
            }
            if (out_path->coords && out_path->capacity >= need) {
                int idx = 0;
                out_path->coords[idx++] = target_x;
                out_path->coords[idx++] = target_y;
                if (source_x != target_x && source_y != target_y) {
                    out_path->coords[idx++] = source_x;
                    out_path->coords[idx++] = target_y;
                }
                out_path->coords[idx++] = source_x;
                out_path->coords[idx++] = source_y;
                out_path->count = idx;
            }
        }
        return abs(target_x - source_x) + abs(target_y - source_y);
    }

    /* If no BSP tree (no corners/obstacles), there's no path through graph */
    if (!p->root) return L1PF_INFINITY;

    /* Increment generation counter for lazy state clearing (O(1) instead of O(visited)) */
    p->generation++;

    /* Reset target vertex for this search */
    p->graph.target->pred = NULL;

    /* Set up graph for search */
    p->graph.src_x = source_x;
    p->graph.src_y = source_y;
    p->graph.dst_x = target_x;
    p->graph.dst_y = target_y;

    /* Connect target */
    l1pf__connect_nodes(p, p->root, true, target_x, target_y);

    /* Connect source */
    l1pf__connect_nodes(p, p->root, false, source_x, source_y);

    /* Run A* */
    return l1pf__search(p, out_path);
}

L1PF_API void l1pf_path_init(l1pf_path* path) {
    if (!path) return;
    path->coords = NULL;
    path->count = 0;
    path->capacity = 0;
}

L1PF_API void l1pf_path_free(l1pf_path* path) {
    if (!path) return;
    if (path->coords) {
        L1PF_FREE(path->coords);
        path->coords = NULL;
    }
    path->count = 0;
    path->capacity = 0;
}

L1PF_API void l1pf_path_clear(l1pf_path* path) {
    if (!path) return;
    path->count = 0;
}

L1PF_API l1pf_result l1pf_path_reserve(l1pf_path* path, int capacity) {
    if (!path) return L1PF_ERROR_INVALID_ARGUMENT;
    if (capacity <= path->capacity) return L1PF_OK;

    int* new_coords = (int*)L1PF_REALLOC(path->coords, (size_t)capacity * sizeof(int));
    if (!new_coords) return L1PF_ERROR_OUT_OF_MEMORY;

    path->coords = new_coords;
    path->capacity = capacity;
    return L1PF_OK;
}

L1PF_API l1pf_grid l1pf_grid_from_u8(const uint8_t* data, int width, int height) {
    l1pf__grid_storage_colmajor.data = data;
    l1pf__grid_storage_colmajor.width = width;
    l1pf__grid_storage_colmajor.height = height;

    l1pf_grid grid;
    grid.width = width;
    grid.height = height;
    grid.get = l1pf__u8_grid_get_colmajor;
    grid.user_data = &l1pf__grid_storage_colmajor;
    return grid;
}

L1PF_API l1pf_grid l1pf_grid_from_u8_rowmajor(const uint8_t* data, int width, int height) {
    l1pf__grid_storage_rowmajor.data = data;
    l1pf__grid_storage_rowmajor.width = width;
    l1pf__grid_storage_rowmajor.height = height;

    l1pf_grid grid;
    grid.width = width;
    grid.height = height;
    grid.get = l1pf__u8_grid_get_rowmajor;
    grid.user_data = &l1pf__grid_storage_rowmajor;
    return grid;
}

L1PF_API int l1pf_vertex_count(const l1pf_planner* p) {
    if (!p) return 0;
    return (int)p->graph.verts.count;
}

L1PF_API int l1pf_corner_count(const l1pf_planner* p) {
    if (!p) return 0;
    return (int)p->geometry.corners.count;
}

L1PF_API int l1pf_landmark_count(const l1pf_planner* p) {
    if (!p) return 0;
    return (int)p->graph.landmarks.count;
}

L1PF_API int l1pf_get_corner(const l1pf_planner* p, int index, int* out_x, int* out_y) {
    if (!p || index < 0 || (size_t)index >= p->geometry.corners.count) return -1;
    const l1pf__corner* c = (const l1pf__corner*)l1pf__array_get_const(&p->geometry.corners, (size_t)index);
    if (out_x) *out_x = c->x;
    if (out_y) *out_y = c->y;
    return 0;
}

L1PF_API int l1pf_get_vertex(const l1pf_planner* p, int index, int* out_x, int* out_y) {
    if (!p || index < 0 || (size_t)index >= p->graph.verts.count) return -1;
    l1pf__vertex* const* vp = (l1pf__vertex* const*)l1pf__array_get_const(&p->graph.verts, (size_t)index);
    const l1pf__vertex* v = *vp;
    if (out_x) *out_x = v->x;
    if (out_y) *out_y = v->y;
    return 0;
}

L1PF_API int l1pf_get_landmark(const l1pf_planner* p, int index, int* out_x, int* out_y) {
    if (!p || index < 0 || (size_t)index >= p->graph.landmarks.count) return -1;
    l1pf__vertex* const* vp = (l1pf__vertex* const*)l1pf__array_get_const(&p->graph.landmarks, (size_t)index);
    const l1pf__vertex* v = *vp;
    if (out_x) *out_x = v->x;
    if (out_y) *out_y = v->y;
    return 0;
}

L1PF_API int l1pf_vertex_edge_count(const l1pf_planner* p, int vertex_index) {
    if (!p || vertex_index < 0 || (size_t)vertex_index >= p->graph.verts.count) return 0;
    l1pf__vertex* const* vp = (l1pf__vertex* const*)l1pf__array_get_const(&p->graph.verts, (size_t)vertex_index);
    return (int)(*vp)->edge_count;
}

L1PF_API int l1pf_get_vertex_edge(const l1pf_planner* p, int vertex_index,
                                   int edge_index, int* out_x, int* out_y) {
    if (!p || vertex_index < 0 || (size_t)vertex_index >= p->graph.verts.count) return -1;
    l1pf__vertex* const* vp = (l1pf__vertex* const*)l1pf__array_get_const(&p->graph.verts, (size_t)vertex_index);
    const l1pf__vertex* v = *vp;
    if (edge_index < 0 || (size_t)edge_index >= v->edge_count) return -1;
    const l1pf__vertex* neighbor = p->graph.edge_pool.edges[v->edge_start + (size_t)edge_index];
    if (out_x) *out_x = neighbor->x;
    if (out_y) *out_y = neighbor->y;
    return 0;
}

#endif /* L1PF_IMPLEMENTATION */
