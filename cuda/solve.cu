// Advent of Code 2026 Day 10: Icy Expanse
//
// The host parses each region and multiplies the scores. Every shortest-path
// search runs on the CUDA device: distance fields, Part 1 robot paths, and the
// Part 2 broadcast search. There is no CPU fallback.
//
// Build: nvcc -O2 -std=c++17 -ccbin g++-12 -arch=sm_70 solve.cu -o solve
// Run:   ./solve example.txt
//        ./solve < example.txt

#include <cuda_runtime.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

static constexpr int MAX_ROBOTS = 16;
static constexpr int MAX_CELLS = 4096;
static constexpr int MAX_LOCAL = 2048;
static constexpr int MAX_PRED = 8;
static constexpr int INF = 0x3f3f3f3f;
static constexpr int HASH_CAP = 1 << 20;
static constexpr int MAX_NODES = 1 << 20;
static constexpr unsigned long long PAIR_LIMIT = 4000000ULL;

#define CUDA_CHECK(call)                                                              \
    do {                                                                              \
        cudaError_t _err = (call);                                                    \
        if (_err != cudaSuccess) {                                                    \
            std::fprintf(stderr, "CUDA error %s:%d: %s\n", __FILE__, __LINE__,         \
                         cudaGetErrorString(_err));                                   \
            std::exit(1);                                                             \
        }                                                                             \
    } while (0)

struct Region {
    int w = 0;
    int h = 0;
    int cells = 0;
    std::vector<unsigned char> walk;
    std::vector<unsigned char> shelter;
    std::vector<int> robots;
    std::vector<int> shelters;
};

struct Comp {
    std::vector<int> cells;
    std::vector<int> robots;
    std::vector<int> shelters;
};

// Open-addressed table. Only one device thread touches it during a search, so
// the entries need no atomics. Distance kernels are separate and finish first.
struct Slot {
    int g;
    unsigned short pos[MAX_ROBOTS];
};

// ---------------------------------------------------------------------------
// Device distance searches
// ---------------------------------------------------------------------------

// One block per source cell. Writes walking distance from sources[s] to every
// cell, or INF if the cell is unreachable.
__global__ void bfs_from_sources(const unsigned char* walk, int w, int h, int cells,
                                 const int* sources, int nsources, int* dist, int* queues,
                                 int* qcounts) {
    int s = blockIdx.x;
    if (s >= nsources) return;
    int* q = queues + s * cells;
    int* dist_s = dist + s * cells;

    for (int i = threadIdx.x; i < cells; i += blockDim.x) dist_s[i] = INF;
    __syncthreads();
    if (threadIdx.x == 0) {
        dist_s[sources[s]] = 0;
        q[0] = sources[s];
        qcounts[s] = 1;
    }
    __syncthreads();

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    int head = 0;
    while (head < qcounts[s]) {
        int level_end = qcounts[s];
        for (int qi = head + threadIdx.x; qi < level_end; qi += blockDim.x) {
            int cur = q[qi];
            int r = cur / w;
            int c = cur - r * w;
            for (int k = 0; k < 4; ++k) {
                int nr = r + dr[k];
                int nc = c + dc[k];
                if (nr < 0 || nc < 0 || nr >= h || nc >= w) continue;
                int nxt = nr * w + nc;
                if (!walk[nxt]) continue;
                if (atomicCAS(&dist_s[nxt], INF, dist_s[cur] + 1) == INF) {
                    int slot = atomicAdd(&qcounts[s], 1);
                    q[slot] = nxt;
                }
            }
        }
        __syncthreads();
        head = level_end;
    }
}

// Reverse adjacency: rev_n[dir * nloc + cell] predecessors are stored at
// rev[(dir * nloc + cell) * MAX_PRED + k]. A blocked move is a self-loop, so
// the cell itself is one predecessor of staying put.
__global__ void reverse_bfs_one(const int* rev, const int* rev_n, int nloc, int goal, int* dist,
                                int* queue, int* qcount) {
    for (int i = threadIdx.x; i < nloc; i += blockDim.x) dist[i] = INF;
    __syncthreads();
    if (threadIdx.x == 0) {
        dist[goal] = 0;
        queue[0] = goal;
        *qcount = 1;
    }
    __syncthreads();

    int head = 0;
    while (head < *qcount) {
        int level_end = *qcount;
        for (int qi = head + threadIdx.x; qi < level_end; qi += blockDim.x) {
            int cur = queue[qi];
            int nd = dist[cur] + 1;
            for (int dir = 0; dir < 4; ++dir) {
                int cnt = rev_n[dir * nloc + cur];
                for (int k = 0; k < cnt; ++k) {
                    int prev = rev[(dir * nloc + cur) * MAX_PRED + k];
                    if (atomicCAS(&dist[prev], INF, nd) == INF) {
                        int slot = atomicAdd(qcount, 1);
                        queue[slot] = prev;
                    }
                }
            }
        }
        __syncthreads();
        head = level_end;
    }
}

// Exact broadcast cost for two isolated robots, from every pair of local cells.
// Index is local_a * nloc_b + local_b.
__global__ void reverse_bfs_pair(const int* rev_a, const int* rev_na, const int* rev_b,
                                 const int* rev_nb, int nloc_a, int nloc_b, int goal_a, int goal_b,
                                 int* dist, int* queue, int* qcount) {
    int states = nloc_a * nloc_b;
    for (int i = threadIdx.x; i < states; i += blockDim.x) dist[i] = INF;
    __syncthreads();
    if (threadIdx.x == 0) {
        int goal = goal_a * nloc_b + goal_b;
        dist[goal] = 0;
        queue[0] = goal;
        *qcount = 1;
    }
    __syncthreads();

    int head = 0;
    while (head < *qcount) {
        int level_end = *qcount;
        for (int qi = head + threadIdx.x; qi < level_end; qi += blockDim.x) {
            int cur = queue[qi];
            int la = cur / nloc_b;
            int lb = cur - la * nloc_b;
            int nd = dist[cur] + 1;
            for (int dir = 0; dir < 4; ++dir) {
                int ca = rev_na[dir * nloc_a + la];
                int cb = rev_nb[dir * nloc_b + lb];
                for (int ia = 0; ia < ca; ++ia) {
                    int pa = rev_a[(dir * nloc_a + la) * MAX_PRED + ia];
                    for (int ib = 0; ib < cb; ++ib) {
                        int pb = rev_b[(dir * nloc_b + lb) * MAX_PRED + ib];
                        int prev = pa * nloc_b + pb;
                        if (atomicCAS(&dist[prev], INF, nd) == INF) {
                            int slot = atomicAdd(qcount, 1);
                            queue[slot] = prev;
                        }
                    }
                }
            }
        }
        __syncthreads();
        head = level_end;
    }
}

// ---------------------------------------------------------------------------
// Device A* / BFS searches. One thread owns the whole search so the open list
// and hash table stay consistent. Distance tables are already on the device.
// ---------------------------------------------------------------------------

__device__ unsigned hash_pos(const unsigned short* pos, int n) {
    unsigned h = 2166136261u;
    for (int i = 0; i < n; ++i) {
        h ^= pos[i];
        h *= 16777619u;
    }
    return h;
}

__device__ bool same_pos(const Slot& slot, const unsigned short* pos, int n) {
    for (int i = 0; i < n; ++i) {
        if (slot.pos[i] != pos[i]) return false;
    }
    return true;
}

// Returns the slot, and sets *improved when gnew is better than the stored cost.
__device__ int hash_touch(Slot* table, int mask, const unsigned short* pos, int n, int gnew,
                          int* improved) {
    unsigned h = hash_pos(pos, n);
    *improved = 0;
    for (int probe = 0; probe <= mask; ++probe) {
        int slot = (int)((h + (unsigned)probe) & (unsigned)mask);
        if (table[slot].g == INF) {
            table[slot].g = gnew;
            for (int i = 0; i < n; ++i) table[slot].pos[i] = pos[i];
            *improved = 1;
            return slot;
        }
        if (same_pos(table[slot], pos, n)) {
            if (gnew < table[slot].g) {
                table[slot].g = gnew;
                *improved = 1;
            }
            return slot;
        }
    }
    return -1;
}

__device__ int max_robot_dist(const unsigned short* pos, int n, const int* dist, int cells) {
    int h = 0;
    for (int i = 0; i < n; ++i) {
        int d = dist[i * cells + (int)pos[i]];
        if (d >= INF) return INF;
        if (d > h) h = d;
    }
    return h;
}

__device__ int pair_bound(const unsigned short* pos, int n, const int* pair, const int* pair_off,
                          const int* local_of, const int* nloc) {
    int h = 0;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            int li = local_of[(int)pos[i] * MAX_ROBOTS + i];
            int lj = local_of[(int)pos[j] * MAX_ROBOTS + j];
            if (li < 0 || lj < 0) return INF;
            int d = pair[pair_off[i * MAX_ROBOTS + j] + li * nloc[j] + lj];
            if (d >= INF) return INF;
            if (d > h) h = d;
        }
    }
    return h;
}

// Part 2. State is the tuple of robot cells. One broadcast moves every robot
// that can step in that direction; a crystal leaves that robot where it is.
// buckets stores node ids grouped by f = g + h. Because h changes by at most 1
// and every edge costs 1, scanning f upward is an admissible A* order.
__global__ void search_broadcast(const unsigned char* walk, int w, int h, int cells, int nrobots,
                                 const unsigned short* start, const int* dist, const int* pair,
                                 const int* pair_off, const int* local_of, const int* nloc,
                                 int use_pair, Slot* table, int* node_slot, int* node_next,
                                 int* bucket_head, int* bucket_count, int* result) {
    if (threadIdx.x != 0 || blockIdx.x != 0) return;

    for (int i = 0; i < HASH_CAP; ++i) table[i].g = INF;
    for (int f = 0; f < 4096; ++f) {
        bucket_head[f] = -1;
        bucket_count[f] = 0;
    }

    unsigned short pos[MAX_ROBOTS];
    for (int i = 0; i < nrobots; ++i) pos[i] = start[i];

    int h0 = max_robot_dist(pos, nrobots, dist, cells);
    if (use_pair && nrobots >= 2) {
        int hp = pair_bound(pos, nrobots, pair, pair_off, local_of, nloc);
        if (hp > h0) h0 = hp;
    }
    if (h0 >= INF || h0 >= 4096) {
        result[0] = -1;
        return;
    }

    int improved = 0;
    int slot = hash_touch(table, HASH_CAP - 1, pos, nrobots, 0, &improved);
    if (slot < 0) {
        result[0] = -2;
        return;
    }
    node_slot[0] = slot;
    node_next[0] = -1;
    bucket_head[h0] = 0;
    bucket_count[h0] = 1;
    int nodes = 1;

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    for (int f = h0; f < 4096; ++f) {
        // Pop from the head so a successor that lands back in this same f is
        // still expanded before f advances. h is consistent, so f never drops.
        while (bucket_head[f] >= 0) {
            int id = bucket_head[f];
            bucket_head[f] = node_next[id];
            int cur_slot = node_slot[id];
            for (int i = 0; i < nrobots; ++i) pos[i] = table[cur_slot].pos[i];
            int g = table[cur_slot].g;
            int hcur = max_robot_dist(pos, nrobots, dist, cells);
            if (use_pair && nrobots >= 2) {
                int hp = pair_bound(pos, nrobots, pair, pair_off, local_of, nloc);
                if (hp > hcur) hcur = hp;
            }
            if (g + hcur != f) {
                continue;  // a cheaper route reached this state later
            }
            if (hcur == 0) {
                result[0] = g;
                return;
            }

            for (int dir = 0; dir < 4; ++dir) {
                unsigned short nxt[MAX_ROBOTS];
                for (int r = 0; r < nrobots; ++r) {
                    int cur = (int)pos[r];
                    int rr = cur / w;
                    int cc = cur - rr * w;
                    int nr = rr + dr[dir];
                    int nc = cc + dc[dir];
                    int dest = cur;
                    if (nr >= 0 && nc >= 0 && nr < h && nc < w) {
                        int cand = nr * w + nc;
                        if (walk[cand]) dest = cand;
                    }
                    nxt[r] = (unsigned short)dest;
                }
                int h2 = max_robot_dist(nxt, nrobots, dist, cells);
                if (use_pair && nrobots >= 2) {
                    int hp = pair_bound(nxt, nrobots, pair, pair_off, local_of, nloc);
                    if (hp > h2) h2 = hp;
                }
                if (h2 >= INF) continue;
                int g2 = g + 1;
                int f2 = g2 + h2;
                if (f2 < f || f2 >= 4096) {
                    result[0] = -3;
                    return;
                }
                int better = 0;
                int slot2 = hash_touch(table, HASH_CAP - 1, nxt, nrobots, g2, &better);
                if (slot2 < 0) {
                    result[0] = -2;
                    return;
                }
                if (!better) continue;
                if (nodes >= MAX_NODES) {
                    result[0] = -4;
                    return;
                }
                node_slot[nodes] = slot2;
                node_next[nodes] = bucket_head[f2];
                bucket_head[f2] = nodes;
                bucket_count[f2] += 1;
                nodes += 1;
            }
        }
    }
    result[0] = -1;
}

// Part 1 when several robots share a compartment. One instruction moves one
// robot one step onto a free path or shelter. Robots are interchangeable, so
// the state is the sorted set of occupied cells. The bound is the cheapest
// assignment of robots to distinct shelters using walking distance, ignoring
// other robots. That bound never overestimates and changes by at most 1.
// Cheapest assignment of the robots in st to distinct shelters.
// best and next are scratch arrays of length 1 << nrobots.
__device__ int matching_cost(const unsigned short* st, int nrobots, const int* shelter_dist,
                             int nshelters, int cells, int* best, int* next) {
    int limit = 1 << nrobots;
    for (int m = 0; m < limit; ++m) best[m] = INF;
    best[0] = 0;
    for (int r = 0; r < nrobots; ++r) {
        for (int m = 0; m < limit; ++m) next[m] = INF;
        for (int m = 0; m < limit; ++m) {
            if (best[m] >= INF) continue;
            for (int s = 0; s < nshelters; ++s) {
                if (m & (1 << s)) continue;
                int d = shelter_dist[s * cells + (int)st[r]];
                if (d >= INF) continue;
                int nm = m | (1 << s);
                int cost = best[m] + d;
                if (cost < next[nm]) next[nm] = cost;
            }
        }
        for (int m = 0; m < limit; ++m) best[m] = next[m];
    }
    return best[limit - 1];
}

__global__ void search_crowded(const unsigned char* walk, int w, int h, int cells, int nrobots,
                               const unsigned short* start, const int* shelter_dist, int nshelters,
                               Slot* table, int* node_slot, int* node_next, int* bucket_head,
                               int* dp_best, int* dp_next, int* result) {
    if (threadIdx.x != 0 || blockIdx.x != 0) return;

    for (int i = 0; i < HASH_CAP; ++i) table[i].g = INF;
    for (int f = 0; f < 4096; ++f) bucket_head[f] = -1;

    unsigned short pos[MAX_ROBOTS];
    for (int i = 0; i < nrobots; ++i) pos[i] = start[i];

    int h0 = matching_cost(pos, nrobots, shelter_dist, nshelters, cells, dp_best, dp_next);
    if (h0 >= INF || h0 >= 4096) {
        result[0] = -1;
        return;
    }
    int improved = 0;
    int slot = hash_touch(table, HASH_CAP - 1, pos, nrobots, 0, &improved);
    node_slot[0] = slot;
    node_next[0] = -1;
    bucket_head[h0] = 0;
    int nodes = 1;

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    for (int f = h0; f < 4096; ++f) {
        while (bucket_head[f] >= 0) {
            int id = bucket_head[f];
            bucket_head[f] = node_next[id];
            int cur_slot = node_slot[id];
            for (int i = 0; i < nrobots; ++i) pos[i] = table[cur_slot].pos[i];
            int g = table[cur_slot].g;
            int hcur = matching_cost(pos, nrobots, shelter_dist, nshelters, cells, dp_best, dp_next);
            if (g + hcur != f) {
                continue;
            }
            if (hcur == 0) {
                result[0] = g;
                return;
            }
            for (int r = 0; r < nrobots; ++r) {
                int cur = (int)pos[r];
                int rr = cur / w;
                int cc = cur - rr * w;
                for (int dir = 0; dir < 4; ++dir) {
                    int nr = rr + dr[dir];
                    int nc = cc + dc[dir];
                    if (nr < 0 || nc < 0 || nr >= h || nc >= w) continue;
                    int cand = nr * w + nc;
                    if (!walk[cand]) continue;
                    bool occupied = false;
                    for (int o = 0; o < nrobots; ++o) {
                        if ((int)pos[o] == cand) occupied = true;
                    }
                    if (occupied) continue;
                    unsigned short nxt[MAX_ROBOTS];
                    for (int o = 0; o < nrobots; ++o) nxt[o] = pos[o];
                    nxt[r] = (unsigned short)cand;
                    for (int a = 0; a < nrobots; ++a) {
                        for (int b = a + 1; b < nrobots; ++b) {
                            if (nxt[b] < nxt[a]) {
                                unsigned short tmp = nxt[a];
                                nxt[a] = nxt[b];
                                nxt[b] = tmp;
                            }
                        }
                    }
                    int h2 = matching_cost(nxt, nrobots, shelter_dist, nshelters, cells, dp_best,
                                           dp_next);
                    if (h2 >= INF) continue;
                    int g2 = g + 1;
                    int f2 = g2 + h2;
                    if (f2 < f || f2 >= 4096) {
                        result[0] = -3;
                        return;
                    }
                    int better = 0;
                    int slot2 = hash_touch(table, HASH_CAP - 1, nxt, nrobots, g2, &better);
                    if (slot2 < 0) {
                        result[0] = -2;
                        return;
                    }
                    if (!better) continue;
                    if (nodes >= MAX_NODES) {
                        result[0] = -4;
                        return;
                    }
                    node_slot[nodes] = slot2;
                    node_next[nodes] = bucket_head[f2];
                    bucket_head[f2] = nodes;
                    nodes += 1;
                }
            }
        }
    }
    result[0] = -1;
}

// Part 1, one robot alone in its compartment. Breadth-first search to the
// first shelter. Result is the distance, or -1.
__global__ void search_one_robot(const unsigned char* walk, const unsigned char* shelter, int w,
                                 int h, int cells, int start, int* queue, int* dist, int* result) {
    if (threadIdx.x != 0 || blockIdx.x != 0) return;
    for (int i = 0; i < cells; ++i) dist[i] = -1;
    int qh = 0, qt = 0;
    queue[qt++] = start;
    dist[start] = 0;
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    while (qh < qt) {
        int cur = queue[qh++];
        if (shelter[cur]) {
            result[0] = dist[cur];
            return;
        }
        int r = cur / w;
        int c = cur - r * w;
        for (int k = 0; k < 4; ++k) {
            int nr = r + dr[k];
            int nc = c + dc[k];
            if (nr < 0 || nc < 0 || nr >= h || nc >= w) continue;
            int nxt = nr * w + nc;
            if (!walk[nxt] || dist[nxt] >= 0) continue;
            dist[nxt] = dist[cur] + 1;
            queue[qt++] = nxt;
        }
    }
    result[0] = -1;
}

// ---------------------------------------------------------------------------
// Host
// ---------------------------------------------------------------------------

static std::string read_all(const std::string& path) {
    std::istream* in = &std::cin;
    std::ifstream file;
    if (!path.empty()) {
        file.open(path);
        if (!file) {
            std::fprintf(stderr, "cannot open %s\n", path.c_str());
            std::exit(1);
        }
        in = &file;
    }
    std::ostringstream ss;
    ss << in->rdbuf();
    return ss.str();
}

static std::vector<Region> parse_regions(const std::string& text) {
    std::vector<std::vector<std::string>> blocks;
    std::vector<std::string> cur;
    std::string line;
    std::istringstream in(text);
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) {
            if (!cur.empty()) {
                blocks.push_back(cur);
                cur.clear();
            }
        } else {
            cur.push_back(line);
        }
    }
    if (!cur.empty()) blocks.push_back(cur);

    std::vector<Region> regions;
    for (const auto& rows : blocks) {
        Region reg;
        reg.h = (int)rows.size();
        reg.w = (int)rows[0].size();
        reg.cells = reg.w * reg.h;
        if (reg.cells <= 0 || reg.cells > MAX_CELLS) {
            std::fprintf(stderr, "region %d x %d exceeds %d cells\n", reg.w, reg.h, MAX_CELLS);
            std::exit(1);
        }
        reg.walk.assign(reg.cells, 0);
        reg.shelter.assign(reg.cells, 0);
        for (int r = 0; r < reg.h; ++r) {
            if ((int)rows[r].size() != reg.w) {
                std::fprintf(stderr, "ragged region\n");
                std::exit(1);
            }
            for (int c = 0; c < reg.w; ++c) {
                char ch = rows[r][c];
                int id = r * reg.w + c;
                if (ch == '#') continue;
                if (ch != '.' && ch != '@' && ch != 'S') {
                    std::fprintf(stderr, "unexpected map character '%c'\n", ch);
                    std::exit(1);
                }
                reg.walk[id] = 1;
                if (ch == '@') reg.robots.push_back(id);
                if (ch == 'S') {
                    reg.shelter[id] = 1;
                    reg.shelters.push_back(id);
                }
            }
        }
        if (reg.robots.empty() || reg.robots.size() != reg.shelters.size()) {
            std::fprintf(stderr, "each region needs the same positive number of robots and shelters\n");
            std::exit(1);
        }
        if ((int)reg.robots.size() > MAX_ROBOTS) {
            std::fprintf(stderr, "region has more than %d robots\n", MAX_ROBOTS);
            std::exit(1);
        }
        regions.push_back(std::move(reg));
    }
    return regions;
}

static std::vector<Comp> compartments(const Region& reg) {
    std::vector<char> seen(reg.cells, 0);
    std::vector<Comp> out;
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    for (int i = 0; i < reg.cells; ++i) {
        if (!reg.walk[i] || seen[i]) continue;
        Comp comp;
        std::vector<int> stack = {i};
        seen[i] = 1;
        while (!stack.empty()) {
            int cur = stack.back();
            stack.pop_back();
            comp.cells.push_back(cur);
            int r = cur / reg.w;
            int c = cur - r * reg.w;
            for (int k = 0; k < 4; ++k) {
                int nr = r + dr[k];
                int nc = c + dc[k];
                if (nr < 0 || nc < 0 || nr >= reg.h || nc >= reg.w) continue;
                int nxt = nr * reg.w + nc;
                if (!reg.walk[nxt] || seen[nxt]) continue;
                seen[nxt] = 1;
                stack.push_back(nxt);
            }
        }
        for (int id : comp.cells) {
            if (std::find(reg.robots.begin(), reg.robots.end(), id) != reg.robots.end())
                comp.robots.push_back(id);
            if (reg.shelter[id]) comp.shelters.push_back(id);
        }
        if (comp.robots.empty() && comp.shelters.empty()) continue;
        if (comp.robots.size() != comp.shelters.size()) {
            std::fprintf(stderr, "a walled compartment has unequal robots and shelters\n");
            std::exit(1);
        }
        if ((int)comp.cells.size() > MAX_LOCAL) {
            std::fprintf(stderr, "compartment exceeds %d cells\n", MAX_LOCAL);
            std::exit(1);
        }
        out.push_back(std::move(comp));
    }
    return out;
}

struct LocalMap {
    int nloc = 0;
    int shelter = -1;
    std::vector<int> local_of;  // grid cell -> local index, or -1
    std::vector<int> rev;       // 4 * nloc * MAX_PRED
    std::vector<int> rev_n;     // 4 * nloc
};

static LocalMap build_local(const Region& reg, const Comp& comp) {
    LocalMap m;
    m.nloc = (int)comp.cells.size();
    m.local_of.assign(reg.cells, -1);
    std::vector<int> cells = comp.cells;
    std::sort(cells.begin(), cells.end());
    for (int i = 0; i < m.nloc; ++i) m.local_of[cells[i]] = i;
    m.shelter = m.local_of[comp.shelters[0]];
    m.rev.assign(4 * m.nloc * MAX_PRED, 0);
    m.rev_n.assign(4 * m.nloc, 0);
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    for (int li = 0; li < m.nloc; ++li) {
        int cur = cells[li];
        int r = cur / reg.w;
        int c = cur - r * reg.w;
        for (int dir = 0; dir < 4; ++dir) {
            int nr = r + dr[dir];
            int nc = c + dc[dir];
            int nxt = li;
            if (nr >= 0 && nc >= 0 && nr < reg.h && nc < reg.w) {
                int cand = nr * reg.w + nc;
                if (reg.walk[cand] && m.local_of[cand] >= 0) nxt = m.local_of[cand];
            }
            int slot = m.rev_n[dir * m.nloc + nxt]++;
            if (slot >= MAX_PRED) {
                std::fprintf(stderr, "compartment predecessor overflow\n");
                std::exit(1);
            }
            m.rev[(dir * m.nloc + nxt) * MAX_PRED + slot] = li;
        }
    }
    return m;
}

static void fail_search(int code, const char* what) {
    if (code >= 0) return;
    std::fprintf(stderr, "%s search failed (%d)\n", what, code);
    std::exit(1);
}

struct SearchMem {
    Slot* table = nullptr;
    int* node_slot = nullptr;
    int* node_next = nullptr;
    int* bucket_head = nullptr;
    int* bucket_count = nullptr;
    int* result = nullptr;
    int* queue = nullptr;
    int* dist = nullptr;

    void alloc(int cells) {
        CUDA_CHECK(cudaMalloc(&table, (size_t)HASH_CAP * sizeof(Slot)));
        CUDA_CHECK(cudaMalloc(&node_slot, (size_t)MAX_NODES * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&node_next, (size_t)MAX_NODES * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&bucket_head, 4096 * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&bucket_count, 4096 * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&result, sizeof(int)));
        CUDA_CHECK(cudaMalloc(&queue, (size_t)cells * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&dist, (size_t)cells * sizeof(int)));
    }
    void release() {
        cudaFree(table);
        cudaFree(node_slot);
        cudaFree(node_next);
        cudaFree(bucket_head);
        cudaFree(bucket_count);
        cudaFree(result);
        cudaFree(queue);
        cudaFree(dist);
    }
};

static long long solve_part1(const Region& reg, const unsigned char* d_walk,
                             const unsigned char* d_shelter, SearchMem& mem) {
    auto comps = compartments(reg);
    long long total = 0;
    for (const Comp& comp : comps) {
        if (comp.robots.size() == 1) {
            int start = comp.robots[0];
            search_one_robot<<<1, 1>>>(d_walk, d_shelter, reg.w, reg.h, reg.cells, start, mem.queue,
                                       mem.dist, mem.result);
            CUDA_CHECK(cudaGetLastError());
            int dist = -1;
            CUDA_CHECK(cudaMemcpy(&dist, mem.result, sizeof(int), cudaMemcpyDeviceToHost));
            fail_search(dist, "part 1");
            total += dist;
            continue;
        }

        int ns = (int)comp.shelters.size();
        int* d_sources = nullptr;
        int* d_sdist = nullptr;
        int* d_queues = nullptr;
        int* d_counts = nullptr;
        CUDA_CHECK(cudaMalloc(&d_sources, ns * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&d_sdist, (size_t)ns * reg.cells * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&d_queues, (size_t)ns * reg.cells * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&d_counts, ns * sizeof(int)));
        CUDA_CHECK(cudaMemcpy(d_sources, comp.shelters.data(), ns * sizeof(int),
                              cudaMemcpyHostToDevice));
        bfs_from_sources<<<ns, 128>>>(d_walk, reg.w, reg.h, reg.cells, d_sources, ns, d_sdist,
                                      d_queues, d_counts);
        CUDA_CHECK(cudaGetLastError());
        CUDA_CHECK(cudaDeviceSynchronize());

        std::vector<int> sorted = comp.robots;
        std::sort(sorted.begin(), sorted.end());
        std::vector<unsigned short> start(sorted.size());
        for (size_t i = 0; i < sorted.size(); ++i) start[i] = (unsigned short)sorted[i];
        unsigned short* d_start = nullptr;
        int* d_best = nullptr;
        int* d_next = nullptr;
        int dp_n = 1 << (int)start.size();
        CUDA_CHECK(cudaMalloc(&d_start, start.size() * sizeof(unsigned short)));
        CUDA_CHECK(cudaMalloc(&d_best, (size_t)dp_n * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&d_next, (size_t)dp_n * sizeof(int)));
        CUDA_CHECK(cudaMemcpy(d_start, start.data(), start.size() * sizeof(unsigned short),
                              cudaMemcpyHostToDevice));
        search_crowded<<<1, 1>>>(d_walk, reg.w, reg.h, reg.cells, (int)start.size(), d_start,
                                 d_sdist, ns, mem.table, mem.node_slot, mem.node_next,
                                 mem.bucket_head, d_best, d_next, mem.result);
        CUDA_CHECK(cudaGetLastError());
        int cost = -1;
        CUDA_CHECK(cudaMemcpy(&cost, mem.result, sizeof(int), cudaMemcpyDeviceToHost));
        fail_search(cost, "part 1 crowded");
        total += cost;
        cudaFree(d_sources);
        cudaFree(d_sdist);
        cudaFree(d_queues);
        cudaFree(d_counts);
        cudaFree(d_start);
        cudaFree(d_best);
        cudaFree(d_next);
    }
    return total;
}

static long long solve_part2(const Region& reg, const unsigned char* d_walk, SearchMem& mem) {
    auto comps = compartments(reg);
    int n = (int)reg.robots.size();
    std::vector<int> robot_comp(n, -1);
    for (int i = 0; i < n; ++i) {
        for (int ci = 0; ci < (int)comps.size(); ++ci) {
            const auto& rs = comps[ci].robots;
            if (std::find(rs.begin(), rs.end(), reg.robots[i]) != rs.end()) robot_comp[i] = ci;
        }
        if (robot_comp[i] < 0) {
            std::fprintf(stderr, "robot is not inside a compartment\n");
            std::exit(1);
        }
    }

    bool isolated = true;
    for (const Comp& comp : comps) {
        if (comp.robots.size() != 1) isolated = false;
    }

    std::vector<int> dist_host((size_t)n * reg.cells, INF);
    std::vector<int> nloc_host(MAX_ROBOTS, 1);
    std::vector<int> local_host((size_t)reg.cells * MAX_ROBOTS, -1);
    std::vector<LocalMap> locals(comps.size());

    if (isolated) {
        for (int ci = 0; ci < (int)comps.size(); ++ci) locals[ci] = build_local(reg, comps[ci]);
        for (int i = 0; i < n; ++i) {
            int ci = robot_comp[i];
            const LocalMap& lm = locals[ci];
            nloc_host[i] = lm.nloc;
            for (int cell = 0; cell < reg.cells; ++cell)
                local_host[cell * MAX_ROBOTS + i] = lm.local_of[cell];

            int *d_rev = nullptr, *d_revn = nullptr, *d_ldist = nullptr, *d_q = nullptr,
                *d_qc = nullptr;
            CUDA_CHECK(cudaMalloc(&d_rev, lm.rev.size() * sizeof(int)));
            CUDA_CHECK(cudaMalloc(&d_revn, lm.rev_n.size() * sizeof(int)));
            CUDA_CHECK(cudaMalloc(&d_ldist, lm.nloc * sizeof(int)));
            CUDA_CHECK(cudaMalloc(&d_q, lm.nloc * sizeof(int)));
            CUDA_CHECK(cudaMalloc(&d_qc, sizeof(int)));
            CUDA_CHECK(cudaMemcpy(d_rev, lm.rev.data(), lm.rev.size() * sizeof(int),
                                  cudaMemcpyHostToDevice));
            CUDA_CHECK(cudaMemcpy(d_revn, lm.rev_n.data(), lm.rev_n.size() * sizeof(int),
                                  cudaMemcpyHostToDevice));
            reverse_bfs_one<<<1, 64>>>(d_rev, d_revn, lm.nloc, lm.shelter, d_ldist, d_q, d_qc);
            CUDA_CHECK(cudaGetLastError());
            std::vector<int> local_dist(lm.nloc);
            CUDA_CHECK(cudaMemcpy(local_dist.data(), d_ldist, lm.nloc * sizeof(int),
                                  cudaMemcpyDeviceToHost));
            cudaFree(d_rev);
            cudaFree(d_revn);
            cudaFree(d_ldist);
            cudaFree(d_q);
            cudaFree(d_qc);
            for (int cell = 0; cell < reg.cells; ++cell) {
                int li = lm.local_of[cell];
                dist_host[(size_t)i * reg.cells + cell] = (li >= 0) ? local_dist[li] : INF;
            }
        }
    } else {
        // Robots share corridors. Bound each robot by distance to the nearest
        // shelter, and do not build pair tables.
        int ns = (int)reg.shelters.size();
        int *d_sources = nullptr, *d_sdist = nullptr, *d_queues = nullptr, *d_counts = nullptr;
        CUDA_CHECK(cudaMalloc(&d_sources, ns * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&d_sdist, (size_t)ns * reg.cells * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&d_queues, (size_t)ns * reg.cells * sizeof(int)));
        CUDA_CHECK(cudaMalloc(&d_counts, ns * sizeof(int)));
        CUDA_CHECK(cudaMemcpy(d_sources, reg.shelters.data(), ns * sizeof(int),
                              cudaMemcpyHostToDevice));
        bfs_from_sources<<<ns, 128>>>(d_walk, reg.w, reg.h, reg.cells, d_sources, ns, d_sdist,
                                      d_queues, d_counts);
        CUDA_CHECK(cudaGetLastError());
        std::vector<int> sdist((size_t)ns * reg.cells);
        CUDA_CHECK(cudaMemcpy(sdist.data(), d_sdist, sdist.size() * sizeof(int),
                              cudaMemcpyDeviceToHost));
        cudaFree(d_sources);
        cudaFree(d_sdist);
        cudaFree(d_queues);
        cudaFree(d_counts);
        for (int i = 0; i < n; ++i) {
            for (int cell = 0; cell < reg.cells; ++cell) {
                int best = INF;
                for (int s = 0; s < ns; ++s)
                    best = std::min(best, sdist[(size_t)s * reg.cells + cell]);
                dist_host[(size_t)i * reg.cells + cell] = best;
            }
        }
    }

    int use_pair = 0;
    std::vector<int> pair_host;
    std::vector<int> pair_off(MAX_ROBOTS * MAX_ROBOTS, 0);
    if (isolated && n >= 2) {
        use_pair = 1;
        for (int i = 0; i < n && use_pair; ++i) {
            for (int j = i + 1; j < n; ++j) {
                unsigned long long prod =
                    (unsigned long long)nloc_host[i] * (unsigned long long)nloc_host[j];
                if (prod == 0 || prod > PAIR_LIMIT) use_pair = 0;
            }
        }
    }
    if (use_pair) {
        int cursor = 0;
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                pair_off[i * MAX_ROBOTS + j] = cursor;
                const LocalMap& a = locals[robot_comp[i]];
                const LocalMap& b = locals[robot_comp[j]];
                int states = a.nloc * b.nloc;
                int *d_ra = nullptr, *d_na = nullptr, *d_rb = nullptr, *d_nb = nullptr;
                int *d_pd = nullptr, *d_q = nullptr, *d_qc = nullptr;
                CUDA_CHECK(cudaMalloc(&d_ra, a.rev.size() * sizeof(int)));
                CUDA_CHECK(cudaMalloc(&d_na, a.rev_n.size() * sizeof(int)));
                CUDA_CHECK(cudaMalloc(&d_rb, b.rev.size() * sizeof(int)));
                CUDA_CHECK(cudaMalloc(&d_nb, b.rev_n.size() * sizeof(int)));
                CUDA_CHECK(cudaMalloc(&d_pd, states * sizeof(int)));
                CUDA_CHECK(cudaMalloc(&d_q, states * sizeof(int)));
                CUDA_CHECK(cudaMalloc(&d_qc, sizeof(int)));
                CUDA_CHECK(
                    cudaMemcpy(d_ra, a.rev.data(), a.rev.size() * sizeof(int), cudaMemcpyHostToDevice));
                CUDA_CHECK(cudaMemcpy(d_na, a.rev_n.data(), a.rev_n.size() * sizeof(int),
                                      cudaMemcpyHostToDevice));
                CUDA_CHECK(
                    cudaMemcpy(d_rb, b.rev.data(), b.rev.size() * sizeof(int), cudaMemcpyHostToDevice));
                CUDA_CHECK(cudaMemcpy(d_nb, b.rev_n.data(), b.rev_n.size() * sizeof(int),
                                      cudaMemcpyHostToDevice));
                reverse_bfs_pair<<<1, 128>>>(d_ra, d_na, d_rb, d_nb, a.nloc, b.nloc, a.shelter,
                                             b.shelter, d_pd, d_q, d_qc);
                CUDA_CHECK(cudaGetLastError());
                std::vector<int> table(states);
                CUDA_CHECK(
                    cudaMemcpy(table.data(), d_pd, states * sizeof(int), cudaMemcpyDeviceToHost));
                pair_host.insert(pair_host.end(), table.begin(), table.end());
                cursor += states;
                cudaFree(d_ra);
                cudaFree(d_na);
                cudaFree(d_rb);
                cudaFree(d_nb);
                cudaFree(d_pd);
                cudaFree(d_q);
                cudaFree(d_qc);
            }
        }
    }

    int* d_dist = nullptr;
    CUDA_CHECK(cudaMalloc(&d_dist, dist_host.size() * sizeof(int)));
    CUDA_CHECK(cudaMemcpy(d_dist, dist_host.data(), dist_host.size() * sizeof(int),
                          cudaMemcpyHostToDevice));

    int *d_pair = nullptr, *d_off = nullptr, *d_local = nullptr, *d_nloc = nullptr;
    if (use_pair) {
        CUDA_CHECK(cudaMalloc(&d_pair, pair_host.size() * sizeof(int)));
        CUDA_CHECK(cudaMemcpy(d_pair, pair_host.data(), pair_host.size() * sizeof(int),
                              cudaMemcpyHostToDevice));
        CUDA_CHECK(cudaMalloc(&d_off, pair_off.size() * sizeof(int)));
        CUDA_CHECK(cudaMemcpy(d_off, pair_off.data(), pair_off.size() * sizeof(int),
                              cudaMemcpyHostToDevice));
        CUDA_CHECK(cudaMalloc(&d_local, local_host.size() * sizeof(int)));
        CUDA_CHECK(cudaMemcpy(d_local, local_host.data(), local_host.size() * sizeof(int),
                              cudaMemcpyHostToDevice));
        CUDA_CHECK(cudaMalloc(&d_nloc, MAX_ROBOTS * sizeof(int)));
        CUDA_CHECK(cudaMemcpy(d_nloc, nloc_host.data(), MAX_ROBOTS * sizeof(int),
                              cudaMemcpyHostToDevice));
    }

    std::vector<unsigned short> start(n);
    for (int i = 0; i < n; ++i) start[i] = (unsigned short)reg.robots[i];
    unsigned short* d_start = nullptr;
    CUDA_CHECK(cudaMalloc(&d_start, n * sizeof(unsigned short)));
    CUDA_CHECK(
        cudaMemcpy(d_start, start.data(), n * sizeof(unsigned short), cudaMemcpyHostToDevice));

    search_broadcast<<<1, 1>>>(d_walk, reg.w, reg.h, reg.cells, n, d_start, d_dist, d_pair, d_off,
                               d_local, d_nloc, use_pair, mem.table, mem.node_slot, mem.node_next,
                               mem.bucket_head, mem.bucket_count, mem.result);
    CUDA_CHECK(cudaGetLastError());
    int cost = -1;
    CUDA_CHECK(cudaMemcpy(&cost, mem.result, sizeof(int), cudaMemcpyDeviceToHost));
    fail_search(cost, "part 2");

    cudaFree(d_dist);
    cudaFree(d_pair);
    cudaFree(d_off);
    cudaFree(d_local);
    cudaFree(d_nloc);
    cudaFree(d_start);
    return cost;
}

int main(int argc, char** argv) {
    int devices = 0;
    cudaError_t derr = cudaGetDeviceCount(&devices);
    if (derr != cudaSuccess || devices <= 0) {
        std::fprintf(stderr, "No CUDA device available");
        if (derr != cudaSuccess) std::fprintf(stderr, ": %s", cudaGetErrorString(derr));
        std::fprintf(stderr, "\n");
        return 1;
    }
    CUDA_CHECK(cudaSetDevice(0));

    std::string path = (argc >= 2) ? argv[1] : "";
    auto regions = parse_regions(read_all(path));
    if (regions.empty()) {
        std::fprintf(stderr, "no regions in input\n");
        return 1;
    }

    unsigned long long p1 = 1, p2 = 1;
    for (size_t i = 0; i < regions.size(); ++i) {
        const Region& reg = regions[i];
        unsigned char *d_walk = nullptr, *d_shelter = nullptr;
        CUDA_CHECK(cudaMalloc(&d_walk, reg.cells));
        CUDA_CHECK(cudaMalloc(&d_shelter, reg.cells));
        CUDA_CHECK(cudaMemcpy(d_walk, reg.walk.data(), reg.cells, cudaMemcpyHostToDevice));
        CUDA_CHECK(cudaMemcpy(d_shelter, reg.shelter.data(), reg.cells, cudaMemcpyHostToDevice));

        SearchMem mem;
        mem.alloc(reg.cells);
        long long a = solve_part1(reg, d_walk, d_shelter, mem);
        long long b = solve_part2(reg, d_walk, mem);
        std::printf("Region %zu: part1 %lld  part2 %lld\n", i + 1, a, b);
        p1 *= (unsigned long long)a;
        p2 *= (unsigned long long)b;
        mem.release();
        cudaFree(d_walk);
        cudaFree(d_shelter);
    }
    std::printf("Part 1: %llu\n", p1);
    std::printf("Part 2: %llu\n", p2);
    return 0;
}
