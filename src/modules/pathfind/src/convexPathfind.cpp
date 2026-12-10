#include "navigation/convexPathfind.hpp"

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <queue>
#include <vector>

namespace planner {
namespace {

// Closest distance between two segments; t/u locate it on each segment.
struct SegPair {
        double d;
        double t;
        double u;
};

SegPair segment_segment(Vec a0, Vec a1, Vec b0, Vec b1) {
    const Vec da = a1 - a0;
    const Vec db = b1 - b0;
    const double den = da.cross(db);
    if (std::abs(den) > 1e-12) {
        const double t = (b0 - a0).cross(db) / den;
        const double u = (b0 - a0).cross(da) / den;
        if (t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0) return {0.0, t, u};
    }
    SegPair best{kInf, 0.0, 0.0};
    auto consider = [&](Vec p, Vec s0, Vec s1, bool first) {
        const Vec sd = s1 - s0;
        const double dd = sd.dot(sd);
        const double k = dd < kEps ? 0.0 : std::clamp((p - s0).dot(sd) / dd, 0.0, 1.0);
        const double d = dist(p, s0 + sd * k);
        if (d < best.d) best = {d, first ? k : 0.0, first ? 0.0 : k};
    };
    consider(a0, b0, b1, true);
    consider(a1, b0, b1, true);
    consider(b0, a0, a1, false);
    consider(b1, a0, a1, false);
    return best;
}

inline bool aabb_overlap(Vec a, Vec b, const Polygon& poly) {
    return !(std::max(a.x, b.x) < poly.min_corner.x ||
             std::min(a.x, b.x) > poly.max_corner.x ||
             std::max(a.y, b.y) < poly.min_corner.y ||
             std::min(a.y, b.y) > poly.max_corner.y);
}

bool segment_blocked(Vec a, Vec b, const std::array<Polygon, kMaxShapes>& shapes, int count) {
    for (int i = 0; i < count; ++i) {
        if (!aabb_overlap(a, b, shapes[i])) continue;
        if (segment_enters_polygon(a, b, shapes[i])) return true;
    }
    return false;
}

bool inside_any_strict(Vec p, const std::array<Polygon, kMaxShapes>& shapes, int count) {
    for (int i = 0; i < count; ++i) {
        if (point_in_polygon(p, shapes[i], -1e-6)) return true;
    }
    return false;
}

// Smallest angle between two directions, in degrees.
double angle_between(double a, double b) {
    double d = std::fabs(b - a);
    while (d > M_PI) d = std::fabs(d - 2.0 * M_PI);
    return d * 180.0 / M_PI;
}

double distance_to_set(Vec p, const std::array<Polygon, kMaxShapes>& shapes, int count) {
    double best = kInf;
    for (int i = 0; i < count; ++i)
        best = std::min(best, distance_to_polygon(p, shapes[i]));
    return best;
}

struct NodeBuffer {
        std::array<Vec, kMaxNodes> pts{};
        int n = 0;

        bool add(Vec p) {
            if (n >= kMaxNodes) return false;
            for (int i = 0; i < n; ++i) {
                if (dist(pts[i], p) < 1e-6) return false;
            }
            pts[n++] = p;
            return true;
        }
};

// Routing nodes on the union boundary: visible vertices, edge crossings and
// closest-approach points (the last bound narrow passages).
void collect_union_nodes(const std::array<Polygon, kMaxShapes>& shapes, int count,
                         NodeBuffer& out) {
    for (int s = 0; s < count; ++s) {
        for (int v = 0; v < shapes[s].n; ++v) {
            const Vec p = shapes[s].pts[v];
            bool buried = false;
            for (int o = 0; o < count && !buried; ++o) {
                if (o != s && point_in_polygon(p, shapes[o], -1e-7)) buried = true;
            }
            if (!buried) out.add(p);
        }
    }

    for (int i = 0; i < count; ++i) {
        for (int j = i + 1; j < count; ++j) {
            const Polygon& A = shapes[i];
            const Polygon& B = shapes[j];

            for (int e = 0; e < A.n; ++e) {
                for (int f = 0; f < B.n; ++f) {
                    const SegPair sp = segment_segment(A.pts[e], A.pts[(e + 1) % A.n],
                                                       B.pts[f], B.pts[(f + 1) % B.n]);
                    if (sp.d > 1e-9) continue;
                    const Vec p = A.pts[e] + (A.pts[(e + 1) % A.n] - A.pts[e]) * sp.t;
                    bool buried = false;
                    for (int o = 0; o < count && !buried; ++o) {
                        if (point_in_polygon(p, shapes[o], -1e-7)) buried = true;
                    }
                    if (!buried) out.add(p);
                }
            }

            if (sat_gap(A, B) <= 1e-6) continue;
            double best_d = kInf;
            Vec best_p{}, best_q{};
            for (int e = 0; e < A.n; ++e) {
                for (int f = 0; f < B.n; ++f) {
                    const SegPair sp = segment_segment(A.pts[e], A.pts[(e + 1) % A.n],
                                                       B.pts[f], B.pts[(f + 1) % B.n]);
                    if (sp.d < best_d - 1e-9) {
                        best_d = sp.d;
                        best_p = A.pts[e] + (A.pts[(e + 1) % A.n] - A.pts[e]) * sp.t;
                        best_q = B.pts[f] + (B.pts[(f + 1) % B.n] - B.pts[f]) * sp.u;
                    }
                }
            }
            if (best_d <= 1e-6 || best_d == kInf) continue;
            for (Vec p : {best_p, best_q}) {
                bool buried = false;
                for (int o = 0; o < count && !buried; ++o) {
                    if (point_in_polygon(p, shapes[o], -1e-6)) buried = true;
                }
                if (!buried) out.add(p);
            }
        }
    }
}

// Drop waypoints whose removal leaves a clear straight segment.
void simplify(NodeBuffer& path, const std::array<Polygon, kMaxShapes>& shapes, int count,
              NodeBuffer& out) {
    if (path.n <= 2) {
        out = path;
        return;
    }
    out.add(path.pts[0]);
    int i = 0;
    while (i < path.n - 1) {
        int j = path.n - 1;
        while (j > i + 1 && segment_blocked(path.pts[i], path.pts[j], shapes, count))
            --j;
        out.add(path.pts[j]);
        i = j;
    }
}

// Min-heap entry shared by both searches. Ties break on node index so the
// expansion order is deterministic.
struct HeapItem {
        double f;
        int node;
};
struct HeapCompare {
        bool operator()(const HeapItem& a, const HeapItem& b) const {
            return a.f != b.f ? a.f > b.f : a.node > b.node;
        }
};
using NodeHeap = std::priority_queue<HeapItem, std::vector<HeapItem>, HeapCompare>;

// Routing nodes plus a once-per-pair visibility cache. A pair is tested at most
// once: an already-seen pair answers false, so the search never re-admits an
// edge it has already looked at.
struct NodeGraph {
        NodeBuffer nodes;
        const std::array<Polygon, kMaxShapes>* shapes = nullptr;
        int shape_count = 0;
        std::vector<uint64_t> tested = std::vector<uint64_t>(
            (size_t(kMaxNodes) * kMaxNodes + 63) / 64, 0);
        std::vector<uint64_t> clear_pair = std::vector<uint64_t>(
            (size_t(kMaxNodes) * kMaxNodes + 63) / 64, 0);

        int size() const { return nodes.n; }

        int index_of(Vec p) const {
            for (int i = 0; i < nodes.n; ++i)
                if (dist(nodes.pts[i], p) < 1e-6) return i;
            return -1;
        }

        // Memoised visibility: the search reaches the same pair from several
        // states (it enters a node from different predecessors), so the answer has
        // to be cached, not just "already tested, assume no".
        bool visible(int a, int b) {
            if (a > b) std::swap(a, b);
            const size_t k = size_t(a) * kMaxNodes + b;
            const uint64_t bit = uint64_t(1) << (k & 63);
            if ((tested[k >> 6] >> (k & 63)) & 1u)
                return ((clear_pair[k >> 6] >> (k & 63)) & 1u) != 0;
            tested[k >> 6] |= bit;
            const bool ok = !segment_blocked(nodes.pts[a], nodes.pts[b], *shapes, shape_count);
            if (ok) clear_pair[k >> 6] |= bit;
            return ok;
        }
};

// Fills graph.nodes with the endpoints plus every routing vertex of the
// configuration space that is not buried inside an obstacle. Endpoints are
// re-added last so they are always present, even when one sits on a boundary.
void build_nodes(NodeGraph& graph, const Vec* endpoints, int endpoint_count) {
    NodeBuffer candidates;
    for (int i = 0; i < endpoint_count; ++i) candidates.add(endpoints[i]);
    collect_union_nodes(*graph.shapes, graph.shape_count, candidates);
    for (int i = 0; i < candidates.n; ++i)
        if (!inside_any_strict(candidates.pts[i], *graph.shapes, graph.shape_count))
            graph.nodes.add(candidates.pts[i]);
    for (int i = 0; i < endpoint_count; ++i) graph.nodes.add(endpoints[i]);
}

// Cost of a finished path: its length plus the turns between consecutive
// segments, priced at kTurnCostMmPerDeg. Measured on the simplified path, so it
// reflects what the robot will actually drive, not the search graph.
double path_cost(const NodeBuffer& path) {
    double cost = 0.0;
    for (int i = 1; i < path.n; ++i) {
        cost += dist(path.pts[i - 1], path.pts[i]);
        if (i >= 2) {
            const double a = std::atan2(path.pts[i - 1].y - path.pts[i - 2].y,
                                        path.pts[i - 1].x - path.pts[i - 2].x);
            const double b =
                std::atan2(path.pts[i].y - path.pts[i - 1].y, path.pts[i].x - path.pts[i - 1].x);
            cost += kTurnCostMmPerDeg * angle_between(a, b);
        }
    }
    return cost;
}

} // namespace

int build_config_shapes(const PlanInput& input, std::array<Polygon, kMaxShapes>& out) {
    int n = 0;

    // Border walls are inflated like any other obstacle.
    if (input.use_border) {
        Polygon walls[4];
        border_walls(input.table_half_x, input.table_half_y, walls);
        for (const Polygon& w : walls) {
            if (n >= kMaxShapes) break;
            Polygon c = config_obstacle(w, input.robot);
            if (input.margin > 0.0) c = grow_polygon(c, input.margin);
            out[n++] = c;
        }
    }

    for (int i = 0; i < input.obstacle_count && n < kMaxShapes; ++i) {
        const ObstacleInput& ob = input.obstacles[i];
        // The stone being taken is allowed to be approached to contact, so its
        // configuration obstacle is built from the tight robot shape.
        const bool contact = (i == input.contact_obstacle && input.robot_contact.n > 0);
        const Polygon& shape = contact ? input.robot_contact : input.robot;
        Polygon c = ob.kind == ObstacleKind::Circle ? config_circle(ob.center, ob.radius, shape)
                                                    : config_obstacle(ob.poly, shape);
        if (input.margin > 0.0) c = grow_polygon(c, input.margin);
        out[n++] = c;
    }
    return n;
}

// A point inside a configuration obstacle cannot start a path, since every
// segment leaving it reads as blocked. Walk it out along the nearest edge
// normal that leads somewhere free and drivable; the boundary itself is still
// "inside", so the walk steps past it. Corner zones sit flush with the table,
// so their outward normal leads off the field: try every edge.
Vec escape_from_obstacles(Vec p, const std::array<Polygon, kMaxShapes>& shapes, int shape_count,
                          const PlanInput& input) {
    if (distance_to_set(p, shapes, shape_count) > 1e-6) return p;

    constexpr double kEscapeStep = 1.0; // mm
    constexpr int kEscapeTries = 256;

    Vec best = p;
    double best_d = kInf;
    for (int s = 0; s < shape_count; ++s) {
        for (int i = 0; i < shapes[s].n; ++i) {
            const Vec a = shapes[s].pts[i];
            const Vec b = shapes[s].pts[(i + 1) % shapes[s].n];
            const Vec ab = b - a;
            const double den = ab.dot(ab);
            const double t = den < 1e-9 ? 0.0 : std::clamp((p - a).dot(ab) / den, 0.0, 1.0);
            const Vec q = a + ab * t;
            const double d = dist(p, q);
            if (d >= best_d) continue;

            const Vec n = shapes[s].normals[i];
            Vec out = q;
            bool escaped = false;
            for (int k = 0; k < kEscapeTries; ++k) {
                out = out + n * kEscapeStep;
                if (distance_to_set(out, shapes, shape_count) > 1e-6) {
                    escaped = true;
                    break;
                }
            }
            if (!escaped) continue;
            const bool off_table = input.use_border && (std::fabs(out.x) > input.table_half_x ||
                                                        std::fabs(out.y) > input.table_half_y);
            if (off_table) continue;
            if (d < best_d) {
                best_d = d;
                best = out;
            }
        }
    }
    return best;
}

PlanOutput plan_path(const PlanInput& input) {
    PlanOutput result;

    std::array<Polygon, kMaxShapes> shapes{};
    const int shape_count = build_config_shapes(input, shapes);

    // Only the start is escaped. Moving the goal would let the search succeed
    // elsewhere and report Done at the wrong place; a blocked goal is simply
    // unreachable, which the search below reports as no path.
    const Vec start = escape_from_obstacles(input.start, shapes, shape_count, input);
    const Vec goal = input.goal;
    result.goal_blocked = distance_to_set(goal, shapes, shape_count) <= 1e-6;

    // Routing nodes: the start, the goal, and the configuration-space vertices.
    NodeGraph graph;
    graph.shapes = &shapes;
    graph.shape_count = shape_count;
    const Vec endpoints[2] = {start, goal};
    build_nodes(graph, endpoints, 2);
    const NodeBuffer& nodes = graph.nodes;
    const int n = graph.size();

    const int si = graph.index_of(start);
    const int gi = graph.index_of(goal);
    if (si < 0 || gi < 0) return result;

    // Turning is not free, so the search state is (came from, at) and not a single
    // node: the cost of entering a node depends on the direction it is entered
    // from. Row `n` is the robot's current pose, i.e. no incoming edge. Costs are
    // float (mm, sub-micron precision), the parent is another state so 32 bits.
    const int startRow = n;
    const size_t stride = size_t(n);
    std::vector<float> g(size_t(startRow + 1) * stride, float(kInf));
    std::vector<uint32_t> parent(size_t(startRow + 1) * stride, uint32_t(0xFFFFFFFF));
    auto state = [stride](int from, int at) { return size_t(from) * stride + size_t(at); };
    auto heading_of = [&nodes](int a, int b) {
        const Vec d = nodes.pts[b] - nodes.pts[a];
        return std::atan2(d.y, d.x);
    };

    // Lazy A*: a pair is segment-tested once, its answer memoised (graph.visible).
    // Each expansion scans the still-open nodes; the prune skips pairs that cannot
    // beat the incumbent.
    NodeHeap heap;
    double best_complete = kInf;
    int goal_state = -1;
    g[state(startRow, si)] = 0.0f;
    heap.push({dist(nodes.pts[si], nodes.pts[gi]), int(state(startRow, si))});
    while (!heap.empty()) {
        const HeapItem top = heap.top();
        heap.pop();
        const int st = top.node;
        const int u = st % n;
        const int from = st / n;
        const double g_u = g[size_t(st)];
        if (u == gi) {
            best_complete = g_u;
            goal_state = st;
            break;
        }
        const double h_u = dist(nodes.pts[u], nodes.pts[gi]);
        const bool has_in = (from != startRow);
        const double head_in = has_in ? heading_of(from, u) : 0.0;
        for (int v = 0; v < n; ++v) {
            if (v == u) continue;
            const size_t sv = state(u, v);
            const double d_uv = dist(nodes.pts[u], nodes.pts[v]);
            const double turn =
                has_in ? kTurnCostMmPerDeg * angle_between(head_in, heading_of(u, v)) : 0.0;
            if (g_u + d_uv + turn + std::abs(dist(nodes.pts[v], nodes.pts[gi]) - h_u) >=
                best_complete) {
                continue;
            }
            if (!graph.visible(u, v)) continue;
            const double ng = g_u + d_uv + turn;
            if (ng < double(g[sv]) - 1e-3) {
                g[sv] = float(ng);
                parent[sv] = uint32_t(st);
                heap.push({ng + dist(nodes.pts[v], nodes.pts[gi]), int(sv)});
            }
        }
    }

    // Unreachable: the walk below would otherwise return a single point.
    if (goal_state < 0) return result;

    NodeBuffer raw;
    for (int st = goal_state; st >= 0;) {
        if (raw.n < kMaxNodes) raw.pts[raw.n++] = nodes.pts[st % n];
        const uint32_t pst = parent[size_t(st)];
        st = pst == uint32_t(0xFFFFFFFF) ? -1 : int(pst);
    }
    std::reverse(raw.pts.begin(), raw.pts.begin() + raw.n);

    NodeBuffer simplified;
    simplify(raw, shapes, shape_count, simplified);

    // The path must end on the requested goal, never short of it.
    if (simplified.n == 0 || dist(simplified.pts[simplified.n - 1], goal) > 1e-6) {
        if (simplified.n < kMaxPathPoints) simplified.add(goal);
    }

    result.found = true;
    result.length = 0.0;
    for (int i = 0; i < simplified.n && i < kMaxPathPoints; ++i) {
        result.points[i] = simplified.pts[i];
        ++result.point_count;
        if (i > 0) result.length += dist(simplified.pts[i - 1], simplified.pts[i]);
    }
    result.cost = path_cost(simplified);
    return result;
}

MultiPlanOutput plan_path_best(const PlanInput& input, const Vec* goals, int goal_count) {
    MultiPlanOutput out{};
    for (double& c : out.goal_cost) c = kInf;
    if (goals == nullptr || goal_count <= 0) return out;
    goal_count = std::min(goal_count, kMaxGoals);

    std::array<Polygon, kMaxShapes> shapes{};
    const int shape_count = build_config_shapes(input, shapes);

    const Vec start = escape_from_obstacles(input.start, shapes, shape_count, input);

    // One node set for the whole search: start, every goal, and the routing
    // vertices of the configuration space.
    NodeGraph graph;
    graph.shapes = &shapes;
    graph.shape_count = shape_count;
    Vec endpoints[kMaxGoals + 1];
    endpoints[0] = start;
    for (int i = 0; i < goal_count; ++i) endpoints[i + 1] = goals[i];
    build_nodes(graph, endpoints, goal_count + 1);
    const NodeBuffer& nodes = graph.nodes;
    const int n = graph.size();

    // A goal node's index -> user goal index (or -1 for routing nodes).
    std::array<int, kMaxNodes> goal_of{};
    for (int i = 0; i < n; ++i) goal_of[i] = -1;
    const int si = graph.index_of(start);
    if (si < 0) return out;
    for (int i = 0; i < goal_count; ++i) {
        const int gi = graph.index_of(goals[i]);
        if (gi >= 0 && goal_of[gi] < 0) goal_of[gi] = i;
    }

    // Dijkstra from the start (no heuristic: one search serves every goal) over
    // the same (came from, at) states as plan_path, so the ranking charges for
    // turning exactly like the real plan does.
    const int startRow = n;
    const size_t stride = size_t(n);
    std::vector<float> g(size_t(startRow + 1) * stride, float(kInf));
    std::vector<uint32_t> parent(size_t(startRow + 1) * stride, uint32_t(0xFFFFFFFF));
    auto state = [stride](int from, int at) { return size_t(from) * stride + size_t(at); };
    auto heading_of = [&nodes](int a, int b) {
        const Vec d = nodes.pts[b] - nodes.pts[a];
        return std::atan2(d.y, d.x);
    };

    NodeHeap heap;

    int remaining_goals = 0;
    for (int i = 0; i < goal_count; ++i)
        if (graph.index_of(goals[i]) >= 0) ++remaining_goals;

    std::array<int, kMaxGoals> goal_state{};
    for (int& st : goal_state) st = -1;

    g[state(startRow, si)] = 0.0f;
    heap.push({0.0, int(state(startRow, si))});
    int best_goal_node = -1;
    while (!heap.empty()) {
        const HeapItem top = heap.top();
        heap.pop();
        const int st = top.node;
        const int u = st % n;
        const int from = st / n;
        const double cost = double(g[size_t(st)]);
        // Dijkstra pops states in increasing cost, so the first goal node popped is
        // the cheapest reachable goal. Settle the rest only to fill goal_cost for
        // ranking, which the caller may use to try others.
        if (goal_of[u] >= 0 && goal_state[goal_of[u]] < 0) {
            goal_state[goal_of[u]] = st;
            out.goal_cost[goal_of[u]] = cost;
            if (best_goal_node < 0) best_goal_node = u;
            if (--remaining_goals == 0) break;
        }
        const bool has_in = (from != startRow);
        const double head_in = has_in ? heading_of(from, u) : 0.0;
        for (int v = 0; v < n; ++v) {
            if (v == u) continue;
            const size_t sv = state(u, v);
            const double d_uv = dist(nodes.pts[u], nodes.pts[v]);
            // The turn only adds to the cost, so this prune stays valid.
            if (cost + d_uv >= double(g[sv])) continue;
            if (!graph.visible(u, v)) continue;
            const double turn =
                has_in ? kTurnCostMmPerDeg * angle_between(head_in, heading_of(u, v)) : 0.0;
            const double ng = cost + d_uv + turn;
            if (ng < double(g[sv]) - 1e-3) {
                g[sv] = float(ng);
                parent[sv] = uint32_t(st);
                heap.push({ng, int(sv)});
            }
        }
    }

    if (best_goal_node < 0) return out;

    NodeBuffer raw;
    for (int st = goal_state[goal_of[best_goal_node]]; st >= 0;) {
        if (raw.n < kMaxNodes) raw.pts[raw.n++] = nodes.pts[st % n];
        const uint32_t pst = parent[size_t(st)];
        st = pst == uint32_t(0xFFFFFFFF) ? -1 : int(pst);
    }
    std::reverse(raw.pts.begin(), raw.pts.begin() + raw.n);

    NodeBuffer simplified;
    simplify(raw, shapes, shape_count, simplified);

    const Vec goal = goals[goal_of[best_goal_node]];
    if (simplified.n == 0 || dist(simplified.pts[simplified.n - 1], goal) > 1e-6) {
        if (simplified.n < kMaxPathPoints) simplified.add(goal);
    }

    out.found = true;
    out.goal_index = goal_of[best_goal_node];
    out.plan.found = true;
    out.plan.length = 0.0;
    for (int i = 0; i < simplified.n && i < kMaxPathPoints; ++i) {
        out.plan.points[i] = simplified.pts[i];
        ++out.plan.point_count;
        if (i > 0) out.plan.length += dist(simplified.pts[i - 1], simplified.pts[i]);
    }
    out.plan.cost = path_cost(simplified);
    return out;
}

} // namespace planner
