#pragma once
#include "Instance.h"
#include "CapacityConstraintTable.h"
#include "RegionLoadTable.h"

struct CoarseLLNode
{
    int region = -1;
    int g_val = 0;
    int h_val = 0;
    int timestep = 0;
    int balance_cost = 0;
    CoarseLLNode* parent = nullptr;
    bool in_openlist = false;

    CoarseLLNode() {}
    CoarseLLNode(int region, int g_val, int h_val, CoarseLLNode* parent, int timestep, int balance_cost = 0)
        : region(region), g_val(g_val), h_val(h_val), parent(parent),
          timestep(timestep), balance_cost(balance_cost) {}

    inline int getFVal() const { return g_val + h_val; }

    // OPEN comparator: f_val first, then balance_cost, then h_val
    struct compare_open
    {
        bool operator()(const CoarseLLNode* n1, const CoarseLLNode* n2) const
        {
            int f1 = n1->g_val + n1->h_val;
            int f2 = n2->g_val + n2->h_val;
            if (f1 != f2) return f1 > f2;
            if (n1->balance_cost != n2->balance_cost)
                return n1->balance_cost > n2->balance_cost;
            return n1->h_val > n2->h_val;
        }
    };

    // FOCAL comparator: balance_cost first, then h_val, then f_val
    struct compare_focal
    {
        bool operator()(const CoarseLLNode* n1, const CoarseLLNode* n2) const
        {
            if (n1->balance_cost != n2->balance_cost)
                return n1->balance_cost > n2->balance_cost;
            if (n1->h_val != n2->h_val)
                return n1->h_val > n2->h_val;
            return (n1->g_val + n1->h_val) > (n2->g_val + n2->h_val);
        }
    };

    typedef pairing_heap< CoarseLLNode*, compare<compare_open> >::handle_type open_handle_t;
    typedef pairing_heap< CoarseLLNode*, compare<compare_focal> >::handle_type focal_handle_t;
    open_handle_t open_handle;
    focal_handle_t focal_handle;

    struct NodeHasher
    {
        size_t operator()(const CoarseLLNode* n) const
        {
            size_t region_hash = std::hash<int>()(n->region);
            size_t timestep_hash = std::hash<int>()(n->timestep);
            return (region_hash ^ (timestep_hash << 1));
        }
    };

    struct eqnode
    {
        bool operator()(const CoarseLLNode* s1, const CoarseLLNode* s2) const
        {
            return (s1 == s2) || (s1 && s2 &&
                    s1->region == s2->region &&
                    s1->timestep == s2->timestep);
        }
    };
};

class CoarseAStar
{
public:
    uint64_t num_expanded = 0;
    uint64_t num_generated = 0;
    double w = 1.2;  // suboptimality bound for FOCAL

    CoarseAStar(const Instance& instance, int agent,
                AblationVariant variant = AblationVariant::Full)
        : instance(instance), agent(agent), variant(variant) {}

    CoarsePath findCoarsePath(
        int start_region,
        int goal_region,
        const CapacityConstraintTable& constraint_table,
        const RegionLoadTable& load_table,
        int planning_horizon);

    string getName() const { return "CoarseAStar"; }

private:
    const Instance& instance;
    int agent;
    AblationVariant variant;

    typedef pairing_heap< CoarseLLNode*, compare<CoarseLLNode::compare_open> > heap_open_t;
    typedef pairing_heap< CoarseLLNode*, compare<CoarseLLNode::compare_focal> > heap_focal_t;
    heap_open_t open_list;
    heap_focal_t focal_list;

    typedef std::unordered_set<CoarseLLNode*, CoarseLLNode::NodeHasher, CoarseLLNode::eqnode> hashtable_t;
    hashtable_t allNodes_table;

    std::unordered_map<long long, std::pair<int, int>> best_seen;
    int min_f_val = 0;

    long long encodeState(int region, int timestep) const
    {
        return static_cast<long long>(timestep) * instance.coarse_map_size + region;
    }

    void updateFocalList();
    CoarseLLNode* popNode();
    void pushNode(CoarseLLNode* node);
    CoarsePath reconstructPath(CoarseLLNode* goal) const;
    void releaseNodes();
};
