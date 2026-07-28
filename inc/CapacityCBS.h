#pragma once
#include "Instance.h"
#include "CapacityConstraintTable.h"
#include "RegionLoadTable.h"
#include "CoarseAStar.h"

struct CapacityConflict
{
    int region = -1;
    int timestep = -1;
    std::vector<int> agents;
};

struct CapacityCBSNode
{
    CapacityCBSNode* parent = nullptr;

    std::vector<CoarsePath> paths;
    std::vector<CapacityConstraint> constraints;

    int sum_of_costs = 0;
    int balance_cost = 0;
    int num_capacity_conflicts = 0;
    long long high_level_score = 0;

    size_t depth = 0;
    std::vector<CapacityConflict> conflicts;

    struct compare_node
    {
        bool operator()(const CapacityCBSNode* n1, const CapacityCBSNode* n2) const
        {
            if (n1->high_level_score != n2->high_level_score)
                return n1->high_level_score > n2->high_level_score;
            if (n1->num_capacity_conflicts != n2->num_capacity_conflicts)
                return n1->num_capacity_conflicts > n2->num_capacity_conflicts;
            if (n1->sum_of_costs != n2->sum_of_costs)
                return n1->sum_of_costs > n2->sum_of_costs;
            return n1->balance_cost > n2->balance_cost;
        }
    };

    // FOCAL comparator: prefer fewer conflicts, then lower soc, then lower balance
    struct compare_focal
    {
        bool operator()(const CapacityCBSNode* n1, const CapacityCBSNode* n2) const
        {
            if (n1->num_capacity_conflicts != n2->num_capacity_conflicts)
                return n1->num_capacity_conflicts > n2->num_capacity_conflicts;
            if (n1->sum_of_costs != n2->sum_of_costs)
                return n1->sum_of_costs > n2->sum_of_costs;
            return n1->balance_cost > n2->balance_cost;
        }
    };

    typedef pairing_heap< CapacityCBSNode*, compare<compare_node> >::handle_type open_handle_t;
    typedef pairing_heap< CapacityCBSNode*, compare<compare_focal> >::handle_type focal_handle_t;
    open_handle_t open_handle;
    focal_handle_t focal_handle;

    ~CapacityCBSNode() {}
};

class CapacityCBS
{
public:
    CapacityCBS(const Instance& instance, int screen = 0,
                AblationVariant variant = AblationVariant::Full,
                const string& variant_name = "Full");
    ~CapacityCBS();

    bool solve(double time_limit);

    // Results
    int solution_cost = -2;
    double runtime = 0;
    int num_HL_expanded = 0;
    int num_HL_generated = 0;
    int num_LL_expanded = 0;
    int num_LL_generated = 0;
    const std::vector<CoarsePath>& getSolutionPaths() const { return solution_paths; }

    void printCoarsePaths() const;
    void printFinePaths() const;
    void savePaths(const string& fileName) const;
    void saveCoarsePaths(const string& fileName) const;
    void saveResults(const string& fileName, const string& instanceName) const;

    bool solution_found = false;
    double suboptimality = 1.2;
    int num_restarts = 3;

private:
    const Instance& instance;
    int screen;
    int num_of_agents;
    AblationVariant variant;
    string variant_name;  // for CSV output

    std::vector<CoarseAStar*> search_engines;

    typedef pairing_heap< CapacityCBSNode*, compare<CapacityCBSNode::compare_node> > heap_open_t;
    typedef pairing_heap< CapacityCBSNode*, compare<CapacityCBSNode::compare_focal> > heap_focal_t;
    heap_open_t open_list;
    heap_focal_t focal_list;

    long long best_open_score = 0;

    std::vector<CapacityCBSNode*> allNodes_table;

    std::vector<CoarsePath> solution_paths;
    CapacityCBSNode* goal_node = nullptr;

    clock_t start_time;
    double time_limit;

    // ---- Conflict detection ----
    int getPathRegionAtTime(const CoarsePath& path, int timestep) const;
    std::vector<CapacityConflict> findCapacityConflicts(const std::vector<CoarsePath>& paths) const;
    CapacityConflict selectCapacityConflict(const std::vector<CapacityConflict>& conflicts) const;
    std::vector<int> getMostConflictedAgents(const std::vector<CapacityConflict>& conflicts, int top_n) const;

    // ---- Constraint table ----
    CapacityConstraintTable buildCapacityConstraintTable(const CapacityCBSNode* node, int agent) const;

    // ---- Cost computation ----
    int computePlanningHorizon(const std::vector<CoarsePath>& paths) const;
    int computeSumOfCosts(const std::vector<CoarsePath>& paths) const;
    int computeBalanceCost(const std::vector<CoarsePath>& paths) const;
    long long computeHighLevelScore(const CapacityCBSNode* node) const;
    void updateHighLevelNodeMetrics(CapacityCBSNode* node);

    // ---- High-level search ----
    bool generateRoot(const std::vector<int>& agent_order);
    bool generateRootBestOfRestarts();
    void generateCapacityChildren(CapacityCBSNode* curr);
    bool tryBypass(CapacityCBSNode* curr, int agent, int conflict_region, int conflict_timestep);
    bool findCoarsePathForSingleAgent(CapacityCBSNode* node, int agent);
    void pushNode(CapacityCBSNode* node);
    CapacityCBSNode* selectNode();
    void updateFocalList();
    void releaseNodes();
    bool validateSolution() const;

    // Shuffle helper
    std::vector<int> shuffleAgents() const;
};
