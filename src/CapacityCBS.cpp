#include "CapacityCBS.h"
#include <algorithm>
#include <climits>
#include <random>
#include <chrono>

CapacityCBS::CapacityCBS(const Instance& instance, int screen,
                         AblationVariant variant, const string& variant_name)
    : instance(instance), screen(screen), num_of_agents(instance.num_of_agents),
      variant(variant), variant_name(variant_name)
{
    search_engines.resize(num_of_agents);
    for (int i = 0; i < num_of_agents; i++)
        search_engines[i] = new CoarseAStar(instance, i, variant);
}

CapacityCBS::~CapacityCBS()
{
    releaseNodes();
    for (auto s : search_engines) delete s;
    search_engines.clear();
}

// ====================== Conflict Detection ======================

int CapacityCBS::getPathRegionAtTime(const CoarsePath& path, int timestep) const
{
    if (path.empty()) return -1;
    if (timestep < static_cast<int>(path.size())) return path[timestep];
    return -1;  // agent has reached goal
}

std::vector<CapacityConflict> CapacityCBS::findCapacityConflicts(
    const std::vector<CoarsePath>& paths) const
{
    std::vector<CapacityConflict> conflicts;
    int max_len = 0;
    for (const auto& path : paths)
        if (!path.empty()) max_len = std::max(max_len, static_cast<int>(path.size()));

    for (int t = 0; t < max_len; t++)
    {
        std::vector<std::vector<int>> region_agents(instance.coarse_map_size);
        for (int a = 0; a < num_of_agents; a++)
        {
            int region = getPathRegionAtTime(paths[a], t);
            if (region >= 0 && region < instance.coarse_map_size)
                region_agents[region].push_back(a);
        }
        for (int r = 0; r < instance.coarse_map_size; r++)
        {
            if (static_cast<int>(region_agents[r].size()) > REGION_CAPACITY)
                conflicts.push_back({r, t, region_agents[r]});
        }
    }
    return conflicts;
}

CapacityConflict CapacityCBS::selectCapacityConflict(
    const std::vector<CapacityConflict>& conflicts) const
{
    assert(!conflicts.empty());
    CapacityConflict best = conflicts.front();
    for (const auto& c : conflicts)
    {
        int c_over = static_cast<int>(c.agents.size()) - REGION_CAPACITY;
        int b_over = static_cast<int>(best.agents.size()) - REGION_CAPACITY;
        if (c.timestep < best.timestep) best = c;
        else if (c.timestep == best.timestep && c_over > b_over) best = c;
        else if (c.timestep == best.timestep && c_over == b_over &&
                 c.agents.size() > best.agents.size()) best = c;
        else if (c.timestep == best.timestep && c_over == b_over &&
                 c.agents.size() == best.agents.size() && c.region < best.region) best = c;
    }
    return best;
}

// Return the N agents that appear in the most conflicts (troublemakers)
std::vector<int> CapacityCBS::getMostConflictedAgents(
    const std::vector<CapacityConflict>& conflicts, int top_n) const
{
    std::vector<int> conflict_count(num_of_agents, 0);
    for (const auto& c : conflicts)
        for (int a : c.agents)
            conflict_count[a]++;

    std::vector<std::pair<int, int>> ranked; // (count, agent)
    for (int a = 0; a < num_of_agents; a++)
        if (conflict_count[a] > 0)
            ranked.push_back({conflict_count[a], a});

    std::sort(ranked.begin(), ranked.end(), std::greater<std::pair<int, int>>());

    std::vector<int> result;
    for (int i = 0; i < std::min(top_n, static_cast<int>(ranked.size())); i++)
        result.push_back(ranked[i].second);
    return result;
}

// ====================== Constraint Table ======================

CapacityConstraintTable CapacityCBS::buildCapacityConstraintTable(
    const CapacityCBSNode* node, int agent) const
{
    CapacityConstraintTable table(instance.coarse_map_size);
    const CapacityCBSNode* curr = node;
    while (curr != nullptr)
    {
        for (const auto& c : curr->constraints)
            if (c.agent == agent)
                table.insertConstraint(c.region, c.timestep);
        curr = curr->parent;
    }
    return table;
}

// ====================== Cost Computation ======================

int CapacityCBS::computePlanningHorizon(const std::vector<CoarsePath>& paths) const
{
    int max_len = 0;
    for (const auto& p : paths)
        if (!p.empty()) max_len = std::max(max_len, static_cast<int>(p.size()));
    return max_len + instance.coarse_map_size;
}

int CapacityCBS::computeSumOfCosts(const std::vector<CoarsePath>& paths) const
{
    int soc = 0;
    for (const auto& path : paths)
        if (!path.empty()) soc += static_cast<int>(path.size()) - 1;
    return soc;
}

int CapacityCBS::computeBalanceCost(const std::vector<CoarsePath>& paths) const
{
    int max_len = 0;
    for (const auto& path : paths)
        if (!path.empty()) max_len = std::max(max_len, static_cast<int>(path.size()));
    int balance_cost = 0;
    for (int t = 0; t < max_len; t++)
    {
        std::vector<int> region_load(instance.coarse_map_size, 0);
        for (const auto& path : paths)
        {
            int region = getPathRegionAtTime(path, t);
            if (region >= 0 && region < instance.coarse_map_size)
                region_load[region]++;
        }
        for (int r = 0; r < instance.coarse_map_size; r++)
            balance_cost += region_load[r] * region_load[r];
    }
    return balance_cost;
}

long long CapacityCBS::computeHighLevelScore(const CapacityCBSNode* node) const
{
    long long score = 1000000LL * node->num_capacity_conflicts
                    + 1000LL * node->sum_of_costs;
    // Ablation: -BalanceScore removes balance_cost term from high-level score
    if (variant != AblationVariant::NoBalanceScore)
        score += node->balance_cost;
    return score;
}

void CapacityCBS::updateHighLevelNodeMetrics(CapacityCBSNode* node)
{
    node->conflicts = findCapacityConflicts(node->paths);
    node->num_capacity_conflicts = static_cast<int>(node->conflicts.size());
    node->sum_of_costs = computeSumOfCosts(node->paths);
    node->balance_cost = computeBalanceCost(node->paths);
    node->high_level_score = computeHighLevelScore(node);
}

// ====================== Low-Level Path Finding ======================

bool CapacityCBS::findCoarsePathForSingleAgent(CapacityCBSNode* node, int agent)
{
    CapacityConstraintTable constraint_table = buildCapacityConstraintTable(node, agent);
    int planning_horizon = computePlanningHorizon(node->paths);
    RegionLoadTable load_table(instance.coarse_map_size, planning_horizon);
    load_table.rebuildExcluding(node->paths, agent);

    CoarsePath new_path = search_engines[agent]->findCoarsePath(
        instance.coarse_start_locations[agent],
        instance.coarse_goal_locations[agent],
        constraint_table, load_table, planning_horizon);

    num_LL_expanded += search_engines[agent]->num_expanded;
    num_LL_generated += search_engines[agent]->num_generated;

    if (new_path.empty()) return false;
    node->paths[agent] = new_path;
    return true;
}

// ====================== Push / Select Nodes ======================

void CapacityCBS::pushNode(CapacityCBSNode* node)
{
    num_HL_generated++;
    node->open_handle = open_list.push(node);
    allNodes_table.push_back(node);
    // Update FOCAL list
    if (node->high_level_score <= static_cast<long long>(suboptimality * best_open_score))
        node->focal_handle = focal_list.push(node);
}

void CapacityCBS::updateFocalList()
{
    if (open_list.empty()) return;
    long long new_best = open_list.top()->high_level_score;
    if (new_best > best_open_score)
    {
        long long old_threshold = static_cast<long long>(suboptimality * best_open_score);
        best_open_score = new_best;
        long long new_threshold = static_cast<long long>(suboptimality * best_open_score);
        focal_list.clear();
        for (auto n : open_list)
            if (n->high_level_score > old_threshold && n->high_level_score <= new_threshold)
                n->focal_handle = focal_list.push(n);
    }
}

CapacityCBSNode* CapacityCBS::selectNode()
{
    updateFocalList();

    if (!focal_list.empty())
    {
        auto curr = focal_list.top(); focal_list.pop();
        open_list.erase(curr->open_handle);
        return curr;
    }
    else
    {
        auto curr = open_list.top(); open_list.pop();
        return curr;
    }
}

// ====================== Root Generation with Restarts ======================

std::vector<int> CapacityCBS::shuffleAgents() const
{
    std::vector<int> agents(num_of_agents);
    for (int i = 0; i < num_of_agents; i++) agents[i] = i;
    unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();
    std::mt19937 g(seed);
    std::shuffle(agents.begin(), agents.end(), g);
    return agents;
}

bool CapacityCBS::generateRoot(const std::vector<int>& agent_order)
{
    auto root = new CapacityCBSNode();
    root->parent = nullptr;
    root->paths.resize(num_of_agents);
    root->depth = 0;

    // Incremental load table: start empty, add each agent's path after planning
    int planning_horizon = instance.coarse_map_size * 2 + 100; // generous initial estimate
    RegionLoadTable load_table(instance.coarse_map_size, planning_horizon);

    for (int idx = 0; idx < num_of_agents; idx++)
    {
        int agent = agent_order[idx];
        CapacityConstraintTable constraint_table(instance.coarse_map_size);

        // Update planning horizon if needed
        int current_max = 0;
        for (const auto& p : root->paths)
            if (!p.empty()) current_max = std::max(current_max, static_cast<int>(p.size()));
        int needed = current_max + instance.coarse_map_size;
        if (needed > planning_horizon)
        {
            // Rebuild load table with larger horizon
            planning_horizon = needed;
            load_table = RegionLoadTable(instance.coarse_map_size, planning_horizon);
            // Re-add all previously planned paths
            for (int i = 0; i < agent; i++)
                if (!root->paths[i].empty())
                    load_table.addPathLoad(root->paths[i]);
        }

        CoarsePath path = search_engines[agent]->findCoarsePath(
            instance.coarse_start_locations[agent],
            instance.coarse_goal_locations[agent],
            constraint_table, load_table, planning_horizon);

        num_LL_expanded += search_engines[agent]->num_expanded;
        num_LL_generated += search_engines[agent]->num_generated;

        if (path.empty())
        {
            delete root;
            return false;
        }

        root->paths[agent] = path;
        load_table.addPathLoad(path);  // incrementally add to load
    }

    updateHighLevelNodeMetrics(root);
    pushNode(root);
    return true;
}

bool CapacityCBS::generateRootBestOfRestarts()
{
    // First try sequential order
    std::vector<int> sequential(num_of_agents);
    for (int i = 0; i < num_of_agents; i++) sequential[i] = i;

    if (!generateRoot(sequential))
        return false;

    // If root already has few conflicts, skip restarts
    if (allNodes_table[0]->num_capacity_conflicts <= 10)
        return true;

    if (screen >= 1)
        cout << "Root has " << allNodes_table[0]->num_capacity_conflicts
             << " conflicts. Trying " << num_restarts << " random restarts..." << endl;

    CapacityCBSNode* best_root = allNodes_table[0];
    int best_conflicts = best_root->num_capacity_conflicts;

    for (int r = 0; r < num_restarts; r++)
    {
        auto order = shuffleAgents();
        auto root = new CapacityCBSNode();
        root->parent = nullptr;
        root->paths.resize(num_of_agents);
        root->depth = 0;

        int planning_horizon = instance.coarse_map_size * 2 + 100;
        RegionLoadTable load_table(instance.coarse_map_size, planning_horizon);

        bool ok = true;
        for (int idx = 0; idx < num_of_agents; idx++)
        {
            int agent = order[idx];
            CapacityConstraintTable constraint_table(instance.coarse_map_size);

            int current_max = 0;
            for (const auto& p : root->paths)
                if (!p.empty()) current_max = std::max(current_max, static_cast<int>(p.size()));
            int needed = current_max + instance.coarse_map_size;
            if (needed > planning_horizon)
            {
                planning_horizon = needed;
                load_table = RegionLoadTable(instance.coarse_map_size, planning_horizon);
                for (int i = 0; i < num_of_agents; i++)
                    if (!root->paths[i].empty())
                        load_table.addPathLoad(root->paths[i]);
            }

            CoarsePath path = search_engines[agent]->findCoarsePath(
                instance.coarse_start_locations[agent],
                instance.coarse_goal_locations[agent],
                constraint_table, load_table, planning_horizon);

            num_LL_expanded += search_engines[agent]->num_expanded;
            num_LL_generated += search_engines[agent]->num_generated;

            if (path.empty()) { ok = false; break; }
            root->paths[agent] = path;
            load_table.addPathLoad(path);
        }

        if (!ok) { delete root; continue; }

        updateHighLevelNodeMetrics(root);

        if (root->num_capacity_conflicts < best_conflicts)
        {
            best_conflicts = root->num_capacity_conflicts;
            best_root = root;
            if (screen >= 1)
                cout << "  Restart " << r << ": " << root->num_capacity_conflicts
                     << " conflicts (best so far)" << endl;
        }
        else
        {
            delete root;
        }

        if (best_conflicts <= 10) break;
    }

    // Push best root (it's already in the queue from generateRoot, but we haven't pushed the new best yet)
    if (best_root != allNodes_table[0])
    {
        pushNode(best_root);
    }

    if (screen >= 1)
    {
        cout << "Best root: soc=" << best_root->sum_of_costs
             << " balance=" << best_root->balance_cost
             << " conflicts=" << best_root->num_capacity_conflicts
             << " score=" << best_root->high_level_score << endl;
    }

    return true;
}

// ====================== Bypass ======================

bool CapacityCBS::tryBypass(CapacityCBSNode* curr, int agent,
                             int conflict_region, int conflict_timestep)
{
    // Save old path
    CoarsePath old_path = curr->paths[agent];
    int old_soc = curr->sum_of_costs;

    // Replan this agent without adding hard constraints.
    // The A* already uses step_balance=load which naturally avoids congested regions.
    // Build load table including ALL other agents' paths.
    int planning_horizon = computePlanningHorizon(curr->paths);
    CapacityConstraintTable constraint_table = buildCapacityConstraintTable(curr, agent);
    RegionLoadTable load_table(instance.coarse_map_size, planning_horizon);
    load_table.rebuildExcluding(curr->paths, agent);

    // Use a temporary hard constraint to force the agent away from the conflict region
    CapacityConstraintTable temp_table = constraint_table;
    temp_table.insertConstraint(conflict_region, conflict_timestep);

    CoarsePath new_path = search_engines[agent]->findCoarsePath(
        instance.coarse_start_locations[agent],
        instance.coarse_goal_locations[agent],
        temp_table, load_table, planning_horizon);

    num_LL_expanded += search_engines[agent]->num_expanded;
    num_LL_generated += search_engines[agent]->num_generated;

    if (new_path.empty()) return false;

    // Check if the new path is actually different
    if (new_path == old_path) return false;

    // Temporarily update paths and check if total conflicts decreased
    curr->paths[agent] = new_path;
    int new_conflicts = static_cast<int>(findCapacityConflicts(curr->paths).size());

    if (new_conflicts < curr->num_capacity_conflicts)
    {
        // Bypass successful! Update the node metrics.
        updateHighLevelNodeMetrics(curr);

        if (screen >= 2)
            cout << "    Bypass: agent " << agent
                 << " conflicts " << (curr->num_capacity_conflicts + old_path.size() - new_path.size())
                 << " -> " << new_conflicts
                 << " soc " << old_soc << " -> " << curr->sum_of_costs << endl;

        // Reinsert node into queues with updated metrics
        curr->open_handle = open_list.push(curr);
        if (curr->high_level_score <= static_cast<long long>(suboptimality * best_open_score))
            curr->focal_handle = focal_list.push(curr);
        return true;
    }

    // Restore old path
    curr->paths[agent] = old_path;
    return false;
}

// ====================== Child Generation (Binary Branching) ======================

void CapacityCBS::generateCapacityChildren(CapacityCBSNode* curr)
{
    CapacityConflict conflict = selectCapacityConflict(curr->conflicts);

    if (screen >= 2)
    {
        cout << "  Expand depth=" << curr->depth
             << " conflict: region=" << conflict.region
             << " t=" << conflict.timestep
             << " agents=" << conflict.agents.size()
             << " (overload=" << (conflict.agents.size() - REGION_CAPACITY) << ")" << endl;
    }

    // Ablation: -Bypass skips the tryBypass block entirely
    if (variant != AblationVariant::NoBypass)
    {
        // Try bypass on the 2 most-conflicted agents first
        auto top_agents = getMostConflictedAgents(curr->conflicts, 2);
        for (int agent : top_agents)
        {
            if (std::find(conflict.agents.begin(), conflict.agents.end(), agent) == conflict.agents.end())
                continue;
            if (tryBypass(curr, agent, conflict.region, conflict.timestep))
                return;  // Bypass succeeded, node reinserted
        }
    }

    // Binary branching: pick 2 most-impact agents from this conflict
    std::vector<int> branch_agents;

    // Ablation: -BinaryTroublemaker uses sequential first-two from conflict
    if (variant == AblationVariant::NoBinaryTroublemaker)
    {
        for (int i = 0; i < std::min(2, static_cast<int>(conflict.agents.size())); i++)
            branch_agents.push_back(conflict.agents[i]);
    }
    else
    {
        // Full / other variants: cross-reference with globally most-conflicted agents
        auto top_agents = getMostConflictedAgents(curr->conflicts, 2);
        for (int a : top_agents)
            if (std::find(conflict.agents.begin(), conflict.agents.end(), a) != conflict.agents.end())
                branch_agents.push_back(a);

        // If we don't have 2 from top_agents, fill from conflict agents (prefer those with longer paths)
        if (branch_agents.size() < 2)
        {
            std::vector<std::pair<int, int>> by_path_len; // (path_len, agent)
            for (int a : conflict.agents)
            {
                if (std::find(branch_agents.begin(), branch_agents.end(), a) != branch_agents.end())
                    continue;
                by_path_len.push_back({static_cast<int>(curr->paths[a].size()), a});
            }
            std::sort(by_path_len.begin(), by_path_len.end(), std::greater<std::pair<int, int>>());
            for (auto& p : by_path_len)
            {
                branch_agents.push_back(p.second);
                if (branch_agents.size() >= 2) break;
            }
        }
    }

    // Generate up to 2 children
    for (int agent : branch_agents)
    {
        auto child = new CapacityCBSNode();
        child->parent = curr;
        child->paths = curr->paths;
        child->depth = curr->depth + 1;

        CapacityConstraint new_constraint;
        new_constraint.agent = agent;
        new_constraint.region = conflict.region;
        new_constraint.timestep = conflict.timestep;
        child->constraints.push_back(new_constraint);

        if (!findCoarsePathForSingleAgent(child, agent))
        {
            if (screen >= 2)
                cout << "    Child agent=" << agent << " pruned (no path)." << endl;
            delete child;
            continue;
        }

        updateHighLevelNodeMetrics(child);

        if (screen >= 2)
            cout << "    Child agent=" << agent
                 << " conflicts=" << child->num_capacity_conflicts
                 << " soc=" << child->sum_of_costs
                 << " balance=" << child->balance_cost
                 << " score=" << child->high_level_score << endl;

        // If child has 0 conflicts, we can push and it will be found immediately
        pushNode(child);
    }
}

// ====================== Main Solve Loop ======================

bool CapacityCBS::solve(double _time_limit)
{
    this->time_limit = _time_limit;

    if (screen > 0)
    {
        string name = "CapacityCBS";
        name.resize(35, ' ');
        cout << name << ": ";
    }

    start_time = clock();

    // Generate root (with random restarts unless ablated)
    releaseNodes();
    open_list.clear();
    focal_list.clear();
    allNodes_table.clear();

    bool root_ok;
    if (variant == AblationVariant::NoRestart)
    {
        std::vector<int> sequential(num_of_agents);
        for (int i = 0; i < num_of_agents; i++) sequential[i] = i;
        root_ok = generateRoot(sequential);
    }
    else
    {
        root_ok = generateRootBestOfRestarts();
    }

    if (!root_ok)
    {
        solution_cost = -2;
        solution_found = false;
        if (screen > 0) cout << "No solutions (root generation failed)." << endl;
        return false;
    }

    // Initialize best_open_score
    if (!open_list.empty())
        best_open_score = open_list.top()->high_level_score;

    int num_expanded = 0;

    while (!open_list.empty() && !solution_found)
    {
        auto curr = selectNode();
        num_expanded++;

        if (curr->num_capacity_conflicts == 0)
        {
            solution_found = true;
            goal_node = curr;
            solution_cost = curr->sum_of_costs;
            solution_paths = curr->paths;
            runtime = (double)(clock() - start_time) / CLOCKS_PER_SEC;

            if (screen > 0)
                cout << "Succeed," << solution_cost << "," << runtime << ","
                     << num_expanded << "," << num_LL_expanded << ","
                     << curr->sum_of_costs << "," << curr->balance_cost << endl;

            if (!validateSolution()) { cerr << "Solution invalid!!!" << endl; exit(-1); }
            return true;
        }

        runtime = (double)(clock() - start_time) / CLOCKS_PER_SEC;
        if (runtime > time_limit)
        {
            solution_cost = -1;
            solution_found = false;
            if (screen > 0) cout << "Timeout," << runtime << endl;
            return false;
        }

        if (screen >= 2 && num_expanded % 100 == 0)
        {
            cout << "  Expanded " << num_expanded << " nodes, |OPEN|=" << open_list.size()
                 << " |FOCAL|=" << focal_list.size()
                 << " best conflicts=" << curr->num_capacity_conflicts << endl;
        }

        num_HL_expanded = num_expanded;
        generateCapacityChildren(curr);
    }

    runtime = (double)(clock() - start_time) / CLOCKS_PER_SEC;
    if (!solution_found)
    {
        solution_cost = -2;
        if (screen > 0) cout << "No solutions," << runtime << endl;
    }
    return solution_found;
}

// ====================== Validation ======================

bool CapacityCBS::validateSolution() const
{
    auto conflicts = findCapacityConflicts(solution_paths);
    if (!conflicts.empty())
    {
        cerr << "Solution has " << conflicts.size() << " capacity conflicts!" << endl;
        for (const auto& c : conflicts)
            cerr << "  Region " << c.region << " at t=" << c.timestep
                 << " has " << c.agents.size() << " agents" << endl;
        return false;
    }
    for (int a = 0; a < num_of_agents; a++)
    {
        if (solution_paths[a].empty())
        { cerr << "Agent " << a << " has empty path!" << endl; return false; }
        if (solution_paths[a].front() != instance.coarse_start_locations[a])
        { cerr << "Agent " << a << " bad start!" << endl; return false; }
        if (solution_paths[a].back() != instance.coarse_goal_locations[a])
        { cerr << "Agent " << a << " bad goal!" << endl; return false; }
    }
    return true;
}

// ====================== Output ======================

void CapacityCBS::printCoarsePaths() const
{
    for (int i = 0; i < num_of_agents; i++)
    {
        cout << "Agent " << i << " (" << solution_paths[i].size() - 1 << " steps): ";
        for (size_t j = 0; j < solution_paths[i].size(); j++)
        {
            if (j > 0) cout << "->";
            cout << solution_paths[i][j];
        }
        cout << endl;
    }
}

void CapacityCBS::printFinePaths() const
{
    for (int i = 0; i < num_of_agents; i++)
    {
        const auto& coarse_path = solution_paths[i];
        auto start = instance.fine_start_coordinates[i];
        auto goal = instance.fine_goal_coordinates[i];
        cout << i << ": (" << start.first << "," << start.second << ")";
        if (start == goal) { cout << endl; continue; }
        for (int j = 1; j <= static_cast<int>(coarse_path.size()) - 2; j++)
        {
            auto center = instance.getRegionCenterFineCoordinate(coarse_path[j]);
            cout << "->(" << center.first << "," << center.second << ")";
        }
        cout << "->(" << goal.first << "," << goal.second << ")" << endl;
    }
}

void CapacityCBS::savePaths(const string& fileName) const
{
    std::ofstream output;
    output.open(fileName, std::ios::out);
    if (!output.is_open()) { cerr << "Cannot open " << fileName << endl; return; }
    for (int i = 0; i < num_of_agents; i++)
    {
        const auto& coarse_path = solution_paths[i];
        auto start = instance.fine_start_coordinates[i];
        auto goal = instance.fine_goal_coordinates[i];
        output << "Agent " << i << ": (" << start.first << "," << start.second << ")";
        if (start == goal) { output << endl; continue; }
        for (int j = 1; j <= static_cast<int>(coarse_path.size()) - 2; j++)
        {
            auto center = instance.getRegionCenterFineCoordinate(coarse_path[j]);
            output << "->(" << center.first << "," << center.second << ")";
        }
        output << "->(" << goal.first << "," << goal.second << ")" << endl;
    }
    output.close();
}

void CapacityCBS::saveCoarsePaths(const string& fileName) const
{
    std::ofstream output;
    output.open(fileName, std::ios::out);
    if (!output.is_open()) { cerr << "Cannot open " << fileName << endl; return; }
    for (int i = 0; i < num_of_agents; i++)
    {
        const auto& coarse_path = solution_paths[i];
        output << "Agent " << i << ":";
        for (size_t j = 0; j < coarse_path.size(); j++)
        {
            if (j > 0) output << "->";
            output << coarse_path[j];
        }
        output << endl;
    }
    output.close();
}

void CapacityCBS::saveResults(const string& fileName, const string& instanceName) const
{
    int final_conflicts = solution_found ?
        static_cast<int>(findCapacityConflicts(solution_paths).size()) : -1;
    int final_soc = solution_found ? computeSumOfCosts(solution_paths) : -1;
    int final_balance = solution_found ? computeBalanceCost(solution_paths) : -1;
    int root_conflicts = allNodes_table.empty() ? -1 : allNodes_table[0]->num_capacity_conflicts;

    std::ifstream infile(fileName);
    bool exist = infile.good();
    infile.close();
    if (!exist)
    {
        ofstream addHeads(fileName);
        addHeads << "runtime,success,sum_of_costs,balance_cost,"
                 << "final_capacity_conflicts,"
                 << "#HL expanded,#HL generated,#LL expanded,#LL generated,"
                 << "#capacity conflicts at root,"
                 << "solver name,variant,instance name" << endl;
        addHeads.close();
    }
    ofstream stats(fileName, std::ios::app);
    stats << runtime << ","
          << (solution_found ? 1 : 0) << ","
          << final_soc << ","
          << final_balance << ","
          << final_conflicts << ","
          << num_HL_expanded << "," << num_HL_generated << ","
          << num_LL_expanded << "," << num_LL_generated << ","
          << root_conflicts << ","
          << "CoarseCapacityCBS" << "," << variant_name << "," << instanceName << endl;
    stats.close();
}

// ====================== Cleanup ======================

void CapacityCBS::releaseNodes()
{
    open_list.clear();
    focal_list.clear();
    for (auto& node : allNodes_table) delete node;
    allNodes_table.clear();
}
