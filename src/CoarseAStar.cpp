#include "CoarseAStar.h"

void CoarseAStar::updateFocalList()
{
    if (open_list.empty()) return;
    auto open_head = open_list.top();
    if (open_head->getFVal() > min_f_val)
    {
        int new_min = static_cast<int>(open_head->getFVal());
        double old_bound = w * min_f_val;
        double new_bound = w * new_min;
        for (auto n : open_list)
        {
            if (n->getFVal() > old_bound && n->getFVal() <= new_bound)
                n->focal_handle = focal_list.push(n);
        }
        min_f_val = new_min;
    }
}

CoarseLLNode* CoarseAStar::popNode()
{
    // Ablation: -FOCALBalance skips the FOCAL list entirely, always use OPEN
    if (!focal_list.empty() && variant != AblationVariant::NoFOCALBalance)
    {
        auto node = focal_list.top(); focal_list.pop();
        open_list.erase(node->open_handle);
        node->in_openlist = false;
        num_expanded++;
        return node;
    }
    else
    {
        auto node = open_list.top(); open_list.pop();
        node->in_openlist = false;
        num_expanded++;
        return node;
    }
}

void CoarseAStar::pushNode(CoarseLLNode* node)
{
    node->open_handle = open_list.push(node);
    node->in_openlist = true;
    num_generated++;
    if (node->getFVal() <= w * min_f_val)
        node->focal_handle = focal_list.push(node);
}

CoarsePath CoarseAStar::findCoarsePath(
    int start_region,
    int goal_region,
    const CapacityConstraintTable& constraint_table,
    const RegionLoadTable& load_table,
    int planning_horizon)
{
    CoarsePath path;
    num_expanded = 0;
    num_generated = 0;

    int latest_constraint_timestep = constraint_table.getLatestConstraintTimestep();

    if (constraint_table.constrained(start_region, 0))
        return path;

    int start_h = instance.getCoarseManhattanDistance(start_region, goal_region);
    auto start = new CoarseLLNode(start_region, 0, start_h, nullptr, 0, 0);
    num_generated++;
    start->open_handle = open_list.push(start);
    start->in_openlist = true;
    allNodes_table.insert(start);
    best_seen[encodeState(start_region, 0)] = {0, 0};
    min_f_val = static_cast<int>(start->getFVal());
    if (start->getFVal() <= w * min_f_val)
        start->focal_handle = focal_list.push(start);

    while (!open_list.empty())
    {
        updateFocalList();
        auto curr = popNode();
        assert(curr->region >= 0);

        // Goal check
        if (curr->region == goal_region && curr->timestep >= latest_constraint_timestep)
        {
            path = reconstructPath(curr);
            break;
        }

        if (curr->timestep >= planning_horizon)
            continue;

        auto next_regions = instance.getCoarseNeighbors(curr->region);
        for (int next_region : next_regions)
        {
            int next_timestep = curr->timestep + 1;

            if (next_timestep > planning_horizon) continue;
            if (constraint_table.constrained(next_region, next_timestep)) continue;
            if (instance.isCoarseObstacle(next_region)) continue;

            int next_g = curr->g_val + 1;
            int next_h = instance.getCoarseManhattanDistance(next_region, goal_region);

            // step_balance = load (boosted to make FOCAL search more aggressive)
            // Ablation: -LoadPenalty disables load-based step cost
            int load = load_table.getLoad(next_region, next_timestep);
            int step_balance = (variant == AblationVariant::NoLoadPenalty) ? 0 : (load * 10);
            int next_balance_cost = curr->balance_cost + step_balance;

            // State dedup
            long long state_key = encodeState(next_region, next_timestep);
            auto it = best_seen.find(state_key);
            if (it != best_seen.end())
            {
                int old_g = it->second.first;
                int old_b = it->second.second;
                if (old_g < next_g || (old_g == next_g && old_b <= next_balance_cost))
                    continue;
                it->second = {next_g, next_balance_cost};
            }
            else
            {
                best_seen[state_key] = {next_g, next_balance_cost};
            }

            auto next = new CoarseLLNode(next_region, next_g, next_h, curr, next_timestep, next_balance_cost);

            auto hash_it = allNodes_table.find(next);
            if (hash_it == allNodes_table.end())
            {
                pushNode(next);
                allNodes_table.insert(next);
            }
            else
            {
                auto existing = *hash_it;
                if (existing->getFVal() > next->getFVal() ||
                    (existing->getFVal() == next->getFVal() && existing->balance_cost > next->balance_cost))
                {
                    bool add_to_focal = false;
                    bool update_in_focal = false;
                    bool update_open = false;

                    if (next->getFVal() <= w * min_f_val)
                    {
                        if (existing->getFVal() > w * min_f_val)
                            add_to_focal = true;
                        else
                            update_in_focal = true;
                    }
                    if (existing->getFVal() > next->getFVal())
                        update_open = true;

                    existing->g_val = next->g_val;
                    existing->h_val = next->h_val;
                    existing->balance_cost = next->balance_cost;
                    existing->parent = curr;
                    existing->timestep = next->timestep;

                    if (update_open)
                        open_list.increase(existing->open_handle);
                    if (add_to_focal)
                        existing->focal_handle = focal_list.push(existing);
                    if (update_in_focal)
                        focal_list.update(existing->focal_handle);
                }
                delete next;
            }
        }
    }

    releaseNodes();
    return path;
}

CoarsePath CoarseAStar::reconstructPath(CoarseLLNode* goal) const
{
    CoarsePath path;
    CoarseLLNode* curr = goal;
    while (curr != nullptr)
    {
        path.push_back(curr->region);
        curr = curr->parent;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

void CoarseAStar::releaseNodes()
{
    open_list.clear();
    focal_list.clear();
    for (auto node : allNodes_table) delete node;
    allNodes_table.clear();
    best_seen.clear();
}
