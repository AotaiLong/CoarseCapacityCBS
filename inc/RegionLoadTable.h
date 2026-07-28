#pragma once

#include "common.h"

class RegionLoadTable
{
public:
    RegionLoadTable(int coarse_map_size, int planning_horizon)
        : coarse_map_size(coarse_map_size), planning_horizon(planning_horizon)
    {
        load.assign(coarse_map_size, std::vector<int>(planning_horizon + 1, 0));
    }

    // Full rebuild from a set of paths (used during conflict resolution)
    void build(const std::vector<CoarsePath>& paths, int exclude_agent)
    {
        for (int r = 0; r < coarse_map_size; r++)
            std::fill(load[r].begin(), load[r].end(), 0);

        for (int a = 0; a < static_cast<int>(paths.size()); a++)
        {
            if (a == exclude_agent) continue;
            if (paths[a].empty()) continue;
            for (int t = 0; t <= planning_horizon; t++)
            {
                int region = getPathRegion(paths[a], t);
                if (region >= 0) load[region][t]++;
            }
        }
    }

    // Incremental: add one agent's path to the load
    void addPathLoad(const CoarsePath& path)
    {
        if (path.empty()) return;
        for (int t = 0; t < static_cast<int>(path.size()); t++)
        {
            int region = path[t];
            if (region >= 0 && region < coarse_map_size)
                load[region][t]++;
        }
        // Agent at goal does not occupy any region beyond path end
    }

    // Incremental: remove one agent's path from the load
    void removePathLoad(const CoarsePath& path)
    {
        if (path.empty()) return;
        for (int t = 0; t < static_cast<int>(path.size()); t++)
        {
            int region = path[t];
            if (region >= 0 && region < coarse_map_size)
                load[region][t]--;
        }
    }

    // Replace one path with another (remove old, add new)
    void replacePathLoad(const CoarsePath& old_path, const CoarsePath& new_path)
    {
        removePathLoad(old_path);
        addPathLoad(new_path);
    }

    // Rebuild load excluding one agent (using add/remove for speed)
    void rebuildExcluding(const std::vector<CoarsePath>& paths, int exclude_agent)
    {
        for (int r = 0; r < coarse_map_size; r++)
            std::fill(load[r].begin(), load[r].end(), 0);

        for (int a = 0; a < static_cast<int>(paths.size()); a++)
        {
            if (a == exclude_agent) continue;
            if (paths[a].empty()) continue;
            for (int t = 0; t < static_cast<int>(paths[a].size()); t++)
            {
                int region = paths[a][t];
                if (region >= 0 && region < coarse_map_size)
                    load[region][t]++;
            }
        }
    }

    int getLoad(int region, int timestep) const
    {
        if (timestep < 0) return 0;
        if (timestep > planning_horizon) timestep = planning_horizon;
        if (region < 0 || region >= coarse_map_size) return 0;
        return load[region][timestep];
    }

private:
    int coarse_map_size;
    int planning_horizon;
    std::vector<std::vector<int>> load;

    int getPathRegion(const CoarsePath& path, int timestep) const
    {
        if (timestep < static_cast<int>(path.size()))
            return path[timestep];
        return -1;  // agent has reached goal
    }
};
