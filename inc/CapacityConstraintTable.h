#pragma once

#include "common.h"

struct CapacityConstraint
{
    int agent = -1;
    int region = -1;
    int timestep = -1;
};

class CapacityConstraintTable
{
public:
    explicit CapacityConstraintTable(int coarse_map_size)
        : coarse_map_size(coarse_map_size) {}

    void insertConstraint(int region, int timestep)
    {
        int key = encode(region, timestep);
        forbidden_region_time.insert(key);
        latest_constraint_timestep = std::max(latest_constraint_timestep, timestep);
    }

    bool constrained(int region, int timestep) const
    {
        int key = encode(region, timestep);
        return forbidden_region_time.find(key) != forbidden_region_time.end();
    }

    int getLatestConstraintTimestep() const
    {
        return latest_constraint_timestep;
    }

    bool empty() const
    {
        return forbidden_region_time.empty();
    }

private:
    int coarse_map_size;
    int latest_constraint_timestep = 0;
    std::unordered_set<int> forbidden_region_time;

    int encode(int region, int timestep) const
    {
        return timestep * coarse_map_size + region;
    }
};
