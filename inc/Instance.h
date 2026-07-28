#pragma once
#include "common.h"

static constexpr int COARSE_FACTOR = 5;
static constexpr int REGION_CAPACITY = 4;

class Instance
{
public:
    int num_of_cols;
    int num_of_rows;
    int map_size;

    // Coarse map fields
    int coarse_factor = COARSE_FACTOR;
    int padded_rows = 0;
    int padded_cols = 0;
    int coarse_rows = 0;
    int coarse_cols = 0;
    int coarse_map_size = 0;

    std::vector<bool> padded_my_map;
    std::vector<bool> coarse_map;

    std::vector<int> coarse_start_locations;
    std::vector<int> coarse_goal_locations;

    std::vector<std::pair<int, int>> fine_start_coordinates;
    std::vector<std::pair<int, int>> fine_goal_coordinates;

    Instance() {}
    Instance(const string& map_fname, const string& agent_fname,
        int num_of_agents = 0, int num_of_rows = 0, int num_of_cols = 0,
        int num_of_obstacles = 0, int warehouse_width = 0);

    void printAgents() const;

    // ---- Original fine-grid methods ----
    inline bool isObstacle(int loc) const { return my_map[loc]; }
    inline bool validMove(int curr, int next) const;
    list<int> getNeighbors(int curr) const;

    inline int linearizeCoordinate(int row, int col) const { return this->num_of_cols * row + col; }
    inline int getRowCoordinate(int id) const { return id / this->num_of_cols; }
    inline int getColCoordinate(int id) const { return id % this->num_of_cols; }
    inline pair<int, int> getCoordinate(int id) const { return make_pair(id / this->num_of_cols, id % this->num_of_cols); }
    inline int getCols() const { return num_of_cols; }

    inline int getManhattanDistance(int loc1, int loc2) const
    {
        int loc1_x = getRowCoordinate(loc1);
        int loc1_y = getColCoordinate(loc1);
        int loc2_x = getRowCoordinate(loc2);
        int loc2_y = getColCoordinate(loc2);
        return abs(loc1_x - loc2_x) + abs(loc1_y - loc2_y);
    }

    inline int getManhattanDistance(const pair<int, int>& loc1, const pair<int, int>& loc2) const
    {
        return abs(loc1.first - loc2.first) + abs(loc1.second - loc2.second);
    }

    int getDegree(int loc) const
    {
        assert(loc >= 0 && loc < map_size && !my_map[loc]);
        int degree = 0;
        if (0 <= loc - num_of_cols && !my_map[loc - num_of_cols])
            degree++;
        if (loc + num_of_cols < map_size && !my_map[loc + num_of_cols])
            degree++;
        if (loc % num_of_cols > 0 && !my_map[loc - 1])
            degree++;
        if (loc % num_of_cols < num_of_cols - 1 && !my_map[loc + 1])
            degree++;
        return degree;
    }

    int getDefaultNumberOfAgents() const { return num_of_agents; }
    int num_of_agents;

    // ---- Coarse map methods ----
    void buildCoarseMap();
    bool isCoarseObstacle(int region) const;
    int getRegionIdFromFineCoordinate(int row, int col) const;
    int getRegionIdFromFineLocation(int fine_loc) const;
    int getCoarseRow(int region) const;
    int getCoarseCol(int region) const;
    std::pair<int, int> getRegionCenterFineCoordinate(int region) const;
    int getRegionCenterFineLocation(int region) const;
    list<int> getCoarseNeighbors(int region) const;
    int getCoarseManhattanDistance(int region1, int region2) const;
    void buildCoarseStartAndGoalLocations();
    void validateCoarseTasks() const;

    // ---- Padding helpers ----
    inline int paddedLinearizeCoordinate(int row, int col) const { return padded_cols * row + col; }
    inline int getPaddedRowCoordinate(int id) const { return id / padded_cols; }
    inline int getPaddedColCoordinate(int id) const { return id % padded_cols; }

private:
    vector<bool> my_map;
    string map_fname;
    string agent_fname;

    vector<int> start_locations;
    vector<int> goal_locations;

    bool loadMap();
    void printMap() const;
    void saveMap() const;

    bool loadAgents();
    void saveAgents() const;

    void generateConnectedRandomGrid(int rows, int cols, int obstacles);
    void generateRandomAgents(int warehouse_width);
    bool addObstacle(int obstacle);
    bool isConnected(int start, int goal);
    int randomWalk(int loc, int steps) const;

    friend class SingleAgentSolver;
};
