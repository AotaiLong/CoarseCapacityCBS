#include <boost/tokenizer.hpp>
#include <algorithm>
#include <random>
#include <chrono>
#include <queue>
#include "Instance.h"

int RANDOM_WALK_STEPS = 100000;

Instance::Instance(const string& map_fname, const string& agent_fname,
    int num_of_agents, int num_of_rows, int num_of_cols, int num_of_obstacles, int warehouse_width) :
    map_fname(map_fname), agent_fname(agent_fname), num_of_agents(num_of_agents)
{
    bool succ = loadMap();
    if (!succ)
    {
        if (num_of_rows > 0 && num_of_cols > 0 && num_of_obstacles >= 0 &&
            num_of_obstacles < num_of_rows * num_of_cols)
        {
            generateConnectedRandomGrid(num_of_rows, num_of_cols, num_of_obstacles);
            saveMap();
        }
        else
        {
            cerr << "Map file " << map_fname << " not found." << endl;
            exit(-1);
        }
    }

    succ = loadAgents();
    if (!succ)
    {
        if (num_of_agents > 0)
        {
            generateRandomAgents(warehouse_width);
            saveAgents();
        }
        else
        {
            cerr << "Agent file " << agent_fname << " not found." << endl;
            exit(-1);
        }
    }

    // ---- Coarse map construction ----
    // Pad map to multiple of coarse_factor
    padded_rows = ((this->num_of_rows + coarse_factor - 1) / coarse_factor) * coarse_factor;
    padded_cols = ((this->num_of_cols + coarse_factor - 1) / coarse_factor) * coarse_factor;

    padded_my_map.assign(padded_rows * padded_cols, true); // true = obstacle
    for (int r = 0; r < this->num_of_rows; r++)
    {
        for (int c = 0; c < this->num_of_cols; c++)
        {
            int old_id = r * this->num_of_cols + c;
            int new_id = r * padded_cols + c;
            padded_my_map[new_id] = my_map[old_id];
        }
    }

    buildCoarseMap();

    // Save fine coordinates
    fine_start_coordinates.resize(this->num_of_agents);
    fine_goal_coordinates.resize(this->num_of_agents);
    for (int a = 0; a < this->num_of_agents; a++)
    {
        fine_start_coordinates[a] = getCoordinate(start_locations[a]);
        fine_goal_coordinates[a] = getCoordinate(goal_locations[a]);
    }

    buildCoarseStartAndGoalLocations();
    validateCoarseTasks();

    if (this->num_of_agents > 0)
    {
        cout << "Coarse map: " << coarse_rows << " x " << coarse_cols
             << " (" << coarse_map_size << " regions)" << endl;
    }
}

int Instance::randomWalk(int curr, int steps) const
{
    for (int walk = 0; walk < steps; walk++)
    {
        list<int> l = getNeighbors(curr);
        vector<int> next_locations(l.cbegin(), l.cend());
        auto rng = std::default_random_engine{};
        std::shuffle(std::begin(next_locations), std::end(next_locations), rng);
        for (int next : next_locations)
        {
            if (validMove(curr, next))
            {
                curr = next;
                break;
            }
        }
    }
    return curr;
}

void Instance::generateRandomAgents(int warehouse_width)
{
    cout << "Generate " << num_of_agents << " random start and goal locations " << endl;
    vector<bool> starts(map_size, false);
    vector<bool> goals(map_size, false);
    start_locations.resize(num_of_agents);
    goal_locations.resize(num_of_agents);

    if (warehouse_width == 0)
    {
        int k = 0;
        while (k < num_of_agents)
        {
            int x = rand() % num_of_rows, y = rand() % num_of_cols;
            int start = linearizeCoordinate(x, y);
            if (my_map[start] || starts[start])
                continue;
            start_locations[k] = start;
            starts[start] = true;

            int goal = rand() % map_size;
            while (my_map[goal] || goals[goal])
                goal = rand() % map_size;
            goal_locations[k] = goal;
            goals[goal] = true;

            k++;
        }
    }
    else
    {
        int k = 0;
        while (k < num_of_agents)
        {
            int x = rand() % num_of_rows, y = rand() % warehouse_width;
            if (k % 2 == 0)
                y = num_of_cols - y - 1;
            int start = linearizeCoordinate(x, y);
            if (starts[start])
                continue;
            start_locations[k] = start;
            starts[start] = true;
            k++;
        }
        k = 0;
        while (k < num_of_agents)
        {
            int x = rand() % num_of_rows, y = rand() % warehouse_width;
            if (k % 2 == 1)
                y = num_of_cols - y - 1;
            int goal = linearizeCoordinate(x, y);
            if (goals[goal])
                continue;
            goal_locations[k] = goal;
            goals[goal] = true;
            k++;
        }
    }
}

bool Instance::validMove(int curr, int next) const
{
    if (next < 0 || next >= map_size)
        return false;
    if (my_map[next])
        return false;
    return getManhattanDistance(curr, next) < 2;
}

bool Instance::addObstacle(int obstacle)
{
    if (my_map[obstacle])
        return false;
    my_map[obstacle] = true;
    int obstacle_x = getRowCoordinate(obstacle);
    int obstacle_y = getColCoordinate(obstacle);
    int x[4] = { obstacle_x, obstacle_x + 1, obstacle_x, obstacle_x - 1 };
    int y[4] = { obstacle_y - 1, obstacle_y, obstacle_y + 1, obstacle_y };
    int start = 0;
    int goal = 1;
    while (start < 3 && goal < 4)
    {
        if (x[start] < 0 || x[start] >= num_of_rows || y[start] < 0 || y[start] >= num_of_cols
            || my_map[linearizeCoordinate(x[start], y[start])])
            start++;
        else if (goal <= start)
            goal = start + 1;
        else if (x[goal] < 0 || x[goal] >= num_of_rows || y[goal] < 0 || y[goal] >= num_of_cols
            || my_map[linearizeCoordinate(x[goal], y[goal])])
            goal++;
        else if (isConnected(linearizeCoordinate(x[start], y[start]), linearizeCoordinate(x[goal], y[goal])))
        {
            start = goal;
            goal++;
        }
        else
        {
            my_map[obstacle] = false;
            return false;
        }
    }
    return true;
}

bool Instance::isConnected(int start, int goal)
{
    std::queue<int> open;
    vector<bool> closed(map_size, false);
    open.push(start);
    closed[start] = true;
    while (!open.empty())
    {
        int curr = open.front(); open.pop();
        if (curr == goal)
            return true;
        for (int next : getNeighbors(curr))
        {
            if (closed[next])
                continue;
            open.push(next);
            closed[next] = true;
        }
    }
    return false;
}

void Instance::generateConnectedRandomGrid(int rows, int cols, int obstacles)
{
    cout << "Generate a " << rows << " x " << cols << " grid with " << obstacles << " obstacles. " << endl;
    int i, j;
    num_of_rows = rows + 2;
    num_of_cols = cols + 2;
    map_size = num_of_rows * num_of_cols;
    my_map.resize(map_size, false);

    i = 0;
    for (j = 0; j < num_of_cols; j++)
        my_map[linearizeCoordinate(i, j)] = true;
    i = num_of_rows - 1;
    for (j = 0; j < num_of_cols; j++)
        my_map[linearizeCoordinate(i, j)] = true;
    j = 0;
    for (i = 0; i < num_of_rows; i++)
        my_map[linearizeCoordinate(i, j)] = true;
    j = num_of_cols - 1;
    for (i = 0; i < num_of_rows; i++)
        my_map[linearizeCoordinate(i, j)] = true;

    i = 0;
    while (i < obstacles)
    {
        int loc = rand() % map_size;
        if (addObstacle(loc))
        {
            printMap();
            i++;
        }
    }
}

bool Instance::loadMap()
{
    using namespace boost;
    using namespace std;
    ifstream myfile(map_fname.c_str());
    if (!myfile.is_open())
        return false;
    string line;
    tokenizer< char_separator<char> >::iterator beg;
    getline(myfile, line);
    if (line[0] == 't') // Nathan's benchmark
    {
        char_separator<char> sep(" ");
        getline(myfile, line);
        tokenizer< char_separator<char> > tok(line, sep);
        beg = tok.begin();
        beg++;
        num_of_rows = atoi((*beg).c_str());
        getline(myfile, line);
        tokenizer< char_separator<char> > tok2(line, sep);
        beg = tok2.begin();
        beg++;
        num_of_cols = atoi((*beg).c_str());
        getline(myfile, line); // skip "map"
    }
    else
    {
        char_separator<char> sep(",");
        tokenizer< char_separator<char> > tok(line, sep);
        beg = tok.begin();
        num_of_rows = atoi((*beg).c_str());
        beg++;
        num_of_cols = atoi((*beg).c_str());
    }
    map_size = num_of_cols * num_of_rows;
    my_map.resize(map_size, false);
    for (int i = 0; i < num_of_rows; i++)
    {
        getline(myfile, line);
        for (int j = 0; j < num_of_cols; j++)
        {
            my_map[linearizeCoordinate(i, j)] = (line[j] != '.');
        }
    }
    myfile.close();
    return true;
}

void Instance::printMap() const
{
    for (int i = 0; i < num_of_rows; i++)
    {
        for (int j = 0; j < num_of_cols; j++)
        {
            if (this->my_map[linearizeCoordinate(i, j)])
                cout << '@';
            else
                cout << '.';
        }
        cout << endl;
    }
}

void Instance::saveMap() const
{
    ofstream myfile;
    myfile.open(map_fname);
    if (!myfile.is_open())
    {
        cout << "Fail to save the map to " << map_fname << endl;
        return;
    }
    myfile << num_of_rows << "," << num_of_cols << endl;
    for (int i = 0; i < num_of_rows; i++)
    {
        for (int j = 0; j < num_of_cols; j++)
        {
            if (my_map[linearizeCoordinate(i, j)])
                myfile << "@";
            else
                myfile << ".";
        }
        myfile << endl;
    }
    myfile.close();
}

bool Instance::loadAgents()
{
    using namespace std;
    using namespace boost;

    string line;
    ifstream myfile(agent_fname.c_str());
    if (!myfile.is_open())
        return false;

    getline(myfile, line);
    if (line[0] == 'v') // Nathan's benchmark
    {
        if (num_of_agents == 0)
        {
            cerr << "The number of agents should be larger than 0" << endl;
            exit(-1);
        }
        start_locations.resize(num_of_agents);
        goal_locations.resize(num_of_agents);
        char_separator<char> sep(" \t");
        for (int i = 0; i < num_of_agents; i++)
        {
            getline(myfile, line);
            tokenizer< char_separator<char> > tok(line, sep);
            tokenizer< char_separator<char> >::iterator beg = tok.begin();
            beg++; beg++; beg++; beg++; // skip first 4 fields
            int col = atoi((*beg).c_str());
            beg++;
            int row = atoi((*beg).c_str());
            start_locations[i] = linearizeCoordinate(row, col);
            beg++;
            col = atoi((*beg).c_str());
            beg++;
            row = atoi((*beg).c_str());
            goal_locations[i] = linearizeCoordinate(row, col);
        }
    }
    else // My benchmark
    {
        char_separator<char> sep(",");
        tokenizer< char_separator<char> > tok(line, sep);
        tokenizer< char_separator<char> >::iterator beg = tok.begin();
        num_of_agents = atoi((*beg).c_str());
        start_locations.resize(num_of_agents);
        goal_locations.resize(num_of_agents);
        for (int i = 0; i < num_of_agents; i++)
        {
            getline(myfile, line);
            tokenizer< char_separator<char> > col_tok(line, sep);
            tokenizer< char_separator<char> >::iterator c_beg = col_tok.begin();
            int row = atoi((*c_beg).c_str());
            c_beg++;
            int col = atoi((*c_beg).c_str());
            start_locations[i] = linearizeCoordinate(row, col);
            c_beg++;
            row = atoi((*c_beg).c_str());
            c_beg++;
            col = atoi((*c_beg).c_str());
            goal_locations[i] = linearizeCoordinate(row, col);
        }
    }
    myfile.close();
    return true;
}

void Instance::printAgents() const
{
    for (int i = 0; i < num_of_agents; i++)
    {
        cout << "Agent" << i << " : S=(" << getRowCoordinate(start_locations[i]) << "," << getColCoordinate(start_locations[i])
             << ") ; G=(" << getRowCoordinate(goal_locations[i]) << "," << getColCoordinate(goal_locations[i]) << ")" << endl;
    }
}

void Instance::saveAgents() const
{
    ofstream myfile;
    myfile.open(agent_fname);
    if (!myfile.is_open())
    {
        cout << "Fail to save the agents to " << agent_fname << endl;
        return;
    }
    myfile << num_of_agents << endl;
    for (int i = 0; i < num_of_agents; i++)
        myfile << getRowCoordinate(start_locations[i]) << "," << getColCoordinate(start_locations[i]) << ","
               << getRowCoordinate(goal_locations[i]) << "," << getColCoordinate(goal_locations[i]) << "," << endl;
    myfile.close();
}

list<int> Instance::getNeighbors(int curr) const
{
    list<int> neighbors;
    int candidates[4] = { curr + 1, curr - 1, curr + num_of_cols, curr - num_of_cols };
    for (int next : candidates)
    {
        if (validMove(curr, next))
            neighbors.emplace_back(next);
    }
    return neighbors;
}

// =================== Coarse Map Methods ===================

void Instance::buildCoarseMap()
{
    coarse_rows = padded_rows / coarse_factor;
    coarse_cols = padded_cols / coarse_factor;
    coarse_map_size = coarse_rows * coarse_cols;
    coarse_map.assign(coarse_map_size, false);

    for (int cr = 0; cr < coarse_rows; cr++)
    {
        for (int cc = 0; cc < coarse_cols; cc++)
        {
            bool obstacle = false;
            for (int dr = 0; dr < coarse_factor; dr++)
            {
                for (int dc = 0; dc < coarse_factor; dc++)
                {
                    int fr = cr * coarse_factor + dr;
                    int fc = cc * coarse_factor + dc;
                    int fine_id = fr * padded_cols + fc;
                    if (padded_my_map[fine_id])
                    {
                        obstacle = true;
                        break;
                    }
                }
                if (obstacle) break;
            }
            int region = cr * coarse_cols + cc;
            coarse_map[region] = obstacle;
        }
    }
}

bool Instance::isCoarseObstacle(int region) const
{
    if (region < 0 || region >= coarse_map_size) return true;
    return coarse_map[region];
}

int Instance::getRegionIdFromFineCoordinate(int row, int col) const
{
    int cr = row / coarse_factor;
    int cc = col / coarse_factor;
    return cr * coarse_cols + cc;
}

int Instance::getRegionIdFromFineLocation(int fine_loc) const
{
    int row = fine_loc / padded_cols;
    int col = fine_loc % padded_cols;
    return getRegionIdFromFineCoordinate(row, col);
}

int Instance::getCoarseRow(int region) const
{
    return region / coarse_cols;
}

int Instance::getCoarseCol(int region) const
{
    return region % coarse_cols;
}

std::pair<int, int> Instance::getRegionCenterFineCoordinate(int region) const
{
    int cr = getCoarseRow(region);
    int cc = getCoarseCol(region);
    int center_row = cr * coarse_factor + coarse_factor / 2;
    int center_col = cc * coarse_factor + coarse_factor / 2;
    return { center_row, center_col };
}

int Instance::getRegionCenterFineLocation(int region) const
{
    auto [row, col] = getRegionCenterFineCoordinate(region);
    return row * padded_cols + col;
}

list<int> Instance::getCoarseNeighbors(int region) const
{
    list<int> neighbors;
    int r = getCoarseRow(region);
    int c = getCoarseCol(region);
    static const int dr[4] = { -1, 1, 0, 0 };
    static const int dc[4] = { 0, 0, -1, 1 };

    for (int k = 0; k < 4; k++)
    {
        int nr = r + dr[k];
        int nc = c + dc[k];
        if (nr < 0 || nr >= coarse_rows || nc < 0 || nc >= coarse_cols)
            continue;
        int next_region = nr * coarse_cols + nc;
        if (!isCoarseObstacle(next_region))
            neighbors.push_back(next_region);
    }

    // Wait action
    if (!isCoarseObstacle(region))
        neighbors.push_back(region);

    return neighbors;
}

int Instance::getCoarseManhattanDistance(int region1, int region2) const
{
    return abs(getCoarseRow(region1) - getCoarseRow(region2))
         + abs(getCoarseCol(region1) - getCoarseCol(region2));
}

void Instance::buildCoarseStartAndGoalLocations()
{
    coarse_start_locations.resize(num_of_agents);
    coarse_goal_locations.resize(num_of_agents);

    for (int a = 0; a < num_of_agents; a++)
    {
        auto [sr, sc] = fine_start_coordinates[a];
        auto [gr, gc] = fine_goal_coordinates[a];

        int s_region = getRegionIdFromFineCoordinate(sr, sc);
        int g_region = getRegionIdFromFineCoordinate(gr, gc);

        if (isCoarseObstacle(s_region) || isCoarseObstacle(g_region))
        {
            throw std::runtime_error(
                "Invalid coarse task: start or goal lies in blocked coarse region for agent " +
                std::to_string(a));
        }

        coarse_start_locations[a] = s_region;
        coarse_goal_locations[a] = g_region;
    }
}

void Instance::validateCoarseTasks() const
{
    std::vector<int> start_load(coarse_map_size, 0);
    std::vector<int> goal_load(coarse_map_size, 0);

    for (int a = 0; a < num_of_agents; a++)
    {
        start_load[coarse_start_locations[a]]++;
        goal_load[coarse_goal_locations[a]]++;
    }

    for (int r = 0; r < coarse_map_size; r++)
    {
        if (start_load[r] > REGION_CAPACITY)
            throw std::runtime_error("Invalid coarse task: initial region " + std::to_string(r) +
                                     " capacity exceeded (start load=" + std::to_string(start_load[r]) + ")");
        if (goal_load[r] > REGION_CAPACITY)
            throw std::runtime_error("Invalid coarse task: goal region " + std::to_string(r) +
                                     " capacity exceeded (goal load=" + std::to_string(goal_load[r]) + ")");
    }
}
