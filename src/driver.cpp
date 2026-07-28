/* driver.cpp
 * Coarse Capacity CBS Solver — EECBS-compatible CLI
 */
#include <boost/program_options.hpp>
#include <boost/tokenizer.hpp>
#include <map>
#include "CapacityCBS.h"

int main(int argc, char** argv)
{
    namespace po = boost::program_options;
    po::options_description desc("CoarseCapacityCBS — coarse-grained capacity-aware MAPF solver");
    desc.add_options()
        ("help", "produce help message")

        // Input
        ("map,m", po::value<string>()->required(), "input file for map")
        ("agents,a", po::value<string>()->required(), "input file for agents")
        ("agentNum,k", po::value<int>()->default_value(0), "number of agents")

        // Output
        ("output,o", po::value<string>(), "output file for statistics (CSV)")
        ("outputPaths", po::value<string>(), "output file for fine-grid waypoint paths")
        ("outputCoarsePaths", po::value<string>(), "output file for coarse region paths")

        // Runtime
        ("cutoffTime,t", po::value<double>()->default_value(60), "cutoff time (seconds)")
        ("screen,s", po::value<int>()->default_value(1), "screen (0:silent, 1:results, 2:verbose)")

        // Solver config
        ("suboptimality", po::value<double>()->default_value(1.0), "suboptimality bound")
        ("variant", po::value<string>()->default_value("Full"),
         "ablation variant: Full, NoLoadPenalty, NoBypass, NoRestart, "
         "NoBinaryTroublemaker, NoBalanceScore, NoFOCALBalance")
    ;

    po::variables_map vm;
    po::store(po::parse_command_line(argc, argv, desc), vm);

    if (vm.count("help"))
    {
        cout << desc << endl;
        return 1;
    }

    po::notify(vm);

    // Parse variant
    std::map<string, AblationVariant> variant_map = {
        {"Full", AblationVariant::Full},
        {"NoLoadPenalty", AblationVariant::NoLoadPenalty},
        {"NoBypass", AblationVariant::NoBypass},
        {"NoRestart", AblationVariant::NoRestart},
        {"NoBinaryTroublemaker", AblationVariant::NoBinaryTroublemaker},
        {"NoBalanceScore", AblationVariant::NoBalanceScore},
        {"NoFOCALBalance", AblationVariant::NoFOCALBalance},
    };
    string variant_str = vm["variant"].as<string>();
    AblationVariant variant = AblationVariant::Full;
    auto it = variant_map.find(variant_str);
    if (it != variant_map.end())
        variant = it->second;
    else
        cerr << "Unknown variant '" << variant_str << "', using Full." << endl;

    string map_fname = vm["map"].as<string>();
    string agent_fname = vm["agents"].as<string>();
    int num_agents = vm["agentNum"].as<int>();
    double time_limit = vm["cutoffTime"].as<double>();
    int screen = vm["screen"].as<int>();

    if (screen > 0)
    {
        cout << "=== Coarse Capacity CBS Solver ===" << endl;
        cout << "Map: " << map_fname << endl;
        cout << "Agents: " << agent_fname << endl;
        cout << "Agent count: " << num_agents << endl;
        cout << "Time limit: " << time_limit << "s" << endl;
        cout << "Coarse factor: " << COARSE_FACTOR << endl;
        cout << "Region capacity: " << REGION_CAPACITY << endl;
        cout << "Variant: " << variant_str << endl;
        cout << endl;
    }

    // Load instance
    Instance instance(map_fname, agent_fname, num_agents);

    if (screen > 0)
    {
        cout << "Original map: " << instance.num_of_rows << " x " << instance.num_of_cols << endl;
        cout << "Coarse map: " << instance.coarse_rows << " x " << instance.coarse_cols
             << " (" << instance.coarse_map_size << " regions)" << endl;
        cout << endl;
    }

    // Solve
    CapacityCBS solver(instance, screen, variant, variant_str);
    bool success = solver.solve(time_limit);

    // Output
    if (vm.count("output"))
        solver.saveResults(vm["output"].as<string>(), agent_fname);

    if (success && vm.count("outputPaths"))
        solver.savePaths(vm["outputPaths"].as<string>());

    if (success && vm.count("outputCoarsePaths"))
        solver.saveCoarsePaths(vm["outputCoarsePaths"].as<string>());

    return success ? 0 : 1;
}
