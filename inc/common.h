#pragma once
#include <tuple>
#include <map>
#include <list>
#include <vector>
#include <set>
#include <ctime>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cassert>
#include <boost/heap/pairing_heap.hpp>
#include <unordered_set>
#include <unordered_map>

using boost::heap::pairing_heap;
using boost::heap::compare;
using std::vector;
using std::list;
using std::set;
using std::map;
using std::pair;
using std::make_pair;
using std::min;
using std::max;
using std::clock;
using std::cout;
using std::endl;
using std::ofstream;
using std::cerr;
using std::string;
using std::unordered_set;
using std::unordered_map;

#define MAX_TIMESTEP INT_MAX / 2
#define MAX_COST INT_MAX / 2

// 消融实验变体
enum class AblationVariant {
    Full,                // 完整算法
    NoLoadPenalty,       // 去掉低层负载惩罚
    NoBypass,            // 去掉 bypass 机制
    NoRestart,           // 去掉随机重启
    NoBinaryTroublemaker,// 不按最常冲突agent分支(顺序取)
    NoBalanceScore,      // 高层score不加balance_cost
    NoFOCALBalance,      // 低层FOCAL不按balance_cost排序
};

struct PathEntry
{
    int location = -1;
    PathEntry(int loc = -1) { location = loc; }
};

typedef vector<PathEntry> Path;

// Coarse path is a sequence of region IDs
typedef vector<int> CoarsePath;

std::ostream& operator<<(std::ostream& os, const Path& path);

bool isSamePath(const Path& p1, const Path& p2);
