/**
 * octomap_planner.hpp
 */

#pragma once

#include <vector>
#include <queue>
#include <unordered_map>

#include <octomap/octomap.h>
#include <octomap/ColorOcTree.h>

namespace std {

    template <>
    struct hash<octomap::point3d>
    {
        std::size_t operator()(const octomap::point3d& _src) const
        {
            using std::size_t;
            using std::hash;

            // Compute individual hash values for first,
            // second and third and combine them using XOR

            return ((hash<float>()(_src.x()) * 73856093)
                    ^ (hash<float>()(_src.y()) * 79457051)
                    ^ (hash<float>()(_src.z()) * 83492791)) % 10000;
        }
    };

}

namespace mavslam {
    
    namespace octo {
        using namespace octomap;
        using OcPath = std::vector<OcTreeNode>;
        
        using PqElement = std::pair<float, point3d>;
        // Using lambda to compare elements.
        auto cmp = [](PqElement lhs, PqElement rhs) { return lhs.first > rhs.first; };
        using PriorityQueue = std::priority_queue<  PqElement, 
                                                    std::vector<PqElement>,
                                                    decltype(cmp)>;
    

        float astar_heuristic_euclidean(const point3d &a, const point3d &b);
        
        // https://www.redblobgames.com/pathfinding/a-star/implementation.html
        void search_astar(const OcTree *_map, const point3d &_src, const point3d &_dst, point3d &reached,
                            std::unordered_map<point3d, point3d> &_came_from,
                            std::unordered_map<point3d, float> &_cost_so_far);
        
        const std::vector<point3d> compute_neighbors(const OcTree *_map, const point3d &_src, const point3d range, unsigned int depth);

        bool get_nearest_neighbor(const OcTree *_map, point3d &_point, const point3d range);

        std::vector<point3d> reconstruct_astar(std::unordered_map<point3d, point3d> &_came_from,
                                                 const point3d &_src, const point3d &_dst);
    }
}