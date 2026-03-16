/**
 * octomap_planner.cpp
 */

#include "octomap_planner.hpp"

namespace mavslam {
    namespace octo { 

        const std::vector<point3d> compute_neighbors(const OcTree *_map, const point3d &_src, const point3d range=point3d(2., 2., 2.), unsigned int depth=14) {
            std::vector<point3d> neighbors;
            point3d bbox_max = range;
            point3d bbox_min = -range;

            for (OcTree::leaf_bbx_iterator it = _map->begin_leafs_bbx(_src + bbox_min, _src + bbox_max, depth),
                    end=_map->end_leafs_bbx(); it != end; ++it) {
                //std::cout<<"OK1111.."<<std::endl;
                neighbors.push_back(it.getCoordinate());
            }
            return neighbors;   
        }


        bool get_nearest_neighbor(const OcTree *_map, point3d &_point, const point3d range=point3d(2., 2., 2.)) {
            std::vector<point3d> neighbors = compute_neighbors(_map,_point,range);
            if (neighbors.size() == 0)
                return false;
            bool found = true;
            std::cout<<"OK12.."<< neighbors.size() <<std::endl;
            auto nearest_neighbor = std::min_element(neighbors.begin(), neighbors.end(),
                                                    [_point] (point3d const &lhs, point3d const &rhs) {
                                                        return lhs.distance(_point) < rhs.distance(_point);});
            if (nearest_neighbor == neighbors.end()){ found = false; }

            std::cout<<"OK13.." <<std::endl;
            _point = *nearest_neighbor;

            return found;   
        }


        float astar_heuristic_manhattan(const point3d &a, const point3d &b) {
            return std::abs(a.x() - b.x()) + std::abs(a.y() - b.y()) + std::abs(a.z() - b.z());
        }

        float astar_heuristic_euclidean(const point3d &a, const point3d &b) {
            float dx = a.x() - b.x();
            float dy = a.y() - b.y();
            float dz = a.z() - b.z();
            return std::sqrt(dx * dx + dy * dy + dz * dz);
        }

        void search_astar(const OcTree *_map, const point3d &_src, const point3d &_dst,
                            point3d &reached, // reached represents the best point reached so far. if reached == _dst then a path is found
                            std::unordered_map<point3d, point3d> &_came_from,
                            std::unordered_map<point3d, float> &_cost_so_far) {
            
            std::cerr << "[search_astar] tree_size=" << _map->size() << std::endl;
            PriorityQueue frontier(cmp);
            // Load _src as first element in search
            frontier.emplace(1e6, _src);
            _came_from[_src] = _src;
            _cost_so_far[_src] = 0;

            unsigned int it = 0;

            float min_cost = 1e6;

            while (!frontier.empty() && it < 1000) {
                // Pop the minimum cost element
                float current_cost = frontier.top().first;
                point3d current_voxel = frontier.top().second;
                frontier.pop();
                //std::cerr << "#########################" << std::endl;
                // Goal check
                if (current_cost < min_cost) {
                    min_cost = current_cost;
                    reached = current_voxel;
                }
                if (current_voxel == _dst) {
                    std::cerr << "astar: GOAL REACHED" << std::endl;
                    break;
                }

                //std::cerr << "astar: visiting voxel (" << current_voxel.x() << ", " << current_voxel.y() << ", " << current_voxel.z() << ") cost=" << current_cost << std::endl;
                //std::cerr << "astar: best voxel (" << reached.x() << ", " << reached.y() << ", " << reached.z() << ") cost=" << min_cost << std::endl;
                    
                
                // Bottleneck probably
                const auto neighbor_vect = compute_neighbors(_map, current_voxel, octomap::point3d(.3, .3, .3));
                //std::cerr << "\tneighbors" << std::endl;
                for (const point3d neighbor : neighbor_vect) {
                    // Assume isotropic unitary cost on neighbors
                    float n_cost = _cost_so_far[current_voxel] + 0.1; 
                    if (_cost_so_far.find(neighbor) == _cost_so_far.end() || n_cost < _cost_so_far[neighbor]) {
                        
                        _cost_so_far[neighbor] = n_cost;
                        // Compute heuristic costs for priority queue
                        float priority_cost = n_cost + astar_heuristic_euclidean(neighbor, _dst);
                        //float priority_cost = astar_heuristic_euclidean(neighbor, _dst);
                        //std::cerr << "(" << neighbor.x() << ", " << neighbor.y() << ", " << neighbor.z() << ") heuristic: " << astar_heuristic_euclidean(neighbor, _dst) << std::endl;

                        // Add node to queue
                        frontier.emplace(priority_cost, neighbor);
                        _came_from[neighbor] = current_voxel;
                    }
                }
                it++;
            }
        } // search_astar

        std::vector<point3d> reconstruct_astar(std::unordered_map<point3d, point3d> &_came_from,
                                                 const point3d &_src, const point3d &_dst){

            point3d current = _dst;
            std::vector<point3d> path = { current };
            while(!(_came_from.find(current) == _came_from.end()) && !(current == _src)){
                current = _came_from[current];
                path.push_back(current);
            }
            std::reverse(path.begin(), path.end());
            return path;
        }
    }
}