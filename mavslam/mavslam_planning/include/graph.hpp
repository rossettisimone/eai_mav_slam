/**
 * graph.hpp
 */

#pragma once

#include <vector>
#include <map>
#include <utility>
#include <algorithm>

namespace mavslam {
    namespace graph {

        template<class T>
        using Graph = std::pair<std::vector<T>, std::map<std::size_t, std::vector<T>>>;

        template<class T>
        inline bool search(const Graph<T> &g, const T &e) {
            for (const auto node: std::get<0>(g)) {
                if (e == node)
                    return true;
            }
            return false;
        }

        template<class T>
        inline bool search_edge(const Graph<T> &g, const T &lhs, const T &rhs) {
            if (!search(g, lhs) || !search(g, rhs))
                return false;
            const auto it = std::get<1>(g).find(lhs);
            if (it == std::get<1>(g).end())
                return false;
            const auto node_edges = it->second;
            return std::find(node_edges.begin(), node_edges.end(), rhs) != node_edges.end();
       }

        template<class T>
        inline void add_node(Graph<T> &g, const T &e) {
            if (search(g, e))
                throw std::runtime_error("[mavslam::graph::add] The element is already present in the graph.");
            std::get<0>(g).push_back(e);
        }

        template<class T>
        inline void add_edge(Graph<T> &g, const T &lhs, const T &rhs) {
            if (!search(g, lhs) || !search(g, rhs))
                throw std::runtime_error("[mavslam::graph::add_edge] The element is already present in the graph.");
            
            
        }



    }
}