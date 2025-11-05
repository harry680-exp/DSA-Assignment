#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#define INFINITY std::numeric_limits<double>::infinity()


uning json = nlohmann::json;

enum class Metric {
   SHORTEST_PATH,
   EUCLIDEAN,
};

struct path
    {   
        double distance;
        std::vector<int> nodes;
    };

struct coordinate
{
    double lat;
    double lon;
};



class Graph {
    
public:

    Graph(const json&g);
    bool removeEdge(int edge_id);
    bool modifyEdge(int edge_id,const json& patch);
    path shortest_path(int source,int target);
    std::vector<int> knn(const std::string& poi,coordinate q,int k,Metric metric)

private:

    int n ;

    struct Node
    {   
        int id;
        double lat;
        double lon;
        std::vector<std::string> pois;
    };

    struct Edge
    {   
        int id;
        int u,v;
        double length;
        double average_time ;
        std::vector<double> speed_profile;
        std::string road_type;
        bool oneway;
        bool active =true;
    };


    std::unordered_map<int,node> nodes;
    std::unordered_map<int,edge> edges;
    std::unordered_map<int,std::vector<int>> adj;
    
};