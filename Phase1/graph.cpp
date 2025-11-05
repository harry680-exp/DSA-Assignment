#include "graph.hpp"

#include <cmath>

using json = Graph::json;

Graph::Graph(const json &g) {
    n = g["meta"]["nodes"];

    //Build Nodes
    for(auto &node : g["nodes"]){
        Node node_nd; 
        node_nd.id = node["id"];
        node_nd.lat = node["lat"];
        node_nd.lon = node["lon"];

        for(auto &p:node["pois"]){
        node_nd.pois.push_back(p);}


        nodes[node_nd.id]=  node_nd;
        adj[node_nd.id]={};

    }
    // Build edges and adjacency list
    for(auto &e: g["edges"]){

        Edge ed;
        ed.id=e["id"];
        ed.u = e["u"];
        ed.v = e["v"];
        ed.length = e["length"];
        ed.average_time = e["average_time"];
        ed.road_type = e["road_type"];
        ed.oneway = e["oneway"];
        ed.active = true;

        if(e.contains("speed_profile")){
            for(auto &s:e["speed_profile"]){
                ed.speed_profile.push_back(s);
        }

        edges[ed.id]=ed;

        adj[ed.u].push_back(ed.id);
        if(!ed.oneway){
            adj[ed.v].push_back(ed.id);
    }
    }

}
}

bool Graph::removeEdge(int edge_id){
    if(edges.find(edge_id)==edges.end()){
        return false;
    }
    edges[edge_id].active = false;
    return true;
}

bool Graph::modifyEdge(int edge_id,const json& patch){
    if(edges.find(edge_id)==edges.end()){
        return false;
    }

    Edge &ed = edges[edge_id];

    if(patch.empty()){
        return true;
    }

    for(auto &item:patch.items()){
        conststd::string key = item.key();
        if(key=="length"){
            ed.length = item.value();
        }
        else if(key=="average_time"){
            ed.average_time = item.value();
        }
        else if(key=="road_type"){
            ed.road_type = item.value();
        }
        else if(key=="oneway"){
            ed.oneway = item.value();
        }
        else if(key=="speed_profile"){
            ed.speed_profile.clear();
            for(auto &s:item.value()){
                ed.speed_profile.push_back(s);
            }
        }
    }
    return true;
}

path Graph::shortest_path(int source,int target){
    // Dijkstra's algorithm
    std::unordered_map<int,double> dist;
    std::unordered_map<int,int> parent;

    for(auto &n:nodes){
        dist[n.first]=INFINITY;
        parent[n.first]=-1;
    }
    dist[source]=0.0;

    using PDI = std::pair<double,int>;
    std::priority_queue<PDI,std::vector<PDI>,std::greater<PDI>> pq;
    pq.push({0.0,source});

    while(!pq.empty()){
        auto [d,u] = pq.top();
        pq.pop();

        if(d>dist[u]) continue;

        for(auto &edge_id:adj[u]){
            edge &ed = edges[edge_id];
            if(!ed.active) continue;

            int v = (ed.u==u)?ed.v:ed.u;
            
            double weight = ed.length; 

            if(dist[u]+weight<dist[v]){
                dist[v]=dist[u]+weight;
                parent[v]=u;
                pq.push({dist[v],v});
            }
        }
    }

    path result;
    result.distance = (dist[target]==INFINITY)?-1:dist[target];
    if(result.distance==-1){
        return result; 
    }

    // Reconstruct path
    for(int v=target;v!=-1;v=parent[v]){
        result.nodes.push_back(v);
    }
    std::reverse(result.nodes.begin(),result.nodes.end());
    return result;
}

std::vector<int> Graph::knn(const std::string& poi,double Lat,double Lon,int k,Metric metric){
    
    std::vector<int> result;
    return result;
}



