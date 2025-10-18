#include <iostream>
#include <string.h>
#include <vector>
#include <map>
#include <math.h>
#include <array>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <filesystem>
#include <nav_msgs/msg/path.hpp>

// #include "node.h"
// #include "areagraph.h"
// #include "../include/pathgraph.h"
#include "../include/data_load_save.h"
#include <time.h>

#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <std_msgs/msg/header.hpp>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "sensor_msgs/point_cloud_conversion.hpp"
#include "grid_map_ros/grid_map_ros.hpp"
// 专门为ROS2改的蛇形命名
#include "area_graph_data_parser/msg/a_gindex.hpp"
#include "area_graph_data_parser/msg/area_index.hpp"

// #include <grid_map_core/GridMap.hpp>

using namespace tinyxml2;
using namespace osm_ag;

// static double EARTH_RADIUS = 6378.137;
// static double EARTH_SHORT_RADIUS = 6356.75231424518;

double Deg2Rad(double d){
    return d * M_PI / 180.0;
}

/**
* @brief form WGS84(GPS) coordinate to XYZ coordinate
*
**/
Eigen::Vector3d CoordinateTransform(GeoCoordinate init, GeoCoordinate cur){
    std::array<double, 2> reference{init.latitude, init.longtitude};
    std::array<double, 2> currrent{cur.latitude, cur.longtitude};
    std::array<double, 2> cur_xy;

    cur_xy = wgs84::toCartesian(reference, currrent);

    double z = cur.altitude - init.altitude;

    return {cur_xy[0],cur_xy[1],z};
}

double ComputPathDistance(vector<Eigen::Vector3d>& path_pts){
    Eigen::Vector3d point_last;
    int i = 0;
    double result_dist = 0;
    for(Eigen::Vector3d pt:path_pts){
        if(i>0){
            result_dist += (pt - point_last).norm();
        }
        point_last = pt;
        i++;
    }
    return result_dist;
}

/**
 * @brief Check the nodes in each area are all in the graph.
 * and use area_belong_ to store that the node is included in 
 * which area.
 * @param graph Areagraph
*/
void TraverseArea(AreaGraph& graph){
    printf("areas number: %ld\n", graph.areas_.size());
    for(auto area = graph.areas_.begin(); area != graph.areas_.end(); area++){
        AreaId areaid = area->first;
        // since the first node = last node in one area, we use end()-1 to aviod repetition.
        for(auto node = area->second->nodes_inorder_.begin(); node != (area->second->nodes_inorder_.end()-1); node++){
            if(graph.nodes_.count(*node) != 0){ // area_belongto_ looks useless
                if(graph.nodes_[*node]->area_belongto_.count(areaid) == 0){
                    graph.nodes_[*node]->area_belongto_.insert(areaid);
                }
            }
            else{
                std::cout << "Can not find this node, graph is not complete!!!!!!" << std::endl;
            }
        }
    }
}

void TraversePassage(AreaGraph& graph){
    printf("Taversing Passage\n");
    for(auto passage = graph.passages_.begin(); passage != graph.passages_.end(); passage++){
        PassageId passageId = passage->first;
        auto node1 = passage->second->passage_nodes.source; // node 1
        auto node2 = passage->second->passage_nodes.target; // node 2

        auto from = passage->second->area_from; // from this area
        auto to = passage->second->area_to; // to this area
        // std::map<AreaId, Area::Ptr> areas_;
        for(auto area_id : {from, to}){
            if(graph.areas_.count(area_id) != 0){// find this area
                // add (this passage and its two nodes) to the from area.
                graph.areas_[area_id]->passageids.insert(passageId); 
                graph.areas_[area_id]->passage_nodes.insert(std::make_pair(node1, node2));
                if(graph.areas_[area_id]->hasParent()){
                    AreaId parent_id_from = graph.areas_[area_id]->parent_;
                    graph.passage_trees[parent_id_from].insert(passageId);
                }      
            }
            else{
                printf("Graph Parsing is not complete!!!!!!");
                printf("areaid is %ld\n", area_id);
            }
        }


        // if(graph.areas_.count(to) != 0){
        //     graph.areas_[to]->passageids.insert(passage->first);
        //     graph.areas_[to]->passage_nodes.insert(std::make_pair(passage->second->passage_nodes.source, passage->second->passage_nodes.target));
        //     if(graph.areas_[to]->hasParent()){
        //         AreaId parent_id_to = graph.areas_[to]->parent_;
        //         graph.passage_trees[parent_id_to].insert(passage->first);
        //     }
                
        // }else{
        //     printf("Graph Parsing is not complete!!!!!!");
        //     printf("areaid is %ld\n", to);

        // }
        Eigen::Vector3d center;

        if(graph.nodes_.count(node1) != 0){ // find this node
            center = graph.nodes_[node1]->attributes_->position;
            if(graph.nodes_[node1]->passage_belongto_.count(passageId) == 0){
                graph.nodes_[node1]->passage_belongto_.insert(passageId);
            }
        }else{
            printf("Graph is not complete!!!!!!");
            printf("nodeid is %ld\n", node1);

        }

        if(graph.nodes_.count(node2) != 0){
            center += graph.nodes_[node2]->attributes_->position;

            if(graph.nodes_[node2]->passage_belongto_.count(passageId) == 0){
                graph.nodes_[node2]->passage_belongto_.insert(passageId);
            }
        }else{
            printf("Graph is not complete!!!!!!");
            printf("nodeid is %ld\n", node2);
        }
        // printf("center of this passage %f\n",center[0]);

        center = center/2.0;
        passage->second->center_position = center; // the center of this passage
    }
    printf("Travering pass success!!!!\n");
}


// looks useless
void PlanInStructure(AreaGraph& graph, AreaId parent_areaid, PassageId start_id, PassageId end_id){
    printf("Start to build the PathGraph for each layer!!!\n");
    if(graph.area_trees.find(parent_areaid)==graph.area_trees.end()){
        printf("This is not an correct Structure!!!!!!!\n");
        return;
    }else{
        printf("parent_area is %ld\n",graph.areas_[parent_areaid]->id);
    }

    PathLayer layer1(graph,parent_areaid);
    printf("Success Build the PathGraph for each layer!!!\n");

    if(layer1.pathnodes.find(start_id)==layer1.pathnodes.end()){
        printf("This layer doesn't include this start passage!!!\n");
        return;
    }
    if(layer1.pathnodes.find(end_id)==layer1.pathnodes.end()){
        printf("This layer doesn't include this end passage!!!\n");
        return;
    }
    layer1.AddEdge_AStar(start_id,end_id);

    printf("The shortest path from %ld to %ld is : ", start_id, end_id);
    auto p = layer1.paths[0]->path;   
    // for(auto pp=p.rbegin(); pp !=p.rend(); ++pp){
    //     printf("%ld -> ",*pp);
    // }
    for(auto pp=p.rbegin(); pp !=p.rend(); ++pp){
        printf("%s -> ",graph.passages_[*pp]->info->tags["name"].c_str());
    }
    printf("\n");
}



/**
 @brief Get the path in the osmag
 @param graph : areagraph
 @param start_id : start passage id
 @param end_id : end passage id
 @param path_result : path result in osmag
*/
void PlanInOSM(AreaGraph& graph, PassageId start_id, PassageId end_id, std::vector<Eigen::Vector3d>& path_result){
    //Check the start passage id and end passage id is in this area.
    if(graph.passages_.find(start_id) == graph.passages_.end()){
        printf("ERROR: The start point id is not in this graph!!!");
        return;
    }
    if(graph.passages_.find(end_id) == graph.passages_.end()){
        printf("ERROR: The end point id is not in this graph!!!");
        return;
    }
    PassageGraph passage_graph;
    PathGraph path_graphs(graph,passage_graph);
    path_graphs.AddEdge_AStar(start_id, end_id);
    auto p = path_graphs.paths[0]->path;
    for(auto pp=p.rbegin(); pp !=p.rend(); ++pp){ // rbegin表示反向遍历
        printf("%s -> ",graph.passages_[*pp]->info->tags["name"].c_str());
    }
    printf("\n");

    // std::vector<std::vector<Eigen::Vector3d>> path_result;
    std::vector<Eigen::Vector3d> path_temp;

    // geometry_msgs::PoseStamped path_res; 
    // path_res.header.frame_id

    //Transform  topo to metric path
    if(p.size()>1){
        std::reverse(p.begin(), p.end());
        PassageId from = p[0];
        for(auto it = p.begin()+1; it != p.end(); it++){
            std::pair<PassageId, PassageId> edge_(std::make_pair(from, *it));
            double level_h = stod(graph.passages_[from]->info->tags["level"]);
            if(passage_graph.pathedges_trj.count(edge_) != 0){
                path_temp = passage_graph.pathedges_trj[edge_];
                for(auto& point:path_temp){
                    point[2] = level_h;
                }
                path_result.insert(path_result.end(),path_temp.begin(),path_temp.end());
            }
            else{
                printf("ERROR!!!!!!Cannot output the metric path!!!\n");
                break;
            }
            from = *it;
        }

        // double dist_path = ComputPathDistance(path_result);
        // printf("The path distance using OSM-AG: %f m.\n", dist_path);
    }
// }
    /*如果是用L2或者L1进行的计算，这里需要拼接A*的； 当前只是为了计算耗时，因为计算path_graph的时候就已经算过了这一部分
      之后需要进行修改
    // */
    // if(p.size()>1){
    //     //前面的p已经反转过了
    //     timeval start_time_test, stop_time_test;//us级别
    //     long elapsed_us_test = 0;
    //     int count = 1;

    //     PassageId last = p[0];
    //     for(auto it = p.begin()+1; it != p.end(); it++){
    //         //首先去找这两个passage在哪一个area当中
    //         AreaId common_area = 0;
    //         AreaId last_area_1 = graph.passages_[last]->area_from;
    //         AreaId last_area_2 = graph.passages_[last]->area_to;
    //         AreaId current_area_1 = graph.passages_[*it]->area_from;
    //         AreaId current_area_2 = graph.passages_[*it]->area_to;

    //         if((last_area_1 == current_area_1) | (last_area_1 == current_area_2)){
    //             common_area = last_area_1;
    //         }
    //         if((last_area_2 == current_area_1) | (last_area_2 == current_area_2)){
    //             common_area = last_area_2;
    //         }
    //         if(common_area==0){
    //             printf("CANNOT find the common area!!!\n");//一般不会出现这种情况。
    //             return;
    //         }
    //         Eigen::Vector3d center_position = graph.areas_[common_area]->center_position;

    //         GridMat grid_mat_ = graph.areas_[common_area]->grid_mat_;

    //         Eigen::Vector3d pi = graph.passages_[last]->center_position;
    //         Eigen::Vector3d pj = graph.passages_[*it]->center_position;
    //         int x_i = (pi[0] - center_position[0])/grid_mat_.resolution + grid_mat_.origin_grid_x + grid_mat_.offset;
    //         int y_i = (pi[1] - center_position[1])/grid_mat_.resolution + grid_mat_.origin_grid_y + grid_mat_.offset;
    //         int x_j = (pj[0] - center_position[0])/grid_mat_.resolution + grid_mat_.origin_grid_x + grid_mat_.offset;
    //         int y_j = (pj[1] - center_position[1])/grid_mat_.resolution + grid_mat_.origin_grid_y + grid_mat_.offset;
    //         cv::Point2i point_i(x_i,y_i);
    //         cv::Point2i point_j(x_j,y_j);
    //         // double res_dis;
    //         vector<int> dis_result;
	//         std::vector<std::vector<int>> sites;
    //         for (int col = 0; col < grid_mat_.grid_mat.cols; col++) {
	// 	        std::vector<int> rows;
	// 	        for (int row = 0; row < grid_mat_.grid_mat.rows; row++) {
	// 		        int color = grid_mat_.grid_mat.at<uchar>(row, col);
	// 		        rows.push_back(color == 255 ? 0 : 1);//白色的点是障碍点？？？
	// 	        }
	// 	        sites.push_back(rows);
	//         }
    //         AStarCalc calc = AStarCalc();
    //         calc.InitSites(sites);
    //         CalcPt startpt = CalcPt(point_i);
	//         CalcPt endpt = CalcPt(point_j);

    //         gettimeofday(&start_time_test, NULL);

	//         vector<CalcPt* > reslist = calc.GetPath(startpt, endpt, dis_result);

    //         gettimeofday(&stop_time_test, NULL);

    //         elapsed_us_test += (stop_time_test.tv_sec - start_time_test.tv_sec)*1000000 + (stop_time_test.tv_usec - start_time_test.tv_usec);

    //         last = *it;
    //         printf("%d...", count);
    //         count++;
    //     }
    //     printf("\nThe A* duration in OSM-AG: %ld us.\n", elapsed_us_test);
    // }
}

/**
 * @brief just compare to 2d Grid map using A*
 * @param graph which the file parse to
 **/
void PlanInGridMap(AreaGraph& graph, PassageId start_id, PassageId end_id, cv::Mat& grid_map, double resolution, bool if_show){
    //built gird map for one layer. 这里暂时不考虑level，不对多层做处理
    //注意只能对底层叶节点进行！！！
    cv::Mat gridmap_;
    cv::cvtColor(grid_map,gridmap_,cv::COLOR_BGR2GRAY);

    //First we need to judge if the start and end points exist.
    if(graph.passages_.find(start_id) == graph.passages_.end()){
        printf("ERROR: The start point id is not in this graph!!!");
        return;
    }
    if(graph.passages_.find(end_id) == graph.passages_.end()){
        printf("ERROR: The end point id is not in this graph!!!");
        return;
    }
    Eigen::Vector3d pos_s, pos_e;
    pos_s = graph.passages_[start_id]->center_position;
    pos_e = graph.passages_[end_id]->center_position;
    cv::Point2i pt_s, pt_e;
    pt_s = XYZ2Grid(pos_s);
    pt_e = XYZ2Grid(pos_e);

    cv::Mat srccpy = gridmap_.clone();

    double res_distance = 0.0;
    std::vector<Eigen::Vector3d> res_xyz;
    std::vector<cv::Point2i> resPoints;//注意这里是倒序的点，终点到起点。
    double dis_result;
	std::vector<std::vector<int>> sites;

    for (int col = 0; col < gridmap_.cols; col++) {
		std::vector<int> rows;
		for (int row = 0; row < gridmap_.rows; row++) {
			int color = gridmap_.at<uchar>(row, col);
			rows.push_back(color == 0 ? 1 : 0); // if white, = 0
		}
		sites.push_back(rows);
	}
    AStarCalc calc = AStarCalc();
    calc.InitSites(sites);
    CalcPt startpt = CalcPt(pt_s);
	CalcPt endpt = CalcPt(pt_e);
	vector<CalcPt* > reslist = calc.findPath(startpt, endpt, dis_result);

	for (auto p : reslist) {
		resPoints.push_back(p->pt);//注意这里是倒序的点，终点到起点。
        // cv::circle(srccpy, p->pt, 1, cv::Scalar(0,0,0));
	}
    //test the performance of a* in grid map
    if(resPoints.size()>0){
        reverse(resPoints.begin(), resPoints.end());
        if(if_show){
            res_xyz.push_back(Grid2XYZ_vis(resPoints[0]));

            for(std::size_t j=0; j<resPoints.size()-1; j++){
                int k = j+1;
                res_xyz.push_back(Grid2XYZ_vis(resPoints[k]));
            }
            PlotPath(res_xyz, grid_map, 0.1, false);
        }
        res_distance = dis_result;
        double dist_path = ComputPathDistance(res_xyz);
        printf("The path distance using grid_map: %f m; the appro dist: %f m.\n", dist_path, res_distance);
             
    }else{
        printf("ERR: CANNOT ARRIVE!!!\n");
        res_distance = std::numeric_limits<double>::max();
    }
    cv::imwrite("/home/agilex03/agilex_ws/src/area_graph_data_parser/data/show_path_compare.png", grid_map);

}

/**
 * @brief This function parses .osm(xml format) file to our area graph.
 * @param graph which the file parse to
 * 
 * please attention!!!!当前版本的osm要求把area放在passage的前面？？？需要保证所有的areaid已经出现了。因为在parse的阶段有查询graph.areas_[from]->hasParent()
 * 但是这一部分可以放在traverse当中进行？？？TODO!!!!
 **/
bool Parsing_Osm2AreaGraph(AreaGraph& graph, const char* file_path){

    bool success_parse = false;

    /*read and load .osm file using the path*/
    XMLDocument doc;
    std::cout << "The loading file name is " << file_path << std::endl;
    XMLError eResult = doc.LoadFile(file_path);
    if(eResult != XML_SUCCESS){
        printf("Cannot load the OSMAG file!!!\n");
        return success_parse;
    }else{
        printf("load OSM file SUCCESSFULLY!\n");
        success_parse = true;
    }
    XMLNode* osm = doc.FirstChildElement("osm");

    // for each xml element child in node :
    //   check if it is one that we 
    //   ELSE:
    //   put the xml text of that node in the string "xml_leftovers"
    std::vector<XMLElement*> xml_left_elements;//like relations

    //Please attention : FirstChildElement("node") or FirstChildElement("way") will not find the previous siblingElement 所以要选第一个出现的， 需要改进 还要查找之前的 
    for(XMLElement* xml_node = osm-> FirstChildElement(); xml_node!=NULL ; xml_node = xml_node -> NextSiblingElement()){
        // load the node as 
        // <node id='-231376' action='modify' visible='true' lat='31.1798369153' lon='121.58976670771' />
        if(std::string(xml_node->Value())== "node"){
            NodeId node_id = atol(xml_node->Attribute("id")); // id='-231376'
            NodeAttributes attrs;
            attrs.geo_position.latitude = atof(xml_node->Attribute("lat")); // lat
            attrs.geo_position.longtitude = atof(xml_node->Attribute("lon")); // lon
            attrs.action = std::string(xml_node->Attribute("action")); // action
            attrs.visible = std::string(xml_node->Attribute("visible")) == "true" ? true : false; // visible
            /*we should confirm origin node is read at first!!!!!!*/
            if(!graph.initial && std::string(xml_node->Attribute("root")) == "true"){
                attrs.geo_position.altitude = atof(xml_node->Attribute("alt"));
                Eigen::Vector3d rot = {atof(xml_node->Attribute("qx")),atof(xml_node->Attribute("qy")),atof(xml_node->Attribute("qz"))};
                OriginNode::Ptr origin_ptr = std::make_unique<OriginNode>(node_id, rot, attrs.clone());
                graph.initial = true;
                graph.origin_ = std::make_pair(node_id, std::move(origin_ptr));
                //TODO: 现在不能把originnode加到Nodes里面，或者不要作为originnode 再加入一次
                printf("Checked if we have read origin node: %d\n", true);
                // continue;
            }
            if(graph.initial){
                GeoCoordinate init = graph.origin_.second->getAttributesPtr()->geo_position;
                attrs.position = CoordinateTransform(init, attrs.geo_position);
                // Node node(node_id, attrs.clone());
                Node::Ptr node_ptr = std::make_unique<Node>(node_id, attrs.clone());
                // printf("nodes:%ld\n", node_ptr->id);
                graph.AddNodeVertex(std::move(node_ptr));
                graph.min_node_id = std::min(graph.min_node_id, node_id); // not used
                graph.max_node_id = std::max(graph.max_node_id, node_id); // not used
            }
        }

        else if(std::string(xml_node->Value())== "way"){
            //先由areatype判断是area还是passage  <tag k='osmAG:type' v='passage' />
            WayAttributes way_attrs;
            std::map<std::string, std::string> tags_;
            std::vector<NodeId> nodes_inorder_;

            uint64_t way_id = atol(xml_node->Attribute("id"));

            way_attrs.action = std::string(xml_node->Attribute("action"));
            way_attrs.visible = std::string(xml_node->Attribute("visible")) == "true" ?  true: false;

            for(XMLElement* way_tags = xml_node -> FirstChildElement(); way_tags!= NULL; way_tags = way_tags -> NextSiblingElement()){
                // At first, save all tags and ref nodes of the way and then check
                if(std::string(way_tags->Value())=="tag"){
                    std::string key_(way_tags->Attribute("k"));
                    std::string value_(way_tags->Attribute("v"));
                    tags_[key_] = value_;
                }else if(std::string(way_tags->Value())=="nd"){
                    //对于area来说，并不一定node全部读取完了，所以nodeptr可能还有点问题，可以用nodeid
                    //而且还要考虑如果nodeid产生了变化的话 因为area是有顺序的，所以读取的时候需要注意
                    nodes_inorder_.emplace_back(atol(way_tags->Attribute("ref")));
                }
            }

            if(tags_["osmAG:type"]=="area"){
                std::string areatype = tags_["osmAG:areaType"];

                AreaId parent_id;
                bool has_parent = false; 
                if(tags_.find("osmAG:parent") != tags_.end()){
                    has_parent = true;
                    parent_id = stol(tags_["osmAG:parent"]); // str to long
                    tags_.erase("osmAG:parent");
                }
                tags_.erase("osmAG:areaType"); // what is the difference between room and struture??
                tags_.erase("osmAG:type"); //erase the explicit tags, the left are semantic tags like "name" etc.

                way_attrs.tags = tags_;
                // printf("area left tags size:%d\n", tags_.size());
                
                // Area area(way_id, way_attrs.clone(),areatype);
                Area::Ptr area_ptr = std::make_unique<Area>(way_id, way_attrs.clone(), areatype);

                // area is a circle, the first node = last node
                if(nodes_inorder_.back() != nodes_inorder_.front()){ 
                    printf("This is not an area since the first node id != last node! Area id is:%ld", way_id);
                    success_parse = false;
                    return success_parse;
                }

                //we need check the order of area nodes(points)
                assert(nodes_inorder_.back() == nodes_inorder_.front());
                area_ptr->nodes_inorder_ = nodes_inorder_;

                if(has_parent){
                    area_ptr->has_parent_ = true;
                    area_ptr->parent_ = parent_id;
                    graph.area_trees[parent_id].insert(way_id);
                }
                // printf("if area has parent:%d\n", area_ptr->has_parent_);
                graph.AddArea(std::move(area_ptr));
            }
            else if(tags_["osmAG:type"]=="passage"){
                PassageNodes nodes_id;
                if(nodes_inorder_.size()!=2){
                    printf("This is not a passage, has more than 2 nodes! Way id is:%ld", way_id);
                    success_parse = false;
                    return success_parse;
                }
                assert(nodes_inorder_.size()==2);
                
                nodes_id.source = nodes_inorder_[0];
                nodes_id.target = nodes_inorder_[1];

                AreaId from = stol(tags_["osmAG:from"]);
                AreaId to = stol(tags_["osmAG:to"]);//check the node if is exist eg. wayid=0;

                if(from < 0 && to < 0){//测试阶段有不正确的area的id！！！！！！

                    // check from area exist.
                    if(graph.areas_.count(from) == 0){
                        printf("This areaID which passage FROM is wrong!! way id is:%ld, from id is: %ld. ", way_id, from);
                        success_parse = false;
                        return success_parse;
                    }
                    // from area has parent area
                    if(graph.areas_[from]->hasParent()){
                        AreaId parent_id_from = graph.areas_[from]->parent_;
                        graph.passage_trees[parent_id_from].insert(way_id);
                    }
                    // check to area exist.
                    if(graph.areas_.count(to) == 0){
                        printf("This areaID which passage TO is wrong!! way id is:%ld, from id is: %ld. ", way_id, to);
                        success_parse = false;
                        return success_parse;
                    }
                    // to area has parent area
                    if(graph.areas_[to]->hasParent()){
                        AreaId parent_id_to = graph.areas_[to]->parent_;
                        graph.passage_trees[parent_id_to].insert(way_id);
                    }
                }

                tags_.erase("osmAG:from");
                tags_.erase("osmAG:to");
                tags_.erase("osmAG:type");//erase the explicit tags

                // printf("passage left tags size:%d\n", tags_.size());

                way_attrs.tags = tags_;

                Passage::Ptr passage_ptr = std::make_unique<Passage>(way_id, nodes_id, way_attrs.clone());

                passage_ptr->area_from = from;
                passage_ptr->area_to = to;

                // if(!passage_ptr->getAttributesPtr()->tags.empty()){
                //     printf("passage other tags size:%d\n", passage_ptr-> info ->tags.size());
                // }

                graph.AddPassage(std::move(passage_ptr));
            } 
        }

        else{
            xml_left_elements.push_back(xml_node);
        }
    }
    return success_parse;
}


void Save_AreaGraph2Osm(const AreaGraph& graph, const char* file_path){
    XMLDocument doc;
    /*add a declartion for xml* version="1.0" encoding=UTF-8*/
    XMLDeclaration* declar = doc.NewDeclaration();
    doc.InsertFirstChild(declar);
    /*creat root node*/
    XMLElement* root = doc.NewElement("osm");
    root->SetAttribute("version","0.6");
    root->SetAttribute("generator","AreaGraph");
    doc.InsertEndChild(root);
    
    for(auto it = graph.nodes_.begin(); it!= graph.nodes_.end(); it++){
        XMLElement* xml_node = doc.NewElement("node");
        xml_node->SetAttribute("id", it->first);
        auto attr = it->second->getAttributesPtr();
        xml_node->SetAttribute("action", attr->action.c_str());
        const char * vis = attr->visible ? "true": "false";
        xml_node->SetAttribute("visible", vis);
        xml_node->SetAttribute("lat", attr->geo_position.latitude);
        xml_node->SetAttribute("lon", attr->geo_position.longtitude);

        /*test the xyz transform*/
        xml_node->SetAttribute("x", attr->position[0]);
        xml_node->SetAttribute("y", attr->position[1]);
        
        // printf("node ID = %ld\n", it->first);
        // if(!it->second->passage_belongto_.empty()){
        //     printf("belong passage%ld\n",*(it->second->passage_belongto_.begin()));
        // }

        // if(!it->second->area_belongto_.empty()){
        //     printf("belong area%ld\n",*(it->second->area_belongto_.begin()));
        // }


        root->InsertEndChild(xml_node);
    }
    
    for(auto it = graph.areas_.begin(); it!= graph.areas_.end(); it++){
        XMLElement* xml_node = doc.NewElement("way");
        
        xml_node->SetAttribute("id", it->first);
        auto attr = it->second->getAttributesPtr();
        xml_node->SetAttribute("action", attr->action.c_str());
        const char * vis = attr->visible ? "true": "false";
        xml_node->SetAttribute("visible", vis);

        for(auto ref_it = it->second->nodes_inorder_.begin(); ref_it != it->second->nodes_inorder_.end(); ref_it++){
            XMLElement* xml_ref = doc.NewElement("nd");
            xml_ref->SetAttribute("ref", *ref_it);/*attention int inversion!!!*/
            xml_node->InsertEndChild(xml_ref);
        }
        XMLElement* xml_tag = doc.NewElement("tag");
        xml_tag->SetAttribute("k", "osmAG:type");
        xml_tag->SetAttribute("v", "area");
        xml_node->InsertEndChild(xml_tag);
        xml_tag = doc.NewElement("tag");
        xml_tag->SetAttribute("k", "osmAG:areaType");
        xml_tag->SetAttribute("v", it->second->type.c_str());
        xml_node->InsertEndChild(xml_tag);
        if(it->second->has_parent_){
            xml_tag = doc.NewElement("tag");
            xml_tag->SetAttribute("k", "osmAG:parent");
            xml_tag->SetAttribute("v", it->second->parent_);
            xml_node->InsertEndChild(xml_tag);
        }
        for(auto tag_left_it = attr->tags.begin(); tag_left_it != attr->tags.end(); tag_left_it++){
            xml_tag = doc.NewElement("tag");
            xml_tag->SetAttribute("k", (tag_left_it->first).c_str());
            xml_tag->SetAttribute("v", (tag_left_it->second).c_str());
            xml_node->InsertEndChild(xml_tag);
        }
        root->InsertEndChild(xml_node);
    }

    for(auto it = graph.passages_.begin(); it!= graph.passages_.end(); it++){
        XMLElement* xml_node = doc.NewElement("way");
        
        xml_node->SetAttribute("id", it->first);
        auto attr = it->second->getAttributesPtr();
        xml_node->SetAttribute("action", attr->action.c_str());
        const char * vis = attr->visible ? "true": "false";
        xml_node->SetAttribute("visible", vis);

        
        XMLElement* xml_ref = doc.NewElement("nd");
        xml_ref->SetAttribute("ref", it->second->passage_nodes.source);
        xml_node->InsertEndChild(xml_ref);

        xml_ref = doc.NewElement("nd");
        xml_ref->SetAttribute("ref", it->second->passage_nodes.target);
        xml_node->InsertEndChild(xml_ref);

        XMLElement* xml_tag = doc.NewElement("tag");
        xml_tag->SetAttribute("k", "osmAG:type");
        xml_tag->SetAttribute("v", "passage");
        xml_node->InsertEndChild(xml_tag);
        xml_tag = doc.NewElement("tag");
        xml_tag->SetAttribute("k", "osmAG:from");
        xml_tag->SetAttribute("v", it->second->area_from);
        xml_node->InsertEndChild(xml_tag);
        xml_tag = doc.NewElement("tag");
        xml_tag->SetAttribute("k", "osmAG:to");
        xml_tag->SetAttribute("v", it->second->area_to);
        xml_node->InsertEndChild(xml_tag);

        for(auto tag_left_it = attr->tags.begin(); tag_left_it != attr->tags.end(); tag_left_it++){
            xml_tag = doc.NewElement("tag");
            xml_tag->SetAttribute("k", (tag_left_it->first).c_str());
            xml_tag->SetAttribute("v", (tag_left_it->second).c_str());
            xml_node->InsertEndChild(xml_tag);
        }
        root->InsertEndChild(xml_node);
    }

    doc.SaveFile(file_path);

}



/**
 * ROS1 -> ROS2 Change:
 * 将 ros::init 和 ros::NodeHandle 替换为 rclcpp::init 和 rclcpp::Node
 * 将 ros::Publisher 替换为 rclcpp::Publisher
 * 更新消息的头文件引用和命名空间
 * 修改循环中使用的ROS1特有的 ros::Rate 和 ros::ok 方法
 * 更新时间和和时间戳获取的方式
 **/

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("areaGraphHandlerNode");

    AreaGraph graph;
    bool multi_floor = true;
    std::vector<Eigen::Vector3d> path_result;

    // Publishers
    auto mapLinePub = node->create_publisher<visualization_msgs::msg::Marker>("areaGraphMapLine", 100);
    auto mapLinesPub = node->create_publisher<visualization_msgs::msg::Marker>("areasGraphMapLine", 100);
    auto passageLinesPub = node->create_publisher<visualization_msgs::msg::Marker>("areasGraphPassageLine", 100);
    auto pubMapPC = node->create_publisher<sensor_msgs::msg::PointCloud>("/mapPC_AG", 10);
    auto pubAGindex = node->create_publisher<area_graph_data_parser::msg::AGindex>("/AGindex", 10);
    auto path_pub = node->create_publisher<nav_msgs::msg::Path>("global_path", 100);

    if (multi_floor) {
        Parsing_Osm2AreaGraph(graph, "/home/agilex03/agilex_ws/src/area_graph_data_parser/data/fix_id/shanghaitech_d2.osm");
        TraverseArea(graph);
        TraversePassage(graph);
        cv::Mat img(cv::Size(IMAGE_W, IMAGE_H), CV_8UC3, cv::Scalar(255, 255, 255));
        PlotNodePoints(graph, img);
        PlotAreas(graph, img);
        PlotPassages(graph, img);

        cv::Mat gridmap_1(cv::Size(IMAGE_W, IMAGE_H), CV_8UC1, cv::Scalar(125));
        cv::Mat gridmap_2(cv::Size(IMAGE_W, IMAGE_H), CV_8UC1, cv::Scalar(125));
        PlotAreasInGrid(graph, gridmap_1, gridmap_2, 0.1);

        if (gridmap_1.type() == CV_8UC1) {
            cv::cvtColor(gridmap_1, gridmap_1, cv::COLOR_GRAY2BGR);
            cv::cvtColor(gridmap_2, gridmap_2, cv::COLOR_GRAY2BGR);
        }

        cv::Mat grayImage1, grayImage2;
        cv::cvtColor(gridmap_1, grayImage1, cv::COLOR_BGR2GRAY);
        cv::flip(grayImage1, grayImage1, 0);
        cv::imwrite("/home/agilex03/agilex_ws/src/area_graph_data_parser/data/show_grid1.pgm", grayImage1);
        cv::cvtColor(gridmap_2, grayImage2, cv::COLOR_BGR2GRAY);
        cv::flip(grayImage2, grayImage2, 0);
        cv::imwrite("/home/agilex03/agilex_ws/src/area_graph_data_parser/data/show_grid2.pgm", grayImage2);

        PlanInOSM(graph, -125822, -125857, path_result);
        PlotPath(path_result, gridmap_1, 0.1, true);
        cv::imwrite("/home/agilex03/agilex_ws/src/area_graph_data_parser/data/show_osmAG_path1.png", gridmap_1);
        cv::imwrite("/home/agilex03/agilex_ws/src/area_graph_data_parser/data/show_osmAG_path2.png", gridmap_2);
    }

    std::vector<visualization_msgs::msg::Marker> vAreas;
    visualization_msgs::msg::Marker mapLinesMarkers;
    mapLinesMarkers.header.frame_id = "AGmap";
    mapLinesMarkers.type = visualization_msgs::msg::Marker::LINE_STRIP;
    mapLinesMarkers.scale.x = 0.1;
    mapLinesMarkers.color.g = 1.0;
    mapLinesMarkers.color.a = 0.7;

    visualization_msgs::msg::Marker passageLinesMarkers;
    passageLinesMarkers.header.frame_id = "AGmap";
    passageLinesMarkers.type = visualization_msgs::msg::Marker::LINE_LIST;
    passageLinesMarkers.scale.x = 0.2;
    passageLinesMarkers.color.r = 1.0;
    passageLinesMarkers.color.a = 0.7;

    sensor_msgs::msg::PointCloud mapPC;
    mapPC.header.frame_id = "/map";
    mapPC.header.stamp = node->now();

    std::map<AreaId, int> areaID_mappcIndex;

    std::cout << "num of passage = " << graph.passages_.size() << std::endl;
    std::cout << "num of node = " << graph.nodes_.size() << std::endl;
    std::cout << "num of areas = " << graph.areas_.size() << std::endl;

    sensor_msgs::msg::ChannelFloat32 channel;
    channel.name = "intensity";
    int indexi = 0;
    area_graph_data_parser::msg::AGindex AG_index;
    int total_index = 0;

    nav_msgs::msg::Path lcqpath;
    lcqpath.header.stamp = node->now();
    lcqpath.header.frame_id = "AGmap";

    // TODO 发现新大陆：这里与navigation导航信息有关
    for (auto& path_node : path_result) {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = path_node[0];
        pose.pose.position.y = path_node[1];
        pose.pose.position.z = path_node[2] * 8;
        lcqpath.poses.push_back(pose);
    }
    path_pub->publish(lcqpath);

    for (auto it = graph.areas_.begin(); it != graph.areas_.end(); it++) {
        if (it->second->type == "structure") {
            continue;
        }
        double area_level = std::stod(it->second->attributes_->tags["level"]);
        visualization_msgs::msg::Marker mapLineMarkers;
        mapLineMarkers.header.frame_id = "AGmap";
        mapLineMarkers.type = visualization_msgs::msg::Marker::LINE_STRIP;
        mapLineMarkers.scale.x = 0.15;

        if (area_level == 1) {
            mapLineMarkers.color.b = 1.0;
        } else {
            mapLineMarkers.color.g = 1.0;
        }
        mapLineMarkers.color.a = 0.7;
        mapLineMarkers.id = indexi;

        int indexj = 0;
        area_graph_data_parser::msg::AreaIndex area_Index;
        for (auto itt = it->second->nodes_inorder_.begin(); itt != it->second->nodes_inorder_.end(); itt++) {
            geometry_msgs::msg::Point p;
            p.x = graph.nodes_[*itt]->attributes_->position(0);
            p.y = graph.nodes_[*itt]->attributes_->position(1);
            p.z = area_level * 8;
            mapLineMarkers.points.push_back(p);
            mapLinesMarkers.points.push_back(p);

            geometry_msgs::msg::Point32 point;
            point.x = graph.nodes_[*itt]->attributes_->position(0);
            point.y = graph.nodes_[*itt]->attributes_->position(1);
            point.z = area_level * 8;

            mapPC.points.push_back(point);
            if (indexj == 0) {
                channel.values.push_back(0.0);
                area_Index.start = mapPC.points.size() - 1;
                areaID_mappcIndex.insert(std::make_pair(abs(it->first), mapPC.points.size() - 1));
            } else if (indexj == (it->second->nodes_inorder_.size() - 1)) {
                channel.values.push_back(2.0);
                area_Index.end = mapPC.points.size() - 1;
            } else {
                channel.values.push_back(1.0);
            }
            total_index++;
            for (auto it_pass = graph.passages_.begin(); it_pass != graph.passages_.end(); it_pass++) {
                auto idx1 = it_pass->second->passage_nodes.source;
                auto idx2 = it_pass->second->passage_nodes.target;
                if (idx1 == *itt || idx2 == *itt) {
                    area_Index.passage.push_back(mapPC.points.size() - 1);
                    area_Index.passage_id.push_back(it_pass->first);
                    area_Index.passage2start.push_back(it_pass->first);
                    channel.values[channel.values.size() - 1] += 3.0;
                }
            }
            indexj++;
        }
        vAreas.push_back(mapLineMarkers);
        AG_index.area_index.push_back(area_Index);
        indexi++;
    }

    for (auto it_pass = graph.passages_.begin(); it_pass != graph.passages_.end(); it_pass++) {
        auto passage_level = std::stod(it_pass->second->info->tags["level"]);
        auto idx1 = it_pass->second->passage_nodes.source;
        auto idx2 = it_pass->second->passage_nodes.target;
        geometry_msgs::msg::Point p;
        p.x = graph.nodes_.find(idx1)->second->attributes_->position(0);
        p.y = graph.nodes_.find(idx1)->second->attributes_->position(1);
        p.z = passage_level * 8;
        geometry_msgs::msg::Point p_;
        p_.x = graph.nodes_.find(idx2)->second->attributes_->position(0);
        p_.y = graph.nodes_.find(idx2)->second->attributes_->position(1);
        p_.z = passage_level * 8;
        passageLinesMarkers.points.push_back(p);
        passageLinesMarkers.points.push_back(p_);
    }
    mapPC.channels.push_back(channel);

    for (auto it = AG_index.area_index.begin(); it != AG_index.area_index.end(); it++) {
        for (auto i = 0; i != it->passage_id.size(); i++) {
            for (auto it_ = AG_index.area_index.begin(); it_ != AG_index.area_index.end(); it_++) {
                if (it == it_) {
                    continue;
                }
                for (auto pass_it_ = it_->passage_id.begin(); pass_it_ != it_->passage_id.end(); pass_it_++) {
                    if (it->passage_id[i] == *pass_it_) {
                        it->passage2start[i] = it_->start;
                    }
                }
            }
        }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10000));
    passageLinesPub->publish(passageLinesMarkers);

    for (int i = 0; i < vAreas.size(); i++) {
        mapLinePub->publish(vAreas[i]);
    }
    rclcpp::Rate rate(1);
    std::cout << "publish end ___________________" << std::endl;

    while (rclcpp::ok()) {
        for (int i = 0; i < vAreas.size(); i++) {
            mapLinePub->publish(vAreas[i]);
            mapLinesPub->publish(mapLinesMarkers);
            passageLinesPub->publish(passageLinesMarkers);
            pubMapPC->publish(mapPC);
            rate.sleep();
        }
        path_pub->publish(lcqpath);
    }

    rclcpp::shutdown();
    return 0;
}