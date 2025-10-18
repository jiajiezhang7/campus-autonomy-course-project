#ifndef _VISUALIZATION_H_
#define _VISUALIZATION_H_
#include "pathgraph.h"
#include<opencv2/opencv.hpp>
#include<opencv2/core/core.hpp>
#include<opencv2/highgui/highgui.hpp>
#include<opencv2/imgproc/imgproc.hpp>

using namespace osm_ag;

#define IMAGE_W 2000
#define IMAGE_H 1200

/**
*@brief Plot all nodes(points) in an image to check if the coordinate is correct.
*@param resolution The default is 0.1, is meter per pixel (m/pixel)
*/
void PlotNodePoints(AreaGraph& graph, cv::Mat& image, double resolution = 0.1){
    // image的尺寸宏定义，需要用来算分辨率,需要根据规模进行缩放 TODO
    for(auto node_it = graph.nodes_.begin(); node_it!=graph.nodes_.end(); node_it++){
        int x = node_it->second->attributes_->position[0]/resolution + 9 * IMAGE_W/10;
        int y = node_it->second->attributes_->position[1]/resolution + IMAGE_H/4;
        cv::Point2i points_2d(x,y);
        cv::circle(image, points_2d, 2, cv::Scalar(255,0,0)); // blue
    }
    cv::imwrite("/home/lichq/lichq_ws/osmag_nav/src/osmag/data_parse/data/show_osmAG_nodes.png",image);
}

void PlotAreas(AreaGraph& graph, cv::Mat& image, double resolution = 0.1){
    for(auto area_it = graph.areas_.begin(); area_it!=graph.areas_.end(); area_it++){
        cv::Point2i point_last;
        bool init = false;
        for(auto node_id : area_it->second->nodes_inorder_){
            int x = graph.nodes_[node_id]->attributes_->position[0]/resolution + 9 * IMAGE_W/10;
            int y = graph.nodes_[node_id]->attributes_->position[1]/resolution + IMAGE_H/4;
            cv::Point2i point(x,y);
            if(init){
                if(area_it->second->attributes_->tags["level"] == "1"){ //level 1 is green
                    cv::line(image, point_last, point, cv::Scalar(0,255,0)); // green
                }
                else{
                    cv::line(image, point_last, point, cv::Scalar(255, 191, 0)); // orange
                }
            }
            else{
                init = true; 
            }
            point_last = point;
        }
        // show the center of the area
        // AreaId area_id = area_it->first;
        // ComputeCenter_Area(graph, area_id);
        // int cenx = graph.areas_[area_id]->center_position[0]/resolution + 9 * IMAGE_W/10;
        // int ceny = graph.areas_[area_id]->center_position[1]/resolution + IMAGE_H/4;
        // cv::Point2i center(cenx,ceny) ;
        // cv::circle(image, center, 2, cv::Scalar(255,0,0)); // blue
    }
    cv::imwrite("/home/lichq/lichq_ws/osmag_nav/src/osmag/data_parse/data/show_osmAG_areas.png",image);
}

void PlotPassages(AreaGraph& graph, cv::Mat& image, double resolution = 0.1){
    for(auto passage_it = graph.passages_.begin(); passage_it != graph.passages_.end(); passage_it++){
        auto source_id = passage_it->second->passage_nodes.source;
        auto target_id = passage_it->second->passage_nodes.target;
        int x_s = graph.nodes_[source_id]->attributes_->position[0]/resolution + 9 * IMAGE_W/10;
        int y_s = graph.nodes_[source_id]->attributes_->position[1]/resolution + IMAGE_H/4;
        cv::Point2i points_s(x_s,y_s);

        int x_t = graph.nodes_[target_id]->attributes_->position[0]/resolution + 9 * IMAGE_W/10;
        int y_t = graph.nodes_[target_id]->attributes_->position[1]/resolution + IMAGE_H/4;
        cv::Point2i points_t(x_t,y_t);

        cv::line(image, points_s, points_t, cv::Scalar(0,0,255), 1.5); // red
    }
    cv::imwrite("/home/lichq/lichq_ws/osmag_nav/src/osmag/data_parse/data/show_osmAG_passages.png",image);
}


void PlotPath(std::vector<Eigen::Vector3d> path, cv::Mat& image, double resolution = 0.1, bool areapath = true){
    cv::Point2i points_2d_last;
    int i = 0;
    for(auto pt:path){
        int x = pt[0]/resolution + 9 * IMAGE_W/10;
        int y = pt[1]/resolution + IMAGE_H/4;
        cv::Point2i points_2d(x,y);
        if(i>0){
            // cv::line(image, points_2d_last, points_2d, cv::Scalar(0,0,0));
            if(areapath){cv::line(image, points_2d_last, points_2d, cv::Scalar(0,255,0),2);} // green
            else{cv::line(image, points_2d_last, points_2d, cv::Scalar(255,0,0),2);} // blue
        }else{
            // cv::circle(image, points_2d, 3, cv::Scalar(100,100,50));
        }
        points_2d_last = points_2d;
        i++;
    }
}


void PlotAreaInGrid(AreaGraph& graph, cv::Mat& image, AreaId id, double resolution = 0.1){
    std::vector<std::vector<cv::Point2i>> contour_pts(1,std::vector<cv::Point2i> ());
    cv::Point2i points_2d_last;
    int i = 0;
    // draw the contours
    for(auto node_id : graph.areas_[id]->nodes_inorder_){
        int x = graph.nodes_[node_id]->attributes_->position[0]/resolution + 9 * IMAGE_W/10;
        int y = graph.nodes_[node_id]->attributes_->position[1]/resolution + IMAGE_H/4;
        cv::Point2i points_2d(x,y);
        if(i>0){
            contour_pts[0].push_back(points_2d);
            cv::line(image, points_2d_last, points_2d, cv::Scalar(0,0,0));
        }
        points_2d_last = points_2d;
        i++;
    }
    // draw the white region as free area
    cv::drawContours(image,contour_pts,-1,cv::Scalar(255,255,255),cv::FILLED);//空闲区域是白色的

    // draw area contours boundary
    i=0;
    NodeId node_id_last;
    for(auto node_id : graph.areas_[id]->nodes_inorder_){
        int x = graph.nodes_[node_id]->attributes_->position[0]/resolution + 9 * IMAGE_W/10;
        int y = graph.nodes_[node_id]->attributes_->position[1]/resolution + IMAGE_H/4;
        cv::Point2i points_2d(x,y);
        if(i>0){
            std::pair<NodeId,NodeId> p(node_id,node_id_last);
            std::pair<NodeId,NodeId> p_i(node_id_last,node_id);
            if( !graph.areas_[id]->passage_nodes.count(p) && !graph.areas_[id]->passage_nodes.count(p_i)){ // not passage
                cv::line(image, points_2d_last, points_2d, cv::Scalar(0), 1);
            }
        }
        points_2d_last = points_2d;  // update point
        node_id_last = node_id;  // update nodeid
        i++;
    }
    // cv::imshow("1", image);
    // cv::waitKey(0);
}

void PlotHighAreaInGrid(AreaGraph& graph, cv::Mat& image, AreaId id, double resolution = 0.1){
    std::vector<std::vector<cv::Point2i>> contour_pts(1,std::vector<cv::Point2i> ());
    cv::Point2i points_2d_last;
    int i = 0;
    NodeId node_id_last;
    for(auto node_id : graph.areas_[id]->nodes_inorder_){
        int x = graph.nodes_[node_id]->attributes_->position[0]/resolution + 9 * IMAGE_W/10;
        int y = graph.nodes_[node_id]->attributes_->position[1]/resolution + IMAGE_H/4;
        cv::Point2i points_2d(x,y);
        if(i>0){
            std::pair<NodeId,NodeId> p(node_id,node_id_last);
            std::pair<NodeId,NodeId> p_i(node_id_last,node_id);
            if(!graph.areas_[id]->passage_nodes.count(p) && !graph.areas_[id]->passage_nodes.count(p_i)){ //not belong the passage
                cv::line(image, points_2d_last, points_2d, cv::Scalar(0), 1);
            }
        }
        points_2d_last = points_2d;
        node_id_last = node_id;
        i++;
    }
}

void PlotAreasInGrid(AreaGraph& graph, cv::Mat& image1, cv::Mat& image2, double resolution = 0.1){

    for(auto area_it = graph.areas_.begin(); area_it!=graph.areas_.end(); area_it++){
        if(area_it->second->attributes_->tags["level"] == "1" ){
            if(area_it->second->has_parent_){//前提：在pathgraph那里进行叶子的判断！！！需要改进
                PlotAreaInGrid(graph, image1, area_it->first, resolution);
            }
            else{
                PlotHighAreaInGrid(graph, image1, area_it->first, resolution);
            }
        }
        else{
            if(area_it->second->has_parent_){//前提：在pathgraph那里进行叶子的判断！！！需要改进
                PlotAreaInGrid(graph, image2, area_it->first, resolution);
            }
            else{
                PlotHighAreaInGrid(graph, image2, area_it->first, resolution);
            }
        }
    }
}

void PlotAreasInGrid(AreaGraph& graph, cv::Mat& image, double resolution = 0.1){

    for(auto area_it = graph.areas_.begin(); area_it!=graph.areas_.end(); area_it++){
        if(area_it->second->has_parent_){//前提：在pathgraph那里进行叶子的判断！！！需要改进
            PlotAreaInGrid(graph, image, area_it->first, resolution);
        }
        else{
            PlotHighAreaInGrid(graph, image, area_it->first, resolution);
        }
    }
}

cv::Point2i XYZ2Grid(Eigen::Vector3d point, double resolution = 0.1){
    int x_grid = point[0]/resolution + 9 * IMAGE_W/10;
    int y_grid = point[1]/resolution +  IMAGE_H/4;
    cv::Point2i result(x_grid,y_grid);
    return result;
}

Eigen::Vector3d Grid2XYZ_vis(cv::Point pt_grid, double resolution = 0.1){
    Eigen::Vector3d result;
    result[0] = (pt_grid.x - 9 * IMAGE_W/10) * resolution;
    result[1] = (pt_grid.y - IMAGE_H/4) * resolution;
    result[2] = 0;
    return result;
}
#endif