#ifndef _DATALOADSAVE_H_
#define _DATALOADSAVE_H_
#include <tinyxml2.h>
#include "../include/area_grid_map.h"
#include "../include/visualization.h"
#include "../include/WGS84toCartesian.h"

using namespace tinyxml2;
using namespace osm_ag;

double Deg2Rad(double d);

Eigen::Vector3d CoordinateTransform(GeoCoordinate init, GeoCoordinate cur);

double ComputPathDistance(vector<Eigen::Vector3d>& path_pts);

void TraverseArea(AreaGraph& graph);

void TraversePassage(AreaGraph& graph);

void PlanInStructure(AreaGraph& graph, AreaId parent_areaid, PassageId start_id, PassageId end_id);

void PlanInOSM(AreaGraph& graph, PassageId start_id, PassageId end_id, std::vector<Eigen::Vector3d>& path_result);

// void PlanInPathGraph(AreaGraph& graph, PassageId start_id, PassageId end_id, std::vector<std::vector<Eigen::Vector3d>>& path_result);

void PlanInGridMap(AreaGraph& graph, PassageId start_id, PassageId end_id, cv::Mat& grid_map_show, double resolution = 0.1, bool if_show = true);

bool Parsing_Osm2AreaGraph(AreaGraph& graph, const char* file_path = "../data/f1-d(v1).osm");

void Save_AreaGraph2Osm(const AreaGraph& graph, const char* file_path = "../data/fix_id/new.osm");

#endif
