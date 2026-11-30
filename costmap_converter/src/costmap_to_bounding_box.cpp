#include <costmap_converter/costmap_to_bounding_box.h>

#include <algorithm>
#include <limits>

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(costmap_converter::CostmapToBoundingBox, costmap_converter::BaseCostmapToPolygons)

namespace costmap_converter
{

CostmapToBoundingBox::CostmapToBoundingBox() : CostmapToPolygonsDBSMCCH()
{
}

CostmapToBoundingBox::~CostmapToBoundingBox()
{
}

void CostmapToBoundingBox::compute()
{
  std::vector<std::vector<KeyPoint> > clusters;
  dbScan(clusters);

  // Create new polygon container
  PolygonContainerPtr polygons(new std::vector<geometry_msgs::msg::Polygon>());

  // add bbox to polygon container
  for (std::size_t i = 1; i < clusters.size(); ++i)  // skip first cluster, since it is just noise
  {
    polygons->push_back(geometry_msgs::msg::Polygon());
    bbox(clusters[i], polygons->back());
  }

  // add our non-cluster points to the polygon container (as single points)
  if (!clusters.empty())
  {
    for (std::size_t i = 0; i < clusters.front().size(); ++i)
    {
      polygons->push_back(geometry_msgs::msg::Polygon());
      convertPointToPolygon(clusters.front()[i], polygons->back());
    }
  }

  // replace shared polygon container
  updatePolygonContainer(polygons);
}

void CostmapToBoundingBox::bbox(std::vector<KeyPoint>& cluster, geometry_msgs::msg::Polygon& polygon)
{
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = -std::numeric_limits<double>::max();
  double max_y = -std::numeric_limits<double>::max();
  for (const auto& keypoint : cluster)
  {
    min_x = std::min(min_x, keypoint.x);
    min_y = std::min(min_y, keypoint.y);
    max_x = std::max(max_x, keypoint.x);
    max_y = std::max(max_y, keypoint.y);
  }

  polygon.points.resize(4);
  polygon.points[0].x = min_x - costmap_resolution_ / 2;
  polygon.points[0].y = min_y - costmap_resolution_ / 2;

  polygon.points[1].x = min_x - costmap_resolution_ / 2;
  polygon.points[1].y = max_y + costmap_resolution_ / 2;

  polygon.points[2].x = max_x + costmap_resolution_ / 2;
  polygon.points[2].y = max_y + costmap_resolution_ / 2;

  polygon.points[3].x = max_x + costmap_resolution_ / 2;
  polygon.points[3].y = min_y - costmap_resolution_ / 2;
}

}  // end namespace costmap_converter
