#include <rclcpp/rclcpp.hpp>
#include <octomap_msgs/msg/octomap.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <octomap/OcTree.h>
#include <sstream>
#include <vector>
#include <array>
class FreeVoxels : public rclcpp::Node {
 rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
 rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr sub_;
 rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ground_sub_;
 sensor_msgs::msg::PointCloud2::ConstSharedPtr ground_;
 octomap_msgs::msg::Octomap::ConstSharedPtr last_;
public:
 FreeVoxels():Node("mapper_observed_free_export") {
  pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/sensor_navigation/mapper_free_voxels",rclcpp::QoS(1).transient_local());
  ground_sub_=create_subscription<sensor_msgs::msg::PointCloud2>("/cloud_ground",rclcpp::QoS(1).transient_local(),
   [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){ground_=m;if(last_)exportFree(last_);});
  sub_=create_subscription<octomap_msgs::msg::Octomap>("/octomap_binary",rclcpp::QoS(1).transient_local(),[this](octomap_msgs::msg::Octomap::ConstSharedPtr m){exportFree(m);});
 }
 void exportFree(octomap_msgs::msg::Octomap::ConstSharedPtr m) {
  last_=m;
  if(!m->binary || !std::isfinite(m->resolution) || std::abs(m->resolution-.05)>1e-6 || m->data.size()>64000000) {
   RCLCPP_ERROR(get_logger(),"Expected a bounded binary Octomap at 0.05 m resolution");return;
  }
  // Binary occupancy encoding is shared by ColorOcTree and OcTree; do not infer volume from visualization points.
  octomap::OcTree tree(m->resolution);std::stringstream stream(std::ios::in|std::ios::out|std::ios::binary);
  stream.write(reinterpret_cast<const char*>(m->data.data()),m->data.size());tree.readBinaryData(stream);
  std::vector<std::array<float,3>> points;
  for(auto it=tree.begin_leafs();it!=tree.end_leafs();++it) {
   if(tree.isNodeOccupied(*it))continue;
   const double size=it.getSize(),res=m->resolution;const int count=std::lround(size/res);
   if(count>128 || points.size()+static_cast<size_t>(count)*count*count>2000000) {
    RCLCPP_ERROR(get_logger(),"Refusing unbounded free-leaf expansion");return;
   }
   const double low_x=it.getX()-size*.5,low_y=it.getY()-size*.5,low_z=it.getZ()-size*.5;
   for(int x=0;x<count;++x)for(int y=0;y<count;++y)for(int z=0;z<count;++z)
    points.push_back({float(low_x+(x+.5)*res),float(low_y+(y+.5)*res),float(low_z+(z+.5)*res)});
  }
  // RTAB-Map encodes semantic ground as occupied in Octomap. The navigation map
  // treats observed ground endpoints as non-obstacles, exactly like live ground-ray misses.
  // Add ONLY measured ground cells, never extrapolate a plane into unseen space.
  if(ground_ && ground_->header.frame_id==m->header.frame_id) {
   sensor_msgs::PointCloud2ConstIterator<float> x(*ground_,"x"),y(*ground_,"y"),z(*ground_,"z");
   for(;x!=x.end();++x,++y,++z)if(std::isfinite(*x)&&std::isfinite(*y)&&std::isfinite(*z))
    points.push_back({float((std::floor(*x/m->resolution)+.5)*m->resolution),
                      float((std::floor(*y/m->resolution)+.5)*m->resolution),
                      float((std::floor(*z/m->resolution)+.5)*m->resolution)});
  }
  sensor_msgs::msg::PointCloud2 out;out.header=m->header;sensor_msgs::PointCloud2Modifier mod(out);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(out,"x"),y(out,"y"),z(out,"z");
  for(const auto& p:points){*x=p[0];*y=p[1];*z=p[2];++x;++y;++z;}
  pub_->publish(out);RCLCPP_INFO(get_logger(),"Expanded %zu observed-free finest-resolution voxels from actual Octomap leaves",points.size());
 }
};
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<FreeVoxels>());rclcpp::shutdown();}
