#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <filters/filter_chain.h>

class CloudBodyFilterNode
{
public:
  CloudBodyFilterNode()
    : nh_(),
      pnh_("~"),
      filter_chain_("sensor_msgs::PointCloud2")
  {
    std::string input_topic, output_topic, filter_ns;
    pnh_.param<std::string>("input_topic",  input_topic,  std::string("/lidar_points"));
    pnh_.param<std::string>("output_topic", output_topic, std::string("/lidar_points_filtered"));
    pnh_.param<std::string>("filter_chain_ns", filter_ns, std::string("cloud_filter_chain"));

    // configure filter chain from private namespace "~"
    if (!filter_chain_.configure(filter_ns, pnh_))
    {
      ROS_FATAL_STREAM("Failed to configure filter chain from namespace: ~" << filter_ns);
      throw std::runtime_error("filter_chain configure failed");
    }

    sub_ = nh_.subscribe(input_topic, 1, &CloudBodyFilterNode::cloudCallback, this);
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic, 1);
  }

private:
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg)
  {
    sensor_msgs::PointCloud2 filtered;
    if (filter_chain_.update(*msg, filtered))
    {
      pub_.publish(filtered);
    }
    else
    {
      ROS_WARN_THROTTLE(1.0, "robot_body_filter chain failed to update cloud");
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  filters::FilterChain<sensor_msgs::PointCloud2> filter_chain_;
  ros::Subscriber sub_;
  ros::Publisher pub_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "cloud_robot_body_filter");
  try
  {
    CloudBodyFilterNode node;
    ros::spin();
  }
  catch (const std::exception& e)
  {
    ROS_FATAL("Exception in CloudBodyFilterNode: %s", e.what());
  }
  return 0;
}
