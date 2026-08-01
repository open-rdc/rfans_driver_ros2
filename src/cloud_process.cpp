#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "rfans_driver/cloud_timing.hpp"
#include "rfans_driver/ssFrameLib.hpp"
#include <cstring>
#include <limits>
// #include "rfans_driver_msgs/msg/rfans_packet.hpp"

const int SIZE_RFANS_DATA = sizeof(RFANS_XYZ_S);

class CloudProcessor : public rclcpp::Node
{
public:
  CloudProcessor() : Node("cloud_process_node")
  {
    InitPointcloud2(msg_pub);

    sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/rfans_driver/rfans_points", 10, std::bind(&CloudProcessor::cloudCallback, this, std::placeholders::_1));

    pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("surestar_points", 10);
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    msg_pub->header = msg->header;
    msg_pub->width = msg->width;
    msg_pub->height = msg->height;

    msg_pub->point_step = 24;
    const size_t point_count = static_cast<size_t>(msg_pub->width) * static_cast<size_t>(msg_pub->height);
    const size_t data_size = point_count * msg_pub->point_step;
    msg_pub->data.resize(data_size);
    msg_pub->row_step = msg_pub->point_step * msg_pub->width;

    if (point_count == 0)
    {
      pub->publish(*msg_pub);
      return;
    }

    float min_timeflag = std::numeric_limits<float>::infinity();
    float max_timeflag = -std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < point_count; i++)
    {
      RFANS_XYZ_S src_point;
      std::memcpy(&src_point, &msg->data[i * SIZE_RFANS_DATA], sizeof(RFANS_XYZ_S));
      if (src_point.timeflag < min_timeflag) {
        min_timeflag = src_point.timeflag;
      }
      if (src_point.timeflag > max_timeflag) {
        max_timeflag = src_point.timeflag;
      }
    }

    const int64_t scan_end_time_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    const int64_t scan_start_time_ns = rfans_driver::scan_start_time_ns(
      scan_end_time_ns, min_timeflag, max_timeflag);
    msg_pub->header.stamp = rclcpp::Time(scan_start_time_ns);

    for (size_t i = 0; i < point_count; i++)
    {
      RFANS_XYZ_S src_point;
      std::memcpy(&src_point, &msg->data[i * SIZE_RFANS_DATA], sizeof(RFANS_XYZ_S));

      const size_t base = i * msg_pub->point_step;
      std::memcpy(&msg_pub->data[base + 0], &src_point.x, sizeof(float));
      std::memcpy(&msg_pub->data[base + 4], &src_point.y, sizeof(float));
      std::memcpy(&msg_pub->data[base + 8], &src_point.z, sizeof(float));
      std::memcpy(&msg_pub->data[base + 12], &src_point.intent, sizeof(float));
      const double timestamp = rfans_driver::point_timestamp_seconds(
        scan_start_time_ns, min_timeflag, src_point.timeflag);
      std::memcpy(&msg_pub->data[base + 16], &timestamp, sizeof(double));
    }
    pub->publish(*msg_pub);
  }

  void InitPointcloud2(sensor_msgs::msg::PointCloud2::SharedPtr initCloud)
  {
    static const size_t DataSize = sizeof(rfans_driver_msgs::msg::RfansPacket().data) / sizeof(SCDRFANS_BLOCK_S) *
                                   sizeof(RFANS_XYZ_S) * RFANS_LASER_COUNT;
    initCloud->data.clear();
    initCloud->data.resize(DataSize); // point data

    initCloud->is_bigendian = false; // false;      // stream format
    initCloud->fields.resize(5);     // line format
    initCloud->is_dense = false;

    int tmpOffset = 0;
    for (int i = 0; i < initCloud->fields.size(); i++)
    {
      switch (i)
      { // value type
        case 0:
          initCloud->fields[i].name = "x";
          initCloud->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
          break;
        case 1:
          initCloud->fields[i].name = "y";
          initCloud->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
          tmpOffset += 4;
          break;
        case 2:
          initCloud->fields[i].name = "z";
          initCloud->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
          tmpOffset += 4;
          break;
        case 3:
          initCloud->fields[i].name = "intensity";
          initCloud->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
          tmpOffset += 4;
          break;
        case 4:
          initCloud->fields[i].name = "timestamp";
          initCloud->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT64;
          tmpOffset += 4;
          break;
      }
      initCloud->fields[i].offset = tmpOffset; // value offset
      initCloud->fields[i].count = 1;
    }
    initCloud->height = 1;
    initCloud->point_step = 24;
    initCloud->row_step = DataSize;
    initCloud->width = 0;
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub;
  sensor_msgs::msg::PointCloud2::SharedPtr msg_pub = std::make_shared<sensor_msgs::msg::PointCloud2>();
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudProcessor>());
  rclcpp::shutdown();
  return 0;
}
