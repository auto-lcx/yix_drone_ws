#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

class FastLIOToMavros : public rclcpp::Node
{
public:
    FastLIOToMavros() : Node("fastlio_locate")
    {
       
        this->declare_parameter("input_topic", "/Odometry");
        this->declare_parameter("output_topic", "/mavros/vision_pose/pose");
        this->declare_parameter("frame_id", "odom");
        this->declare_parameter("child_frame_id", "base_link");
        this->declare_parameter("publish_tf", false);
        this->declare_parameter("tf_frame_id", "odom");
        this->declare_parameter("tf_child_frame_id", "base_link");

      
        std::string input_topic = this->get_parameter("input_topic").as_string();
        std::string output_topic = this->get_parameter("output_topic").as_string();
        frame_id_ = this->get_parameter("frame_id").as_string();
        child_frame_id_ = this->get_parameter("child_frame_id").as_string();
        publish_tf_ = this->get_parameter("publish_tf").as_bool();
        tf_frame_id_ = this->get_parameter("tf_frame_id").as_string();
        tf_child_frame_id_ = this->get_parameter("tf_child_frame_id").as_string();

        
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            input_topic, 10,
            std::bind(&FastLIOToMavros::odomCallback, this, std::placeholders::_1));

       
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            output_topic, 10);

      
        if (publish_tf_) {
            tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        }

   
        last_publish_time_ = this->now();

        RCLCPP_INFO(this->get_logger(), "FastLIO到MAVROS雷达定位节点已启动");
    }

private:
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // 检查坐标系是否一致
        if (msg->header.frame_id != frame_id_ || msg->child_frame_id != child_frame_id_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "坐标系不匹配！输入: %s->%s, 期望: %s->%s",
                msg->header.frame_id.c_str(), msg->child_frame_id.c_str(),
                frame_id_.c_str(), child_frame_id_.c_str());
        }

        // 创建PoseStamped消息
        auto pose_msg = geometry_msgs::msg::PoseStamped();
        pose_msg.header = msg->header;
        pose_msg.header.frame_id = frame_id_;  
        
       
        pose_msg.pose = msg->pose.pose;

        // 发布到mavros/vision_pose/pose
        pose_pub_->publish(pose_msg);

    
        if (publish_tf_) {
            publishTransform(msg);
        }

        auto now = this->now();
        auto dt = (now - last_publish_time_).seconds();
        if (dt > 1.0) {  // 至少每秒输出一次日志
            RCLCPP_DEBUG(this->get_logger(), "发布视觉定位数据: pos=(%.2f, %.2f, %.2f)",
                        pose_msg.pose.position.x,
                        pose_msg.pose.position.y,
                        pose_msg.pose.position.z);
            last_publish_time_ = now;
        }
    }

    void publishTransform(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        geometry_msgs::msg::TransformStamped transform;
        
        transform.header.stamp = msg->header.stamp;
        transform.header.frame_id = tf_frame_id_;
        transform.child_frame_id = tf_child_frame_id_;
        
        // 位置
        transform.transform.translation.x = msg->pose.pose.position.x;
        transform.transform.translation.y = msg->pose.pose.position.y;
        transform.transform.translation.z = msg->pose.pose.position.z;
        
        // 姿态
        transform.transform.rotation = msg->pose.pose.orientation;
        
        // 发布TF
        tf_broadcaster_->sendTransform(transform);
    }

   
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    
    std::string frame_id_;
    std::string child_frame_id_;
    std::string tf_frame_id_;
    std::string tf_child_frame_id_;
    bool publish_tf_;
    rclcpp::Time last_publish_time_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FastLIOToMavros>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}