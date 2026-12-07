#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#define PI 3.141592653589793f

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
* member function as a callback from the timer. */

class MinimalPublisher : public rclcpp::Node
{
  public:
    struct vec2{
      float x;
      float y;
    };
    MinimalPublisher()
    : Node("minimal_publisher"), count_(0)
    {
      publisher_ = this->create_publisher<std_msgs::msg::String>("/ballistics", 3);

      subscription_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
     "/tracker/target", rclcpp::SensorDataQoS(),
     std::bind(&MinimalPublisher::info_recieved, this, std::placeholders::_1));
      //subscription_.subscribe(this, "/tracker/target", rclcpp::SensorDataQoS().get_rmw_qos_profile());
      

    }

  private:
    float calculateTimeToTarget(float velX, float velY, float posX, float posY, float projSpeed){
      float a = (velX*velX) + (velY*velY) - (projSpeed*projSpeed);
      float b = 2*((posX*velX) + (posY*velY));
      float c = (posX*posX) + (posY*posY);
      float discriminant = (b*b) - 4*(a)*(c);
      if(discriminant < 0){
        return -1.0f;
      }

      float ttt1;
      float ttt2;
      float temp;
      ttt1 = (-b+std::sqrt(discriminant))/(2*a);
      ttt2 = (-b-std::sqrt(discriminant))/(2*a);

      if(ttt1 > ttt2){
        if(ttt2 > 0){
            temp = ttt2;
        } else if(ttt1 > 0){
            temp = ttt1;
        }
      } else if(ttt1 > 0){
        temp = ttt1;
      } else if(ttt2 > 0){
        temp = ttt2;
      } else{
        return -1.0f;
      }
      return temp;
    }
    

    void info_recieved(auto_aim_interfaces::msg::Target::ConstSharedPtr msg)
    {
      // assumes the gun is the origin
      // If this is actually deployed, make sure that the position information is relative to the robot and that
      // the angles are relative to the robots starting angle
      // Assumes the armor plates are placed evenly at pi/2

      // calculate the amount of time necessary for a projectile to hit the radius of the target (assume the target is a circle),
      // Calculate the angle of the target at the time of impact, determine if any plates are valid targets at that point in time,
      // aim at CM of valid target plate that is closest to head on.

      float ttt; // Time to Target for a projectile
      const float Ps = 10.0f; // Projectile speed in m/s. Placeholder value
      float x = msg->position.x;
      float y = msg->position.z;
      float vx = msg->velocity.x;
      float vy = msg->velocity.z;
      float w = msg->v_yaw; // angular velocity
      float theta = msg->yaw;
      float post_theta; // theta once the projectile hits the target
      float r = (msg->radius_1 + msg->radius_2)/2; //radius of the target

      ttt = calculateTimeToTarget(vx,vy,x,y,Ps);
      if(ttt < 0){
        return;
      }

      post_theta = theta + (w*ttt);

      float angle_to_target = std::atan2(y,x);
      vec2 prediction;

      for(int i=0;i<5;++i){
        vec2 prediction = calculatePredictedPlateLocation(r, post_theta, x, vx, ttt, y, vy);
        ttt = calculateTimeToTarget(0,0,prediction.x,prediction.y,Ps);
        if(ttt < 0){
          return;
        }
        post_theta = theta + (w*ttt);
      }
      
      
      // aiming unit vector. Assumes no gravity
      

      float ux = prediction.x;//((x + (r*std::cos(post_theta + (PI/2*index))))/(Ps*ttt)) + (vx/Ps);
      float uy = prediction.y;//((y + (r*std::sin(post_theta + (PI/2*index))))/(Ps*ttt)) + (vy/Ps);
      float m = std::sqrt(ux*ux + uy*uy);
      ux /= m;
      uy /= m;

      auto message = std_msgs::msg::String();
      message.data = "ux:"+ std::to_string(ux) + '\n' + "uy" + std::to_string(uy);
      RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", message.data.c_str());
      publisher_->publish(message);

    }

    vec2 calculatePredictedPlateLocation(float r, float post_theta, float x, float vx, float ttt, float y, float vy){
      int index = -1;
      float predictedX;
      float predictedY;
      float shortestDist=1000000000.0f; // infinity
      for(int i=0;i<4;++i){
        float tx = r*std::cos(post_theta + (PI/2*i))+x+(vx*ttt);
        float ty = r*std::sin(post_theta + (PI/2*i))+y+(vy*ttt);
        if(std::sqrt((tx*tx)+(ty*ty)) < shortestDist){
            shortestDist = std::sqrt((tx*tx)+(ty*ty));
            predictedX = tx;
            predictedY = ty;
            index = i;
        }
      }
      vec2 a;
      a.x = predictedX;
      a.y = predictedY;
      return a;
    }
    //rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr subscription_;

  private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
    rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr subscription_;
    size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MinimalPublisher>());
  rclcpp::shutdown();
  return 0;
}