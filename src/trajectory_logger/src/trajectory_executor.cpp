#include "rclcpp/rclcpp.hpp"
#include "rrm_msgs/srv/command.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <fstream>
#include <sstream>
#include <vector>
#include <chrono>
#include <memory>

class TrajectoryExecutor : public rclcpp::Node
{
public:
    TrajectoryExecutor() : Node("trajectory_executor")
    {
       
        client_ = this->create_client<rrm_msgs::srv::Command>("move_command");

        
        service_ = this->create_service<std_srvs::srv::Trigger>("play_trajectory",[this](std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> res)
            {
                executeTrajectory();
                res->success = true;
                res->message = "Trajectory started";
            });
        
    }

private:
    rclcpp::Client<rrm_msgs::srv::Command>::SharedPtr client_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;


    void executeTrajectory()
    {
        std::ifstream file("trajectory.txt");
        if(!file.is_open()){
            return;
        }

        while(!client_->wait_for_service(std::chrono::seconds(1))){
        }

        std::string line;

        while(std::getline(file, line)){

            if(line.empty()) {
                continue;}

            std::stringstream ss(line);
            int id; double j1,j2,j3,vel;
            ss >> id >> j1 >> j2 >> j3 >> vel;

            auto req = std::make_shared<rrm_msgs::srv::Command::Request>();
            req->positions = {j1,j2,j3};
            req->velocities = {vel,vel,vel};

            client_->async_send_request(req);
            
            RCLCPP_INFO(this->get_logger(), "Point %.1f,%.1f,%.1f", j1,j2,j3);

            std::this_thread::sleep_for(std::chrono::seconds(2));
        }

        file.close();
        RCLCPP_INFO(this->get_logger(), "Trajectory finished");
    }


};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TrajectoryExecutor>());
    rclcpp::shutdown();
    return 0;
}