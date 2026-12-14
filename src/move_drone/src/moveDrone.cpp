#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
// #include <Eigen/Geometry>

#include <std_msgs/msg/bool.hpp>

#include <chrono>
using namespace std::chrono;
using namespace std::chrono_literals;
enum OffboardState{
    POSITION_SETPOINT,
    ATTITUDE_SETPOINT,
    TRANSTION_TO_ATTITUDE,
    TRANSITION_TO_SETPOINT,
    VELOCITY
};
class DroneMover : public rclcpp::Node{

    public:
        DroneMover() : rclcpp::Node("moving_drone"),offboardState(POSITION_SETPOINT) {
            this->declare_parameter("setAttitudeSetpoint", false);
            this->declare_parameter("z_location", -10.0f);
            this->declare_parameter("yaw", M_PI);

            this->vehicleCommandPublisher = this->create_publisher<px4_msgs::msg::VehicleCommand>("/uav_1/fmu/in/vehicle_command",10);
            this->offboardPublisher = this->create_publisher<px4_msgs::msg::OffboardControlMode>("/uav_1/fmu/in/offboard_control_mode",10);
            this->trajectorySetpointPublisher = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>("/uav_1/fmu/in/trajectory_setpoint", 10);
            this->offboardVelecityController = this->create_subscription<std_msgs::msg::Bool>("offboardVelocity",10,std::bind(&DroneMover::velocityOffboardControl,this,std::placeholders::_1));


            auto timerCallBack = [this]()->void {
                if (offBoardSetPointCounter == 10) {
    // Change to Offboard mode after 10 setpoints
                this->publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);

                    // Arm the vehicle
                    this->arm();
                }
                publishOffBoardControlMode();

                // OffboardControlMode needs to be paired with TrajectorySetpoint
                if(offboardState==POSITION_SETPOINT){

                    
                    publishTrajectorySetpoint();
                    if(counterToSendAttitudeSetpoint>20){
                        publishAttitudeSetpoint();

                    }
                }else{
                    // publishAttitudeSetpoint();
                }

                // stop the counter after reaching 11
                if (offBoardSetPointCounter < 11) {
                    offBoardSetPointCounter++;
                }else{
                      bool setAttitudeSetpoint =
                        this->get_parameter("setAttitudeSetpoint").get_parameter_value().get<bool>();
                    if(offboardState!=ATTITUDE_SETPOINT&& setAttitudeSetpoint ){// if attitudesetpoint is allowed continiue
                        counterToSendAttitudeSetpoint++;
                        if(counterToSendAttitudeSetpoint>30){
                            offboardState = ATTITUDE_SETPOINT;
                        }

                    }
                }
            };
                timer = this->create_wall_timer(100ms, timerCallBack);
            };
        
        void velocityOffboardControl(const std_msgs::msg::Bool msg);    
        void publishAttitudeSetpoint();
        void arm();    
        void publishVehicleCommand(uint16_t commanad,float param1,float param2=0);
        void publishOffBoardControlMode();
        void publishTrajectorySetpoint();
    private :
        int counterToSendAttitudeSetpoint =0;
        OffboardState offboardState;
        rclcpp::TimerBase::SharedPtr timer;
        rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboardPublisher ;
        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicleCommandPublisher;
        rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectorySetpointPublisher;
        int offBoardSetPointCounter=0;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr offboardVelecityController;
};

void DroneMover::velocityOffboardControl(const std_msgs::msg::Bool msg){
    if(msg.data == true){
        this->offboardState = VELOCITY;

    }else{
        this->offboardState  = POSITION_SETPOINT;
    }
}
void DroneMover::publishAttitudeSetpoint(){

}
void DroneMover::arm(){
    publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,1.0);
    RCLCPP_INFO(this->get_logger(), "Arm command send");
}
void DroneMover::publishVehicleCommand(uint16_t command,float param1,float param2){
    px4_msgs::msg::VehicleCommand msg{};
    msg.param1 = param1;
	msg.param2 = param2;
	msg.command = command;
	msg.target_system = 1;
	msg.target_component = 1;
	msg.source_system = 1;
	msg.source_component = 1;
	msg.from_external = true;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    vehicleCommandPublisher->publish(msg);
}
void DroneMover::publishOffBoardControlMode(){
    px4_msgs::msg::OffboardControlMode msg{};
    if(this->offboardState==POSITION_SETPOINT){
        msg.position = true;
        msg.attitude = false;
       

    }else{
        msg.position = false;
        msg.attitude = true;
    }
    msg.position = true;
    msg.velocity = false;
    msg.acceleration = false;
    msg.attitude = false;
    msg.body_rate = false;
    msg.thrust_and_torque = false;
    msg.direct_actuator = false;
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    offboardPublisher->publish(msg);


}
void DroneMover::publishTrajectorySetpoint(){
    px4_msgs::msg::TrajectorySetpoint msg{};
    px4_msgs::msg::VehicleAttitudeSetpoint msgA {};
    msg.position = {0.0, 0.0, (float)this->get_parameter("z_location").get_parameter_value().get<float>()};
    msg.yaw = (float)this->get_parameter("yaw").get_parameter_value().get<float>(); // [-PI:PI]
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	trajectorySetpointPublisher->publish(msg);
}

int main(int argc, char *argv[])
{
	std::cout << "Starting offboard control node..." << std::endl;
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<DroneMover>());

	rclcpp::shutdown();
	return 0;
}
