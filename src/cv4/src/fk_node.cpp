    #include "cv4/fk_node.hpp"
    #include <cmath>
    #include <Eigen/Geometry>

    FKNode::FKNode(): Node("fk_node"),tf_broadcaster_(this)
    {
        sub_ = this->create_subscription<sensor_msgs::msg::JointState>("joint_states",10, std::bind(&FKNode::jointCallback, this, std::placeholders::_1));
    }


    Eigen::Matrix4d FKNode::dh(double a, double alpha, double d, double theta)
    {
        Eigen::Matrix4d T;

        double ca = std::cos(alpha);
        double sa = std::sin(alpha);
        double ct = std::cos(theta);
        double st = std::sin(theta);

        T <<
            ct, -st * ca,  st * sa, a * ct,
            st,  ct * ca, -ct * sa, a * st,
            0,   sa,       ca,      d,
            0,   0,        0,      1;

        return T;
    }

    void FKNode::jointCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (msg->position.size() < 3)
            return;

        double q1 = msg->position[0];
        double q2 = msg->position[1];
        double q3 = msg->position[2];

        const double L1 = 0.0;     
        const double L2 = 0.178;   
        const double L3 = 0.203;   

        
        double th1 = M_PI + q1;       
        double th2 = M_PI_2 + q2;      
        double th3 = q3;               

        
        Eigen::Matrix4d T1 = dh(0.0,  M_PI_2, L1, th1);
        Eigen::Matrix4d T2 = dh(L2,   0.0,    0.0, th2);
        Eigen::Matrix4d T3 = dh(L3,   0.0,    0.0, th3);

        Eigen::Matrix4d T = T1 * T2 * T3;

        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = this->get_clock()->now();
        tf.header.frame_id = "base_link";
        tf.child_frame_id = "tool_calculated";

        tf.transform.translation.x = T(0, 3);
        tf.transform.translation.y = T(1, 3);
        tf.transform.translation.z = T(2, 3);
    
        Eigen::Matrix3d R = T.block<3,3>(0,0);
        Eigen::Quaterniond q(R);

        tf.transform.rotation.x = q.x();
        tf.transform.rotation.y = q.y();
        tf.transform.rotation.z = q.z();
        tf.transform.rotation.w = q.w();

        tf_broadcaster_.sendTransform(tf);
    }
