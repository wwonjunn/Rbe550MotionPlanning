#include <memory>
#include <vector>
#include <chrono>
#include <format>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <interactive_markers/menu_handler.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <ros_gz_interfaces/srv/set_entity_pose.hpp>
#include <ros_gz_interfaces/srv/delete_entity.hpp>
#include <ros_gz_interfaces/srv/spawn_entity.hpp>
#include <ros_gz_interfaces/msg/entity_wrench.hpp>

// timer literals 
using namespace std::chrono_literals;

/**
 * @brief An interactive ball model in the gazebo simulation environment. 
 * Creates an interactive 6dof marker with a pointer arrow to define shooting orientation. 
 * The marker can slide along arrow or panned in 3d. Right click the marker to see a gui menu to launch a ball.
 * @note The ball must be snapped to marker before it can be launched. Click marker to see menu.
 */
class BallInteractive : public rclcpp::Node {
    private:
    // rviz fields 
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twistPub_;
    geometry_msgs::msg::Pose markerPose; // marker's pose visualized in rviz
    geometry_msgs::msg::PoseStamped ballPose;  
    const double BALL_SDF_RADIUS = 0.03;
    const double BALL_SDF_MASS = 0.056; 

    // gazebo bridging fields
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ballOdomSub_;
    rclcpp::Publisher<ros_gz_interfaces::msg::EntityWrench>::SharedPtr ballWrenchPub_;
    rclcpp::Client<ros_gz_interfaces::srv::DeleteEntity>::SharedPtr deleteClient; 
    rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedPtr spawnClient;
    rclcpp::Client<ros_gz_interfaces::srv::SetEntityPose>::SharedPtr setPoseClient;
    
    // main interactive marker fields 
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr projectilePathPub_;
    visualization_msgs::msg::InteractiveMarker marker;
    std::unique_ptr<interactive_markers::InteractiveMarkerServer> server_;
    std::shared_ptr<interactive_markers::MenuHandler> menuHandler;
    std::map<interactive_markers::MenuHandler::EntryHandle, std::pair<std::string, double>> speedHandleMap; 
    std::pair<std::string, double> currSpeedPreset;  
    bool initializedSnapTo = false; // flags if snap-to has been called yet
    bool snapToMarkerPose = false; // flags if ball is currently snapped to marker
    bool showProjectilePath = false;  // flags if projectile path is shown
    bool ballStaticState = false; // flags the static state of ball sdf

    // ball pose interactive marker fields 
    visualization_msgs::msg::InteractiveMarker ballPoseMarker;
    double ballOdomCallbackDelay = 0.10;
    // velocity presets for set-speed gui menu
    double menuMinSpeed = 1.0; 
    double menuSpeedStep = 0.25;
    int menuSpeedOptCount =  20;

    // interactive marker menu handler ids
    class MenuIds {
        public:
        uint32_t snapTo; 
        uint32_t showPath;
        uint32_t launch;
        // alias singleton
        static MenuIds& get() {
            static MenuIds instance; 
            return instance;
        }
    };

    // timer fields 
    rclcpp::TimerBase::SharedPtr spawnTimer;
    size_t spawnTimerCounter; 
    // speed presets for marker speed sub-menu
    std::pair<std::string, double> speedPreset(double v) {
        return {std::format("{:.2f} m/s", v), v};
    }

    /**
     * @brief Handles interactive marker feedback for menu pose and velocity. 
     * @param feedback Feedback from interacting/updating the marker in rviz
     */
    void markerCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &feedback) {
        using fb = visualization_msgs::msg::InteractiveMarkerFeedback; // feedback 
        // check event type and handle accordingly 
        if(feedback->event_type == fb::POSE_UPDATE) {
            markerPose = feedback->pose;}
        publishProjectilePreview();
        // sync server
        server_->applyChanges();
    } 

    /**
     * @brief Handles the ball pose interactive marker feedback. The gazebo ball pose will update, 
     * a corresponding non-interactive sphere marker will update and call this method so to visualize ball in rviz. 
     * @param feedback Feedback from the ball pose marker updating 
     */
    void ballPoseMarkerCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &feedback) {
        (void)feedback; // do nothing
    }

    /**
     * @brief Creates independent control interface for the ball gui, based on specified orientation.
     * @param qx x-component 
     * @param qy y-component
     * @param qz z-component
     * @param qw w-component
     */
    visualization_msgs::msg::InteractiveMarkerControl getControl(float qx, float qy, float qz, float qw) {
        auto control = visualization_msgs::msg::InteractiveMarkerControl();
        auto q = tf2::Quaternion(qx, qy, qz, qw);
        q.normalize(); // make quat 
        // assign orientation and return 
        control.orientation.x = q.x(); 
        control.orientation.y = q.y(); 
        control.orientation.z = q.z(); 
        control.orientation.w = q.w(); 
        control.always_visible = true; 
        return control;
    }
   
    /**
     * @brief Create the 6-DOF control axis of the interactive marker for rviz.
     * @param marker The marker to attach 6-DOF control to
     */
    void init6DofControl(visualization_msgs::msg::InteractiveMarker &marker) {
        using markerCtrl = visualization_msgs::msg::InteractiveMarkerControl;
        
        // add a velocity pointing arrow and slide axis controls
        visualization_msgs::msg::Marker velArrow; 
        velArrow.type = visualization_msgs::msg::Marker::ARROW;
        velArrow.scale.x = 0.20; // length 
        velArrow.scale.y = 0.03; // diameter 
        velArrow.scale.z = 0.03; // head diameter
        velArrow.color.r = 0.8; 
        velArrow.color.g = 0.3; 
        velArrow.color.b = 0.3; 
        velArrow.color.a = 0.8;
        velArrow.pose.position.x = 0.1; 
        // vel arrow control
        auto velCtrl = getControl(0, 0, 0, 1); 
        velCtrl.interaction_mode = markerCtrl::MOVE_AXIS;
        velCtrl.markers.push_back(velArrow);
        marker.controls.push_back(velCtrl);
        
        // add rotation axes for control
        for(int i=0; i<3; i++) {
            int u[] = {0, 0, 0}; u[i] = 1; // make ctrl for each unit vec
            auto rotCtrl = getControl(u[0], u[1], u[2], 1);
            rotCtrl.interaction_mode = markerCtrl::ROTATE_AXIS;
            marker.scale = 0.3;
            marker.controls.push_back(rotCtrl);
        }
    }

    /**
     * @brief Makes the pan-sphere control and retrieves its marker
     * @param marker The marker to attach panning to 
     */
    void initPanSphereControl(visualization_msgs::msg::InteractiveMarker &marker) {
        using markerCtrl = visualization_msgs::msg::InteractiveMarkerControl;
        // add sphere and pan controls  
        visualization_msgs::msg::Marker panSphere; 
        panSphere.type = visualization_msgs::msg::Marker::SPHERE;
        panSphere.scale.x = 0.1; 
        panSphere.scale.y = 0.1; 
        panSphere.scale.z = 0.1; 
        panSphere.color.r = 0.8; 
        panSphere.color.g = 0.8; 
        panSphere.color.b = 0.8; 
        panSphere.color.a = 0.6; 
        // sphere free move control
        auto panCtrl = getControl(0, 0, 0, 1);
        panCtrl.interaction_mode = markerCtrl::MOVE_3D;        
        panCtrl.markers.push_back(panSphere);
        marker.controls.push_back(panCtrl);
    }

    /**
     * @brief Makes the ball pose sphere on ball pose marker without controls
     * @param ballPoseMarker The marker to attach ball visual to  
     */
    void initBallPoseMarker(visualization_msgs::msg::InteractiveMarker &ballPoseMarker) {
        using markerCtrl = visualization_msgs::msg::InteractiveMarkerControl;
        // add sphere without controls
        visualization_msgs::msg::Marker sphere; 
        sphere.type = visualization_msgs::msg::Marker::SPHERE;
        sphere.scale.x = BALL_SDF_RADIUS; 
        sphere.scale.y = BALL_SDF_RADIUS; 
        sphere.scale.z = BALL_SDF_RADIUS; 
        sphere.color.r = 0.98; 
        sphere.color.g = 0.80; 
        sphere.color.b = 0.24; 
        sphere.color.a = 0.9; 
        // make non-control
        auto nonCtrl = getControl(0, 0, 0, 1);
        nonCtrl.interaction_mode = markerCtrl::NONE;
        nonCtrl.always_visible = true;
        nonCtrl.markers.push_back(sphere);
        ballPoseMarker.controls.push_back(nonCtrl);
    }

    /**
     * @brief Handles when the menu spawn is clicked. 
     * @param feedback The feedback event 
     */
    void onSnapToMenuCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &feedback) {
        MenuIds::get().snapTo = feedback->menu_entry_id; // feedback handler
        initializedSnapTo = true; // called this callback once
        using MenuHandler = interactive_markers::MenuHandler;
        MenuHandler::CheckState currState;

        // check if gazebo bridge clients are availaible/ready
        if(!setPoseClient->service_is_ready()) {
            RCLCPP_WARN(this->get_logger(), "/world/catch_world/set_pose service not ready!");
            return;
        } else if(!deleteClient->service_is_ready()) {
            RCLCPP_WARN(this->get_logger(), "world/catch_world/delete service not ready!");
            return; 
        } else if(!spawnClient->service_is_ready()) {
            RCLCPP_WARN(this->get_logger(), "world/catch_world/remove service not ready!");
            return;
        // toggle snapping ball to marker with static model
        } else if(menuHandler->getCheckState(MenuIds::get().snapTo, currState)) {
            if(currState == MenuHandler::CHECKED) {
                menuHandler->setCheckState(MenuIds::get().snapTo, MenuHandler::UNCHECKED);
                // make non-static model
                requestGzBallStaticStateUpdate(false, [this](rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedFuture future) {
                    (void)future;
                    snapToMarkerPose = false; // flag un-snapped
                }); 
            } else if(currState == MenuHandler::UNCHECKED) {
                menuHandler->setCheckState(MenuIds::get().snapTo, MenuHandler::CHECKED);
                // make static
                requestGzBallStaticStateUpdate(true, [this](rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedFuture future) {
                    (void)future;
                    snapToMarkerPose = true; // flag snapped 
                    requestGzBallPoseUpdate(markerPose);
                }); 
            }
        }
        // force rviz marker gui update
        menuHandler->reApply(*server_);
        server_->applyChanges();
    }

    /**
     * @brief Handles when the menu launch is clicked. 
     * @param feedback The feedback event 
     */
    void onLaunchMenuCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &feedback) {
        MenuIds::get().launch = feedback->menu_entry_id;
        using MenuHandler = interactive_markers::MenuHandler;
        if(!snapToMarkerPose)
            return; // must snap ball to marker pose to launch it 
    
        MenuHandler::CheckState snapToState; // update the snap state
        if(initializedSnapTo && menuHandler->getCheckState(MenuIds::get().snapTo, snapToState)) 
            menuHandler->setCheckState(MenuIds::get().snapTo, MenuHandler::UNCHECKED);
        
        requestGzBallStaticStateUpdate(false, [this](rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedFuture future) { // make ball sdf non-static
            (void)future;
            snapToMarkerPose = false; // stop snapping to launch
            publishGzBallVelocity(ballPose.pose, currSpeedPreset.second);
        }); // update velocity after updating to non-static

        // force a marker refresh in rviz 
        menuHandler->apply(*server_, marker.name);
        server_->applyChanges();
    }
    
    /**
     * @brief Handles when the menu velocity settings are clicked. 
     * @param feedback The feedback event 
     */
    void onVelocityMenuCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &feedback) {
        auto fbHandler = feedback->menu_entry_id; // feedback handler        
        if(speedHandleMap.count(fbHandler)) {
            // update the current speed preset 
            currSpeedPreset = speedHandleMap[fbHandler];
            buildMenuControl(marker, currSpeedPreset.first);
            // force a marker refresh in rviz 
            menuHandler->apply(*server_, marker.name);
            server_->applyChanges();
        }
    }

    /**
     * @brief Visualize a projectile path given the currently set speed and marker pose. 
     * @param feedback The feedback event 
     */
    void onProjectilePathMenuCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &feedback) {
        MenuIds::get().showPath = feedback->menu_entry_id; // feedback handler
        using MenuHandler = interactive_markers::MenuHandler;
        MenuHandler::CheckState currState;

        // update state 
        if(menuHandler->getCheckState(MenuIds::get().showPath, currState)) {
            if(currState == MenuHandler::CHECKED) {
                menuHandler->setCheckState(MenuIds::get().showPath, MenuHandler::UNCHECKED);
                showProjectilePath = false;            
            } else if(currState == MenuHandler::UNCHECKED) {
                menuHandler->setCheckState(MenuIds::get().showPath, MenuHandler::CHECKED);
                showProjectilePath = true;
            }
        }
        // force rviz marker gui update
        menuHandler->reApply(*server_);
        server_->applyChanges();
    }

    /**
     * @brief Builds the interactive marker menu gui and syncs changes to the marker server. 
     * @param menuMarker The marker to attach the menu to
     * @param currSpeedLabel The text label to attach to the set-speed menu option 
     */
    void buildMenuControl(visualization_msgs::msg::InteractiveMarker &menuMarker, std::string currSpeedLabel) {
        //using MarkerCtrl = visualization_msgs::msg::InteractiveMarkerControl;
        using MenuHandler = interactive_markers::MenuHandler;
        if(menuHandler != nullptr)
            menuHandler.reset();
        // the menu
        menuHandler = std::make_shared<interactive_markers::MenuHandler>();
        auto snapToToggle = menuHandler->insert("Snap To", // make spawn btn
        std::bind(&BallInteractive::onSnapToMenuCallback, 
        this, std::placeholders::_1));
        // the toggle checkbox for showing path
        auto projectilePathToggle = menuHandler->insert("Show Path", 
        std::bind(&BallInteractive::onProjectilePathMenuCallback, 
        this, std::placeholders::_1));    
        buildSpeedSubMenu(currSpeedLabel);
        // the launch button
        menuHandler->insert("Launch", // make launch btn 
        std::bind(&BallInteractive::onLaunchMenuCallback, 
        this, std::placeholders::_1));

        // build current check states and sync to server
        menuHandler->setCheckState(projectilePathToggle, (showProjectilePath) ? MenuHandler::CHECKED : MenuHandler::UNCHECKED);
        menuHandler->setCheckState(snapToToggle, (snapToMarkerPose) ? MenuHandler::CHECKED : MenuHandler::UNCHECKED);
        menuHandler->apply(*server_, menuMarker.name);
    }

    /**
     * @brief Builds the interactive sub-menu for setting speed. 
     */
    void buildSpeedSubMenu(std::string currSpeedLabel) {
        auto velSubMenu = menuHandler->insert(std::format("Set Speed: {}", currSpeedLabel));
        for(int i=0; i<menuSpeedOptCount; i++) {
            double speed = i*menuSpeedStep + menuMinSpeed;
            auto preset = speedPreset(speed); // get label from preset 
            auto velHandle = menuHandler->insert(velSubMenu, preset.first, 
            std::bind(&BallInteractive::onVelocityMenuCallback, this, std::placeholders::_1));
            speedHandleMap[velHandle] = preset; // build preset mapping 
        }
    }

    /**
     * @brief Reconstructs ball sdf model dynamically with specified velocity and physical properties. 
     * @param radius The ball model radius 
     * @param mass The ball model mass
     * @param setStatic The model static state
     */
    std::string buildBallSdf(double radius, double mass, bool setStatic) {
        std::string staticState = setStatic ? "true" : "false";
        return std::format(R"(<?xml version='1.0' ?>
        <sdf version='1.6'>
            <model name='target_ball'>
                <static>{}</static>
                <pose>0 0 0 0 0 0</pose>
                <link name='ball_link'>    
                    <inertial>
                        <mass>{:.4f}</mass>
                        <!-- Inertia tensor for a solid sphere: I = 2/5 * m * r^2 Radius = .03m-->
                        <inertia>
                            <ixx>0.00002</ixx>
                            <ixy>0.0</ixy>
                            <ixz>0.0</ixz>
                            <iyy>0.00002</iyy>
                            <iyz>0.0</iyz>
                            <izz>0.00002</izz>
                        </inertia>
                    </inertial>
                    <collision name='ball_collision'>
                        <geometry>
                            <sphere>
                                <radius>{:.4f}</radius>
                            </sphere>
                        </geometry>
                        <surface>
                            <friction>
                            <ode>
                                <mu>1.0</mu>
                                <mu2>1.0</mu2>
                            </ode>
                            </friction>
                            <bounce>
                                <restitution_coefficient>0.6</restitution_coefficient>
                                <threshold>0.0</threshold>
                            </bounce>
                        </surface>
                    </collision>
                    <!-- Visual appearance in the simulator -->
                    <visual name='ball_visual'>
                        <geometry>
                            <sphere>
                                <radius>{:.4f}</radius>
                            </sphere>
                        </geometry>
                        <material>
                            <ambient>0.8 0.9 0.1 1</ambient>
                            <diffuse>0.8 0.9 0.1 1</diffuse>
                        </material>
                    </visual>
                </link>
                <plugin filename='gz-sim-odometry-publisher-system' name='gz::sim::systems::OdometryPublisher'>
                    <dimensions>3</dimensions>
                    <odom_frame>world</odom_frame>
                    <robot_base_frame>ball_link</robot_base_frame>
                    <odom_publish_frequency>50</odom_publish_frequency>
                </plugin>
            </model>
        </sdf>)", staticState, mass, radius, radius);
    }

    /**
     * @brief Request service call to update ball model static state 
     * @param staticState The static state to set the SDF model to
     * @param onUpdatedCallback A functional handler to call upon completing the async update
     */
    template <typename CallbackT>
    void requestGzBallStaticStateUpdate(bool staticState, CallbackT && onUpdatedCallback) {
        // delete the previous ball model 
        auto delRequest = std::make_shared<ros_gz_interfaces::srv::DeleteEntity::Request>();
        delRequest->entity.name = "target_ball";
        delRequest->entity.type = ros_gz_interfaces::msg::Entity::MODEL;

        // save previous ball pose
        geometry_msgs::msg::Pose prevPose; 
        prevPose.position.x = ballPose.pose.position.x; 
        prevPose.position.y = ballPose.pose.position.y;
        prevPose.position.z = ballPose.pose.position.z; 
        prevPose.orientation = ballPose.pose.orientation;

        // delete the current model from sim
        deleteClient->async_send_request(delRequest, 
        [this, staticState, prevPose, onUpdatedCallback](rclcpp::Client<ros_gz_interfaces::srv::DeleteEntity>::SharedFuture) {
            auto timer = std::make_shared<rclcpp::TimerBase::SharedPtr>();
            *timer = this->create_wall_timer(std::chrono::milliseconds(20),
            [this, staticState, prevPose, onUpdatedCallback, timer]() {
                (*timer)->cancel();
                // spawn new model after deleting
                auto spawnRequest = std::make_shared<ros_gz_interfaces::srv::SpawnEntity::Request>();
                spawnRequest->entity_factory.name = "target_ball";
                spawnRequest->entity_factory.sdf = buildBallSdf( // build new sdf dynamically 
                    BALL_SDF_RADIUS, BALL_SDF_MASS, staticState); // update static state
                spawnRequest->entity_factory.pose = prevPose;
                
                // send request to spawn new model 
                spawnClient->async_send_request(spawnRequest, onUpdatedCallback); 
            });
        });
    }

    /**
     * @brief Request service call to update ball model pose in gazebo
     * @param pose The pose to set 
     */
    void requestGzBallPoseUpdate(const geometry_msgs::msg::Pose pose) {
        auto poseRequest = std::make_shared<ros_gz_interfaces::srv::SetEntityPose::Request>();
        poseRequest->entity.name = "target_ball";
        poseRequest->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
        poseRequest->pose = pose; // asign pose and make request
        setPoseClient->async_send_request(poseRequest);
    }

    /**
     * @brief Request service call to update ball model velocity by deleting and respawning. 
     * @param pose Pose used to define velocity orientation 
     * @param speed The speed 
     */
    void publishGzBallVelocity(const geometry_msgs::msg::Pose &pose, double speed) {
        tf2::Quaternion q(pose.orientation.x, pose.orientation.y, 
            pose.orientation.z, pose.orientation.w);
        q.normalize();
        // make velocity vector 
        tf2::Vector3 velocity = tf2::quatRotate(q, tf2::Vector3(speed, 0, 0));
        // wrench message
        ros_gz_interfaces::msg::EntityWrench msg; 
        msg.entity.name = "target_ball";
        msg.entity.type = ros_gz_interfaces::msg::Entity::MODEL;
        // compute force and publish
        double dt = 0.001;
        msg.wrench.force.x = BALL_SDF_MASS * velocity.x() / dt;
        msg.wrench.force.y = BALL_SDF_MASS * velocity.y() / dt;
        msg.wrench.force.z = BALL_SDF_MASS * velocity.z() / dt;
        ballWrenchPub_->publish(msg);
    }

    /**
     * @brief Previews a projectile path baseod set speed and marker pose. 
     */
    void publishProjectilePreview() {
        // make the path msg 
        visualization_msgs::msg::Marker path; 
        path.header.frame_id = "base_link";
        path.header.stamp = this->get_clock()->now();
        path.ns = "projectile_preview";
        path.id = 0;
        path.type = visualization_msgs::msg::Marker::LINE_STRIP;
        // remove old preview based on flag
        if(!showProjectilePath) {
            path.action = visualization_msgs::msg::Marker::DELETE;
            projectilePathPub_->publish(path);
            return;
        }

        // define path waypoint visuals 
        path.action = visualization_msgs::msg::Marker::ADD;
        path.pose.orientation.w = 1.0;
        path.scale.x = 0.01; 
        path.color.r = 0.0f; 
        path.color.g = 1.0f;
        path.color.b = 0.8f;
        path.color.a = 0.9f;
        // define velociy orientation
        tf2::Quaternion q(markerPose.orientation.x, markerPose.orientation.y,
                          markerPose.orientation.z, markerPose.orientation.w);
        q.normalize(); 
        tf2::Vector3 v0 = tf2::quatRotate(q, tf2::Vector3(currSpeedPreset.second, 0, 0));

        const double g = -9.80; // acceleration due to gravity
        const double dt = 0.01; // time step
        for(int i=0; i<=100; ++i) {
            // step through time and compute ballistic path
            double t = ((double)i)*dt; 
            geometry_msgs::msg::Point pt; 
            pt.x = markerPose.position.x + v0.x()*t; 
            pt.y = markerPose.position.y + v0.y()*t;
            pt.z = markerPose.position.z + v0.z()*t + 0.5*g*t*t; 
            path.points.push_back(pt); // add point to path
            if(pt.z <= 0.0) break; // add nothing if below floor
        }
        // publish preview
        projectilePathPub_->publish(path);
    }

    /**
     * @brief Handles updating gazebo ball model pose with snap-to mode enabled
     */
    void snapToTimerCallback() {
        if(snapToMarkerPose)  // update rviz ball marker to match ball model
            requestGzBallPoseUpdate(markerPose); // this usually happens when model is static
    }

    /**
     * @brief Handles listening to gazebo ball model pose/odometry updates
     * @param msg The update 
     */
    void targetBallOdomCallback(nav_msgs::msg::Odometry msg) {
        // update on callback based on a set frequency from msg time stamps 
        rclcpp::Duration dt = rclcpp::Time(msg.header.stamp) - rclcpp::Time(ballPose.header.stamp);
        if(dt.seconds() >= ballOdomCallbackDelay) {
            ballPose.pose = msg.pose.pose; // update to new pose 
            ballPose.header.stamp = msg.header.stamp;
            server_->setPose("ball_pose", ballPose.pose);
            server_->applyChanges();
        }
    }

    public:

    /**
     * @brief Creates a `BallInteractive` class instance. 
     */
    BallInteractive() : Node("ball_interactive"), spawnTimerCounter(0) {
        // ball velocity publisher
        twistPub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/model/target_ball/cmd_vel", 10);
        // ball projectile path publisher 
        projectilePathPub_ = this->create_publisher<visualization_msgs::msg::Marker>(
            "/projectile_preview", 10);
        // ball wrench/impulse publisher 
        ballWrenchPub_ = this->create_publisher<ros_gz_interfaces::msg::EntityWrench>(
            "/world/catch_world/wrench", 10);
        // ball odometry subscriber
        ballOdomSub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/model/target_ball/odometry", 10, 
            std::bind(&BallInteractive::targetBallOdomCallback, this, std::placeholders::_1));

        // interactive marker server for ball pose and velocity rviz GUI
        server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
            "ball_cmds", this->get_node_base_interface(), this->get_node_clock_interface(),
            this->get_node_logging_interface(), this->get_node_topics_interface(), this->get_node_services_interface());
        // gazebo bridge client for setting model pose 
        setPoseClient = this->create_client<ros_gz_interfaces::srv::SetEntityPose>(
            "/world/catch_world/set_pose");
        // gazebo bridge client for spawning model
        spawnClient = this->create_client<ros_gz_interfaces::srv::SpawnEntity>(
            "/world/catch_world/create");
        // gazebo bridge client for deleting model 
        deleteClient = this->create_client<ros_gz_interfaces::srv::DeleteEntity>(
            "/world/catch_world/remove");

        // spawn handler control loop
        spawnTimer = this->create_wall_timer(10ms, 
            std::bind(&BallInteractive::snapToTimerCallback, this)); 

        // the server's main marker 
        marker.header.frame_id = "base_link";
        marker.name = "ball_aim";
        marker.scale = 1.0;    
        // the ball pose maker 
        ballPoseMarker.header.frame_id = "base_link";
        ballPoseMarker.name = "ball_pose"; 
        ballPoseMarker.scale = 1.0;

        // initialize main marker and its control                               
        init6DofControl(marker);
        initPanSphereControl(marker);
        // initialize ball pose marker (without control)
        initBallPoseMarker(ballPoseMarker);

        // attach markers
        server_->insert(marker, std::bind(&BallInteractive::markerCallback, this, std::placeholders::_1));
        server_->insert(ballPoseMarker, std::bind(&BallInteractive::ballPoseMarkerCallback, this, std::placeholders::_1));
        server_->applyChanges();
        std::string currSpeedLabel = "1.0 m/s";
        buildMenuControl(marker, currSpeedLabel);
    }  
};

// program entry point
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<BallInteractive>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}