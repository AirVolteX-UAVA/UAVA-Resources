#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <ros/ros.h>
#include <std_msgs/Bool.h>

namespace gazebo {
class PayloadReleasePlugin : public ModelPlugin {
public:
    void Load(physics::ModelPtr _parent, sdf::ElementPtr _sdf) {
        this->model = _parent;
        
        // 解析SDF参数
        if (_sdf->HasElement("payload")) {
            sdf::ElementPtr payloadElem = _sdf->GetElement("payload");
            this->payloadMass = payloadElem->Get<double>("mass");
            this->payloadModelFile = payloadElem->Get<std::string>("model_file");
            this->releaseLinkName = payloadElem->Get<std::string>("release_link");
            
            if (payloadElem->Get<bool>("initial_attach")) {
                this->AttachPayload();
            }
        }
        
        // 初始化ROS节点
        if (!ros::isInitialized()) {
            int argc = 0;
            char **argv = NULL;
            ros::init(argc, argv, "gazebo_payload_release", 
                     ros::init_options::NoSigintHandler);
        }
        
        this->rosNode.reset(new ros::NodeHandle);
        
        // 订阅释放命令
        std::string topicNamespace = _sdf->Get<std::string>("topicNamespace");
        this->releaseSub = this->rosNode->subscribe(
            topicNamespace + "/command", 1, 
            &PayloadReleasePlugin::OnReleaseCommand, this);
    }
    
    void AttachPayload() {
        // 新版本Gazebo中InsertModelFile返回void，需要单独获取模型
        this->model->GetWorld()->InsertModelFile(this->payloadModelFile);
        this->payloadModel = this->model->GetWorld()->ModelByName("payload_package");
        
        // 创建固定连接
        this->releaseLink = this->model->GetLink(this->releaseLinkName);
        if (this->releaseLink && this->payloadModel) {
            // 新版本使用Physics()而不是GetPhysicsEngine()
            this->fixedJoint = this->model->GetWorld()->Physics()->CreateJoint(
                "fixed", this->model);
            this->fixedJoint->Attach(this->releaseLink, 
                                   this->payloadModel->GetLink("link"));
            this->fixedJoint->Load(this->releaseLink, 
                                 this->payloadModel->GetLink("link"), 
                                 ignition::math::Pose3d::Zero);  // 使用ignition::math
            this->fixedJoint->Init();
        }
    }
    
    void OnReleaseCommand(const std_msgs::Bool::ConstPtr& msg) {
        if (msg->data && this->fixedJoint) {
            // 断开连接释放投放物
            this->fixedJoint->Detach();
            this->fixedJoint.reset();
        }
    }
    
private:
    physics::ModelPtr model;
    physics::ModelPtr payloadModel;
    physics::LinkPtr releaseLink;
    physics::JointPtr fixedJoint;
    double payloadMass;
    std::string payloadModelFile;
    std::string releaseLinkName;
    
    std::unique_ptr<ros::NodeHandle> rosNode;
    ros::Subscriber releaseSub;
};

GZ_REGISTER_MODEL_PLUGIN(PayloadReleasePlugin)
}
