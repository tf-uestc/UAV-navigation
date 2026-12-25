// Gazebo Classic simulation only. Physical link state never leaves the sensor
// model. Fire rolling, time-tagged rays against live collision geometry.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/RayShape.hh>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <fstream>
#include <random>

namespace gazebo {
using V = ignition::math::Vector3d;
using Q = ignition::math::Quaterniond;
using Pose = ignition::math::Pose3d;

class Mid360 : public ModelPlugin {
  struct Beam { V axis; int line; };
  std::vector<Beam> rays;
  std::unique_ptr<ros::NodeHandle> node;
  ros::Publisher lidar, imu, camera_imu;
  physics::LinkPtr body;
  physics::RayShapePtr ray;
  Pose mount, imu_mount, camera_mount;
  V lastVelocity, lastCamera;
  double previous = -1;
  size_t index = 0;
  int stride;
  uint64_t base = 0;
  std::mt19937 rng{241};
  std::normal_distribution<double> normal;
  livox_ros_driver2::CustomMsg scan;
  event::ConnectionPtr update;
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr cfg) override {
    body = model->GetLink("iris::base_link");
    if (!body) body = model->GetLink("base_link");
    if (!ros::isInitialized() || !body) gzthrow("Missing Gazebo ROS or body link");
    mount = cfg->Get<Pose>("mount");
    imu_mount = cfg->Get<Pose>("imu_mount");
    camera_mount = cfg->Get<Pose>("camera_mount");
    stride = cfg->Get<int>("stride");
    if (stride < 1 || stride > 20) gzthrow("Invalid beam stride");
    std::ifstream input(cfg->Get<std::string>("csv"));
    std::string row;
    std::getline(input,row);
    int i; double az, ze;
    while (std::getline(input,row)) {
      if (sscanf(row.c_str(), "%d,%lf,%lf", &i,&az,&ze)!=3) gzthrow("Invalid beam");
      if (((i-1)/4)%stride) continue; // retain all four channels
      az *= M_PI/180.; ze *= M_PI/180.;
      rays.push_back({V(cos(az)*sin(ze),sin(az)*sin(ze),cos(ze)),(i-1)%4});
    }
    if (rays.size()<20000) gzthrow("Missing MID360 scan pattern");
    ray = boost::dynamic_pointer_cast<physics::RayShape>(
      model->GetWorld()->Physics()->CreateShape("ray",physics::CollisionPtr()));
    if (!ray) gzthrow("Physics engine does not support rays");
    node.reset(new ros::NodeHandle("/uav/sim"));
    lidar = node->advertise<livox_ros_driver2::CustomMsg>("mid360/lidar",3);
    imu = node->advertise<sensor_msgs::Imu>("mid360/imu",50);
    if (cfg->Get<bool>("camera_imu"))
      camera_imu = node->advertise<sensor_msgs::Imu>("d435i/imu",50);
    update=event::Events::ConnectWorldUpdateBegin(
      std::bind(&Mid360::tick,this,std::placeholders::_1));
  }
 private:
  void measure(const Pose& extrinsic,V& v0,const ros::Publisher& pub,
               const char* frame,const ros::Time& stamp,double dt) {
    V v=body->WorldLinearVel(extrinsic.Pos());
    V delta=v-v0; v0=v;
    if (dt<=0 || dt>.02 || !pub.getNumSubscribers()) return;
    Q q=body->WorldPose().Rot()*extrinsic.Rot();
    V a=q.RotateVectorReverse(delta/dt-body->GetWorld()->Gravity());
    V w=q.RotateVectorReverse(body->WorldAngularVel());
    sensor_msgs::Imu m;
    m.header.frame_id=frame; m.header.stamp=stamp;
    m.orientation_covariance[0]=-1;  // no attitude truth
    auto noisy=[this](geometry_msgs::Vector3& out,const V& value,double sigma) {
      out.x=value.X()+sigma*normal(rng);
      out.y=value.Y()+sigma*normal(rng);
      out.z=value.Z()+sigma*normal(rng);
    };
    noisy(m.linear_acceleration,a,.01);
    noisy(m.angular_velocity,w,.001);
    for(int j:{0,4,8}) {
      m.linear_acceleration_covariance[j]=1e-4;
      m.angular_velocity_covariance[j]=1e-6;
    }
    pub.publish(m);
  }
  void tick(const common::UpdateInfo& info) {
    const ros::Time stamp(info.simTime.sec,info.simTime.nsec);
    double dt=stamp.toSec()-previous;
    previous=stamp.toSec();
    measure(imu_mount,lastVelocity,imu,"mid360_imu",stamp,dt);
    if (camera_imu) measure(camera_mount,lastCamera,camera_imu,"d435i_imu",stamp,dt);
    if (!lidar.getNumSubscribers() || dt<=0 || dt>.02) {
      base=0; scan.points.clear(); return;
    }
    uint64_t ns=stamp.toNSec();
    if (!base || ns-base>=100000000ULL) {
      if (base && !scan.points.empty()) {
        scan.point_num=scan.points.size();
        lidar.publish(scan);
      }
      base=ns;
      scan.points.clear();
      scan.header.stamp=stamp;
      scan.header.frame_id="mid360";
      scan.timebase=ns;
    }
    const auto pose=body->WorldPose()*mount;
    // 200k beams/s nominal. Intersections are evaluated at the physics tick
    // (4 ms in this world); timestamps retain each beam's firing offset.
    const int count=std::max(1,int(std::round(dt*200000/stride)));
    for (int j=0;j<count;++j) {
      const auto& b=rays[index++%rays.size()];
      V axis=pose.Rot().RotateVector(b.axis);
      ray->SetPoints(pose.Pos()+.30*axis,pose.Pos()+40.0*axis);
      double dist=0;
      std::string name;
      ray->GetIntersection(dist,name);
      if (name.empty() || name.find("iris_depth_camera")!=std::string::npos) continue;
      const V point=b.axis*(dist+.30+.008*normal(rng));
      livox_ros_driver2::CustomPoint hit;
      hit.x=point.X(); hit.y=point.Y(); hit.z=point.Z();
      hit.offset_time=ns-base+uint32_t(dt*1e9*j/count);
      hit.reflectivity=100; hit.tag=0x10; hit.line=b.line;
      scan.points.push_back(hit);
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(Mid360)
}
