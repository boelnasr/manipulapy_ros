// The plugin against an in-process fake SolveIK service and MoveIt's Panda model.
#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <manipulapy_msgs/srv/solve_ik.hpp>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <srdfdom/model.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <urdf_parser/urdf_parser.h>

using SolveIK = manipulapy_msgs::srv::SolveIK;
using Code = moveit_msgs::msg::MoveItErrorCodes;
using Joints = std::vector<double>;
using Pose = geometry_msgs::msg::Pose;

namespace
{
const Joints READY{ 0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785 };

std::string capture(const std::string& command)
{
  std::string output;
  std::unique_ptr<FILE, int (*)(FILE*)> pipe(popen(command.c_str(), "r"), pclose);
  char buffer[4096];
  while (pipe && fgets(buffer, sizeof(buffer), pipe.get()))
    output += buffer;
  return output;
}

moveit::core::RobotModelConstPtr model()
{
  static const moveit::core::RobotModelConstPtr instance = [] {
    const std::string config =
        ament_index_cpp::get_package_share_directory("moveit_resources_panda_moveit_config") + "/config/";
    auto urdf = urdf::parseURDF(capture("xacro " + config + "panda.urdf.xacro"));
    auto srdf = std::make_shared<srdf::Model>();
    if (!urdf || !srdf->initFile(*urdf, config + "panda.srdf"))
      throw std::runtime_error("cannot load the Panda model");
    return std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  }();
  return instance;
}

Pose tipPose(const Joints& q, const std::string& link = "panda_link8")
{
  moveit::core::RobotState state(model());
  state.setToDefaultValues();
  state.setJointGroupPositions(model()->getJointModelGroup("panda_arm"), q);
  state.update();
  return tf2::toMsg(state.getGlobalLinkTransform("panda_link0").inverse() * state.getGlobalLinkTransform(link));
}

SolveIK::Response reply(const Joints& solution, uint8_t status = SolveIK::Response::SUCCESS)
{
  SolveIK::Response response;
  response.status = status;
  response.solution = solution;
  return response;
}

// std::nullopt means "never answer", like a hung node.
using Handler = std::function<std::optional<SolveIK::Response>(const SolveIK::Request&)>;

class FakeSolver
{
public:
  explicit FakeSolver(Handler handler) : handler_(std::move(handler))
  {
    node_ = std::make_shared<rclcpp::Node>("manipulapy_node");
    service_ = node_->create_service<SolveIK>(
        "/manipulapy_node/solve_ik", [this](std::shared_ptr<rclcpp::Service<SolveIK>> service,
                                            std::shared_ptr<rmw_request_id_t> id, SolveIK::Request::SharedPtr request) {
          std::optional<SolveIK::Response> response;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back(*request);
            response = handler_(*request);
          }
          if (response)
            service->send_response(*id, *response);
        });
    executor_.add_node(node_);
    thread_ = std::thread([this] {
      while (!stop_)
        executor_.spin_once(std::chrono::milliseconds(20));
    });
  }

  ~FakeSolver()
  {
    stop_ = true;
    thread_.join();
  }

  std::vector<SolveIK::Request> requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

private:
  Handler handler_;
  std::mutex mutex_;
  std::vector<SolveIK::Request> requests_;
  std::atomic<bool> stop_{ false };
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<SolveIK>::SharedPtr service_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

pluginlib::ClassLoader<kinematics::KinematicsBase>& loader()
{
  static pluginlib::ClassLoader<kinematics::KinematicsBase> instance("moveit_core", "kinematics::KinematicsBase");
  return instance;
}

double seconds(const std::function<void()>& call)
{
  const auto start = std::chrono::steady_clock::now();
  call();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

class PluginTest : public testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("fake_move_group");  // deliberately never spun
  }

  // Start the fake first, so that initialize() finds it.
  void start(Handler handler)
  {
    fake_ = std::make_unique<FakeSolver>(std::move(handler));
    load();
  }

  void load()
  {
    plugin_ = loader().createUniqueInstance("manipulapy_kinematics_plugin/ManipulaPyKinematicsPlugin");
    ASSERT_TRUE(plugin_->initialize(node_, *model(), "panda_arm", "panda_link0", { "panda_link8" }, 0.005));
  }

  bool search(const Joints& seed, double timeout, const kinematics::KinematicsBase::IKCallbackFn& callback = {},
              const Joints& consistency = {})
  {
    solution_.clear();
    return plugin_->searchPositionIK(tipPose(READY), seed, timeout, consistency, solution_, callback, code_);
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<FakeSolver> fake_;
  pluginlib::UniquePtr<kinematics::KinematicsBase> plugin_;
  Joints solution_;
  Code code_;
};

Handler always(const SolveIK::Response& response)
{
  return [response](const SolveIK::Request&) { return response; };
}
}  // namespace

TEST_F(PluginTest, loadsAndDescribesTheChain)
{
  start(always(reply(READY)));
  EXPECT_EQ(plugin_->getJointNames(), model()->getJointModelGroup("panda_arm")->getActiveJointModelNames());
  EXPECT_EQ(plugin_->getJointNames().size(), 7u);
  EXPECT_EQ(plugin_->getLinkNames(), std::vector<std::string>{ "panda_link8" });
  EXPECT_EQ(plugin_->getBaseFrame(), "panda_link0");
}

TEST_F(PluginTest, everyOverloadAcceptsAValidSolution)
{
  start(always(reply(READY)));
  const Pose target = tipPose(READY);
  const auto accept = [](const Pose&, const Joints&, Code& code) { code.val = Code::SUCCESS; };
  Joints solution;
  Code code;

  EXPECT_TRUE(plugin_->searchPositionIK(target, READY, 0.5, solution, code));
  EXPECT_TRUE(plugin_->searchPositionIK(target, READY, 0.5, Joints(7, 0.1), solution, code));
  EXPECT_TRUE(plugin_->searchPositionIK(target, READY, 0.5, solution, accept, code));
  EXPECT_TRUE(plugin_->searchPositionIK(target, READY, 0.5, Joints(7, 0.1), solution, accept, code));
  EXPECT_EQ(solution, READY);
  EXPECT_EQ(code.val, Code::SUCCESS);
  EXPECT_TRUE(plugin_->getPositionIK(target, READY, solution, code));

  const auto requests = fake_->requests();
  ASSERT_EQ(requests.size(), 5u);
  EXPECT_EQ(requests[0].target_pose.header.frame_id, "panda_link0");
  EXPECT_EQ(requests[0].target_pose.pose, target);
  EXPECT_EQ(requests[0].joint_names, plugin_->getJointNames());
  EXPECT_EQ(requests[0].seed, READY);
  EXPECT_GT(requests[0].timeout, 0.4);
  EXPECT_LE(requests[0].timeout, 0.5);
  EXPECT_GT(requests[0].target_pose.header.stamp.sec, 0);
  // getPositionIK: a single attempt, which must not be able to expire
  EXPECT_LE(requests[4].timeout, 0.0);
  EXPECT_EQ(requests[4].target_pose.header.stamp.sec, 0);
}

TEST_F(PluginTest, callbackRejectionRetriesFromRandomSeeds)
{
  start(always(reply(READY)));
  int calls = 0;
  EXPECT_TRUE(search(READY, 2.0, [&](const Pose&, const Joints&, Code& code) {
    code.val = ++calls < 3 ? Code::NO_IK_SOLUTION : Code::SUCCESS;
  }));
  EXPECT_EQ(code_.val, Code::SUCCESS);

  const auto requests = fake_->requests();
  ASSERT_EQ(requests.size(), 3u);
  EXPECT_EQ(requests[0].seed, READY);
  EXPECT_NE(requests[1].seed, READY);
  EXPECT_NE(requests[2].seed, requests[1].seed);
  EXPECT_TRUE(model()->getJointModelGroup("panda_arm")->satisfiesPositionBounds(requests[1].seed.data()));
  EXPECT_LT(requests[2].timeout, requests[0].timeout);
}

TEST_F(PluginTest, endlessRejectionTimesOut)
{
  start(always(reply(READY)));
  const double elapsed = seconds([&] {
    EXPECT_FALSE(search(READY, 0.2, [](const Pose&, const Joints&, Code& code) { code.val = Code::NO_IK_SOLUTION; }));
  });
  EXPECT_EQ(code_.val, Code::TIMED_OUT);
  EXPECT_GE(elapsed, 0.2);
  EXPECT_LT(elapsed, 0.4);
  EXPECT_GT(fake_->requests().size(), 1u);
}

TEST_F(PluginTest, getPositionIKDoesNotReseed)
{
  Joints wound = READY;
  wound[6] += 2.0 * M_PI;  // same pose, outside the joint limits
  start(always(reply(wound)));
  Joints solution;
  EXPECT_FALSE(plugin_->getPositionIK(tipPose(READY), READY, solution, code_));
  EXPECT_EQ(code_.val, Code::TIMED_OUT);
  EXPECT_EQ(fake_->requests().size(), 1u);
}

TEST_F(PluginTest, consistencyLimits)
{
  start(always(reply(READY)));
  Joints seed = READY;
  seed[0] += 0.5;
  EXPECT_TRUE(search(seed, 0.5, {}, Joints(7, 0.6)));

  const size_t before = fake_->requests().size();
  EXPECT_FALSE(search(seed, 0.2, {}, Joints(7, 0.1)));
  EXPECT_EQ(code_.val, Code::TIMED_OUT);
  const auto requests = fake_->requests();
  ASSERT_GT(requests.size(), before + 1);
  for (size_t i = before + 1; i < requests.size(); ++i)  // reseeded near the caller's seed
    for (size_t j = 0; j < 7; ++j)
      EXPECT_NEAR(requests[i].seed[j], seed[j], 0.1 + 1e-9);

  EXPECT_FALSE(search(seed, 0.2, {}, Joints(3, 0.1)));
  EXPECT_EQ(code_.val, Code::FAILURE);
}

TEST_F(PluginTest, outOfBoundsSolutionIsRetried)
{
  Joints wound = READY;
  wound[6] += 2.0 * M_PI;
  int calls = 0;
  start([&calls, wound](const SolveIK::Request&) { return reply(++calls == 1 ? wound : READY); });
  EXPECT_TRUE(search(READY, 1.0));
  EXPECT_EQ(solution_, READY);
  EXPECT_EQ(fake_->requests().size(), 2u);
}

TEST_F(PluginTest, wrongRobotGuard)
{
  Joints other = READY;
  other[0] += 0.1;
  Joints nan = READY;
  nan[2] = std::nan("");
  for (const Joints& answer : { other, nan, Joints(6, 0.0) })
  {
    start(always(reply(answer)));
    EXPECT_FALSE(search(READY, 0.5));
    EXPECT_EQ(code_.val, Code::FAILURE);
    EXPECT_TRUE(solution_.empty());
    EXPECT_EQ(fake_->requests().size(), 1u);
    fake_.reset();
  }
}

TEST_F(PluginTest, serviceStatusBecomesErrorCode)
{
  const std::vector<std::pair<uint8_t, int>> table{ { SolveIK::Response::NO_SOLUTION, Code::NO_IK_SOLUTION },
                                                    { SolveIK::Response::INVALID_REQUEST, Code::FAILURE },
                                                    { SolveIK::Response::EXPIRED, Code::TIMED_OUT } };
  for (const auto& [status, expected] : table)
  {
    start(always(reply({}, status)));
    EXPECT_FALSE(search(READY, 0.5));
    EXPECT_EQ(code_.val, expected) << "status " << int(status);
    EXPECT_EQ(fake_->requests().size(), 1u);
    fake_.reset();
  }
}

TEST_F(PluginTest, noSolutionAfterRejectionIsATimeout)
{
  int calls = 0;
  start([&calls](const SolveIK::Request&) {
    return ++calls == 1 ? reply(READY) : reply({}, SolveIK::Response::NO_SOLUTION);
  });
  EXPECT_FALSE(search(READY, 0.5, [](const Pose&, const Joints&, Code& code) { code.val = Code::NO_IK_SOLUTION; }));
  EXPECT_EQ(code_.val, Code::TIMED_OUT);
}

TEST_F(PluginTest, hungServiceTimesOut)
{
  start([](const SolveIK::Request&) { return std::nullopt; });
  double elapsed = seconds([&] { EXPECT_FALSE(search(READY, 0.2)); });
  EXPECT_EQ(code_.val, Code::TIMED_OUT);
  EXPECT_GE(elapsed, 0.2);
  EXPECT_LT(elapsed, 0.4);

  // no timeout argument: wait for the configured solver timeout
  plugin_->setDefaultTimeout(0.3);
  Joints solution;
  elapsed = seconds([&] { EXPECT_FALSE(plugin_->getPositionIK(tipPose(READY), READY, solution, code_)); });
  EXPECT_EQ(code_.val, Code::TIMED_OUT);
  EXPECT_GE(elapsed, 0.3);
  EXPECT_LT(elapsed, 0.5);
}

TEST_F(PluginTest, missingThenStartedThenRestartedService)
{
  load();  // no service yet: initialize() still succeeds
  const auto expectFailure = [&] {
    const double elapsed = seconds([&] { EXPECT_FALSE(search(READY, 0.2)); });
    EXPECT_EQ(code_.val, Code::FAILURE);
    EXPECT_LT(elapsed, 0.4);
  };
  expectFailure();

  fake_ = std::make_unique<FakeSolver>(always(reply(READY)));
  EXPECT_TRUE(search(READY, 1.0));

  fake_.reset();
  expectFailure();

  fake_ = std::make_unique<FakeSolver>(always(reply(READY)));
  EXPECT_TRUE(search(READY, 1.0));
}

TEST_F(PluginTest, fourThreadsAtOnce)
{
  // echo the seed, so that each thread can tell its own answer from another's
  start([](const SolveIK::Request& request) { return reply(request.seed); });
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t)
    threads.emplace_back([this, t] {
      Joints q = READY;
      q[0] += 0.2 * t;
      const Pose target = tipPose(q);
      for (int i = 0; i < 25; ++i)
      {
        Joints solution;
        Code code;
        EXPECT_TRUE(plugin_->searchPositionIK(target, q, 1.0, solution, code)) << "code " << code.val;
        EXPECT_EQ(solution, q);
      }
    });
  for (auto& thread : threads)
    thread.join();
}

TEST_F(PluginTest, forwardKinematicsMatchesRobotState)
{
  start(always(reply(READY)));
  std::vector<Pose> poses;
  ASSERT_TRUE(plugin_->getPositionFK({ "panda_link4", "panda_link8" }, READY, poses));
  ASSERT_EQ(poses.size(), 2u);
  EXPECT_EQ(poses[0], tipPose(READY, "panda_link4"));
  EXPECT_EQ(poses[1], tipPose(READY));
  EXPECT_NEAR(poses[1].position.x, 0.3070, 1e-3);
  EXPECT_NEAR(poses[1].position.z, 0.5903, 1e-3);
  EXPECT_FALSE(plugin_->getPositionFK({ "no_such_link" }, READY, poses));
  EXPECT_FALSE(plugin_->getPositionFK({ "panda_link8" }, Joints(3, 0.0), poses));
  EXPECT_TRUE(fake_->requests().empty());
}

TEST_F(PluginTest, unsupportedGroupsAreRefused)
{
  auto plugin = loader().createUniqueInstance("manipulapy_kinematics_plugin/ManipulaPyKinematicsPlugin");
  EXPECT_FALSE(plugin->initialize(node_, *model(), "panda_arm", "panda_link0", { "panda_link8", "panda_link7" }, 0.005));
  EXPECT_FALSE(plugin->initialize(node_, *model(), "panda_arm_hand", "panda_link0", { "panda_link8" }, 0.005));
  EXPECT_FALSE(plugin->initialize(node_, *model(), "no_such_group", "panda_link0", { "panda_link8" }, 0.005));
  EXPECT_FALSE(plugin->initialize(node_, *model(), "panda_arm", "panda_link0", { "no_such_link" }, 0.005));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
