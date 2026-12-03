// Copyright 2026 The behaviortree_ros2 Contributors
//
// Permission is hereby granted, free of charge, to any person obtaining a copy of this
// software and associated documentation files (the "Software"), to deal in the Software
// without restriction, including without limitation the rights to use, copy, modify,
// merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to the following
// conditions: The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
// INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
// PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
// HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
// CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR
// THE USE OR OTHER DEALINGS IN THE SOFTWARE.

#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <thread>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/tree_execution_server.hpp"

namespace
{
using namespace std::chrono_literals;
using ExecuteTree = btcpp_ros2_interfaces::action::ExecuteTree;

struct Probe
{
  std::atomic<int> starts{ 0 };
  std::atomic<int> halts{ 0 };
  std::atomic<int> completions{ 0 };
  bool throw_completion = false;
  bool throw_halt = false;
  bool throw_tick = true;
  bool user_abort = false;
  bool throw_nonstandard = false;
  std::atomic<int> completion_status{ -1 };
  std::atomic<bool> interrupted{ false };
};

class ThrowingNode : public BT::StatefulActionNode
{
public:
  ThrowingNode(const std::string& name, const BT::NodeConfig& config,
               std::shared_ptr<Probe> probe)
    : BT::StatefulActionNode(name, config), probe_(std::move(probe))
  {}

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus onStart() override
  {
    ++probe_->starts;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if(probe_->throw_tick)
    {
      if(probe_->throw_nonstandard)
      {
        throw 7;
      }
      throw std::runtime_error("injected tick failure");
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    ++probe_->halts;
    if(probe_->throw_halt)
    {
      throw std::runtime_error("injected halt failure");
    }
  }

private:
  std::shared_ptr<Probe> probe_;
};

class ProbeServer : public BT::TreeExecutionServer
{
public:
  ProbeServer(const rclcpp::Node::SharedPtr& node, std::shared_ptr<Probe> probe)
    : BT::TreeExecutionServer(node), probe_(std::move(probe))
  {
    executeRegistration();
  }

protected:
  void registerNodesIntoFactory(BT::BehaviorTreeFactory& factory) override
  {
    factory.registerBuilder<ThrowingNode>(
        "ThrowingNode",
        [probe = probe_](const std::string& name, const BT::NodeConfig& config) {
          return std::make_unique<ThrowingNode>(name, config, probe);
        });
    factory.registerBehaviorTreeFromText(R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="ExceptionTree"><ThrowingNode/></BehaviorTree>
        <BehaviorTree ID="SuccessTree"><AlwaysSuccess/></BehaviorTree>
        <BehaviorTree ID="FailureTree"><AlwaysFailure/></BehaviorTree>
      </root>)");
  }

  std::optional<BT::NodeStatus> onLoopAfterTick(BT::NodeStatus) override
  {
    if(probe_->user_abort)
    {
      return BT::NodeStatus::FAILURE;
    }
    return std::nullopt;
  }

  std::optional<std::string> onTreeExecutionCompleted(BT::NodeStatus status,
                                                      bool interrupted) override
  {
    ++probe_->completions;
    probe_->completion_status = static_cast<int>(status);
    probe_->interrupted = interrupted;
    if(probe_->throw_completion)
    {
      throw std::runtime_error("injected completion failure");
    }
    return std::nullopt;
  }

private:
  std::shared_ptr<Probe> probe_;
};

// Each case gets its own process so an escaping worker-thread exception is a
// reported regression, rather than terminating the entire gtest executable.
enum class Scenario
{
  Exception,
  UserAbort,
  Cancel,
  Success,
  Failure
};

void Exercise(Scenario scenario = Scenario::Exception, bool throw_completion = false,
              bool throw_halt = false, bool throw_nonstandard = false)
{
  rclcpp::init(0, nullptr);
  {
    auto probe = std::make_shared<Probe>();
    probe->throw_completion = throw_completion;
    probe->throw_halt = throw_halt;
    probe->user_abort = scenario == Scenario::UserAbort;
    probe->throw_tick = scenario == Scenario::Exception;
    probe->throw_nonstandard = throw_nonstandard;
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("action_name", "executor_exception_cleanup"),
        rclcpp::Parameter("groot2_port", 20000 + 2 * (getpid() % 10000)),
    });
    auto server_node = std::make_shared<rclcpp::Node>("exception_server", options);
    auto server = std::make_unique<ProbeServer>(server_node, probe);
    auto client_node = std::make_shared<rclcpp::Node>("exception_client");
    auto client = rclcpp_action::create_client<ExecuteTree>(client_node, "executor_"
                                                                         "exception_"
                                                                         "cleanup");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(server_node);
    executor.add_node(client_node);

    ASSERT_TRUE(client->wait_for_action_server(5s));
    ExecuteTree::Goal goal;
    goal.target_tree = scenario == Scenario::Success ? "SuccessTree" :
                       scenario == Scenario::Failure ? "FailureTree" :
                                                       "ExceptionTree";
    auto accepted = client->async_send_goal(goal);
    ASSERT_EQ(executor.spin_until_future_complete(accepted, 5s),
              rclcpp::FutureReturnCode::SUCCESS);
    auto goal_handle = accepted.get();
    ASSERT_NE(goal_handle, nullptr);
    auto result = client->async_get_result(goal_handle);
    if(scenario == Scenario::Cancel)
    {
      const auto deadline = std::chrono::steady_clock::now() + 5s;
      while(probe->starts.load() == 0 && std::chrono::steady_clock::now() < deadline)
      {
        executor.spin_some();
        std::this_thread::sleep_for(1ms);
      }
      ASSERT_EQ(probe->starts.load(), 1);
      auto canceled = client->async_cancel_goal(goal_handle);
      ASSERT_EQ(executor.spin_until_future_complete(canceled, 5s),
                rclcpp::FutureReturnCode::SUCCESS);
      ASSERT_EQ(canceled.get()->goals_canceling.size(), 1u);
    }
    ASSERT_EQ(executor.spin_until_future_complete(result, 5s),
              rclcpp::FutureReturnCode::SUCCESS);
    const auto expected_result =
        !throw_completion && !throw_halt && scenario == Scenario::Success ?
            rclcpp_action::ResultCode::SUCCEEDED :
        !throw_completion && !throw_halt && scenario == Scenario::Cancel ?
            rclcpp_action::ResultCode::CANCELED :
            rclcpp_action::ResultCode::ABORTED;
    EXPECT_EQ(result.get().code, expected_result);
    const auto expected_status =
        throw_completion || throw_halt || scenario == Scenario::Exception ||
                scenario == Scenario::UserAbort || scenario == Scenario::Failure ?
            BT::NodeStatus::FAILURE :
        scenario == Scenario::Cancel ? BT::NodeStatus::RUNNING :
                                       BT::NodeStatus::SUCCESS;
    EXPECT_EQ(result.get().result->node_status.status,
              static_cast<uint8_t>(expected_status));
    std::fprintf(stderr, "Observed result=%d starts=%d halts=%d completions=%d\n",
                 static_cast<int>(result.get().code), probe->starts.load(),
                 probe->halts.load(), probe->completions.load());
    const bool normal = scenario == Scenario::Success || scenario == Scenario::Failure;
    EXPECT_EQ(probe->starts.load(), normal ? 0 : 1);
    if(throw_halt)
    {
      EXPECT_GE(probe->halts.load(), 1);
    }
    if(!throw_halt)
    {
      EXPECT_EQ(probe->halts.load(), normal ? 0 : 1);
    }
    EXPECT_EQ(probe->completions.load(), 1);
    EXPECT_EQ(probe->interrupted.load(), !normal);
    EXPECT_EQ(probe->completion_status.load(),
              static_cast<int>(scenario == Scenario::Success ? BT::NodeStatus::SUCCESS :
                               scenario == Scenario::Cancel  ? BT::NodeStatus::RUNNING :
                                                               BT::NodeStatus::FAILURE));
    if(throw_completion)
    {
      EXPECT_NE(result.get().result->return_message.find("injected completion failure"),
                std::string::npos);
    }
    if(throw_halt)
    {
      EXPECT_NE(result.get().result->return_message.find("injected halt failure"),
                std::string::npos);
    }
    if(::testing::Test::HasFailure())
    {
      std::fflush(nullptr);
      std::_Exit(EXIT_FAILURE);
    }
    server.reset();
  }
  rclcpp::shutdown();
}
class RunningServer : public BT::TreeExecutionServer
{
public:
  RunningServer(const rclcpp::Node::SharedPtr& node, const std::shared_ptr<Probe>& probe)
    : BT::TreeExecutionServer(node)
  {
    executeRegistration();
    factory().registerBuilder<ThrowingNode>(
        "RunningNode", [probe](const std::string& name, const BT::NodeConfig& config) {
          return std::make_unique<ThrowingNode>(name, config, probe);
        });
    factory().registerBehaviorTreeFromText(R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="RunningTree"><RunningNode/></BehaviorTree>
      </root>)");
  }
};

void ExerciseActiveDestruction()
{
  // Bound a broken destructor join in the child process, not the whole suite.
  alarm(5);
  rclcpp::init(0, nullptr);
  auto probe = std::make_shared<Probe>();
  probe->throw_tick = false;
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("action_name", "executor_active_destruction"),
      rclcpp::Parameter("groot2_port", 20000 + 2 * (getpid() % 10000)),
  });
  auto server_node = std::make_shared<rclcpp::Node>("destruction_server", options);
  auto server = std::make_unique<RunningServer>(server_node, probe);
  auto client_node = std::make_shared<rclcpp::Node>("destruction_client");
  auto client = rclcpp_action::create_client<ExecuteTree>(client_node, "executor_active_"
                                                                       "destruction");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin([&]() { executor.spin(); });
  auto require = [](bool condition) {
    if(!condition)
    {
      std::_Exit(EXIT_FAILURE);
    }
  };
  require(client->wait_for_action_server(2s));
  ExecuteTree::Goal goal;
  goal.target_tree = "RunningTree";
  auto accepted = client->async_send_goal(goal);
  require(accepted.wait_for(2s) == std::future_status::ready);
  auto goal_handle = accepted.get();
  require(goal_handle != nullptr);
  auto result = client->async_get_result(goal_handle);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while(probe->starts.load() == 0 && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(1ms);
  }
  require(probe->starts.load() == 1);
  server.reset();
  require(result.wait_for(2s) == std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(probe->halts.load(), 1);
  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  alarm(0);
}
}  // namespace

TEST(ExecutorExceptionCleanup, DestroyRunningServerStopsAndJoinsWorker)
{
  EXPECT_EXIT(
      {
        ExerciseActiveDestruction();
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, CancelReturnsCanceledAndCompletesOnce)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Cancel);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, CancelCleanupExceptionReturnsAborted)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Cancel, true);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, NormalSuccessCompletesOnce)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Success);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, NormalFailureCompletesOnce)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Failure);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, NormalCompletionExceptionReturnsAborted)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Success, true);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, NonstandardExceptionReturnsAbortedAndCleansUp)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Exception, false, false, true);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, AbortCleanupDoesNotRepeatCompletionCallback)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::UserAbort, true);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, HaltExceptionStillCallsCompletionAndReturnsAborted)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Exception, false, true);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, CleanupExceptionStillReturnsAborted)
{
  EXPECT_EXIT(
      {
        Exercise(Scenario::Exception, true);
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, CompletionCallbackCalledExactlyOnce)
{
  EXPECT_EXIT(
      {
        Exercise();
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}

TEST(ExecutorExceptionCleanup, HaltCalledOnException)
{
  EXPECT_EXIT(
      {
        Exercise();
        std::_Exit(::testing::Test::HasFailure() ? EXIT_FAILURE : EXIT_SUCCESS);
      },
      ::testing::ExitedWithCode(EXIT_SUCCESS), "");
}
