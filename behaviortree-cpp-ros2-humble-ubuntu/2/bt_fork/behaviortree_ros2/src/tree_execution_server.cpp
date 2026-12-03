// Copyright 2024 Marq Rasmussen
//
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
// documentation files (the "Software"), to deal in the Software without restriction, including without limitation the
// rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to the following conditions: The above copyright
// notice and this permission notice shall be included in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE
// WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
// COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
// OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4244)
#include <thread>
#pragma warning(pop)
#else
#include <thread>
#endif

// auto-generated header, created by generate_parameter_library
#include "behaviortree_ros2/bt_executor_parameters.hpp"
#include "behaviortree_ros2/tree_execution_server.hpp"
#include "behaviortree_ros2/bt_utils.hpp"

#include "behaviortree_cpp/loggers/groot2_publisher.h"

#include <atomic>

// generated file
#include "behaviortree_ros2/bt_executor_parameters.hpp"
namespace
{
static const auto kLogger = rclcpp::get_logger("bt_action_server");
}

namespace BT
{

struct TreeExecutionServer::Pimpl
{
  rclcpp_action::Server<ExecuteTree>::SharedPtr action_server;
  std::thread action_thread;
  std::atomic_bool stop_requested{false};

  std::shared_ptr<bt_server::ParamListener> param_listener;
  bt_server::Params params;

  std::unique_ptr<BT::BehaviorTreeFactory> factory;
  std::shared_ptr<BT::Groot2Publisher> groot_publisher;

  std::string tree_name;
  std::string payload;
  BT::Tree tree;
  BT::Blackboard::Ptr global_blackboard;
  bool factory_initialized_ = false;

  rclcpp::WallTimer<rclcpp::VoidCallbackType>::SharedPtr single_shot_timer;
};

TreeExecutionServer::TreeExecutionServer(const rclcpp::Node::SharedPtr& node)
  : p_(new Pimpl), node_(node)
{
  p_->factory = std::make_unique<BT::BehaviorTreeFactory>();
  p_->param_listener = std::make_shared<bt_server::ParamListener>(node_);
  p_->params = p_->param_listener->get_params();
  p_->global_blackboard = BT::Blackboard::create();

  // create the action server
  const auto action_name = p_->params.action_name;
  RCLCPP_INFO(kLogger, "Starting Action Server: %s", action_name.c_str());
  p_->action_server = rclcpp_action::create_server<ExecuteTree>(
      node_, action_name,
      [this](const rclcpp_action::GoalUUID& uuid,
             std::shared_ptr<const ExecuteTree::Goal> goal) {
        return handle_goal(uuid, std::move(goal));
      },
      [this](const std::shared_ptr<GoalHandleExecuteTree> goal_handle) {
        return handle_cancel(std::move(goal_handle));
      },
      [this](const std::shared_ptr<GoalHandleExecuteTree> goal_handle) {
        handle_accepted(std::move(goal_handle));
      });

  // we use a wall timer to run asynchronously executeRegistration();
  rclcpp::VoidCallbackType callback = [this]() {
    if(!p_->factory_initialized_)
    {
      executeRegistration();
    }
    // we must cancel the timer after the first execution
    p_->single_shot_timer->cancel();
  };

  p_->single_shot_timer =
      node_->create_wall_timer(std::chrono::milliseconds(1), callback);
}

TreeExecutionServer::~TreeExecutionServer()
{
  p_->stop_requested.store(true);
  if(p_->action_thread.joinable())
  {
    p_->action_thread.join();
  }
}

void TreeExecutionServer::executeRegistration()
{
  p_->params = p_->param_listener->get_params();

  try
  {
    // Build the replacement completely before releasing the current factory.
    auto replacement_factory = std::make_unique<BT::BehaviorTreeFactory>();
    registerNodesIntoFactory(*replacement_factory);
    RegisterPlugins(p_->params, *replacement_factory, node_);
    RegisterBehaviorTrees(p_->params, *replacement_factory, node_);
    p_->factory = std::move(replacement_factory);
    p_->factory_initialized_ = true;
  }
  catch(const std::exception& ex)
  {
    RCLCPP_ERROR(kLogger,
                 "BehaviorTree registration failed; Keeping the previously registered factory: %s",
                 ex.what());
  }
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
TreeExecutionServer::get_node_base_interface()
{
  return node_->get_node_base_interface();
}

rclcpp::Node::SharedPtr TreeExecutionServer::node()
{
  return node_;
}

rclcpp_action::GoalResponse
TreeExecutionServer::handle_goal(const rclcpp_action::GoalUUID& /* uuid */,
                                 std::shared_ptr<const ExecuteTree::Goal> goal)
{
  RCLCPP_INFO(kLogger, "Received goal request to execute Behavior Tree: %s",
              goal->target_tree.c_str());

  if(!onGoalReceived(goal->target_tree, goal->payload))
  {
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse TreeExecutionServer::handle_cancel(
    const std::shared_ptr<GoalHandleExecuteTree> goal_handle)
{
  RCLCPP_INFO(kLogger, "Received request to cancel goal");
  if(!goal_handle->is_active())
  {
    RCLCPP_WARN(kLogger, "Rejecting request to cancel goal because the server is not "
                         "processing one.");
    return rclcpp_action::CancelResponse::REJECT;
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void TreeExecutionServer::handle_accepted(
    const std::shared_ptr<GoalHandleExecuteTree> goal_handle)
{
  // Join the previous execute thread before replacing it with a new one
  if(p_->action_thread.joinable())
  {
    p_->action_thread.join();
  }
  // To avoid blocking the executor start a new thread to process the goal
  p_->action_thread = std::thread{ [=]() { execute(goal_handle); } };
}

void TreeExecutionServer::execute(
    const std::shared_ptr<GoalHandleExecuteTree> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  auto action_result = std::make_shared<ExecuteTree::Result>();

  enum class TerminalState { Succeeded, Aborted, Canceled };
  auto terminal_state = TerminalState::Aborted;
  bool tree_created = false;
  bool cleanup_done = false;
  bool cleanup_failed = false;
  bool interrupted = true;
  std::string finish_message;

  // Mark cleanup before invoking user code: a throwing callback must not be retried.
  auto cleanup = [&](BT::NodeStatus final_status, bool was_interrupted,
                     const std::string& message) {
    if(cleanup_done)
    {
      return;
    }
    cleanup_done = true;
    std::string cleanup_errors;
    auto record_failure = [&](const std::string& error) {
      cleanup_failed = true;
      cleanup_errors += "; " + error;
      RCLCPP_ERROR(kLogger, "%s", error.c_str());
    };

    bool halt_failed = false;
    if(tree_created)
    {
      try
      {
        p_->tree.haltTree();
      }
      catch(const std::exception& ex)
      {
        halt_failed = true;
        record_failure(std::string("haltTree exception: ") + ex.what());
      }
      catch(...)
      {
        halt_failed = true;
        record_failure("haltTree exception: unknown exception");
      }
      if(cleanup_failed)
      {
        // A failed parent halt can leave other children running. Attempt each
        // independently; one throwing node must not skip the remaining nodes.
        p_->tree.applyVisitor([&](BT::TreeNode* node) {
          if(node->status() != BT::NodeStatus::RUNNING)
          {
            return;
          }
          try
          {
            node->haltNode();
          }
          catch(const std::exception& ex)
          {
            record_failure(std::string("node halt exception: ") + ex.what());
          }
          catch(...)
          {
            record_failure("node halt exception: unknown exception");
          }
        });
      }
    }

    action_result->return_message = message;
    try
    {
      if(auto msg = onTreeExecutionCompleted(final_status, was_interrupted))
      {
        action_result->return_message = msg.value();
      }
    }
    catch(const std::exception& ex)
    {
      record_failure(std::string("completion callback exception: ") + ex.what());
    }
    catch(...)
    {
      record_failure("completion callback exception: unknown exception");
    }
    action_result->return_message += cleanup_errors;
    if(halt_failed)
    {
      // Tree::~Tree() calls haltTree() without an exception guard. After all
      // nodes have been attempted and the completion hook has run, release the
      // failed tree explicitly so its destructor cannot invoke throwing halt.
      p_->groot_publisher.reset();
      p_->tree.subtrees.clear();
      p_->tree.manifests.clear();
    }
    if(cleanup_failed)
    {
      final_status = BT::NodeStatus::FAILURE;
    }
    action_result->node_status = ConvertNodeStatus(final_status);
  };

  // Loop until something happens with ROS or the node completes.
  try
  {
    // Before executing check if we have new Behaviors or Subtrees to reload.
    if(p_->param_listener->is_old(p_->params))
    {
      executeRegistration();
    }
    // This blackboard will be owned by "MainTree". It parent is p_->global_blackboard
    auto root_blackboard = BT::Blackboard::create(p_->global_blackboard);

    p_->tree = p_->factory->createTree(goal->target_tree, root_blackboard);
    tree_created = true;
    p_->tree_name = goal->target_tree;
    p_->payload = goal->payload;

    // call user defined function after the tree has been created
    onTreeCreated(p_->tree);
    p_->groot_publisher.reset();
    p_->groot_publisher =
        std::make_shared<BT::Groot2Publisher>(p_->tree, p_->params.groot2_port);

    // Loop until the tree is done or a cancel is requested
    const auto period =
        std::chrono::milliseconds(static_cast<int>(1000.0 / p_->params.tick_frequency));
    auto loop_deadline = std::chrono::steady_clock::now() + period;

    while(rclcpp::ok() && status == BT::NodeStatus::RUNNING)
    {
      if(p_->stop_requested.load())
      {
        status = BT::NodeStatus::FAILURE;
        finish_message = "Action Server shutting down and halting Behavior Tree";
        break;
      }
      if(goal_handle->is_canceling())
      {
        terminal_state = TerminalState::Canceled;
        finish_message = "Action Server canceling and halting Behavior Tree";
        break;
      }

      // tick the tree once and publish the action feedback
      status = p_->tree.tickExactlyOnce();

      if(const auto res = onLoopAfterTick(status); res.has_value())
      {
        status = res.value();
        finish_message = "Action Server aborted by onLoopAfterTick()";
        break;
      }

      if(const auto res = onLoopFeedback(); res.has_value())
      {
        auto feedback = std::make_shared<ExecuteTree::Feedback>();
        feedback->message = res.value();
        goal_handle->publish_feedback(feedback);
      }

      const auto now = std::chrono::steady_clock::now();
      if(now < loop_deadline)
      {
        p_->tree.sleep(std::chrono::duration_cast<std::chrono::system_clock::duration>(
            loop_deadline - now));
      }
      loop_deadline += period;
    }
    if(finish_message.empty())
    {
      interrupted = status == BT::NodeStatus::RUNNING;
      terminal_state = status == BT::NodeStatus::SUCCESS ?
                           TerminalState::Succeeded : TerminalState::Aborted;
      finish_message = std::string("Tree finished with status: ") + BT::toStr(status);
    }
  }
  catch(const std::exception& ex)
  {
    finish_message = std::string("Behavior Tree exception:") + ex.what();
    status = BT::NodeStatus::FAILURE;
  }
  catch(...)
  {
    finish_message = "Behavior Tree exception: unknown exception";
    status = BT::NodeStatus::FAILURE;
  }

  cleanup(status, interrupted, finish_message);
  if(cleanup_failed)
  {
    terminal_state = TerminalState::Aborted;
  }
  if(terminal_state == TerminalState::Succeeded)
  {
    RCLCPP_INFO(kLogger, "%s", action_result->return_message.c_str());
    goal_handle->succeed(action_result);
  }
  else if(terminal_state == TerminalState::Canceled)
  {
    RCLCPP_WARN(kLogger, "%s", action_result->return_message.c_str());
    goal_handle->canceled(action_result);
  }
  else
  {
    RCLCPP_ERROR(kLogger, "%s", action_result->return_message.c_str());
    goal_handle->abort(action_result);
  }
}

const std::string& TreeExecutionServer::treeName() const
{
  return p_->tree_name;
}

const std::string& TreeExecutionServer::goalPayload() const
{
  return p_->payload;
}

const BT::Tree& TreeExecutionServer::tree() const
{
  return p_->tree;
}

BT::Blackboard::Ptr TreeExecutionServer::globalBlackboard()
{
  return p_->global_blackboard;
}

BT::BehaviorTreeFactory& TreeExecutionServer::factory()
{
  return *p_->factory;
}

}  // namespace BT
