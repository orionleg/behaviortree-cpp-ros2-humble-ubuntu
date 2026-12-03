from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]
UTILS = (PACKAGE / "src" / "bt_utils.cpp").read_text(encoding="utf-8")
SERVER = (PACKAGE / "src" / "tree_execution_server.cpp").read_text(encoding="utf-8")


def test_individual_plugin_and_tree_load_failures_propagate():
    assert "throw;" in UTILS
    assert 'throw std::runtime_error("Plugin has no BehaviorTree registration symbol")' in UTILS
    assert "Failed to load BehaviorTree" in UTILS
    assert "Failed to load ROS Plugin" in UTILS
    assert "Configured BehaviorTree plugin directory is unavailable" in UTILS
    assert "Configured BehaviorTree XML directory is unavailable" in UTILS


def test_factory_is_replaced_only_after_complete_success():
    start = SERVER.index("void TreeExecutionServer::executeRegistration()")
    end = SERVER.index("rclcpp::node_interfaces", start)
    body = SERVER[start:end]
    assert "try" in body
    assert "catch(const std::exception& ex)" in body
    assert "Keeping the previously registered factory" in body
    assert body.index("RegisterBehaviorTrees") < body.index("p_->factory = std::move(replacement_factory);")
    catch_body = body.split("catch(const std::exception& ex)", 1)[1]
    assert "p_->factory =" not in catch_body
