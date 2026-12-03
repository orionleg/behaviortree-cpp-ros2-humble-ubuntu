from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "src" / "tree_execution_server.cpp"


def function_body(signature: str) -> str:
    source = SOURCE.read_text(encoding="utf-8")
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 0
    for index in range(brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[brace : index + 1]
    raise AssertionError("unterminated function")


def test_registration_reload_replaces_factory_by_pointer_after_loading():
    source = SOURCE.read_text(encoding="utf-8")
    body = function_body("void TreeExecutionServer::executeRegistration()")
    assert "std::unique_ptr<BT::BehaviorTreeFactory> factory;" in source
    assert "std::make_unique<BT::BehaviorTreeFactory>()" in body
    assert "RegisterPlugins(p_->params, *replacement_factory, node_);" in body
    assert "RegisterBehaviorTrees(p_->params, *replacement_factory, node_);" in body
    assert "p_->factory = std::move(replacement_factory);" in body
    assert "clearRegisteredBehaviorTrees" not in body
    assert body.index("RegisterPlugins(p_->params, *replacement_factory, node_);") < body.index(
        "p_->factory = std::move(replacement_factory);"
    )
    assert body.index("RegisterBehaviorTrees(p_->params, *replacement_factory, node_);") < body.index(
        "p_->factory = std::move(replacement_factory);"
    )
