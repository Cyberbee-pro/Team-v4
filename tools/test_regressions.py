"""Small regression checks for offline reporting edge cases."""
import ast
from pathlib import Path

from arena_reporting import frontier_stop_reason


def test_no_frontier_on_last_iteration_is_not_iteration_limit():
    assert frontier_stop_reason(False,300)=='no reachable non-blacklisted frontier'


def test_iteration_limit_requires_all_iterations_to_finish():
    assert frontier_stop_reason(True,300)=='iteration limit'
    assert frontier_stop_reason(True,299) is None


def test_each_visual_reporter_creates_nested_results_directory():
    root=Path(__file__).resolve().parent
    for filename in ('compare_planners.py','reachability.py'):
        source=(root/filename).read_text()
        tree=ast.parse(source)
        mkdir_calls=[node for node in ast.walk(tree)
                     if isinstance(node,ast.Call)
                     and isinstance(node.func,ast.Attribute)
                     and node.func.attr=='mkdir']
        assert any({'parents':True,'exist_ok':True}.items()
                   <= {kw.arg:ast.literal_eval(kw.value) for kw in call.keywords}.items()
                   for call in mkdir_calls),filename
