"""Simulation-only runtime fixtures; no device entrypoints.

node.py is the chassis process of Dora Nav's offline integration graph (DORA_NAV-private#11, 5b4d81db:
tests/runtime_v2/graph.py prepare_graph(..., robot=TRACER_MINI) starts it as `python -m tests.runtime_v2.node --config
gen/chassis-wrapper.json --faults gen/chassis-faults.json`, PYTHONPATH this package). It runs the unchanged /2 runtime
on plant.py, the differential plant, under the contract of Dora Nav's tests/runtime_v2/README.md "Package robots".
nav_double.py plays the rest of that graph in process for the tests here (test_node.py, and
tests/test_execution_render_v2.py against a Dora Nav checkout); prepare_dora_nav.py prepares Dora Nav's graph in a
process of its own. Dora Nav's runtime runner does not take the Tracer yet (README "Not yet robot-neutral").
"""
