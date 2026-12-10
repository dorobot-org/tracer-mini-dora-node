"""Prepares Dora Nav's offline integration graph of the Tracer Mini: tests/runtime_v2/graph.py
prepare_graph(..., robot=TRACER_MINI) of DORA_NAV-private#11 (5b4d81db).

    python -I prepare_dora_nav.py NAV PACKAGE OUT CASE [HUNTER]

writes OUT/graph (dataflow.yaml, prepared.json, gen/chassis-wrapper.json, gen/chassis-faults.json, ...) and prints
{"graph": ..., "stand_in_binaries": ...} as one JSON line. It runs in Dora Nav's import space, as a process of its
own: Dora Nav's tests package has the name of this package's, and -I keeps both off sys.path but NAV.

prepare_graph hashes the launch binaries of NAV/build-execution-v2 and never runs them. When that build is
incomplete (no CMake build on this host), the graph is prepared over OUT/nav-view: NAV's entries as symlinks and
empty stand-in binaries, so only the binaries' hashes in prepared.json differ. HUNTER is the source doubles'
PYTHONPATH entry, only written into the dataflow (default OUT/no-hunter). Files only: nothing is launched."""
import json
import sys
from pathlib import Path


def main(nav, package, out, case, hunter=None):
    nav, package, out = Path(nav).resolve(), Path(package).resolve(), Path(out).resolve()
    sys.path.insert(0, str(nav))
    from tests.runtime_v2.graph import TRACER_MINI, prepare_graph
    binaries = list(TRACER_MINI.binaries().values())
    root = nav
    if not all((nav / 'build-execution-v2' / rel).is_file() for rel in binaries):
        root = out / 'nav-view'
        root.mkdir(parents=True)
        for entry in nav.iterdir():
            if entry.name != 'build-execution-v2':
                (root / entry.name).symlink_to(entry)
        for rel in binaries:
            stand_in = root / 'build-execution-v2' / rel
            stand_in.parent.mkdir(parents=True, exist_ok=True)
            stand_in.write_bytes(b'')
    paths = dict(nav_root=root, hunter_root=Path(hunter) if hunter else out / 'no-hunter',
                 node_python=Path(sys.executable), tracer_root=package)
    scenario = dict(run_id='tracer-' + case, case=case, ports=dict(execution=22201, operator=22202, websocket=22203),
                    token='offline-test')
    prepare_graph(out / 'graph', paths, scenario, robot=TRACER_MINI)
    print(json.dumps(dict(graph=str(out / 'graph'), stand_in_binaries=root != nav)))


if __name__ == '__main__':
    if len(sys.argv) not in (5, 6):
        raise SystemExit(__doc__)
    main(*sys.argv[1:])
