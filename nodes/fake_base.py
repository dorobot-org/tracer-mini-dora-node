#!/usr/bin/env python3
"""conformance double entry (driver agilex_tracer_v2 double.program): tracer_mini_node.double.fake_tracer_base."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tracer_mini_node.double.fake_tracer_base import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
