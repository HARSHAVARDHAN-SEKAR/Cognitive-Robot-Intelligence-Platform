#!/usr/bin/env python3
"""Apply narrowly scoped changes to the previously inspected CI workflow."""
import argparse
from pathlib import Path

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--check',action='store_true'); a=p.parse_args()
path=Path('.github/workflows/ci.yml'); text=path.read_text()
changes=[
('pytest test/test_safety.py test/test_confidence.py -q','pytest test/test_safety.py test/test_confidence.py test/test_predictive_guard.py -q'),
('      - name: Run logic benchmarks (report only)','''      - name: Experiment analysis synthetic checks
        run: |
          set -e
          python scripts/pedestrian_prediction_experiment.py --self-test
          python scripts/pedestrian_benchmark.py self-test
          python scripts/analyze_pedestrian_interaction.py --self-test
          python scripts/analyze_estop_bag.py --self-test
          python scripts/test_watchdog_runtime.py --self-test
          python scripts/analyze_static_obstacle.py --self-test
          python scripts/test_watchdog_sim_motion.py --self-test
          python scripts/lidar_pedestrian_tracking.py --self-test

      - name: Run logic benchmarks (report only)'''),
('pip install --break-system-packages numpy pillow || true','pip install --break-system-packages numpy pillow'),
('rosdep update || true','rosdep update'),
('rosdep install --from-paths src --ignore-src -r -y || true','rosdep install --from-paths src --ignore-src -r -y'),
('colcon test --event-handlers console_cohesion+ || true','colcon test --event-handlers console_cohesion+ --return-code-on-test-failure'),
]
for old,new in changes:
    if text.count(old)!=1: raise SystemExit(f'Expected exactly one CI anchor: {old!r}; inspect workflow manually')
    text=text.replace(old,new,1)
if not a.check: path.write_text(text)
print('PASS: CI anchors verified'+('; no write' if a.check else '; workflow updated'))
