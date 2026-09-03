"""Score the shipping frontier planner against ground truth it cannot see.

    python3 tools/cavesim/run_eval.py --seeds 4 --goals 20

Every mission parameter is read from defect_detection.launch.xml, and every
mapping step is the code the robot runs. The only invented things are the
cave and the dropout model, and the dropout numbers are guesses until they
are fitted to recorded field captures -- so read the spread across dropout
settings, not any single absolute number.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cavesim import frontier, loop, metrics, rig as rig_module, world  # noqa: E402
from cavesim.dropout import DropoutModel  # noqa: E402
from cavesim.params import MissionParams  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', type=int, default=3)
    parser.add_argument('--goals', type=int, default=20)
    parser.add_argument('--decimate', type=int, default=4,
                        help='Render 424x240 / this. Speed for rays.')
    parser.add_argument('--sensor', default='guessed',
                        choices=('guessed', 'perfect', 'random'),
                        help='guessed: the placeholder dropout model. '
                             'perfect: no dropout, what a naive depth sim gives. '
                             'random: domain-randomised dropout per episode.')
    parser.add_argument('--json', type=Path, default=None)
    parser.add_argument('--png', type=Path, default=None)
    args = parser.parse_args(argv)

    params = MissionParams()
    frontier.heuristic_scores.decay = params.travel_decay
    rig = rig_module.Rig.placeholder(decimate=args.decimate)

    print(f'map {params.map_resolution} m | sensor {params.min_range}'
          f'-{params.max_range} m | radius {params.exploration_radius} m | '
          f'decay {params.travel_decay} m   (all from the launch file)')
    if not rig.calibrated:
        print('rig: PLACEHOLDER extrinsics/intrinsics -- not measured from Spot')
    print()

    rows = []
    for seed in range(args.seeds):
        rng = np.random.default_rng(1000 + seed)
        dropout = {
            'guessed': DropoutModel(),
            'perfect': DropoutModel.perfect(),
            'random': DropoutModel.randomised(rng),
        }[args.sensor]

        cave = world.generate(seed=seed)
        started = time.time()
        result = loop.run_episode(
            cave, rig, params, dropout, frontier.heuristic_scores,
            seed=seed, max_goals=args.goals,
        )
        score = metrics.evaluate(cave, result, params.exploration_radius)
        score['seed'] = seed
        score['seconds'] = round(time.time() - started, 1)
        rows.append(score)
        print(f"seed {seed}: coverage {score['coverage']:6.1%}  "
              f"phantom {score['phantom_free']:5.1%} "
              f"({score['phantom_m2']:5.1f} m2)  "
              f"lures {score['phantom_lures']:2d}  "
              f"travel {score['travel_m']:6.1f} m  "
              f"goals {score['goals']:2d}  "
              f"{score['m2_per_m_walked']:4.1f} m2/m  "
              f"[{score['seconds']}s]")
        if args.png and seed == 0:
            save_png(args.png, cave, result, params)

    print()
    summarise(rows)
    if args.json:
        args.json.write_text(json.dumps(rows, indent=2))
        print(f'\nwrote {args.json}')
    return 0


def summarise(rows):
    def mean(key):
        return sum(row[key] for row in rows) / len(rows)
    print(f"mean over {len(rows)} caves: coverage {mean('coverage'):.1%}  "
          f"phantom {mean('phantom_free'):.1%}  "
          f"lures {mean('phantom_lures'):.1f}  "
          f"travel {mean('travel_m'):.0f} m  "
          f"efficiency {mean('m2_per_m_walked'):.1f} m2 per m walked")


def save_png(path, cave, result, params):
    """Truth, map, and the difference between them -- the last is the point."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    from cavesim import metrics, realcode

    grid = result['grid']
    height, width = grid.shape
    resolution = result['resolution']
    cols, rows = np.meshgrid(np.arange(width), np.arange(height))
    world_x = result['grid_min_x'] + (cols + 0.5) * resolution
    world_y = result['grid_min_y'] + (rows + 0.5) * resolution
    cave_rows, cave_cols, inside = cave.cells(world_x, world_y)
    truth_open = cave.traversable()[cave_rows, cave_cols] & inside

    figure, axes = plt.subplots(1, 3, figsize=(17, 6))
    axes[0].imshow(truth_open, origin='lower', cmap='gray')
    axes[0].set_title('ground truth: white = traversable')

    picture = np.zeros(grid.shape + (3,), dtype=np.float32)
    picture[grid == realcode.UNKNOWN] = (0.45, 0.45, 0.48)
    picture[grid == realcode.FREE] = (1.0, 1.0, 1.0)
    picture[grid == realcode.OCCUPIED] = (0.05, 0.05, 0.05)
    axes[1].imshow(picture, origin='lower')
    axes[1].set_title(f"mapped: {result['goals']} goals, "
                      f"{result['travel_m']:.0f} m walked")

    score = metrics.evaluate(cave, result, params.exploration_radius)
    errors = np.zeros(grid.shape + (3,), dtype=np.float32)
    errors[:] = (0.12, 0.12, 0.14)
    errors[truth_open & (grid == realcode.FREE)] = (0.30, 0.30, 0.34)
    # Free space that is really solid rock: the dropout failure, made visible.
    errors[(grid == realcode.FREE) & ~truth_open] = (0.95, 0.25, 0.25)
    # Traversable ground the run never mapped.
    errors[truth_open & (grid != realcode.FREE)] = (0.25, 0.55, 0.95)
    axes[2].imshow(errors, origin='lower')
    axes[2].set_title(f"red = phantom free ({score['phantom_free']:.0%}), "
                      f"blue = missed ({1 - score['coverage']:.0%})")

    for axis in axes:
        axis.set_xticks([])
        axis.set_yticks([])
    figure.tight_layout()
    figure.savefig(path, dpi=110)
    plt.close(figure)


if __name__ == '__main__':
    raise SystemExit(main())
