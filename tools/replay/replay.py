#!/usr/bin/env python3
"""Look at a recorded mission, or turn one into something presentable.

    python3 tools/replay/replay.py SESSION --info
    python3 tools/replay/replay.py SESSION --ply out.ply
    python3 tools/replay/replay.py SESSION --frames out/ --fps 10
    python3 tools/replay/replay.py SESSION --still out.png

Runs anywhere - no ROS, no Spot SDK, no GPU. numpy is required;
matplotlib is needed only for the image output.

Three ways to look at a session, for three different jobs:

  --ply     one merged cloud for CloudCompare, MeshLab, Blender or
            Open3D. This is the one to hand a surveyor, and the one to
            measure against.
  --frames  a PNG per frame, so the map filling in becomes an animation.
            This is the one for a presentation.
  --still   a single top-down figure: what was seen, and where the robot
            walked to see it.
"""
import argparse
from pathlib import Path
import sys

import numpy as np

sys.path.insert(
    0, str(Path(__file__).resolve().parents[2] / 'src' / 'defect_detection')
)

from defect_detection.field.cloud_session import (  # noqa: E402
    SessionReader,
    height_colors,
    voxel_downsample,
    write_ply,
)

CAMERAS = ('frontleft', 'frontright', 'left', 'right', 'back')


def describe(reader):
    print(f'session   {reader.directory}')
    for key in sorted(reader.meta):
        print(f'  {key:24s} {reader.meta[key]}')
    print(f'  {"frames":24s} {len(reader)}')
    if len(reader) == 0:
        return

    counts = np.array([e['count'] for e in reader.index])
    print(f'  {"points":24s} {counts.sum():,} '
          f'({counts.min()}-{counts.max()} per frame)')

    stamps = np.array([e['stamp'] for e in reader.index])
    span = float(stamps.max() - stamps.min())
    print(f'  {"duration":24s} {span:.0f} s '
          f'({len(reader) / max(span, 1e-6):.1f} frames/s)')

    traj = reader.trajectory()
    if len(traj) > 1:
        walked = float(
            np.linalg.norm(np.diff(traj[:, :2], axis=0), axis=1).sum())
        print(f'  {"walked":24s} {walked:.1f} m')
        print(f'  {"start":24s} x={traj[0, 0]:.2f}, y={traj[0, 1]:.2f}')
        print(f'  {"end":24s} x={traj[-1, 0]:.2f}, y={traj[-1, 1]:.2f}')
    else:
        print(f'  {"walked":24s} no poses recorded')

    sample = reader.frame(len(reader) // 2)
    if len(sample):
        seen = sorted({int(c) for c in sample[:, 3] if c >= 0})
        named = ', '.join(
            CAMERAS[c] if c < len(CAMERAS) else str(c) for c in seen)
        print(f'  {"cameras in mid frame":24s} {named or "unlabelled"}')


def export_ply(reader, path, voxel, step, color_by, include_rays):
    points = reader.accumulate(
        voxel_size=voxel, obstacles_only=not include_rays, step=step)
    if len(points) == 0:
        print('nothing to write: the session has no points')
        return
    if color_by == 'camera':
        colors = camera_colors(points[:, 3])
    else:
        colors = height_colors(points[:, :3])
    write_ply(path, points[:, :3], colors)
    size = Path(path).stat().st_size / 1e6
    print(f'wrote {path}: {len(points):,} points, {size:.1f} MB, '
          f'{voxel * 100:.0f} cm voxels, coloured by {color_by}')


def camera_colors(index):
    """One colour per camera - the extrinsics check, as a picture.

    Colour by this and look straight down: five contiguous wedges forming
    a ring means the extrinsics are right. A mirrored map means a sign
    error on the optical +y, which is otherwise nearly invisible because
    the ground still looks like a plane.
    """
    palette = np.array([
        [214, 96, 77], [244, 165, 90], [140, 175, 120],
        [90, 150, 175], [110, 100, 160], [140, 140, 140],
    ], dtype=np.uint8)
    index = np.asarray(index, dtype=np.int32)
    index = np.where((index < 0) | (index >= len(palette)), len(palette) - 1,
                     index)
    return palette[index]


def figure(size=(11, 9)):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axis = plt.subplots(figsize=size)
    fig.patch.set_facecolor('#0F1417')
    axis.set_facecolor('#0F1417')
    axis.set_aspect('equal')
    axis.set_xticks([])
    axis.set_yticks([])
    for spine in axis.spines.values():
        spine.set_visible(False)
    return plt, fig, axis


def point_size(span, figure_inches, dpi):
    """Scale the dots so a 40 m site is as readable as a 10 m one.

    A fixed size looks right at one scale and turns into either a smear or
    invisible dust at the others, and a presentation slide is the place
    that shows up worst.
    """
    pixels_per_metre = (figure_inches * dpi) / max(span, 1e-6)
    return float(np.clip((pixels_per_metre * 0.055) ** 2, 0.5, 9.0))


def bounds(points, pad=2.0):
    low = points[:, :2].min(axis=0) - pad
    high = points[:, :2].max(axis=0) + pad
    span = max(high[0] - low[0], high[1] - low[1])
    mid = (low + high) / 2.0
    return (mid[0] - span / 2, mid[0] + span / 2,
            mid[1] - span / 2, mid[1] + span / 2)


def render_still(reader, path, voxel, step, color_by):
    points = reader.accumulate(voxel_size=voxel, obstacles_only=True, step=step)
    if len(points) == 0:
        print('nothing to draw: the session has no points')
        return
    colors = (camera_colors(points[:, 3]) if color_by == 'camera'
              else height_colors(points[:, :3])) / 255.0

    x0, x1, y0, y1 = bounds(points)
    plt, fig, axis = figure()
    axis.scatter(points[:, 0], points[:, 1], c=colors,
                 s=point_size(x1 - x0, 11, 160), linewidths=0)

    traj = reader.trajectory()
    if len(traj) > 1:
        axis.plot(traj[:, 0], traj[:, 1], color='#F0C468', linewidth=1.6,
                  alpha=0.95, zorder=3)
        axis.scatter(*traj[0, :2], s=70, facecolor='#0F1417',
                     edgecolor='#F0C468', linewidth=1.6, zorder=4)
        axis.scatter(*traj[-1, :2], s=70, color='#F0C468', zorder=4)

    axis.set_xlim(x0, x1)
    axis.set_ylim(y0, y1)
    axis.set_title(
        f'{len(points):,} points · {len(reader)} frames',
        color='#E4E8E7', fontsize=11, loc='left', pad=14)
    scale_bar(axis, x0, y0, x1 - x0)
    fig.tight_layout()
    fig.savefig(path, dpi=160, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f'wrote {path}')


def scale_bar(axis, x0, y0, span):
    """A metre scale, because a point cloud with no scale says nothing."""
    for length in (1, 2, 5, 10, 20, 50):
        if length > span / 6:
            break
    x = x0 + span * 0.05
    y = y0 + span * 0.05
    axis.plot([x, x + length], [y, y], color='#838C8C', linewidth=2.4)
    axis.text(x, y + span * 0.015, f'{length} m', color='#838C8C', fontsize=9)


def render_frames(reader, directory, voxel, step, color_by, trail):
    """A PNG per frame, with everything seen so far building up."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)

    everything = reader.accumulate(voxel_size=voxel, obstacles_only=True)
    if len(everything) == 0:
        print('nothing to draw: the session has no points')
        return
    x0, x1, y0, y1 = bounds(everything)

    traj = reader.trajectory()
    seen = []
    written = 0
    for number in range(0, len(reader), step):
        points = reader.frame(number)
        if len(points):
            seen.append(points[points[:, 4] < 0.5])
        if not seen:
            continue
        merged = voxel_downsample(np.vstack(seen), voxel)
        seen = [merged]          # collapse as we go, so memory stays flat

        colors = (camera_colors(merged[:, 3]) if color_by == 'camera'
                  else height_colors(merged[:, :3], low=everything[:, 2].min(),
                                     high=everything[:, 2].max())) / 255.0

        plt, fig, axis = figure(size=(10, 8))
        axis.scatter(merged[:, 0], merged[:, 1], c=colors,
                     s=point_size(x1 - x0, 10, 110), linewidths=0)
        if len(traj) and number < len(traj):
            walked = traj[:number + 1]
            if trail and len(walked) > 1:
                axis.plot(walked[:, 0], walked[:, 1], color='#F0C468',
                          linewidth=1.4, alpha=0.9, zorder=3)
            axis.scatter(*walked[-1, :2], s=90, color='#F0C468', zorder=4)
        axis.set_xlim(x0, x1)
        axis.set_ylim(y0, y1)
        axis.set_title(f'frame {number + 1} / {len(reader)}',
                       color='#E4E8E7', fontsize=11, loc='left', pad=14)
        scale_bar(axis, x0, y0, x1 - x0)
        fig.tight_layout()
        fig.savefig(directory / f'frame_{written:05d}.png', dpi=110,
                    facecolor=fig.get_facecolor())
        plt.close(fig)
        written += 1

    print(f'wrote {written} frames to {directory}')
    print('\nMake a video (needs ffmpeg):')
    print(f'  ffmpeg -framerate 10 -i {directory}/frame_%05d.png '
          f'-c:v libx264 -pix_fmt yuv420p replay.mp4')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('session', help='a session directory from cloud_recorder')
    parser.add_argument('--info', action='store_true', help='describe it and stop')
    parser.add_argument('--ply', metavar='PATH', help='merge into one PLY')
    parser.add_argument('--still', metavar='PATH', help='one top-down PNG')
    parser.add_argument('--frames', metavar='DIR', help='a PNG per frame')
    parser.add_argument('--voxel', type=float, default=0.05,
                        help='merge resolution in metres (default 0.05)')
    parser.add_argument('--step', type=int, default=1,
                        help='use every Nth frame (default 1)')
    parser.add_argument('--color', choices=('height', 'camera'), default='height',
                        help="height reads best; camera checks the extrinsics")
    parser.add_argument('--include-rays', action='store_true',
                        help='keep no-return rays, which are not surfaces')
    parser.add_argument('--no-trail', action='store_true',
                        help='hide the walked path in --frames')
    parser.add_argument('--fps', type=int, default=10,
                        help='only used in the ffmpeg line printed at the end')
    args = parser.parse_args(argv)

    reader = SessionReader(args.session)
    describe(reader)
    if args.info or len(reader) == 0:
        return 0

    if args.ply:
        print()
        export_ply(reader, args.ply, args.voxel, args.step, args.color,
                   args.include_rays)
    if args.still:
        print()
        render_still(reader, args.still, args.voxel, args.step, args.color)
    if args.frames:
        print()
        render_frames(reader, args.frames, args.voxel, args.step, args.color,
                      trail=not args.no_trail)
    if not (args.ply or args.still or args.frames):
        print('\nNothing asked for. Add --ply, --still or --frames.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
