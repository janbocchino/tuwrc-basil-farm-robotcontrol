"""Offline CLI. Loading a cloud never connects to a robot."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import yaml

from .cloud_io import file_hash, load_ply
from .detector import detect


def preview(result, debug, destination):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    points, colours = debug['xyz'], debug['rgb']
    fig = plt.figure(figsize=(15, 5))
    axes = [fig.add_subplot(131, projection='3d'), fig.add_subplot(132), fig.add_subplot(133)]
    if len(points):
        axes[0].scatter(*points.T, c=colours, s=1)
        axes[0].set_box_aspect(np.maximum(np.ptp(points, axis=0), .02))
        for ax, a in zip(axes[1:], [0, 1]):
            ax.scatter(points[:, a], points[:, 2], c=colours, s=2)
            ax.scatter(points[debug['stem'], a], points[debug['stem'], 2], c='red', s=3)
            ax.set_aspect('equal'); ax.set_xlabel('xy'[a]+' (m)'); ax.set_ylabel('z (m)')
        for origin, tangent, low, high in debug['segments']:
            segment = np.array([origin+tangent*low, origin+tangent*high])
            axes[0].plot(*segment.T, c='red')
        if 'path' in debug:
            axes[0].plot(*debug['path'].T, c='magenta', linewidth=2)
            for ax, a in zip(axes[1:], [0, 1]):
                ax.plot(debug['path'][:, a], debug['path'][:, 2], c='magenta', linewidth=1)
        for node_index, node in enumerate(result['nodes']):
            p = node['position']
            axes[0].scatter(*p, c='orange', s=30, marker='D')
            for ax, a in zip(axes[1:], [0, 1]):
                ax.scatter(p[a], p[2], c='orange', s=30, marker='D')
                label = f'N{node_index+1}' if result.get('top_observed') else f'hypothesis {node_index+1}'
                ax.annotate(label, (p[a], p[2]))
        for i, candidate in enumerate(result['candidates'][:8]):
            p = candidate['point']
            axes[0].scatter(*p, c='cyan', s=30, marker='x')
            pair = candidate['poses'][0]
            line = np.array([pair['pregrasp']['position'], pair['grasp']['position']])
            axes[0].plot(*line.T, c='cyan')
            for ax, a in zip(axes[1:], [0, 1]):
                ax.scatter(p[a], p[2], c='cyan', s=30, marker='x')
                ax.annotate(str(i), (p[a], p[2]))
    axes[0].set_xlabel('x (m)'); axes[0].set_ylabel('y (m)'); axes[0].set_zlabel('z (m)')
    fig.suptitle(f"{result['source']['file']} — {result['status']}\n"
                 'Red: stem hypotheses | Orange: node hypotheses | Cyan: provisional targets')
    fig.tight_layout(); fig.savefig(destination, dpi=160); plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--dataset', help='Dataset key or all (duplicates skipped)')
    group.add_argument('--input', type=Path, help='PLY using config defaults')
    parser.add_argument('--data-dir', type=Path, default=Path('data/point_clouds'))
    parser.add_argument('--output', type=Path, default=Path('artifacts/stem_grasp'))
    parser.add_argument('--node', nargs=3, type=float, action='append', help='Annotated node XYZ in metres; supply at least N1 and N2')
    parser.add_argument('--no-preview', action='store_true')
    args = parser.parse_args(argv)
    try:
        document = yaml.safe_load(args.config.read_text())
        defaults = document['defaults']
        if args.input:
            tasks = [(args.input.stem, args.input, defaults, None)]
        else:
            entries = document['datasets']
            keys = list(entries) if args.dataset == 'all' else [args.dataset]
            tasks = []
            for key in keys:
                entry = entries[key]
                if args.dataset == 'all' and entry.get('duplicate_of'):
                    continue
                parent = entries[entry['duplicate_of']] if entry.get('duplicate_of') else {}
                settings = {**defaults, **parent, **entry}
                tasks.append((key, args.data_dir/entry['file'], settings, entry.get('sha256')))
        args.output.mkdir(parents=True, exist_ok=True)
        statuses = []
        for key, path, config, expected_hash in tasks:
            digest = file_hash(path)
            if expected_hash and digest != expected_hash:
                raise ValueError(f'{path}: SHA-256 differs from manifest')
            if args.node:
                config = {**config, 'node_hints_m': args.node}
            xyz, rgb = load_ply(path)
            result, debug = detect(xyz, rgb, config)
            result['source'] = dict(file=path.name, path=str(path.resolve()), sha256=digest,
                                    provenance=config.get('provenance', 'unspecified'),
                                    units_declared=config['units'], up_axis=config['up_axis'])
            (args.output/f'{key}.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
            if not args.no_preview:
                preview(result, debug, args.output/f'{key}.png')
            statuses.append(result['status'])
            print(f"{key}: {result['status']}; {len(result['nodes'])} node hypotheses; "
                  f"{len(result['candidates'])} candidates → {args.output/key}.json")
        return 0 if all(s == 'ok' for s in statuses) else 2
    except (ValueError, KeyError, OSError) as exc:
        print(f'stem_targets: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
