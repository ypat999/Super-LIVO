#!/usr/bin/env python3
"""Create a read-only evidence index for the B freeze baseline.

No source revert, commit, staging, PCD rewrite or deduplication is performed.
The patch deliberately includes the current dirty worktree for the explicitly
listed paths; those changes are not all attributed to B.
"""
from __future__ import annotations

import hashlib
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path('/home/ywj/git/Super-LIVO')
OUT = ROOT / '.trae/specs/b-freeze-20261214/freeze_artifacts'
ONLINE = Path('/home/ywj/slam_data/output/b_pose_recolor_20261213/online')
DIAG = Path('/home/ywj/slam_data/output/b_pose_recolor_20261213/diagnostics')
RUNS = {
    'r5': ONLINE / 'bright_b_vio_color_full_r5_diag',
    'r6': ONLINE / 'bright_b_vio_color_full_r6_light_strict',
    'r7_invalid': ONLINE / 'bright_b_full_r7_perturb_imu',
}
SOURCE_PATHS = [
    'debug-bright-pcd-drift.md',
    'solution_b_tight_coupled/super_livo_visual_b',
    'pointcloud_colorizer',
    'solution_d_fastlivo2/launch/compose.launch.py',
    'solution_d_fastlivo2/scripts/fl2_experiment.py',
    'solution_d_fastlivo2/scripts/record_lio_points.py',
    'solution_d_fastlivo2/scripts/recolor_scan_pose_variants.py',
    'solution_d_fastlivo2/scripts/test_fl2_experiment_config.py',
    'solution_d_fastlivo2/config/bright_visual_b.yaml',
    'solution_d_fastlivo2/ws_src/fast_livo_split',
    'solution_d_fastlivo2/ws_src/fast_livo_split_msgs',
    'solution_d_fastlivo2/ws_src/visual_factor_adapters',
    '.trae/specs/b-accuracy-cleanup/tasks.md',
    '.trae/specs/b-freeze-20261214',
]
RUN_FILES = [
    'manifest.json', 'validity.json', 'final_overrides.yaml', 'nodes.log',
    'play.log', 'pre.tum', 'post.tum', 'vio.tum', 'image_state.tum',
    'pre.metadata.json', 'post.metadata.json', 'vio.metadata.json',
    'image_state.metadata.json', 'factor_information_debug.csv',
    'factor_trace.csv', 'export_trace.csv', 'vio_match_trace.csv',
    'time_semantics_summary.json', 'observability_summary.json',
    'generalized_information_summary.json', 'pcd_full_audit.json',
    'super_livo_visual_b_colored.pcd', 'runtime_elf_hashes.json',
    'startup_runtime_elf_hashes.json', 'topology.json',
    'lio_points.record.log', 'INVALID_FOR_ACCURACY.txt',
    'pcd_views/views.json',
]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(8 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def file_record(path: Path, root: Path) -> dict:
    if not path.is_file():
        return {'path': str(path), 'relative_path': str(path.relative_to(root))
                if path.is_relative_to(root) else str(path), 'available': False}
    st = path.stat()
    return {
        'path': str(path),
        'relative_path': str(path.relative_to(root)) if path.is_relative_to(root) else str(path),
        'available': True, 'bytes': st.st_size,
        'mtime_ns': st.st_mtime_ns, 'sha256': sha256(path),
    }


def git(*args: str) -> str:
    return subprocess.check_output(['git', '--no-pager', *args], cwd=ROOT,
                                   text=True, errors='replace')


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    head = git('rev-parse', 'HEAD').strip()
    status = git('status', '--short')
    staged = git('diff', '--cached', '--name-only')
    (OUT / 'git_status_before.txt').write_text(status)
    (OUT / 'git_cached_files_before.txt').write_text(staged)
    patch = subprocess.check_output(
        ['git', '--no-pager', 'diff', '--binary', 'HEAD', '--', *SOURCE_PATHS],
        cwd=ROOT)
    (OUT / 'b_freeze_worktree.patch').write_bytes(patch)
    r6_head = json.loads((RUNS['r6'] / 'manifest.json').read_text()).get('source_head')
    if r6_head:
        r6_patch = subprocess.check_output(
            ['git', '--no-pager', 'diff', '--binary', r6_head, '--', *SOURCE_PATHS],
            cwd=ROOT)
        (OUT / 'r6_source_baseline.patch').write_bytes(r6_patch)
        (OUT / 'r6_source_head.txt').write_text(r6_head + '\n')
    (OUT / 'source_head.txt').write_text(head + '\n')

    source_records = []
    for rel in SOURCE_PATHS:
        p = ROOT / rel
        if p.is_file():
            source_records.append(file_record(p, ROOT))
        elif p.is_dir():
            for child in sorted(x for x in p.rglob('*') if x.is_file()
                                and '__pycache__' not in x.parts
                                and '.pytest_cache' not in x.parts):
                source_records.append(file_record(child, ROOT))
        else:
            source_records.append({'path': str(p), 'relative_path': rel,
                                   'available': False})

    runs = {}
    for label, run in RUNS.items():
        files = [file_record(run / name, run) for name in RUN_FILES]
        manifest_path = run / 'manifest.json'
        manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
        validity_path = run / 'validity.json'
        validity = json.loads(validity_path.read_text()) if validity_path.is_file() else {}
        npz = sorted((run / 'lio_points/points').glob('*.npz'))
        runs[label] = {
            'path': str(run), 'exists': run.is_dir(),
            'validity_status': validity.get('status'),
            'validity_reasons': validity.get('reasons', []),
            'source_head': manifest.get('source_head'),
            'source_diff_sha256': manifest.get('source_diff_sha256'),
            'launch_sha256': manifest.get('launch_sha256'),
            'domain': manifest.get('domain'),
            'd_workspace': manifest.get('args', {}).get('d_workspace'),
            'msg_workspace': manifest.get('args', {}).get('msg_workspace'),
            'adapter_workspace': manifest.get('args', {}).get('adapter_workspace'),
            'launch_args': manifest.get('args', {}).get('launch_arg', []),
            'expected_node_sha256': manifest.get('args', {}).get('expected_node_sha256', []),
            'key_source_sha256': manifest.get('key_source_sha256', {}),
            'trajectories': validity.get('trajectories', {}),
            'coverage': validity.get('coverage'),
            'pcd_audit': validity.get('pcd', {}),
            'lio_npz_count': len(npz),
            'files': files,
        }

    r5 = runs['r5']; r6 = runs['r6']
    changed_sources = {}
    for rel in sorted(set(r5['key_source_sha256']) | set(r6['key_source_sha256'])):
        a = r5['key_source_sha256'].get(rel)
        b = r6['key_source_sha256'].get(rel)
        if a != b:
            changed_sources[rel] = {'r5': a, 'r6': b}
    r6_current_source_match = {}
    for rel, expected in r6['key_source_sha256'].items():
        p = ROOT / rel
        actual = sha256(p) if p.is_file() else None
        r6_current_source_match[rel] = {
            'expected_at_r6': expected, 'current': actual,
            'match': actual == expected,
        }
    comparison = {
        'current_head_differs_from_r6_head': head != r6['source_head'],
        'head_note': 'HEAD may have advanced through external/parallel work; '
                     'r6_source_baseline.patch is relative to the archived r6 head.',
        'r6_key_sources_current_match': r6_current_source_match,
        'r6_key_sources_changed_since_run': [
            rel for rel, item in r6_current_source_match.items() if not item['match']],
        'same_source_head': r5['source_head'] == r6['source_head'],
        'same_source_diff': r5['source_diff_sha256'] == r6['source_diff_sha256'],
        'same_launch_sha256': r5['launch_sha256'] == r6['launch_sha256'],
        'r5_only_launch_args': [x for x in r5['launch_args'] if x not in r6['launch_args']],
        'r6_only_launch_args': [x for x in r6['launch_args'] if x not in r5['launch_args']],
        'changed_key_sources': changed_sources,
        'interpretation_limit': (
            'r5/r6 have different trajectory branches, coverage and factor sets. '
            'The listed differences are baseline provenance, not a causal attribution '
            'of PCD/trajectory changes to one variable.'),
    }
    (OUT / 'r5_r6_differences.json').write_text(json.dumps(comparison, indent=2))

    # Hash the two current diagnostic ELFs without claiming build provenance
    # beyond what the archived runtime manifests establish.
    elf_paths = [
        DIAG / 'vio_reliable_ws/install/fast_livo_split/lib/fast_livo_split/fl2_lio_node',
        DIAG / 'vio_reliable_ws/install/fast_livo_split/lib/fast_livo_split/fl2_vio_node',
    ]
    elves = [file_record(p, ROOT) for p in elf_paths]
    manifest = {
        'schema': 'b-freeze-baseline-v1',
        'created_utc': datetime.now(timezone.utc).isoformat(),
        'source_head': head,
        'source_head_note': 'HEAD only; dirty worktree is preserved by b_freeze_worktree.patch.',
        'commit_created': False,
        'staged_files_before': [x for x in staged.splitlines() if x],
        'scope_note': 'Source path list includes shared/parallel modifications; not all are B-owned.',
        'source_files': source_records,
        'runs': runs,
        'current_diagnostic_elves': elves,
        'valid_run_selection': {
            'r5': r5['validity_status'] == 'VALID',
            'r6': r6['validity_status'] == 'VALID',
            'r7_invalid': False,
            'rule': 'Only VALID complete runs enter accuracy/quality summaries. '
                    'Short windows and offline fixed-observation tests are separate categories.',
        },
    }
    (OUT / 'freeze_manifest.json').write_text(json.dumps(manifest, indent=2))
    verification = {
        'source_file_count': len(source_records),
        'source_missing': [x['relative_path'] for x in source_records if not x['available']],
        'run_file_counts': {k: {'declared': len(v['files']),
                                'available': sum(f['available'] for f in v['files'])}
                            for k, v in runs.items()},
        'patch_bytes': (OUT / 'b_freeze_worktree.patch').stat().st_size,
        'staged_files_after': [x for x in git('diff', '--cached', '--name-only').splitlines() if x],
        'staged_files_before': [x for x in staged.splitlines() if x],
        'commit_head_before': head,
        'commit_head_after': git('rev-parse', 'HEAD').strip(),
    }
    verification['no_new_staging_or_commit'] = (
        verification['staged_files_after'] == verification['staged_files_before']
        and verification['commit_head_after'] == head)
    (OUT / 'verification.json').write_text(json.dumps(verification, indent=2))
    print(json.dumps(verification, indent=2))
    print('WROTE', OUT)


if __name__ == '__main__':
    main()
