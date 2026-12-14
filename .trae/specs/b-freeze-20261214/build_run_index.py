#!/usr/bin/env python3
"""Index every B-freeze diagnostic run, including invalid/preflight runs."""
import hashlib
import json
import re
from pathlib import Path

ROOT = Path('/home/ywj/slam_data/output/b_freeze_20261214')
OUT = Path('/home/ywj/git/Super-LIVO/.trae/specs/b-freeze-20261214/freeze_artifacts/diagnostic_run_index.json')


def sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(4 * 1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def main():
    runs = []
    for path in sorted(p for p in ROOT.iterdir() if p.is_dir()):
        validity_path = path / 'validity.json'
        item = {'run': path.name, 'path': str(path)}
        if not validity_path.is_file():
            item['status'] = 'PREFLIGHT_OR_NO_VALIDITY'
            console = Path(str(path) + '.console')
            item['console'] = str(console) if console.is_file() else None
            runs.append(item)
            continue
        v = json.loads(validity_path.read_text())
        raw_status = v.get('status')
        effective_status = raw_status
        abnormal_exit = bool(
            v.get('post_sigint_segv') or v.get('post_sigint_abort') or
            v.get('post_sigint_native_abnormal_exit'))
        abort_exit = bool(v.get('post_sigint_abort'))
        log_text = ''
        if (path / 'nodes.log').is_file():
            log_text = (path / 'nodes.log').read_text(errors='replace')
            abort_exit = abort_exit or bool(re.search(
                r'process has died \[pid \d+, exit code -6[^\]]*\]', log_text))
            abnormal_exit = abnormal_exit or bool(re.search(
                r'process has died \[pid \d+, exit code -(?:6|11)[^\]]*\]',
                log_text))
        effective_exit_class = v.get('exit_class')
        if abnormal_exit and effective_exit_class in (None, 'CLEAN_EXIT'):
            effective_exit_class = ('POST_SIGINT_ABORT' if abort_exit
                                    else 'POST_SIGINT_SEGV')
        if abnormal_exit and raw_status in ('DEGRADED', 'VALID', 'RUNNING'):
            # Older runner versions recorded abnormal native exits in logs but
            # could leave CLEAN/DEGRADED classification. Apply the current
            # non-VALID rule retroactively without rewriting validity.json.
            effective_status = 'INVALID_EXIT'
        item.update({
            'status': effective_status,
            'original_status': raw_status,
            'exit_class': effective_exit_class,
            'original_exit_class': v.get('exit_class'),
            'reasons': v.get('reasons', []),
            'recording_failed': v.get('recording_failed'),
            'contaminated': v.get('contaminated'),
            'stalled': v.get('stalled'),
            'post_sigint_segv': v.get('post_sigint_segv', False),
            'post_sigint_abort': v.get('post_sigint_abort', False),
            'abnormal_exit_detected_by_index': abnormal_exit,
            'playback': v.get('bag_playback'),
            'trajectory_coverage_status': (v.get('trajectory_coverage') or {}).get('status'),
            'trajectory_rows': {
                name: h.get('rows') for name, h in v.get('trajectories', {}).items()
            },
            'max_odom_gap_s': v.get('max_odom_gap_s'),
            'pcd_found': (v.get('pcd') or {}).get('found_current_run'),
            'pcd_valid': (v.get('pcd') or {}).get('valid_xyz_rgb'),
            'point_recording': v.get('lio_points_recording'),
            'runtime_elf_verification': [
                {'path': x.get('path'), 'expected_sha256': x.get('expected_sha256'),
                 'state': x.get('state')}
                for x in v.get('runtime_elf_verification', [])
            ],
        })
        nodes_log = path / 'nodes.log'
        if nodes_log.is_file():
            text = nodes_log.read_text(errors='replace')
            export_matches = re.findall(
                r'\[b-export\] published=(\d+) rejected=(\d+) frames=(\d+).*?'
                r'world_clouds=(\d+) world_cloud_fail=(\d+).*?'
                r'body_clouds=(\d+) body_cloud_fail=(\d+).*?'
                r'color_frames=(\d+) color_input=(\d+) color_valid=(\d+).*?'
                r'cam_poses=(\d+) cam_pose_fail=(\d+)', text)
            if export_matches:
                latest = export_matches[-1]
                keys = ('published', 'rejected', 'frames', 'world_clouds',
                        'world_cloud_fail', 'body_clouds', 'body_cloud_fail',
                        'color_frames_at_progress', 'color_input', 'color_valid',
                        'cam_poses', 'cam_pose_fail')
                item['b_export_progress_final'] = dict(zip(keys, map(int, latest)))
            final = re.search(
                r'B pipeline final: 彩色帧=(\d+) 丢\(无图\)=(\d+) '
                r'丢\(无位姿\)=(\d+) 延后=(\d+) 输入丢弃=(\d+).*?'
                r'在线KNN历史视角=(\d+) 融合点=(\d+) 积压跳过=(\d+)', text)
            if final:
                keys = ('color_frames', 'dropped_no_image', 'dropped_no_pose',
                        'deferred', 'input_dropped', 'online_knn_views',
                        'fused_points', 'backlog_skipped')
                item['b_pipeline_final'] = dict(zip(keys, map(int, final.groups())))
        audit_path = path / 'pcd_full_audit.json'
        if audit_path.is_file():
            a = json.loads(audit_path.read_text())
            item['pcd_full_audit'] = {
                'path': a.get('path'), 'sha256': a.get('sha256'),
                'points': a.get('points_header'), 'payload_size_match': a.get('payload_size_match'),
                'xyz_nonfinite_rows': a.get('xyz_nonfinite_rows'),
                'nonblack_rgb_fraction': a.get('nonblack_rgb_fraction'),
            }
        for name in ('state_stage_summary.json', 'stage_chain_audit.json',
                     'reuse_trace_audit.json', 'match_trace_summary.json'):
            p = path / name
            if p.is_file():
                data = json.loads(p.read_text())
                if name == 'reuse_trace_audit.json':
                    data = {'reused_count': data.get('reused_count'),
                            'unique_scan_ids': data.get('unique_scan_ids'),
                            'issues': data.get('issues')}
                item[name] = data
        runs.append(item)

    source_root = Path('/home/ywj/git/Super-LIVO')
    source_paths = [
        'solution_d_fastlivo2/ws_src/fast_livo_split/CMakeLists.txt',
        'solution_d_fastlivo2/ws_src/fast_livo_split/include/fast_livo_split/diagnostic_point_recorder.hpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/src/diagnostic_point_recorder.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/include/fast_livo_split/state_stage_recorder.hpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/src/state_stage_recorder.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/include/fast_livo_split/vio_match.hpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/src/fl2_lio_node.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/src/fl2_vio_node.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/tests/test_state_stage_recorder.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/tests/test_diagnostic_point_recorder.cpp',
        'solution_d_fastlivo2/ws_src/fast_livo_split/tests/test_vio_match.cpp',
        'solution_d_fastlivo2/launch/compose.launch.py',
        'solution_d_fastlivo2/scripts/fl2_experiment.py',
        'solution_d_fastlivo2/scripts/record_trajectory.py',
        'solution_d_fastlivo2/scripts/record_lio_points.py',
        'solution_d_fastlivo2/scripts/test_fl2_experiment_config.py',
        '.trae/specs/b-freeze-20261214/analyze_state_stages.py',
        '.trae/specs/b-freeze-20261214/audit_bag_imu.py',
        '.trae/specs/b-freeze-20261214/audit_colored_pcd.py',
        '.trae/specs/b-freeze-20261214/build_run_index.py',
    ]
    build = {'source_sha256': {}}
    for rel in source_paths:
        p = source_root / rel
        build['source_sha256'][rel] = sha256(p)
    bin_dir = Path('/home/ywj/slam_data/output/b_pose_recolor_20261213/diagnostics/vio_reliable_ws/install/fast_livo_split/lib/fast_livo_split')
    build['installed_elf_sha256'] = {
        name: sha256(bin_dir / name) for name in ('fl2_lio_node', 'fl2_vio_node')
    }
    build['note'] = ('Diagnostic build after r6; not the frozen r6 algorithm binary. '
                     'Source hashes identify the exact diagnostic adapter state.')
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({'run_root': str(ROOT), 'runs': runs,
                               'diagnostic_build': build}, indent=2) + '\n')
    print('runs', len(runs), 'output', OUT)
    for r in runs:
        print(r['run'], r.get('status'), r.get('exit_class'),
              'reasons=', ','.join(r.get('reasons', [])) or '-')


if __name__ == '__main__':
    main()
