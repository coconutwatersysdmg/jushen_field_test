"""Verify bundled lidar assets, optionally process local PCDs through the service.

No hardware connection, acquisition watcher, or external experiment import.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def asset_sha256(path, hash_mode='binary'):
    data = Path(path).read_bytes()
    if hash_mode == 'text_lf':
        # Git may check text out as CRLF on Windows and LF on another machine.
        data = data.replace(b'\r\n', b'\n')
    elif hash_mode != 'binary':
        raise ValueError('Unsupported runtime asset hash mode: '+str(hash_mode))
    return hashlib.sha256(data).hexdigest()


def verify_assets():
    from algorithm_modules.lidar_point_cloud_module import board_type_ransac
    from algorithm_modules.lidar_point_cloud_module.point_cloud_pipeline import PipelineConfig
    package = ROOT / 'algorithm_modules/lidar_point_cloud_module'
    manifest = json.loads((package / 'runtime_manifest.json').read_text(encoding='utf-8'))
    for asset in manifest['files']:
        path = ROOT / asset['path']
        if not path.resolve().is_relative_to(ROOT) or not path.is_file():
            raise RuntimeError(f'Missing local runtime asset: {asset["path"]}')
        if asset_sha256(path, asset.get('hash_mode', 'binary')) != asset['sha256']:
            raise RuntimeError(f'Runtime asset changed: {asset["path"]}')
    config = PipelineConfig()
    assert config.head_transverse_angle_limit_deg == 3.
    assert config.pointnet_num_point == config.single_board_num_point == 98304
    assert Path(board_type_ransac.__file__).resolve().is_relative_to(ROOT)
    return dict(files_checked=len(manifest['files']), all_runtime_assets_local=True,
                point_group=98304, head_conditional_angle_limit_deg=3.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pcd', action='append', default=[], help='Optional input PCD; repeat for both branches')
    parser.add_argument('--report', default='workdir/lidar_final_verification.json')
    args = parser.parse_args()
    began = time.perf_counter()
    report = dict(assets=verify_assets(), hardware_connected=False, cases=[])
    if args.pcd:
        import torch
        from services.point_cloud_processing_service import PointCloudProcessingService
        torch.set_num_threads(4)
        service = PointCloudProcessingService(result_root=ROOT / 'workdir/lidar_final_verification',
            progress_callback=lambda percent, message: print(f'{percent}% {message}', flush=True))
        for name in args.pcd:
            path = Path(name)
            if not path.is_absolute():
                path = ROOT / path
            result = service.process_file(path, result_tag='final_local_check')
            raw = result['algorithm_output']
            item = dict(input=str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path),
                success=result['success'], board_type=raw['board_type'], boards=result['board_count'],
                corners=len(result.get('corner_ids', [])), routing=raw['board_type_routing']['algorithm'],
                model_parts=raw['segmentation_model']['num_part'],
                timing=result['timing'], geometry_status=raw.get('geometry_status', 'complete'),
                geometry_failures=raw.get('geometry_failures', []),
                guard=(raw.get('label_2') or {}).get('shared_geometry_quality', {}).get('high_reference_support', {}).get('head_direction_guard'))
            report['cases'].append(item)
            print(json.dumps(item, ensure_ascii=True), flush=True)
            # A completed inference still fails verification if geometry/H is missing.
            if not item['success']:
                raise RuntimeError('PCD service returned incomplete geometry: '+str(item))
    report['elapsed_seconds'] = time.perf_counter() - began
    output = Path(args.report)
    if not output.is_absolute():
        output = ROOT / output
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print('VERIFIED '+str(output), flush=True)


if __name__ == '__main__':
    main()
