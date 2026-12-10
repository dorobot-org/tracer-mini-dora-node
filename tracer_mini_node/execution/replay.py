"""Deterministic JSONL observation replay. No hardware or authorization interface.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/replay.py), named for the Tracer Mini.
"""
import argparse
from copy import deepcopy
from dataclasses import fields as dataclass_fields
import json
import os
from pathlib import Path
import sys
import tempfile
from typing import Iterable, Iterator, Sequence

from .feedback import FeedbackCollector, FeedbackConfig, SourcePolicy
from .observations import decode_can, decode_imu, fields, source_time, validate_rotation
from .source_time import ClockMapper, ClockSegment, identifier, uint

IMU_FIELDS = ('source_id', 'source_instance', 'seq', 'source_timestamp', 'simulated', 'valid',
              'frame', 'angular_velocity', 'angular_velocity_unit')


class _Replay:
    def __init__(self, config, segments, frame, rotation):
        self.config = config
        self.collector = FeedbackCollector(config)
        self.mapper = ClockMapper()
        for segment in segments:
            if segment.boot_id != config.boot_id:
                raise ValueError('mapping boot differs from configured boot')
            self.mapper.add_segment(segment)
        self.frame, self.rotation = identifier(frame), validate_rotation(rotation)
        self.capture_seq = 0
        self.last_capture = None
        self.role_seq = {'system': 0, 'linear_motion': 0}
        self.now = 0

    def event(self, row):
        if not isinstance(row, dict):
            raise ValueError('event object required')
        now = uint(row.get('now_ns'))
        if now < self.now:
            raise ValueError('virtual processing clock moved backwards')
        self.now = now
        kind = row.get('kind')
        if kind == 'can':
            self._can(row)
        elif kind == 'imu':
            fields(row, ('kind', 'now_ns', 'payload'))
            fields(row['payload'], IMU_FIELDS)
            # Schema errors abort the file, unlike a well-formed invalid measurement.
            fields(row['payload']['angular_velocity'], ('x', 'y', 'z'))
            source_time(row['payload']['source_timestamp'])
            try:
                obs = decode_imu(row['payload'], base_rotation=self.rotation, expected_frame=self.frame)
            except (ValueError, TypeError):
                self.collector.invalidate('yaw_motion', 'invalid_imu', now_ns=now)
            else:
                self.collector.observe(obs, now_ns=now)
        elif kind == 'tick':
            fields(row, ('kind', 'now_ns'))
            self.collector.tick(now)
        elif kind == 'invalidate_mapping':
            fields(row, ('kind', 'now_ns', 'mapping_id'))
            self.mapper.invalidate(row['mapping_id'])
            self.collector.invalidate(None, 'clock_mapping_invalid', now_ns=now)
        elif kind == 'loss':
            fields(row, ('kind', 'now_ns', 'role'))
            self.collector.invalidate(row['role'], 'input_loss', now_ns=now)
        else:
            raise ValueError('unknown event kind')
        return self.collector.drain()

    def _can(self, row):
        common = {'kind', 'now_ns', 'capture_seq', 'can_id', 'flags', 'data_hex'}
        timing = {'source_time'} if 'source_time' in row else {'receipt_realtime_ns', 'mapping_id', 'latency_bound_ns'}
        fields(row, common | timing)
        capture_seq = uint(row['capture_seq'])
        if capture_seq == 0:
            raise ValueError('positive capture sequence required')
        # Validate before Python dict equality can equate False with zero.
        uint(row['can_id'])
        uint(row['flags'])
        if not isinstance(row['data_hex'], str):
            raise ValueError('data_hex must be a string')
        if 'source_time' in row:
            stamp = source_time(row['source_time'])
        else:
            uint(row['receipt_realtime_ns'])
            identifier(row['mapping_id'])
            if row['latency_bound_ns'] is not None:
                uint(row['latency_bound_ns'])
            stamp = self.mapper.sample_time(row['receipt_realtime_ns'], mapping_id=row['mapping_id'],
                                            latency_bound_ns=row['latency_bound_ns'])
        signature = {k: v for k, v in row.items() if k != 'now_ns'}
        if capture_seq <= self.capture_seq:
            if capture_seq < self.capture_seq or signature != self.last_capture:
                self.collector.invalidate(None, 'capture_conflict', now_ns=self.now)
            else:
                self.collector.tick(self.now)
            return
        if capture_seq != self.capture_seq + 1:
            self.collector.invalidate(None, 'capture_loss', now_ns=self.now)
        self.capture_seq, self.last_capture = capture_seq, deepcopy(signature)
        role = {0x211: 'system', 0x221: 'linear_motion'}.get(row['can_id']) if type(row['can_id']) is int else None
        policy = self.config.sources[role or 'system']
        try:
            if not isinstance(row['data_hex'], str) or len(row['data_hex']) != 16:
                raise ValueError('eight hex-encoded bytes required')
            obs = decode_can(can_id=row['can_id'], flags=row['flags'], data=bytes.fromhex(row['data_hex']),
                             source_id=policy.source_id, source_instance=policy.source_instance,
                             seq=self.role_seq.get(role, 0) + 1, stamp=stamp, simulated=self.config.simulated)
        except (ValueError, TypeError):
            self.collector.invalidate(role, 'invalid_can', now_ns=self.now)
            return
        if obs is not None:
            self.role_seq[role] += 1
            self.collector.observe(obs, now_ns=self.now)
        else:
            self.collector.tick(self.now)


def replay(events: Iterable[dict], *, config: FeedbackConfig, clock_segments: Sequence[ClockSegment],
           imu_frame: str, base_rotation: tuple[tuple[float, float, float], ...]) -> Iterator[dict]:
    engine = _Replay(config, clock_segments, imu_frame, base_rotation)
    for line, row in enumerate(events, 1):
        try:
            packets = engine.event(row)
        except (ValueError, TypeError, KeyError) as exc:
            raise ValueError(f'line {line}: {exc}') from exc
        yield from packets


def _json(text: str):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f'duplicate JSON field {key}')
            result[key] = value
        return result

    def reject(value):
        raise ValueError(f'non-finite JSON constant {value}')

    return json.loads(text, object_pairs_hook=unique, parse_constant=reject)


def _construct(cls, value):
    fields(value, [f.name for f in dataclass_fields(cls)])
    return cls(**value)


def _config(value):
    fields(value, ('feedback', 'clock_segments', 'imu_frame', 'base_rotation'))
    feedback = value['feedback']
    fields(feedback, [f.name for f in dataclass_fields(FeedbackConfig)])
    fields(feedback['sources'], ('system', 'linear_motion', 'yaw_motion'))
    cfg = FeedbackConfig(**dict(feedback, sources={k: _construct(SourcePolicy, p) for k, p in feedback['sources'].items()}))
    if cfg.simulated is not True:
        raise ValueError('offline CLI requires simulated=true')
    if not isinstance(value['clock_segments'], list):
        raise ValueError('clock_segments must be a list')
    return dict(config=cfg, clock_segments=[_construct(ClockSegment, s) for s in value['clock_segments']],
                imu_frame=value['imu_frame'], base_rotation=value['base_rotation'])


def _events(stream):
    for line, text in enumerate(stream, 1):
        try:
            if len(text) > 65536:
                raise ValueError('event exceeds 64 KiB')
            yield _json(text)
        except (ValueError, TypeError) as exc:
            raise ValueError(f'line {line}: {exc}') from exc


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args(argv)
    temporary = None
    try:
        src, dst, cfg_path = (Path(p) for p in (args.input, args.output, args.config))
        if dst.resolve() in (src.resolve(), cfg_path.resolve()):
            raise ValueError('output must differ from input and config')
        cfg = _config(_json(cfg_path.read_text()))
        with src.open() as incoming, tempfile.NamedTemporaryFile(mode='w', dir=dst.parent,
                                                                 prefix='.tracer-replay-', delete=False) as outgoing:
            temporary = Path(outgoing.name)
            for packet in replay(_events(incoming), **cfg):
                outgoing.write(json.dumps(packet, sort_keys=True, allow_nan=False, separators=(',', ':')) + '\n')
        os.replace(temporary, dst)
        temporary = None
        return 0
    except (ValueError, TypeError, KeyError, OSError) as exc:
        print(f'tracer replay: {exc}', file=sys.stderr)
        return 2
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


if __name__ == '__main__':
    raise SystemExit(main())
